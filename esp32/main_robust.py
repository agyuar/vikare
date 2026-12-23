import json
import network
import time
import ntptime
import machine
from machine import UART, Pin
import ujson
import urequests

# Needs file hmc5883l.py in the same folder
from hmc5883l import HMC5883L

# Needs file imu.py in the same folder
from imu import MPU6050
from machine import I2C
import math

# ==============================================================================
# LAYER 4: WATCHDOG & SAFE-SLEEP (Backstop against any hang)
# ==============================================================================
# NOTE: machine.WDT is BROKEN on this MicroPython build (v1.23.0, ESP32):
#   - it has no .init() method, and
#   - merely creating the object registers the 'mpy_machine_wdt' task in
#     the TWDT, which hard-resets the chip ~7s later (observed 2026-11-30).
# So machine.WDT is never used here; we use the native esp32.WDT HW watchdog.
try:
    import esp32 as _esp_wdt
except ImportError:
    _esp_wdt = None

WDT_ACTIVE = False

def init_wdt(timeout_ms=30000):
    """Enable the HW watchdog (chip auto-resets if the loop hangs > timeout)."""
    global WDT_ACTIVE
    if _esp_wdt is None:
        print("⚠️ esp32.WDT not available; no HW watchdog.")
        return False
    try:
        _esp_wdt.WDT.init(timeout=timeout_ms)
        WDT_ACTIVE = True
        print("✅ HW watchdog ON ({} ms)".format(timeout_ms))
        return True
    except Exception as e:
        WDT_ACTIVE = False
        print("⚠️ HW watchdog init failed: {}".format(e))
        return False

def feed_wdt():
    """Feed the HW watchdog (no-op if disabled)."""
    if WDT_ACTIVE:
        try:
            _esp_wdt.WDT.feed()
        except Exception:
            pass

def safe_sleep(ms):
    """Sleeps for ms, feeding the WDT on every tick."""
    start = time.ticks_ms()
    while True:
        remaining = ms - time.ticks_diff(time.ticks_ms(), start)
        if remaining <= 0:
            break
        time.sleep_ms(1000 if remaining > 1000 else remaining)
        feed_wdt()

# ==============================================================================
# HARDWARE SETUP
# ==============================================================================

# LAYER 2: UART with timeout (prevents blocking forever if Roomba is silent)
uart = UART(1, baudrate=115200, tx=17, rx=16, timeout=200)

# Roomba driving commands
START = bytes([128])
SAFE_MODE = bytes([131])
FULL_MODE = bytes([132])
POWER_DOWN = bytes([133])
DRIVE = bytes([137]) + bytes([0, 100, 128, 0])
DRIVE_BACK = bytes([137]) + bytes([255, 155, 128, 0])
DRIVE_RIGHT = bytes([137]) + bytes([0, 100, 255, 255])
DRIVE_LEFT = bytes([137]) + bytes([0, 100, 0, 1])
# Slower turns (40% angular rate) for the final approach phase of closed-loop turns
TURN_RIGHT_SLOW = bytes([137]) + bytes([0, 40, 255, 255])
TURN_LEFT_SLOW = bytes([137]) + bytes([0, 40, 0, 1])
STOP = bytes([137, 0, 0, 0, 0])
DOCK = bytes([143])
CLEAN = bytes([135])
SPOT = bytes([134])
POWER_UP = bytes([138, 4])
BUMPERS = bytes([142, 7])
INFRARED = bytes([142, 7])
CLIFF_LEFT = bytes([142, 9])
CLIFF_FRONT_LEFT = bytes([142, 10])
CLIFF_FRONT_RIGHT = bytes([142, 11])
CLIFF_RIGHT = bytes([142, 12])
ASK_BATTERY_CHARGE = bytes([142, 25])
ASK_BATTERY_CAPACITY = bytes([142, 26])
REQUEST_DISTANCE = bytes([142, 19])

# LAYER 1: BOOT ROBUSTNESS (Prevents boot-hang if I2C sensors are unresponsive)
try:
    i2c = I2C(0, sda=Pin(22), scl=Pin(21), freq=400000)
    imu = MPU6050(i2c)
    print("✅ IMU initialized")
except Exception as e:
    print(f"⚠️ IMU init failed: {e}. Telemetry will continue without IMU.")
    i2c = None
    imu = None

# ==============================================================================
# UTILITIES
# ==============================================================================

def load_config(config="config.json"):
    try:
        with open(config, 'r') as file:
            return json.load(file)
    except Exception as e:
        print(f"❌ Error loading config: {e}")
        return {"wifi": {"essid": "", "password": ""}, "serviceUrl": ""}

def wifi(essid, password):
    print("Connecting to wifi ...")
    sta_if = network.WLAN(network.STA_IF)
    sta_if.active(True)
    sta_if.connect(essid, password)

    # LAYER 3: Bounded WiFi Wait (Max 60s)
    attempts = 0
    while not sta_if.isconnected() and attempts < 60:
        print(f"Connecting to wifi... ({attempts}/60)")
        safe_sleep(1000)
        attempts += 1
        feed_wdt()

    if not sta_if.isconnected():
        print("⚠️ WiFi connection timeout. Loop will continue and retry later.")
    else:
        print("✅ WiFi connected")
    return sta_if

def sync_time():
    retries = 5
    for i in range(retries):
        try:
            ntptime.host = "time.google.com"
            ntptime.settime()
            rtc = machine.RTC()
            print('Current RTC time:', rtc.datetime())
            now = time.localtime()
            SET_DAY_TIME = bytes([168, now[6], now[3], now[4]])
            uart.write(SET_DAY_TIME)
            safe_sleep(200)
            return now
        except OSError as e:
            print(f"❌ ntptime failed ({e}), retrying... {i+1}/{retries}")
            safe_sleep(1000)
    print("⚠️ NTP falló; continúo sin hora sincronizada.")
    return time.gmtime(0)

def start_roomba():
    power_button = Pin(32, Pin.OUT)
    power_button.value(1)
    safe_sleep(200)
    power_button.value(0)
    safe_sleep(1000)
    print("powered on")

    uart.write(START)
    safe_sleep(200)
    uart.write(SAFE_MODE)
    safe_sleep(200)
    return 1

# ==============================================================================
# SENSORS (Layer 2: Robust read/timeouts)
# ==============================================================================

def get_distance():
    try:
        uart.write(REQUEST_DISTANCE)
        safe_sleep(20) # 20ms
        distance_data = uart.read(2)
        if distance_data and len(distance_data) == 2:
            high, low = distance_data
            distance = (high << 8) | low
            if distance > 32767: distance -= 65536
            return (distance * 25 / 30.5) * -1
    except Exception as e:
        print(f"⚠️ Distance read error: {e}")
    return None

def get_battery_percentage():
    try:
        uart.write(ASK_BATTERY_CHARGE)
        safe_sleep(20)
        raw_charge = uart.read(2)
        if not raw_charge or len(raw_charge) != 2:
            raise ValueError("Charge read fail")
        
        uart.write(ASK_BATTERY_CAPACITY)
        safe_sleep(20)
        raw_capacity = uart.read(2)
        if not raw_capacity or len(raw_capacity) != 2:
            raise ValueError("Capacity read fail")
            
        return (int.from_bytes(raw_charge, 'big') / int.from_bytes(raw_capacity, 'big')) * 100
    except Exception as e:
        print(f"⚠️ Battery read failed: {e}")
        return -1

def get_compass_angle():
    try:
        # Compass instantiated on the fly to ensure it's fresh or handled if I2C fail
        sensor = HMC5883L(scl=21, sda=22)
        x, y, z = sensor.read()
        degrees, minutes = sensor.heading(x, y)
        return ((degrees - 90) % 360)
    except Exception as e:
        print(f"⚠️ Compass read error: {e}")
        return -1

def check_for_collision():
    try:
        uart.write(BUMPERS)
        safe_sleep(20)
        output = uart.read(1)
        if output == bytes([0]): return False
        if output == bytes([1]): return 'right'
        if output == bytes([2]): return 'left'
        if output == bytes([3]): return 'front'
    except Exception as e:
        print(f"⚠️ Collision check error: {e}")
    return 'unknown'

def actual_time():
    t = time.localtime()
    return "{}-{:02d}-{:02d}-{:02d}-{:02d}-{:02d}".format(t[0], t[1], t[2], t[3], t[4], t[5])

def get_gyroscope():
    if imu is None: return None
    try:
        gyro = imu.gyro
        accel = imu.accel
        # ... rest of the calculation simplified to keep it robust ...
        accel_magnitude = math.sqrt(accel.x**2 + accel.y**2 + accel.z**2)
        return {
            'gyro': {'x': round(gyro.x, 2), 'y': round(gyro.y, 2), 'z': round(gyro.z, 2)},
            'accel': {'x': round(accel.x, 2), 'y': round(accel.y, 2), 'z': round(accel.z, 2)},
            'shock_detected': accel_magnitude > 1.5
        }
    except Exception as e:
        print(f"⚠️ Gyro read error: {e}")
        return None

def get_cliff():
    cliff_sensors = {}
    for name, cmd in [("left", CLIFF_LEFT), ("front_left", CLIFF_FRONT_LEFT), ("front_right", CLIFF_FRONT_RIGHT), ("right", CLIFF_RIGHT)]:
        try:
            uart.write(cmd)
            safe_sleep(20)
            data = uart.read(1)
            cliff_sensors[name] = int.from_bytes(data, 'big') if data else -1
        except:
            cliff_sensors[name] = -1
    return cliff_sensors

def get_sensors_data():
    # Wrap each call to ensure one failed sensor doesn't block the others
    sensors_data = {}
    try: sensors_data['distance'] = get_distance()
    except: sensors_data['distance'] = None
    try: sensors_data['battery'] = get_battery_percentage()
    except: sensors_data['battery'] = -1
    try: sensors_data['compass'] = get_compass_angle()
    except: sensors_data['compass'] = -1
    try: sensors_data['bumpers'] = check_for_collision()
    except: sensors_data['bumpers'] = 'unknown'
    sensors_data['time'] = actual_time()
    try: sensors_data['cliff'] = get_cliff()
    except: sensors_data['cliff'] = {}
    return sensors_data

def send_sensors_data(sensors_data, service_url):
    request_url = service_url + "/sensors"
    headers = {'Content-Type': 'application/json'}
    try:
        sensors_data["firmware"] = FIRMWARE_VERSION
        post_data = ujson.dumps(sensors_data)
        # LAYER 3: Network timeout
        res = urequests.post(request_url, headers=headers, data=post_data, timeout=5)
        res.close()
        return res
    except Exception as e:
        print(f"⚠️ Error sending data: {e}")
        return None

# ==============================================================================
# COMMANDS
# ==============================================================================

def get_instructions(service_url):
    request_url = service_url + "/instructions"
    try:
        # LAYER 3: Network timeout
        res = urequests.get(request_url, timeout=5)
        text = res.text
        res.close()
        return json.loads(text)
    except Exception as e:
        print(f"⚠️ Error getting instructions: {e}")
        return None

def stop():
    uart.write(STOP)
    safe_sleep(200)

def dock():
    uart.write(DOCK)
    safe_sleep(200)

def forward(distance):
    uart.write(STOP)
    uart.write(DRIVE)
    safe_sleep(int((4.55 * distance)/50 * 1000))
    uart.write(STOP)

def backward(distance):
    uart.write(STOP)
    uart.write(DRIVE_BACK)
    safe_sleep(int((4.55 * distance)/50 * 1000))
    uart.write(STOP)

def _turn_closed_loop(direction, angle):
    """v2.9: time-based two-phase turn + verify-and-correct with compass.
    Rationale: HMC5883L reads go stale/frozen during fast rotation (observed
    2026-12-02: 180° turn ended at 288° because the loop kept reading stale
    progress and never hit the break). Time-based motion is immune to that;
    the compass is only read AFTER the robot is stopped (reliable), and a
    slow correction pass fixes any rate drift."""
    if angle < 1 or angle >= 350:
        return False
    fast_rate = 34.0   # deg/s (calibrated v2.4: 2.67 s per 90 deg)
    slow_rate = 13.5   # deg/s (turn=40 ≈ 40% of turn=100)
    margin = 25        # deg reserved for the slow phase
    start_angle = get_compass_angle()
    if start_angle < 0:
        print("turn: compass unavailable, falling back to time-based")
        return False

    def slow_spin(dirn, deg):
        cmd = TURN_RIGHT_SLOW if dirn == 'right' else TURN_LEFT_SLOW
        uart.write(cmd)
        safe_sleep(int(deg / slow_rate * 1000))
        uart.write(STOP)

    if angle <= margin:
        slow_spin(direction, angle)
    else:
        # 1) fast phase (time-based)
        fast_cmd = DRIVE_RIGHT if direction == 'right' else DRIVE_LEFT
        uart.write(STOP)
        uart.write(fast_cmd)
        safe_sleep(int((angle - margin) / fast_rate * 1000))
        # 2) slow phase (time-based)
        slow_spin(direction, margin)

    # 3) verify (robot stopped → compass reliable) and correct
    end_angle = get_compass_angle()
    if end_angle < 0:
        print("turn {} {}deg: time-based done, verify read failed".format(direction, angle))
        return True
    if direction == 'right':
        measured = (end_angle - start_angle) % 360
    else:
        measured = (start_angle - end_angle) % 360
    err = measured - angle  # >0 overshoot, <0 undershoot
    if err > 15:
        slow_spin('left' if direction == 'right' else 'right', err - 5)
        print("turn {} {}deg: measured={} overshoot, corrected ~{}deg".format(direction, angle, round(measured), round(err)))
    elif err < -15:
        slow_spin(direction, -err - 5)
        print("turn {} {}deg: measured={} undershoot, corrected ~{}deg".format(direction, angle, round(measured), round(-err)))
    else:
        print("turn {} {}deg: measured={} OK".format(direction, angle, round(measured)))
    return True

def turn_left(angle):
    if _turn_closed_loop('left', angle):
        return
    # Fallback: open-loop timing (2.67 s per 90 deg, calibrated v2.4)
    uart.write(STOP)
    uart.write(DRIVE_LEFT)
    safe_sleep(int((2.67 * angle)/90 * 1000))
    uart.write(STOP)

def turn_right(angle):
    if _turn_closed_loop('right', angle):
        return
    # Fallback: open-loop timing (2.67 s per 90 deg, calibrated v2.4)
    uart.write(STOP)
    uart.write(DRIVE_RIGHT)
    safe_sleep(int((2.67 * angle)/90 * 1000))
    uart.write(STOP)

def execute_instructions(instructions):
    if not instructions or "steps" not in instructions:
        return
    for step in instructions["steps"]:
        feed_wdt()
        if "ota" in step:
            _cfg = load_config()
            perform_ota(_cfg["serviceUrl"])
            continue
        if "dock" in step: send_roomba_cmd(DOCK)
        if "turn_left" in step: turn_left(int(step["turn_left"]))
        if "turn_right" in step: turn_right(int(step["turn_right"]))
        if "forward" in step: forward(int(step["forward"]))
        if "backward" in step: backward(int(step["backward"]))
        if "scan" in step: scan(int(step["scan"]))
        if "calib_spin" in step:
            # Calibration: raw fast spin for exactly N ms, no compass, no correction
            ms = int(step["calib_spin"])
            direction = step.get("calib_dir", "right")
            cmd = DRIVE_RIGHT if direction == "right" else DRIVE_LEFT
            uart.write(STOP)
            safe_sleep(50)
            uart.write(cmd)
            safe_sleep(ms)
            uart.write(STOP)
            print("calib_spin {} ms ({}): done".format(ms, direction))

def send_roomba_cmd(cmd):
    try:
        uart.write(cmd)
        safe_sleep(200)
    except Exception as e:
        print(f"⚠️ Command error: {e}")

# ==============================================================================
# OTA
# ==============================================================================
FIRMWARE_VERSION = "2.9-timeverify"

def perform_ota(base_url):
    url = base_url + "/firmware/main.py"
    print("OTA: descargando", url)
    try:
        resp = urequests.get(url, timeout=10)
        new_text = resp.text
        resp.close()
    except Exception as e:
        print("OTA-ERROR: download failed:", e)
        return False

    try:
        compile(new_text, "main.py", "exec")
    except Exception as e:
        print("OTA-ERROR: syntax error:", e)
        return False

    import os
    try:
        with open("/main_new.py", "w") as f:
            f.write(new_text)
        try: os.rename("/main.py", "/main.py.bak")
        except: pass
        os.rename("/main_new.py", "/main.py")
    except Exception as e:
        print("OTA-ERROR: write failed:", e)
        return False

    print("OTA-OK: updated. Rebooting...")
    safe_sleep(1000)
    machine.reset()
    return True

# ==============================================================================
# MAIN LOOP
# ==============================================================================

def main_program():
    init_wdt(30000)

    config = load_config()
    sta_if = wifi(config["wifi"]["essid"], config["wifi"]["password"])
    sync_time()
    start_roomba()

    # Check motors (Short moves)
    forward(1)
    backward(1)
    turn_left(10)
    turn_right(10)

    # Battery watchdog state (JM rule 2026-12-02: < 30% → dock, no more movement)
    docking = False

    while True:
        feed_wdt()
        try:
            # 1. Post Telemetry
            sensors_data = get_sensors_data()
            print(f"Telemetry: {sensors_data}")
            send_sensors_data(sensors_data, config["serviceUrl"])
            
            # 1.5 Wake brain if UART silent (docked/sleeping → battery read fails)
            if sensors_data.get('battery', -1) < 0:
                print("⚠️ Brain silent → re-handshake (START+SAFE_MODE)")
                uart.write(START)
                safe_sleep(200)
                uart.write(SAFE_MODE)
                safe_sleep(300)
                rb = get_battery_percentage()
                if rb > 0:
                    sensors_data['battery'] = rb
                    print("✅ Brain awake, battery {}%".format(round(rb, 1)))
            
            # 2. Battery watchdog: every iteration, if battery < 30% → return to dock
            batt = sensors_data.get('battery', -1)
            if batt > 0 and batt < 30:
                if not docking:
                    print("⚠️ Battery {}% < 30% → returning to dock (auto)".format(round(batt, 1)))
                    uart.write(STOP)
                    safe_sleep(50)
                    uart.write(DOCK)
                    docking = True
            elif batt > 35:
                docking = False
            
            # 3. Get and Execute Instructions (skip execution while docking)
            instructions = get_instructions(config["serviceUrl"])
            if instructions and not docking:
                execute_instructions(instructions)
            
            # 4. Cycle delay
            safe_sleep(2000)
            
        except Exception as e:
            print(f"⚠️ Error in main loop: {e}")
            safe_sleep(5000)

# Boot-resilient runner
while True:
    try:
        main_program()
        break
    except Exception as e:
        import sys
        sys.print_exception(e)
        safe_sleep(5000)
