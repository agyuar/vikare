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

# Compass driver instantiated once (review 2026-12-23: shared I2C bus must not
# be re-initialized on every read)
try:
    _compass = HMC5883L(scl=21, sda=22)
    print("✅ Compass initialized")
except Exception as e:
    print(f"⚠️ Compass init failed: {e}. Will retry lazily.")
    _compass = None
_compass_fails = 0

# v2.15: absolute heading integrated from the gyro (compass unreliable).
# Seeded from the compass at boot when it answers; otherwise 0.
GYRO_HEADING = 0.0

def drain_uart():
    """Drop stale RX bytes before a request/response query (review 2026-12-23:
    unconsumed responses from timed-out reads corrupt the NEXT query)."""
    try:
        if uart.any():
            uart.read(64)
    except Exception:
        pass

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
    # v2.18: 20 ms settle was too short and a single attempt returned stale
    # zeros (telemetry showed distance -0.0 forever). Retry x3 with 60 ms and
    # expose the raw signed 16-bit packet value in telemetry (distance_raw) so
    # the parse/conversion can be validated from event.log without serial.
    for attempt in range(3):
        try:
            drain_uart()
            uart.write(REQUEST_DISTANCE)
            safe_sleep(60)
            distance_data = uart.read(2)
            if distance_data and len(distance_data) == 2:
                high, low = distance_data
                raw = int.from_bytes(bytes([high, low]), 'big')
                if raw > 32767:
                    raw -= 65536
                if raw != 0 or attempt == 2:
                    # stash raw for telemetry (diagnostic)
                    global _distance_raw
                    _distance_raw = raw
                    return (raw * 25 / 30.5) * -1
        except Exception as e:
            print(f"⚠️ Distance read error: {e}")
    return None

def get_battery_percentage():
    try:
        drain_uart()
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
    global _compass, _compass_fails
    try:
        # Review 2026-12-23: instance created ONCE at boot (re-instantiating the
        # driver per call re-inits the shared I2C bus every telemetry tick and
        # every turn verify — glitch-prone). Falls back to a fresh instance only
        # if the boot one is missing.
        # v2.15: the compass went permanently -1 after heavy I2C traffic (gyro
        # reads every tick); recreate the driver after 3 consecutive failures
        # instead of staying dead forever.
        # v2.17: recreation REMOVED — it made things worse: the fresh HMC5883L
        # constructor re-inits I2C(0) and kills the MPU6050 handle (gyro went
        # to None forever after the first recreation). The bus is now kept
        # quiet instead (throttled reads, see get_sensors_data).
        if _compass is None:
            _compass = HMC5883L(scl=21, sda=22)
        x, y, z = _compass.read()
        degrees, minutes = _compass.heading(x, y)
        _compass_fails = 0
        return ((degrees - 90) % 360)
    except Exception as e:
        _compass_fails += 1
        if _compass_fails == 3:
            print(f"⚠️ Compass failed 3x in a row (bus quieting on; gyro heading is the source of truth): {e}")
        print(f"⚠️ Compass read error: {e}")
        return -1

def check_for_collision():
    try:
        drain_uart()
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
            drain_uart()
            uart.write(cmd)
            safe_sleep(20)
            data = uart.read(1)
            cliff_sensors[name] = int.from_bytes(data, 'big') if data else -1
        except:
            cliff_sensors[name] = -1
    return cliff_sensors

# v2.14: last turn diagnostic (gyro measured vs compass says), for telemetry
LAST_TURN = None
_tick = 0
_distance_raw = 0


def get_sensors_data():
    # Wrap each call to ensure one failed sensor doesn't block the others
    sensors_data = {}
    try: sensors_data['distance'] = get_distance()
    except: sensors_data['distance'] = None
    try: sensors_data['distance_raw'] = _distance_raw
    except: pass
    try: sensors_data['battery'] = get_battery_percentage()
    except: sensors_data['battery'] = -1
    # v2.17: compass NO longer read every tick here (bus quieting); see the
    # throttled read below (every 2nd tick).
    sensors_data['compass'] = -1
    try: sensors_data['bumpers'] = check_for_collision()
    except: sensors_data['bumpers'] = 'unknown'
    sensors_data['time'] = actual_time()
    try: sensors_data['cliff'] = get_cliff()
    except: sensors_data['cliff'] = {}
    # v2.14: gyro/accel in telemetry (get_gyroscope existed but was never
    # called; shock detection gives real bump evidence in event.log)
    # v2.16: THROTTLED to every 4th tick. 2026-12-23 telemetry showed a perfect
    # inverse correlation on the shared I2C bus: ticks where the compass read
    # succeeded had gyro=None and vice versa. Reading both every tick makes one
    # of them fail; throttling the gyro (cosmetic at rest) lets the compass
    # live. Gyro integration during turns is unaffected (runs in its own loop).
    global _tick
    _tick += 1
    if _tick % 2 == 0:
        try: sensors_data['compass'] = get_compass_angle()
        except: pass
    if _tick % 8 == 0:
        try:
            g = get_gyroscope()
            if g:
                sensors_data['gyro'] = g['gyro']
                sensors_data['accel'] = g['accel']
                sensors_data['shock'] = g['shock_detected']
        except: pass
    try:
        if LAST_TURN: sensors_data['last_turn'] = LAST_TURN
    except: pass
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

def _turn_time_based(direction, angle):
    """v2.9 logic, kept as fallback when the gyro is unavailable."""
    fast_rate = 34.0   # deg/s (calibrated v2.4: 2.67 s per 90 deg)
    slow_rate = 13.5   # deg/s (turn=40 ≈ 40% of turn=100)
    margin = 25        # deg reserved for the slow phase

    def slow_spin(dirn, deg):
        cmd = TURN_RIGHT_SLOW if dirn == 'right' else TURN_LEFT_SLOW
        uart.write(cmd)
        safe_sleep(int(deg / slow_rate * 1000))
        uart.write(STOP)

    if angle <= margin:
        slow_spin(direction, angle)
    else:
        fast_cmd = DRIVE_RIGHT if direction == 'right' else DRIVE_LEFT
        uart.write(STOP)
        uart.write(fast_cmd)
        safe_sleep(int((angle - margin) / fast_rate * 1000))
        slow_spin(direction, margin)
    return True


def _gyro_spin(direction, target, margin=25):
    """v2.14: rotate until the MPU6050 gyro says we turned `target` degrees.
    Compass-free (magnetic fields in the room proved unreliable for >=150 deg
    turns: net ~-75/-40 deg observed on v2.12/v2.13). Integrates gyro z over
    time in two phases (fast until target-margin, slow to the target).
    Returns measured integrated degrees (positive in the spin direction) or
    None if the gyro is unusable (also self-detects deg/s vs raw-LSB units)."""
    if imu is None:
        return None
    fast_cmd = DRIVE_RIGHT if direction == 'right' else DRIVE_LEFT
    slow_cmd = TURN_RIGHT_SLOW if direction == 'right' else TURN_LEFT_SLOW
    uart.write(STOP)
    safe_sleep(100)

    scale = None  # deprecated self-detect (lib verified: deg/s); kept unused
    scale = 1.0
    acc = 0.0
    phase = 'fast'
    # axis+sign auto-lock: board mounting orientation unknown (yaw may be x/y/z)
    best = [0.0, 0.0, 0.0]
    locked = None
    sgn = 1.0
    uart.write(fast_cmd)
    t_prev = time.ticks_ms()
    t_start = t_prev
    max_ms = int(target / 10.0 * 1000) + 8000  # generous timeout
    while True:
        safe_sleep(30)
        now = time.ticks_ms()
        dt = time.ticks_diff(now, t_prev) / 1000.0
        t_prev = now
        try:
            v = (imu.gyro.x, imu.gyro.y, imu.gyro.z)
        except Exception:
            v = (0.0, 0.0, 0.0)
        for i in range(3):
            if abs(v[i]) > best[i]:
                best[i] = abs(v[i])
        if locked is None and best[0] > 5 or (locked is None and best[1] > 5) or (locked is None and best[2] > 5):
            locked = best.index(max(best))
            sgn = 1.0 if v[locked] > 0 else -1.0
        if locked is not None:
            acc += v[locked] * sgn * dt
        if phase == 'fast' and abs(acc) >= target - margin:
            phase = 'slow'
            uart.write(slow_cmd)
        if abs(acc) >= target or time.ticks_diff(now, t_start) > max_ms:
            break
        feed_wdt()
    uart.write(STOP)
    safe_sleep(300)
    if locked is None:
        print("gyro_spin: no usable gyro sample, fallback")
        return None
    # v2.15: keep the absolute gyro-integrated heading up to date
    global GYRO_HEADING
    if direction == 'right':
        GYRO_HEADING = (GYRO_HEADING + acc) % 360
    else:
        GYRO_HEADING = (GYRO_HEADING - acc) % 360
    return acc


def _turn_closed_loop(direction, angle):
    """v2.14: gyro-integrated rotation (compass-free). Falls back to the
    v2.9 time-based + compass-verify path when the gyro is unusable.
    The compass is still read AFTER the turn but only for DIAGNOSTICS
    (printed), never for correction: it proved unreliable after big
    rotations (2026-12-23: L180/R180 net ~-75/-40 deg with a consistent
    ~-140 deg offset appearing only after 180 deg turns)."""
    if angle < 1 or angle >= 350:
        return False
    start_angle = get_compass_angle()
    meas = _gyro_spin(direction, angle)
    if meas is None:
        print("turn {} {}deg: gyro unavailable -> time-based fallback".format(direction, angle))
        return _turn_time_based(direction, angle)
    # diagnostic: what does the compass think happened?
    safe_sleep(500)
    end_angle = get_compass_angle()
    if direction == 'right':
        compass_delta = (end_angle - start_angle) % 360
    else:
        compass_delta = (start_angle - end_angle) % 360
    if compass_delta > 180:
        compass_delta -= 360
    print("turn {} {}deg: gyro_measured={:.1f} compass_says={:+d} (diag only)".format(
        direction, angle, meas, compass_delta))
    global LAST_TURN
    LAST_TURN = {'dir': direction, 'cmd': angle, 'gyro': round(meas, 1), 'compass': compass_delta}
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

# ==============================================================================
# ROOM MAP (v2.11): autonomous room mapping by wall bumping
# Strategy: drive forward at 100 mm/s until a bumper triggers; each hit gives
#   (a) a point on the wall (dead-reckoned position + bumper radius offset)
#   (b) the wall normal (travel heading at impact)
# After each hit: closed-loop 90° right turn → trace the perimeter.
# The raider side intersects the wall half-planes and fits the polygon.
# ==============================================================================
ROBOT_RADIUS_MM = 178  # Create 2 radius: bumper touches wall at ~17.8 cm from center
MAP_DRIVE_MS_MAX = 45000  # 4.5 m at 100 mm/s → long enough for any room


def drive_until_bump(max_ms):
    """Drive straight at 100 mm/s until a bumper triggers or timeout.
    Returns (hit, board_delta_mm, drive_ms)."""
    d_before = get_distance()
    uart.write(STOP)
    safe_sleep(100)
    uart.write(DRIVE)  # 100 mm/s, straight
    t0 = time.ticks_ms()
    hit = False
    while time.ticks_diff(time.ticks_ms(), t0) < max_ms:
        safe_sleep(50)
        feed_wdt()
        if check_for_collision() in ('left', 'front', 'right'):
            hit = True
            break
    uart.write(STOP)
    safe_sleep(600)  # let wheels settle (post-impact slip)
    d_after = get_distance()
    ms = time.ticks_diff(time.ticks_ms(), t0)
    delta = None
    if d_before is not None and d_after is not None:
        try:
            delta = int(d_after) - int(d_before)
        except Exception:
            delta = None
    return hit, delta, ms


def _pick_distance_m(delta_mm, ms):
    """Prefer board odometry when sane; fall back to time-based 100 mm/s.
    v2.18: cross-check board against the time-based estimate — if they disagree
    by more than 50%, the board reading is garbage (the distance packet has a
    history of returning zeros) and time wins."""
    t_based = (ms / 1000.0) * 0.1
    if delta_mm is not None:
        try:
            d = abs(int(delta_mm)) / 1000.0
            if 0.02 <= d <= 5.0:
                if abs(d - t_based) <= max(0.5 * t_based, 0.05):
                    return d, 'board'
                print("odometry: board {:.3f} vs time {:.3f} disagree -> time".format(d, t_based))
        except Exception:
            pass
    return t_based, 'time'


def room_map(max_hits=10, turn_deg=90):
    """Trace the room perimeter by driving until bump + closed-loop 90° turns.
    Returns a JSON-serializable dict with the hit chain (or None on failure).
    v2.15: heading comes from the gyro-integrated absolute heading (compass
    proved unreliable after big rotations); compass is read only as a
    cross-check logged per hit."""
    hits = []
    x = 0.0
    y = 0.0
    h = GYRO_HEADING
    prev_short = False
    c0 = get_compass_angle()
    if c0 >= 0:
        print("room_map: gyro heading {} (compass says {})".format(round(h), c0))
    else:
        print("room_map: gyro heading {} (compass dead)".format(round(h)))
    print("room_map: inicio, heading={}".format(h))
    for i in range(max_hits):
        feed_wdt()
        hit, delta_mm, ms = drive_until_bump(MAP_DRIVE_MS_MAX)
        d, dsrc = _pick_distance_m(delta_mm, ms)
        nx = math.cos(math.radians(h))
        ny = math.sin(math.radians(h))
        cx = x + d * nx
        cy = y + d * ny
        h_after = GYRO_HEADING
        slip = None
        rec = {'i': i, 'hit': hit, 'd_mm_board': delta_mm, 'd_m': round(d, 3),
               'd_src': dsrc, 'drive_ms': ms, 'h_drive': round(h, 1),
               'h_after': round(h_after, 1), 'slip_deg': slip,
               'cx': round(cx, 3), 'cy': round(cy, 3)}
        hits.append(rec)
        print("room_map #{}: hit={} d={}m({}) h={} slip={} -> ({}, {})".format(
            i, hit, d, dsrc, h, slip, cx, cy))
        x, y = cx, cy
        # JM 2026-12-26: the 90-deg grid can bounce inside a doorframe niche
        # (long-short-long-short trace). After a short hit (<0.25 m), turn
        # turn_deg+45 instead of turn_deg to spiral out of the niche.
        prev_short = (not hit) or d < 0.25
        if i < max_hits - 1:
            td = (turn_deg + 45) if prev_short else turn_deg
            turn_right(td)
            h = GYRO_HEADING
    result = {'fw': FIRMWARE_VERSION, 'time': actual_time(),
              'radius_mm': ROBOT_RADIUS_MM, 'hits': hits}
    try:
        with open('/map_hits.json', 'w') as f:
            f.write(ujson.dumps(result))
        print("room_map: guardado /map_hits.json")
    except Exception as e:
        print("room_map: no pude guardar archivo:", e)
    return result


def measure_rectangle(max_try=3):
    """JM 2026-12-26: the room is a rectangle; measure it directly instead
    of tracing a perimeter. From wherever the robot stands: drive to a wall
    (x1), turn 180, drive to the opposite wall (x2) => width = x1+x2; turn
    90, same for the other axis => length = y1+y2. Four traversals, no
    perimeter tracing, robust to wandering traces. Each traversal retries
    up to max_try times with a small heading nudge if it grazes (<0.3 m).
    """
    out = {'fw': FIRMWARE_VERSION, 'mode': 'rect', 'axes': []}
    for axis in range(2):
        if axis == 1:
            turn_right(90)
        dists = []
        for leg in range(2):
            d = None
            for _try in range(max_try):
                feed_wdt()
                hit, delta_mm, ms = drive_until_bump(MAP_DRIVE_MS_MAX)
                d, dsrc = _pick_distance_m(delta_mm, ms)
                if d >= 0.3 or not hit:
                    break
                # grazed something close: back up and nudge heading, retry
                uart.write(DRIVE_LEFT)
                safe_sleep(1200)
                uart.write(STOP)
                safe_sleep(300)
                turn_right(10)
            dists.append(d)
            if leg == 0:
                turn_right(180)
        out['axes'].append({'axis': axis, 'd': [round(v, 3) if v else None for v in dists],
                            'span': round(sum(v for v in dists if v), 3)})
    out['width_m'] = out['axes'][0]['span']
    out['length_m'] = out['axes'][1]['span']
    print("room_rect: width={} length={}".format(out['width_m'], out['length_m']))
    return out


DRIVE_BACK_CLEAN = bytes([137]) + bytes([255, 155, 255, 155])  # both wheels -101 mm/s


def wall_follow(max_s=150, lost_ms=900, seg_max_ms=6000):
    """v2.24: perimeter tracing with the right-hand rule (JM 2026-12-26).
    The Create 2's only IR sensors are the 4 downward cliff sensors and the
    omni IR *receiver* (remote/dock/virtual-wall beacons) — neither can see
    a wall — so contact = bumpers and pose = dead reckoning (wheel odometry
    cross-checked against time via _pick_distance_m, heading = gyro-integrated
    GYRO_HEADING). Furniture islands get traced as inner loops; the server
    side recovers the room rectangle as the min-area rectangle over the
    convex hull of the trace."""
    from math import sin, cos, radians
    x = y = 0.0
    x0, y0 = 0.0, 0.0
    h = GYRO_HEADING
    trace = [[round(x, 3), round(y, 3)]]
    events = []
    t_start = time.ticks_ms()
    last_contact_ms = t_start
    n_seg = 0
    closed = False
    while True:
        feed_wdt()
        now = time.ticks_ms()
        elapsed = time.ticks_diff(now, t_start)
        if elapsed > max_s * 1000:
            events.append('max_s')
            break
        try:
            bat = get_battery_percentage()
            if bat is not None and 0 <= bat < 35:
                events.append('lowbat_{}'.format(bat))
                break
        except Exception:
            pass
        # --- one straight segment with bumper polling ---
        d_before = get_distance()
        seg_t0 = time.ticks_ms()
        uart.write(STOP)
        safe_sleep(80)
        uart.write(DRIVE)  # 100 mm/s, straight
        event = None
        while True:
            safe_sleep(50)
            feed_wdt()
            c = check_for_collision()
            tnow = time.ticks_ms()
            if c == 'right':
                last_contact_ms = tnow
            elif c in ('front', 'left'):
                event = 'front' if c == 'front' else 'ltap'
                break
            elif time.ticks_diff(tnow, last_contact_ms) > lost_ms:
                event = 'lost'
                break
            if time.ticks_diff(tnow, seg_t0) > seg_max_ms:
                event = 'seg_max'
                break
        uart.write(STOP)
        safe_sleep(350)  # let wheels settle
        d_after = get_distance()
        delta = None
        if d_before is not None and d_after is not None:
            try:
                delta = int(d_after) - int(d_before)
            except Exception:
                delta = None
        ms = time.ticks_diff(time.ticks_ms(), seg_t0)
        d, src = _pick_distance_m(delta, ms)
        rad = radians(h)
        x += d * cos(rad)
        y += d * sin(rad)
        trace.append([round(x, 3), round(y, 3)])
        n_seg += 1
        print("wall_follow seg{}: {} d={:.2f}m({}) h={} -> ({:.2f},{:.2f})".format(
            n_seg, event, d, src, round(h), x, y))
        if event == 'front' or event == 'ltap':
            # back up 0.3 m then turn toward the wall side (right-hand rule)
            uart.write(DRIVE_BACK_CLEAN)
            safe_sleep(3000)
            uart.write(STOP)
            safe_sleep(250)
            turn_right(45)
            h = GYRO_HEADING
            events.append('front_R45')
        elif event == 'lost':
            turn_right(25)
            h = GYRO_HEADING
            events.append('lost_R25')
        elif event == 'seg_max':
            turn_right(10)
            h = GYRO_HEADING
            events.append('segmax_R10')
        # loop-closure check (only after a while, so we don't stop at start)
        if elapsed > 30000 and abs(x - x0) < 0.30 and abs(y - y0) < 0.30:
            closed = True
            events.append('closed')
            break
    out = {'fw': FIRMWARE_VERSION, 'mode': 'wall', 'trace': trace,
           'events': events, 'n_seg': n_seg,
           'duration_s': round(time.ticks_diff(time.ticks_ms(), t_start) / 1000.0, 1),
           'closed': closed}
    print("wall_follow: segs={} dur={}s closed={} events={}".format(
        n_seg, out['duration_s'], closed, ','.join(events[:12])))
    return out


def post_room_map(result, service_url):
    try:
        res = urequests.post(service_url + "/roommap",
                             headers={'Content-Type': 'application/json'},
                             data=ujson.dumps(result), timeout=5)
        res.close()
        print("room_map: POST ok")
    except Exception as e:
        print("room_map: POST falló:", e)


# Clean-guard state (v2.21): GUARD_PAUSE se activa durante execute_instructions
GUARD_PAUSE = [False]
GUARD_STATE = {'prev': None, 'streak': 0, 'cooldown': 0}


def execute_instructions(instructions):
    GUARD_PAUSE[0] = True
    GUARD_STATE['prev'] = None
    GUARD_STATE['streak'] = 0
    try:
        if not instructions or "steps" not in instructions:
            return
        for step in instructions["steps"]:
            feed_wdt()
            # Review 2026-12-23: one bad step must not abort the whole batch
            # (v2.11: a "scan" step raised NameError — function never existed —
            # and the main-loop except swallowed the remaining steps).
            try:
                if "ota" in step:
                    _cfg = load_config()
                    perform_ota(_cfg["serviceUrl"])
                    continue
                if "dock" in step: send_roomba_cmd(DOCK)
                if "clean" in step: send_roomba_cmd(CLEAN)
                if "turn_left" in step: turn_left(int(step["turn_left"]))
                if "turn_right" in step: turn_right(int(step["turn_right"]))
                if "forward" in step: forward(int(step["forward"]))
                if "backward" in step: backward(int(step["backward"]))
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
                if "room_map" in step:
                    _v = step["room_map"]
                    _mh = int(_v) if not isinstance(_v, dict) else int(_v.get("hits", 10))
                    _td = 90 if not isinstance(_v, dict) else int(_v.get("turn", 90))
                    _cfg = load_config()
                    _res = room_map(max_hits=_mh, turn_deg=_td)
                    if _res:
                        post_room_map(_res, _cfg["serviceUrl"])
                if "room_rect" in step:
                    _cfg = load_config()
                    _res = measure_rectangle()
                    if _res:
                        post_room_map(_res, _cfg["serviceUrl"])
                if "wall_follow" in step:
                    _v = step["wall_follow"]
                    _ms = 150 if not isinstance(_v, dict) else int(_v.get("max_s", 150))
                    _cfg = load_config()
                    _res = wall_follow(max_s=_ms)
                    if _res:
                        post_room_map(_res, _cfg["serviceUrl"])
            except Exception as _e:
                print(f"⚠️ Step failed ({step}): {_e}")
    finally:
        GUARD_PAUSE[0] = False
        GUARD_STATE['prev'] = None
        GUARD_STATE['streak'] = 0


def clean_guard(sensors_data):
    """JM idea 2026-12-26: si la robot se mueve SOLO (el modo clean se
    re-enciende al moverla a mano), pulsar CLEAN para pararla. Solo corre
    cuando no hay lote de instrucciones en curso (GUARD_PAUSE). Detección:
    giro sostenido (>15°/s) u odometría con delta sensato (0.05-3 m por
    tick) en 2 ticks consecutivos. Tras pulsar, cooldown 30 s. El toggle es
    auto-corregible: un disparo falso la enciende/apaga y el siguiente tick
    de movimiento la deja en OFF.
    """
    if GUARD_PAUSE[0]:
        return
    now = time.ticks_ms()
    if GUARD_STATE['cooldown'] and \
            time.ticks_diff(now, GUARD_STATE['cooldown']) < 30000:
        return
    g = sensors_data.get('gyro') or {}
    gz = abs(g.get('z', 0))
    gy = abs(g.get('y', 0))
    d = sensors_data.get('distance', 0)
    moving = (gz > 15 or gy > 15)
    prev = GUARD_STATE['prev']
    if prev is not None:
        dd = d - prev
        if 0.05 < dd < 3.0:
            moving = True
        elif dd < -0.05:
            moving = False  # odometría basura (valores negativos conocidos)
    GUARD_STATE['prev'] = d
    if moving:
        GUARD_STATE['streak'] += 1
    else:
        GUARD_STATE['streak'] = 0
    if GUARD_STATE['streak'] >= 2:
        GUARD_STATE['streak'] = 0
        GUARD_STATE['cooldown'] = now
        print("🛡️ clean_guard: movimiento autonomo detectado -> pulso CLEAN")
        send_roomba_cmd(CLEAN)

def send_roomba_cmd(cmd):
    try:
        uart.write(cmd)
        safe_sleep(200)
    except Exception as e:
        print(f"⚠️ Command error: {e}")

# ==============================================================================
# OTA
# ==============================================================================
FIRMWARE_VERSION = "2.24-wallfollow"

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
        try:
            os.rename("/main.py", "/main.py.bak")
        except Exception:
            pass
        os.rename("/main_new.py", "/main.py")
    except Exception as e:
        # Review 2026-12-23: if the final rename fails AFTER main.py was moved
        # aside, the chip would boot with no main.py at all (bricked without a
        # serial cable). Restore the backup instead.
        print("OTA-ERROR: write failed:", e)
        try:
            os.rename("/main.py.bak", "/main.py")
            print("OTA: restored /main.py from backup")
        except Exception as e2:
            print("OTA-ERROR: restore failed:", e2)
        return False

    print("OTA-OK: updated. Rebooting...")
    safe_sleep(1000)
    machine.reset()
    return True


def boot_ota_check(base_url):
    """v2.20 (JM idea 2026-12-25): at boot the heap is fresh, so this is the
    moment to compare the remote firmware version with the local one and,
    if newer/different, download + compile + install + reset. A physical
    power-cycle then applies the OTA by itself: after days of uptime the heap
    is too tight to buffer+compile the ~25 KB source (silent MemoryError)."""
    try:
        resp = urequests.get(base_url + "/firmware/version", timeout=10)
        remote = resp.text.strip()
        resp.close()
    except Exception as e:
        print("boot-ota: version check failed:", e)
        return False
    if not remote or remote == FIRMWARE_VERSION:
        return False
    print("boot-ota: remote {} != local {} -> installing".format(remote, FIRMWARE_VERSION))
    feed_wdt()
    ok = perform_ota(base_url)
    print("boot-ota: perform_ota ->", ok)
    return ok

# ==============================================================================
# MAIN LOOP
# ==============================================================================

def main_program():
    init_wdt(30000)

    # Review 2026-12-23: STOP first at boot. A WDT reset or crash leaves the
    # Roomba's drive command latched (OI keeps driving until told otherwise);
    # without this the robot could keep spinning after a chip reset.
    uart.write(STOP)
    safe_sleep(200)

    config = load_config()
    sta_if = wifi(config["wifi"]["essid"], config["wifi"]["password"])
    sync_time()
    # v2.20: self-update while the heap is still fresh (before the telemetry
    # loop starts accumulating buffers). perform_ota() resets on success.
    boot_ota_check(config["serviceUrl"])
    start_roomba()

    # v2.15: seed the gyro-integrated absolute heading from the compass
    _c = get_compass_angle()
    global GYRO_HEADING
    if _c >= 0:
        GYRO_HEADING = float(_c)
        print("GYRO_HEADING seeded from compass: {}".format(_c))
    else:
        print("GYRO_HEADING: compass dead at boot, starting at 0")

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
                print("⚠️ Brain silent → power-button wake + handshake")
                try:
                    _pw = Pin(32, Pin.OUT)
                    _pw.value(1); safe_sleep(200); _pw.value(0); safe_sleep(1000)
                except Exception as _e:
                    print("⚠️ power-button wake failed:", _e)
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
            
            # 2.5 Clean guard (JM 2026-12-26): movimiento autonomo -> pulso CLEAN
            if not docking:
                clean_guard(sensors_data)
            
            # 3. Get and Execute Instructions (skip while docking).
            # Review 2026-12-23: the server DELETES instructions.yaml on GET,
            # so fetching while docking silently destroyed the batch. Only fetch
            # when we are actually going to execute it.
            if not docking:
                instructions = get_instructions(config["serviceUrl"])
                if instructions:
                    execute_instructions(instructions)
            # 3.5 WiFi reconnect (review 2026-12-23: v2.11 connected once at
            # boot and never retried; a dropped link meant silent telemetry loss)
            if not sta_if.isconnected():
                print("⚠️ WiFi dropped; reconnecting...")
                sta_if.connect(config["wifi"]["essid"], config["wifi"]["password"])
                for _ in range(10):
                    if sta_if.isconnected():
                        break
                    safe_sleep(1000)
                print("✅ WiFi reconnected" if sta_if.isconnected() else "⚠️ WiFi still down")
            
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
