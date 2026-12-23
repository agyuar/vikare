import serial, time, sys

PORT = "/dev/ttyUSB0"
BAUD = 115200

def read_all(s, ms=400):
    time.sleep(ms/1000.0)
    return s.read_all().decode('utf-8','replace')

def main():
    s = serial.Serial(PORT, BAUD, timeout=1)
    time.sleep(0.6)
    s.reset_input_buffer(); s.reset_output_buffer()

    # ---- enter raw REPL ----
    s.write(b'\x01\x02')            # Ctrl-A Ctrl-B
    out = read_all(s, 600)
    print("[A1] " + repr(out[:120]))
    if 'raw REPL' not in out:
        s.write(b'\x04')            # Ctrl-D (soft interrupt/reset)
        out = read_all(s, 900)
        print("[A2] " + repr(out[:120]))
        s.write(b'\x01\x02')
        out = read_all(s, 600)
        print("[A3] " + repr(out[:120]))
    if 'raw REPL' not in out:
        print("!! could not reach raw REPL")
        s.close(); return

    # ---- diagnostic code (paste mode) ----
    code = (
        "import network, os, json, sys\n"
        "sta=network.WLAN(network.STA_IF)\n"
        "print('IC', sta.isconnected(), sta.ifconfig())\n"
        "print('FILES', os.listdir())\n"
        "try:\n"
        "    c=json.load(open('config.json'))\n"
        "    print('SVURL', c.get('serviceUrl'))\n"
        "except Exception as e:\n"
        "    print('CFGERR', e)\n"
        "try:\n"
        "    import main\n"
        "    print('FWVER', main.FIRMWARE_VERSION)\n"
        "except Exception as e:\n"
        "    print('FWERR', e)\n"
        "import urequests\n"
        "try:\n"
        "    r=urequests.get('http://192.168.21.41:5001/instructions', timeout=6000)\n"
        "    print('SRVIP', r.status_code, r.text[:80]); r.close()\n"
        "except Exception as e:\n"
        "    print('SRVIPERR', e)\n"
        "try:\n"
        "    r=urequests.get('http://vikare.192-168-21-41.nip.io:5001/instructions', timeout=6000)\n"
        "    print('SRVHOST', r.status_code, r.text[:80]); r.close()\n"
        "except Exception as e:\n"
        "    print('SRVHOSTERR', e)\n"
        "print('DIAG_DONE')\n"
    )
    s.write(b'\x05')                # Ctrl-E paste mode
    time.sleep(0.25)
    # send in small chunks
    data = code.encode()
    for i in range(0, len(data), 64):
        s.write(data[i:i+64])
        time.sleep(0.01)
    time.sleep(0.3)
    s.write(b'\x04')                # Ctrl-D: end paste + execute
    out = ""
    for _ in range(30):
        chunk = s.read_all()
        if chunk:
            out += chunk.decode('utf-8','replace')
        if 'DIAG_DONE' in out:
            break
        time.sleep(0.4)
    print("========== DIAG OUTPUT ==========")
    print(out)
    # leave device at friendly REPL (do NOT reboot yet)
    s.write(b'\x02')                # Ctrl-B exit raw REPL
    time.sleep(0.3)
    s.close()
    print("========== END (device left at REPL) ==========")

main()
