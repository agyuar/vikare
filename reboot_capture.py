import serial, time
PORT = "/dev/ttyUSB0"; BAUD = 115200
s = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(0.4)
s.reset_input_buffer()

def in_raw():
    s.write(b'\x01\x02'); time.sleep(0.4)
    return 'raw REPL' in s.read_all().decode('utf-8','replace')

ok = in_raw()
if not ok:
    s.write(b'\x04'); time.sleep(0.6)
    ok = in_raw()
print("raw_repl:", ok)

# execute a hard firmware reset (reboots ROM->boot.py->main.py)
s.write(b'\x05'); time.sleep(0.15)
s.write(b'import machine; machine.reset()'); time.sleep(0.2)
s.write(b'\x04'); time.sleep(0.3)

# capture the fresh boot
out = b''
for _ in range(70):
    c = s.read(4096)
    if c:
        out += c
    time.sleep(0.4)
s.close()
print("=== BOOT CAPTURE ===")
print(out.decode('utf-8','replace'))
print("=== END (", len(out), "bytes ) ===")
