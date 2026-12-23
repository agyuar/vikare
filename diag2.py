import network, time, ntptime, urequests, json

print("=== DIAG START ===")
sta = network.WLAN(network.STA_IF)
sta.active(True)
if not sta.isconnected():
    sta.connect('MiFibra-48D8', 'Kzd4vZdN')
    for i in range(30):
        if sta.isconnected():
            break
        time.sleep(1)
print("IC", sta.isconnected(), sta.ifconfig())

if sta.isconnected():
    # NTP (the step that does exit(1) in main.py when it fails)
    try:
        ntptime.host = "time.google.com"
        ntptime.settime()
        print("NTP_OK", time.localtime())
    except Exception as e:
        print("NTP_FAIL", repr(e))
    # Server by IP
    try:
        r = urequests.get("http://192.168.21.41:5001/instructions", timeout=6000)
        print("SRVIP", r.status_code, r.text[:100]); r.close()
    except Exception as e:
        print("SRVIP_FAIL", repr(e))
    # Server by hostname (what the firmware uses)
    try:
        r = urequests.get("http://vikare.192-168-21-41.nip.io:5001/instructions", timeout=6000)
        print("SRVHOST", r.status_code, r.text[:100]); r.close()
    except Exception as e:
        print("SRVHOST_FAIL", repr(e))
else:
    print("NO_WIFI - cannot test NTP/server")
print("=== DIAG END ===")
