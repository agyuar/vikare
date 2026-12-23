import network, json, urequests
sta = network.WLAN(network.STA_IF)
print("IC", sta.isconnected(), sta.ifconfig())
try:
    c = json.load(open('config.json'))
    print("CFG", c.get('serviceUrl'))
except Exception as e:
    print("CFGERR", e)
try:
    r = urequests.get("http://192.168.21.41:5001/instructions", timeout=6000)
    print("SRVIP", r.status_code, r.text[:80]); r.close()
except Exception as e:
    print("SRVIPERR", repr(e))
try:
    r = urequests.get("http://vikare.192-168-21-41.nip.io:5001/instructions", timeout=6000)
    print("SRVHOST", r.status_code, r.text[:80]); r.close()
except Exception as e:
    print("SRVHOSTERR", repr(e))
print("TEST_DONE")
