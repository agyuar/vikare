#!/bin/bash
# Robust deploy: retry cp until the device's main.py matches the patched size (21341).
M=/home/jmferrerm/.local/bin/mpremote
TARGET=21341
ok=0
for a in $(seq 1 14); do
  timeout 15 $M u0 cp /tmp/main.py main.py >/dev/null 2>&1
  sleep 1
  V=$(timeout 15 $M u0 exec 'print(len(open("main.py").read()))' 2>&1 | tr -d "\r" | tail -1)
  echo "att $a: main.py len=$V"
  if [ "$V" = "$TARGET" ]; then ok=1; echo "MAIN.PY DEPLOY OK"; break; fi
done

# deploy config (small, one try + retry)
cok=0
for a in 1 2 3; do
  timeout 15 $M u0 cp /tmp/config_ip.json config.json >/dev/null 2>&1
  sleep 1
  CV=$(timeout 15 $M u0 exec 'print("IP" if "192.168.21.41" in open("config.json").read() else "HOSTNAME")' 2>&1 | tr -d "\r" | tail -1)
  echo "config try $a: $CV"
  if [ "$CV" = "IP" ]; then cok=1; break; fi
done

echo "RESULT: main=$ok config=$cok"
