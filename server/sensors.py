#!/usr/bin/python
from flask import Flask, request, jsonify, send_file
import os
import time
import yaml
import json

app = Flask(__name__)
SERVER_DIR = os.path.dirname(os.path.abspath(__file__))

EVENTS_FILE="/usr/local/src/data/event.log"
@app.route('/sensors', methods=['POST'])
def sensors():
    # Get sensors data from the POST request
    # List:
    # - orientation from magnetometer: 0 - 360 degrees where 0 is the north
    # - acceleration in x, y and z axis (m/s^2)
    # - battery level
    # - distance in centimeters
    # - collision bumpers state (left, front o right)
    with open(EVENTS_FILE, 'a') as file:
        data = request.get_json()
        print(data, flush=True)
        json_line = json.dumps(data) + "\n"
        file.write(json_line)
        return'{"ok"}', 200

# Path of file instructions.yaml
file_path = "/usr/local/src/data/instructions.yaml"

@app.route('/instructions', methods=['GET'])
def return_instructions():
    if os.path.exists(file_path):
        # Convert to json and send
        with open(file_path, 'r') as file:
            yaml_content = yaml.safe_load(file)

        os.remove(file_path)
        return yaml_content
    else:
        return jsonify(error="File instructions.yaml does not exist"), 404

# Room-mapping endpoint: el ESP32 (v2.11+) POSTea el resultado de `room_map`
@app.route('/roommap', methods=['POST'])
def roommap():
    data = request.get_json()
    if not data:
        return jsonify(error="no json"), 400
    stamp = time.strftime("%Y%m%d-%H%M%S")
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', 'roommap_{}.json'.format(stamp))
    with open(path, 'w') as f:
        json.dump(data, f, indent=1)
    print("roommap saved:", path, flush=True)
    return jsonify(ok=True, file=path), 200

# Firmware OTA endpoint: el ESP32 (2.2-robust) descarga /firmware/main.py
# 2026-12-23: serve the minified build when available — the ESP32 heap is tight
# after hours of uptime and the 32 KB download/compile kept failing silently.
@app.route('/firmware/version')
def serve_firmware_version():
    # v2.20: plain-text version so the ESP32 can compare at boot without
    # downloading the whole source (boot_ota_check in main.py).
    fw = os.path.join(SERVER_DIR, 'firmware', 'main.py')
    try:
        with open(fw) as f:
            for line in f:
                if line.startswith('FIRMWARE_VERSION ='):
                    ver = line.split('"')[1]
                    return app.response_class(ver, mimetype='text/plain')
    except Exception:
        pass
    return app.response_class('', mimetype='text/plain'), 404


@app.route('/firmware/main.py')
def serve_firmware():
    fw_min = os.path.join(SERVER_DIR, 'firmware', 'main.min.py')
    fw = os.path.join(SERVER_DIR, 'firmware', 'main.py')
    path = fw_min if os.path.exists(fw_min) else fw
    if not os.path.exists(path):
        return jsonify(error="no firmware available"), 404
    return send_file(path, mimetype='text/x-python')

if __name__ == '__main__':
    # Create directory if not exists
    os.makedirs(os.path.dirname(EVENTS_FILE), exist_ok=True)

    app.run(host='0.0.0.0', port=5000, debug=True)
