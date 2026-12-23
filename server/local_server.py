import sys, os
SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SERVER_DIR)
import sensors
DATA = os.path.join(SERVER_DIR, 'data')
os.makedirs(DATA, exist_ok=True)
sensors.EVENTS_FILE = os.path.join(DATA, 'event.log')
sensors.file_path   = os.path.join(DATA, 'instructions.yaml')
if __name__ == '__main__':
    print("vikare local server on 0.0.0.0:5001", flush=True)
    print("data dir:", DATA, flush=True)
    sensors.app.run(host='0.0.0.0', port=5001, debug=False)
