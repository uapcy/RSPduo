
import socket
import json
import os
import time
from collections import deque
from datetime import datetime
import threading
import math

# === CONFIGURATION ===
PORT = 5052
FPS = 60
PRE_EVENT_SEC = 20
POST_EVENT_SEC = 20
BUFFER_SIZE = FPS * (PRE_EVENT_SEC + POST_EVENT_SEC)
RECORDINGS_DIR = "recordings"
CONFIG_FILE = "PRadar3.json"

# === LOAD CONFIGURATION THRESHOLDS ===
def load_thresholds():
    try:
        with open(CONFIG_FILE, "r") as f:
            config = json.load(f)
        rt = config.get("recording_thresholds", {})
        velocity_kmh = rt.get("velocity_threshold_kmh", 72.0)
        confidence_threshold = rt.get("confidence_threshold", 0.5)
        angle_threshold_deg = rt.get("angle_threshold_deg", 5.0)
        altitude_drop_m = rt.get("altitude_drop_m", 100.0)
        return velocity_kmh, confidence_threshold, angle_threshold_deg, altitude_drop_m
    except Exception as e:
        print(f"[WARN] Failed to load thresholds from config: {e}")
        return 72.0, 0.5, 5.0, 100.0

VEL_KMH_THRESH, CONF_THRESH, ANGLE_THRESH, ALT_DROP_THRESH = load_thresholds()

# === BUFFER ===
data_buffer = deque(maxlen=BUFFER_SIZE)
recording = False
post_trigger_count = 0
lock = threading.Lock()
last_altitudes = {}

def check_trigger(data):
    try:
        for target in data.get("targets", []):
            v = target.get("velocity", 0.0) * 3.6  # m/s to km/h
            c = target.get("confidence", 0.0)
            a = abs(target.get("angle_change", 0.0))
            alt = target.get("altitude", 0.0)
            tid = f"{target.get('latitude', 0):.4f},{target.get('longitude', 0):.4f}"

            alt_drop_triggered = False
            if tid in last_altitudes:
                delta_alt = last_altitudes[tid] - alt
                if delta_alt > ALT_DROP_THRESH:
                    alt_drop_triggered = True
                    print(f"[TRIGGER] Altitude drop: {delta_alt:.1f} m")
            last_altitudes[tid] = alt

            if v > VEL_KMH_THRESH or c > CONF_THRESH or a > ANGLE_THRESH or alt_drop_triggered:
                print(f"[TRIGGER] Velocity: {v:.1f} km/h | Confidence: {c:.2f} | Angle: {a:.1f} | Alt: {alt:.1f}")
                return True
    except Exception as e:
        print(f"[ERROR] Trigger check failed: {e}")
    return False

def save_event(data_deque):
    if not os.path.exists(RECORDINGS_DIR):
        os.makedirs(RECORDINGS_DIR)
    now = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(RECORDINGS_DIR, f"event_{now}.json")
    try:
        with open(path, "w") as f:
            json.dump(list(data_deque), f, indent=2)
        print(f"[OK] Saved event: {path}")
    except Exception as e:
        print(f"[ERROR] Failed to save event: {e}")

def handle_connection(conn):
    global recording, post_trigger_count
    f = conn.makefile()
    print("[INFO] Connection established on port 5052")
    while True:
        line = f.readline()
        if not line:
            print("[INFO] Connection closed by sender.")
            break
        try:
            data = json.loads(line.strip())
            with lock:
                data_buffer.append(data)
                if recording:
                    post_trigger_count += 1
                    if post_trigger_count >= POST_EVENT_SEC * FPS:
                        save_event(data_buffer)
                        recording = False
                        post_trigger_count = 0
                else:
                    if check_trigger(data):
                        recording = True
                        post_trigger_count = 0
                        print("[INFO] Triggered. Capturing event...")
        except Exception as e:
            print(f"[WARN] Invalid data: {e}")
            continue

def main():
    print("=== SDRdata3.py Recorder (with altitude drop trigger) ===")
    print(f"Listening on port {PORT} for PRadar3.exe...")
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", PORT))
    server.listen(1)
    while True:
        conn, _ = server.accept()
        thread = threading.Thread(target=handle_connection, args=(conn,), daemon=True)
        thread.start()

if __name__ == "__main__":
    main()
