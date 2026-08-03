# SDRdetect3.py — Complete Passive Radar Visualizer
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import socket
import json
import os
import threading
import time
from collections import deque
from datetime import datetime
import sys
import keyboard
import math
from collections import defaultdict

# Configuration
MAP_IMAGE = "cyprus_map.png"
LON_LEFT, LON_RIGHT = 32.2, 34.7
LAT_BOTTOM, LAT_TOP = 34.5, 35.8
PORT = 5051  # Must match PRadar3.c's SDRDETECT_PORT
MAX_TRAIL_LENGTH = 50
DIAGNOSTIC_HISTORY = 30
RECONNECT_DELAY = 1.0  # Seconds between connection attempts
MAX_DEVICES = 3  # Maximum number of SDR devices to display
NUM_TARGETS = 7  # Number of target tracks to maintain

# Global exit flag
exit_flag = False
connection_active = False

# Setup figure
plt.ion()
fig = plt.figure(figsize=(20, 8), facecolor='white')
# fig.suptitle removed to maximize space
gs = gridspec.GridSpec(
    3, 3,
    figure=fig,
    hspace=0.1,
    wspace=0.3,
    top=0.96,
    bottom=0.08,
    left=0.08,
    right=0.92
)

# Create axes
ax1 = fig.add_subplot(gs[0:2, 0])
ax2 = fig.add_subplot(gs[0:2, 1])
ax3 = fig.add_subplot(gs[0:2, 2])
ax_signal = fig.add_subplot(gs[2, 0])
ax_spectrum = fig.add_subplot(gs[2, 1])
ax_doppler = fig.add_subplot(gs[2, 2])

# Initialize data structures
data_queue = deque(maxlen=10)
diagnostic_data = {
    'timestamps': deque(maxlen=DIAGNOSTIC_HISTORY),
    'signal_strength': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_DEVICES)],
    'snr': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_DEVICES)],
    'doppler_history': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_DEVICES)]
}

# Setup map displays
for i, ax in enumerate([ax1, ax2, ax3]):
    ax.set_title(f"SDR {i+1}")
    ax.set_xlim(LON_LEFT, LON_RIGHT)
    ax.set_ylim(LAT_BOTTOM, LAT_TOP)
    ax.grid(True)
    if os.path.exists(MAP_IMAGE):
        try:
            img = mpimg.imread(MAP_IMAGE)
            ax.imshow(img, extent=[LON_LEFT, LON_RIGHT, LAT_BOTTOM, LAT_TOP], aspect='equal')
        except Exception as e:
            print(f"Warning: Could not load map image - {str(e)}")
    
    try:
        with open("PRadar2.json") as f:
            config = json.load(f)
        for tx in config["transmitters"]:
            ax.plot(tx["lon"], tx["lat"], 'b^', markersize=8, label='TX' if i==0 else "")
        sdr = config["sdr_position"]
        ax.plot(sdr["lon"], sdr["lat"], 'bs', markersize=5, label='SDR' if i==0 else "")
        if i == 0:
            ax.legend()
    except Exception as e:
        print(f"[WARN] Could not load or plot config: {e}")

# Setup diagnostic plots
ax_signal.set_title("Signal Quality (dB)")
ax_signal.grid(True)
ax_spectrum.set_title("Frequency Spectrum")
ax_spectrum.grid(True)
ax_doppler.set_title("Doppler Shift (m/s)")
ax_doppler.grid(True)

# Target tracking elements
target_dots = [[ax.plot([], [], 'o', color=c, markersize=8, alpha=0.7)[0] 
              for c in ['r','g','b','m','c','y','k']] 
              for ax in [ax1, ax2, ax3]]
target_labels = [[ax.text(0, 0, '', fontsize=8, bbox=dict(facecolor='white', alpha=0.5)) 
                for _ in range(NUM_TARGETS)] 
                for ax in [ax1, ax2, ax3]]
target_trails = [[[] for _ in range(NUM_TARGETS)] for _ in range(3)]
trail_lines = [[ax.plot([], [], color=c, alpha=0.5, linewidth=1)[0] 
              for c in ['r','g','b','m','c','y','k']] 
              for ax in [ax1, ax2, ax3]]

def quit_program():
    global exit_flag
    print("\n[EXIT] Quitting program by user request.")
    exit_flag = True
    plt.close('all')
    os._exit(0)

keyboard.add_hotkey('q', quit_program)

class ConnectionHandler:
    def __init__(self):
        self.running = True
        self.conn = None
        self.sock = None
        self.conn_file = None
        
    def start(self):
        threading.Thread(target=self._connection_loop, daemon=True).start()
        
    def stop(self):
        self.running = False
        if self.conn:
            try:
                self.conn.shutdown(socket.SHUT_RDWR)
                self.conn.close()
            except:
                pass
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
            
    def _connection_loop(self):
        global connection_active
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', PORT))
        self.sock.listen(5)
        
        while self.running and not exit_flag:
            try:
                print(f"[INFO] Waiting for PRadar3.exe on port {PORT}...")
                self.conn, addr = self.sock.accept()
                print(f"✅ Connected to PRadar3.exe!")
                self.conn_file = self.conn.makefile()
                connection_active = True
                print("[INFO] Connection established with PRadar3.exe")
                fig.suptitle("PRadar3.exe Connected - Receiving Data", color="green")
                self._handle_connection()
                
            except Exception as e:
                if not exit_flag:
                    print(f"[ERROR] Connection error: {str(e)}")
                    time.sleep(RECONNECT_DELAY)
            finally:
                if connection_active:
                    print("[WARN] PRadar3.exe connection lost")
                connection_active = False
                if self.conn:
                    try:
                        self.conn.close()
                    except:
                        pass
                    self.conn = None
                if self.conn_file:
                    try:
                        self.conn_file.close()
                    except:
                        pass
                    self.conn_file = None
                if not exit_flag:
                    fig.suptitle("Waiting for PRadar3.exe to connect...", color='orange')
                    print("[INFO] Connection closed, waiting for new connection...")
                
    def _handle_connection(self):
        global connection_active
        while self.running and not exit_flag and connection_active:
            try:
                line = self.conn_file.readline()
                if not line:
                    print("[INFO] Connection closed by PRadar3.exe")
                    break
                    
                try:
                    data = json.loads(line.strip())
                    
                    if not isinstance(data, dict):
                        print(f"[WARN] Invalid message format (not dict): {line[:50]}...")
                        continue
                        
                    required_fields = ['sdr1', 'sdr2', 'sdr3', 'signal_metrics']
                    if not all(field in data for field in required_fields):
                        print(f"[WARN] Missing required fields in message")
                        continue
                        
                    if not isinstance(data['signal_metrics'], list) or len(data['signal_metrics']) < 1:
                        print("[WARN] Invalid signal metrics format")
                        continue
                        
                    data_queue.append(data)
                    pass
                    
                    if len(data_queue) % 10 == 0:
                        print(f"[DATA] Update #{len(data_queue)} - {len(data.get('sdr1', []))} targets")

                except json.JSONDecodeError:
                    print(f"[WARN] Invalid JSON received: {line.strip()}")
                    pass
                               
                except Exception as e:
                    print(f"[WARN] Error processing data: {e}")
                    continue
            except Exception as e:
                print(f"[ERROR] Outer handler exception: {e}")
                break

        # This blank line is crucial to end the method definition



def update_diagnostic_graphs(data):
    if not data.get('signal_metrics'):
        print("[WARN] No signal metrics in data")
        return

    t = time.time()
    metrics = data['signal_metrics']

    diagnostic_data['timestamps'].append(t)

    if len(metrics) != len(diagnostic_data['signal_strength']):
        diagnostic_data['signal_strength'] = [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_DEVICES)]
        diagnostic_data['snr'] = [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_DEVICES)]

    for i, metric in enumerate(metrics[:MAX_DEVICES]):
        try:
            signal_db = float(metric['signal_strength'])
            snr_db = float(metric['snr'])

            diagnostic_data['signal_strength'][i].append(signal_db)
            diagnostic_data['snr'][i].append(snr_db)
        except (KeyError, ValueError) as e:
            print(f"[WARN] Invalid metrics for device {i}: {e}")
            diagnostic_data['signal_strength'][i].append(None)
            diagnostic_data['snr'][i].append(None)

    ax_signal.clear()
    ax_signal.set_title(f"Signal Quality (dB) - Last: {time.strftime('%H:%M:%S')}")
    colors = ['b', 'g', 'r']
    for i in range(MAX_DEVICES):
        sig_vals = list(diagnostic_data['signal_strength'][i])
        snr_vals = list(diagnostic_data['snr'][i])
        time_vals = list(diagnostic_data['timestamps'])[:len(sig_vals)]

        ax_signal.plot(time_vals, sig_vals, '-', color=colors[i], label=f"Signal SDR {i+1}")
        ax_signal.plot(time_vals, snr_vals, '--', color=colors[i], label=f"SNR SDR {i+1}")

    ax_signal.legend()
    ax_signal.grid(True)

    # Doppler calculation
    for i, metric in enumerate(metrics[:MAX_DEVICES]):
        try:
            spectrum = metric['spectrum']
            if not isinstance(spectrum, list) or len(spectrum) < 2:
                continue
            N = len(spectrum)
            delta_f = 6000000 / N
            peak_bin = max(range(N), key=lambda k: spectrum[k])
            freq_offset = (peak_bin - N // 2) * delta_f
            doppler = (freq_offset * 299792458.0) / (2 * 100000000.0)
            diagnostic_data['doppler_history'][i].append(doppler)
        except Exception as e:
            print(f"[WARN] Doppler calc failed for SDR {i+1}: {e}")
            diagnostic_data['doppler_history'][i].append(0)

    ax_doppler.clear()
    ax_doppler.set_title("Doppler Shift (m/s)")
    colors = ['b', 'g', 'r']
    for i in range(MAX_DEVICES):
        vals = list(diagnostic_data['doppler_history'][i])
        tvals = list(diagnostic_data['timestamps'])[:len(vals)]
        ax_doppler.plot(tvals, vals, '-', color=colors[i], label=f"SDR {i+1}")
    ax_doppler.legend()
    ax_doppler.grid(True)




def update(frame):

    if exit_flag:
        return []
    
    if not connection_active:
        fig.suptitle("Connection lost - reconnecting...", color='red')
        return []
    
    if not data_queue:
        fig.suptitle("Waiting for data...", color='orange')
        return []
    
    try:
        data = data_queue[-1]
        update_diagnostic_graphs(data)
        
        artists = []
        for sdr_idx in range(3):
            for i in range(NUM_TARGETS):
                target_dots[sdr_idx][i].set_data([], [])
                target_labels[sdr_idx][i].set_text('')
                trail_lines[sdr_idx][i].set_data([], [])
        
        for sdr_idx in range(3):
            key = f'sdr{sdr_idx+1}'
            targets = data.get(key, [])
            for i, target in enumerate(targets[:NUM_TARGETS]):
                try:
                    lon = float(target['longitude'])
                    lat = float(target['latitude'])
                    conf = float(target.get('confidence', 0))
                    
                    if LON_LEFT <= lon <= LON_RIGHT and LAT_BOTTOM <= lat <= LAT_TOP:
                        target_dots[sdr_idx][i].set_data([lon], [lat])
                        target_labels[sdr_idx][i].set_position((lon, lat))
                        target_labels[sdr_idx][i].set_text(
                            f"T{i+1}\nLat: {lat:.4f}\nLon: {lon:.4f}\nConf: {conf:.2f}"
                        )
                        
                        if target_trails[sdr_idx][i]:
                            target_trails[sdr_idx][i].append((lon, lat))
                            if len(target_trails[sdr_idx][i]) > MAX_TRAIL_LENGTH:
                                target_trails[sdr_idx][i].pop(0)
                        else:
                            target_trails[sdr_idx][i] = [(lon, lat)]
                        
                        lons, lats = zip(*target_trails[sdr_idx][i]) if target_trails[sdr_idx][i] else ([], [])
                        trail_lines[sdr_idx][i].set_data(lons, lats)
                        
                        artists.extend([
                            target_dots[sdr_idx][i],
                            target_labels[sdr_idx][i],
                            trail_lines[sdr_idx][i]
                        ])
                
                except (KeyError, ValueError) as e:
                    print(f"[WARN] Invalid target data for SDR{sdr_idx+1} T{i+1}: {e}")
                    continue
        
        if 'signal_metrics' in data:
            ax_spectrum.clear()
            ax_spectrum.set_title(f"Frequency Spectrum - {time.strftime('%H:%M:%S')}")
            colors = ['b', 'g', 'r']
            
            for i, metric in enumerate(data['signal_metrics'][:MAX_DEVICES]):
                print(f"[DEBUG] SDR {i+1} spectrum length: {len(metric.get('spectrum', []))}")
                try:
                    spectrum = metric['spectrum']
                    if not isinstance(spectrum, list) or len(spectrum) < 2:
                        continue
                        
                    spectrum_db = [20*math.log10(max(val, 1e-12)) for val in spectrum]
                    line, = ax_spectrum.plot(spectrum_db, color=colors[i], label=f"SDR {i+1}", alpha=0.7)
                    peak_x = spectrum_db.index(max(spectrum_db))
                    peak_y = max(spectrum_db)
                    peak = ax_spectrum.plot([peak_x], [peak_y], 'o', color=colors[i], markersize=5)

                    artists.extend([line, peak[0]])
                except Exception as e:
                    print(f"[WARN] Failed to plot spectrum for SDR {i+1}: {e}")
            
            ax_spectrum.legend()
            ax_spectrum.set_xlabel("Frequency Bin")
            ax_spectrum.set_ylabel("Amplitude (dB)")
            ax_spectrum.grid(True, which='both', linestyle='--', alpha=0.5)
        
        return artists
    
    except Exception as e:
        print(f"[ERROR] Update failed: {e}")
        return []

def main():
    global exit_flag
    print("=== SDRdetect3 Passive Radar Visualizer ===")
    print(f"Listening on port {PORT} for PRadar3.exe data...")
    print("Press 'q' to quit at any time")
    
    conn_handler = ConnectionHandler()
    conn_handler.start()
    
    try:
        ani = FuncAnimation(
            fig, 
            update, 
            interval=100, 
            blit=False,
            cache_frame_data=False,
            save_count=10
        )
        plt.show(block=True)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"[ERROR] Main loop error: {str(e)}")
    finally:
        exit_flag = True
        conn_handler.stop()
        plt.close('all')
        sys.exit(0)

if __name__ == "__main__":
    main()