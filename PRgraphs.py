import socket
import json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import threading
import time
from collections import deque

# --- CONFIGURATION ---
HOST = '127.0.0.1'
PORT = 5051
RECONNECT_DELAY_S = 3.0

# --- Physical & Plotting Constants (match your C code) ---
SAMPLE_RATE = 6000000.0
DECIMATION_FACTOR = 10
DOPPLERS = 64
LAGS = 256
C = 299792458.0
MAX_CHANNELS = 6
DIAGNOSTIC_HISTORY = 50 # Number of points to show in signal history

# --- Global State for Threading ---
exit_flag = False
data_queue = deque(maxlen=5)
diagnostic_data = {
    'timestamps': deque(maxlen=DIAGNOSTIC_HISTORY),
    'signal_strength': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
    'snr': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
}

# --- Plot Initialization (2x2 Grid) ---
fig = plt.figure(figsize=(20, 12))
fig.suptitle("Passive Radar Live Dashboard", fontsize=16)

gs = gridspec.GridSpec(2, 2, figure=fig, hspace=0.4, wspace=0.3)
ax_rd = fig.add_subplot(gs[0, 0])
ax_music = fig.add_subplot(gs[0, 1], projection='3d')
ax_signal = fig.add_subplot(gs[1, 0])
ax_ukf = fig.add_subplot(gs[1, 1])


# --- Helper Functions ---
def km_formatter(x, pos):
    """Formatter for Range axis in kilometers"""
    effective_sample_rate = SAMPLE_RATE / DECIMATION_FACTOR
    range_m = (x * C) / (2.0 * effective_sample_rate)
    return f'{range_m / 1000:.1f}'

def mhz_formatter(x, pos):
    """Formatter for Doppler axis in Megahertz"""
    effective_sample_rate = SAMPLE_RATE / DECIMATION_FACTOR
    doppler_freq_resolution = effective_sample_rate / DOPPLERS
    doppler_shift_hz = (x - (DOPPLERS / 2.0)) * doppler_freq_resolution
    return f'{doppler_shift_hz / 1e6:.3f}'

def latlon_to_xy_km(lat, lon, ref_lat, ref_lon):
    """Converts lat/lon to local XY in kilometers."""
    R = 6371.0  # Earth radius in kilometers
    x = (lon - ref_lon) * np.pi/180 * R * np.cos(ref_lat * np.pi/180)
    y = (lat - ref_lat) * np.pi/180 * R
    return x, y

# --- Plotting Functions ---
def plot_range_doppler(ax, data):
    ax.clear()
    ax.set_title("Range-Doppler Map")
    if not data:
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return

    matrix = np.array(data)
    matrix_log = 10 * np.log10(matrix + 1e-9)
    im = ax.imshow(matrix_log, aspect='auto', cmap='viridis', origin='lower')
    ax.set_xlabel("Doppler (MHz)")
    ax.set_ylabel("Range (km)")
    ax.xaxis.set_major_formatter(FuncFormatter(mhz_formatter))
    ax.yaxis.set_major_formatter(FuncFormatter(km_formatter))

    if not hasattr(ax, 'colorbar_rd'):
        ax.colorbar_rd = fig.colorbar(im, ax=ax, label="Power (dB)", shrink=0.8)
    else:
        ax.colorbar_rd.mappable.set_clim(vmin=matrix_log.min(), vmax=matrix_log.max())
        ax.colorbar_rd.update_normal(im)

def plot_music_spectrum(ax, az_spec, el_spec):
    ax.clear()
    ax.set_title("MUSIC Pseudospectrum (3D)")
    if not az_spec or not el_spec:
        ax.text2D(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return

    azimuths = np.arange(len(az_spec))
    elevations = np.arange(len(el_spec))
    az_grid, el_grid = np.meshgrid(azimuths, elevations)
    pseudospectrum = np.outer(np.array(el_spec), np.array(az_spec))
    pseudospectrum_db = 10 * np.log10(pseudospectrum + 1e-9)

    ax.plot_surface(az_grid, el_grid, pseudospectrum_db, cmap='viridis', rstride=5, cstride=5)
    ax.set_xlabel("\nAzimuth (deg)", linespacing=2.5)
    ax.set_ylabel("\nElevation (deg)", linespacing=2.5)
    ax.set_zlabel("Pseudospectrum (dB)")
    ax.view_init(elev=30, azim=-60)

def plot_ukf_tracks(ax, targets_data):
    ax.clear()
    ax.set_title("UKF Target Tracks (Top-Down View)")
    if not targets_data:
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return
    
    ref_lat = targets_data[0].get('latitude', 0)
    ref_lon = targets_data[0].get('longitude', 0)
    
    all_points_km = []
    for target in targets_data:
        lat = target.get('latitude', 0)
        lon = target.get('longitude', 0)
        x, y = latlon_to_xy_km(lat, lon, ref_lat, ref_lon)
        all_points_km.append((x, y))
    
    all_points_km = np.array(all_points_km)

    if len(all_points_km) > 0:
        median_x = np.median(all_points_km[:, 0])
        median_y = np.median(all_points_km[:, 1])
    else:
        median_x, median_y = 0, 0

    reasonable_distance_km = 500
    filtered_points = []
    for x, y in all_points_km:
        dist_from_median = np.sqrt((x - median_x)**2 + (y - median_y)**2)
        if dist_from_median < reasonable_distance_km:
            filtered_points.append((x, y))

    if not filtered_points:
        ax.text(0.5, 0.5, "No valid targets in view", ha='center', va='center', transform=ax.transAxes)
        return
        
    filtered_points = np.array(filtered_points)
    x_coords = filtered_points[:, 0]
    y_coords = filtered_points[:, 1]

    ax.scatter(x_coords, y_coords, c='blue', label='Detections')
    ax.set_xlabel("X Position (km)")
    ax.set_ylabel("Y Position (km)")
    ax.grid(True)
    ax.set_aspect('equal', adjustable='box')
    ax.legend()
    ax.xaxis.set_major_formatter(FuncFormatter(lambda x, p: f'{x:.1f}'))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda x, p: f'{x:.1f}'))
    plt.setp(ax.get_xticklabels(), rotation=30, ha='right')

def plot_signal_quality(ax, metrics_data):
    ax.clear()
    ax.set_title(f"Signal Quality (dB) - {time.strftime('%H:%M:%S')}")
    if not metrics_data:
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return

    diagnostic_data['timestamps'].append(time.time())
    colors = plt.cm.get_cmap('tab10', MAX_CHANNELS)
    
    for i, metric in enumerate(metrics_data[:MAX_CHANNELS]):
        diagnostic_data['signal_strength'][i].append(metric.get('signal_strength', 0))
        diagnostic_data['snr'][i].append(metric.get('snr', 0))
        time_vals = list(diagnostic_data['timestamps'])[-len(diagnostic_data['snr'][i]):]
        ax.plot(time_vals, list(diagnostic_data['signal_strength'][i]), '-', color=colors(i), label=f"Sig Ch{i+1}")
        ax.plot(time_vals, list(diagnostic_data['snr'][i]), '--', color=colors(i), label=f"SNR Ch{i+1}")

    if any(any(q) for q in diagnostic_data['snr']): # Check if there is any data to plot
        ax.legend(fontsize='small', loc='upper left')
    ax.grid(True)
    ax.set_xlabel("Time")
    ax.set_ylabel("Power (dB)")


# --- Networking Thread ---
def client_thread_func():
    global exit_flag
    while not exit_flag:
        try:
            fig.suptitle("Connecting to C Program...", color='orange', fontsize=16)
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                fig.suptitle(f"Connected to C Program on port {PORT}", color="green", fontsize=16)
                
                buffer = ""
                while not exit_flag:
                    data = sock.recv(8192).decode('utf-8')
                    if not data: break
                    
                    buffer += data
                    while '\n' in buffer:
                        message, buffer = buffer.split('\n', 1)
                        if message:
                            try:
                                json_data = json.loads(message)
                                data_queue.append(json_data)
                            except json.JSONDecodeError:
                                print(f"[WARN] Invalid JSON: {message[:100]}...")
        except Exception as e:
            print(f"Network error: {e}")
        finally:
            if not exit_flag:
                fig.suptitle(f"Connection Lost. Retrying...", color='red', fontsize=16)
                time.sleep(RECONNECT_DELAY_S)

# --- Main Plotting Loop ---
def update_plots(frame):
    if not data_queue: return

    json_data = data_queue.popleft()
    plot_range_doppler(ax_rd, json_data.get("ambiguity_matrix"))
    plot_music_spectrum(ax_music, json_data.get("azimuth_spectrum"), json_data.get("elevation_spectrum"))
    plot_signal_quality(ax_signal, json_data.get("signal_metrics"))
    plot_ukf_tracks(ax_ukf, json_data.get("targets"))

    fig.tight_layout(rect=[0, 0, 1, 0.95])

def main():
    print("=== Passive Radar Live Dashboard ===")
    network_thread = threading.Thread(target=client_thread_func, daemon=True)
    network_thread.start()
    ani = FuncAnimation(fig, update_plots, interval=200, cache_frame_data=False)
    plt.show()
    
    global exit_flag
    exit_flag = True
    print("Shutting down...")

if __name__ == '__main__':
    main()