# RSPduo
# AI-Assisted Multistatic Passive Radar System (PRadar)

This repository contains the complete source code, binaries, and visualization tools for a low-cost, AI-assisted multistatic passive radar system. 
It utilizes SDRplay RSPduo devices to process ambient FM radio signals (87.8–101.4 MHz) for real-time detection, tracking, and geolocation of airborne targets.

**Key Features:**
*   **Multistatic Coherent Processing:** Uses 3 synchronized SDRplay RSPduo devices (6 coherent channels) for high-resolution Direction of Arrival (DOA) estimation via the MUSIC algorithm.
*   **Advanced Signal Processing:** Implements OS-CFAR detection and Unscented Kalman Filter (UKF) for robust target tracking.
*   **Dual Operation Modes:** Includes both a **Real Hardware Mode** (requires physical SDRs) and a **Simulation Mode** (runs entirely on generated data for testing).
*   **Comprehensive Visualization Suite:** Includes multiple Python scripts for real-time mapping, diagnostics, and signal analysis.
*   **Event Recording:** Automatically records detection events based on configurable triggers (velocity, confidence, etc.) for offline playback.

---

## 📁 Repository Contents

Here is the breakdown of the files included in this folder:

| File Name | Type | Description |
| :--- | :--- | :--- |
| **`PR2.5e.c`** | C Source Code | The main real-time processing engine for the radar (Hardware Mode). |
| **`Sim3_1.c`** | C Source Code | The simulation engine (an evolution of PR2.5e). Generates fake radar data internally. |
| **`PR1-6.json`** | Configuration | The central configuration file containing antenna positions, transmitter coordinates, sample rates, and UKF noise matrices. |
| **`PR2.5e.exe`** | Binary | Compiled executable for real SDRplay hardware. |
| **`Sim3_1.exe`** | Binary | Compiled executable for testing in simulation mode (no hardware required). |
| **`PRadar.py`** | Python Script | Main frontend visualizer. Plots detected targets on a map of Cyprus with velocity/altitude graphs. |
| **`SDRdetect.py`** | Python Script | Diagnostic tool. Displays raw per-SDR detections, SNR, and FFT power spectra. |
| **`PRgraphs.py`** | Python Script | Advanced signal dashboard. Shows the Ambiguity Map (Range-Doppler), MUSIC Spectrum, and target velocities. |
| **`SDRdata.py`** | Python Script | Event recorder. Automatically logs detections that exceed defined thresholds (speed, angle, confidence) into JSON files. |
| **`cjson.dll`** | DLL Library | Used by the C backend to generate structured JSON data. |
| **`gsl.dll`, `gslcblas.dll`** | DLL Libraries | GNU Scientific Library - required for complex math (matrix operations, UKF, MUSIC). |
| **`libfftw3-3.dll`** | DLL Library | FFTW Library - required for Fast Fourier Transform computations. |
| **`sdrplay_api.dll`** | DLL Library | The hardware driver for SDRplay RSPduo devices (required for `PR2.5e.exe` only). |

> **💡 Note on Python scripts:** The Python scripts act as the visualization frontend. They receive JSON data from the C backend via TCP ports and render everything from raw diagnostics to fully fused geographic target positions. `SDRdata.py` acts as an automatic event logger, while `PRadar.py` provides the primary operator interface.

---

## 🚀 How to Run the System

### Option 1: Simulation Mode (No Hardware Required)
This is the easiest way to test the algorithms. The program generates fake radar data internally.
1.  Ensure all DLLs (`cjson.dll`, `gsl.dll`, `gslcblas.dll`, `libfftw3-3.dll`) are in the same folder as `Sim3_1.exe`.
2.  Double-click `Sim3_1.exe`. It will start sending data to the TCP ports.
3.  Run the Python visualizer corresponding to the data you want to see (e.g., `python PRadar.py`).

### Option 2: Real Hardware Mode (Requires 3 SDRplay RSPduos)
This connects to your physical hardware. 
1.  Plug in your 3 synchronized RSPduo devices.
2.  Ensure `sdrplay_api.dll` is in the folder alongside `PR2.5e.exe`, `PR1-6.json`, and the other DLLs.
3.  Double-click `PR2.5e.exe`. 
4.  Run the Python visualizers (e.g., `python PRadar.py`).

---

## 🔌 Network Ports & Communication

The C backend streams data to connected Python clients using **TCP**. The system uses three separate ports:

| Port Number | Purpose | Target Client |
| :--- | :--- | :--- |
| **`5050`** | Fused, trilateralized target data (Geographic coords, velocity, alerts). | `PRadar.py` |
| **`5051`** | Raw per-SDR detections and signal quality metrics (SNR, FFT). | `SDRdetect.py` |
| **`5052`** | Advanced signal processing metrics (Ambiguity Matrix, MUSIC). | `PRgraphs.py`, `SDRdata.py` |

> **⚠️ Security:** The C program requires an authentication key to connect to these ports. The key is currently hardcoded as `"RadarSecure123"` in the source code.
>  If you are running this on an open network, **change this password** in `PR2.5e.c` and `Sim3_1.c` and recompile.

---

## ⚙️ Configuration (`PR1-6.json`)

This JSON file controls the behavior of the radar. It includes:
*   **`transmitters`**: Lat/Lon/Height/Frequency of the FM radio towers (illuminators).
*   **`sdr_position`**: The physical location of your SDR receiver station.
*   **`signal_processing`**: Sample rate, decimation, and CFAR parameters.
*   **`tracking`**: Process and measurement noise matrices for the Unscented Kalman Filter (UKF).
*   **`trigger_thresholds`**: Criteria for triggering the event recorder in `SDRdata.py`.

> **⚠️ Privacy Warning:** This file contains precise GPS coordinates. Before uploading this code to a public GitHub repository, **replace the `lat` and `lon` coordinates with `0.0`**.

---

## 🛠️ Compilation Instructions (For Developers)

If you want to modify the C code and recompile it, you must install the required dependencies.
The code was compiled using Microsoft Visual C++ (cl.exe) and **vcpkg** on Windows.

### 1. Install Dependencies via vcpkg
You must have [vcpkg](https://vcpkg.io/en/index.html) installed. Run the following commands in your vcpkg directory:
```cmd
vcpkg install gsl:x64-windows
vcpkg install cjson:x64-windows
vcpkg install fftw3:x64-windows
2. Install the SDRplay API
Download and install the SDRplay API from the official SDRplay website. Default installation path is usually c:\Program Files\SDRplay\API.

3. Compile Command
Run this command from the folder containing your .c file.

(Note: Adjust the paths below to match your specific vcpkg and SDRplay installation directories!)

cmd

cl /nologo /W4 /Ox /TC /D_CRT_SECURE_NO_WARNINGS /I"C:\vcpkg\packages\gsl_x64-windows\include" /I
"C:\vcpkg\packages\cjson_x64-windows\include" /I"C:\vcpkg\packages\fftw3_x64-windows\include" /I
"c:\Program Files\SDRplay\API\inc" PR2.5e.c /link /LIBPATH:"C:\vcpkg\packages\gsl_x64-windows\lib" /
LIBPATH:"C:\vcpkg\packages\cjson_x64-windows\lib" /LIBPATH:"C:\vcpkg\packages\fftw3_x64-windows\lib" /
LIBPATH:"c:\Program Files\SDRplay\API\x64" gsl.lib gslcblas.lib cjson.lib fftw3.lib sdrplay_api.lib ws2_32.lib /OUT:PR2.5e.exe


