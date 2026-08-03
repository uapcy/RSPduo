// PR2.5gSim.c - Complete Advanced Radar Processing System with fixes

#include <winsock2.h>
#include <ws2tcpip.h>
#include <Windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <process.h>
#include <conio.h>
#include <psapi.h>
#include <stdbool.h>
#include <stdint.h>
#include <fftw3.h>
#include <gsl/gsl_linalg.h>
#include <gsl/gsl_statistics.h>
#include <gsl/gsl_complex.h>
#include <gsl/gsl_complex_math.h>
#include <gsl/gsl_eigen.h>
#include <gsl/gsl_errno.h>
#include <gsl/gsl_matrix.h>
#include "cJSON.h"
#include <stddef.h>
#include <direct.h>
#include <time.h>
#include <stdarg.h>
#include <crtdbg.h>

// Simulation mode control - set to 1 for testing with simulated data
#define SIMULATION_MODE 1

typedef size_t index_t;
#define INDEX_MAX SIZE_MAX

#define MAX_DEVICES 3
int seen[MAX_DEVICES * 2] = {0};
HANDLE threads[MAX_DEVICES];

#define MAX_SAMPLES 1024
#define MAX_LAG 100
#define NUM_STREAMS (MAX_DEVICES * 2)
#define NUM_DOPPLER_BINS 64
#define DECIMATION_FACTOR 10
#define SPEED_OF_LIGHT 299792458.0
#define MAX_TARGETS (50)
#define DOPPLER_FFT_SIZE 1024
#define CFAR_GUARD_CELLS 4
#define CFAR_TRAINING_CELLS 10
#define CFAR_THRESHOLD_DB 12.0
#define MAX_TRACK_AGE_MS 5000
#define PORT_MAIN 5050
#define PORT_DETECT 5051
#define PORT_DATA 5052
#define MAX_HISTORY 100
#define MIN_CONFIDENCE 0.3
#define MUSIC_RESOLUTION 1.0
#define UKF_SIGMA_POINTS 13u 
#define CONFIG_FILE "PR1-6.json"
#define SECRET_KEY "RadarSecure123"
#define REPORT_INTERVAL_MS 30000
static DWORD last_report_time[MAX_DEVICES][2] = {{0}};

int sample_counts[NUM_STREAMS] = {0};
int ambiguity_peaks_per_sdr[MAX_DEVICES][5][2] = {{{0}}};

#define DEBUG_PRINT 1
 
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

char g_exit_reason[256] = "Not exited yet";

typedef struct {
    double lat, lon, height;
} Position;

typedef struct {
    double freq, lat, lon, height;
} Transmitter;

typedef struct {
    double frequency;
    char SerNo[32];
} Device;
Device devices[MAX_DEVICES];

typedef struct {
    bool include_velocity;
    bool include_angle;
    bool include_timestamp;
    bool report_unrealistic_objects;
    int max_targets_per_device;
} TargetOutput;

typedef struct {
    Device dev;
} DeviceContext;

typedef struct {
    int num_antennas;
    double positions[6][3];
    double wavelength;
} AntennaArray;

typedef struct {
    Position sdr_position;
    Transmitter transmitters[MAX_DEVICES];
    TargetOutput target_output;
    AntennaArray antenna_array;
    int sample_rate;
    int decimation_factor;
    int max_samples;
    int cfar_guard_cells;
    int cfar_training_cells;
    double cfar_threshold_db;
    double music_resolution_deg;
    double ukf_process_noise[6];
    double ukf_measurement_noise[3];
    int max_track_age_ms;
    double min_confidence;
    double min_velocity_kph;
    double altitude_change_m;
    double angle_threshold_deg;
    double c;
} Config;

typedef struct {
    double range;
    double velocity;
    double azimuth;
    double elevation;
    double snr;
    double altitude;
    double confidence;
    DWORD last_update;
    double prev_azimuth;
    double prev_altitude;
} TrackedTarget;

typedef struct {
    double range_bins[2 * MAX_SAMPLES];
    double doppler_bins[DOPPLER_FFT_SIZE];
    double noise_floor;
} RangeDopplerMap;

typedef struct {
    double x[6];
    double P[6][6];
    double Q[6][6];
    double R[3][3];
    double weights_mean[UKF_SIGMA_POINTS];
    double weights_cov[UKF_SIGMA_POINTS];
} UKF;

typedef struct {
    int deviceIndex;
    char SerNo[32];
    double frequency;
    double sample_rate;
} SimulatedDevice;

typedef struct {
    double latitude;
    double longitude;
    double altitude;
    double velocity;
    double heading;
    double confidence;
    char source[16];
} TargetPosition;

typedef struct {
    double signal_strength;
    double snr;
    double phase_stability;
    double fft_magnitude[MAX_SAMPLES];
    double avg_power;
    double peak_power;
    double noise_floor;
} SignalMetrics;

double compute_confidence_score(int sdr_index, int lag_bin, int doppler_bin);

void log_error(const char *message, ...);
void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, 
                       double distance_m, double *out_lat, double *out_lon);
void fallback_target_estimation(SimulatedDevice ctxs[MAX_DEVICES]);
void save_ambiguity_matrix_to_csv(int sdr_index);
unsigned __stdcall SimulatedDeviceThread(void *arg);
Config cfg;
CRITICAL_SECTION cs;
SOCKET sock_main = INVALID_SOCKET;
SOCKET sock_detect = INVALID_SOCKET;
SOCKET sock_data = INVALID_SOCKET;
SOCKET client_main = INVALID_SOCKET;
SOCKET client_detect = INVALID_SOCKET;
SOCKET client_data = INVALID_SOCKET;

short xi_all[MAX_DEVICES * 2][MAX_SAMPLES];
short xq_all[MAX_DEVICES * 2][MAX_SAMPLES];
RangeDopplerMap rd_maps[MAX_DEVICES];
TrackedTarget tracked_targets[MAX_TARGETS];
SimulatedDevice simulated_devices[MAX_DEVICES];

int num_tracked_targets = 0;
volatile bool running = true;

double R_real[NUM_STREAMS][NUM_STREAMS] = {0};
double R_imag[NUM_STREAMS][NUM_STREAMS] = {0};
double R_amp[NUM_STREAMS][NUM_STREAMS] = {0};

double ambiguity_map[MAX_DEVICES][2 * MAX_LAG][NUM_DOPPLER_BINS] = {0};
double ambiguity_imag_map[MAX_DEVICES][2 * MAX_LAG][NUM_DOPPLER_BINS] = {0};
TargetPosition detected_targets[MAX_TARGETS];
int num_detected_targets = 0;
SignalMetrics signal_metrics[MAX_DEVICES];
UKF ukf_trackers[MAX_TARGETS];
double clutter_map[2 * MAX_SAMPLES] = {0};
double learning_rate = 0.05;
double steering_vectors[360][90][6][2];

double deg2rad(double deg) { return deg * M_PI / 180.0; }
double rad2deg(double rad) { return rad * 180.0 / M_PI; }

int compare_doubles(const void *a, const void *b) {
    double diff = *(double*)a - *(double*)b;
    return (diff > 0) ? 1 : ((diff < 0) ? -1 : 0);
}

double bearing_deg(double lat1, double lon1, double lat2, double lon2) {
    lat1 = deg2rad(lat1);
    lon1 = deg2rad(lon1);
    lat2 = deg2rad(lat2);
    lon2 = deg2rad(lon2);
    double y = sin(lon2 - lon1) * cos(lat2);
    double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(lon2 - lon1);
    return fmod(rad2deg(atan2(y, x)) + 360.0, 360.0);
}

void save_ambiguity_peaks_to_csv(int sdr_index, int peak_indices[5][2], int num_peaks) {
    char filename[64];
    sprintf_s(filename, sizeof(filename), "ambiguity_peaks_sdr_%d.csv", sdr_index);

    FILE *file = fopen(filename, "w");
    if (!file) {
        fprintf(stderr, "[ERROR] Cannot open %s for writing\n", filename);
        return;
    }

    fprintf(file, "lag_bin,doppler_bin,confidence_score\n");
    for (int i = 0; i < num_peaks; i++) {
        int lag_bin = peak_indices[i][0];
        int doppler_bin = peak_indices[i][1];
        double score = compute_confidence_score(sdr_index, lag_bin, doppler_bin);
        fprintf(file, "%d,%d,%.3f\n", lag_bin, doppler_bin, score);
    }

    fclose(file);
}

void compute_ambiguity_map(int sdr_index) {
    short* xi_A = xi_all[sdr_index * 2];
    short* xq_A = xq_all[sdr_index * 2];
    short* xi_B = xi_all[sdr_index * 2 + 1];
    short* xq_B = xq_all[sdr_index * 2 + 1];

    for (int lag = -MAX_LAG; lag < MAX_LAG; lag++) {
        for (int doppler = 0; doppler < NUM_DOPPLER_BINS; doppler++) {
            double sum_real = 0.0;
            double sum_imag = 0.0;
            int count = 0;

            for (int n = 0; n < MAX_SAMPLES; n++) {
                int m = n + lag;
                if (m < 0 || m >= MAX_SAMPLES) continue;

                double theta = 2 * M_PI * doppler * n / NUM_DOPPLER_BINS;

                double I1 = xi_A[n];
                double Q1 = xq_A[n];
                double I2 = xi_B[m];
                double Q2 = xq_B[m];

                double corr_real = I1 * I2 + Q1 * Q2;
                double corr_imag = Q1 * I2 - I1 * Q2;

                double rotated_real = corr_real * cos(theta) - corr_imag * sin(theta);
                double rotated_imag = corr_real * sin(theta) + corr_imag * cos(theta);

                sum_real += rotated_real;
                sum_imag += rotated_imag;
                count++;
            }

            double norm_real = (count > 0) ? sum_real / count : 0.0;
            double norm_imag = (count > 0) ? sum_imag / count : 0.0;

            ambiguity_map[sdr_index][lag + MAX_LAG][doppler] = norm_real;
            ambiguity_imag_map[sdr_index][lag + MAX_LAG][doppler] = norm_imag;
        }
    }
}

double compute_confidence_score(int sdr_index, int lag_bin, int doppler_bin) {
    double real = ambiguity_map[sdr_index][lag_bin][doppler_bin];
    double imag = ambiguity_imag_map[sdr_index][lag_bin][doppler_bin];
    double magnitude = sqrt(real * real + imag * imag);
    double phase = atan2(imag, real);
    double sharpness = fabs(cos(phase));
    return magnitude * sharpness;
}

void compute_ambiguity_targets(int sdr_index, int peak_indices[5][2], int *num_peaks) {
    *num_peaks = 0;
    if (sdr_index < 0 || sdr_index >= MAX_DEVICES) return;

    for (int r = 1; r < (2 * MAX_LAG) - 1; r++) {
        for (int c = 1; c < NUM_DOPPLER_BINS - 1; c++) {
            double val = ambiguity_map[sdr_index][r][c];
            if (val > 0.9 &&
                val > ambiguity_map[sdr_index][r-1][c] &&
                val > ambiguity_map[sdr_index][r+1][c] &&
                val > ambiguity_map[sdr_index][r][c-1] &&
                val > ambiguity_map[sdr_index][r][c+1]) {

                if (*num_peaks < 5) {
                    peak_indices[*num_peaks][0] = r;
                    peak_indices[*num_peaks][1] = c;
                    (*num_peaks)++;
                }
            }
        }
    }
}

void geodeticToECEF(double lat, double lon, double height, double *x, double *y, double *z) {
    double a = 6378137.0;
    double e = 8.1819190842622e-2;
    lat = deg2rad(lat);
    lon = deg2rad(lon);
    double N = a / sqrt(1 - e * e * sin(lat) * sin(lat));
    *x = (N + height) * cos(lat) * cos(lon);
    *y = (N + height) * cos(lat) * sin(lon);
    *z = (N * (1 - e * e) + height) * sin(lat);
}

void ecefToGeodetic(double x, double y, double z, double *lat, double *lon, double *height) {
    double a = 6378137.0;
    double e = 8.1819190842622e-2;
    double b = sqrt(a * a * (1 - e * e));
    double ep = sqrt((a * a - b * b) / (b * b));
    double p = sqrt(x * x + y * y);
    double th = atan2(a * z, b * p);
    *lon = atan2(y, x);
    *lat = atan2(z + ep * ep * b * pow(sin(th), 3),
               p - e * e * a * pow(cos(th), 3));
    *height = p / cos(*lat) - a / sqrt(1 - e * e * sin(*lat) * sin(*lat));
    *lat = rad2deg(*lat);
    *lon = rad2deg(*lon);
}

bool all_buffers_ready() {
    for (int i = 0; i < NUM_STREAMS; i++) {
        if (sample_counts[i] < MAX_SAMPLES) return false;
    }
    return true;
}

void check_covariance_matrix(double R[NUM_STREAMS][NUM_STREAMS]) {
    int bad_channels = 0;
    for (int i = 0; i < NUM_STREAMS; ++i) {
        if (fabs(R[i][i] - 1.0) > 1e-3) {
            printf("[WARN] Diagonal element R[%d][%d] = %.6f — potential bad signal or noise.\n", i, i, R[i][i]);
            bad_channels++;
        }
    }
    if (bad_channels > 0) {
        printf("[INFO] Total %d channels with weak or zero signal.\n", bad_channels);
    }
}

bool check_matrix_conditioning(gsl_matrix_complex *R) {
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_complex z = gsl_matrix_complex_get(R, i, j);
            if (!isfinite(GSL_REAL(z)) || !isfinite(GSL_IMAG(z))) {
                log_error("Matrix contains NaN/Inf at [%d][%d]", i, j);
                return false;
            }
        }
    }

    for (int i = 0; i < 6; i++) {
        double diag = gsl_complex_abs(gsl_matrix_complex_get(R, i, i));
        double row_sum = 0.0;
        for (int j = 0; j < 6; j++) {
            if (i != j) {
                row_sum += gsl_complex_abs(gsl_matrix_complex_get(R, i, j));
            }
        }
        if (diag < row_sum * 1e-6) {
            log_error("Matrix is not sufficiently diagonally dominant (row %d)", i);
            return false;
        }
    }

    return true;
}

void compute_target_solution(SimulatedDevice *ctx, int target_idx, int sdr_index) {
    (void)target_idx; 
    int peak_indices[5][2] = {0};
    int num_peaks = 0;
    compute_ambiguity_targets(sdr_index, peak_indices, &num_peaks);

    gsl_matrix *R_real_mat = gsl_matrix_alloc(6, 6);
    gsl_matrix *R_imag_mat = gsl_matrix_alloc(6, 6);
    gsl_eigen_nonsymmv_workspace *w = gsl_eigen_nonsymmv_alloc(6);
    gsl_matrix_complex *evec = gsl_matrix_complex_alloc(6, 6);
    gsl_vector_complex *eval = gsl_vector_complex_alloc(6);
    gsl_matrix_complex *R = gsl_matrix_complex_alloc(6, 6);

    if (!R_real_mat || !R_imag_mat || !w || !evec || !eval || !R) {
        log_error("Failed to allocate GSL matrices/vectors");
        if (R_real_mat) gsl_matrix_free(R_real_mat);
        if (R_imag_mat) gsl_matrix_free(R_imag_mat);
        if (w) gsl_eigen_nonsymmv_free(w);
        if (evec) gsl_matrix_complex_free(evec);
        if (eval) gsl_vector_complex_free(eval);
        if (R) gsl_matrix_complex_free(R);
        return;
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_matrix_set(R_real_mat, i, j, R_real[i][j]);
            gsl_matrix_set(R_imag_mat, i, j, R_imag[i][j]);
            gsl_complex z = gsl_complex_rect(R_real[i][j], R_imag[i][j]);
            gsl_matrix_complex_set(R, i, j, z);
        }
    }

    double trace = 0.0;
    for (int i = 0; i < 6; i++) {
        trace += gsl_matrix_get(R_real_mat, i, i);
    }

    if (!check_matrix_conditioning(R)) {
        log_error("Matrix conditioning check failed - applying regularization");
        double regularization = trace * 0.01 / 6;
        for (int i = 0; i < 6; i++) {
            gsl_matrix_set(R_real_mat, i, i, 
                          gsl_matrix_get(R_real_mat, i, i) + regularization);
        }
    }

    for (int i = 0; i < 5; i++) {
        if (i < num_peaks &&
            peak_indices[i][0] >= 0 && peak_indices[i][0] < 2 * MAX_LAG &&
            peak_indices[i][1] >= 0 && peak_indices[i][1] < NUM_DOPPLER_BINS) {
            ambiguity_peaks_per_sdr[sdr_index][i][0] = peak_indices[i][0];
            ambiguity_peaks_per_sdr[sdr_index][i][1] = peak_indices[i][1];
            
            printf("[AMBIGUITY] SDR %d Peak %d: lag=%d, doppler=%d, confidence=%.3f\n",
                  sdr_index, i, peak_indices[i][0], peak_indices[i][1],
                  compute_confidence_score(sdr_index, peak_indices[i][0], peak_indices[i][1]));
        }
    }

    gsl_matrix_free(R_real_mat);
    gsl_matrix_free(R_imag_mat);
    gsl_eigen_nonsymmv_free(w);
    gsl_matrix_complex_free(evec);
    gsl_vector_complex_free(eval);
    gsl_matrix_complex_free(R);

#if DEBUG_PRINT
    printf("[INFO] SDR %d compute_target_solution complete\n", sdr_index);
#endif
}

void fallback_target_estimation(SimulatedDevice ctxs[MAX_DEVICES]) {
    (void)ctxs;
    printf("[FALLBACK] Estimating targets from peak bins only\n");

    for (int k = 0; k < NUM_STREAMS; k++) {
        if (!seen[k]) continue;
        
        int peak_i = 0;
        int peak_val = abs(xi_all[k][0]) + abs(xq_all[k][0]);
        double sum_power = 0.0;
        double max_power = 0.0;
        
        for (int i = 1; i < MAX_SAMPLES; i++) {
            int mag = abs(xi_all[k][i]) + abs(xq_all[k][i]);
            sum_power += mag * mag;
            if (mag > peak_val) {
                peak_val = mag;
                peak_i = i;
            }
            if (mag * mag > max_power) {
                max_power = mag * mag;
            }
        }
        
        double avg_power = sum_power / MAX_SAMPLES;
        double noise_floor = avg_power - max_power;
        
        int sdr_idx = k / 2;
        signal_metrics[sdr_idx].avg_power = 10 * log10(avg_power + 1e-10);
        signal_metrics[sdr_idx].peak_power = 10 * log10(max_power + 1e-10);
        signal_metrics[sdr_idx].noise_floor = 10 * log10(noise_floor + 1e-10);
        
        printf("  SDR %d Channel %c: Peak sample at %d with magnitude %d (SNR: %.1f dB)\n",
               k / 2, (k % 2 == 0 ? 'A' : 'B'), peak_i, peak_val,
               10 * log10((max_power + 1e-10) / (noise_floor + 1e-10)));
    }
}

void save_ambiguity_matrix_to_csv(int sdr_index) {
    char filename[64];
    sprintf_s(filename, sizeof(filename), "ambiguity_sdr_%d.csv", sdr_index);

    FILE *f = fopen(filename, "w");
    if (!f) {
        printf("[ERROR] Cannot write ambiguity matrix to file: %s\n", filename);
        return;
    }

    for (int r = 0; r < 2 * MAX_LAG; r++) {
        for (int c = 0; c < NUM_DOPPLER_BINS; c++) {
            fprintf(f, "%.4f", ambiguity_map[sdr_index][r][c]);
            if (c < NUM_DOPPLER_BINS - 1) fprintf(f, ",");
        }
        fprintf(f, "\n");
    }

    fclose(f);
    printf("[INFO] Ambiguity matrix saved to: %s\n", filename);
}

void display_tuner_readings(void) {
    printf("\n=== Initial Tuner Readings ===\n");
    for (int i = 0; i < MAX_DEVICES; i++) {
        printf("Device %d (Serial: %s):\n", i + 1, simulated_devices[i].SerNo); 
        printf("  Channel A: %d samples, first I=%d, Q=%d\n", 
               MAX_SAMPLES, xi_all[i * 2][0], xq_all[i * 2][0]);
        printf("  Channel B: %d samples, first I=%d, Q=%d\n", 
               MAX_SAMPLES, xi_all[i * 2 + 1][0], xq_all[i * 2 + 1][0]);

        printf("  Channel A sample values:\n");
        for (int j = 0; j < 10; j++) {
            printf("    [%2d] I=%d\tQ=%d\n", j, xi_all[i * 2][j], xq_all[i * 2][j]);
        }

        printf("  Channel B sample values:\n");
        for (int j = 0; j < 10; j++) {
            printf("    [%2d] I=%d\tQ=%d\n", j, xi_all[i * 2 + 1][j], xq_all[i * 2 + 1][j]);
        }

        printf("  Signal Metrics:\n");
        printf("    Strength: %.2f dB\n", signal_metrics[i].signal_strength);
        printf("    SNR: %.2f dB\n", signal_metrics[i].snr);
        printf("    Phase Stability: %.2f\n", signal_metrics[i].phase_stability);
        printf("    Avg Power: %.2f dB\n", signal_metrics[i].avg_power);
        printf("    Peak Power: %.2f dB\n", signal_metrics[i].peak_power);
        printf("    Noise Floor: %.2f dB\n", signal_metrics[i].noise_floor);
    }
    printf("=============================\n\n");
}

void log_error(const char *message, ...) {
    va_list args;
    va_start(args, message);
    
    SYSTEMTIME st;
    GetLocalTime(&st);
    printf("[%02d:%02d:%02d.%03d] ERROR: ", 
           st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    vprintf(message, args);
    printf("\n");
    
    va_end(args);
}

void EmergencyLog(const char* message) {
    FILE* f = fopen("crash.log", "a");
    if (f) {
        SYSTEMTIME st;
        GetLocalTime(&st);
        fprintf(f, "[%02d:%02d:%02d] %s\n", 
               st.wHour, st.wMinute, st.wSecond, message);
        fclose(f);
    }
}

bool authenticate_client(SOCKET client) {
    char buffer[256];
    int bytes_received = recv(client, buffer, sizeof(buffer), 0);
    if (bytes_received > 0) {
        buffer[bytes_received] = '\0';
        return strcmp(buffer, SECRET_KEY) == 0;
    }
    return false;
}

void precompute_steering_vectors() {
    for (int az = 0; az < 360; az++) {
        for (int el = 0; el < 90; el++) {
            for (int a = 0; a < cfg.antenna_array.num_antennas; a++) {
                double phase = 2 * M_PI * (
                    cfg.antenna_array.positions[a][0] * sin(deg2rad(az)) * cos(deg2rad(el)) +
                    cfg.antenna_array.positions[a][1] * sin(deg2rad(el)) +
                    cfg.antenna_array.positions[a][2] * cos(deg2rad(az)) * cos(deg2rad(el))
                ) / cfg.antenna_array.wavelength;
                steering_vectors[az][el][a][0] = cos(phase);
                steering_vectors[az][el][a][1] = sin(phase);
            }
        }
    }
}

void compute_fft_windowed(short *xi, short *xq, int n, double *out_magnitude) {
    fftw_complex *in = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * n);
    fftw_complex *out = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * n);
    fftw_plan p = fftw_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_ESTIMATE);

    for (unsigned int i = 0; i < n; i++)  {
        double window = 0.54 - 0.46 * cos(2 * M_PI * i / (n - 1));
        in[i][0] = (double)xi[i] * window;
        in[i][1] = (double)xq[i] * window;
    }

    fftw_execute(p);

    for (int i = 0; i < n/2; i++) {
        out_magnitude[i] = sqrt(out[i][0]*out[i][0] + out[i][1]*out[i][1]);
    }

    fftw_destroy_plan(p);
    fftw_free(in);
    fftw_free(out);
}

void music_algorithm(double xi[6][MAX_SAMPLES], 
                    double xq[6][MAX_SAMPLES], 
                    int n, 
                    double *azimuth_spectrum,
                    double *elevation_spectrum) {
    printf("[MEMORY] Pre-MUSIC memory check\n");
    _CrtCheckMemory();
    printf("[MUSIC] Starting algorithm with %d samples\n", n);
    
    if (n <= 0 || !xi || !xq || !azimuth_spectrum || !elevation_spectrum) {
        log_error("Invalid input parameters to music_algorithm");
        return;
    }

    printf("[MUSIC] Computing spectrum (0%%)\r");
    int resolution = (int)cfg.music_resolution_deg;

    memset(azimuth_spectrum, 0, sizeof(double) * 360);
    memset(elevation_spectrum, 0, sizeof(double) * 90);
    printf("[MUSIC] Output spectra initialized\n");

    printf("[MUSIC] Validating input data...\n");
    bool valid_data = true;
    for (int i = 0; i < cfg.antenna_array.num_antennas; i++) {
        for (int k = 0; k < n && k < MAX_SAMPLES; k++) {
            if (!isfinite(xi[i][k]) || !isfinite(xq[i][k])) {
                printf("[MUSIC] Invalid xi[%d][%d]=%.2f or xq[%d][%d]=%.2f, setting to 0\n",
                       i, k, xi[i][k], i, k, xq[i][k]);
                xi[i][k] = 0;
                xq[i][k] = 0;
                valid_data = false;
            }
        }
    }
    if (!valid_data) {
        log_error("Invalid input data detected in music_algorithm");
    }
    printf("[MUSIC] Input data validation complete\n");

    printf("[MUSIC] Allocating covariance matrix R\n");
    gsl_matrix_complex *R = gsl_matrix_complex_alloc(cfg.antenna_array.num_antennas, cfg.antenna_array.num_antennas);
    if (R == NULL) {
        log_error("Failed to allocate R matrix");
        return;
    }
    gsl_matrix_complex_set_zero(R);
    printf("[MUSIC] Covariance matrix allocated and zeroed\n");

    printf("[MUSIC] Computing covariance matrix...\n");
    for (int i = 0; i < cfg.antenna_array.num_antennas; i++) {
        for (int j = 0; j < cfg.antenna_array.num_antennas; j++) {
            gsl_complex sum = gsl_complex_rect(0, 0);
            int valid_samples = 0;

            for (int k = 0; k < n && k < MAX_SAMPLES; k++) {
                double xi_val = xi[i][k];
                double xq_val = xq[i][k];
                double xj_val = xi[j][k];
                double xqj_val = xq[j][k];

                if (!isfinite(xi_val) || !isfinite(xq_val) || !isfinite(xj_val) || !isfinite(xqj_val)) {
                    continue;
                }

                gsl_complex xi_k = gsl_complex_rect(xi_val, xq_val);
                gsl_complex xj_k = gsl_complex_rect(xj_val, -xqj_val);
                sum = gsl_complex_add(sum, gsl_complex_mul(xi_k, xj_k));
                valid_samples++;
            }

            gsl_complex val;
            if (valid_samples > 0) {
                val = gsl_complex_div_real(sum, valid_samples);
                if (!isfinite(GSL_REAL(val)) || !isfinite(GSL_IMAG(val))) {
                    val = gsl_complex_rect(0, 0);
                }
            } else {
                val = gsl_complex_rect(0, 0);
            }

            gsl_matrix_complex_set(R, i, j, val);
            printf("[MUSIC] R[%d][%d] = %.3f + %.3fi\n", i, j, GSL_REAL(val), GSL_IMAG(val));
        }
    }
    printf("[MUSIC] Covariance matrix computation complete\n");

    printf("[MUSIC] Adding regularization...\n");
    double trace = 0;
    for (int i = 0; i < cfg.antenna_array.num_antennas; i++) {
        gsl_complex diag = gsl_matrix_complex_get(R, i, i);
        trace += gsl_complex_abs(diag);
        printf("[MUSIC] R[%d][%d] before regularization: %.3f + %.3fi\n", 
               i, i, GSL_REAL(diag), GSL_IMAG(diag));
    }
    double regularization = trace * 1e-6 / cfg.antenna_array.num_antennas;
    printf("[MUSIC] Trace=%.3f, Regularization=%.3e\n", trace, regularization);

    for (int i = 0; i < cfg.antenna_array.num_antennas; i++) {
        gsl_complex z = gsl_matrix_complex_get(R, i, i);
        gsl_matrix_complex_set(R, i, i, gsl_complex_add_real(z, regularization));
        printf("[MUSIC] R[%d][%d] after regularization: %.3f + %.3fi\n", 
               i, i, GSL_REAL(gsl_matrix_complex_get(R, i, i)), 
               GSL_IMAG(gsl_matrix_complex_get(R, i, i)));
    }

    printf("[MUSIC] Starting eigen decomposition...\n");
    gsl_vector_complex *eval = gsl_vector_complex_alloc(cfg.antenna_array.num_antennas);
    gsl_matrix_complex *evec = gsl_matrix_complex_alloc(cfg.antenna_array.num_antennas, cfg.antenna_array.num_antennas);
    gsl_eigen_nonsymmv_workspace *w = gsl_eigen_nonsymmv_alloc(cfg.antenna_array.num_antennas);

    if (!eval || !evec || !w) {
        log_error("Failed to allocate eigen decomposition workspace");
        if (eval) gsl_vector_complex_free(eval);
        if (evec) gsl_matrix_complex_free(evec);
        if (w) gsl_eigen_nonsymmv_free(w);
        gsl_matrix_complex_free(R);
        return;
    }
    printf("[MUSIC] Eigen workspace allocated\n");

    int eigen_status = gsl_eigen_nonsymmv(R, eval, evec, w);
    if (eigen_status != GSL_SUCCESS) {
        log_error("Eigen decomposition failed with code %d", eigen_status);
        gsl_vector_complex_free(eval);
        gsl_matrix_complex_free(evec);
        gsl_eigen_nonsymmv_free(w);
        gsl_matrix_complex_free(R);
        return;
    }
    printf("[MUSIC] Eigen decomposition completed successfully\n");

    gsl_eigen_nonsymmv_sort(eval, evec, GSL_EIGEN_SORT_ABS_ASC);
    printf("[MUSIC] Eigenvalues sorted\n");

    printf("[MUSIC] Eigenvalues:\n");
    for (int i = 0; i < cfg.antenna_array.num_antennas; i++) {
        gsl_complex eval_i = gsl_vector_complex_get(eval, i);
        printf("  λ[%d] = %.3f + %.3fi\n", i, GSL_REAL(eval_i), GSL_IMAG(eval_i));
    }

    printf("[MUSIC] Computing MUSIC spectrum...\n");
    unsigned int noise_start = 1;
    for (int az = 0; az < 360; az += resolution) {
        for (int el = 0; el < 90; el += resolution) {
            double denominator = 0;

            for (int noise_idx = noise_start; noise_idx < cfg.antenna_array.num_antennas; noise_idx++) {
                gsl_complex proj = gsl_complex_rect(0, 0);
                for (int a = 0; a < cfg.antenna_array.num_antennas; a++) {
                    double re = steering_vectors[az][el][a][0];
                    double im = steering_vectors[az][el][a][1];
                    gsl_complex evec_val = gsl_matrix_complex_get(evec, a, noise_idx);
                    gsl_complex sv = gsl_complex_rect(re, im);
                    proj = gsl_complex_add(proj, gsl_complex_mul(sv, evec_val));
                }
                denominator += gsl_complex_abs2(proj);
            }

            double spectrum = (denominator > 1e-10) ? 1.0 / denominator : 0.0;
            azimuth_spectrum[az] += spectrum;
            elevation_spectrum[el] += spectrum;
        }
    }
    printf("[MUSIC] MUSIC spectrum computation complete\n");

    printf("[MUSIC] Cleaning up resources...\n");
    gsl_vector_complex_free(eval);
    gsl_matrix_complex_free(evec);
    gsl_eigen_nonsymmv_free(w);
    gsl_matrix_complex_free(R);
    printf("[MUSIC] Algorithm completed successfully\n");
    printf("[MEMORY] Post-MUSIC memory check\n");
    _CrtCheckMemory();
}

void os_cfar_detection(double *range_profile, index_t length, index_t *detected_indices) {
    const index_t guard_cells = (index_t)cfg.cfar_guard_cells;
    const index_t training_cells = (index_t)cfg.cfar_training_cells;
    const index_t window_size = training_cells * 2 + guard_cells * 2 + 1;
    const index_t max_targets = (index_t)MAX_TARGETS;

    if (window_size == 0 || length == 0 || !range_profile || !detected_indices) {
        log_error("Invalid input parameters in os_cfar_detection");
        return;
    }

    double *sorted_window = (double*)malloc(training_cells * 2 * sizeof(double));
    if (!sorted_window) {
        log_error("Memory allocation failed in os_cfar_detection");
        return;
    }

    if (length < window_size) {
        log_error("Length %zu is less than window_size %zu in os_cfar_detection", length, window_size);
        free(sorted_window);
        return;
    }

    index_t target_count = 0;
    const index_t half_window = window_size / 2;
    const index_t end_pos = (length > half_window) ? length - half_window : 0;

    for (index_t i = half_window; i < end_pos && i < length; i++) {
        index_t k = 0;

        // Collect training cells from the left side (before guard cells)
        for (index_t j = i - half_window; j < i - guard_cells && j < length; j++) {
            if (k < training_cells) {  // Limit to training_cells
                sorted_window[k++] = range_profile[j];
            }
        }

        // Collect training cells from the right side (after guard cells)
        for (index_t j = i + guard_cells + 1; j <= i + half_window && j < length; j++) {
            if (k < training_cells * 2) {  // Limit to training_cells * 2
                sorted_window[k++] = range_profile[j];
            }
        }

        if (k >= training_cells) {  // Ensure enough training samples
            qsort(sorted_window, k, sizeof(double), compare_doubles);
            const index_t noise_index = (index_t)(k * 0.8);
            double noise_estimate = sorted_window[noise_index < k ? noise_index : k - 1];
            double threshold = noise_estimate * pow(10, cfg.cfar_threshold_db / 10.0);

            threshold = fmax(threshold, clutter_map[i] * 1.5);
            if (i < 2 * MAX_SAMPLES) {
                clutter_map[i] = (1 - learning_rate) * clutter_map[i] +
                                 learning_rate * range_profile[i];
            } else {
                log_error("Clutter map index %zu out of bounds", i);
                continue;
            }

            if (range_profile[i] > threshold && target_count < max_targets) {
                detected_indices[target_count++] = i;
            }
        } else {
            log_error("Insufficient training samples (%zu) at index %zu", k, i);
        }
    }

    free(sorted_window);
}
void ukf_init(UKF *ukf, double initial_state[6], double initial_covariance[6][6]) {
    memcpy(ukf->x, initial_state, sizeof(double) * 6);
    memcpy(ukf->P, initial_covariance, sizeof(double) * 6 * 6);
    
    memset(ukf->Q, 0, sizeof(double) * 6 * 6);
    for (int i = 0; i < 6; i++) {
        ukf->Q[i][i] = cfg.ukf_process_noise[i];
    }
    
    memset(ukf->R, 0, sizeof(double) * 3 * 3);
    for (int i = 0; i < 3; i++) {
        ukf->R[i][i] = cfg.ukf_measurement_noise[i];
    }
    
    double lambda = 1e-6 - 6;
    ukf->weights_mean[0] = lambda / (6 + lambda);
    ukf->weights_cov[0] = ukf->weights_mean[0] + (1 - 1e-6 + 2);
    for (int i = 1; i < UKF_SIGMA_POINTS; i++) {
        ukf->weights_mean[i] = 1 / (2 * (6 + lambda));
        ukf->weights_cov[i] = ukf->weights_mean[i];
    }
}

void ukf_generate_sigma_points(UKF *ukf, double sigma_points[6][UKF_SIGMA_POINTS]) {
    gsl_matrix *P_real = gsl_matrix_alloc(6, 6);
    if (!P_real) {
        log_error("Failed to allocate P_real matrix");
        return;
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
        }
    }

    if (gsl_linalg_cholesky_decomp(P_real) != GSL_SUCCESS) {
        gsl_matrix_free(P_real);
        log_error("Cholesky decomposition failed - matrix not positive definite");
        return;
    }

    for (int i = 0; i < 6; i++) {
        sigma_points[i][0] = ukf->x[i];
    }

    double gamma = sqrt(6 + (1e-6 - 6));
    for (int i = 0; i < 6; i++) {
        for (int j = 1; j <= 6; j++) {
            sigma_points[i][j] = ukf->x[i] + gamma * gsl_matrix_get(P_real, i, j-1);
            sigma_points[i][j+6] = ukf->x[i] - gamma * gsl_matrix_get(P_real, i, j-1);
        }
    }

    gsl_matrix_free(P_real);
}

void ukf_predict(UKF *ukf, double dt) {
    double sigma_points[6][UKF_SIGMA_POINTS];
    ukf_generate_sigma_points(ukf, sigma_points);
    
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        sigma_points[0][i] += sigma_points[1][i] * dt;
        sigma_points[2][i] += sigma_points[3][i] * dt;
        sigma_points[4][i] += sigma_points[5][i] * dt;
    }
    
    memset(ukf->x, 0, sizeof(double) * 6);
    memset(ukf->P, 0, sizeof(double) * 6 * 6);
    
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 6; j++) {
            ukf->x[j] += ukf->weights_mean[i] * sigma_points[j][i];
        }
    }
    
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 6; j++) {
            double diff = sigma_points[j][i] - ukf->x[j];
            for (int k = 0; k < 6; k++) {
                ukf->P[j][k] += ukf->weights_cov[i] * diff * (sigma_points[k][i] - ukf->x[k]);
            }
        }
    }
    
    for (int i = 0; i < 6; i++) {
        ukf->P[i][i] += ukf->Q[i][i];
    }
}

void ukf_update(UKF *ukf, double z[3]) {
    if (!ukf || !z) {
        log_error("Invalid input to ukf_update");
        return;
    }

    double sigma_points[6][UKF_SIGMA_POINTS];
    ukf_generate_sigma_points(ukf, sigma_points);

    double z_points[3][UKF_SIGMA_POINTS];
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double x = sigma_points[0][i];
        double y = sigma_points[2][i];
        double z_pos = sigma_points[4][i];

        z_points[0][i] = sqrt(x*x + y*y + z_pos*z_pos);
        z_points[1][i] = atan2(y, x);
        z_points[2][i] = atan2(z_pos, sqrt(x*x + y*y));
    }

    double z_mean[3] = {0};
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 3; j++) {
            z_mean[j] += ukf->weights_mean[i] * z_points[j][i];
        }
    }

    double S[3][3] = {0};
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 3; j++) {
            double diff = z_points[j][i] - z_mean[j];
            for (int k = 0; k < 3; k++) {
                S[j][k] += ukf->weights_cov[i] * diff * (z_points[k][i] - z_mean[k]);
            }
        }
    }

    for (int i = 0; i < 3; i++) {
        S[i][i] += ukf->R[i][i];
    }

    double Pxz[6][3] = {0};
    for (unsigned int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 6; j++) {
            double x_diff = sigma_points[j][i] - ukf->x[j];
            for (int k = 0; k < 3; k++) {
                Pxz[j][k] += ukf->weights_cov[i] * x_diff * (z_points[k][i] - z_mean[k]);
            }
        }
    }

    double K[6][3];
    gsl_matrix *S_inv = gsl_matrix_alloc(3, 3);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            gsl_matrix_set(S_inv, i, j, S[i][j]);
        }
    }

    if (gsl_linalg_cholesky_decomp(S_inv) != GSL_SUCCESS) {
        log_error("Cholesky decomposition failed in ukf_update");
        gsl_matrix_free(S_inv);
        return;
    }

    if (gsl_linalg_cholesky_invert(S_inv) != GSL_SUCCESS) {
        log_error("Cholesky inversion failed in ukf_update");
        gsl_matrix_free(S_inv);
        return;
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                K[i][j] += Pxz[i][k] * gsl_matrix_get(S_inv, k, j);
            }
        }
    }

    double innovation[3];
    for (int i = 0; i < 3; i++) {
        innovation[i] = z[i] - z_mean[i];
        if (i > 0) {
            while (innovation[i] > M_PI) innovation[i] -= 2*M_PI;
            while (innovation[i] < -M_PI) innovation[i] += 2*M_PI;
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            ukf->x[i] += K[i][j] * innovation[j];
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            for (int k = 0; k < 3; k++) {
                ukf->P[i][j] -= K[i][k] * S[k][k] * K[j][k];
            }
        }
    }

    gsl_matrix_free(S_inv);
}

void setup_listener(SOCKET *server, int port) {
    struct sockaddr_in addr;
    *server = socket(AF_INET, SOCK_STREAM, 0);
    if (*server == INVALID_SOCKET) {
        log_error("Failed to create socket");
        exit(1);
    }
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((u_short)port); 
    if (bind(*server, (struct sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
        log_error("Bind failed");
        closesocket(*server);
        exit(1);
    }
    listen(*server, 1);
    u_long nonblocking = 1;
    ioctlsocket(*server, FIONBIO, &nonblocking);
}

void try_accept(SOCKET server, SOCKET *client) {
    if (*client != INVALID_SOCKET) return;
    struct sockaddr_in addr;
    int addrlen = sizeof(addr);
    SOCKET c = accept(server, (struct sockaddr*)&addr, &addrlen);
    if (c != INVALID_SOCKET) {
        if (authenticate_client(c)) {
            *client = c;
            u_long nonblocking = 1;
            ioctlsocket(*client, FIONBIO, &nonblocking);
            printf("Client connected\n");
        } else {
            closesocket(c);
            log_error("Authentication failed");
        }
    }
}

int try_send(SOCKET *client, const char *msg, int length, int flags) {
    if (*client != INVALID_SOCKET) {
        int r = send(*client, msg, length, flags);
        if (r <= 0) {
            closesocket(*client);
            *client = INVALID_SOCKET;
        }
        return r;
    }
    return SOCKET_ERROR;
}

void export_ambiguity_matrix(cJSON *root) {
    static int last_amb_sdr = 0;
    if (client_detect != INVALID_SOCKET) {
        cJSON *amb_map = cJSON_CreateArray();
        int sdr = last_amb_sdr % MAX_DEVICES;
        for (int i = 0; i < 2 * MAX_LAG; i++) {
            cJSON *row = cJSON_CreateArray();
            for (int j = 0; j < NUM_DOPPLER_BINS; j++) {
                cJSON_AddItemToArray(row, cJSON_CreateNumber(ambiguity_map[sdr][i][j]));
            }
            cJSON_AddItemToArray(amb_map, row);
        }
        cJSON_AddItemToObject(root, "ambiguity_matrix", amb_map);
        last_amb_sdr++;
    }
}

void send_targets_json() {
    cJSON *root = cJSON_CreateObject();
    cJSON *targets_array = cJSON_CreateArray();
    
    for (int i = 0; i < num_tracked_targets; i++) {
        if ((DWORD)(GetTickCount() - tracked_targets[i].last_update) > (DWORD)cfg.max_track_age_ms) continue;
        
        cJSON *tgt = cJSON_CreateObject();
        cJSON_AddNumberToObject(tgt, "range", tracked_targets[i].range);
        cJSON_AddNumberToObject(tgt, "velocity", tracked_targets[i].velocity);
        cJSON_AddNumberToObject(tgt, "azimuth", tracked_targets[i].azimuth);
        cJSON_AddNumberToObject(tgt, "elevation", tracked_targets[i].elevation);
        cJSON_AddNumberToObject(tgt, "snr", tracked_targets[i].snr);
        cJSON_AddNumberToObject(tgt, "confidence", tracked_targets[i].confidence);
        
        double lat, lon;
        offset_coordinates(cfg.sdr_position.lat, cfg.sdr_position.lon, 
                         tracked_targets[i].azimuth, tracked_targets[i].range,
                         &lat, &lon);
        cJSON_AddNumberToObject(tgt, "latitude", lat);
        cJSON_AddNumberToObject(tgt, "longitude", lon);
        cJSON_AddNumberToObject(tgt, "altitude", tracked_targets[i].altitude);
        
        cJSON *alerts = cJSON_CreateArray();
        
        if (tracked_targets[i].velocity > cfg.min_velocity_kph) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_velocity"));
        }
        
        if (i > 0 && i < MAX_TARGETS && fabs(tracked_targets[i].altitude - tracked_targets[i].prev_altitude) > cfg.altitude_change_m) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_altitude_change"));
        }
        
        if (i > 0 && fabs(tracked_targets[i].azimuth - tracked_targets[i].prev_azimuth) > cfg.angle_threshold_deg) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_angle_change"));
        }
        
        if (tracked_targets[i].confidence < cfg.min_confidence) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("low_confidence"));
        }
        
        if (cJSON_GetArraySize(alerts) > 0) {
            cJSON_AddItemToObject(tgt, "alerts", alerts);
        } else {
            cJSON_Delete(alerts);
        }
        
        cJSON_AddItemToArray(targets_array, tgt);
        
        if (i < MAX_TARGETS - 1) {
            tracked_targets[i+1].prev_azimuth = tracked_targets[i].azimuth;
            tracked_targets[i+1].prev_altitude = tracked_targets[i].altitude;
        }
    }
    
    cJSON_AddItemToObject(root, "targets", targets_array);
    export_ambiguity_matrix(root);

    cJSON *all_peaks_array = cJSON_CreateArray();
    for (int sdr = 0; sdr < MAX_DEVICES; sdr++) {
        cJSON *peaks_array = cJSON_CreateArray();

        for (int i = 0; i < 5; i++) {
            int lag = ambiguity_peaks_per_sdr[sdr][i][0];
            int doppler = ambiguity_peaks_per_sdr[sdr][i][1];
            if (lag == 0 && doppler == 0) continue;

            cJSON *peak = cJSON_CreateObject();
            cJSON_AddNumberToObject(peak, "lag", lag);
            cJSON_AddNumberToObject(peak, "doppler", doppler);
            cJSON_AddItemToArray(peaks_array, peak);
        }

        cJSON_AddItemToArray(all_peaks_array, peaks_array);
    }
    cJSON_AddItemToObject(root, "ambiguity_peaks", all_peaks_array);

    SYSTEMTIME st;
    GetLocalTime(&st);
    char timestamp[32];
    sprintf_s(timestamp, sizeof(timestamp), "%02d:%02d:%02d.%03d", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    cJSON_AddStringToObject(root, "timestamp", timestamp);

    char *json = cJSON_PrintUnformatted(root);
    try_send(&client_main, json, (int)strlen(json), 0);
    try_send(&client_detect, json, (int)strlen(json), 0);
    try_send(&client_data, json, (int)strlen(json), 0);
    cJSON_Delete(root);
    free(json);
}

void wait_for_valid_sdr_block() {
    printf("\n[INFO] Waiting for valid SDR readings...\n");
    int max_wait_ms = 60000;
    int elapsed_ms = 0;
    
    while (elapsed_ms < max_wait_ms) {
        int all_seen = 1;
        for (int i = 0; i < MAX_DEVICES * 2; i++) {
            if (!seen[i]) {
                all_seen = 0;
                break;
            }
        }
        
        if (all_seen) {
            printf("[INFO] All required SDR channels reporting\n");
            return;
        }
        
        Sleep(100);
        elapsed_ms += 100;
    }
    
    printf("[ERROR] Timeout waiting for SDR samples (waited %d ms)\n", elapsed_ms);
    running = false;
    sprintf_s(g_exit_reason, sizeof(g_exit_reason), "running set false at %s:%d", __FILE__, __LINE__);
    printf("[EXIT-TRACE] %s\n", g_exit_reason);
}

void network_thread(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    while (running) {
        printf("[NETWORK] Checking connections...\n");
        try_accept(sock_main, &client_main);
        try_accept(sock_detect, &client_detect); 
        try_accept(sock_data, &client_data);
        Sleep(100);
    }
    printf("[NETWORK] Network thread exiting cleanly\n");
    _endthread();
}

void process_samples(void) {
    printf("[DEBUG] === Starting process_samples() ===\n");
    short xi_local[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
    short xq_local[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
    bool all_ready = true;

    EnterCriticalSection(&cs);
    printf("[DEBUG] Entered critical section\n");
    for (int ch = 0; ch < MAX_DEVICES * 2; ch++) {
        if (!seen[ch]) {
            printf("[DEBUG] Channel %d not ready (seen=%d)\n", ch, seen[ch]);
            all_ready = false;
        }
        for (int i = 0; i < MAX_SAMPLES; i++) {
            xi_local[ch][i] = xi_all[ch][i];
            xq_local[ch][i] = xq_all[ch][i];
        }
    }
    LeaveCriticalSection(&cs);
    printf("[DEBUG] Left critical section (all_ready=%d)\n", all_ready);

    if (!all_ready) {
        printf("[WARN] Not all channels ready - skipping processing\n");
        return;
    }

    printf("[INFO] Starting signal processing for all SDRs\n");

    for (int sdr_idx = 0; sdr_idx < MAX_DEVICES; sdr_idx++) {
        printf("\n[DEBUG] === PROCESSING SDR %d ===\n", sdr_idx);
        memset(rd_maps[sdr_idx].range_bins, 0, sizeof(rd_maps[sdr_idx].range_bins));
        compute_fft_windowed(
            xi_local[sdr_idx * 2], 
            xq_local[sdr_idx * 2], 
            cfg.max_samples, 
            rd_maps[sdr_idx].range_bins
        );
        index_t targets[MAX_TARGETS] = {0};
        size_t fft_valid_length = cfg.max_samples / 2;
        os_cfar_detection(rd_maps[sdr_idx].range_bins, fft_valid_length, targets);
        printf("[DEBUG] FFT computed for SDR %d\n", sdr_idx);

        double xi_ant[6][MAX_SAMPLES] = {0};
        double xq_ant[6][MAX_SAMPLES] = {0};

        int num_antennas = cfg.antenna_array.num_antennas;
        for (int i = 0; i < num_antennas && i < 2; i++) {
            for (int j = 0; j < cfg.max_samples; j++) {
                xi_ant[i][j] = xi_local[sdr_idx * 2 + i][j];
                xq_ant[i][j] = xq_local[sdr_idx * 2 + i][j];
            }
        }

        double azimuth_spectrum[360] = {0};
        double elevation_spectrum[90] = {0};

        printf("[INFO] Running MUSIC algorithm for SDR %d\n", sdr_idx);
        music_algorithm(xi_ant, xq_ant, cfg.max_samples, azimuth_spectrum, elevation_spectrum);

        double max_az = 0, max_az_val = 0;
        for (int i = 0; i < 360; i++) {
            if (azimuth_spectrum[i] > max_az_val) {
                max_az_val = azimuth_spectrum[i];
                max_az = i;
            }
        }

        double max_el = 0, max_el_val = 0;
        for (int i = 0; i < 90; i++) {
            if (elevation_spectrum[i] > max_el_val) {
                max_el_val = elevation_spectrum[i];
                max_el = i;
            }
        }

        printf("[INFO] MUSIC results - Max Azimuth: %.1f° (%.3f), Max Elevation: %.1f° (%.3f)\n",
               max_az, max_az_val, max_el, max_el_val);

        os_cfar_detection(rd_maps[sdr_idx].range_bins, (index_t)(2 * cfg.max_samples - 1), targets);

        EnterCriticalSection(&cs);
        __try {
            for (int i = 0; i < MAX_TARGETS && targets[i] != 0; i++) {
                double range = (targets[i] - cfg.max_samples) * (SPEED_OF_LIGHT / cfg.sample_rate);
                double z[3] = {range, deg2rad(max_az), deg2rad(max_el)};

                if (i < MAX_TARGETS) {
                    ukf_update(&ukf_trackers[i], z);

                    double x = ukf_trackers[i].x[0], y = ukf_trackers[i].x[2], z_pos = ukf_trackers[i].x[4];
                    double vx = ukf_trackers[i].x[1], vy = ukf_trackers[i].x[3], vz = ukf_trackers[i].x[5];

                    tracked_targets[i].range = sqrt(x*x + y*y + z_pos*z_pos);
                    tracked_targets[i].velocity = sqrt(vx*vx + vy*vy + vz*vz) * 3.6;
                    tracked_targets[i].azimuth = rad2deg(atan2(y, x));
                    tracked_targets[i].elevation = rad2deg(atan2(z_pos, sqrt(x*x + y*y)));
                    tracked_targets[i].altitude = z_pos;
                    tracked_targets[i].confidence = 0.9;
                    tracked_targets[i].last_update = GetTickCount();

                    printf("[TARGET] %d: Range=%.1fm, Velocity=%.1fkm/h, Azimuth=%.1f°, Elevation=%.1f°\n",
                           i, tracked_targets[i].range, tracked_targets[i].velocity,
                           tracked_targets[i].azimuth, tracked_targets[i].elevation);
                }
            }
        }
        __finally {
            LeaveCriticalSection(&cs);
        }
    }

    EnterCriticalSection(&cs);
    __try {
        printf("[INFO] Sending targets JSON\n");
        send_targets_json();

        static int current_sdr_csv = 0;
        save_ambiguity_matrix_to_csv(current_sdr_csv);
        current_sdr_csv = (current_sdr_csv + 1) % MAX_DEVICES;

        printf("[DEBUG] Resetting seen flags\n");
        for (int i = 0; i < MAX_DEVICES * 2; i++) {
            seen[i] = 0;
        }
    }
    __finally {
        LeaveCriticalSection(&cs);
    }

    printf("[DEBUG] Processing complete\n");
}

void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, double distance_m,
                        double *out_lat, double *out_lon) {
    double R = 6371000.0;
    double bearing_rad = deg2rad(bearing_deg);
    double lat_rad = deg2rad(lat_deg);
    double lon_rad = deg2rad(lon_deg);

    double new_lat = asin(sin(lat_rad) * cos(distance_m / R) +
                  cos(lat_rad) * sin(distance_m / R) * cos(bearing_rad));
    double new_lon = lon_rad + atan2(sin(bearing_rad) * sin(distance_m / R) * cos(lat_rad),
                         cos(distance_m / R) - sin(lat_rad) * sin(new_lat));

    *out_lat = rad2deg(new_lat);
    *out_lon = rad2deg(new_lon);
}

bool load_config(const char *filename, Config *config) {
    FILE *file = fopen(filename, "rb");
    if (!file) {
        char error_msg[256];
        sprintf_s(error_msg, sizeof(error_msg), "Failed to open config file: %s (Error: %d)", filename, errno);
        log_error(error_msg);
        
        *config = (Config){
            .sample_rate = 2000000,
            .decimation_factor = 10,
            .max_samples = 1024,
            .cfar_guard_cells = 4,
            .cfar_training_cells = 10,
            .cfar_threshold_db = 12.0,
            .music_resolution_deg = 1.0,
            .max_track_age_ms = 5000,
            .min_confidence = 0.3,
            .min_velocity_kph = 50.0,
            .altitude_change_m = 10.0,
            .angle_threshold_deg = 5.0,
            .c = SPEED_OF_LIGHT,
            .antenna_array = {
                .num_antennas = 6,
                .wavelength = 0.1,
                .positions = {
                    {0, 0, 0}, {0.5, 0, 0}, {0, 0.5, 0},
                    {0.5, 0.5, 0}, {0, 0, 0.5}, {0.5, 0, 0.5}
                }
            },
            .ukf_process_noise = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0},
            .ukf_measurement_noise = {1.0, 1.0, 1.0}
        };
        return true;
    }
  

    fseek(file, 0, SEEK_END);
    long file_size = ftell(file);
    if (file_size == -1L || file_size > SIZE_MAX - 1) {
        fclose(file);
        return false;
    }
    size_t len = (size_t)file_size;
    fseek(file, 0, SEEK_SET);

    char *data = (char *)malloc(len + 1);
    if (!data) {
        fclose(file);
        return false;
    }
    size_t bytes_read = fread(data, 1, len, file);
    if (bytes_read != len) {
        free(data);
        fclose(file);
        return false;
    }
    data[len] = '\0';
    fclose(file);

    cJSON *root = cJSON_Parse(data);
    if (!root) {
        free(data);
        return false;
    }
  
    cJSON *sigproc = cJSON_GetObjectItem(root, "signal_processing");
    if (sigproc) {
        config->sample_rate = cJSON_GetObjectItem(sigproc, "sample_rate")->valueint;
        config->decimation_factor = cJSON_GetObjectItem(sigproc, "decimation_factor")->valueint;
        config->max_samples = cJSON_GetObjectItem(sigproc, "max_samples")->valueint;
        config->cfar_guard_cells = cJSON_GetObjectItem(sigproc, "cfar_guard_cells")->valueint;
        config->cfar_training_cells = cJSON_GetObjectItem(sigproc, "cfar_training_cells")->valueint;
        config->cfar_threshold_db = cJSON_GetObjectItem(sigproc, "cfar_threshold_db")->valuedouble;
        config->music_resolution_deg = cJSON_GetObjectItem(sigproc, "music_resolution_deg")->valuedouble;
        
        if (config->max_samples > MAX_SAMPLES) {
            config->max_samples = MAX_SAMPLES;
        }
    }

    cJSON *sdr_pos = cJSON_GetObjectItem(root, "sdr_position");
    if (sdr_pos) {
        config->sdr_position.lat = cJSON_GetObjectItem(sdr_pos, "lat")->valuedouble;
        config->sdr_position.lon = cJSON_GetObjectItem(sdr_pos, "lon")->valuedouble;
        config->sdr_position.height = cJSON_GetObjectItem(sdr_pos, "height")->valuedouble;
    }

    cJSON *txs = cJSON_GetObjectItem(root, "transmitters");
    if (txs && cJSON_IsArray(txs)) {
        int i = 0;
        cJSON *tx;
        cJSON_ArrayForEach(tx, txs) {
            if (i >= MAX_DEVICES) break;
            config->transmitters[i].freq = cJSON_GetObjectItem(tx, "freq")->valuedouble;
            config->transmitters[i].lat = cJSON_GetObjectItem(tx, "lat")->valuedouble;
            config->transmitters[i].lon = cJSON_GetObjectItem(tx, "lon")->valuedouble;
            config->transmitters[i].height = cJSON_GetObjectItem(tx, "height")->valuedouble;
            i++;
        }
    }

    cJSON *antenna_array = cJSON_GetObjectItem(root, "antenna_array");
    if (antenna_array) {
        config->antenna_array.num_antennas = cJSON_GetObjectItem(antenna_array, "num_antennas")->valueint;
        config->antenna_array.wavelength = cJSON_GetObjectItem(antenna_array, "wavelength_m")->valuedouble;
        
        cJSON *positions = cJSON_GetObjectItem(antenna_array, "positions");
        if (positions && cJSON_IsArray(positions)) {
            for (int i = 0; i < config->antenna_array.num_antennas; i++) {
                cJSON *pos = cJSON_GetArrayItem(positions, i);
                if (pos && cJSON_IsArray(pos)) {
                    config->antenna_array.positions[i][0] = cJSON_GetArrayItem(pos, 0)->valuedouble;
                    config->antenna_array.positions[i][1] = cJSON_GetArrayItem(pos, 1)->valuedouble;
                    config->antenna_array.positions[i][2] = cJSON_GetArrayItem(pos, 2)->valuedouble;
                }
            }
        }
    }

    cJSON *out = cJSON_GetObjectItem(root, "target_output");
    if (out) {
        config->target_output.include_velocity = cJSON_GetObjectItem(out, "include_velocity")->valueint;
        config->target_output.include_angle = cJSON_GetObjectItem(out, "include_angle")->valueint;
        config->target_output.include_timestamp = cJSON_GetObjectItem(out, "include_timestamp")->valueint;
        config->target_output.report_unrealistic_objects = cJSON_GetObjectItem(out, "report_unrealistic_objects")->valueint;
        config->target_output.max_targets_per_device = cJSON_GetObjectItem(out, "max_targets_per_device")->valueint;
    }

    cJSON *tracking = cJSON_GetObjectItem(root, "tracking");
    if (tracking) {
        cJSON *proc_noise = cJSON_GetObjectItem(tracking, "ukf_process_noise");
        if (proc_noise && cJSON_IsArray(proc_noise)) {
            for (int i = 0; i < 6; i++) {
                config->ukf_process_noise[i] = cJSON_GetArrayItem(proc_noise, i)->valuedouble;
            }
        }
        
        cJSON *meas_noise = cJSON_GetObjectItem(tracking, "ukf_measurement_noise");
        if (meas_noise && cJSON_IsArray(meas_noise)) {
            for (int i = 0; i < 3; i++) {
                config->ukf_measurement_noise[i] = cJSON_GetArrayItem(meas_noise, i)->valuedouble;
            }
        }
        
        config->max_track_age_ms = cJSON_GetObjectItem(tracking, "max_track_age_ms")->valueint;
    }

    cJSON *triggers = cJSON_GetObjectItem(root, "trigger_thresholds");
    if (triggers) {
        config->min_confidence = cJSON_GetObjectItem(triggers, "confidence")->valuedouble;
        config->min_velocity_kph = cJSON_GetObjectItem(triggers, "min_velocity_kph")->valuedouble;
        config->altitude_change_m = cJSON_GetObjectItem(triggers, "altitude_change_m")->valuedouble;
        config->angle_threshold_deg = cJSON_GetObjectItem(triggers, "angle_threshold_deg")->valuedouble;
    }

    config->c = SPEED_OF_LIGHT;

    cJSON_Delete(root);
    free(data);
    return true;
}

void init_simulated_devices() {
    for (int i = 0; i < MAX_DEVICES; i++) {
        sprintf_s(simulated_devices[i].SerNo, sizeof(simulated_devices[i].SerNo), "SIM%04d", 1000 + i);
        simulated_devices[i].deviceIndex = i;
        simulated_devices[i].frequency = 1000e6 + i * 10e6;
        simulated_devices[i].sample_rate = 2e6;
    }
}

void generate_simulated_signal(int device_idx, int channel, short* xi, short* xq, int numSamples) {
    const double base_freq = 0.01;
    const int base_amplitude = 1000;
    
    for (int i = 0; i < numSamples; i++) {
        double phase = 2 * M_PI * base_freq * i;
        xi[i] = (short)(base_amplitude * cos(phase));
        xq[i] = (short)(base_amplitude * sin(phase));
        
        double noise = ((double)rand() / RAND_MAX - 0.5) * 100;
        xi[i] += (short)noise;
        xq[i] += (short)noise;
    }
    
    EnterCriticalSection(&cs);
    memcpy(xi_all[device_idx * 2 + channel], xi, numSamples * sizeof(short));
    memcpy(xq_all[device_idx * 2 + channel], xq, numSamples * sizeof(short));
    sample_counts[device_idx * 2 + channel] = numSamples;
    seen[device_idx * 2 + channel] = 1;
    LeaveCriticalSection(&cs);
}

unsigned __stdcall SimulatedDeviceThread(void *arg) {
    int device_idx = *(int*)arg;
    short xi[MAX_SAMPLES];
    short xq[MAX_SAMPLES];
    
    while (running) {
        generate_simulated_signal(device_idx, 0, xi, xq, MAX_SAMPLES);
        generate_simulated_signal(device_idx, 1, xi, xq, MAX_SAMPLES);
        
        compute_ambiguity_map(device_idx);
        compute_target_solution(&simulated_devices[device_idx], 0, device_idx);
        
        Sleep(100);
    }
    
    printf("[INFO] Simulated device thread %d exiting\n", device_idx);
    _endthreadex(0);
    return 0;
}

void CleanupResources(void) {
    printf("[INFO] Cleaning up resources...\n");
    
    running = false;
    
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (threads[i]) {
            WaitForSingleObject(threads[i], 1000);
            CloseHandle(threads[i]);
            threads[i] = NULL;
        }
    }
    
    if (client_main != INVALID_SOCKET) {
        closesocket(client_main);
        client_main = INVALID_SOCKET;
    }
    if (client_detect != INVALID_SOCKET) {
        closesocket(client_detect);
        client_detect = INVALID_SOCKET;
    }
    if (client_data != INVALID_SOCKET) {
        closesocket(client_data);
        client_data = INVALID_SOCKET;
    }
    
    if (sock_main != INVALID_SOCKET) {
        closesocket(sock_main);
        sock_main = INVALID_SOCKET;
    }
    if (sock_detect != INVALID_SOCKET) {
        closesocket(sock_detect);
        sock_detect = INVALID_SOCKET;
    }
    if (sock_data != INVALID_SOCKET) {
        closesocket(sock_data);
        sock_data = INVALID_SOCKET;
    }
    
    printf("[INFO] Resource cleanup complete\n");
}

void gsl_error_handler(const char *reason, const char *file, int line, int gsl_errno) {
    log_error("GSL Error: %s at %s:%d (errno: %d)", reason, file, line, gsl_errno);
}

int main() {
    gsl_set_error_handler(gsl_error_handler);
    srand((unsigned int)time(NULL));

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        log_error("WSAStartup failed");
        return 1;
    }

    InitializeCriticalSection(&cs);

    if (!load_config(CONFIG_FILE, &cfg)) {
        log_error("Failed to load configuration");
        DeleteCriticalSection(&cs);
        WSACleanup();
        return 1;
    }

    printf("\n=== RUNNING IN SIMULATION MODE ===\n");

    init_simulated_devices();

    int device_indices[MAX_DEVICES];

    for (int i = 0; i < MAX_DEVICES; i++) {
        device_indices[i] = i;
        threads[i] = (HANDLE)_beginthreadex(NULL, 32768, SimulatedDeviceThread, &device_indices[i], 0, NULL);
        if (threads[i] == 0) {
            log_error("Failed to start simulated device thread %d", i);
            CleanupResources();
            DeleteCriticalSection(&cs);
            WSACleanup();
            return 1;
        }
        printf("[OK] Started simulated SDR %d (Serial: %s)\n", i+1, simulated_devices[i].SerNo);
    }

    wait_for_valid_sdr_block();
    if (!running) {
        log_error("Failed to acquire valid SDR block: %s", g_exit_reason);
        CleanupResources();
        DeleteCriticalSection(&cs);
        WSACleanup();
        return 1;
    }

    for (int i = 0; i < MAX_TARGETS; i++) {
        double target_init_state[6] = {0};
        double target_init_cov[6][6] = {0};
        for (int j = 0; j < 6; j++) {
            target_init_cov[j][j] = cfg.ukf_process_noise[j];
        }
        ukf_init(&ukf_trackers[i], target_init_state, target_init_cov);
    }

    precompute_steering_vectors();

    setup_listener(&sock_main, PORT_MAIN);
    setup_listener(&sock_detect, PORT_DETECT);
    setup_listener(&sock_data, PORT_DATA);

    _beginthread(network_thread, 0, NULL);
    printf("Sending data on port %d...\n", PORT_DATA);

    printf("[INFO] Entering main processing loop. Press 'q' and Enter to quit.\n");
    while (running) {
        printf("[MAIN] Starting process_samples iteration\n");
        process_samples();
        printf("[MAIN] Completed process_samples iteration\n");

        if (_kbhit()) {
            int ch = _getch();
            if (ch == 'q' || ch == 'Q') {
                printf("[INFO] Quit key detected. Exiting loop.\n");
                running = false;
                snprintf(g_exit_reason, sizeof(g_exit_reason), "Quit key at %s:%d", __FILE__, __LINE__);
                printf("[EXIT-TRACE] %s\n", g_exit_reason);
                break;
            }
        }
        Sleep(100);
    }

    printf("[MAIN] Exiting main loop\n");
    CleanupResources();
    WSACleanup();
    DeleteCriticalSection(&cs);
    printf("[MAIN] Program terminated normally\n");
    return 0;
}