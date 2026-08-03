// PR1-1iDS.c - Complete Advanced Radar Processing System
// Features: MUSIC, OS-CFAR, UKF, TDOA, Adaptive Thresholding
// Enhanced with error handling, threading, and security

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
#include "sdrplay_api.h"
#include "cJSON.h"
#include <stddef.h>
#include <direct.h>
typedef size_t index_t;
#define INDEX_MAX SIZE_MAX

// =============== Constants ===============

#define MAX_DEVICES 3
int seen[MAX_DEVICES * 2] = {0};  // For 3 devices, 2 channels each (I/Q)
static int channelA_reported[MAX_DEVICES] = {0};
static int channelB_reported[MAX_DEVICES] = {0};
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
#define SECRET_KEY "RadarSecure123" // [NEW] Authentication key
#define REPORT_INTERVAL_MS 30000
static DWORD last_report_time[MAX_DEVICES][2] = {{0}}; 

#define DEBUG_PRINT 1  // ⚠️ Set to 0 for silent operation
 
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int sample_counts[NUM_STREAMS] = {0};
int ambiguity_peaks_per_sdr[MAX_DEVICES][5][2] = {{{0}}};
unsigned __stdcall RunDevice(void *arg);

#define NUM_DEVICES 3  
unsigned long total_samples[NUM_DEVICES][2] = {0}; // [device][0]=A, [1]=B

// =============== Structures ===============
typedef struct {
    double lat, lon, height;
} Position;

typedef struct {
    double freq, lat, lon, height;
} Transmitter;

typedef struct {
    double frequency;
    // προσθέστε κι άλλα πεδία αν χρειάζεται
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
    int num_antennas;
    double positions[6][3]; // Supports up to 6 antennas (3 SDRs × 2 channels)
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
    double x[6];  // [x, vx, y, vy, z, vz]
    double P[6][6];
    double Q[6][6];
    double R[3][3];
    double weights_mean[UKF_SIGMA_POINTS];
    double weights_cov[UKF_SIGMA_POINTS];
} UKF;

typedef struct {
    int deviceIndex;
    sdrplay_api_DeviceT dev;
    sdrplay_api_DeviceParamsT *params;
    sdrplay_api_CallbackFnsT cbFns;
    double *ambiguity_map_real;       // Real part of ambiguity function
    double *ambiguity_map_imag;       // Imaginary part of ambiguity function
    int num_targets;                  // Number of detected targets
    double sample_rate;               // Sample rate (Hz)
    double center_freq;               // Center frequency (Hz)
} DeviceContext;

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
    double avg_power;      // [NEW] Added for verification
    double peak_power;     // [NEW] Added for verification
    double noise_floor;    // [NEW] Added for verification
} SignalMetrics;

// =============== Global Variables ===============

sdrplay_api_ErrT err;  // For SDRplay API error handling
volatile bool first_reading_done = false;  // For synchronization
unsigned int numDevs = 0;  // Number of SDR devices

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

int num_tracked_targets = 0;
volatile bool running = true;

double R_real[NUM_STREAMS][NUM_STREAMS] = {0};
double R_imag[NUM_STREAMS][NUM_STREAMS] = {0};
double R_amp[NUM_STREAMS][NUM_STREAMS]  = {0};

double ambiguity_map[MAX_DEVICES][2 * MAX_LAG][NUM_DOPPLER_BINS] = {0};
double ambiguity_imag_map[MAX_DEVICES][2 * MAX_LAG][NUM_DOPPLER_BINS] = {0};
TargetPosition detected_targets[MAX_TARGETS];
int num_detected_targets = 0;
SignalMetrics signal_metrics[MAX_DEVICES];
UKF ukf_trackers[MAX_TARGETS];
double clutter_map[2 * MAX_SAMPLES] = {0};
double learning_rate = 0.05;
double steering_vectors[360][90][6][2]; // [NEW] Precomputed steering vectors for MUSIC

// =============== Utility Functions ===============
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

void save_ambiguity_peaks_to_csv(int sdr_index, int peak_indices[5][2], int num_peaks);
void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, double distance_m,
                        double *out_lat, double *out_lon);
void log_error(const char *message, ...);
void StreamACallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                     unsigned int numSamples, unsigned int reset, void *cbContext);
void StreamBCallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                     unsigned int numSamples, unsigned int reset, void *cbContext);
void fallback_target_estimation(DeviceContext ctxs[MAX_DEVICES]);


void check_buffers() {
    for (int i = 0; i < MAX_DEVICES*2; i++) {
        printf("Channel %d: seen=%d first_sample=%d\n", 
               i, seen[i], xi_all[i][0]);
    }
}

int load_json_config(const char *filename) {
    FILE *f = fopen(filename, "rb");
    if (!f) {
        fprintf(stderr, "[ERROR] Could not open %s\n", filename);
        return 0;
    }

    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);

    char *data = (char *)malloc(size + 1);
    fread(data, 1, size, f);
    data[size] = '\0';
    fclose(f);

    cJSON *root = cJSON_Parse(data);
    free(data);

    if (!root) {
        fprintf(stderr, "[ERROR] Failed to parse JSON\n");
        return 0;
    }

    cJSON *txlist = cJSON_GetObjectItem(root, "transmitters");
    if (cJSON_IsArray(txlist)) {
        printf("\n[INFO] SDR Device Frequencies (from %s):\n", filename);
        for (int i = 0; i < cJSON_GetArraySize(txlist) && i < MAX_DEVICES; ++i) {
            cJSON *tx = cJSON_GetArrayItem(txlist, i);
            cJSON *freq_item = cJSON_GetObjectItem(tx, "freq");
            cJSON *lat_item = cJSON_GetObjectItem(tx, "lat");
            cJSON *lon_item = cJSON_GetObjectItem(tx, "lon");
            cJSON *height_item = cJSON_GetObjectItem(tx, "height");

            if (cJSON_IsNumber(freq_item)) {
                devices[i].frequency = freq_item->valuedouble;
                printf("  SDR %d assigned %.2f MHz\n", i+1, devices[i].frequency / 1e6);
            }

            // Αντιγραφή και στις θέσεις του cfg
            if (cJSON_IsNumber(freq_item))
                cfg.transmitters[i].freq = freq_item->valuedouble;
            if (cJSON_IsNumber(lat_item))
                cfg.transmitters[i].lat = lat_item->valuedouble;
            if (cJSON_IsNumber(lon_item))
                cfg.transmitters[i].lon = lon_item->valuedouble;
            if (cJSON_IsNumber(height_item))
                cfg.transmitters[i].height = height_item->valuedouble;
        }
    }

    cJSON_Delete(root);
    return 1;
}

// ================= AMBIGUITY MAP CALCULATION ===================
void compute_ambiguity_map(int sdr_index) {
    // === Channel checks before calculation ===
    for (int ch = 0; ch < NUM_STREAMS; ch++) {
        double sum_i = 0.0, sum_q = 0.0;
        double sum_i2 = 0.0, sum_q2 = 0.0;
        int zeros = 0, nonzeros = 0;

        for (int k = 0; k < MAX_SAMPLES; k++) {
            int i = xi_all[ch][k];
            int q = xq_all[ch][k];
            sum_i += i;
            sum_q += q;
            sum_i2 += i * i;
            sum_q2 += q * q;

            if (i == 0 && q == 0) zeros++;
            else nonzeros++;
        }

        double mean_i = sum_i / MAX_SAMPLES;
        double mean_q = sum_q / MAX_SAMPLES;
        double rms = sqrt((sum_i2 + sum_q2) / MAX_SAMPLES);

        printf("[STAT] Channel %d: mean I = %.2f, mean Q = %.2f, RMS = %.2f, zero = %d, nonzero = %d\n",
            ch, mean_i, mean_q, rms, zeros, nonzeros);
    }
    printf("Press Enter to continue...\n");
    fflush(stdout);
    system("pause");        // wait for user input before continuing
    
    // === Calculate ambiguity map between channels A and B of the SDR ===
    short* xi_A = xi_all[sdr_index * 2];     // Channel A
    short* xq_A = xq_all[sdr_index * 2];
    short* xi_B = xi_all[sdr_index * 2 + 1]; // Channel B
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

// ================= CONFIDENCE SCORE CALCULATION ===================
double compute_confidence_score(int sdr_index, int lag_bin, int doppler_bin) {
    double real = ambiguity_map[sdr_index][lag_bin][doppler_bin];
    double imag = ambiguity_imag_map[sdr_index][lag_bin][doppler_bin];

    double magnitude = sqrt(real * real + imag * imag);
    double phase = atan2(imag, real);
    double sharpness = fabs(cos(phase));

    return magnitude * sharpness;
}

// ========== UPDATED SAVE AMBIGUITY PEAKS WITH CONFIDENCE ==========
void save_ambiguity_peaks_to_csv(int sdr_index, int peak_indices[5][2], int num_peaks) {
    char filename[64];
    snprintf(filename, sizeof(filename), "ambiguity_peaks_sdr_%d.csv", sdr_index);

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

// === Additional diagnostics ===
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

// [NEW] Matrix conditioning check before eigen decomposition
bool check_matrix_conditioning(gsl_matrix_complex *R) {
    // Check for NaN/Inf values
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_complex z = gsl_matrix_complex_get(R, i, j);
            if (!isfinite(GSL_REAL(z)) || !isfinite(GSL_IMAG(z))) {
                log_error("Matrix contains NaN/Inf at [%d][%d]", i, j);
                return false;
            }
        }
    }

    // Check diagonal dominance
    for (int i = 0; i < 6; i++) {
        double diag = gsl_complex_abs(gsl_matrix_complex_get(R, i, i));
        double row_sum = 0.0;
        for (int j = 0; j < 6; j++) {
            if (i != j) {
                row_sum += gsl_complex_abs(gsl_matrix_complex_get(R, i, j));
            }
        }
        if (diag < row_sum * 1e-6) { // Too weakly diagonally dominant
            log_error("Matrix is not sufficiently diagonally dominant (row %d)", i);
            return false;
        }
    }

    return true;
}

void compute_target_solution(DeviceContext *ctx, int target_idx) {
    gsl_matrix *R_real_mat = gsl_matrix_alloc(6, 6);
    gsl_matrix *R_imag_mat = gsl_matrix_alloc(6, 6);
    gsl_eigen_nonsymmv_workspace *w = gsl_eigen_nonsymmv_alloc(6);
    gsl_matrix_complex *evec = gsl_matrix_complex_alloc(6, 6);
    gsl_vector_complex *eval = gsl_vector_complex_alloc(6);
    gsl_matrix_complex *R = gsl_matrix_complex_alloc(6, 6);

    if (!R_real_mat || !R_imag_mat || !w || !evec || !eval || !R) {
        log_error("Failed to allocate GSL matrices/vectors");
        // Free any that were successfully allocated
        if (R_real_mat) gsl_matrix_free(R_real_mat);
        if (R_imag_mat) gsl_matrix_free(R_imag_mat);
        if (w) gsl_eigen_nonsymmv_free(w);
        if (evec) gsl_matrix_complex_free(evec);
        if (eval) gsl_vector_complex_free(eval);
        if (R) gsl_matrix_complex_free(R);
        return;
    }

    for (int sdr_index = 0; sdr_index < MAX_DEVICES; sdr_index++) {
#if DEBUG_PRINT
        printf("\n[DEBUG] === Processing SDR %d ===\n", sdr_index);
#endif

        for (int ch = 0; ch < NUM_STREAMS; ch++) {
#if DEBUG_PRINT
            printf("[DEBUG] Channel %d I: ", ch);
            for (int i = 0; i < 8; i++) printf("%d ", xi_all[ch][i]);
            printf("\n[DEBUG] Channel %d Q: ", ch);
            for (int i = 0; i < 8; i++) printf("%d ", xq_all[ch][i]);
            printf("\n");
#endif
        }

        if (!all_buffers_ready()) {
            LeaveCriticalSection(&cs);
            return;
        }

        if (!seen[sdr_index * 2] || !seen[sdr_index * 2 + 1]) {
#if DEBUG_PRINT
            printf("[ERROR] SDR %d missing channel data (A:%d B:%d)\n",
                   sdr_index, seen[sdr_index * 2], seen[sdr_index * 2 + 1]);
#endif
            continue;
        }

        double max_val = 1.0;

#if DEBUG_PRINT
        printf("[DEBUG] Computing ambiguity map...\n");
#endif
        compute_ambiguity_map(sdr_index);

        int peak_indices[5][2] = {{0}};
        int num_peaks = 0;
        compute_ambiguity_targets(sdr_index, peak_indices, &num_peaks);

#if DEBUG_PRINT
        printf("[DEBUG] Found %d ambiguity peaks\n", num_peaks);
#endif

        for (int i = 0; i < NUM_STREAMS; i++) {
            for (int j = 0; j < NUM_STREAMS; j++) {
                double sum_real = 0.0, sum_imag = 0.0;
                int valid_count = 0;

                for (int k = 0; k < MAX_SAMPLES; k++) {
                    double xi_i = (double)xi_all[i][k];
                    double xq_i = (double)xq_all[i][k];
                    double xi_j = (double)xi_all[j][k];
                    double xq_j = (double)xq_all[j][k];

                    double power_i = xi_i * xi_i + xq_i * xq_i;
                    double power_j = xi_j * xi_j + xq_j * xq_j;
                    if (power_i > max_val) max_val = power_i;
                    if (power_j > max_val) max_val = power_j;

                    sum_real += xi_i * xi_j + xq_i * xq_j;
                    sum_imag += xq_i * xi_j - xi_i * xq_j;
                    valid_count++;
                }

                if (valid_count > 0 && isfinite(sum_real) && isfinite(sum_imag)) {
                    R_real[i][j] = sum_real / valid_count;
                    R_imag[i][j] = sum_imag / valid_count;
                    if (i == j) R_real[i][j] += 0.001;
                } else {
                    R_real[i][j] = (i == j) ? 1.0 : 0.0;
                    R_imag[i][j] = 0.0;
#if DEBUG_PRINT
                    fprintf(stderr, "[WARNING] Invalid correlation R[%d][%d] fallback used\n", i, j);
#endif
                }

                R_amp[i][j] = sqrt(R_real[i][j] * R_real[i][j] + R_imag[i][j] * R_imag[i][j]);
            }
        }

        check_covariance_matrix(R_real);

        bool matrix_valid = true;
        double trace = 0;
        for (int i = 0; i < 6; i++) {
            double diag_val = gsl_matrix_get(R_real_mat, i, i);
            if (!isfinite(diag_val)) {
                log_error("Invalid diagonal R[%d][%d] = %.6f", i, i, diag_val);
                matrix_valid = false;
                break;
            }
            trace += diag_val;
        }

        if (!matrix_valid) {
            log_error("Covariance matrix invalid - skipping MUSIC processing");
            gsl_matrix_free(R_real_mat);
            gsl_matrix_free(R_imag_mat);
            gsl_eigen_nonsymmv_free(w);
            gsl_matrix_complex_free(evec);
            gsl_vector_complex_free(eval);
            gsl_matrix_complex_free(R);
            fallback_target_estimation(ctx); 
            continue;
        }
        
        // [NEW] Check matrix conditioning before eigen decomposition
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
                
                // [NEW] Log ambiguity peaks for verification
                printf("[AMBIGUITY] SDR %d Peak %d: lag=%d, doppler=%d, confidence=%.3f\n",
                      sdr_index, i, peak_indices[i][0], peak_indices[i][1],
                      compute_confidence_score(sdr_index, peak_indices[i][0], peak_indices[i][1]));
            }
        }

#if DEBUG_PRINT
        printf("[INFO] SDR %d compute_target_solution complete\n", sdr_index);
#endif
    }
}

// === INSERTED: Enhanced fallback_target_estimation ===
void fallback_target_estimation(DeviceContext ctxs[MAX_DEVICES]) {
    printf("[FALLBACK] Estimating targets from peak bins only\n");
    
    // [NEW] Enhanced fallback with signal metrics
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
        
        // Update signal metrics for display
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
    sprintf(filename, "ambiguity_sdr_%d.csv", sdr_index);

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

void display_tuner_readings(DeviceContext ctxs[MAX_DEVICES]) {
    printf("\n=== Initial Tuner Readings ===\n");
    for (int i = 0; i < MAX_DEVICES; i++) {
        printf("Device %d (Serial: %s):\n", i + 1, ctxs[i].dev.SerNo);
        printf("  Channel A: %d samples, first I=%d, Q=%d\n", 
               MAX_SAMPLES, xi_all[i * 2][0], xq_all[i * 2][0]);
        printf("  Channel B: %d samples, first I=%d, Q=%d\n", 
               MAX_SAMPLES, xi_all[i * 2 + 1][0], xq_all[i * 2 + 1][0]);

        // Show first 10 samples for each channel
        printf("  Channel A sample values:\n");
        for (int j = 0; j < 10; j++) {
            printf("    [%2d] I=%d\tQ=%d\n", j, xi_all[i * 2][j], xq_all[i * 2][j]);
        }

        printf("  Channel B sample values:\n");
        for (int j = 0; j < 10; j++) {
            printf("    [%2d] I=%d\tQ=%d\n", j, xi_all[i * 2 + 1][j], xq_all[i * 2 + 1][j]);
        }

        // [NEW] Enhanced signal metrics display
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

// =============== Advanced Signal Processing ===============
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

// [FIXED] MUSIC algorithm with proper complex matrix handling
void music_algorithm(double xi[6][MAX_SAMPLES], 
                    double xq[6][MAX_SAMPLES], 
                    int n, 
                    double *azimuth_spectrum,
                    double *elevation_spectrum) {
    
    gsl_matrix_complex *R = gsl_matrix_complex_alloc(6, 6);
    if (R == NULL) {
        log_error("Failed to allocate R matrix");
        return;
    }
    gsl_matrix_complex_set_zero(R);
    
    // Compute covariance matrix
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_complex sum = gsl_complex_rect(0, 0);
            for (int k = 0; k < n; k++) {
                gsl_complex xi_k = gsl_complex_rect(xi[i][k], xq[i][k]);
                gsl_complex xj_k = gsl_complex_rect(xi[j][k], -xq[j][k]);
                sum = gsl_complex_add(sum, gsl_complex_mul(xi_k, xj_k));
            }
            gsl_matrix_complex_set(R, i, j, gsl_complex_div_real(sum, n));
        }
    }
    
    // [FIXED] Eigen decomposition with real matrix conversion
    gsl_vector_complex *eval = gsl_vector_complex_alloc(6);
    gsl_matrix_complex *evec = gsl_matrix_complex_alloc(6, 6);
    gsl_eigen_nonsymmv_workspace *w = gsl_eigen_nonsymmv_alloc(6);

    if (gsl_eigen_nonsymmv(R, eval, evec, w) != GSL_SUCCESS) {
        log_error("Eigen decomposition failed");
        gsl_eigen_nonsymmv_free(w);
        gsl_matrix_complex_free(R);
        gsl_vector_complex_free(eval);
        gsl_matrix_complex_free(evec);
        return;
    }

    // Convert complex matrix to real matrices (renamed to avoid shadowing)
    gsl_matrix *R_real_mat = gsl_matrix_alloc(6, 6);
    gsl_matrix *R_imag_mat = gsl_matrix_alloc(6, 6);
    if (R_real_mat == NULL || R_imag_mat == NULL) {
        log_error("Failed to allocate real/imag matrices");
        gsl_matrix_complex_free(R);
        gsl_vector_complex_free(eval);
        gsl_matrix_complex_free(evec);
        gsl_eigen_nonsymmv_free(w);
        return;
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_complex z = gsl_matrix_complex_get(R, i, j);
            gsl_matrix_set(R_real_mat, i, j, GSL_REAL(z));
            gsl_matrix_set(R_imag_mat, i, j, GSL_IMAG(z));
        }
    }

    // ===== Matrix validation and regularization =====
    double trace = 0;
    for (int i = 0; i < 6; i++) {
        if (!isfinite(gsl_matrix_get(R_real_mat, i, i))) {
            log_error("Invalid diagonal value in covariance matrix");
            // Initialize to identity matrix if invalid
            for (int j = 0; j < 6; j++) {
                for (int k = 0; k < 6; k++) {
                    gsl_matrix_set(R_real_mat, j, k, (j == k) ? 1.0 : 0.0);
                }
            }
            break;
        }
        trace += gsl_matrix_get(R_real_mat, i, i);
    }

    // Add small regularization to diagonal (1% of average eigenvalue)
    double regularization = trace * 0.01 / 6;
    for (int i = 0; i < 6; i++) {
        gsl_matrix_set(R_real_mat, i, i, 
                      gsl_matrix_get(R_real_mat, i, i) + regularization);
    }
   
    if (DEBUG_PRINT) {
        printf("R_real_mat:\n");
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                printf("%f ", gsl_matrix_get(R_real_mat, i, j));
            }
            printf("\n");
        }
    }

    if (gsl_eigen_nonsymmv(R, eval, evec, w) != GSL_SUCCESS) {
        log_error("Eigen decomposition failed");
        // Clean up and return early if decomposition fails
        gsl_matrix_free(R_real_mat);
        gsl_matrix_free(R_imag_mat);
        gsl_eigen_nonsymmv_free(w);
        gsl_matrix_complex_free(evec);
        gsl_vector_complex_free(eval);
        gsl_matrix_complex_free(R);
        return;
    }
    
    gsl_eigen_nonsymmv_sort(eval, evec, GSL_EIGEN_SORT_ABS_ASC);
    
    // Noise subspace (last 6-1 vectors)
    unsigned int noise_start = 1;
    
    // Compute MUSIC spectrum
    for (int az = 0; az < 360; az += (int)cfg.music_resolution_deg) {
        for (int el = 0; el < 90; el += (int)cfg.music_resolution_deg) {
            double denominator = 0;
            for (int noise_idx = noise_start; noise_idx < 6; noise_idx++) {
                gsl_complex proj = gsl_complex_rect(0, 0);
                for (int a = 0; a < 6; a++) {
                    gsl_complex evec_val = gsl_matrix_complex_get(evec, a, noise_idx);
                    gsl_complex sv = gsl_complex_rect(
                        steering_vectors[az][el][a][0],
                        steering_vectors[az][el][a][1]
                    );
                    proj = gsl_complex_add(proj, gsl_complex_mul(sv, evec_val));
                }
                denominator += gsl_complex_abs2(proj);
            }
            double spectrum = 1.0 / (denominator + 1e-10);
            azimuth_spectrum[az] += spectrum;
            elevation_spectrum[el] += spectrum;
        }
    }
    
    // Cleanup
    gsl_matrix_free(R_real_mat);
    gsl_matrix_free(R_imag_mat);
    gsl_eigen_nonsymmv_free(w);
    gsl_matrix_complex_free(evec);
    gsl_vector_complex_free(eval);
    gsl_matrix_complex_free(R);
}

// [FIXED] OS-CFAR with robust signed/unsigned handling
void os_cfar_detection(double *range_profile, index_t length, index_t *detected_targets) {
    const index_t guard_cells = (index_t)cfg.cfar_guard_cells;  // Convert to unsigned once
    const index_t training_cells = (index_t)cfg.cfar_training_cells;
    const index_t window_size = training_cells * 2 + guard_cells * 2 + 1;
    const index_t max_targets = (index_t)MAX_TARGETS;
    
    /* Early return for invalid inputs */
    if (window_size == 0 || length == 0) {
        return;
    }

    /* Allocate memory with error checking */
    double *sorted_window = (double*)malloc(training_cells * 2 * sizeof(double));
    if (!sorted_window) {
        log_error("Memory allocation failed in os_cfar_detection");
        return;
    }

    /* Check if we have enough samples for processing */
    if (length < window_size) {
        free(sorted_window);
        return;
    }

    index_t target_count = 0;
    const index_t half_window = window_size / 2;
    const index_t end_pos = (length > half_window) ? length - half_window : 0;  // Safe underflow prevention

    /* Main processing loop with consistent unsigned types */
    for (index_t i = half_window; i < end_pos && i < (index_t)length; i++) {
        index_t k = 0;
        
        /* Collect training cells with bounds checking */
        for (index_t j = (i > half_window) ? (i - half_window) : 0;
             j <= i + half_window && j < length;
             j++) {
            
            if ((j >= i + guard_cells) || (j <= i - guard_cells)) {  // Now type-safe
                sorted_window[k++] = range_profile[j];
            }
        }

        /* Sort and calculate threshold */
        if (k > 0) {
            qsort(sorted_window, k, sizeof(double), compare_doubles);
            const index_t noise_index = (index_t)(k * 0.8);
            double noise_estimate = sorted_window[noise_index < k ? noise_index : k-1];
            double threshold = noise_estimate * pow(10, cfg.cfar_threshold_db / 10.0);

            /* Adaptive clutter map update */
            threshold = fmax(threshold, clutter_map[i] * 1.5);
            clutter_map[i] = (1 - learning_rate) * clutter_map[i] +
                            learning_rate * range_profile[i];

            /* Target detection */
            if (range_profile[i] > threshold && target_count < max_targets) {
                detected_targets[target_count++] = i;
            }
        }
    }
    
    free(sorted_window);
}

// =============== Advanced Tracking (UKF) ===============
void ukf_init(UKF *ukf, double initial_state[6], double initial_covariance[6][6]) {
    memcpy(ukf->x, initial_state, sizeof(double) * 6);
    memcpy(ukf->P, initial_covariance, sizeof(double) * 6 * 6);
    
    // Process noise from config
    memset(ukf->Q, 0, sizeof(double) * 6 * 6);
    for (int i = 0; i < 6; i++) {
        ukf->Q[i][i] = cfg.ukf_process_noise[i];
    }
    
    // Measurement noise from config
    memset(ukf->R, 0, sizeof(double) * 3 * 3);
    for (int i = 0; i < 3; i++) {
        ukf->R[i][i] = cfg.ukf_measurement_noise[i];
    }
    
    // UKF weights (alpha=1e-3, beta=2, kappa=0)
    double lambda = 1e-6 - 6;
    ukf->weights_mean[0] = lambda / (6 + lambda);
    ukf->weights_cov[0] = ukf->weights_mean[0] + (1 - 1e-6 + 2);
    for (int i = 1; i < UKF_SIGMA_POINTS; i++) {
        ukf->weights_mean[i] = 1 / (2 * (6 + lambda));
        ukf->weights_cov[i] = ukf->weights_mean[i];
    }
}

// [FIXED] Corrected GSL matrix type usage in UKF
void ukf_generate_sigma_points(UKF *ukf, double sigma_points[6][UKF_SIGMA_POINTS]) {
    // Create temporary real matrix for Cholesky decomposition
    gsl_matrix *P_real = gsl_matrix_alloc(6, 6);
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
        }
    }
    
    // Cholesky decomposition
    if (gsl_linalg_cholesky_decomp(P_real) != GSL_SUCCESS) {
        gsl_matrix_free(P_real);
        log_error("Cholesky decomposition failed");
        return;
    }
    
    // First point is mean
    for (int i = 0; i < 6; i++) {
        sigma_points[i][0] = ukf->x[i];
    }
    
    // Generate symmetric points
    double gamma = sqrt(6 + (1e-6 - 6)); // UKF scaling parameter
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
    
    // Predict sigma points through motion model (constant velocity)
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        sigma_points[0][i] += sigma_points[1][i] * dt; // x
        sigma_points[2][i] += sigma_points[3][i] * dt; // y
        sigma_points[4][i] += sigma_points[5][i] * dt; // z
    }
    
    // Recover mean and covariance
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
    
    // Add process noise
    for (int i = 0; i < 6; i++) {
        ukf->P[i][i] += ukf->Q[i][i];
    }
}

void ukf_update(UKF *ukf, double z[3]) {
    double sigma_points[6][UKF_SIGMA_POINTS];
    ukf_generate_sigma_points(ukf, sigma_points);
    
    // Transform sigma points to measurement space
    double z_points[3][UKF_SIGMA_POINTS];
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double x = sigma_points[0][i];
        double y = sigma_points[2][i];
        double z_pos = sigma_points[4][i];
        
        z_points[0][i] = sqrt(x*x + y*y + z_pos*z_pos); // Range
        z_points[1][i] = atan2(y, x);                  // Azimuth
        z_points[2][i] = atan2(z_pos, sqrt(x*x + y*y)); // Elevation
    }
    
    // Calculate mean measurement
    double z_mean[3] = {0};
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 3; j++) {
            z_mean[j] += ukf->weights_mean[i] * z_points[j][i];
        }
    }
    
    // Calculate innovation covariance
    double S[3][3] = {0};
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 3; j++) {
            double diff = z_points[j][i] - z_mean[j];
            for (int k = 0; k < 3; k++) {
                S[j][k] += ukf->weights_cov[i] * diff * (z_points[k][i] - z_mean[k]);
            }
        }
    }
    
    // Add measurement noise
    for (int i = 0; i < 3; i++) {
        S[i][i] += ukf->R[i][i];
    }
    
    // Calculate cross-covariance
    double Pxz[6][3] = {0};
    for (unsigned int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 6; j++) {
            double x_diff = sigma_points[j][i] - ukf->x[j];
            for (int k = 0; k < 3; k++) {
                Pxz[j][k] += ukf->weights_cov[i] * x_diff * (z_points[k][i] - z_mean[k]);
            }
        }
    }
    
    // Kalman gain
    double K[6][3];
    gsl_matrix *S_inv = gsl_matrix_alloc(3, 3);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            gsl_matrix_set(S_inv, i, j, S[i][j]);
        }
    }
    gsl_linalg_cholesky_decomp(S_inv);
    gsl_linalg_cholesky_invert(S_inv);
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 3; j++) {
            K[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                K[i][j] += Pxz[i][k] * gsl_matrix_get(S_inv, k, j);
            }
        }
    }
    
    // State update
    double innovation[3];
    for (int i = 0; i < 3; i++) {
        innovation[i] = z[i] - z_mean[i];
        // Angle wrapping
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
    
    // Covariance update
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            for (int k = 0; k < 3; k++) {
                ukf->P[i][j] -= K[i][k] * S[k][k] * K[j][k];
            }
        }
    }
    
    gsl_matrix_free(S_inv);
}

// =============== Socket Handling ===============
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

// =============== JSON Output ===============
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
        
        // Convert to lat/lon/altitude
        double lat, lon;
        offset_coordinates(cfg.sdr_position.lat, cfg.sdr_position.lon, 
                         tracked_targets[i].azimuth, tracked_targets[i].range,
                         &lat, &lon);
        cJSON_AddNumberToObject(tgt, "latitude", lat);
        cJSON_AddNumberToObject(tgt, "longitude", lon);
        cJSON_AddNumberToObject(tgt, "altitude", tracked_targets[i].altitude);
        
        // Check for threshold triggers
        cJSON *alerts = cJSON_CreateArray();
        
        // Velocity threshold check
        if (tracked_targets[i].velocity > cfg.min_velocity_kph) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_velocity"));
        }
        
        // Altitude change threshold check
        if (i > 0 && i < MAX_TARGETS && fabs(tracked_targets[i].altitude - tracked_targets[i].prev_altitude) > cfg.altitude_change_m) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_altitude_change"));
        }
        
        // Angle change threshold check
        if (i > 0 && fabs(tracked_targets[i].azimuth - tracked_targets[i].prev_azimuth) > cfg.angle_threshold_deg) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("high_angle_change"));
        }
        
        // Confidence threshold check
        if (tracked_targets[i].confidence < cfg.min_confidence) {
            cJSON_AddItemToArray(alerts, cJSON_CreateString("low_confidence"));
        }
        
        // Only add alerts if any were triggered
        if (cJSON_GetArraySize(alerts) > 0) {
            cJSON_AddItemToObject(tgt, "alerts", alerts);
        } else {
            cJSON_Delete(alerts);
        }
        
        cJSON_AddItemToArray(targets_array, tgt);
        
        // Update previous values for next iteration
        if (i < MAX_TARGETS - 1) {
            tracked_targets[i+1].prev_azimuth = tracked_targets[i].azimuth;
            tracked_targets[i+1].prev_altitude = tracked_targets[i].altitude;
        }
    }
    
    cJSON_AddItemToObject(root, "targets", targets_array);
    export_ambiguity_matrix(root);

    // === NEW: Export ambiguity_peaks per SDR ===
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

    // === Timestamp ===
    SYSTEMTIME st;
    GetLocalTime(&st);
    char timestamp[32];
    sprintf(timestamp, "%02d:%02d:%02d.%03d", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    cJSON_AddStringToObject(root, "timestamp", timestamp);

    // === Send JSON ===
    char *json = cJSON_PrintUnformatted(root);
    try_send(&client_main, json, (int)strlen(json), 0);
    try_send(&client_detect, json, (int)strlen(json), 0);
    try_send(&client_data, json, (int)strlen(json), 0);
    cJSON_Delete(root);
    free(json);
}

// =============== SDR Callbacks ===============
void StreamACallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                     unsigned int numSamples, unsigned int reset, void *cbContext) {
    UNREFERENCED_PARAMETER(params);
    UNREFERENCED_PARAMETER(reset);
    
    DeviceContext *ctx = (DeviceContext *)cbContext;
    if (!ctx) return;

    EnterCriticalSection(&cs);

    total_samples[ctx->deviceIndex][0] += numSamples;

    DWORD now = GetTickCount();
    if (now - last_report_time[ctx->deviceIndex][0] > REPORT_INTERVAL_MS) {
        printf("[INFO] SDR %d Channel A: %lu total samples\n",
               ctx->deviceIndex, total_samples[ctx->deviceIndex][0]);
        last_report_time[ctx->deviceIndex][0] = now;
    }
    for (int i = 0; i < MAX_SAMPLES && i < (int)numSamples; i++) {
        xi_all[ctx->deviceIndex * 2][i] = xi[i];
        xq_all[ctx->deviceIndex * 2][i] = xq[i];
    }
    seen[ctx->deviceIndex * 2] = 1;

    if (!channelA_reported[ctx->deviceIndex]) {
        printf("SDR %d (Serial: %s): Channel A receiving\n", ctx->deviceIndex, ctx->dev.SerNo);
        channelA_reported[ctx->deviceIndex] = 1;
    }

    LeaveCriticalSection(&cs);
}

void StreamBCallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                     unsigned int numSamples, unsigned int reset, void *cbContext) {
    UNREFERENCED_PARAMETER(params);
    UNREFERENCED_PARAMETER(reset);
    
    DeviceContext *ctx = (DeviceContext *)cbContext;
    if (!ctx) return;

    EnterCriticalSection(&cs);

    total_samples[ctx->deviceIndex][1] += numSamples;

    DWORD now = GetTickCount();
    if (now - last_report_time[ctx->deviceIndex][1] > REPORT_INTERVAL_MS) {
        printf("[INFO] SDR %d Channel B: %lu total samples\n",
               ctx->deviceIndex, total_samples[ctx->deviceIndex][1]);
        last_report_time[ctx->deviceIndex][1] = now;
    }

    for (int i = 0; i < MAX_SAMPLES && i < (int)numSamples; i++) {
        xi_all[ctx->deviceIndex * 2 + 1][i] = xi[i];
        xq_all[ctx->deviceIndex * 2 + 1][i] = xq[i];
    }
    seen[ctx->deviceIndex * 2 + 1] = 1;

    if (!channelB_reported[ctx->deviceIndex]) {
        printf("SDR %d (Serial: %s): Channel B receiving\n", ctx->deviceIndex, ctx->dev.SerNo);
        channelB_reported[ctx->deviceIndex] = 1;
    }

    LeaveCriticalSection(&cs);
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
}

void EventCallback(sdrplay_api_EventT ev, sdrplay_api_TunerSelectT tuner,
                 sdrplay_api_EventParamsT *params, void *cbContext) {
    UNREFERENCED_PARAMETER(tuner);
    UNREFERENCED_PARAMETER(params);
    DeviceContext *ctx = (DeviceContext *)cbContext;
    switch (ev) {
        case sdrplay_api_GainChange:
            break;
        case sdrplay_api_PowerOverloadChange:
            sdrplay_api_Update(ctx->dev.dev, ctx->dev.tuner,
                             sdrplay_api_Update_Ctrl_OverloadMsgAck,
                             sdrplay_api_Update_Ext1_None);
            break;
        default:
            break;
    }
}

void network_thread(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    while (running) {
        try_accept(sock_main, &client_main);
        try_accept(sock_detect, &client_detect);
        try_accept(sock_data, &client_data);
        Sleep(100);
    }
    _endthread();
}

// =============== Main Processing ===============
void process_samples(void) {
    // Local copies of shared data to minimize lock time
    short xi_local[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
    short xq_local[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
    bool all_ready = true;

    // ===== PHASE 1: Protected data access =====
    EnterCriticalSection(&cs);
    
    // Debug prints (protected)
    check_buffers();
    for (int sdr = 0; sdr < MAX_DEVICES; sdr++) {
    // Channel A
    printf("[DEBUG] SDR %d, Channel A: I: ", sdr);
    for (int i = 0; i < 8; i++) printf("%d ", xi_all[sdr * 2][i]);
    printf("\n[DEBUG] SDR %d, Channel A: Q: ", sdr);
    for (int i = 0; i < 8; i++) printf("%d ", xq_all[sdr * 2][i]);
    printf("\n");
    // Channel B
    printf("[DEBUG] SDR %d, Channel B: I: ", sdr);
    for (int i = 0; i < 8; i++) printf("%d ", xi_all[sdr * 2 + 1][i]);
    printf("\n[DEBUG] SDR %d, Channel B: Q: ", sdr);
    for (int i = 0; i < 8; i++) printf("%d ", xq_all[sdr * 2 + 1][i]);
    printf("\n");
    }
    fflush(stdout);

    // Check and copy data (protected)
    for (int i = 0; i < MAX_DEVICES * 2; i += 2) {
        printf("[CHECK] SDR %d A:%d B:%d\n", i/2, seen[i], seen[i+1]);
        if (!seen[i] || !seen[i+1]) {
            all_ready = false;
            break;
        }
        memcpy(xi_local[i], xi_all[i], MAX_SAMPLES * sizeof(short));
        memcpy(xq_local[i], xq_all[i], MAX_SAMPLES * sizeof(short));
    }

    if (!all_ready) {
        LeaveCriticalSection(&cs);
        return;
    }

    // Initialize metrics (thread-safe due to static var)
    static bool metrics_initialized = false;
    if (!metrics_initialized) {
        for (int sdr = 0; sdr < MAX_DEVICES; sdr++) {
            signal_metrics[sdr] = (SignalMetrics){
                .signal_strength = -60.0,
                .snr = 20.0,
                .phase_stability = 1.0,
                .avg_power = -70.0,    // [NEW] Initialize new fields
                .peak_power = -60.0,   // [NEW]
                .noise_floor = -80.0   // [NEW]
            };
        }
        metrics_initialized = true;
    }
    LeaveCriticalSection(&cs);  // Release lock ASAP

    // ===== PHASE 2: Unprotected heavy processing =====
    for (int sdr = 0; sdr < MAX_DEVICES; sdr++) {
        // Compute FFT with windowing
        compute_fft_windowed(
            xi_local[sdr * 2], 
            xq_local[sdr * 2], 
            cfg.max_samples, 
            rd_maps[sdr].range_bins
        );

        // [NEW] Enhanced signal metrics calculation
        double total_power = 0, max_power = 0;
        for (int i = 0; i < cfg.max_samples/2; i++) {
            total_power += rd_maps[sdr].range_bins[i];
            if (rd_maps[sdr].range_bins[i] > max_power) {
                max_power = rd_maps[sdr].range_bins[i];
            }
        }
        double avg_power = total_power / (cfg.max_samples/2);
        double noise_floor = avg_power - max_power;
        
        signal_metrics[sdr].signal_strength = 10 * log10(max_power + 1e-10);
        signal_metrics[sdr].snr = 10 * log10(max_power / (noise_floor + 1e-10));
        signal_metrics[sdr].avg_power = 10 * log10(avg_power + 1e-10);
        signal_metrics[sdr].peak_power = 10 * log10(max_power + 1e-10);
        signal_metrics[sdr].noise_floor = 10 * log10(noise_floor + 1e-10);

        // MUSIC processing
        double xi_ant[6][MAX_SAMPLES];
        double xq_ant[6][MAX_SAMPLES];
        for (int i = 0; i < 6; i++) {
            memcpy(xi_ant[i], xi_local[i], cfg.max_samples * sizeof(short));
            memcpy(xq_ant[i], xq_local[i], cfg.max_samples * sizeof(short));
        }

        double azimuth_spectrum[360] = {0};
        double elevation_spectrum[90] = {0};
        music_algorithm(xi_ant, xq_ant, cfg.max_samples, azimuth_spectrum, elevation_spectrum);

        // Peak detection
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

        // OS-CFAR detection
        index_t targets[MAX_TARGETS] = {0};
        os_cfar_detection(rd_maps[sdr].range_bins, (index_t)(2 * cfg.max_samples - 1), targets);

        // UKF tracking (protected update)
        EnterCriticalSection(&cs);
        for (int i = 0; i < MAX_TARGETS && targets[i] != 0; i++) {
            double range = (targets[i] - cfg.max_samples) * (SPEED_OF_LIGHT / cfg.sample_rate);
            double z[3] = {range, max_az, max_el};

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
            }
        }
        LeaveCriticalSection(&cs);
    }

    // ===== PHASE 3: Protected output =====
    EnterCriticalSection(&cs);
    send_targets_json();
    
    static int current_sdr_csv = 0;
    save_ambiguity_matrix_to_csv(current_sdr_csv);
    current_sdr_csv = (current_sdr_csv + 1) % MAX_DEVICES;
   
    LeaveCriticalSection(&cs);
}

void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, double distance_m,
                        double *out_lat, double *out_lon) {
    double R = 6371000.0;  // Earth radius in meters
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

// =============== Configuration Loading ===============
bool load_config(const char *filename, Config *config) {
    FILE *file = fopen(filename, "rb");
    if (!file) {
        char error_msg[256];
        sprintf(error_msg, "Failed to open config file: %s (Error: %d)", filename, errno);
        log_error(error_msg);
        
        // ===== COMPLETE DEFAULT CONFIG =====
        printf("Using default configuration values\n");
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
            // Antenna array defaults
            .antenna_array = {
                .num_antennas = 6,
                .wavelength = 0.1,
                .positions = {
                    {0, 0, 0}, {0.5, 0, 0}, {0, 0.5, 0},
                    {0.5, 0.5, 0}, {0, 0, 0.5}, {0.5, 0, 0.5}
                }
            },
            // UKF noise parameters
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
  
    // Parse signal processing parameters
    cJSON *sigproc = cJSON_GetObjectItem(root, "signal_processing");
    if (sigproc) {
        config->sample_rate = cJSON_GetObjectItem(sigproc, "sample_rate")->valueint;
        config->decimation_factor = cJSON_GetObjectItem(sigproc, "decimation_factor")->valueint;
        config->max_samples = cJSON_GetObjectItem(sigproc, "max_samples")->valueint;
        config->cfar_guard_cells = cJSON_GetObjectItem(sigproc, "cfar_guard_cells")->valueint;
        config->cfar_training_cells = cJSON_GetObjectItem(sigproc, "cfar_training_cells")->valueint;
        config->cfar_threshold_db = cJSON_GetObjectItem(sigproc, "cfar_threshold_db")->valuedouble;
        config->music_resolution_deg = cJSON_GetObjectItem(sigproc, "music_resolution_deg")->valuedouble;
        
        // Ensure max_samples doesn't exceed our buffer size
        if (config->max_samples > MAX_SAMPLES) {
            config->max_samples = MAX_SAMPLES;
        }
    }

    // Parse SDR position
    cJSON *sdr_pos = cJSON_GetObjectItem(root, "sdr_position");
    if (sdr_pos) {
        config->sdr_position.lat = cJSON_GetObjectItem(sdr_pos, "lat")->valuedouble;
        config->sdr_position.lon = cJSON_GetObjectItem(sdr_pos, "lon")->valuedouble;
        config->sdr_position.height = cJSON_GetObjectItem(sdr_pos, "height")->valuedouble;
    }

    // Parse transmitters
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

    // Parse antenna array configuration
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

    // Parse target output settings
    cJSON *out = cJSON_GetObjectItem(root, "target_output");
    if (out) {
        config->target_output.include_velocity = cJSON_GetObjectItem(out, "include_velocity")->valueint;
        config->target_output.include_angle = cJSON_GetObjectItem(out, "include_angle")->valueint;
        config->target_output.include_timestamp = cJSON_GetObjectItem(out, "include_timestamp")->valueint;
        config->target_output.report_unrealistic_objects = cJSON_GetObjectItem(out, "report_unrealistic_objects")->valueint;
        config->target_output.max_targets_per_device = cJSON_GetObjectItem(out, "max_targets_per_device")->valueint;
    }

    // Parse tracking parameters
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

    // Parse trigger thresholds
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

// The RunDevice thread function that handles each SDR
unsigned __stdcall RunDevice(void *arg) {
    DeviceContext *ctx = (DeviceContext *)arg;
    sdrplay_api_ErrT local_err;

    printf("[DEBUG] RunDevice started for index=%d, Serial=%s\n",
           ctx->deviceIndex, ctx->dev.SerNo);

    local_err = sdrplay_api_SelectDevice(&ctx->dev);
    if (local_err != sdrplay_api_Success) {
        printf("\n[ERROR] Failed to select SDR device %d (Serial: %s)\n",
               ctx->deviceIndex + 1, ctx->dev.SerNo);
        printf("[PAUSE] Press Enter to continue...\n");
        getchar();
        return 1;
    }
    
    local_err = sdrplay_api_GetDeviceParams(ctx->dev.dev, &ctx->params);
    if (local_err != sdrplay_api_Success) return 1;

    sdrplay_api_RxChannelParamsT *chA = ctx->params->rxChannelA;
    sdrplay_api_RxChannelParamsT *chB = ctx->params->rxChannelB;
    
    double freq = devices[ctx->deviceIndex].frequency;
    chA->tunerParams.rfFreq.rfHz = freq;
    chB->tunerParams.rfFreq.rfHz = freq;
    chA->tunerParams.bwType = chB->tunerParams.bwType = sdrplay_api_BW_1_536;
    chA->tunerParams.ifType = chB->tunerParams.ifType = sdrplay_api_IF_Zero;
    chA->ctrlParams.agc.enable = chB->ctrlParams.agc.enable = 1;
    chA->ctrlParams.decimation.enable = chB->ctrlParams.decimation.enable = 1;
    chA->ctrlParams.decimation.decimationFactor = 
    chB->ctrlParams.decimation.decimationFactor = DECIMATION_FACTOR;

    ctx->cbFns.StreamACbFn = StreamACallback;
    ctx->cbFns.StreamBCbFn = StreamBCallback;
    ctx->cbFns.EventCbFn = EventCallback;

    printf("[DEBUG] Device %d: Serial=%s, FreqA=%.1f MHz, FreqB=%.1f MHz\n",
           ctx->deviceIndex + 1,
           ctx->dev.SerNo,
           chA->tunerParams.rfFreq.rfHz / 1e6,
           chB->tunerParams.rfFreq.rfHz / 1e6);
    local_err = sdrplay_api_Init(ctx->dev.dev, &ctx->cbFns, ctx);
    if (local_err != sdrplay_api_Success) return 1;

    while (!first_reading_done && running) {
        Sleep(100);
    }

    while (running) {
        Sleep(100);
    }

    sdrplay_api_Uninit(ctx->dev.dev);
    sdrplay_api_ReleaseDevice(&ctx->dev);
    return 0;
}

// =============== Main Function ===============
int main() {
    gsl_set_error_handler_off();

    // 1. Initialize Winsock
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        log_error("WSAStartup failed");
        return 1;
    }

    // 2. Initialize critical section
    InitializeCriticalSection(&cs);

   

    // ✅ Φόρτωσε τις συχνότητες SDR από PR1-6.json
    if (!load_json_config("PR1-6.json")) {
        fprintf(stderr, "[ERROR] Failed to load PR1-6.json\n");
        return 1;
    }

         
    
    // Show current working directory for debugging
    char cwd[1024];
    if (_getcwd(cwd, sizeof(cwd)) != NULL) {
        printf("\nCurrent working dir: %s\n", cwd);
    }

    // Initialize SDRplay API
    printf("\n[2/6] Initializing SDRplay API...\n");
    err = sdrplay_api_Open();
    if (err != sdrplay_api_Success) {
        printf("[ERROR] Failed to open SDR API: %s\n", sdrplay_api_GetErrorString(err));
        WSACleanup();
        return 1;
    }
    printf("[OK] SDRplay API opened successfully\n");

    printf("\n[3/6] Locking device API...\n");
    err = sdrplay_api_LockDeviceApi();
    if (err != sdrplay_api_Success) {
        printf("[ERROR] Failed to lock API: %s\n", sdrplay_api_GetErrorString(err));
        WSACleanup();
        sdrplay_api_Close();
        return 1;
    }
    printf("[OK] SDRplay API locked successfully\n");

    // Discover devices
    sdrplay_api_DeviceT devs[MAX_DEVICES];
    unsigned int ndev;
    printf("\n[4/6] Discovering SDR devices...\n");
    err = sdrplay_api_GetDevices(devs, &ndev, MAX_DEVICES);
    if (err != sdrplay_api_Success || ndev < MAX_DEVICES) {
        printf("[ERROR] Failed to find required number of devices (found %d, need %d)\n", ndev, MAX_DEVICES);
        WSACleanup();
        sdrplay_api_Close();
        return 1;
    }
    printf("[OK] Found %d SDR devices\n", ndev);

    // Print device info
    DeviceContext ctxs[MAX_DEVICES];
    for (int i = 0; i < MAX_DEVICES && i < ndev; i++) {
        printf("  SDR %d: Serial=%s, HWVer=%d, Tuner=%s\n",
               i+1, devs[i].SerNo, devs[i].hwVer,
               devs[i].tuner == sdrplay_api_Tuner_A ? "A" : "B");
    }

    // Assign frequencies and configure devices
    printf("\n[5/6] Configuring SDR devices with fixed frequencies...\n");
    for (int i = 0; i < MAX_DEVICES; i++) {
        ctxs[i].deviceIndex = i;
        ctxs[i].dev = devs[i];
        ctxs[i].dev.tuner = sdrplay_api_Tuner_Both;
        ctxs[i].dev.rspDuoMode = sdrplay_api_RspDuoMode_Dual_Tuner;
        ctxs[i].dev.rspDuoSampleFreq = cfg.sample_rate;

        // Assign fixed frequency to each SDR
        double freq = devices[i].frequency;
        printf("  SDR %d (Serial: %s) assigned %.2f MHz\n",
               i+1, ctxs[i].dev.SerNo, freq / 1e6);
    }

    // Unlock the SDR API so threads can Init
    sdrplay_api_UnlockDeviceApi();

    // Create array of stable context pointers
    DeviceContext *ctx_ptrs[MAX_DEVICES];
    for (int i = 0; i < MAX_DEVICES; i++) {
        ctx_ptrs[i] = &ctxs[i];
    }

    // Start SDR threads
    printf("\n[6/6] Starting SDR capture threads...\n");
    HANDLE threads[MAX_DEVICES + 1];
    for (int i = 0; i < MAX_DEVICES; i++) {
        threads[i] = (HANDLE)_beginthreadex(NULL, 0, RunDevice, (void*)ctx_ptrs[i], 0, NULL);
        if (threads[i] == 0) {
            printf("[ERROR] Failed to start thread for SDR %d\n", i + 1);
            running = false;
            break;
        }
        printf("[OK] Started thread for SDR %d (Serial: %s)\n", i+1, ctxs[i].dev.SerNo);
    }

    // Add warm-up period for SDRs to stabilize
    printf("\n=== Warm-up Phase ===\n");
    printf("Allowing 2 seconds for SDRs to stabilize...\n");
    Sleep(2000);

    // Wait for initial readings from all devices
    printf("\n=== Signal Validation Phase ===\n");
    wait_for_valid_sdr_block();

    // Start periodic signal quality reporting
    printf("\n=== Signal Monitoring ===\n");
    printf("Starting periodic signal quality reporting every 5 seconds...\n");
    printf("Press 'q' to quit monitoring and begin processing\n\n");

    DWORD last_report_time = GetTickCount();
    bool signals_valid = false;
    
    while (!signals_valid && running) {
        if (_kbhit()) {
            int c = _getch(); 
            if (c == 'q' || c == 'Q') {
                printf("\nUser requested to proceed despite signal quality\n");
                signals_valid = true;
                break;
            }
        }

        if (GetTickCount() - last_report_time >= 5000) {  // Report every 5 seconds
            EnterCriticalSection(&cs);
            
            printf("\n=== Signal Quality Report ===\n");
            printf("Time: %lu ms\n", GetTickCount());

            bool all_good = true;
            for (int i = 0; i < MAX_DEVICES; i++) {
                // Channel A - Single line format
                printf("SDR %d (Serial: %s): Channel A: Frequency: %.1fMHz, "
                       "Signal Strength: %.2f dB, SNR: %.2f dB, Phase Stability: %.2f, "
                       "Avg Power: %.2f dB, Peak Power: %.2f dB, Noise Floor: %.2f dB",
                       i+1, 
                       ctxs[i].dev.SerNo,
                       devices[i].frequency / 1e6,  // Convert Hz to MHz
                       signal_metrics[i].signal_strength,
                       signal_metrics[i].snr,
                       signal_metrics[i].phase_stability,
                       signal_metrics[i].avg_power,
                       signal_metrics[i].peak_power,
                       signal_metrics[i].noise_floor);

                // Channel B - Single line format
                printf("\nSDR %d (Serial: %s): Channel B: Frequency: %.1fMHz, "
                       "Signal Strength: %.2f dB, SNR: %.2f dB, Phase Stability: %.2f",
                       i+1,
                       ctxs[i].dev.SerNo,
                       devices[i].frequency / 1e6,
                       signal_metrics[i+MAX_DEVICES].signal_strength,
                       signal_metrics[i+MAX_DEVICES].snr,
                       signal_metrics[i+MAX_DEVICES].phase_stability);

                // Quality threshold checks
                if (signal_metrics[i].snr < 15.0 || 
                    signal_metrics[i+MAX_DEVICES].snr < 15.0 ||
                    signal_metrics[i].phase_stability < 0.8 ||
                    signal_metrics[i+MAX_DEVICES].phase_stability < 0.8) {
                    all_good = false;
                    printf(", [WARNING] Signal quality below threshold!");
                }

                // Add blank line after each tuner pair
                printf("\n\n");
            }

            if (!all_good) {
                printf("[WARNING] Some signals don't meet quality criteria - waiting...\n");
                printf("Press 'q' to proceed anyway or wait for improvement\n");
            }
            else {
                 printf("[OK] All signals meet quality criteria - proceeding to processing\n");
            }
            
            LeaveCriticalSection(&cs);
            last_report_time = GetTickCount();
        }
        
        Sleep(100);
    }

    // Only proceed to main processing if signals are valid or user forced it
    if (signals_valid) {
        printf("\n=== Main Processing Phase ===\n");
        printf("Starting main radar processing...\n");
        
        // Display initial tuner readings
        display_tuner_readings(ctxs);

        // Initialize UKF trackers using values from JSON config
        double init_state[6] = {0};
        double init_cov[6][6] = {
            {cfg.ukf_process_noise[0],0,0,0,0,0},
            {0,cfg.ukf_process_noise[1],0,0,0,0},
            {0,0,cfg.ukf_process_noise[2],0,0,0},
            {0,0,0,cfg.ukf_process_noise[3],0,0},
            {0,0,0,0,cfg.ukf_process_noise[4],0},
            {0,0,0,0,0,cfg.ukf_process_noise[5]}};
        
        for (int i = 0; i < MAX_TARGETS; i++) {
            ukf_init(&ukf_trackers[i], init_state, init_cov);
        }

        // Precompute steering vectors for MUSIC
        precompute_steering_vectors();

        // Setup network listeners
        setup_listener(&sock_main, PORT_MAIN);
        setup_listener(&sock_detect, PORT_DETECT);
        setup_listener(&sock_data, PORT_DATA);

        // Start network thread
        _beginthread(network_thread, 0, NULL);
        printf("Sending data on port %d...\n", PORT_DATA);

        // Main processing loop
        while (running) {
            process_samples();
            Sleep(100); // Control processing rate
        }
    }

    // Cleanup
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (ctxs[i].dev.dev) {  // Check if device was initialized
            sdrplay_api_Uninit(ctxs[i].dev.dev);
        }
    }
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (threads[i]) {
            WaitForSingleObject(threads[i], 1000); // Wait for thread to finish
            CloseHandle(threads[i]);
        }
    }

    sdrplay_api_Close();
    WSACleanup();
    DeleteCriticalSection(&cs);
    return 0;
}