#ifndef CALIBRATION_CORE_H
#define CALIBRATION_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    HCSR04_OK = 0,
    HCSR04_ERR_STUCK_HIGH,
    HCSR04_ERR_NO_RISE,
    HCSR04_ERR_NO_FALL,
    HCSR04_ERR_OUT_OF_RANGE,
} hcsr04_err_t;

typedef struct {
    bool valid;
    hcsr04_err_t err;
    int64_t echo_us;
    float dist_cm;
    float height_cm;
} hcsr04_sample_t;

typedef struct {
    uint32_t valid_count;
    uint32_t total_count;
    hcsr04_err_t last_err;
    int64_t last_raw_us;
    float dist_mean_cm;
    float dist_median_cm;
    float dist_std_cm;
    float height_mean_cm;
    float height_median_cm;
} hcsr04_stats_t;

typedef enum {
    CAL_MODE_IDLE = 0,
    CAL_MODE_PROD,
    CAL_MODE_STEP,
    CAL_MODE_SWEEP,
} cal_mode_t;

typedef struct {
    float target_height_cm;
    float kp;
    float ki;
    float kd;
} pid_config_t;

typedef struct {
    float error_cm;
    float ff_term;
    float p_term;
    float i_term;
    float d_term;
} pid_telemetry_t;

typedef struct {
    float duty_pct;
    float fan_rpm;
    float actual_fs_hz;
    float tube_height_cm;
    uint32_t sample_period_ms;
    bool streaming;
    cal_mode_t mode;
    pid_config_t pid;
    pid_telemetry_t pid_telem;
    hcsr04_sample_t last_sample;
    size_t csv_len;
    bool csv_truncated;
} cal_status_t;

void cal_core_init(void);

/* Operating mode control (starts in PROD mode; switch to CAL for manual/step/sweep) */
bool cal_enter_prod_mode(void);
bool cal_enter_cal_mode(void);
cal_mode_t cal_get_mode(void);

/* PID configuration (thread-safe) */
bool cal_set_target_height_cm(float height_cm);
float cal_get_target_height_cm(void);
bool cal_set_pid_gains(float kp, float ki, float kd);
pid_config_t cal_get_pid_config(void);
void cal_reset_pid(void);

/* Thread-safe parameter getters/setters */
void cal_set_duty_pct(float pct);
float cal_get_duty_pct(void);
float cal_get_fan_rpm(void);

/* Open-loop PWM <-> distance/height lookup table interpolation */
float cal_interp_duty_for_dist(float target_dist_cm);
float cal_interp_duty_for_height(float target_height_cm);
size_t cal_get_lut_size(void);
bool cal_get_lut_entry(size_t idx, float *pwm_pct, float *dist_cm);

bool cal_set_tube_height_cm(float height_cm);
float cal_get_tube_height_cm(void);

bool cal_set_sample_period_ms(uint32_t period_ms);
uint32_t cal_get_sample_period_ms(void);

void cal_set_streaming(bool enable);
bool cal_get_streaming(void);

void cal_emergency_stop(void);
void cal_request_abort(void);

/* HC-SR04 measurement helpers */
hcsr04_sample_t cal_measure_once(void);
hcsr04_stats_t cal_measure_stats(uint32_t num_samples);

/* Status snapshot (also refreshes measurement if idle and refresh == true) */
cal_status_t cal_get_status(bool refresh_sensor);

/* Blocking calibration runs (used by Serial CLI or background task) */
bool cal_run_step_response(float target_duty, uint32_t duration_ms, uint32_t pre_ms);
bool cal_run_pwm_sweep(float start_pct, float end_pct, float step_pct, uint32_t settle_ms);

/* Non-blocking launchers (used by Web Server so HTTP requests return immediately) */
bool cal_start_step_async(float target_duty, uint32_t duration_ms, uint32_t pre_ms);
bool cal_start_sweep_async(float start_pct, float end_pct, float step_pct, uint32_t settle_ms);

/* Copy last recorded step/sweep CSV into caller buffer (returns bytes copied) */
size_t cal_copy_csv(char *dst, size_t dst_size);

/* Optional hook to poll external abort sources (e.g. UART 'x' key) */
typedef bool (*cal_abort_poll_fn_t)(void);
void cal_set_abort_poll_cb(cal_abort_poll_fn_t cb);

#endif /* CALIBRATION_CORE_H */
