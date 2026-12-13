#include "calibration_core.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "calibration_config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static inline TickType_t ms_to_ticks_min1(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);
    return (ticks > 0) ? ticks : 1;
}

/* ============================================================================
 * Internal State
 * ============================================================================ */

static SemaphoreHandle_t s_state_mutex = NULL;
static SemaphoreHandle_t s_sensor_mutex = NULL;
static SemaphoreHandle_t s_echo_done_sem = NULL;
static portMUX_TYPE s_trig_spinlock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_tach_spinlock = portMUX_INITIALIZER_UNLOCKED;

static volatile bool s_echo_waiting = false;
static volatile int64_t s_echo_rise_us = 0;
static volatile int64_t s_echo_pulse_us = -1;

/* Tachometer ISR state (rolling median window of pulse intervals) */
static int64_t s_tach_last_edge_us = 0;
static int64_t s_tach_intervals_us[FAN_TACH_WINDOW_SIZE];
static uint8_t s_tach_idx = 0;
static uint8_t s_tach_filled = 0;

static float s_duty_pct = 0.0f;
static float s_tube_height_cm = DEFAULT_TUBE_HEIGHT_CM;
static uint32_t s_sample_period_ms = DEFAULT_SAMPLE_PERIOD_MS;
static bool s_streaming = false;
static volatile bool s_abort_requested = false;
static cal_mode_t s_mode = CAL_MODE_PROD;
static cal_abort_poll_fn_t s_abort_poll_cb = NULL;

static pid_config_t s_pid = {
    .target_height_cm = DEFAULT_TARGET_HEIGHT_CM,
    .kp               = DEFAULT_PID_KP,
    .ki               = DEFAULT_PID_KI,
    .kd               = DEFAULT_PID_KD,
};
static pid_telemetry_t s_pid_telem = {0};
static volatile bool s_pid_reset_requested = true;

static hcsr04_sample_t s_last_sample = {
    .valid     = false,
    .err       = HCSR04_ERR_NO_RISE,
    .echo_us   = -1,
    .dist_cm   = -1.0f,
    .height_cm = -1.0f,
};
static int64_t s_last_meas_us = 0;
static float s_meas_period_ema_s = 0.0f;

static char s_csv_buf[WEB_CSV_BUF_SIZE];
static size_t s_csv_len = 0;
static bool s_csv_truncated = false;

/* ============================================================================
 * CSV Buffer Helpers
 * ============================================================================ */

static void csv_reset(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_csv_len = 0;
    s_csv_truncated = false;
    s_csv_buf[0] = '\0';
    xSemaphoreGive(s_state_mutex);
}

static void csv_appendf(const char *fmt, ...)
{
    char line[192];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    if (n <= 0) {
        return;
    }

    /* Always mirror to UART serial console */
    fputs(line, stdout);

    size_t copy_len = (size_t)n;
    if (copy_len >= sizeof(line)) {
        copy_len = sizeof(line) - 1U;
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_csv_len + copy_len < sizeof(s_csv_buf)) {
        memcpy(s_csv_buf + s_csv_len, line, copy_len);
        s_csv_len += copy_len;
        s_csv_buf[s_csv_len] = '\0';
    } else {
        s_csv_truncated = true;
    }
    xSemaphoreGive(s_state_mutex);
}

/* ============================================================================
 * Hardware Initialization
 * ============================================================================ */

static void fan_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = FAN_PWM_LEDC_MODE,
        .duty_resolution = FAN_PWM_RESOLUTION,
        .timer_num       = FAN_PWM_TIMER,
        .freq_hz         = FAN_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    uint32_t init_duty = FAN_PWM_INVERT ? FAN_PWM_MAX_DUTY : 0U;
    ledc_channel_config_t ch_cfg = {
        .gpio_num   = FAN_PWM_GPIO,
        .speed_mode = FAN_PWM_LEDC_MODE,
        .channel    = FAN_PWM_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = FAN_PWM_TIMER,
        .duty       = init_duty,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

static void IRAM_ATTR hcsr04_echo_isr(void *arg)
{
    (void)arg;
    if (!s_echo_waiting) {
        return;
    }

    int64_t now = esp_timer_get_time();
    if (gpio_get_level(HCSR04_ECHO_GPIO) == 1) {
        s_echo_rise_us = now;
    } else if (s_echo_rise_us > 0) {
        s_echo_pulse_us = now - s_echo_rise_us;
        s_echo_waiting = false;
        BaseType_t hp_woken = pdFALSE;
        xSemaphoreGiveFromISR(s_echo_done_sem, &hp_woken);
        if (hp_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

static void hcsr04_init(void)
{
    gpio_config_t trig_cfg = {
        .pin_bit_mask = (1ULL << HCSR04_TRIG_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&trig_cfg));
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));

    gpio_config_t echo_cfg = {
        .pin_bit_mask = (1ULL << HCSR04_ECHO_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&echo_cfg));

    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(isr_err);
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(HCSR04_ECHO_GPIO, hcsr04_echo_isr, NULL));
}

static void IRAM_ATTR fan_tach_isr(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&s_tach_spinlock);
    if (s_tach_last_edge_us > 0) {
        int64_t dt = now - s_tach_last_edge_us;
        if (dt > FAN_TACH_TIMEOUT_US) {
            /* Long gap (e.g., fan restarted): reset stale window */
            s_tach_idx = 0;
            s_tach_filled = 0;
            s_tach_last_edge_us = now;
        } else if (dt >= FAN_TACH_MIN_PULSE_US) {
            s_tach_intervals_us[s_tach_idx] = dt;
            s_tach_idx = (uint8_t)((s_tach_idx + 1U) % FAN_TACH_WINDOW_SIZE);
            if (s_tach_filled < FAN_TACH_WINDOW_SIZE) {
                s_tach_filled++;
            }
            s_tach_last_edge_us = now;
        }
    } else {
        s_tach_last_edge_us = now;
    }
    portEXIT_CRITICAL_ISR(&s_tach_spinlock);
}

static void fan_tach_init(void)
{
    gpio_config_t tach_cfg = {
        .pin_bit_mask = (1ULL << FAN_TACH_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&tach_cfg));

    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(isr_err);
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(FAN_TACH_GPIO, fan_tach_isr, NULL));
}

static void pid_control_task(void *arg);

void cal_core_init(void)
{
    s_state_mutex = xSemaphoreCreateMutex();
    s_sensor_mutex = xSemaphoreCreateMutex();
    s_echo_done_sem = xSemaphoreCreateBinary();
    configASSERT(s_state_mutex != NULL && s_sensor_mutex != NULL && s_echo_done_sem != NULL);

    fan_pwm_init();
    fan_tach_init();
    hcsr04_init();

    BaseType_t ok = xTaskCreate(pid_control_task, "prod_pid", 4096, NULL, 6, NULL);
    configASSERT(ok == pdPASS);
}

/* ============================================================================
 * Thread-Safe Parameter Accessors
 * ============================================================================ */

static void apply_duty_locked(float pct)
{
    if (pct < 0.0f) {
        pct = 0.0f;
    } else if (pct > 100.0f) {
        pct = 100.0f;
    }

    uint32_t counts = (uint32_t)lroundf((pct / 100.0f) * (float)FAN_PWM_MAX_DUTY);
    if (counts > FAN_PWM_MAX_DUTY) {
        counts = FAN_PWM_MAX_DUTY;
    }

    uint32_t hw_counts = FAN_PWM_INVERT ? (FAN_PWM_MAX_DUTY - counts) : counts;

    ESP_ERROR_CHECK(ledc_set_duty(FAN_PWM_LEDC_MODE, FAN_PWM_CHANNEL, hw_counts));
    ESP_ERROR_CHECK(ledc_update_duty(FAN_PWM_LEDC_MODE, FAN_PWM_CHANNEL));
    s_duty_pct = pct;
}

void cal_set_duty_pct(float pct)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    apply_duty_locked(pct);
    xSemaphoreGive(s_state_mutex);
}

static void cal_set_prod_output(float pct, float err_cm, float ff, float p, float i, float d)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_mode == CAL_MODE_PROD) {
        apply_duty_locked(pct);
        s_pid_telem.error_cm = err_cm;
        s_pid_telem.ff_term  = ff;
        s_pid_telem.p_term   = p;
        s_pid_telem.i_term   = i;
        s_pid_telem.d_term   = d;
    }
    xSemaphoreGive(s_state_mutex);
}

static void cal_clear_pid_telem(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    memset(&s_pid_telem, 0, sizeof(s_pid_telem));
    xSemaphoreGive(s_state_mutex);
}

float cal_get_duty_pct(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    float val = s_duty_pct;
    xSemaphoreGive(s_state_mutex);
    return val;
}

float cal_get_fan_rpm(void)
{
    int64_t now = esp_timer_get_time();
    int64_t last_edge = 0;
    int64_t samples[FAN_TACH_WINDOW_SIZE];
    uint8_t filled = 0;

    portENTER_CRITICAL(&s_tach_spinlock);
    last_edge = s_tach_last_edge_us;
    filled = s_tach_filled;
    for (uint8_t i = 0; i < filled; i++) {
        samples[i] = s_tach_intervals_us[i];
    }
    portEXIT_CRITICAL(&s_tach_spinlock);

    if (last_edge == 0 || filled == 0 || (now - last_edge) > FAN_TACH_TIMEOUT_US) {
        return 0.0f;
    }

    /* Insertion sort over the small rolling window to compute median interval */
    for (uint8_t i = 1; i < filled; i++) {
        int64_t key = samples[i];
        int j = (int)i - 1;
        while (j >= 0 && samples[j] > key) {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = key;
    }

    double median_pulse_us = (filled % 2U == 1U)
                                 ? (double)samples[filled / 2U]
                                 : 0.5 * (double)(samples[filled / 2U - 1U] + samples[filled / 2U]);
    if (median_pulse_us <= 0.0) {
        return 0.0f;
    }

    double full_rev_us = median_pulse_us * (double)FAN_TACH_PULSES_PER_REV;
    return (float)(60000000.0 / full_rev_us);
}

/* ============================================================================
 * PWM <-> Distance Calibration Matrix & Linear Interpolation
 * ============================================================================ */

/* Matrix rows: { pwm_duty_pct, sensor_dist_cm }, ordered by ascending dist_cm */
static const float s_pwm_dist_matrix[][2] = {
    { 100.0f,  5.5f },
    {  98.0f,  6.0f },
    {  96.0f,  6.7f },
    {  94.0f,  7.2f },
    {  92.0f,  8.2f },
    {  90.0f,  8.8f },
    {  88.0f, 10.0f },
    {  86.0f, 13.0f },
    {  84.0f, 16.0f },
    {  82.0f, 17.0f },
    {  80.0f, 19.2f },
};
static const size_t s_pwm_dist_matrix_len =
    sizeof(s_pwm_dist_matrix) / sizeof(s_pwm_dist_matrix[0]);

float cal_interp_duty_for_dist(float target_dist_cm)
{
    if (target_dist_cm <= s_pwm_dist_matrix[0][1]) {
        return s_pwm_dist_matrix[0][0];
    }
    size_t last = s_pwm_dist_matrix_len - 1U;
    if (target_dist_cm >= s_pwm_dist_matrix[last][1]) {
        return s_pwm_dist_matrix[last][0];
    }

    for (size_t i = 0; i < last; i++) {
        float d0 = s_pwm_dist_matrix[i][1];
        float d1 = s_pwm_dist_matrix[i + 1U][1];
        if (target_dist_cm >= d0 && target_dist_cm <= d1) {
            float p0 = s_pwm_dist_matrix[i][0];
            float p1 = s_pwm_dist_matrix[i + 1U][0];
            float span = d1 - d0;
            if (span <= 0.0f) {
                return p0;
            }
            float t = (target_dist_cm - d0) / span;
            return p0 + t * (p1 - p0);
        }
    }

    return s_pwm_dist_matrix[last][0];
}

float cal_interp_duty_for_height(float target_height_cm)
{
    float target_dist_cm = cal_get_tube_height_cm() - target_height_cm;
    return cal_interp_duty_for_dist(target_dist_cm);
}

size_t cal_get_lut_size(void)
{
    return s_pwm_dist_matrix_len;
}

bool cal_get_lut_entry(size_t idx, float *pwm_pct, float *dist_cm)
{
    if (idx >= s_pwm_dist_matrix_len) {
        return false;
    }
    if (pwm_pct != NULL) {
        *pwm_pct = s_pwm_dist_matrix[idx][0];
    }
    if (dist_cm != NULL) {
        *dist_cm = s_pwm_dist_matrix[idx][1];
    }
    return true;
}

bool cal_set_tube_height_cm(float height_cm)
{
    if (height_cm <= 0.0f || height_cm > 300.0f) {
        return false;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_tube_height_cm = height_cm;
    if (s_last_sample.valid) {
        s_last_sample.height_cm = s_tube_height_cm - s_last_sample.dist_cm;
    }
    xSemaphoreGive(s_state_mutex);
    return true;
}

float cal_get_tube_height_cm(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    float val = s_tube_height_cm;
    xSemaphoreGive(s_state_mutex);
    return val;
}

bool cal_set_sample_period_ms(uint32_t period_ms)
{
    if (period_ms < MIN_SAMPLE_PERIOD_MS || period_ms > MAX_SAMPLE_PERIOD_MS) {
        return false;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_sample_period_ms = period_ms;
    xSemaphoreGive(s_state_mutex);
    return true;
}

uint32_t cal_get_sample_period_ms(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    uint32_t val = s_sample_period_ms;
    xSemaphoreGive(s_state_mutex);
    return val;
}

void cal_set_streaming(bool enable)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_streaming = enable;
    xSemaphoreGive(s_state_mutex);
}

bool cal_get_streaming(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool val = s_streaming;
    xSemaphoreGive(s_state_mutex);
    return val;
}

bool cal_enter_prod_mode(void)
{
    bool ok = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_mode == CAL_MODE_IDLE || s_mode == CAL_MODE_PROD) {
        s_mode = CAL_MODE_PROD;
        s_pid_reset_requested = true;
        ok = true;
    }
    xSemaphoreGive(s_state_mutex);
    return ok;
}

bool cal_enter_cal_mode(void)
{
    bool ok = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_mode == CAL_MODE_PROD || s_mode == CAL_MODE_IDLE) {
        s_mode = CAL_MODE_IDLE;
        ok = true;
    }
    xSemaphoreGive(s_state_mutex);
    return ok;
}

cal_mode_t cal_get_mode(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    cal_mode_t m = s_mode;
    xSemaphoreGive(s_state_mutex);
    return m;
}

bool cal_set_target_height_cm(float height_cm)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    float tube_h = s_tube_height_cm;
    if (height_cm < 0.0f || height_cm > tube_h) {
        xSemaphoreGive(s_state_mutex);
        return false;
    }
    s_pid.target_height_cm = height_cm;
    xSemaphoreGive(s_state_mutex);
    return true;
}

float cal_get_target_height_cm(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    float val = s_pid.target_height_cm;
    xSemaphoreGive(s_state_mutex);
    return val;
}

bool cal_set_pid_gains(float kp, float ki, float kd)
{
    if (kp < 0.0f || ki < 0.0f || kd < 0.0f ||
        !isfinite(kp) || !isfinite(ki) || !isfinite(kd)) {
        return false;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_pid.kp = kp;
    s_pid.ki = ki;
    s_pid.kd = kd;
    xSemaphoreGive(s_state_mutex);
    return true;
}

pid_config_t cal_get_pid_config(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    pid_config_t cfg = s_pid;
    xSemaphoreGive(s_state_mutex);
    return cfg;
}

void cal_reset_pid(void)
{
    s_pid_reset_requested = true;
}

void cal_request_abort(void)
{
    s_abort_requested = true;
}

void cal_emergency_stop(void)
{
    s_abort_requested = true;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_mode == CAL_MODE_PROD) {
        s_mode = CAL_MODE_IDLE;
    }
    s_streaming = false;
    apply_duty_locked(0.0f);
    xSemaphoreGive(s_state_mutex);
}

void cal_set_abort_poll_cb(cal_abort_poll_fn_t cb)
{
    s_abort_poll_cb = cb;
}

static bool is_aborted(void)
{
    if (s_abort_requested) {
        return true;
    }
    if (s_abort_poll_cb != NULL && s_abort_poll_cb()) {
        s_abort_requested = true;
        return true;
    }
    return false;
}

/* ============================================================================
 * HC-SR04 Measurement
 * ============================================================================ */

hcsr04_sample_t cal_measure_once(void)
{
    hcsr04_sample_t s = {
        .valid     = false,
        .err       = HCSR04_ERR_NO_RISE,
        .echo_us   = -1,
        .dist_cm   = -1.0f,
        .height_cm = -1.0f,
    };

    xSemaphoreTake(s_sensor_mutex, portMAX_DELAY);

    /* Ensure ECHO line is idle low before triggering (wait out a ~38 ms no-echo pulse) */
    if (gpio_get_level(HCSR04_ECHO_GPIO) != 0) {
        for (int w = 0; w < 5 && gpio_get_level(HCSR04_ECHO_GPIO) != 0; w++) {
            vTaskDelay(ms_to_ticks_min1(10));
        }
        if (gpio_get_level(HCSR04_ECHO_GPIO) != 0) {
            s.err = HCSR04_ERR_STUCK_HIGH;
            xSemaphoreGive(s_sensor_mutex);
            goto store_result;
        }
    }

    /* Arm ISR capture and clear any stale notification */
    (void)xSemaphoreTake(s_echo_done_sem, 0);
    s_echo_rise_us = 0;
    s_echo_pulse_us = -1;
    s_echo_waiting = true;

    /* Crisp 20 us trigger pulse (gives margin for level-converter pull-up rise time) */
    taskENTER_CRITICAL(&s_trig_spinlock);
    gpio_set_level(HCSR04_TRIG_GPIO, 0);
    esp_rom_delay_us(2);
    gpio_set_level(HCSR04_TRIG_GPIO, 1);
    esp_rom_delay_us(20);
    gpio_set_level(HCSR04_TRIG_GPIO, 0);
    taskEXIT_CRITICAL(&s_trig_spinlock);

    /* Block cleanly (no CPU busy-wait) until falling edge or timeout */
    uint32_t wait_ms = ((HCSR04_WAIT_HIGH_US + HCSR04_TIMEOUT_US) / 1000U) + 10U;
    BaseType_t got = xSemaphoreTake(s_echo_done_sem, ms_to_ticks_min1(wait_ms));
    s_echo_waiting = false;
    int64_t rise_us = s_echo_rise_us;
    int64_t pulse_us = s_echo_pulse_us;

    xSemaphoreGive(s_sensor_mutex);

    if (got == pdTRUE && pulse_us > 0) {
        s.echo_us = pulse_us;
        if (pulse_us <= HCSR04_TIMEOUT_US) {
            float tube_h = cal_get_tube_height_cm();
            s.valid     = true;
            s.err       = HCSR04_OK;
            s.dist_cm   = (float)pulse_us * HCSR04_CM_PER_US;
            s.height_cm = tube_h - s.dist_cm;
        } else {
            s.err = HCSR04_ERR_OUT_OF_RANGE;
        }
    } else if (rise_us > 0) {
        s.err = HCSR04_ERR_NO_FALL;
    } else {
        s.err = HCSR04_ERR_NO_RISE;
    }

store_result:
    {
        int64_t meas_now_us = esp_timer_get_time();
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_last_sample = s;
        if (s_last_meas_us > 0) {
            float dt_s = (float)(meas_now_us - s_last_meas_us) * 1e-6f;
            if (dt_s > 0.001f && dt_s < 2.0f) {
                s_meas_period_ema_s = (s_meas_period_ema_s <= 0.0f)
                                          ? dt_s
                                          : (0.2f * dt_s + 0.8f * s_meas_period_ema_s);
            } else if (dt_s >= 2.0f) {
                s_meas_period_ema_s = 0.0f;
            }
        }
        s_last_meas_us = meas_now_us;
        xSemaphoreGive(s_state_mutex);
    }
    return s;
}

static int compare_float_asc(const void *a, const void *b)
{
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

hcsr04_stats_t cal_measure_stats(uint32_t num_samples)
{
    if (num_samples == 0U) {
        num_samples = 1U;
    } else if (num_samples > MAX_STAT_SAMPLES) {
        num_samples = MAX_STAT_SAMPLES;
    }

    float valid_dists[MAX_STAT_SAMPLES];
    uint32_t valid_n = 0;
    double sum = 0.0;
    double sum_sq = 0.0;
    hcsr04_err_t last_err = HCSR04_OK;
    int64_t last_raw_us = -1;

    for (uint32_t i = 0; i < num_samples; i++) {
        hcsr04_sample_t s = cal_measure_once();
        last_err = s.err;
        last_raw_us = s.echo_us;
        if (s.valid) {
            valid_dists[valid_n++] = s.dist_cm;
            sum += (double)s.dist_cm;
            sum_sq += (double)s.dist_cm * (double)s.dist_cm;
        }
        if (i + 1U < num_samples) {
            vTaskDelay(ms_to_ticks_min1(HCSR04_PING_GAP_MS));
        }
    }

    float tube_h = cal_get_tube_height_cm();
    hcsr04_stats_t st = {
        .valid_count      = valid_n,
        .total_count      = num_samples,
        .last_err         = last_err,
        .last_raw_us      = last_raw_us,
        .dist_mean_cm     = -1.0f,
        .dist_median_cm   = -1.0f,
        .dist_std_cm      = 0.0f,
        .height_mean_cm   = -1.0f,
        .height_median_cm = -1.0f,
    };

    if (valid_n > 0U) {
        double mean = sum / (double)valid_n;
        double var = (sum_sq / (double)valid_n) - (mean * mean);
        qsort(valid_dists, valid_n, sizeof(float), compare_float_asc);
        float median = (valid_n % 2U == 1U)
                           ? valid_dists[valid_n / 2U]
                           : 0.5f * (valid_dists[valid_n / 2U - 1U] + valid_dists[valid_n / 2U]);

        st.dist_mean_cm     = (float)mean;
        st.dist_median_cm   = median;
        st.dist_std_cm      = (var > 0.0) ? (float)sqrt(var) : 0.0f;
        st.height_mean_cm   = tube_h - st.dist_mean_cm;
        st.height_median_cm = tube_h - st.dist_median_cm;
    }

    return st;
}

cal_status_t cal_get_status(bool refresh_sensor)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool idle = (s_mode == CAL_MODE_IDLE);
    xSemaphoreGive(s_state_mutex);

    if (refresh_sensor && idle) {
        (void)cal_measure_once();
    }

    cal_status_t st;
    float rpm = cal_get_fan_rpm();
    int64_t now_us = esp_timer_get_time();
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    st.duty_pct         = s_duty_pct;
    st.fan_rpm          = rpm;
    if (s_last_meas_us > 0 && (now_us - s_last_meas_us) < 2000000LL && s_meas_period_ema_s > 0.0f) {
        st.actual_fs_hz = 1.0f / s_meas_period_ema_s;
    } else {
        st.actual_fs_hz = 0.0f;
    }
    st.tube_height_cm   = s_tube_height_cm;
    st.sample_period_ms = s_sample_period_ms;
    st.streaming        = s_streaming;
    st.mode             = s_mode;
    st.pid              = s_pid;
    st.pid_telem        = s_pid_telem;
    st.last_sample      = s_last_sample;
    st.csv_len          = s_csv_len;
    st.csv_truncated    = s_csv_truncated;
    xSemaphoreGive(s_state_mutex);
    return st;
}

size_t cal_copy_csv(char *dst, size_t dst_size)
{
    if (dst == NULL || dst_size == 0U) {
        return 0U;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    size_t n = s_csv_len;
    if (n >= dst_size) {
        n = dst_size - 1U;
    }
    memcpy(dst, s_csv_buf, n);
    dst[n] = '\0';
    xSemaphoreGive(s_state_mutex);
    return n;
}

/* ============================================================================
 * Step Response & PWM Sweep
 * ============================================================================ */

static bool try_acquire_mode(cal_mode_t new_mode)
{
    bool ok = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_mode == CAL_MODE_IDLE) {
        s_mode = new_mode;
        s_abort_requested = false;
        ok = true;
    }
    xSemaphoreGive(s_state_mutex);
    return ok;
}

static void release_mode(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_mode = CAL_MODE_IDLE;
    s_abort_requested = false;
    xSemaphoreGive(s_state_mutex);
}

bool cal_run_step_response(float target_duty, uint32_t duration_ms, uint32_t pre_ms)
{
    if (duration_ms == 0U || !try_acquire_mode(CAL_MODE_STEP)) {
        return false;
    }

    if (target_duty < 0.0f) {
        target_duty = 0.0f;
    } else if (target_duty > 100.0f) {
        target_duty = 100.0f;
    }

    float initial_duty = cal_get_duty_pct();
    float tube_h = cal_get_tube_height_cm();
    uint32_t ts_ms = cal_get_sample_period_ms();
    bool prev_stream = cal_get_streaming();
    cal_set_streaming(false);

    csv_reset();
    csv_appendf("# BEGIN_STEP init_duty=%.2f target_duty=%.2f pre_ms=%" PRIu32 " dur_ms=%" PRIu32 " Ts_ms=%" PRIu32 " tube_cm=%.2f\n",
                initial_duty, target_duty, pre_ms, duration_ms, ts_ms, tube_h);
    csv_appendf("t_ms,duty_pct,rpm,echo_us,dist_cm,height_cm\n");
    fflush(stdout);

    int64_t t0_us = esp_timer_get_time();
    int64_t step_time_us = (int64_t)pre_ms * 1000LL;
    int64_t end_time_us = ((int64_t)pre_ms + (int64_t)duration_ms) * 1000LL;
    bool step_applied = false;
    bool aborted = false;

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t period_ticks = pdMS_TO_TICKS(ts_ms);
    if (period_ticks == 0) {
        period_ticks = 1;
    }

    while (true) {
        int64_t elapsed_us = esp_timer_get_time() - t0_us;

        if (!step_applied && elapsed_us >= step_time_us) {
            cal_set_duty_pct(target_duty);
            step_applied = true;
        }

        hcsr04_sample_t s = cal_measure_once();
        float cur_duty = cal_get_duty_pct();
        float cur_rpm = cal_get_fan_rpm();
        if (s.valid) {
            csv_appendf("%.2f,%.2f,%.1f,%" PRId64 ",%.2f,%.2f\n",
                        (double)elapsed_us / 1000.0,
                        cur_duty,
                        cur_rpm,
                        s.echo_us,
                        s.dist_cm,
                        s.height_cm);
        } else {
            csv_appendf("%.2f,%.2f,%.1f,-1,NaN,NaN\n",
                        (double)elapsed_us / 1000.0,
                        cur_duty,
                        cur_rpm);
        }

        if (elapsed_us >= end_time_us) {
            break;
        }

        if (is_aborted()) {
            aborted = true;
            cal_set_duty_pct(0.0f);
            break;
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }

    csv_appendf("# END_STEP status=%s\n", aborted ? "aborted" : "ok");
    fflush(stdout);
    cal_set_streaming(prev_stream);
    release_mode();
    return true;
}

bool cal_run_pwm_sweep(float start_pct, float end_pct, float step_pct, uint32_t settle_ms)
{
    if (step_pct == 0.0f || !try_acquire_mode(CAL_MODE_SWEEP)) {
        return false;
    }

    if (start_pct < 0.0f) start_pct = 0.0f;
    if (start_pct > 100.0f) start_pct = 100.0f;
    if (end_pct < 0.0f) end_pct = 0.0f;
    if (end_pct > 100.0f) end_pct = 100.0f;

    if ((end_pct > start_pct && step_pct < 0.0f) || (end_pct < start_pct && step_pct > 0.0f)) {
        step_pct = -step_pct;
    }

    float tube_h = cal_get_tube_height_cm();
    bool prev_stream = cal_get_streaming();
    cal_set_streaming(false);

    csv_reset();
    csv_appendf("# BEGIN_SWEEP start=%.2f end=%.2f step=%.2f settle_ms=%" PRIu32 " samples=%d tube_cm=%.2f\n",
                start_pct, end_pct, step_pct, settle_ms, DEFAULT_SWEEP_SAMPLES, tube_h);
    csv_appendf("duty_pct,rpm,valid_n,dist_mean_cm,dist_median_cm,dist_std_cm,height_mean_cm,height_median_cm\n");
    fflush(stdout);

    bool aborted = false;
    float duty = start_pct;

    while ((step_pct > 0.0f && duty <= end_pct + 0.001f) ||
           (step_pct < 0.0f && duty >= end_pct - 0.001f)) {
        cal_set_duty_pct(duty);

        uint32_t waited = 0;
        while (waited < settle_ms) {
            uint32_t chunk = (settle_ms - waited > 50U) ? 50U : (settle_ms - waited);
            vTaskDelay(ms_to_ticks_min1(chunk));
            waited += chunk;
            if (is_aborted()) {
                aborted = true;
                break;
            }
        }
        if (aborted) {
            cal_set_duty_pct(0.0f);
            break;
        }

        hcsr04_stats_t st = cal_measure_stats(DEFAULT_SWEEP_SAMPLES);
        float cur_duty = cal_get_duty_pct();
        float cur_rpm = cal_get_fan_rpm();
        if (st.valid_count > 0U) {
            csv_appendf("%.2f,%.1f,%" PRIu32 ",%.2f,%.2f,%.2f,%.2f,%.2f\n",
                        cur_duty, cur_rpm, st.valid_count,
                        st.dist_mean_cm, st.dist_median_cm, st.dist_std_cm,
                        st.height_mean_cm, st.height_median_cm);
        } else {
            csv_appendf("%.2f,%.1f,0,NaN,NaN,NaN,NaN,NaN\n", cur_duty, cur_rpm);
        }
        fflush(stdout);

        duty += step_pct;
    }

    csv_appendf("# END_SWEEP status=%s\n", aborted ? "aborted" : "ok");
    fflush(stdout);
    cal_set_streaming(prev_stream);
    release_mode();
    return true;
}

/* ============================================================================
 * Async Launchers for Web Server
 * ============================================================================ */

typedef struct {
    float target_duty;
    uint32_t duration_ms;
    uint32_t pre_ms;
} step_task_args_t;

static void step_worker_task(void *arg)
{
    step_task_args_t *p = (step_task_args_t *)arg;
    float target = p->target_duty;
    uint32_t dur = p->duration_ms;
    uint32_t pre = p->pre_ms;
    free(p);

    (void)cal_run_step_response(target, dur, pre);
    vTaskDelete(NULL);
}

bool cal_start_step_async(float target_duty, uint32_t duration_ms, uint32_t pre_ms)
{
    if (duration_ms == 0U) {
        return false;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool busy = (s_mode != CAL_MODE_IDLE);
    xSemaphoreGive(s_state_mutex);
    if (busy) {
        return false;
    }

    step_task_args_t *args = malloc(sizeof(step_task_args_t));
    if (args == NULL) {
        return false;
    }
    args->target_duty = target_duty;
    args->duration_ms = duration_ms;
    args->pre_ms = pre_ms;

    if (xTaskCreate(step_worker_task, "cal_step", 4096, args, 5, NULL) != pdPASS) {
        free(args);
        return false;
    }
    return true;
}

typedef struct {
    float start_pct;
    float end_pct;
    float step_pct;
    uint32_t settle_ms;
} sweep_task_args_t;

static void sweep_worker_task(void *arg)
{
    sweep_task_args_t *p = (sweep_task_args_t *)arg;
    float s = p->start_pct;
    float e = p->end_pct;
    float st = p->step_pct;
    uint32_t settle = p->settle_ms;
    free(p);

    (void)cal_run_pwm_sweep(s, e, st, settle);
    vTaskDelete(NULL);
}

bool cal_start_sweep_async(float start_pct, float end_pct, float step_pct, uint32_t settle_ms)
{
    if (step_pct == 0.0f) {
        return false;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool busy = (s_mode != CAL_MODE_IDLE);
    xSemaphoreGive(s_state_mutex);
    if (busy) {
        return false;
    }

    sweep_task_args_t *args = malloc(sizeof(sweep_task_args_t));
    if (args == NULL) {
        return false;
    }
    args->start_pct = start_pct;
    args->end_pct = end_pct;
    args->step_pct = step_pct;
    args->settle_ms = settle_ms;

    if (xTaskCreate(sweep_worker_task, "cal_sweep", 4096, args, 5, NULL) != pdPASS) {
        free(args);
        return false;
    }
    return true;
}

/* ============================================================================
 * Production Mode PID Control Task (Feedforward + Tustin Discrete PID)
 * C(s) = Kp + Ki/s + Kd*N*s/(s + N), discretized via bilinear (Tustin) transform
 * ============================================================================ */

static void pid_control_task(void *arg)
{
    (void)arg;

    bool was_running = false;
    bool prev_valid = false;
    float prev_err = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;
    int64_t last_us = 0;

    while (true) {
        if (cal_get_mode() != CAL_MODE_PROD) {
            if (was_running) {
                cal_clear_pid_telem();
            }
            was_running = false;
            prev_valid = false;
            vTaskDelay(ms_to_ticks_min1(50));
            continue;
        }

        if (!was_running || s_pid_reset_requested) {
            s_pid_reset_requested = false;
            i_term = 0.0f;
            d_term = 0.0f;
            prev_err = 0.0f;
            prev_valid = false;
            last_us = esp_timer_get_time();

            if (!was_running) {
                pid_config_t cfg = cal_get_pid_config();
                float u_ff = cal_interp_duty_for_height(cfg.target_height_cm);
                cal_set_prod_output(u_ff, 0.0f, u_ff, 0.0f, 0.0f, 0.0f);
                was_running = true;
            }
        }

        TickType_t loop_start = xTaskGetTickCount();
        hcsr04_sample_t s = cal_measure_once();

        if (cal_get_mode() != CAL_MODE_PROD) {
            was_running = false;
            prev_valid = false;
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        float dt_s = (float)(now_us - last_us) * 1e-6f;
        if (dt_s < 0.005f) {
            dt_s = 0.005f;
        } else if (dt_s > 0.5f) {
            dt_s = 0.5f;
        }
        last_us = now_us;

        if (s.valid) {
            pid_config_t cfg = cal_get_pid_config();
            float u_ff = cal_interp_duty_for_height(cfg.target_height_cm);
            float err = cfg.target_height_cm - s.height_cm;
            float p_term = cfg.kp * err;

            /* Derivative branch: Tustin discretization of Kd*N*s/(s + N) */
            if (cfg.kd <= 0.0f) {
                d_term = 0.0f;
            } else if (prev_valid) {
                float denom = 2.0f + PID_DERIV_FILTER_N * dt_s;
                float a_d = (2.0f - PID_DERIV_FILTER_N * dt_s) / denom;
                float b_d = (2.0f * cfg.kd * PID_DERIV_FILTER_N) / denom;
                d_term = a_d * d_term + b_d * (err - prev_err);
            } else {
                d_term = 0.0f;
            }

            /* Integral branch: Tustin (trapezoidal) with conditional anti-windup */
            if (cfg.ki <= 0.0f) {
                i_term = 0.0f;
            } else {
                float i_delta = prev_valid
                                    ? (0.5f * cfg.ki * dt_s * (err + prev_err))
                                    : (cfg.ki * dt_s * err);
                float u_unsat = u_ff + p_term + i_term + i_delta + d_term;
                bool can_integrate = (u_unsat < 100.0f || err < 0.0f) &&
                                     (u_unsat > 0.0f || err > 0.0f);
                if (can_integrate) {
                    i_term += i_delta;
                    if (i_term > PID_INTEGRAL_LIMIT) {
                        i_term = PID_INTEGRAL_LIMIT;
                    } else if (i_term < -PID_INTEGRAL_LIMIT) {
                        i_term = -PID_INTEGRAL_LIMIT;
                    }
                }
            }

            prev_err = err;
            prev_valid = true;

            float u = u_ff + p_term + i_term + d_term;
            if (u < 0.0f) {
                u = 0.0f;
            } else if (u > 100.0f) {
                u = 100.0f;
            }
            cal_set_prod_output(u, err, u_ff, p_term, i_term, d_term);
        }

        uint32_t ts_ms = cal_get_sample_period_ms();
        TickType_t period_ticks = ms_to_ticks_min1(ts_ms);
        vTaskDelayUntil(&loop_start, period_ticks);
    }
}
