#include <ctype.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "calibration_config.h"
#include "calibration_core.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "web_server.h"

static const char *TAG = "SAPIEN_CAL";

/* ============================================================================
 * UART Serial Interface
 * ============================================================================ */

static void serial_init(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate  = CAL_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CAL_UART_PORT, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CAL_UART_PORT, &uart_cfg));
}

static bool uart_check_abort(void)
{
    uint8_t ch = 0;
    while (uart_read_bytes(CAL_UART_PORT, &ch, 1, 0) > 0) {
        if (ch == 'x' || ch == 'X' || ch == 0x03) {
            return true;
        }
    }
    return false;
}

static const char *mode_name(cal_mode_t m)
{
    switch (m) {
        case CAL_MODE_PROD:  return "PROD";
        case CAL_MODE_STEP:  return "STEP";
        case CAL_MODE_SWEEP: return "SWEEP";
        default:             return "CAL";
    }
}

static void print_help(void)
{
    pid_config_t pid = cal_get_pid_config();
    printf("\n=== SAPIEN Tube-Sphere Controller (HC-SR04 + PID + Web) ===\n");
    printf("Mode:     %s (starts in PROD; run 'cal' for calibration mode)\n", mode_name(cal_get_mode()));
    printf("Hardware: Fan PWM=GPIO%d (%d Hz, %s) TACH=GPIO%d | HC-SR04 TRIG=GPIO%d ECHO=GPIO%d\n",
           (int)FAN_PWM_GPIO,
           FAN_PWM_FREQ_HZ,
           FAN_PWM_INVERT ? "inverted" : "normal",
           (int)FAN_TACH_GPIO,
           (int)HCSR04_TRIG_GPIO,
           (int)HCSR04_ECHO_GPIO);
    printf("Geometry: tube_height=%.2f cm | PID: target=%.2f cm, Kp=%.3f, Ki=%.3f, Kd=%.3f\n",
           cal_get_tube_height_cm(), pid.target_height_cm, pid.kp, pid.ki, pid.kd);
#if WEB_SERVER_ENABLE
#if WIFI_USE_STA
    printf("Web UI:   Wi-Fi STA '%s' (IP printed once connected)\n", WIFI_STA_SSID);
#else
    printf("Web UI:   SoftAP '%s' (pass: '%s') -> http://192.168.4.1/\n",
           WIFI_AP_SSID, WIFI_AP_PASS);
#endif
#endif
    printf("\nSerial Commands:\n");
    printf("  prod | mode prod                           Switch to PROD mode (closed-loop PID height control).\n");
    printf("  cal  | mode cal                            Switch to CAL mode (manual PWM, LUT, step & sweep).\n");
    printf("  target <cm>                                Set PID target sphere height (0..tube_height cm).\n");
    printf("  pid [kp ki kd]                             Show or update PID gains.\n");
    printf("  height <cm>                                In PROD: set PID target. In CAL: open-loop LUT PWM.\n");
    printf("  duty <0..100>                              [CAL] Set PWM duty cycle (%%).\n");
    printf("  dist <cm>                                  [CAL] Interpolate & set PWM for sensor distance (cm).\n");
    printf("  lut                                        Print PWM <-> distance/height calibration matrix.\n");
    printf("  read [samples]                             Take N HC-SR04 pings and print mean/median/std (default: %d).\n",
           DEFAULT_READ_SAMPLES);
    printf("  stream <on|off>                            Toggle live CSV stream (t_ms,duty_pct,rpm,echo_us,dist_cm,height_cm).\n");
    printf("  period <ms>                                Set sampling period Ts (%d..%d ms, current: %" PRIu32 " ms).\n",
           MIN_SAMPLE_PERIOD_MS, MAX_SAMPLE_PERIOD_MS, cal_get_sample_period_ms());
    printf("  tube <cm>                                  Set sensor-to-bottom distance (current: %.2f cm).\n",
           cal_get_tube_height_cm());
    printf("  step <duty_pct> <dur_ms> [pre_ms]          [CAL] Record step response CSV (press 'x' to abort).\n");
    printf("  sweep <start> <end> <step> [settle_ms]     [CAL] Sweep PWM and log steady-state height ('x' to abort).\n");
    printf("  status                                     Show mode, PID, PWM, HC-SR04 reading, and settings.\n");
    printf("  stop                                       Emergency stop: exit PROD, set PWM to 0%%, stop stream.\n");
    printf("  help                                       Show this menu.\n\n");
    fflush(stdout);
}

static const char *hcsr04_err_str(hcsr04_err_t err)
{
    switch (err) {
        case HCSR04_OK:               return "ok";
        case HCSR04_ERR_STUCK_HIGH:   return "ECHO_STUCK_HIGH";
        case HCSR04_ERR_NO_RISE:      return "ECHO_NO_RISE";
        case HCSR04_ERR_NO_FALL:      return "ECHO_NO_FALL";
        case HCSR04_ERR_OUT_OF_RANGE: return "ECHO_OUT_OF_RANGE";
        default:                      return "UNKNOWN";
    }
}

static void print_status(void)
{
    cal_status_t st = cal_get_status(true);
    if (st.last_sample.valid) {
        printf("# STATUS [%s]: duty=%.2f%% | rpm=%.1f | Fs=%.1f Hz | target=%.2f cm | height=%.2f cm (dist=%.2f cm) | PID(%.2f,%.2f,%.2f) | tube=%.1f cm | Ts=%" PRIu32 " ms\n",
               mode_name(st.mode), st.duty_pct, st.fan_rpm, st.actual_fs_hz, st.pid.target_height_cm,
               st.last_sample.height_cm, st.last_sample.dist_cm,
               st.pid.kp, st.pid.ki, st.pid.kd, st.tube_height_cm, st.sample_period_ms);
    } else {
        printf("# STATUS [%s]: duty=%.2f%% | rpm=%.1f | Fs=%.1f Hz | target=%.2f cm | HC-SR04 TIMEOUT (%s, raw=%" PRId64 " us) | PID(%.2f,%.2f,%.2f) | tube=%.1f cm\n",
               mode_name(st.mode), st.duty_pct, st.fan_rpm, st.actual_fs_hz, st.pid.target_height_cm,
               hcsr04_err_str(st.last_sample.err), st.last_sample.echo_us,
               st.pid.kp, st.pid.ki, st.pid.kd, st.tube_height_cm);
    }
    fflush(stdout);
}

/* ============================================================================
 * Serial Command Parser
 * ============================================================================ */

static void handle_command(char *line)
{
    while (*line && isspace((unsigned char)*line)) {
        line++;
    }
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1])) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    /* Shortcut: bare number sets target height in PROD mode, or PWM duty in CAL mode */
    char *endptr = NULL;
    float direct_val = strtof(line, &endptr);
    if (endptr != line && *endptr == '\0') {
        if (cal_get_mode() == CAL_MODE_PROD) {
            if (cal_set_target_height_cm(direct_val)) {
                printf("# OK [PROD]: target_height=%.2f cm\n", cal_get_target_height_cm());
            } else {
                printf("# ERR: target height must be 0..%.2f cm\n", cal_get_tube_height_cm());
            }
        } else {
            cal_set_duty_pct(direct_val);
            printf("# OK [CAL]: duty=%.2f%%\n", cal_get_duty_pct());
        }
        fflush(stdout);
        return;
    }

    char cmd[32] = {0};
    if (sscanf(line, "%31s", cmd) != 1) {
        return;
    }

    for (size_t i = 0; cmd[i]; i++) {
        cmd[i] = (char)tolower((unsigned char)cmd[i]);
    }

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
    } else if (strcmp(cmd, "stop") == 0 || strcmp(cmd, "s") == 0) {
        cal_emergency_stop();
        printf("# STOPPED: mode=CAL, duty=0.00%%\n");
    } else if (strcmp(cmd, "status") == 0) {
        print_status();
    } else if (strcmp(cmd, "prod") == 0) {
        if (cal_enter_prod_mode()) {
            pid_config_t p = cal_get_pid_config();
            printf("# MODE: PROD (PID active: target=%.2f cm, Kp=%.3f, Ki=%.3f, Kd=%.3f)\n",
                   p.target_height_cm, p.kp, p.ki, p.kd);
        } else {
            printf("# BUSY: abort current step/sweep before switching to PROD mode.\n");
        }
    } else if (strcmp(cmd, "cal") == 0 || strcmp(cmd, "calibrate") == 0) {
        if (cal_enter_cal_mode()) {
            printf("# MODE: CAL (calibration mode enabled, duty=%.2f%%)\n", cal_get_duty_pct());
        } else {
            printf("# BUSY: calibration run already active.\n");
        }
    } else if (strcmp(cmd, "mode") == 0) {
        char arg[16] = {0};
        if (sscanf(line, "%*s %15s", arg) == 1) {
            for (size_t i = 0; arg[i]; i++) {
                arg[i] = (char)tolower((unsigned char)arg[i]);
            }
            if (strcmp(arg, "prod") == 0) {
                if (cal_enter_prod_mode()) {
                    pid_config_t p = cal_get_pid_config();
                    printf("# MODE: PROD (PID active: target=%.2f cm, Kp=%.3f, Ki=%.3f, Kd=%.3f)\n",
                           p.target_height_cm, p.kp, p.ki, p.kd);
                } else {
                    printf("# BUSY: abort current step/sweep before switching to PROD mode.\n");
                }
            } else if (strcmp(arg, "cal") == 0 || strcmp(arg, "calibration") == 0) {
                if (cal_enter_cal_mode()) {
                    printf("# MODE: CAL (calibration mode enabled, duty=%.2f%%)\n", cal_get_duty_pct());
                } else {
                    printf("# BUSY: calibration run already active.\n");
                }
            } else {
                printf("# USAGE: mode <prod|cal>\n");
            }
        } else {
            printf("# MODE: %s (use 'mode prod' or 'mode cal')\n", mode_name(cal_get_mode()));
        }
    } else if (strcmp(cmd, "target") == 0 || strcmp(cmd, "sp") == 0) {
        float h = 0.0f;
        if (sscanf(line, "%*s %f", &h) == 1 && cal_set_target_height_cm(h)) {
            printf("# OK: target_height=%.2f cm (mode=%s)\n",
                   cal_get_target_height_cm(), mode_name(cal_get_mode()));
        } else {
            printf("# USAGE: target <cm> (0..%.2f)\n", cal_get_tube_height_cm());
        }
    } else if (strcmp(cmd, "pid") == 0) {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        int parsed = sscanf(line, "%*s %f %f %f", &kp, &ki, &kd);
        if (parsed == 3 && cal_set_pid_gains(kp, ki, kd)) {
            pid_config_t p = cal_get_pid_config();
            printf("# OK: PID Kp=%.3f Ki=%.3f Kd=%.3f (target=%.2f cm)\n",
                   p.kp, p.ki, p.kd, p.target_height_cm);
        } else if (parsed <= 0) {
            pid_config_t p = cal_get_pid_config();
            printf("# PID: Kp=%.3f Ki=%.3f Kd=%.3f | target=%.2f cm | mode=%s\n",
                   p.kp, p.ki, p.kd, p.target_height_cm, mode_name(cal_get_mode()));
        } else {
            printf("# USAGE: pid <kp> <ki> <kd> (non-negative)\n");
        }
    } else if (strcmp(cmd, "duty") == 0 || strcmp(cmd, "set") == 0 || strcmp(cmd, "pwm") == 0) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            printf("# In PROD mode: run 'cal' (or 'mode cal') to enable calibration mode first.\n");
        } else {
            float val = 0.0f;
            if (sscanf(line, "%*s %f", &val) == 1) {
                cal_set_duty_pct(val);
                printf("# OK: duty=%.2f%%\n", cal_get_duty_pct());
            } else {
                printf("# USAGE: duty <0..100>\n");
            }
        }
    } else if (strcmp(cmd, "height") == 0 || strcmp(cmd, "h") == 0) {
        float target_h = 0.0f;
        if (sscanf(line, "%*s %f", &target_h) == 1) {
            if (cal_get_mode() == CAL_MODE_PROD) {
                if (cal_set_target_height_cm(target_h)) {
                    printf("# OK [PROD]: target_height=%.2f cm\n", cal_get_target_height_cm());
                } else {
                    printf("# ERR: height must be 0..%.2f cm\n", cal_get_tube_height_cm());
                }
            } else {
                float target_d = cal_get_tube_height_cm() - target_h;
                float duty = cal_interp_duty_for_height(target_h);
                cal_set_duty_pct(duty);
                printf("# OK [CAL]: target_height=%.2f cm (dist=%.2f cm) -> duty=%.2f%%\n",
                       target_h, target_d, cal_get_duty_pct());
            }
        } else {
            printf("# USAGE: height <cm>\n");
        }
    } else if (strcmp(cmd, "dist") == 0 || strcmp(cmd, "d") == 0) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            printf("# In PROD mode: run 'cal' (or 'mode cal') to enable calibration mode first.\n");
        } else {
            float target_d = 0.0f;
            if (sscanf(line, "%*s %f", &target_d) == 1) {
                float duty = cal_interp_duty_for_dist(target_d);
                cal_set_duty_pct(duty);
                printf("# OK [CAL]: target_dist=%.2f cm (height=%.2f cm) -> duty=%.2f%%\n",
                       target_d, cal_get_tube_height_cm() - target_d, cal_get_duty_pct());
            } else {
                printf("# USAGE: dist <cm>\n");
            }
        }
    } else if (strcmp(cmd, "lut") == 0) {
        float tube_h = cal_get_tube_height_cm();
        size_t n = cal_get_lut_size();
        printf("# Calibration Matrix (%u points, tube_height=%.2f cm):\n", (unsigned)n, tube_h);
        printf("#   PWM (%%) | Dist (cm) | Height (cm)\n");
        for (size_t i = 0; i < n; i++) {
            float p = 0.0f, d = 0.0f;
            if (cal_get_lut_entry(i, &p, &d)) {
                printf("#   %6.2f  |   %6.2f  |   %6.2f\n", p, d, tube_h - d);
            }
        }
    } else if (strcmp(cmd, "tube") == 0) {
        float h = 0.0f;
        if (sscanf(line, "%*s %f", &h) == 1 && cal_set_tube_height_cm(h)) {
            printf("# OK: tube_height=%.2f cm\n", cal_get_tube_height_cm());
        } else {
            printf("# USAGE: tube <height_cm> (1..300)\n");
        }
    } else if (strcmp(cmd, "read") == 0) {
        uint32_t n = DEFAULT_READ_SAMPLES;
        (void)sscanf(line, "%*s %" SCNu32, &n);
        if (n < 1U) n = 1U;
        if (n > MAX_STAT_SAMPLES) n = MAX_STAT_SAMPLES;
        hcsr04_stats_t st = cal_measure_stats(n);
        if (st.valid_count > 0U) {
            printf("duty=%.2f%%, rpm=%.1f, dist_mean=%.2f cm, dist_med=%.2f cm (std=%.2f), height_mean=%.2f cm, height_med=%.2f cm [valid=%" PRIu32 "/%" PRIu32 "]\n",
                   cal_get_duty_pct(), cal_get_fan_rpm(), st.dist_mean_cm, st.dist_median_cm, st.dist_std_cm,
                   st.height_mean_cm, st.height_median_cm, st.valid_count, st.total_count);
        } else {
            printf("# HC-SR04 TIMEOUT (0/%" PRIu32 " valid, reason=%s, raw=%" PRId64 " us) | rpm=%.1f\n",
                   st.total_count, hcsr04_err_str(st.last_err), st.last_raw_us, cal_get_fan_rpm());
        }
    } else if (strcmp(cmd, "stream") == 0) {
        char arg[16] = {0};
        if (sscanf(line, "%*s %15s", arg) == 1) {
            for (size_t i = 0; arg[i]; i++) {
                arg[i] = (char)tolower((unsigned char)arg[i]);
            }
            if (strcmp(arg, "on") == 0 || strcmp(arg, "1") == 0) {
                cal_set_streaming(true);
                printf("t_ms,duty_pct,rpm,echo_us,dist_cm,height_cm\n");
            } else if (strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
                cal_set_streaming(false);
                printf("# STREAM: off\n");
            } else {
                printf("# USAGE: stream <on|off>\n");
            }
        } else {
            bool next = !cal_get_streaming();
            cal_set_streaming(next);
            if (next) {
                printf("t_ms,duty_pct,rpm,echo_us,dist_cm,height_cm\n");
            } else {
                printf("# STREAM: off\n");
            }
        }
    } else if (strcmp(cmd, "period") == 0 || strcmp(cmd, "ts") == 0) {
        uint32_t ms = 0;
        if (sscanf(line, "%*s %" SCNu32, &ms) == 1 && cal_set_sample_period_ms(ms)) {
            uint32_t ts = cal_get_sample_period_ms();
            printf("# OK: Ts=%" PRIu32 " ms (%.2f Hz)\n", ts, 1000.0f / (float)ts);
        } else {
            printf("# USAGE: period <%d..%d>\n", MIN_SAMPLE_PERIOD_MS, MAX_SAMPLE_PERIOD_MS);
        }
    } else if (strcmp(cmd, "step") == 0) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            printf("# In PROD mode: run 'cal' (or 'mode cal') to enable calibration mode first.\n");
        } else {
            float target = 0.0f;
            uint32_t dur_ms = 0;
            uint32_t pre_ms = DEFAULT_STEP_PRE_MS;
            int parsed = sscanf(line, "%*s %f %" SCNu32 " %" SCNu32, &target, &dur_ms, &pre_ms);
            if (parsed >= 2 && dur_ms > 0) {
                if (!cal_run_step_response(target, dur_ms, pre_ms)) {
                    printf("# BUSY: another calibration run is already active.\n");
                }
            } else {
                printf("# USAGE: step <target_duty_pct> <duration_ms> [pre_ms]\n");
            }
        }
    } else if (strcmp(cmd, "sweep") == 0) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            printf("# In PROD mode: run 'cal' (or 'mode cal') to enable calibration mode first.\n");
        } else {
            float start_p = 0.0f, end_p = 0.0f, step_p = 0.0f;
            uint32_t settle_ms = 2000;
            int parsed = sscanf(line, "%*s %f %f %f %" SCNu32, &start_p, &end_p, &step_p, &settle_ms);
            if (parsed >= 3 && step_p != 0.0f) {
                if (!cal_run_pwm_sweep(start_p, end_p, step_p, settle_ms)) {
                    printf("# BUSY: another calibration run is already active.\n");
                }
            } else {
                printf("# USAGE: sweep <start_pct> <end_pct> <step_pct> [settle_ms]\n");
            }
        }
    } else {
        printf("# UNKNOWN COMMAND: '%s' (type 'help')\n", cmd);
    }

    fflush(stdout);
}

/* ============================================================================
 * Main Application Entry
 * ============================================================================ */

void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG, ESP_LOG_INFO);

    serial_init();
    cal_core_init();
    cal_set_abort_poll_cb(uart_check_abort);

#if WEB_SERVER_ENABLE
    ESP_ERROR_CHECK(web_server_start());
#endif

    print_help();

    char cmd_buf[CAL_CMD_BUF_LEN];
    size_t cmd_len = 0;
    int64_t stream_t0_us = esp_timer_get_time();
    int64_t last_stream_us = stream_t0_us;

    while (true) {
        uint8_t ch = 0;
        while (uart_read_bytes(CAL_UART_PORT, &ch, 1, 0) > 0) {
            if (ch == '\r' || ch == '\n') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    handle_command(cmd_buf);
                    cmd_len = 0;
                    stream_t0_us = esp_timer_get_time();
                }
            } else if (ch == '\b' || ch == 0x7F) {
                if (cmd_len > 0) {
                    cmd_len--;
                }
            } else if (cmd_len < sizeof(cmd_buf) - 1) {
                cmd_buf[cmd_len++] = (char)ch;
            }
        }

        if (cal_get_streaming()) {
            int64_t now_us = esp_timer_get_time();
            uint32_t ts_ms = cal_get_sample_period_ms();
            if ((now_us - last_stream_us) >= ((int64_t)ts_ms * 1000LL)) {
                last_stream_us = now_us;
                cal_status_t st = cal_get_status(cal_get_mode() == CAL_MODE_IDLE);
                hcsr04_sample_t s = st.last_sample;
                float duty = st.duty_pct;
                float rpm = st.fan_rpm;
                if (s.valid) {
                    printf("%.2f,%.2f,%.1f,%" PRId64 ",%.2f,%.2f\n",
                           (double)(now_us - stream_t0_us) / 1000.0,
                           duty,
                           rpm,
                           s.echo_us,
                           s.dist_cm,
                           s.height_cm);
                } else {
                    printf("%.2f,%.2f,%.1f,-1,NaN,NaN\n",
                           (double)(now_us - stream_t0_us) / 1000.0,
                           duty,
                           rpm);
                }
                fflush(stdout);
            }
        }

        TickType_t idle_ticks = pdMS_TO_TICKS(10);
        vTaskDelay(idle_ticks > 0 ? idle_ticks : 1);
    }
}
