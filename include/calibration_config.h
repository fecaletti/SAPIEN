#ifndef CALIBRATION_CONFIG_H
#define CALIBRATION_CONFIG_H

#include "driver/gpio.h"
#include "driver/ledc.h"

/* ============================================================================
 * Hardware Configuration (Adjust to match your wiring)
 * ============================================================================ */

/* Fan PWM Output (AVC DE07015B12L - 12V 4-wire Intel PWM spec: 25 kHz) */
#define FAN_PWM_GPIO            GPIO_NUM_25
#define FAN_PWM_FREQ_HZ         25000
#define FAN_PWM_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define FAN_PWM_TIMER           LEDC_TIMER_0
#define FAN_PWM_CHANNEL         LEDC_CHANNEL_0
#define FAN_PWM_RESOLUTION      LEDC_TIMER_10_BIT   /* 0..1023 (~0.1% step at 25 kHz) */
#define FAN_PWM_MAX_DUTY        ((1U << FAN_PWM_RESOLUTION) - 1U)

/* Set to 1 if using an inverting NPN/MOSFET driver stage on the PWM line */
#define FAN_PWM_INVERT          0

/* Fan Tachometer Input (AVC DE07015B12L open-collector Sense/TACH pin)
 * NOTE: Use a GPIO that supports internal pull-up (avoid GPIO34..39 unless using
 *       an external 4.7k-10k pull-up resistor to 3.3V). Never pull up to 12V!
 */
#define FAN_TACH_GPIO           GPIO_NUM_33
#define FAN_TACH_PULSES_PER_REV 2       /* Standard Intel 4-wire fan: 2 PPR */
#define FAN_TACH_WINDOW_SIZE    9       /* Rolling median window (odd size rejects glitches) */
#define FAN_TACH_MIN_PULSE_US   3000    /* Glitch filter (>10,000 RPM rejected for 2 PPR) */
#define FAN_TACH_TIMEOUT_US     500000  /* No pulse for 0.5 s -> 0 RPM */

/* Ultrasonic Distance Sensor (HC-SR04) placed at the top of the acrylic tube
 * NOTE: HC-SR04 ECHO outputs 5V logic — use a voltage divider (e.g. 1k + 2k)
 *       or level shifter before connecting to the ESP32 3.3V GPIO!
 */
#define HCSR04_TRIG_GPIO        GPIO_NUM_26
#define HCSR04_ECHO_GPIO        GPIO_NUM_27

/* Speed of sound at ~20 C: 343 m/s = 0.0343 cm/us (round-trip -> / 2) */
#define HCSR04_CM_PER_US        (0.0343f / 2.0f)

/* Echo timeouts (us) */
#define HCSR04_WAIT_HIGH_US     5000    /* Max wait for ECHO rising edge */
#define HCSR04_TIMEOUT_US       15000   /* Max ECHO pulse width (~257 cm) */

/* Minimum gap between consecutive pings to avoid residual tube echoes */
#define HCSR04_PING_GAP_MS      30

/* ============================================================================
 * Tube Geometry & Sampling Defaults
 * ============================================================================ */

/* Distance from sensor face to sphere resting position at bottom of tube (cm).
 * Used to compute sphere height: height_cm = tube_height_cm - dist_cm.
 */
#define DEFAULT_TUBE_HEIGHT_CM      24.0f

/* Default Production Mode PID Controller Settings (Tustin discretization, Ts = 50 ms)
 * Matches C(s) = Kp + Ki/s + Kd*N*s/(s + N) -> C(z) Eq. (4) with N = 5.0 rad/s (tau_f = 0.2 s)
 */
#define DEFAULT_TARGET_HEIGHT_CM    12.0f   /* Mid-tube target height (cm) */
#define DEFAULT_PID_KP              2.45f   /* Proportional gain (% duty / cm) */
#define DEFAULT_PID_KI              2.60f   /* Integral gain (% duty / (cm*s)) */
#define DEFAULT_PID_KD              0.81f   /* Derivative gain (% duty * s / cm) */
#define PID_DERIV_FILTER_N          5.0f    /* Derivative LPF pole N (rad/s), p = 0.778 at 50 ms */
#define PID_INTEGRAL_LIMIT          40.0f   /* Anti-windup clamp on I term (% duty) */

#define DEFAULT_SAMPLE_PERIOD_MS    50      /* 20 Hz sampling (safe for HC-SR04 echoes) */
#define MIN_SAMPLE_PERIOD_MS        25
#define MAX_SAMPLE_PERIOD_MS        2000

#define DEFAULT_READ_SAMPLES        10      /* Default pings averaged by `read` */
#define DEFAULT_SWEEP_SAMPLES       15      /* Pings averaged per `sweep` point */
#define MAX_STAT_SAMPLES            64

#define DEFAULT_STEP_PRE_MS         500     /* Pre-step baseline duration (ms) */

/* ============================================================================
 * Serial & Web Server Configuration
 * ============================================================================ */

#define CAL_UART_PORT               UART_NUM_0
#define CAL_UART_BAUD               115200
#define CAL_CMD_BUF_LEN             128

/* Set to 0 to disable Wi-Fi + Web Server completely */
#define WEB_SERVER_ENABLE           1

/* 0 = SoftAP mode (ESP32 creates its own Wi-Fi at http://192.168.4.1)
 * 1 = Station mode (ESP32 joins an existing Wi-Fi router)
 */
#define WIFI_USE_STA                0

/* SoftAP settings (used when WIFI_USE_STA == 0) */
#define WIFI_AP_SSID                "SAPIEN-Cal"
#define WIFI_AP_PASS                "sapien1234"    /* Min 8 chars, or "" for open */
#define WIFI_AP_CHANNEL             1
#define WIFI_AP_MAX_CONN            4

/* Station settings (used when WIFI_USE_STA == 1) */
#define WIFI_STA_SSID               "YOUR_WIFI_SSID"
#define WIFI_STA_PASS               "YOUR_WIFI_PASSWORD"

/* In-memory CSV buffer for downloading last step/sweep from the Web UI */
#define WEB_CSV_BUF_SIZE            32768

#endif /* CALIBRATION_CONFIG_H */
