#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "esp_err.h"

/* Initializes NVS, Wi-Fi (SoftAP or STA per calibration_config.h), and HTTP server */
esp_err_t web_server_start(void);

#endif /* WEB_SERVER_H */
