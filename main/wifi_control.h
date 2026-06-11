#ifndef WIFI_CONTROL_H
#define WIFI_CONTROL_H

#include "esp_err.h"

// WiFi AP配置
#define WIFI_AP_SSID      "ESP_FOC_Motor"
#define WIFI_AP_PASSWORD  "12345678"  // 至少8位
#define WIFI_AP_CHANNEL   1
#define WIFI_AP_MAX_CONN  4

// 初始化WiFi Web控制模块
esp_err_t wifi_control_init(void);

// 发送电机状态到Web客户端
void wifi_send_status(float current, float angle, float velocity, float target);

// 检查WiFi是否有客户端连接
bool wifi_is_connected(void);

// WiFi开启/关闭控制
esp_err_t wifi_control_start(void);
esp_err_t wifi_control_stop(void);
bool wifi_is_running(void);

#endif // WIFI_CONTROL_H