#ifndef BLE_CONTROL_H
#define BLE_CONTROL_H

#include "esp_err.h"

// BLE设备名称
#define BLE_DEVICE_NAME "ESP_FOC_Motor"

// BLE服务UUID和特征值UUID
#define BLE_SERVICE_UUID      "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_CHAR_CMD_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a8"  // 控制命令（可写）
#define BLE_CHAR_STATUS_UUID   "ca73b3ba-39f6-4ab3-91ae-186dc9577d66"  // 状态反馈（可读+通知）

// 初始化BLE控制模块
esp_err_t ble_control_init(void);

// 发送状态到BLE客户端（通知）
void ble_control_send_status(const char *status);

// 发送电机状态（格式化后通知）
void ble_send_motor_status(float current, float angle, float velocity, float target);

// BLE是否已连接
bool ble_control_is_connected(void);

// BLE通知是否已启用
bool ble_notify_is_enabled(void);

// BLE开启/关闭控制
esp_err_t ble_control_start(void);
esp_err_t ble_control_stop(void);
bool ble_is_running(void);

#endif // BLE_CONTROL_H
