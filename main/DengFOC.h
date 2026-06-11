#ifndef DENGFOC_H
#define DENGFOC_H

#include "esp_err.h"
#include "hardware_config.h"
#include "motor_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==================== FOC初始化函数 ====================
/**
 * @brief 初始化FOC系统 (包括GPIO、PWM、ADC、UART)
 * @param power_supply 供电电压
 * @param gpio_config GPIO配置 (可选, NULL使用默认)
 * @param pwm_config PWM配置 (可选, NULL使用默认)
 * @param uart_config UART配置 (可选, NULL使用默认)
 * @return ESP_OK成功
 */
esp_err_t DFOC_init(float power_supply, 
                    const gpio_config_t_foc *gpio_config,
                    const pwm_config_t_foc *pwm_config,
                    const uart_config_t_foc *uart_config);

/**
 * @brief 初始化电机参数和观测器
 * @param motor_params 电机参数 (可选, NULL使用默认)
 * @return ESP_OK成功
 */
esp_err_t DFOC_motor_init(const motor_params_t *motor_params);

// ==================== 基础控制函数 ====================
void DFOC_enable(void);
void DFOC_disable(void);
void DFOC_hardwareSelfCheck(void);

// ==================== 传感器校准 ====================
void DFOC_M0_alignSensor(int pole_pairs, int direction);

// ==================== PID配置 ====================
void DFOC_M0_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit);
void DFOC_M0_SET_VEL_PID(float P, float I, float D, float ramp, float limit);
void DFOC_M0_SET_CURRENT_PID(float P, float I, float D, float ramp, float limit);

// ==================== 状态读取 ====================
float DFOC_M0_Velocity(void);
float DFOC_M0_Angle(void);
float DFOC_M0_Current(void);
float DFOC_M0_current_a(void);
float DFOC_M0_current_b(void);

// ==================== 控制模式 ====================
void setRunMode(int mode);
int getRunMode(void);

// ==================== 运动控制 ====================
void DFOC_M0_setTorque(float target);
void DFOC_M0_setVelocity(float target);
void DFOC_M0_set_Velocity_Angle(float target);
void DFOC_M0_set_Force_Angle(float target);

// ==================== 主循环 ====================
void runFOC(void);
void processSerialCommand(void);

// ==================== 命令解析（供BLE/串口共用） ====================
void processSerialCommandText(const char *command);

// ==================== 状态打印控制 ====================
void setPrintEnable(int enable);
int getPrintEnable(void);

// ==================== 非阻塞串口打印 ====================
// core1只做队列写入(极快)，core0负责格式化+发送
// 传入4个浮点数：电流, 角度, 速度, 目标值
void async_print(float v1, float v2, float v3, float v4);

// ==================== 内部函数 (供模块调用) ====================
void M0_setPwm(float Ua, float Ub, float Uc);
void M0_setTorque(float Uq, float angle_el);
float S0_electricalAngle(void);
float cal_Iq_Id(float current_a, float current_b, float angle_el);
float serial_motor_target(void);
void serialReceiveUserCommand(void);
float DFOC_M0_VEL_PID(float error);
float DFOC_M0_ANGLE_PID(float error);
float _normalizeAngle(float angle);

#ifdef __cplusplus
}
#endif

#endif