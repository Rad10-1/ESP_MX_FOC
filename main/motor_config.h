#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==================== 电机参数结构体 ====================
typedef struct {
    int pole_pairs;             // 极对数
    float phase_resistance;     // 定子电阻 (Ω)
    float phase_inductance;     // 定子电感 (H)
    float kv_rating;            // 电机KV值
    float voltage_limit;        // 电压限制 (V)
    float current_limit;        // 电流限制 (A)
} motor_params_t;

// ==================== PID参数结构体 ====================
typedef struct {
    float P;                    // 比例系数
    float I;                    // 积分系数
    float D;                    // 微分系数
    float ramp;                 // 输出斜率限制
    float limit;                // 输出限制
} pid_params_t;

// ==================== 滤波器参数结构体 ====================
typedef struct {
    float time_constant;        // 时间常数
} filter_params_t;

// ==================== 电流检测参数结构体 ====================
typedef struct {
    float shunt_resistor;       // 分流电阻 (Ω)
    float amp_gain;             // 放大器增益
    float volts_to_amps_ratio;  // 电压到电流转换比
} current_sense_params_t;

// ==================== 预定义电机参数 ====================
// 小巨人电机
#define MOTOR_PARAMS_XIAOJUREN { \
    .pole_pairs = 5, \
    .phase_resistance = 2.15f, \
    .phase_inductance = 0.0008295f, \
    .kv_rating = 177.0f, \
    .voltage_limit = 24.0f, \
    .current_limit = 5.0f \
}

// 谢工3517电机
#define MOTOR_PARAMS_XG3517 { \
    .pole_pairs = 5, \
    .phase_resistance = 1.17f / 2.0f, \
    .phase_inductance = 0.000200f, \
    .kv_rating = 400.0f, \
    .voltage_limit = 24.0f, \
    .current_limit = 10.0f \
}

// 谢工3810电机
#define MOTOR_PARAMS_XG3810 { \
    .pole_pairs = 7, \
    .phase_resistance = 0.514f / 2.0f, \
    .phase_inductance = 0.000130f / 2.0f, \
    .kv_rating = 600.0f, \
    .voltage_limit = 24.0f, \
    .current_limit = 15.0f \
}

// 谢工3816电机 (默认)
#define MOTOR_PARAMS_XG3816 { \
    .pole_pairs = 5, \
    .phase_resistance = 0.550f / 2.0f, \
    .phase_inductance = 0.000200f / 2.0f, \
    .kv_rating = 400.0f, \
    .voltage_limit = 24.0f, \
    .current_limit = 10.0f \
}

// ==================== 默认PID参数 ====================
// 角度环PID默认参数
#define PID_PARAMS_ANGLE_DEFAULT { \
    .P = 1.0f, \
    .I = 0.0f, \
    .D = 0.0f, \
    .ramp = 100000.0f, \
    .limit = 200.0f \
}

// 速度环PID默认参数
#define PID_PARAMS_VELOCITY_DEFAULT { \
    .P = 0.01f, \
    .I = 0.01f, \
    .D = 0.0f, \
    .ramp = 1000.0f, \
    .limit = 1.0f \
}

// 电流环PID默认参数
#define PID_PARAMS_CURRENT_DEFAULT { \
    .P = 1.0f, \
    .I = 100.0f, \
    .D = 0.0f, \
    .ramp = 100000.0f, \
    .limit = 24.0f \
}

// ==================== 默认滤波器参数 ====================
#define FILTER_PARAMS_VELOCITY_DEFAULT { .time_constant = 0.01f }
#define FILTER_PARAMS_CURRENT_DEFAULT { .time_constant = 0.001f }
#define FILTER_PARAMS_ANGLE_DEFAULT { .time_constant = 0.05f }

// ==================== 默认电流检测参数 ====================
#define CURRENT_SENSE_PARAMS_DEFAULT { \
    .shunt_resistor = 0.01f, \
    .amp_gain = 50.0f, \
    .volts_to_amps_ratio = 1.0f / 0.01f / 50.0f \
}

// ==================== 配置管理函数 ====================
/**
 * @brief 获取默认电机参数
 * @return 默认电机参数结构体
 */
motor_params_t motor_get_default_params(void);

/**
 * @brief 设置电机参数
 * @param params 电机参数结构体
 * @return ESP_OK成功
 */
esp_err_t motor_set_params(const motor_params_t *params);

/**
 * @brief 获取当前电机参数
 * @return 当前电机参数结构体
 */
motor_params_t motor_get_current_params(void);

/**
 * @brief 获取默认角度PID参数
 * @return PID参数结构体
 */
pid_params_t pid_get_default_angle_params(void);

/**
 * @brief 获取默认速度PID参数
 * @return PID参数结构体
 */
pid_params_t pid_get_default_velocity_params(void);

/**
 * @brief 获取默认电流PID参数
 * @return PID参数结构体
 */
pid_params_t pid_get_default_current_params(void);

/**
 * @brief 获取默认电流检测参数
 * @return 电流检测参数结构体
 */
current_sense_params_t current_sense_get_default_params(void);

/**
 * @brief 打印电机参数信息
 * @param params 电机参数结构体
 */
void motor_print_params(const motor_params_t *params);

/**
 * @brief 打印PID参数信息
 * @param params PID参数结构体
 * @param name PID环名称
 */
void pid_print_params(const pid_params_t *params, const char *name);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_CONFIG_H