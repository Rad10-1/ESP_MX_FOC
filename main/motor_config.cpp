#include "motor_config.h"
#include "esp_log.h"
#include "string.h"

static const char *TAG = "MOTOR_CONFIG";

// 当前电机参数存储
static motor_params_t current_motor_params = MOTOR_PARAMS_XG3816;

// ==================== 电机参数管理 ====================
motor_params_t motor_get_default_params(void) {
    motor_params_t params = MOTOR_PARAMS_XG3816;
    return params;
}

esp_err_t motor_set_params(const motor_params_t *params) {
    if (params == NULL) {
        ESP_LOGE(TAG, "电机参数为空");
        return ESP_ERR_INVALID_ARG;
    }

    memcpy(&current_motor_params, params, sizeof(motor_params_t));
    ESP_LOGI(TAG, "电机参数已更新");
    motor_print_params(params);
    return ESP_OK;
}

motor_params_t motor_get_current_params(void) {
    return current_motor_params;
}

// ==================== PID参数管理 ====================
pid_params_t pid_get_default_angle_params(void) {
    pid_params_t params = PID_PARAMS_ANGLE_DEFAULT;
    return params;
}

pid_params_t pid_get_default_velocity_params(void) {
    pid_params_t params = PID_PARAMS_VELOCITY_DEFAULT;
    return params;
}

pid_params_t pid_get_default_current_params(void) {
    pid_params_t params = PID_PARAMS_CURRENT_DEFAULT;
    return params;
}

// ==================== 电流检测参数管理 ====================
current_sense_params_t current_sense_get_default_params(void) {
    current_sense_params_t params = CURRENT_SENSE_PARAMS_DEFAULT;
    return params;
}

// ==================== 打印函数 ====================
void motor_print_params(const motor_params_t *params) {
    if (params == NULL) return;
    
    ESP_LOGI(TAG, "========== 电机参数 ==========");
    ESP_LOGI(TAG, "极对数: %d", params->pole_pairs);
    ESP_LOGI(TAG, "定子电阻: %.4f Ω", params->phase_resistance);
    ESP_LOGI(TAG, "定子电感: %.6f H", params->phase_inductance);
    ESP_LOGI(TAG, "KV值: %.1f", params->kv_rating);
    ESP_LOGI(TAG, "电压限制: %.1f V", params->voltage_limit);
    ESP_LOGI(TAG, "电流限制: %.1f A", params->current_limit);
    ESP_LOGI(TAG, "==============================");
}

void pid_print_params(const pid_params_t *params, const char *name) {
    if (params == NULL || name == NULL) return;
    
    ESP_LOGI(TAG, "========== %s PID参数 ==========", name);
    ESP_LOGI(TAG, "P: %.4f", params->P);
    ESP_LOGI(TAG, "I: %.4f", params->I);
    ESP_LOGI(TAG, "D: %.4f", params->D);
    ESP_LOGI(TAG, "Ramp: %.1f", params->ramp);
    ESP_LOGI(TAG, "Limit: %.1f", params->limit);
    ESP_LOGI(TAG, "=================================");
}