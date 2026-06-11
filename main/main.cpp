#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "DengFOC.h"
#include "hardware_config.h"
#include "motor_config.h"

static const char *TAG = "main";

// 外部变量声明
extern float M0_target;

// ==================== 配置参数 ====================
// 供电电压
#define POWER_SUPPLY_VOLTAGE 24.0f

// 电机参数 (使用谢工3816)
motor_params_t motor_params = MOTOR_PARAMS_XG3816;

// PID参数
pid_params_t angle_pid = PID_PARAMS_ANGLE_DEFAULT;
pid_params_t velocity_pid = PID_PARAMS_VELOCITY_DEFAULT;
pid_params_t current_pid = PID_PARAMS_CURRENT_DEFAULT;

// ==================== 应用初始化 ====================
esp_err_t app_init(void) {
    ESP_LOGI(TAG, "ESP_MX_FOC 启动...");
    
    // 1. 初始化FOC硬件 (GPIO, PWM, UART)
    esp_err_t ret = DFOC_init(POWER_SUPPLY_VOLTAGE, NULL, NULL, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FOC硬件初始化失败");
        return ret;
    }
    
    // 2. 初始化电机参数
    ret = DFOC_motor_init(&motor_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "电机初始化失败");
        return ret;
    }
    
    // 3. 传感器校准
    DFOC_M0_alignSensor(motor_params.pole_pairs, 1);
    
    // 4. 配置PID参数
    DFOC_M0_SET_ANGLE_PID(angle_pid.P, angle_pid.I, angle_pid.D, angle_pid.ramp, angle_pid.limit);
    DFOC_M0_SET_VEL_PID(velocity_pid.P, velocity_pid.I, velocity_pid.D, velocity_pid.ramp, velocity_pid.limit);
    DFOC_M0_SET_CURRENT_PID(current_pid.P, current_pid.I, current_pid.D, current_pid.ramp, current_pid.limit);
    
    ESP_LOGI(TAG, "PID参数配置完成");
    pid_print_params(&angle_pid, "角度环");
    pid_print_params(&velocity_pid, "速度环");
    pid_print_params(&current_pid, "电流环");
    
    // 5. 设置运行模式
    setRunMode(2);  // 三环模式
    
    // 6. 初始化目标值
    M0_target = 0;
    
    // 7. 使能FOC驱动
    DFOC_enable();
    ESP_LOGI(TAG, "FOC驱动器已使能");
    
    return ESP_OK;
}

// ==================== 主程序入口 ====================
extern "C" void app_main(void) {
    // 应用初始化
    if (app_init() != ESP_OK) {
        ESP_LOGE(TAG, "应用初始化失败，程序终止");
        return;
    }
    
    ESP_LOGI(TAG, "系统初始化完成，开始运行FOC控制循环");
    
    // 主循环计数器
    int count = 0;
    
    // 主循环
    while(1) {
        // FOC核心算法执行
        runFOC();
        
        // 串口命令处理
        processSerialCommand();
        
        // 定期输出状态信息（非阻塞）
        count++;
        if(count > 200) {
            count = 0;
            if(getPrintEnable()) {
                // 使用非阻塞串口打印，不会阻塞FOC控制
                serialPrint("%f,%f,%f,%f\n", 
                    (double)DFOC_M0_Current(), 
                    (double)DFOC_M0_Angle(), 
                    (double)DFOC_M0_Velocity(), 
                    (double)M0_target);
            }
        }
        
        // 1ms延时
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}