#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "DengFOC.h"
#include "hardware_config.h"
#include "motor_config.h"
#include "ble_control.h"
#include "wifi_control.h"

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

    // 8. 初始化WiFi Web控制（必须在BLE之前初始化，因为共享射频硬件）
    ret = wifi_control_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi初始化失败");
    }

    // 9. 初始化BLE控制（WiFi之后初始化）
    ret = ble_control_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE初始化失败");
    }

    return ESP_OK;
}

// ==================== FOC主循环任务（核心1运行） ====================
static void foc_task(void *arg) {
    int count = 0;
    int ble_count = 0;  // BLE上报计数器（频率更低）
    ESP_LOGI(TAG, "FOC任务已在核心%d启动", xPortGetCoreID());

    while (1) {
        // FOC核心算法执行
        runFOC();

        // 串口命令处理
        processSerialCommand();

        // 定期输出状态信息（串口）
        count++;
        if (count > 200) {
            count = 0;
            if (getPrintEnable()) {
                async_print(
                    DFOC_M0_Current(),
                    DFOC_M0_Angle(),
                    DFOC_M0_Velocity(),
                    M0_target);
            }
        }

        // BLE状态上报（频率更低，每500ms一次）
        ble_count++;
        if (ble_count > 500) {
            ble_count = 0;
            if (ble_notify_is_enabled()) {
                ble_send_motor_status(
                    DFOC_M0_Current(),
                    DFOC_M0_Angle(),
                    DFOC_M0_Velocity(),
                    M0_target);
            }
        }

        // 1ms延时
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ==================== 主程序入口 ====================
extern "C" void app_main(void) {
    // 应用初始化（核心0完成）
    if (app_init() != ESP_OK) {
        ESP_LOGE(TAG, "应用初始化失败，程序终止");
        return;
    }

    ESP_LOGI(TAG, "系统初始化完成");

    // 创建FOC任务到核心1运行，避免蓝牙堆栈抢占
    xTaskCreatePinnedToCore(
        foc_task,          // 任务函数
        "foc_task",        // 任务名称
        8192,              // 栈大小
        NULL,              // 参数
        configMAX_PRIORITIES - 1,  // 高优先级，确保FOC不受蓝牙影响
        NULL,              // 任务句柄
        1                  // 绑定到核心1
    );

    // 核心0保持空闲，由蓝牙和系统任务使用
    ESP_LOGI(TAG, "FOC任务已分配到核心1, 核心%d空闲用于蓝牙和系统任务", xPortGetCoreID());
}
