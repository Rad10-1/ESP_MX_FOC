#include "DengFOC.h"
#include "hardware_config.h"
#include "motor_config.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wifi_control.h"
#include "ble_control.h"
#include "math.h"
#include "string.h"
#include "stdio.h"

#include "lowpass_filter.h"
#include "pid.h"
#include "InlineCurrent.h"
#include "MXLEMMINGObserver.h"

static const char *TAG = "DengFOC";

// ==================== 非阻塞串口打印 ====================
// 设计原则：core1只做极快的队列写入，core0负责格式化+发送
// core1: xQueueSend() -> 约几us, 仅拷贝内存
// core0: 从队列读取 -> vsnprintf格式化 -> uart发送

#define ASYNC_TX_QUEUE_SIZE  32   // 最多缓存32条消息

typedef struct {
    float val1;
    float val2;
    float val3;
    float val4;
} async_msg_t;

static QueueHandle_t async_tx_queue = NULL;
static TaskHandle_t async_tx_task_handle = NULL;

// core1调用：极快，只做队列写入，不做任何格式化
void async_print(float v1, float v2, float v3, float v4) {
    if(async_tx_queue == NULL) return;
    async_msg_t msg = { v1, v2, v3, v4 };
    xQueueSend(async_tx_queue, &msg, 0);  // 非阻塞，队列满则丢弃
}

// core0任务：负责格式化+发送（不影响FOC）
static void async_tx_task(void *arg) {
    char buf[128];
    async_msg_t msg;

    while(1) {
        // 等待消息（阻塞等待不影响core1）
        if(xQueueReceive(async_tx_queue, &msg, pdMS_TO_TICKS(100)) == pdTRUE) {
            // 格式化在core0执行
            int len = snprintf(buf, sizeof(buf), "%.2f,%.2f,%.2f,%.2f\n",
                (double)msg.val1, (double)msg.val2,
                (double)msg.val3, (double)msg.val4);

            // 写入UART发送
            if(len > 0) {
                uart_tx_chars(UART_NUM_0, buf, len);
            }
        }
    }
}

// 启动异步打印（core0运行发送任务）
static void async_print_init(void) {
    async_tx_queue = xQueueCreate(ASYNC_TX_QUEUE_SIZE, sizeof(async_msg_t));

    xTaskCreatePinnedToCore(
        async_tx_task, "async_tx",
        2048, NULL, 1, &async_tx_task_handle, 0  // 核心0
    );
}

// ==================== 全局变量 ====================
float voltage_power_supply;

// 状态打印控制
static int print_enabled = 1;

// 电机停止状态标记 (1=已停止, 0=运行中)
static int motor_stopped = 0;

// 数学常量
#define _PI 3.14159265359f
#define _PI_2 1.57079632679f
#define _PI_3 1.0471975512f
#define _3PI_2 4.71238898038f
#define _2PI 6.28318530718f
#define _SQRT3 1.73205080757f
#define _SQRT3_2 0.86602540378f
#define _1_SQRT3 0.57735026919f
#define _2_SQRT3 1.15470053838f

// 约束宏
#define _constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

// ==================== 硬件配置存储 ====================
static gpio_config_t_foc gpio_cfg;
static pwm_config_t_foc pwm_cfg;

// ==================== 电机状态变量 ====================
float S0_zero_electric_angle = 0;
int M0_PP = 1, M0_DIR = 1;

// ==================== 滤波器 ====================
LowPassFilter M0_Vel_Flt = LowPassFilter(0.01);
LowPassFilter M0_Curr_Flt = LowPassFilter(0.001);
LowPassFilter M0_Angle_Flt = LowPassFilter(0.05);

// ==================== PID控制器 ====================
PIDController vel_loop_M0(0.2, 0, 0, 100000, 12);
PIDController angle_loop_M0(0.2, 0, 0, 100000, 100);
PIDController current_loop_M0(1.2, 0, 0, 100000, 24);

// ==================== 电流检测和观测器 ====================
CurrSense CS_M0 = CurrSense(0);
MXLEMMINGObserver M0_observer(5, 0.275f, 0.0001f, 400.0f);

// ==================== 目标值和运行模式 ====================
float M0_target = 0;

enum RunMode {
    MODE_TORQUE = 0,
    MODE_VELOCITY,
    MODE_POSITION_VELOCITY,
    MODE_POSITION_TORQUE
};

RunMode current_mode = MODE_POSITION_VELOCITY;

// ==================== FOC系统初始化 ====================
esp_err_t DFOC_init(float power_supply, 
                    const gpio_config_t_foc *gpio_config,
                    const pwm_config_t_foc *pwm_config,
                    const uart_config_t_foc *uart_config) {
    
    voltage_power_supply = power_supply;
    ESP_LOGI(TAG, "驱动器供电电压设置为 %.1fV", power_supply);

    // 使用默认配置或用户配置
    gpio_cfg = (gpio_config != NULL) ? *gpio_config : hw_get_default_gpio_config();
    pwm_cfg = (pwm_config != NULL) ? *pwm_config : hw_get_default_pwm_config();
    uart_config_t_foc uart_cfg = (uart_config != NULL) ? *uart_config : hw_get_default_uart_config();

    // 初始化GPIO
    esp_err_t ret = hw_gpio_init(&gpio_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO初始化失败");
        return ret;
    }

    // 初始化PWM
    int pwm_pins[4] = {gpio_cfg.pwm_a_pin, gpio_cfg.pwm_b_pin, gpio_cfg.pwm_c_pin, gpio_cfg.enable_pin};
    ret = hw_pwm_init(&pwm_cfg, pwm_pins);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PWM初始化失败");
        return ret;
    }

    // 初始化UART
    ret = hw_uart_init(&uart_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART初始化失败");
        return ret;
    }

    // 启动异步打印任务（核心1，不阻塞FOC控制）
    async_print_init();

    ESP_LOGI(TAG, "FOC硬件初始化完成 (供电: %.1fV)", voltage_power_supply);
    ESP_LOGI(TAG, "串口命令已就绪，输入 help 或 ? 查看命令列表");
    return ESP_OK;
}

// ==================== 电机初始化 ====================
esp_err_t DFOC_motor_init(const motor_params_t *motor_params) {
    motor_params_t params = (motor_params != NULL) ? *motor_params : motor_get_default_params();
    
    // 更新电机参数
    motor_set_params(&params);
    
    // 更新电机极对数和方向
    M0_PP = params.pole_pairs;
    M0_DIR = 1;
    
    // 更新观测器参数
    M0_observer.setMotorParameters(params.pole_pairs, params.phase_resistance, 
                                    params.phase_inductance, params.kv_rating);
    
    // 初始化电流检测
    CS_M0.init();
    M0_observer.setCurrentSensor(&CS_M0);
    
    // 更新PID限制
    vel_loop_M0.limit = voltage_power_supply / 2;
    
    ESP_LOGI(TAG, "电机初始化完成: 极对数=%d, 方向=%d", M0_PP, M0_DIR);
    motor_print_params(&params);
    return ESP_OK;
}

// ==================== PID配置函数 ====================
void DFOC_M0_SET_VEL_PID(float P, float I, float D, float ramp, float limit) {
    vel_loop_M0.P = P;
    vel_loop_M0.I = I;
    vel_loop_M0.D = D;
    vel_loop_M0.output_ramp = ramp;
    vel_loop_M0.limit = limit;
    vel_loop_M0.reset();
    ESP_LOGI(TAG, "速度环PID已设置: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f", P, I, D, ramp, limit);
}

void DFOC_M0_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit) {
    angle_loop_M0.P = P;
    angle_loop_M0.I = I;
    angle_loop_M0.D = D;
    angle_loop_M0.output_ramp = ramp;
    angle_loop_M0.limit = limit;
    angle_loop_M0.reset();
    ESP_LOGI(TAG, "角度环PID已设置: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f", P, I, D, ramp, limit);
}

void DFOC_M0_SET_CURRENT_PID(float P, float I, float D, float ramp, float limit) {
    current_loop_M0.P = P;
    current_loop_M0.I = I;
    current_loop_M0.D = D;
    current_loop_M0.output_ramp = ramp;
    current_loop_M0.limit = limit;
    current_loop_M0.reset();
    ESP_LOGI(TAG, "电流环PID已设置: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f", P, I, D, ramp, limit);
}

float DFOC_M0_VEL_PID(float error) {
    return vel_loop_M0(error);
}

float DFOC_M0_ANGLE_PID(float error) {
    return angle_loop_M0(error);
}

// ==================== 角度归一化 ====================
float _normalizeAngle(float angle) {
    float a = fmod(angle, 2 * (float)M_PI);
    return a >= 0 ? a : (a + 2 * (float)M_PI);
}

// ==================== PWM设置 ====================
void M0_setPwm(float Ua, float Ub, float Uc) {
    Ua = _constrain(Ua, 0.0f, voltage_power_supply);
    Ub = _constrain(Ub, 0.0f, voltage_power_supply);
    Uc = _constrain(Uc, 0.0f, voltage_power_supply);

    float dc_a = _constrain(Ua / voltage_power_supply, 0.0f, 1.0f);
    float dc_b = _constrain(Ub / voltage_power_supply, 0.0f, 1.0f);
    float dc_c = _constrain(Uc / voltage_power_supply, 0.0f, 1.0f);

    hw_set_pwm_duty(LEDC_CHANNEL_0, (uint32_t)(dc_a * 255));
    hw_set_pwm_duty(LEDC_CHANNEL_1, (uint32_t)(dc_b * 255));
    hw_set_pwm_duty(LEDC_CHANNEL_2, (uint32_t)(dc_c * 255));
}

// ==================== SVPWM扭矩设置 ====================
void M0_setTorque(float Uq, float angle_el) {
    if(Uq < 0)
        angle_el += _PI;
    Uq = fabs(Uq);

    angle_el = _normalizeAngle(angle_el + _PI_2);
    int sector = (int)floor(angle_el / _PI_3) + 1;

    float T1 = _SQRT3 * sin(sector * _PI_3 - angle_el) * Uq / voltage_power_supply;
    float T2 = _SQRT3 * sin(angle_el - (sector - 1.0f) * _PI_3) * Uq / voltage_power_supply;
    float T0 = 1 - T1 - T2;

    float Ta, Tb, Tc;
    switch(sector) {
        case 1:
            Ta = T1 + T2 + T0 / 2;
            Tb = T2 + T0 / 2;
            Tc = T0 / 2;
            break;
        case 2:
            Ta = T1 + T0 / 2;
            Tb = T1 + T2 + T0 / 2;
            Tc = T0 / 2;
            break;
        case 3:
            Ta = T0 / 2;
            Tb = T1 + T2 + T0 / 2;
            Tc = T2 + T0 / 2;
            break;
        case 4:
            Ta = T0 / 2;
            Tb = T1 + T0 / 2;
            Tc = T1 + T2 + T0 / 2;
            break;
        case 5:
            Ta = T2 + T0 / 2;
            Tb = T0 / 2;
            Tc = T1 + T2 + T0 / 2;
            break;
        case 6:
            Ta = T1 + T2 + T0 / 2;
            Tb = T0 / 2;
            Tc = T1 + T0 / 2;
            break;
        default:
            Ta = 0;
            Tb = 0;
            Tc = 0;
    }

    float Ua = Ta * voltage_power_supply;
    float Ub = Tb * voltage_power_supply;
    float Uc = Tc * voltage_power_supply;

    M0_setPwm(Ua, Ub, Uc);
}

// ==================== 使能控制 ====================
void DFOC_enable(void) {
    hw_set_enable(gpio_cfg.enable_pin, gpio_cfg.enable0_pin, 1);
}

void DFOC_disable(void) {
    hw_set_enable(gpio_cfg.enable_pin, gpio_cfg.enable0_pin, 0);
}

// ==================== 状态打印控制 ====================
void setPrintEnable(int enable) {
    print_enabled = (enable != 0) ? 1 : 0;
    ESP_LOGI(TAG, "状态打印: %s", print_enabled ? "开启" : "关闭");
}

int getPrintEnable(void) {
    return print_enabled;
}

// ==================== 硬件自检 ====================
void DFOC_hardwareSelfCheck(void) {
    ESP_LOGI(TAG, "\n========== 硬件自检开始 ==========");
    int pass_count = 0;
    int fail_count = 0;

    ESP_LOGI(TAG, "\n--- [1] 电流检测模块 (CS_M0) ---");
    ESP_LOGI(TAG, "  ADC引脚: A=%d, B=%d", CS_M0.pinA, CS_M0.pinB);

    float adc_a_volt = CS_M0.readADCVoltageInline(CS_M0.pinA);
    float adc_b_volt = CS_M0.readADCVoltageInline(CS_M0.pinB);
    int adc_a = (int)(adc_a_volt * (4095.0f / 3.3f));
    int adc_b = (int)(adc_b_volt * (4095.0f / 3.3f));
    ESP_LOGI(TAG, "  ADC原始值: A=%d, B=%d", adc_a, adc_b);

    bool adc_a_ok = (adc_a > 50 && adc_a < 4045);
    bool adc_b_ok = (adc_b > 50 && adc_b < 4045);

    if(adc_a_ok) {
        ESP_LOGI(TAG, "  [OK] ADC通道A 正常");
        pass_count++;
    } else {
        ESP_LOGI(TAG, "  [FAIL] ADC通道A 异常 (值=%d)", adc_a);
        fail_count++;
    }
    if(adc_b_ok) {
        ESP_LOGI(TAG, "  [OK] ADC通道B 正常");
        pass_count++;
    } else {
        ESP_LOGI(TAG, "  [FAIL] ADC通道B 异常 (值=%d)", adc_b);
        fail_count++;
    }

    CS_M0.getPhaseCurrents();
    ESP_LOGI(TAG, "  相电流: Ia=%.4fA, Ib=%.4fA, Ic=%.4fA",
             CS_M0.current_a, CS_M0.current_b, CS_M0.current_c);

    bool ia_ok = (fabs(CS_M0.current_a) < 1.0f);
    bool ib_ok = (fabs(CS_M0.current_b) < 1.0f);

    if(ia_ok) {
        ESP_LOGI(TAG, "  [OK] 相电流A 在正常范围");
        pass_count++;
    } else {
        ESP_LOGI(TAG, "  [FAIL] 相电流A 偏大 (%.4fA)", CS_M0.current_a);
        fail_count++;
    }
    if(ib_ok) {
        ESP_LOGI(TAG, "  [OK] 相电流B 在正常范围");
        pass_count++;
    } else {
        ESP_LOGI(TAG, "  [FAIL] 相电流B 偏大 (%.4fA)", CS_M0.current_b);
        fail_count++;
    }

    ESP_LOGI(TAG, "\n--- [2] 三相PWM输出 ---");
    ESP_LOGI(TAG, "  PWM引脚: A=%d, B=%d, C=%d", gpio_cfg.pwm_a_pin, gpio_cfg.pwm_b_pin, gpio_cfg.pwm_c_pin);

    const uint8_t test_duty = 10;

    ESP_LOGI(TAG, "  测试A相... ");
    hw_set_pwm_duty(LEDC_CHANNEL_0, test_duty);
    hw_set_pwm_duty(LEDC_CHANNEL_1, 0);
    hw_set_pwm_duty(LEDC_CHANNEL_2, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "完成");

    ESP_LOGI(TAG, "  测试B相... ");
    hw_set_pwm_duty(LEDC_CHANNEL_0, 0);
    hw_set_pwm_duty(LEDC_CHANNEL_1, test_duty);
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "完成");

    ESP_LOGI(TAG, "  测试C相... ");
    hw_set_pwm_duty(LEDC_CHANNEL_1, 0);
    hw_set_pwm_duty(LEDC_CHANNEL_2, test_duty);
    vTaskDelay(pdMS_TO_TICKS(50));
    hw_set_pwm_duty(LEDC_CHANNEL_2, 0);
    ESP_LOGI(TAG, "完成");

    ESP_LOGI(TAG, "  [OK] 三相PWM输出 正常（若无硬件报错）");
    pass_count++;

    ESP_LOGI(TAG, "\n--- [3] 使能/LED引脚 ---");
    ESP_LOGI(TAG, "  LED引脚: %d, 使能引脚: %d", gpio_cfg.enable_pin, gpio_cfg.enable0_pin);

    ESP_LOGI(TAG, "  测试LED(闪烁)... ");
    hw_set_pwm_duty(LEDC_CHANNEL_3, 20);
    vTaskDelay(pdMS_TO_TICKS(200));
    hw_set_pwm_duty(LEDC_CHANNEL_3, 100);
    vTaskDelay(pdMS_TO_TICKS(200));
    hw_set_pwm_duty(LEDC_CHANNEL_3, 20);
    ESP_LOGI(TAG, "完成（视觉确认LED明暗变化）");

    ESP_LOGI(TAG, "  测试使能引脚... ");
    hw_set_enable(gpio_cfg.enable_pin, gpio_cfg.enable0_pin, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    hw_set_enable(gpio_cfg.enable_pin, gpio_cfg.enable0_pin, 0);
    ESP_LOGI(TAG, "完成");

    ESP_LOGI(TAG, "  [OK] 使能/LED引脚 正常（若无硬件报错）");
    pass_count++;

    ESP_LOGI(TAG, "\n--- [4] 观测器状态 ---");
    float est_angle = M0_observer.getEstimatedAngle();
    float est_vel = M0_observer.getEstimatedVelocity();

    ESP_LOGI(TAG, "  估计角度: %.4f rad", est_angle);
    ESP_LOGI(TAG, "  估计速度: %.4f rad/s", est_vel);

    if(!isnan(est_angle) && !isnan(est_vel)) {
        ESP_LOGI(TAG, "  [OK] 观测器数值有效");
        pass_count++;
    } else {
        ESP_LOGI(TAG, "  [FAIL] 观测器返回NaN");
        fail_count++;
    }

    ESP_LOGI(TAG, "\n========== 硬件自检结束 ==========");
    ESP_LOGI(TAG, "通过: %d, 失败: %d, 总计: %d", pass_count, fail_count, pass_count + fail_count);
    if(fail_count == 0) {
        ESP_LOGI(TAG, "结果: 全部硬件正常!");
    } else {
        ESP_LOGI(TAG, "结果: 存在 %d 项异常，请检查硬件连接!", fail_count);
    }
    ESP_LOGI(TAG, "==================================\n");
}

// ==================== 传感器校准 ====================
void DFOC_M0_alignSensor(int pole_pairs, int direction) {
    M0_PP = pole_pairs;
    M0_DIR = direction;
    ESP_LOGI(TAG, "传感器校准: 极对数=%d, 方向=%d", M0_PP, M0_DIR);
    
    // 施加3V电压到q轴，使电机转到固定角度
    M0_setTorque(3, _3PI_2);
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    // 设置零电角度偏移
    S0_zero_electric_angle = 0;
    
    // 停止输出
    M0_setTorque(0, _3PI_2);
    
    ESP_LOGI(TAG, "M0 零电角度：%f", S0_zero_electric_angle);
}

// ==================== 电角度计算 ====================
float S0_electricalAngle(void) {
    float mechanical_angle = M0_observer.getEstimatedAngle();
    return _normalizeAngle((float)(M0_DIR * M0_PP) * mechanical_angle - S0_zero_electric_angle);
}

// ==================== 状态读取 ====================
float DFOC_M0_Angle(void) {
    float raw_angle = M0_DIR * M0_observer.getTotalEstimatedAngle();
    return M0_Angle_Flt(raw_angle);
}

float cal_Iq_Id(float current_a, float current_b, float angle_el) {
    float I_alpha = current_a;
    float I_beta = _1_SQRT3 * current_a + _2_SQRT3 * current_b;

    float ct = cos(angle_el);
    float st = sin(angle_el);
    float I_q = I_beta * ct - I_alpha * st;
    return I_q;
}

float DFOC_M0_Current(void) {
    float I_q_M0_ori = cal_Iq_Id(CS_M0.current_a, CS_M0.current_b, S0_electricalAngle());
    float I_q_M0_flit = M0_Curr_Flt(I_q_M0_ori);
    return I_q_M0_flit;
}

float DFOC_M0_current_a(void) {
    return CS_M0.current_a;
}

float DFOC_M0_current_b(void) {
    return CS_M0.current_b;
}

float DFOC_M0_Velocity(void) {
    float vel_M0_ori = M0_observer.getEstimatedVelocity();
    float vel_M0_flit = M0_Vel_Flt(M0_DIR * vel_M0_ori);
    return vel_M0_flit;
}

// ==================== 运行模式 ====================
void setRunMode(int mode) {
    if(mode >= 0 && mode <= 3) {
        current_mode = (RunMode)mode;
        const char* mode_names[] = {"力矩模式(MODE_TORQUE)", "速度闭环(MODE_VELOCITY)",
                                    "三环模式(MODE_POSITION_VELOCITY)", "力位模式(MODE_POSITION_TORQUE)"};
        ESP_LOGI(TAG, "模式切换为：%s", mode_names[current_mode]);
    } else {
        ESP_LOGI(TAG, "错误：无效的模式值，请使用 0-3 之间的值");
    }
}

int getRunMode(void) {
    return (int)current_mode;
}

// ==================== 串口命令处理 ====================
void serialReceiveUserCommand(void) {
    static char received_chars[256];
    static int received_len = 0;

    while(1) {
        uint8_t c;
        int len = uart_read_bytes(UART_NUM_0, &c, 1, 0);
        if(len <= 0) break;

        if(received_len < 255) {
            received_chars[received_len++] = c;
            received_chars[received_len] = '\0';
        }

        if(c == '\n') {
            char* full_command = received_chars;
            int len = strlen(full_command);
            while(len > 0 && (full_command[len-1] == '\n' || full_command[len-1] == '\r')) {
                full_command[len-1] = '\0';
                len--;
            }

            processSerialCommandText(full_command);

            received_len = 0;
        }
    }
}

void processSerialCommandText(const char *full_command) {
    if(full_command == NULL || full_command[0] == '\0') return;

    if(strcmp(full_command, "help") == 0 || strcmp(full_command, "?") == 0) {
        ESP_LOGI(TAG, "========== 串口命令列表 ==========");
        ESP_LOGI(TAG, "help / ?            - 显示帮助信息");
        ESP_LOGI(TAG, "mode <模式>         - 设置运行模式: torque(0)/velocity(1)/position(2)/ptorque(3)");
        ESP_LOGI(TAG, "mode                - 查询当前运行模式");
        ESP_LOGI(TAG, "pos <数值>          - 设置目标位置 (模式2/3)");
        ESP_LOGI(TAG, "vel <数值>          - 设置目标速度 (模式1)");
        ESP_LOGI(TAG, "cur <数值>          - 设置目标电流 (模式0)");
        ESP_LOGI(TAG, "<数值>              - 直接设置目标值 (根据当前模式)");
        ESP_LOGI(TAG, "pid / pid_get       - 查看当前PID参数");
        ESP_LOGI(TAG, "pid_angle P I D ramp limit  - 设置角度环PID参数");
        ESP_LOGI(TAG, "pid_vel P I D ramp limit    - 设置速度环PID参数");
        ESP_LOGI(TAG, "pid_cur P I D ramp limit    - 设置电流环PID参数");
        ESP_LOGI(TAG, "示例:");
        ESP_LOGI(TAG, "  pid_angle 1 0 0 100000 200");
        ESP_LOGI(TAG, "  pid_vel 0.01 0.01 0 1000 1.0");
        ESP_LOGI(TAG, "  pid_cur 1 100 0 100000 24");
        ESP_LOGI(TAG, "print on / off      - 开启/关闭状态信息打印");
        ESP_LOGI(TAG, "print               - 查询当前打印状态");
        ESP_LOGI(TAG, "stop                - 停止电机");
        ESP_LOGI(TAG, "wifi                - 查询WiFi状态");
        ESP_LOGI(TAG, "wifi on / off       - 开启/关闭WiFi");
        ESP_LOGI(TAG, "ble                 - 查询BLE状态");
        ESP_LOGI(TAG, "ble on / off        - 开启/关闭BLE");
        ESP_LOGI(TAG, "==================================");
    } else if(strncmp(full_command, "print", 5) == 0) {
        char* arg = (char *)(full_command + 5);
        while(*arg == ' ') arg++;
        if(strcmp(arg, "on") == 0 || strcmp(arg, "1") == 0) {
            setPrintEnable(1);
        } else if(strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
            setPrintEnable(0);
        } else if(strcmp(arg, "") == 0) {
            ESP_LOGI(TAG, "当前打印状态: %s", getPrintEnable() ? "开启" : "关闭");
        } else {
            ESP_LOGI(TAG, "未知参数，请使用: print on / print off / print");
        }
    } else if(strncmp(full_command, "mode ", 5) == 0) {
        char* mode_str = (char *)(full_command + 5);
        while(*mode_str == ' ') mode_str++;

        if(strcmp(mode_str, "torque") == 0 || strcmp(mode_str, "0") == 0) {
            current_mode = MODE_TORQUE;
            ESP_LOGI(TAG, "模式切换为：力矩模式(MODE_TORQUE)");
        } else if(strcmp(mode_str, "velocity") == 0 || strcmp(mode_str, "vel") == 0 || strcmp(mode_str, "1") == 0) {
            current_mode = MODE_VELOCITY;
            ESP_LOGI(TAG, "模式切换为：速度闭环(MODE_VELOCITY)");
        } else if(strcmp(mode_str, "position") == 0 || strcmp(mode_str, "pos") == 0 || strcmp(mode_str, "2") == 0) {
            current_mode = MODE_POSITION_VELOCITY;
            ESP_LOGI(TAG, "模式切换为：三环模式(MODE_POSITION_VELOCITY)");
        } else if(strcmp(mode_str, "ptorque") == 0 || strcmp(mode_str, "3") == 0) {
            current_mode = MODE_POSITION_TORQUE;
            ESP_LOGI(TAG, "模式切换为：力位模式(MODE_POSITION_TORQUE)");
        } else {
            ESP_LOGI(TAG, "未知模式，请使用: mode torque/velocity/position/ptorque");
        }
    } else if(strncmp(full_command, "pid_angle ", 10) == 0) {
        float p, i, d, ramp, limit;
        int ret = sscanf(full_command + 10, "%f %f %f %f %f", &p, &i, &d, &ramp, &limit);
        if(ret == 5) {
            DFOC_M0_SET_ANGLE_PID(p, i, d, ramp, limit);
        } else {
            ESP_LOGI(TAG, "参数格式错误，正确格式: pid_angle P I D ramp limit");
            ESP_LOGI(TAG, "例如: pid_angle 1 0 0 100000 200");
        }
    } else if(strncmp(full_command, "pid_vel ", 8) == 0) {
        float p, i, d, ramp, limit;
        int ret = sscanf(full_command + 8, "%f %f %f %f %f", &p, &i, &d, &ramp, &limit);
        if(ret == 5) {
            DFOC_M0_SET_VEL_PID(p, i, d, ramp, limit);
        } else {
            ESP_LOGI(TAG, "参数格式错误，正确格式: pid_vel P I D ramp limit");
            ESP_LOGI(TAG, "例如: pid_vel 0.01 0.01 0 1000 1.0");
        }
    } else if(strncmp(full_command, "pid_cur ", 8) == 0) {
        float p, i, d, ramp, limit;
        int ret = sscanf(full_command + 8, "%f %f %f %f %f", &p, &i, &d, &ramp, &limit);
        if(ret == 5) {
            DFOC_M0_SET_CURRENT_PID(p, i, d, ramp, limit);
        } else {
            ESP_LOGI(TAG, "参数格式错误，正确格式: pid_cur P I D ramp limit");
            ESP_LOGI(TAG, "例如: pid_cur 1 100 0 100000 24");
        }
    } else if(strcmp(full_command, "pid_get") == 0 || strcmp(full_command, "pid") == 0) {
        ESP_LOGI(TAG, "========== 当前PID参数 ==========");
        ESP_LOGI(TAG, "角度环: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f",
                 angle_loop_M0.P, angle_loop_M0.I, angle_loop_M0.D,
                 angle_loop_M0.output_ramp, angle_loop_M0.limit);
        ESP_LOGI(TAG, "速度环: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f",
                 vel_loop_M0.P, vel_loop_M0.I, vel_loop_M0.D,
                 vel_loop_M0.output_ramp, vel_loop_M0.limit);
        ESP_LOGI(TAG, "电流环: P=%.4f, I=%.4f, D=%.4f, ramp=%.1f, limit=%.1f",
                 current_loop_M0.P, current_loop_M0.I, current_loop_M0.D,
                 current_loop_M0.output_ramp, current_loop_M0.limit);
        ESP_LOGI(TAG, "=================================");
    } else if(strncmp(full_command, "pos ", 4) == 0) {
        float target_position = strtof(full_command + 4, NULL);
        M0_target = target_position;
        if(motor_stopped) { motor_stopped = 0; DFOC_enable(); }
        ESP_LOGI(TAG, "目标位置设置为: %.2f", target_position);
    } else if(strncmp(full_command, "vel ", 4) == 0) {
        float target_speed = strtof(full_command + 4, NULL);
        M0_target = target_speed;
        if(motor_stopped) { motor_stopped = 0; DFOC_enable(); }
        ESP_LOGI(TAG, "目标速度设置为: %.2f", target_speed);
    } else if(strncmp(full_command, "cur ", 4) == 0) {
        float target_current = strtof(full_command + 4, NULL);
        M0_target = target_current;
        if(motor_stopped) { motor_stopped = 0; DFOC_enable(); }
        ESP_LOGI(TAG, "目标电流设置为: %.2f", target_current);
    } else if(strcmp(full_command, "stop") == 0) {
        M0_target = 0;
        motor_stopped = 1;
        angle_loop_M0.reset();
        vel_loop_M0.reset();
        current_loop_M0.reset();
        DFOC_M0_setTorque(0);
        DFOC_disable();
        ESP_LOGI(TAG, "电机已停止");
    } else if(strcmp(full_command, "mode") == 0) {
        const char* mode_names[] = {"力矩模式(MODE_TORQUE)", "速度闭环(MODE_VELOCITY)",
                                    "三环模式(MODE_POSITION_VELOCITY)", "力位模式(MODE_POSITION_TORQUE)"};
        ESP_LOGI(TAG, "当前模式: %s", mode_names[current_mode]);
    } else if(strcmp(full_command, "wifi") == 0) {
        ESP_LOGI(TAG, "WiFi状态: %s", wifi_is_running() ? "运行中" : "已停止");
    } else if(strcmp(full_command, "wifi on") == 0) {
        wifi_control_start();
    } else if(strcmp(full_command, "wifi off") == 0) {
        wifi_control_stop();
    } else if(strcmp(full_command, "ble") == 0) {
        ESP_LOGI(TAG, "BLE状态: %s", ble_is_running() ? "运行中" : "已停止");
    } else if(strcmp(full_command, "ble on") == 0) {
        ble_control_start();
    } else if(strcmp(full_command, "ble off") == 0) {
        ble_control_stop();
    } else {
        char* endptr;
        float value = strtof(full_command, &endptr);
        if(endptr != full_command) {
            M0_target = value;
            if(motor_stopped) { motor_stopped = 0; DFOC_enable(); }
            ESP_LOGI(TAG, "目标值设置为: %.2f (当前模式: %d)", value, current_mode);
        }
    }
}

void processSerialCommand(void) {
    serialReceiveUserCommand();

    if(!motor_stopped) {
        switch(current_mode) {
            case MODE_TORQUE:
                DFOC_M0_setTorque(M0_target);
                break;
            case MODE_VELOCITY:
                DFOC_M0_setVelocity(M0_target);
                break;
            case MODE_POSITION_VELOCITY:
                DFOC_M0_set_Velocity_Angle(M0_target);
                break;
            case MODE_POSITION_TORQUE:
                DFOC_M0_set_Force_Angle(M0_target);
                break;
        }
    }
}

float serial_motor_target(void) {
    return M0_target;
}

// ==================== 运动控制 ====================
void DFOC_M0_setTorque(float Target) {
    float current = DFOC_M0_Current();
    float voltage = current_loop_M0(Target - current);
    voltage = _constrain(voltage, -voltage_power_supply, voltage_power_supply);

    float Uq = voltage;
    float Ud = 0;
    float angle_el = S0_electricalAngle();

    M0_setTorque(Uq, angle_el);
    M0_observer.setVoltageAndAngle(Uq, Ud, angle_el);
}

void DFOC_M0_set_Velocity_Angle(float Target) {
    DFOC_M0_setTorque(DFOC_M0_VEL_PID(DFOC_M0_ANGLE_PID((Target - DFOC_M0_Angle()) * 180.0f / (float)M_PI) - DFOC_M0_Velocity()));
}

void DFOC_M0_setVelocity(float Target) {
    DFOC_M0_setTorque(DFOC_M0_VEL_PID((Target - DFOC_M0_Velocity()) * 180.0f / (float)M_PI));
}

void DFOC_M0_set_Force_Angle(float Target) {
    DFOC_M0_setTorque(DFOC_M0_ANGLE_PID((Target - DFOC_M0_Angle()) * 180.0f / (float)M_PI));
}

// ==================== FOC主循环 ====================
void runFOC(void) {
    CS_M0.getPhaseCurrents();
    M0_observer.update();
}