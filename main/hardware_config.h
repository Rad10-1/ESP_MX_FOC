#ifndef HARDWARE_CONFIG_H
#define HARDWARE_CONFIG_H

#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==================== GPIO 配置结构体 ====================
typedef struct {
    int pwm_a_pin;          // A相PWM引脚
    int pwm_b_pin;          // B相PWM引脚
    int pwm_c_pin;          // C相PWM引脚
    int enable_pin;         // 主使能引脚
    int enable0_pin;        // 辅助使能引脚
} gpio_config_t_foc;

// ==================== PWM 配置结构体 ====================
typedef struct {
    uint32_t frequency;     // PWM频率 (Hz)
    int resolution;         // PWM分辨率 (位)
    ledc_timer_t timer_num; // 定时器编号
    ledc_mode_t speed_mode; // 速度模式
} pwm_config_t_foc;

// ==================== ADC 配置结构体 ====================
typedef struct {
    int pin_a;              // A相电流检测引脚
    int pin_b;              // B相电流检测引脚
    int pin_c;              // C相电流检测引脚 (可选)
    adc_unit_t unit;        // ADC单元
    adc_atten_t atten;      // 衰减
    adc_bitwidth_t bitwidth;// 位宽
} adc_config_t_foc;

// ==================== UART 配置结构体 ====================
typedef struct {
    int baud_rate;          // 波特率
    uart_port_t port;       // UART端口
    int tx_pin;             // TX引脚
    int rx_pin;             // RX引脚
    int rx_buf_size;        // 接收缓冲区大小
    int tx_buf_size;        // 发送缓冲区大小
} uart_config_t_foc;

// ==================== 默认配置 ====================
// 默认GPIO配置
#define DEFAULT_GPIO_CONFIG { \
    .pwm_a_pin = 32, \
    .pwm_b_pin = 33, \
    .pwm_c_pin = 25, \
    .enable_pin = 22, \
    .enable0_pin = 26 \
}

// 默认PWM配置
#define DEFAULT_PWM_CONFIG { \
    .frequency = 30000U, \
    .resolution = 8, \
    .timer_num = LEDC_TIMER_0, \
    .speed_mode = LEDC_LOW_SPEED_MODE \
}

// 默认ADC配置 (电机0)
#define DEFAULT_ADC_CONFIG_M0 { \
    .pin_a = 35, \
    .pin_b = 34, \
    .pin_c = -1, \
    .unit = ADC_UNIT_1, \
    .atten = ADC_ATTEN_DB_12, \
    .bitwidth = ADC_BITWIDTH_12 \
}

// 默认UART配置 (使用默认引脚: TX=GPIO1, RX=GPIO3)
#define DEFAULT_UART_CONFIG { \
    .baud_rate = 115200, \
    .port = UART_NUM_0, \
    .tx_pin = 1, \
    .rx_pin = 3, \
    .rx_buf_size = 1024, \
    .tx_buf_size = 512 \
}

// ==================== 初始化函数 ====================
/**
 * @brief 初始化GPIO
 * @param config GPIO配置结构体
 * @return ESP_OK成功, 其他失败
 */
esp_err_t hw_gpio_init(const gpio_config_t_foc *config);

/**
 * @brief 初始化PWM
 * @param config PWM配置结构体
 * @param pwm_pins PWM引脚数组 [pwm_a, pwm_b, pwm_c, enable]
 * @return ESP_OK成功, 其他失败
 */
esp_err_t hw_pwm_init(const pwm_config_t_foc *config, const int *pwm_pins);

/**
 * @brief 初始化ADC
 * @param config ADC配置结构体
 * @param handle 返回的ADC句柄
 * @return ESP_OK成功, 其他失败
 */
esp_err_t hw_adc_init(const adc_config_t_foc *config, adc_oneshot_unit_handle_t *handle);

/**
 * @brief 初始化UART
 * @param config UART配置结构体
 * @return ESP_OK成功, 其他失败
 */
esp_err_t hw_uart_init(const uart_config_t_foc *config);

// ==================== 控制函数 ====================
/**
 * @brief 设置使能状态
 * @param enable_pin 主使能引脚
 * @param enable0_pin 辅助使能引脚
 * @param state 0:禁用, 1:使能
 */
void hw_set_enable(int enable_pin, int enable0_pin, int state);

/**
 * @brief 设置PWM占空比
 * @param channel LEDC通道
 * @param duty 占空比 (0-255 for 8-bit)
 */
void hw_set_pwm_duty(ledc_channel_t channel, uint32_t duty);

/**
 * @brief 读取ADC电压
 * @param handle ADC句柄
 * @param channel ADC通道
 * @return 电压值 (V)
 */
float hw_read_adc_voltage(adc_oneshot_unit_handle_t handle, adc_channel_t channel);

// ==================== 获取默认配置 ====================
gpio_config_t_foc hw_get_default_gpio_config(void);
pwm_config_t_foc hw_get_default_pwm_config(void);
adc_config_t_foc hw_get_default_adc_config_m0(void);
uart_config_t_foc hw_get_default_uart_config(void);

#ifdef __cplusplus
}
#endif

#endif // HARDWARE_CONFIG_H