#include "hardware_config.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include <inttypes.h>

static const char *TAG = "HW_CONFIG";

// ==================== 默认配置获取函数 ====================
gpio_config_t_foc hw_get_default_gpio_config(void) {
    gpio_config_t_foc config = DEFAULT_GPIO_CONFIG;
    return config;
}

pwm_config_t_foc hw_get_default_pwm_config(void) {
    pwm_config_t_foc config = DEFAULT_PWM_CONFIG;
    return config;
}

adc_config_t_foc hw_get_default_adc_config_m0(void) {
    adc_config_t_foc config = DEFAULT_ADC_CONFIG_M0;
    return config;
}

uart_config_t_foc hw_get_default_uart_config(void) {
    uart_config_t_foc config = DEFAULT_UART_CONFIG;
    return config;
}

// ==================== GPIO 初始化 ====================
esp_err_t hw_gpio_init(const gpio_config_t_foc *config) {
    if (config == NULL) {
        ESP_LOGE(TAG, "GPIO配置为空");
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << config->pwm_a_pin) | 
                           (1ULL << config->pwm_b_pin) | 
                           (1ULL << config->pwm_c_pin) |
                           (1ULL << config->enable0_pin) | 
                           (1ULL << config->enable_pin);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;

    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "GPIO初始化完成: PWM_A=%d, PWM_B=%d, PWM_C=%d, EN=%d, EN0=%d",
             config->pwm_a_pin, config->pwm_b_pin, config->pwm_c_pin,
             config->enable_pin, config->enable0_pin);
    return ESP_OK;
}

// ==================== PWM 初始化 ====================
esp_err_t hw_pwm_init(const pwm_config_t_foc *config, const int *pwm_pins) {
    if (config == NULL || pwm_pins == NULL) {
        ESP_LOGE(TAG, "PWM配置或引脚数组为空");
        return ESP_ERR_INVALID_ARG;
    }

    // 配置LEDC定时器
    ledc_timer_config_t ledc_timer = {
        .speed_mode = config->speed_mode,
        .duty_resolution = (ledc_timer_bit_t)config->resolution,
        .timer_num = config->timer_num,
        .freq_hz = config->frequency,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };

    esp_err_t ret = ledc_timer_config(&ledc_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC定时器配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 配置LEDC通道 (4个通道: A相、B相、C相、LED/使能)
    for (int i = 0; i < 4; i++) {
        ledc_channel_config_t ledc_ch = {
            .gpio_num = pwm_pins[i],
            .speed_mode = config->speed_mode,
            .channel = (ledc_channel_t)i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = config->timer_num,
            .duty = 0,
            .hpoint = 0,
            .flags = 0,
        };

        ret = ledc_channel_config(&ledc_ch);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "LEDC通道%d配置失败: %s", i, esp_err_to_name(ret));
            return ret;
        }
    }

    ESP_LOGI(TAG, "PWM初始化完成: 频率=%" PRIu32 "Hz, 分辨率=%d位", config->frequency, config->resolution);
    return ESP_OK;
}

// ==================== ADC 初始化 ====================
esp_err_t hw_adc_init(const adc_config_t_foc *config, adc_oneshot_unit_handle_t *handle) {
    if (config == NULL || handle == NULL) {
        ESP_LOGE(TAG, "ADC配置或句柄为空");
        return ESP_ERR_INVALID_ARG;
    }

    // 初始化ADC单元
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = config->unit,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    esp_err_t ret = adc_oneshot_new_unit(&init_config, handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC单元初始化失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 配置ADC通道
    adc_oneshot_chan_cfg_t chan_config = {
        .atten = config->atten,
        .bitwidth = config->bitwidth,
    };

    // 根据引脚映射到ADC通道
    // GPIO35 -> ADC1_CHANNEL_7
    // GPIO34 -> ADC1_CHANNEL_6
    // GPIO39 -> ADC1_CHANNEL_3
    // GPIO36 -> ADC1_CHANNEL_0

    adc_channel_t ch_a = ADC_CHANNEL_0;
    adc_channel_t ch_b = ADC_CHANNEL_0;
    bool ch_a_valid = false;
    bool ch_b_valid = false;

    if (config->pin_a == 35) {
        ch_a = ADC_CHANNEL_7;
        ch_a_valid = true;
    } else if (config->pin_a == 39) {
        ch_a = ADC_CHANNEL_3;
        ch_a_valid = true;
    }

    if (config->pin_b == 34) {
        ch_b = ADC_CHANNEL_6;
        ch_b_valid = true;
    } else if (config->pin_b == 36) {
        ch_b = ADC_CHANNEL_0;
        ch_b_valid = true;
    }

    if (ch_a_valid) {
        ret = adc_oneshot_config_channel(*handle, ch_a, &chan_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ADC通道配置失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    if (ch_b_valid) {
        ret = adc_oneshot_config_channel(*handle, ch_b, &chan_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ADC通道配置失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    ESP_LOGI(TAG, "ADC初始化完成: PinA=%d, PinB=%d", config->pin_a, config->pin_b);
    return ESP_OK;
}

// ==================== UART 初始化 ====================
esp_err_t hw_uart_init(const uart_config_t_foc *config) {
    if (config == NULL) {
        ESP_LOGE(TAG, "UART配置为空");
        return ESP_ERR_INVALID_ARG;
    }

    // 配置UART参数
    uart_config_t uart_conf = {
        .baud_rate = config->baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t ret = uart_param_config(config->port, &uart_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART参数配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 设置TX/RX引脚
    // 使用用户配置的引脚; 如果引脚号 < 0,使用默认引脚(UART_PIN_NO_CHANGE)
    int tx_pin = (config->tx_pin >= 0) ? config->tx_pin : UART_PIN_NO_CHANGE;
    int rx_pin = (config->rx_pin >= 0) ? config->rx_pin : UART_PIN_NO_CHANGE;
    
    ret = uart_set_pin(config->port, tx_pin, rx_pin, 
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART引脚设置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 安装UART驱动
    ret = uart_driver_install(config->port, 
                              config->rx_buf_size, 
                              config->tx_buf_size, 
                              0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART驱动安装失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "UART初始化完成: 波特率=%d, 端口=%d, TX=%d, RX=%d", 
             config->baud_rate, config->port, config->tx_pin, config->rx_pin);
    return ESP_OK;
}

// ==================== 控制函数 ====================
void hw_set_enable(int enable_pin, int enable0_pin, int state) {
    gpio_set_level((gpio_num_t)enable_pin, state);
    gpio_set_level((gpio_num_t)enable0_pin, state);
}

void hw_set_pwm_duty(ledc_channel_t channel, uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

float hw_read_adc_voltage(adc_oneshot_unit_handle_t handle, adc_channel_t channel) {
    int adc_raw = 0;
    adc_oneshot_read(handle, channel, &adc_raw);
    return adc_raw * (3.3f / 4095.0f);
}