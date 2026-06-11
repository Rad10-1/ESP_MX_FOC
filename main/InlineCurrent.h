#ifndef IN_LINE_CURRENT_H
#define IN_LINE_CURRENT_H

#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hardware_config.h"

class CurrSense
{
public:
    CurrSense(int mot_num);
    
    // 使用配置结构体初始化（传入 nullptr 则使用默认配置）
    void init(const adc_config_t_foc *config = nullptr);
    
    float readADCVoltageInline(const int pin);
    void configureADCInline(const int pinA, const int pinB, const int pinC);
    void calibrateOffsets();
    void getPhaseCurrents();
    
    // 公开成员变量
    float current_a, current_b, current_c;
    int pinA;
    int pinB;
    int pinC;
    float offset_ia;
    float offset_ib;
    float offset_ic;
    float _shunt_resistor;
    float amp_gain;
    float volts_to_amps_ratio;
    float gain_a;
    float gain_b;
    float gain_c;
    
private:
    int _mot_num;
    adc_unit_t adc_unit;
    adc_oneshot_unit_handle_t adc_handle;
};

#endif