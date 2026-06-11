#include "InlineCurrent.h"
#include "esp_log.h"

#define _ADC_VOLTAGE 3.3f
#define _ADC_RESOLUTION 4095.0f
#define _ADC_CONV (_ADC_VOLTAGE / _ADC_RESOLUTION)

#define NOT_SET -12345.0
#define _isset(a) ((a) != (NOT_SET))

static const char *TAG = "CurrSense";

CurrSense::CurrSense(int mot_num) {
    _mot_num = mot_num;
    
    if (mot_num == 0) {
        pinA = 35;
        pinB = 34;
        pinC = NOT_SET;
        _shunt_resistor = 0.01f;
        amp_gain = 50;
        volts_to_amps_ratio = 1.0f / _shunt_resistor / amp_gain;
        gain_a = volts_to_amps_ratio * -1;
        gain_b = volts_to_amps_ratio * -1;
        gain_c = volts_to_amps_ratio;
        adc_unit = ADC_UNIT_1;
    } else if (mot_num == 1) {
        pinA = 39;
        pinB = 36;
        pinC = NOT_SET;
        _shunt_resistor = 0.01f;
        amp_gain = 50;
        volts_to_amps_ratio = 1.0f / _shunt_resistor / amp_gain;
        gain_a = volts_to_amps_ratio * -1;
        gain_b = volts_to_amps_ratio * -1;
        gain_c = volts_to_amps_ratio;
        adc_unit = ADC_UNIT_1;
    }
    
    current_a = 0;
    current_b = 0;
    current_c = 0;
    offset_ia = 0;
    offset_ib = 0;
    offset_ic = 0;
}

float CurrSense::readADCVoltageInline(const int pin) {
    int adc_raw = 0;
    
    if (pin == 35) {
        adc_oneshot_read(adc_handle, ADC_CHANNEL_7, &adc_raw);
    } else if (pin == 34) {
        adc_oneshot_read(adc_handle, ADC_CHANNEL_6, &adc_raw);
    } else if (pin == 39) {
        adc_oneshot_read(adc_handle, ADC_CHANNEL_3, &adc_raw);
    } else if (pin == 36) {
        adc_oneshot_read(adc_handle, ADC_CHANNEL_0, &adc_raw);
    }
    
    return adc_raw * _ADC_CONV;
}

void CurrSense::configureADCInline(const int pinA, const int pinB, const int pinC) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = adc_unit,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&init_config, &adc_handle);
    
    adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    
    if (pinA == 35) {
        adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_7, &config);
    } else if (pinA == 39) {
        adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_3, &config);
    }
    
    if (pinB == 34) {
        adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_6, &config);
    } else if (pinB == 36) {
        adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_0, &config);
    }
    
    if (_isset(pinC)) {
        if (pinC == 37) {
            adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_4, &config);
        } else if (pinC == 38) {
            adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_5, &config);
        }
    }
    
    ESP_LOGI(TAG, "ADC配置完成: PinA=%d, PinB=%d", pinA, pinB);
}

void CurrSense::calibrateOffsets() {
    const int calibration_rounds = 1000;
    
    offset_ia = 0;
    offset_ib = 0;
    offset_ic = 0;
    
    ESP_LOGI(TAG, "开始电流偏置校准...");
    
    for (int i = 0; i < calibration_rounds; i++) {
        offset_ia += readADCVoltageInline(pinA);
        offset_ib += readADCVoltageInline(pinB);
        if (_isset(pinC)) {
            offset_ic += readADCVoltageInline(pinC);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    offset_ia /= calibration_rounds;
    offset_ib /= calibration_rounds;
    if (_isset(pinC)) {
        offset_ic /= calibration_rounds;
    }
    
    ESP_LOGI(TAG, "校准完成: Offset_A=%.3fV, Offset_B=%.3fV", offset_ia, offset_ib);
}

void CurrSense::init(const adc_config_t_foc *config) {
    if (config != nullptr) {
        pinA = config->pin_a;
        pinB = config->pin_b;
        pinC = config->pin_c;
        adc_unit = config->unit;
    }
    
    configureADCInline(pinA, pinB, pinC);
    calibrateOffsets();
}

void CurrSense::getPhaseCurrents() {
    current_a = (readADCVoltageInline(pinA) - offset_ia) * gain_a;
    current_b = (readADCVoltageInline(pinB) - offset_ib) * gain_b;
    current_c = (!_isset(pinC)) ? 0 : (readADCVoltageInline(pinC) - offset_ic) * gain_c;
}