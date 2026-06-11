#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

#include "esp_timer.h"

class LowPassFilter
{
public:
    LowPassFilter(float Tf);
    ~LowPassFilter() = default;

    float operator() (float x);
    float Tf; 

protected:
    int64_t timestamp_prev;  
    float y_prev; 
};

#endif