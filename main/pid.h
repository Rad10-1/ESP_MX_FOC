#ifndef PID_H
#define PID_H

#include "esp_timer.h"
#include "esp_err.h"

class PIDController
{
public:
    PIDController(float P, float I, float D, float ramp, float limit);
    ~PIDController() = default;

    float operator() (float error);

    float P; 
    float I; 
    float D; 
    float output_ramp; 
    float limit; 
    
    void reset(void);
protected:
    float error_prev; 
    float output_prev;  
    float integral_prev; 
    int64_t timestamp_prev; 
};

#endif