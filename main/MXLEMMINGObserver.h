#ifndef MXLEMMING_OBSERVER_H
#define MXLEMMING_OBSERVER_H

#include "esp_timer.h"
#include "math.h"
#include "InlineCurrent.h"

class MXLEMMINGObserver {
public:
    MXLEMMINGObserver(int pole_pairs, float phase_resistance, float phase_inductance, float kv_rating, CurrSense* current_sense = nullptr);
    
    void update();
    
    void setVoltageAndAngle(float Uq, float Ud, float angle_el);
    
    void setCurrentSensor(CurrSense* current_sense);
    
    float getEstimatedAngle();
    
    float getEstimatedVelocity();
    
    float getTotalEstimatedAngle();
    
    void setMotorParameters(int pole_pairs, float phase_resistance, float phase_inductance, float kv_rating);
    
private:
    int _pole_pairs;
    float _phase_resistance;
    float _phase_inductance;
    float _kv_rating;
    float _flux_linkage;
    CurrSense* _current_sense;
    
    float _Uq;
    float _Ud;
    float _angle_el;
    
    unsigned int sensor_downsample = 0;
    unsigned int sensor_cnt = 0;
    
    float _flux_alpha;
    float _flux_beta;
    float _i_alpha_prev;
    float _i_beta_prev;
    float _electrical_angle;
    float _electrical_angle_prev;
    float _angle_track;
    int64_t _angle_prev_ts;
    int _full_rotations;
    float _estimated_angle;
    float _estimated_velocity;
    
    float _velocity_filter_alpha;
    float _filtered_velocity;
    
    float _normalizeAngle(float angle);
};

#endif