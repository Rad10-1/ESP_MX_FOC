#include "MXLEMMINGObserver.h"

#define _PI 3.14159265359f
#define _PI_2 1.57079632679f
#define _PI_3 1.0471975512f
#define _3PI_2 4.71238898038f
#define _2PI 6.28318530718f
#define _SQRT3 1.73205080757f
#define _SQRT3_2 0.86602540378f
#define _1_SQRT3 0.57735026919f
#define _2_SQRT3 1.15470053838f

MXLEMMINGObserver::MXLEMMINGObserver(int pole_pairs, float phase_resistance, float phase_inductance, float kv_rating, CurrSense* current_sense) {
    setMotorParameters(pole_pairs, phase_resistance, phase_inductance, kv_rating);
    _current_sense = current_sense;
    
    _flux_alpha = 0;
    _flux_beta = 0;
    _i_alpha_prev = 0;
    _i_beta_prev = 0;
    _electrical_angle = 0;
    _electrical_angle_prev = 0;
    _angle_track = 0;
    _angle_prev_ts = esp_timer_get_time();
    _full_rotations = 0;
    _estimated_angle = 0;
    _estimated_velocity = 0;
    
    _velocity_filter_alpha = 0.05f;
    _filtered_velocity = 0;
}

void MXLEMMINGObserver::setMotorParameters(int pole_pairs, float phase_resistance, float phase_inductance, float kv_rating) {
    _pole_pairs = pole_pairs;
    _phase_resistance = phase_resistance;
    _phase_inductance = phase_inductance;
    _kv_rating = kv_rating;
    
    _flux_linkage = 60.0f / (_SQRT3 * _PI * _kv_rating * _pole_pairs * 2.0f);
}

void MXLEMMINGObserver::setCurrentSensor(CurrSense* current_sense) {
    _current_sense = current_sense;
}

void MXLEMMINGObserver::setVoltageAndAngle(float Uq, float Ud, float angle_el) {
    _Uq = Uq;
    _Ud = Ud;
    _angle_el = angle_el;
}

void MXLEMMINGObserver::update() {
    if(sensor_cnt++ < sensor_downsample) return;
    sensor_cnt = 0;
    
    if(!_current_sense) return;
    
    _current_sense->getPhaseCurrents();
    float current_a = _current_sense->current_a;
    float current_b = _current_sense->current_b;
    
    float Ialpha = current_a;
    float Ibeta = (current_a + 2.0f * current_b) / _SQRT3;
    
    float Ualpha = -_Uq * sin(_angle_el) + _Ud * cos(_angle_el);
    float Ubeta = _Uq * cos(_angle_el) + _Ud * sin(_angle_el);
    
    int64_t now_us = esp_timer_get_time();
    float dt = (now_us - _angle_prev_ts) * 1e-6f;
    if(dt <= 0 || dt > 0.5f) dt = 1e-3f;
    
    float resistive_term_a = _phase_resistance * Ialpha;
    float resistive_term_b = _phase_resistance * Ibeta;
    float inductive_term_a = _phase_inductance * (Ialpha - _i_alpha_prev);
    float inductive_term_b = _phase_inductance * (Ibeta - _i_beta_prev);
    
    float flux_alpha_new = _flux_alpha + (Ualpha - resistive_term_a - inductive_term_a) * dt;
    float flux_beta_new = _flux_beta + (Ubeta - resistive_term_b - inductive_term_b) * dt;
    
    _flux_alpha = fmaxf(fminf(flux_alpha_new, _flux_linkage), -_flux_linkage);
    _flux_beta = fmaxf(fminf(flux_beta_new, _flux_linkage), -_flux_linkage);
    
    _electrical_angle = _normalizeAngle(atan2(_flux_beta, _flux_alpha));
    
    float d_electrical_angle = _electrical_angle - _electrical_angle_prev;
    if(fabs(d_electrical_angle) > _2PI * 0.8) {
        if(d_electrical_angle > 0) {
            d_electrical_angle -= _2PI;
        } else {
            d_electrical_angle += _2PI;
        }
    }
    _angle_track += d_electrical_angle;
    
    float full_rotation = _2PI * _pole_pairs;
    if(fabs(_angle_track) > full_rotation) {
        if(_angle_track > 0) {
            _full_rotations += 1;
            _angle_track -= full_rotation;
        } else {
            _full_rotations -= 1;
            _angle_track += full_rotation;
        }
    }
    
    _estimated_angle = _angle_track / _pole_pairs;
    
    float electrical_velocity = d_electrical_angle / dt;
    float raw_velocity = electrical_velocity / _pole_pairs;
    
    _filtered_velocity = _velocity_filter_alpha * raw_velocity + (1 - _velocity_filter_alpha) * _filtered_velocity;
    _estimated_velocity = _filtered_velocity;
    
    _i_alpha_prev = Ialpha;
    _i_beta_prev = Ibeta;
    _angle_prev_ts = now_us;
    _electrical_angle_prev = _electrical_angle;
}

float MXLEMMINGObserver::getEstimatedAngle() {
    return _estimated_angle;
}

float MXLEMMINGObserver::getTotalEstimatedAngle() {
    return (2 * M_PI * _full_rotations + _angle_track) / _pole_pairs;
}

float MXLEMMINGObserver::getEstimatedVelocity() {
    return _estimated_velocity;
}

float MXLEMMINGObserver::_normalizeAngle(float angle) {
    float a = fmod(angle, _2PI);
    return a >= 0 ? a : (a + _2PI);
}