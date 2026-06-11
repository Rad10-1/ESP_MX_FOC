#ifndef OneButton_h
#define OneButton_h

#include "driver/gpio.h"
#include "esp_timer.h"

extern "C" {
typedef void (*callbackFunction)(void);
typedef void (*parameterizedCallbackFunction)(void *);
}

class OneButton
{
public:
    OneButton();
    OneButton(const int pin, const bool activeLow = true, const bool pullupActive = true);
    
    void setDebounceTicks(const int ticks);
    void setClickTicks(const int ticks);
    void setPressTicks(const int ticks);
    
    void attachClick(callbackFunction newFunction);
    void attachClick(parameterizedCallbackFunction newFunction, void *parameter);
    
    void attachDoubleClick(callbackFunction newFunction);
    void attachDoubleClick(parameterizedCallbackFunction newFunction, void *parameter);
    
    void attachMultiClick(callbackFunction newFunction);
    void attachMultiClick(parameterizedCallbackFunction newFunction, void *parameter);
    
    void attachLongPressStart(callbackFunction newFunction);
    void attachLongPressStart(parameterizedCallbackFunction newFunction, void *parameter);
    
    void attachLongPressStop(callbackFunction newFunction);
    void attachLongPressStop(parameterizedCallbackFunction newFunction, void *parameter);
    
    void attachDuringLongPress(callbackFunction newFunction);
    void attachDuringLongPress(parameterizedCallbackFunction newFunction, void *parameter);
    
    void tick(void);
    void tick(bool level);
    void reset(void);
    int getNumberClicks(void);
    
    bool isIdle() const { return _state == OCS_INIT; }
    bool isLongPressed() const { return _state == OCS_PRESS; };
    
private:
    int _pin;
    unsigned int _debounceTicks = 50;
    unsigned int _clickTicks = 400;
    unsigned int _pressTicks = 800;
    
    int _buttonPressed;
    
    callbackFunction _clickFunc = NULL;
    parameterizedCallbackFunction _paramClickFunc = NULL;
    void *_clickFuncParam = NULL;
    
    callbackFunction _doubleClickFunc = NULL;
    parameterizedCallbackFunction _paramDoubleClickFunc = NULL;
    void *_doubleClickFuncParam = NULL;
    
    callbackFunction _multiClickFunc = NULL;
    parameterizedCallbackFunction _paramMultiClickFunc = NULL;
    void *_multiClickFuncParam = NULL;
    
    callbackFunction _longPressStartFunc = NULL;
    parameterizedCallbackFunction _paramLongPressStartFunc = NULL;
    void *_longPressStartFuncParam = NULL;
    
    callbackFunction _longPressStopFunc = NULL;
    parameterizedCallbackFunction _paramLongPressStopFunc = NULL;
    void *_longPressStopFuncParam;
    
    callbackFunction _duringLongPressFunc = NULL;
    parameterizedCallbackFunction _paramDuringLongPressFunc = NULL;
    void *_duringLongPressFuncParam = NULL;
    
    enum stateMachine_t : int {
        OCS_INIT = 0,
        OCS_DOWN = 1,
        OCS_UP = 2,
        OCS_COUNT = 3,
        OCS_PRESS = 6,
        OCS_PRESSEND = 7,
        UNKNOWN = 99
    };
    
    void _newState(stateMachine_t nextState);
    
    stateMachine_t _state = OCS_INIT;
    stateMachine_t _lastState = OCS_INIT;
    
    int64_t _startTime;
    int _nClicks;
    int _maxClicks = 1;
};

#endif