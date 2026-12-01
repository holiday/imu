#ifndef AUTO_HOVER_TEST_H
#define AUTO_HOVER_TEST_H

#include <Arduino.h>
#include "FlightController.h"
#include "RCReceiver.h"

enum AutoTestState {
    AUTO_SAFETY_DELAY,
    AUTO_IDLE_5S,
    AUTO_RAMP_TO_50,
    AUTO_HOVER_20S,
    AUTO_COMPLETE_DISARMED
};

class AutoHoverTest {
public:
    AutoHoverTest(FlightController& flight, RCReceiver& rc);

    void begin(float initialTrimPitch = 0.0f, float initialTrimRoll = 0.0f);
    void update(double dt, float currentPitch, float currentRoll, float currentYaw, uint32_t& flightTimer);

    float getTrimPitch() const { return _trimPitch; }
    float getTrimRoll()  const { return _trimRoll; }

private:
    FlightController& _flight;
    RCReceiver& _rc;

    AutoTestState _state;
    uint32_t _stateStartMs;
    float _throttle;
    float _trimPitch;
    float _trimRoll;
    uint8_t _btn1Debounce;
};

#endif
