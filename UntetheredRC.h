#ifndef UNTETHERED_RC_H
#define UNTETHERED_RC_H

#include <Arduino.h>
#include "RCReceiver.h"
#include "FlightController.h"

enum UntetheredState {
    RC_DISARMED_READY,
    RC_ARM_COUNTDOWN,
    RC_IDLE_SPOOL,
    RC_RAMP_TO_HOVER,
    RC_ACTIVE_FLIGHT
};

class UntetheredRC {
public:
    UntetheredRC(RCReceiver& rc, FlightController& flight);

    void update(double dt, float currentYaw, float baseTrimPitch, float baseTrimRoll, uint32_t& flightTimer);
    void disarmAndReset(float baseTrimPitch = 0.0f, float baseTrimRoll = 0.0f);

    UntetheredState getState() const { return _state; }
    float getThrottle() const { return _throttle; }

private:
    RCReceiver& _rc;
    FlightController& _flight;

    UntetheredState _state;
    uint32_t _stateTimer;
    float _throttle;
    float _smoothPitch;
    float _smoothRoll;

    bool _lastBtn1;
    uint8_t _btn1StableCount;
};

#endif
