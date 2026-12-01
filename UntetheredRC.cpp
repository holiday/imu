#include "UntetheredRC.h"

UntetheredRC::UntetheredRC(RCReceiver& rc, FlightController& flight)
    : _rc(rc),
      _flight(flight),
      _state(RC_DISARMED_READY),
      _stateTimer(0),
      _throttle(0.0f),
      _smoothPitch(0.0f),
      _smoothRoll(0.0f),
      _lastBtn1(false),
      _btn1StableCount(0) {}

void UntetheredRC::disarmAndReset(float baseTrimPitch, float baseTrimRoll) {
    _flight.disarm();
    _throttle    = 0.0f;
    _smoothPitch = 0.0f;
    _smoothRoll  = 0.0f;
    _flight.setThrottle(0.0f);
    _flight.setPitchRollTargets(baseTrimPitch, baseTrimRoll);
    _state = RC_DISARMED_READY;
}

void UntetheredRC::update(double dt, float currentYaw, float baseTrimPitch, float baseTrimRoll, uint32_t& flightTimer) {
    // 1. Debounce Button 1 (Pin 32 -> LOW when pressed) for ~16ms (4 ticks at 250Hz)
    if (_rc.isButton1Pressed()) {
        if (_btn1StableCount < 4) _btn1StableCount++;
    } else {
        _btn1StableCount = 0;
    }

    bool btn1Pressed = (_btn1StableCount >= 4);
    bool btn1JustPressed = (btn1Pressed && !_lastBtn1);
    _lastBtn1 = btn1Pressed;

    // 2. Button 1 Rising-Edge Action:
    //    - If DISARMED: Start 5-second safety countdown
    //    - If COUNTDOWN or ARMED: Instant KILL SWITCH (disarm + zero everything)
    if (btn1JustPressed) {
        if (_state == RC_DISARMED_READY && !_flight.isArmed()) {
            _stateTimer = millis();
            _state = RC_ARM_COUNTDOWN;
            Serial.println("RC: 5-second arming countdown started...");
        } else {
            disarmAndReset(baseTrimPitch, baseTrimRoll);
            Serial.println("RC KILL SWITCH: Disarmed & Zeroed!");
            return;
        }
    }

    // Safety sync: if disarmed via USB Spacebar ("stop_pwm"), reset state machine too
    if (_state != RC_DISARMED_READY && _state != RC_ARM_COUNTDOWN && !_flight.isArmed()) {
        disarmAndReset(baseTrimPitch, baseTrimRoll);
        return;
    }

    uint32_t nowMs = millis();

    // 3. Flight State Progression
    switch (_state) {
        case RC_DISARMED_READY:
            return;

        case RC_ARM_COUNTDOWN:
            if (nowMs - _stateTimer >= 5000) {
                Serial.println("RC: Arming ESCs -> 12% Idle...");
                _flight.arm(currentYaw);
                flightTimer = micros(); // Prevent 3s ESC arming delay from spiking dt
                _throttle = 0.12f;
                _flight.setThrottle(_throttle);
                _stateTimer = millis();
                _state = RC_IDLE_SPOOL;
            }
            return;

        case RC_IDLE_SPOOL:
            if (nowMs - _stateTimer >= 1500) {
                Serial.println("RC: Ramping smoothly to 38%...");
                _state = RC_RAMP_TO_HOVER;
            }
            break;

        case RC_RAMP_TO_HOVER:
            _throttle += 0.08f * (float)dt;
            if (_throttle >= 0.60) {
                _throttle = 0.60;
                _state = RC_ACTIVE_FLIGHT;
                Serial.println("RC: Active Flight Ready (40%)");
            }
            _flight.setThrottle(_throttle);
            break;

        case RC_ACTIVE_FLIGHT:
            // Syncs with any USB serial throttle overrides while armed
            _throttle = _flight.getThrottle();
            break;
    }

    // 4. Smooth Ramped Pitch & Roll Steering (+/- 8 deg)
    if (_flight.isArmed()) {
        const float maxTiltDeg = 8.0f;
        const float rampStep   = 0.25f;

        float desiredPitch = _rc.getPitch() * maxTiltDeg;
        float desiredRoll  = _rc.getRoll()  * maxTiltDeg;

        if (_smoothPitch < desiredPitch)      _smoothPitch = min(desiredPitch, _smoothPitch + rampStep);
        else if (_smoothPitch > desiredPitch) _smoothPitch = max(desiredPitch, _smoothPitch - rampStep);

        if (_smoothRoll < desiredRoll)        _smoothRoll  = min(desiredRoll,  _smoothRoll + rampStep);
        else if (_smoothRoll > desiredRoll)   _smoothRoll  = max(desiredRoll,  _smoothRoll - rampStep);

        _flight.setPitchRollTargets(baseTrimPitch + _smoothPitch, baseTrimRoll + _smoothRoll);
    }
}
