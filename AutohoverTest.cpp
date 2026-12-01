#include "AutoHoverTest.h"

// Safety & Control Tuning Constants
constexpr float    MAX_RC_ANGLE_DEG      = 8.0f;   // +/- 8 degrees max pitch/roll deflection
constexpr float    THROTTLE_STEP         = 0.02f;  // +2% throttle increment per Button 1 press
constexpr float    THROTTLE_IDLE         = 0.12f;  // Idle spin floor once armed
constexpr float    THROTTLE_MAX_CAP      = 0.65f;  // Hard safety ceiling on throttle
constexpr uint32_t MAX_TEST_DURATION_MS  = 60000;  // 60 seconds total test limit

AutoHoverTest::AutoHoverTest(FlightController& flight, RCReceiver& rc)
    : _flight(flight),
      _rc(rc),
      _state(AUTO_SAFETY_DELAY),
      _stateStartMs(0),
      _throttle(0.0f),
      _trimPitch(0.0f),
      _trimRoll(0.0f),
      _btn1Debounce(0) {}

void AutoHoverTest::begin(float initialTrimPitch, float initialTrimRoll) {
    _state = AUTO_SAFETY_DELAY;
    _stateStartMs = millis();
    _throttle = 0.0f;
    _trimPitch = initialTrimPitch;
    _trimRoll  = initialTrimRoll;
    _btn1Debounce = 0;
}

void AutoHoverTest::update(double dt, float currentPitch, float currentRoll, float currentYaw, uint32_t& flightTimer) {
    uint32_t nowMs = millis();

    // 1. Safety Failsafe: Auto-disarm immediately if drone tips past 45 degrees
    if (_flight.isArmed() && (fabs(currentPitch) > 45.0f || fabs(currentRoll) > 45.0f)) {
        _flight.disarm();
        _throttle = 0.0f;
        _state = AUTO_COMPLETE_DISARMED;
        Serial.println("FAILSAFE: Tilt > 45 deg -> Disarmed!");
        return;
    }

    // 2. Startup Sequence & 60-Second Maximum Test Timer
    switch (_state) {
        case AUTO_SAFETY_DELAY:
            if (nowMs - _stateStartMs >= 5000) {
                Serial.println("RC FLIGHT: Armed at 12% idle. Press BTN 1 (Pin 26) for +2% throttle steps (60s max).");
                _flight.arm(currentYaw);
                flightTimer = micros(); // Prevent 3s ESC arming delay from spiking dt
                _throttle = THROTTLE_IDLE;
                _flight.setThrottle(_throttle);
                _flight.setPitchRollTargets(_trimPitch, _trimRoll);
                _stateStartMs = millis(); // Start 60s flight clock upon arming
                _state = AUTO_HOVER_20S;
            }
            return;

        case AUTO_IDLE_5S:
        case AUTO_RAMP_TO_50:
        case AUTO_HOVER_20S:
            // Enforce 60-second maximum active test duration
            if (nowMs - _stateStartMs >= MAX_TEST_DURATION_MS) {
                _flight.disarm();
                _throttle = 0.0f;
                _state = AUTO_COMPLETE_DISARMED;
                Serial.println("AUTO TEST COMPLETE: 60s max limit reached -> Disarmed!");
                return;
            }
            break;

        case AUTO_COMPLETE_DISARMED:
            return;
    }

    if (!_flight.isArmed()) return;

    // 3. Button 1 (Pin 26 -> LOW): Single +2% Throttle Step per Press (Edge-Detected + 16ms Debounce)
    static bool btn1Latched = false;
    if (_rc.isButton1Pressed()) {
        if (!btn1Latched && ++_btn1Debounce >= 4) {
            btn1Latched = true; // Latch until button is released so one press = one +2% step
            _throttle = constrain(_throttle + THROTTLE_STEP, THROTTLE_IDLE, THROTTLE_MAX_CAP);
            _flight.setThrottle(_throttle);

            Serial.print("THROTTLE STEP UP: ");
            Serial.print(_throttle * 100.0f, 0);
            Serial.println("%");
        }
    } else {
        _btn1Debounce = 0;
        btn1Latched = false; // Reset latch on button release
    }

    // 4. Direct Self-Leveling RC Pitch & Roll (+/- 8.0 deg, snaps back to 0 + trim on release)
    float pitchStick = _rc.getPitch(); // +1 = Pitch UP, -1 = Pitch DOWN, 0 = Released
    float rollStick  = _rc.getRoll();  // +1 = Roll LEFT, -1 = Roll RIGHT, 0 = Released

    float targetPitch = _trimPitch + (pitchStick * MAX_RC_ANGLE_DEG);
    float targetRoll  = _trimRoll  + (rollStick  * MAX_RC_ANGLE_DEG);

    _flight.setPitchRollTargets(targetPitch, targetRoll);
}
