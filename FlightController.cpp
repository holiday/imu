#include "FlightController.h"

FlightController::FlightController(Motors& motors)
    : _motors(motors),
      _armed(false),
      _baseThrottle(0.0f),
      _targetPitch(0.0f),
      _targetRoll(0.0f),
      _targetYaw(0.0f) {
    // Calibrated starting gains for 250Hz loop
    _pidRoll  = { 0.00140f, 0.00000f, 0.00045f, 0.0f, 0.25f };
    _pidPitch = { 0.00135f, 0.00000f, 0.00045f, 0.0f, 0.25f };
    _pidYaw = { 0.00450f, 0.00040f, 0.00150f, 0.0f, 0.20f };
}

void FlightController::arm(float currentYaw) {
    _motors.init();
    resetPID(currentYaw);
    _baseThrottle = 0.0f;
    _armed = true;
}

void FlightController::disarm() {
    _armed = false;
    _baseThrottle = 0.0f;
    _motors.stop();
    _outFL = _outFR = _outRL = _outRR = 0.0f;
}

bool FlightController::isArmed() const {
    return _armed;
}

void FlightController::setThrottle(float percent) {
    _baseThrottle = constrain(percent, 0.0f, 1.0f);
}

float FlightController::getThrottle() const {
    return _baseThrottle;
}

void FlightController::setTargets(float pitch, float roll, float yaw) {
    _targetPitch = pitch;
    _targetRoll  = roll;
    _targetYaw   = yaw;
}

void FlightController::setTargetYaw(float yaw) {
    _targetYaw = yaw;
}

void FlightController::setPitchRollTargets(float pitch, float roll) {
    _targetPitch = pitch;
    _targetRoll  = roll;
}

void FlightController::setPitchPID(float kp, float ki, float kd) {
    _pidPitch.kp = kp;
    _pidPitch.ki = ki;
    _pidPitch.kd = kd;
}

void FlightController::setRollPID(float kp, float ki, float kd) {
    _pidRoll.kp = kp;
    _pidRoll.ki = ki;
    _pidRoll.kd = kd;
}

void FlightController::setYawPID(float kp, float ki, float kd) {
    _pidYaw.kp = kp;
    _pidYaw.ki = ki;
    _pidYaw.kd = kd;
}

void FlightController::resetPID(float currentYaw) {
    _pidPitch.integral = 0.0f;
    _pidRoll.integral  = 0.0f;
    _pidYaw.integral   = 0.0f;
    _targetYaw = currentYaw;
}

float FlightController::computeAxisPID(PIDAxis& pid, float targetAngle, float currentAngle,
                                       float gyroRate, float dt, bool allowIntegral) {
    float error = targetAngle - currentAngle;

    if (allowIntegral) {
        pid.integral += error * dt;
        pid.integral = constrain(pid.integral, -25.0f, 25.0f);
    } else {
        pid.integral = 0.0f;
    }

    // D-term opposes body rotational velocity (-gyroRate)
    float output = (pid.kp * error) + (pid.ki * pid.integral) - (pid.kd * gyroRate);
    return constrain(output, -pid.maxOutput, pid.maxOutput);
}

void FlightController::update(float pitch, float roll, float yaw,
                              float pitchRate, float rollRate, float yawRate,
                              float dt) {
    if (!_armed) return;

    // Below 8% throttle: hold idle/zero without accumulating PID integral windup
    if (_baseThrottle < 0.15f) {
        resetPID(yaw);
        _outFL = _outFR = _outRL = _outRR = _baseThrottle;
        _motors.setSpeedsPercent(_baseThrottle, _baseThrottle, _baseThrottle, _baseThrottle);
        return;
    }

    // Shortest-path yaw error (-180 to +180 degrees)
    float yawError = _targetYaw - yaw;
    if (yawError > 180.0f)  yawError -= 360.0f;
    if (yawError < -180.0f) yawError += 360.0f;

    bool allowIntegral = (_baseThrottle > 0.35);

    float pitchOut = computeAxisPID(_pidPitch, _targetPitch, pitch, pitchRate, dt, allowIntegral);
    float rollOut  = computeAxisPID(_pidRoll,  _targetRoll,  roll,  rollRate,  dt, allowIntegral);
    float yawOut   = computeAxisPID(_pidYaw,   yawError,     0.0f,  yawRate,   dt, allowIntegral);
    // float yawOut = 0;

    // Quad-X Motor Mixing matched to:
    //   Rolling right  -> roll  < 0 -> rollOut  > 0 -> increases RIGHT motors (fr, rr)
    //   Pitching up    -> pitch > 0 -> pitchOut < 0 -> increases REAR motors  (rl, rr)
    float fl = constrain(_baseThrottle + pitchOut - rollOut + yawOut, 0.08f, 1.0f);
    float fr = constrain(_baseThrottle + pitchOut + rollOut - yawOut, 0.08f, 1.0f);
    float rl = constrain(_baseThrottle - pitchOut - rollOut - yawOut, 0.08f, 1.0f);
    float rr = constrain(_baseThrottle - pitchOut + rollOut + yawOut, 0.08f, 1.0f);

    _outFL = fl;
    _outFR = fr;
    _outRL = rl;
    _outRR = rr;

    // Motors::setSpeedsPercent expects (fl, rl, fr, rr)
    _motors.setSpeedsPercent(fl, rl, fr, rr);
}
