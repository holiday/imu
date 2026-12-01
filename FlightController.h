#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <Arduino.h>
#include "Motors.h"

struct PIDAxis {
    float kp;
    float ki;
    float kd;
    float integral;
    float maxOutput;
};

class FlightController {
public:
    FlightController(Motors& motors);

    // Arming & Master Throttle
    void arm(float currentYaw);
    void disarm();
    bool isArmed() const;

    void setThrottle(float percent); // 0.0f to 1.0f
    float getThrottle() const;

    // Target Attitude Setpoints (Degrees)
    void setTargets(float pitch, float roll, float yaw);
    void setTargetYaw(float yaw);
    void setPitchRollTargets(float pitch, float roll);

    // Live PID Gain Tuning
    void setPitchPID(float kp, float ki, float kd);
    void setRollPID(float kp, float ki, float kd);
    void setYawPID(float kp, float ki, float kd);

    void resetPID(float currentYaw);

    // Main 250Hz Stabilization & Mixing Update
    void update(float pitch, float roll, float yaw,
                float pitchRate, float rollRate, float yawRate,
                float dt);

    float getFL() const { return _outFL; }
    float getFR() const { return _outFR; }
    float getRL() const { return _outRL; }
    float getRR() const { return _outRR; }

private:
    Motors& _motors;
    bool _armed;
    float _baseThrottle;

    float _targetPitch;
    float _targetRoll;
    float _targetYaw;

    PIDAxis _pidPitch;
    PIDAxis _pidRoll;
    PIDAxis _pidYaw;

    float computeAxisPID(PIDAxis& pid, float targetAngle, float currentAngle,
                         float gyroRate, float dt, bool allowIntegral);

    float _outFL = 0.0f;
    float _outFR = 0.0f;
    float _outRL = 0.0f;
    float _outRR = 0.0f;
};

#endif
