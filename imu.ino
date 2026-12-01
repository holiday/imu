#include <ArduinoJson.h>
#include <ArduinoJson.hpp>
#include <Wire.h>
#include "Motors.h"
#include "FlightController.h"
#include "RCReceiver.h"
#include "UntetheredRC.h"
#include "AutoHoverTest.h"

const uint8_t RC_PINS[6] = { 22, 24, 26, 28, 30, 32 };
RCReceiver rc(RC_PINS);

String incomingStr;
char incomingChar;

// ==========================================
// 1. Hardware & Calibration Constants
// ==========================================
#define GYRO_ADDR  0x68
#define ACCEL_ADDR 0x53
#define MAG_ADDR   0x1E

const uint32_t FLIGHT_LOOP_US = 4000;   // 250 Hz
const uint32_t SERIAL_LOOP_US = 20000;  // 50 Hz

const double MAX_MAG_WEIGHT = 0.004;
const double ERROR_REJECT   = 0.15;
const double KI_TRIM        = 0.002;

const double GRAVITY_1G_LSB = 230.0;

// ==========================================
// 2. State Structs (Clean Data Grouping)
// ==========================================
struct Orientation {
    double pitch = 0.0;
    double roll  = 0.0;
    double yaw   = 0.0;
};

Orientation gyroAngle;
Orientation accelAngle;
Orientation compAngle;

double magYaw       = 0.0;
double zeroValue[6] = {0, 0, 0, 0, 0, 0}; // [0..2]=Accel, [3..5]=Gyro
double yawOffset    = 0.0;
double gyroBiasTrim = 0.0;

unsigned long flightTimer = 0;
unsigned long serialTimer = 0;

// Add these two trim globals above setup() so RC sticks add onto your macOS trim instead of erasing it
float baseTrimPitch = 0.0f;
float baseTrimRoll  = 0.0f;

// ==========================================
// Motors
// ==========================================
// Keep 1000us - 2000us FastPWM at 400 Hz (with 16,000 steps of precision from prescaler = 1!)
Motors motors(400, 1000, 2000);
FlightController flight(motors);
AutoHoverTest autoTest(flight, rc);
UntetheredRC untethered(rc, flight);

// Global rates populated by updateIMU(dt)
double bodyPitchRate = 0.0, bodyRollRate = 0.0, bodyYawRate = 0.0;

double initialYawOffset = 0.0; // Global variable

bool pwmInitialized = false;

bool autoTestEnabled = true;

double readRawMagYaw(
    double pitchDeg,
    double rollDeg,
    double magOffsetX = 0.0,   // Hard-iron center offset for rawX: (maxX + minX) / 2.0
    double magOffsetY = 0.0,   // Hard-iron center offset for rawY: (maxY + minY) / 2.0
    double magOffsetZ = 0.0,   // Hard-iron center offset for rawZ: (maxZ + minZ) / 2.0
    bool swapXY       = false, // Set true ONLY if pitching changes rawY instead of rawX
    int8_t fwdSign    = 1,     // +1 or -1: Flip if magYaw (return value) is 180° opposite of North when flat
    int8_t rightSign  = -1,    // +1 or -1: Flip if turning clockwise makes magYaw (return value) count down (360->0) instead of up (0->360)
    int8_t downSign   = -1,    // +1 or -1: Must make magDown POSITIVE (~+350 to +450) when flat in Florida/North America
    int8_t rollSign   = -1,     // +1 or -1: Flip if rolling +45° (rollDeg) DOUBLES the error in magYaw instead of holding magYaw steady
    int8_t pitchSign  = 1      // +1 or -1: Flip if pitching +45° (pitchDeg) DOUBLES the error in magYaw instead of holding magYaw steady
);

void setup() {
    Serial.begin(115200);
    Wire.begin();
    delay(100); // Wait for ITG3205 power-on reset before configuring registers

    initSensors();
    calibrateSensors();
    rc.init();
    if (autoTestEnabled) {
        autoTest.begin(1.5f, 0.0f);
    }

    flightTimer = micros();
    serialTimer = flightTimer;
}

void loop() {
    // 1. Poll RC receiver pins on every fast pass (must run BEFORE the 250Hz return)
    rc.update();

    uint32_t now = micros();
    if (now - flightTimer < FLIGHT_LOOP_US) return;

    double dt = (double)(now - flightTimer) / 1000000.0;
    flightTimer = now;
    if (dt <= 0.0 || dt > 0.05) dt = 0.004; // Guard against 3s ESC arming delay spike

    // 3. Update 9-DOF Sensor Fusion & 250Hz PID Motor Mixer
    updateIMU(dt);

    if (autoTestEnabled) {
        // Run autonomous 5s idle -> ramp to 40% -> 15s hold -> disarm sequence
        autoTest.update(dt, (float)compAngle.pitch, (float)compAngle.roll, (float)compAngle.yaw, flightTimer);
    }

    flight.update(
        (float)compAngle.pitch, (float)compAngle.roll, (float)compAngle.yaw,
        (float)bodyPitchRate,   (float)bodyRollRate,   (float)bodyYawRate,
        (float)dt
    );

    // 4. Stream Telemetry to macOS GCS at 50Hz
    if (now - serialTimer >= SERIAL_LOOP_US && !autoTestEnabled) {
        serialTimer = now;
        sendTelemetry();
    }

    // 5. Read incoming serial commands from macOS app
    serial_loop();
}

void initSensors() {
    // ITG3205 Gyroscope (250 Hz)
    i2cWrite(GYRO_ADDR, 0x3E, 0x01);
    i2cWrite(GYRO_ADDR, 0x16, 0x1B);
    i2cWrite(GYRO_ADDR, 0x15, 0x03);
    i2cWrite(GYRO_ADDR, 0x17, 0x01);

    // ADXL345 Accelerometer (400 Hz)
    i2cWrite(ACCEL_ADDR, 0x31, 0x0B);
    i2cWrite(ACCEL_ADDR, 0x2D, 0x08);
    i2cWrite(ACCEL_ADDR, 0x2C, 0x09); // 50 Hz ODR (~25 Hz hardware low-pass cutoff)

    // HMC5883L Magnetometer (75 Hz)
    i2cWrite(MAG_ADDR, 0x00, 0x78);
    i2cWrite(MAG_ADDR, 0x01, 0x20);
    i2cWrite(MAG_ADDR, 0x02, 0x00);

    delay(100);
}

void calibrateSensors() {
    const int SAMPLES = 400; // 2 seconds @ 5ms per sample
    double sumAccX = 0, sumAccY = 0, sumAccZ = 0;
    double sumGyroX = 0, sumGyroY = 0, sumGyroZ = 0;
    double sumMagX = 0, sumMagY = 0;

    for (int i = 0; i < SAMPLES; i++) {
        uint8_t aBuf[6], gBuf[6], mBuf[6];

        i2cRead(ACCEL_ADDR, 0x32, 6, aBuf);
        sumAccX += (int16_t)(aBuf[0] | (aBuf[1] << 8));
        sumAccY += (int16_t)(aBuf[2] | (aBuf[3] << 8));
        sumAccZ += (int16_t)(aBuf[4] | (aBuf[5] << 8));

        i2cRead(GYRO_ADDR, 0x1D, 6, gBuf);
        sumGyroX += (int16_t)((gBuf[0] << 8) | gBuf[1]);
        sumGyroY += (int16_t)((gBuf[2] << 8) | gBuf[3]);
        sumGyroZ += (int16_t)((gBuf[4] << 8) | gBuf[5]);

        i2cRead(MAG_ADDR, 0x03, 6, mBuf);
        sumMagX += (int16_t)((mBuf[0] << 8) | mBuf[1]);
        sumMagY += (int16_t)((mBuf[4] << 8) | mBuf[5]);

        delay(5);
    }

    zeroValue[0] = sumAccX / SAMPLES;
    zeroValue[1] = sumAccY / SAMPLES;
    zeroValue[2] = (sumAccZ / SAMPLES) - GRAVITY_1G_LSB;
    zeroValue[3] = sumGyroX / SAMPLES;
    zeroValue[4] = sumGyroY / SAMPLES;
    zeroValue[5] = sumGyroZ / SAMPLES;

    // Capture the starting magnetic heading while flat so startup = 0.0°
    initialYawOffset = readRawMagYaw(0.0, 0.0);

    gyroAngle.pitch = gyroAngle.roll = gyroAngle.yaw = 0.0;
    accelAngle.pitch = accelAngle.roll = accelAngle.yaw = 0.0;
    compAngle.pitch = compAngle.roll = compAngle.yaw = 0.0;
}

void updateIMU(double dt) {
    // 1. Read calibrated body Gyro rates (deg/s)
    double pitchRate, rollRate, yawRate;
    readGyroRates(pitchRate, rollRate, yawRate);

    // Save to globals so flight.update() receives live D-term damping rates
    const double GYRO_LPF_ALPHA = 0.35;
    bodyPitchRate = bodyPitchRate + GYRO_LPF_ALPHA * (pitchRate - bodyPitchRate);
    bodyRollRate  = bodyRollRate  + GYRO_LPF_ALPHA * (rollRate  - bodyRollRate);
    bodyYawRate   = bodyYawRate   + GYRO_LPF_ALPHA * (yawRate   - bodyYawRate);

    gyroAngle.pitch += pitchRate * dt;
    gyroAngle.roll  += rollRate  * dt;
    gyroAngle.yaw   = wrap360(gyroAngle.yaw + yawRate * dt);

    // 3. Read calibrated Accel angles & total G-force magnitude
    double accelMagG = 1.0;
    readAccelAngles(accelAngle.pitch, accelAngle.roll, accelMagG);

    // Only trust accelerometer when total G-force is within +/- 15% of 1.0g (rejects prop vibration spikes)
    double gError = fabs(accelMagG - 1.0);
    double accelWeight = (gError < 0.15) ? (0.005 * (1.0 - (gError / 0.15))) : 0.0;

    // compAngle.pitch = (0.995 * (compAngle.pitch + pitchRate * dt)) + (0.005 * accelAngle.pitch);
    // compAngle.roll  = (0.995 * (compAngle.roll  + rollRate  * dt)) + (0.005 * accelAngle.roll);

    compAngle.pitch = (1.0 - accelWeight) * (compAngle.pitch + pitchRate * dt) + accelWeight * accelAngle.pitch;
    compAngle.roll  = (1.0 - accelWeight) * (compAngle.roll  + rollRate  * dt) + accelWeight * accelAngle.roll;

    if (flight.isArmed()) {
        // Pure gyro yaw while motors are spinning (100% immune to battery/ESC magnetic interference)
        compAngle.yaw += yawRate * dt;
    } else {
        magYaw = wrap360(readRawMagYaw(compAngle.pitch, compAngle.roll) - initialYawOffset);
        float predictedYaw = compAngle.yaw + yawRate * dt;
        float yawError = magYaw - predictedYaw;
        if (yawError > 180.0)  yawError -= 360.0;
        if (yawError < -180.0) yawError += 360.0;
        compAngle.yaw = wrap360(predictedYaw + 0.02 * yawError);
    }

    // // 4. Pass POSITIVE compAngle.pitch into tilt-compensated Mag & fuse with earthYawRate
    // magYaw = wrap360(readRawMagYaw(compAngle.pitch, compAngle.roll) - initialYawOffset);

    // // Fuse the YAW
    //   // 8. Combined Yaw with 0°/360° wrap-around handling
    // float predictedYaw = compAngle.yaw + yawRate * dt;
    // float yawError = magYaw - predictedYaw;
    // // Shortest angular path across the 0°/360° boundary
    // if (yawError > 180.0)  yawError -= 360.0;
    // if (yawError < -180.0) yawError += 360.0;

    // compAngle.yaw = wrap360(predictedYaw + 0.02 * yawError);
}

void readGyroRates(double &pitchRate, double &rollRate, double &yawRate) {
    uint8_t gBuf[6];
    i2cRead(GYRO_ADDR, 0x1D, 6, gBuf);

    double gx = (double)((int16_t)((gBuf[0] << 8) | gBuf[1])) - zeroValue[3];
    double gy = (double)((int16_t)((gBuf[2] << 8) | gBuf[3])) - zeroValue[4];
    double gz = (double)((int16_t)((gBuf[4] << 8) | gBuf[5])) - zeroValue[5];

    pitchRate = -gy / 14.375;
    rollRate  = -gx / 14.375;
    yawRate   = -gz / 14.375;
}

void readAccelAngles(double &pitch, double &roll, double &accelMagG) {
    uint8_t aBuf[6];
    i2cRead(ACCEL_ADDR, 0x32, 6, aBuf);

    double rawAx = (double)((int16_t)(aBuf[0] | (aBuf[1] << 8))) - zeroValue[0];
    double rawAy = (double)((int16_t)(aBuf[2] | (aBuf[3] << 8))) - zeroValue[1];
    double rawAz = (double)((int16_t)(aBuf[4] | (aBuf[5] << 8))) - zeroValue[2];

    // 1. Compute 1G vibration gate from raw unfiltered G-force so taps are caught immediately
    accelMagG = sqrt(rawAx * rawAx + rawAy * rawAy + rawAz * rawAz) / GRAVITY_1G_LSB;

    // 2. Light low-pass EMA so the raw Accel 3D cube doesn't jitter on light taps
    static double filtAx = 0.0, filtAy = 0.0, filtAz = GRAVITY_1G_LSB;
    const double alpha = 0.25;
    filtAx = (alpha * rawAx) + ((1.0 - alpha) * filtAx);
    filtAy = (alpha * rawAy) + ((1.0 - alpha) * filtAy);
    filtAz = (alpha * rawAz) + ((1.0 - alpha) * filtAz);

    pitch = atan2(filtAx, sqrt(filtAy * filtAy + filtAz * filtAz)) * RAD_TO_DEG;
    roll  = atan2(-filtAy, filtAz) * RAD_TO_DEG;
}

double readRawMagYaw(
    double pitchDeg,
    double rollDeg,
    double magOffsetX,
    double magOffsetY,
    double magOffsetZ,
    bool swapXY,
    int8_t fwdSign,
    int8_t rightSign,
    int8_t downSign,
    int8_t rollSign,
    int8_t pitchSign
) {
    uint8_t mBuf[6] = {0};
    i2cRead(MAG_ADDR, 0x03, 6, mBuf);

    // 1. Read raw HMC5883L registers (chip outputs X, Z, Y order) & subtract hard-iron offsets.
    //    If magOffsetX/Y/Z are 0, magYaw (return value) will stay trapped in a narrow degree wedge
    //    during a 360° flat spin, and tilting will inject uncalibrated rawZ bias into Xh and Yh.
    double rawX = (double)((int16_t)((mBuf[0] << 8) | mBuf[1])) - magOffsetX;
    double rawZ = (double)((int16_t)((mBuf[2] << 8) | mBuf[3])) - magOffsetZ;
    double rawY = (double)((int16_t)((mBuf[4] << 8) | mBuf[5])) - magOffsetY;

    // 2. Align rawX, rawY, rawZ to Aircraft Body Frame (magFwd, magRight, magDown):
    //    - magFwd:   Must peak at maximum POSITIVE when nose points Magnetic North.
    //    - magRight: Must peak at maximum POSITIVE when nose points East (90° clockwise).
    //                (In your log, rolling changed rawY from +458 to -198, proving rawY is your side axis.)
    //    - magDown:  In Florida, Earth's magnetic field dips downward (~57°), so magDown MUST be
    //                positive when flat. Since rawZ was -397, downSign = -1 flips magDown to +397.
    double alignedX = swapXY ? rawY : rawX;
    double alignedY = swapXY ? rawX : rawY;

    double magFwd   = fwdSign   * alignedX;
    double magRight = rightSign * alignedY;
    double magDown  = downSign  * rawZ;

    // 3. Convert pitchDeg (compAngle.pitch) and rollDeg (compAngle.roll) to radians.
    //    If rolling +45° makes magYaw jump TWICE as far (e.g., 360° -> 180° instead of staying near 360°),
    //    flip rollSign to -1 so rollRad subtracts the vertical magDown tilt instead of adding it.
    double pitchRad = (pitchSign * pitchDeg) * M_PI / 180.0;
    double rollRad  = (rollSign  * rollDeg)  * M_PI / 180.0;

    // 4. Standard Aerospace NED Tilt Compensation:
    //    Rotates (magFwd, magRight, magDown) back onto a flat horizontal plane (Xh = North, Yh = East)
    double Xh = magFwd * cos(pitchRad)
              + magRight * sin(rollRad) * sin(pitchRad)
              + magDown * cos(rollRad) * sin(pitchRad);

    double Yh = magRight * cos(rollRad)
              - magDown * sin(rollRad);

    // 5. Compute magYaw (0° to 360° clockwise from North)
    return wrap360(atan2(-Yh, Xh) * 180.0 / M_PI);
}

double wrap360(double angle) {
    while (angle < 0.0) {
        angle += 360.0;
    }

    while (angle >= 360.0) {
        angle -= 360.0;
    }

    return angle;
}

void serial_loop() {
    while(Serial.available() > 0){
        incomingChar = Serial.read();

        if(incomingChar == 10){
            handle_message(incomingStr);
            incomingStr = "";
        }else{
            incomingStr += char(incomingChar);
        }
    }
}

void handle_message(String msg) {
    msg.trim();

    if (msg == "init_pwm") {
        flight.arm(0.0);
        flightTimer = micros();           // Reset flightTimer after the 3s ESC arming delay so dt doesn't spike!
        Serial.println("Initialized PWM & Armed Flight Controller");
    } else if (msg == "stop_pwm") {
        flight.disarm();
        Serial.println("Disarmed & Stopped PWM");
    } else if (msg.startsWith("throttle ")) {
        int pct = constrain(msg.substring(9).toInt(), 0, 100);
        flight.setThrottle(pct / 100.0f);
        Serial.print("Master throttle: ");
        Serial.println(pct);
    } else if (msg.startsWith("pid_pr ")) {
        float kp, ki, kd;
        if (sscanf(msg.c_str() + 7, "%f %f %f", &kp, &ki, &kd) == 3) {
            flight.setPitchPID(kp, ki, kd);
            flight.setRollPID(kp, ki, kd);
            Serial.print("Updated Pitch/Roll PID: ");
            Serial.print(kp, 5); Serial.print(", ");
            Serial.print(ki, 5); Serial.print(", ");
            Serial.println(kd, 5);
        }
    } else if (msg.startsWith("pid_yaw ")) {
        float kp, ki, kd;
        if (sscanf(msg.c_str() + 8, "%f %f %f", &kp, &ki, &kd) == 3) {
            flight.setYawPID(kp, ki, kd);
            Serial.print("Updated Yaw PID: ");
            Serial.print(kp, 5); Serial.print(", ");
            Serial.print(ki, 5); Serial.print(", ");
            Serial.println(kd, 5);
        }
    } else if (!flight.isArmed() && msg.startsWith("set_speed_")) {
        // Arm ESCs on first bench-test slider move while keeping PID loop OFF
        if (!pwmInitialized) {
            motors.init();
            pwmInitialized = true;
            flightTimer = micros();
            Serial.println("ESCs Armed for Bench Test (PID Off)");
        }

        // Bench-test single motors only when FlightController is disarmed
        int speed = constrain(msg.substring(13).toInt(), 0, 100);

        if (msg.startsWith("set_speed_fl")) {
            motors.setSpeedFL(speed / 100.0f);
        } else if (msg.startsWith("set_speed_fr")) {
            motors.setSpeedFR(speed / 100.0f);
        } else if (msg.startsWith("set_speed_rl")) {
            motors.setSpeedRL(speed / 100.0f);
        } else if (msg.startsWith("set_speed_rr")) {
            motors.setSpeedRR(speed / 100.0f);
        }

        Serial.print("Bench ");
        Serial.print(msg.substring(10, 12));
        Serial.print(": ");
        Serial.println(speed);
    } else if (msg.startsWith("trim ")) {
        float trimP, trimR;
        if (sscanf(msg.c_str() + 5, "%f %f", &trimP, &trimR) == 2) {
            flight.setPitchRollTargets(trimP, trimR);
            Serial.print("Trim Pitch/Roll: ");
            Serial.print(trimP, 2); Serial.print(", ");
            Serial.println(trimR, 2);
        }
    }
}

void sendTelemetry() {
    Serial.print(F("{\"gy\":{\"p\":"));
    Serial.print(gyroAngle.pitch, 2);
    Serial.print(F(",\"r\":"));
    Serial.print(gyroAngle.roll, 2);
    Serial.print(F(",\"y\":"));
    Serial.print(gyroAngle.yaw, 2);

    Serial.print(F("},\"acc\":{\"p\":"));
    Serial.print(accelAngle.pitch, 2);
    Serial.print(F(",\"r\":"));
    Serial.print(accelAngle.roll, 2);
    Serial.print(F(",\"y\":"));
    Serial.print(magYaw, 2);

    Serial.print(F("},\"fused\":{\"p\":"));
    Serial.print(compAngle.pitch, 2);
    Serial.print(F(",\"r\":"));
    Serial.print(compAngle.roll, 2);
    Serial.print(F(",\"y\":"));
    Serial.print(compAngle.yaw, 2);

    Serial.print(F("},\"yaw\":{\"mag\":"));
    Serial.print(magYaw, 2);
    Serial.print(F(",\"gy\":"));
    Serial.print(gyroAngle.yaw, 2);
    Serial.print(F(",\"fused\":"));
    Serial.print(compAngle.yaw, 2);

    // Motor outputs (0.00 to 1.00)
    Serial.print(F("},\"motors\":{\"fl\":"));
    Serial.print(flight.getFL(), 3);
    Serial.print(F(",\"fr\":"));
    Serial.print(flight.getFR(), 3);
    Serial.print(F(",\"rl\":"));
    Serial.print(flight.getRL(), 3);
    Serial.print(F(",\"rr\":"));
    Serial.print(flight.getRR(), 3);

    // RC Receiver States & Decoded Commands
    Serial.print(F("},\"rc\":{\"pins\":["));
    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(rc.getRawState(i));
        if (i < 5) Serial.print(',');
    }
    Serial.print(F("],\"pitch\":"));
    Serial.print(rc.getPitch(), 1);
    Serial.print(F(",\"roll\":"));
    Serial.print(rc.getRoll(), 1);
    Serial.print(F(",\"btn1\":"));
    Serial.print(rc.isButton1Pressed() ? F("true") : F("false"));

    Serial.println(F("}}"));
}

void i2cWrite(uint8_t address, uint8_t registerAddress, uint8_t data) {
    Wire.beginTransmission(address);
    Wire.write(registerAddress);
    Wire.write(data);
    Wire.endTransmission();
}

void i2cRead(uint8_t address, uint8_t registerAddress, uint8_t nbytes, uint8_t* data) {
    Wire.beginTransmission(address);
    Wire.write(registerAddress);
    Wire.endTransmission();

    Wire.requestFrom(address, nbytes);
    for (uint8_t i = 0; i < nbytes && Wire.available(); i++) {
        data[i] = Wire.read();
    }
}

double round2(double val) {
    return round(val * 100.0) / 100.0;
}
