#ifndef RC_RECEIVER_H
#define RC_RECEIVER_H

#include <Arduino.h>

class RCReceiver {
public:
    RCReceiver(const uint8_t pins[]);
    void init();
    void update();

    // Returns -1.0f, 0.0f, or +1.0f
    // Pitch: +1.0f = Pitch Up, -1.0f = Pitch Down
    // Roll:  +1.0f = Roll Left, -1.0f = Roll Right
    float getPitch();
    float getRoll();

    // Returns 0 or 1 for SwiftUI telemetry display
    uint8_t getRawState(uint8_t index) const;

    // Button 1 on Pin 32 (Active-LOW: true when pressed)
    bool isButton1Pressed();

private:
    uint8_t _pins[6];
    uint8_t _states[6];
};

#endif
