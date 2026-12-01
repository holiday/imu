#include "RCReceiver.h"

// Pin array order: [0]=P22, [1]=P24, [2]=P26 (BTN1), [3]=P28, [4]=P30, [5]=P32 (BTN2)
RCReceiver::RCReceiver(const uint8_t pins[]) {
    for (uint8_t i = 0; i < 6; i++) {
        _pins[i] = pins[i];
        // P26 (index 2) and P32 (index 5) are active-LOW buttons (default HIGH)
        _states[i] = (_pins[i] == 26 || _pins[i] == 32) ? HIGH : LOW;
    }
}

void RCReceiver::init() {
    for (uint8_t i = 0; i < 6; i++) {
        // Enable internal pull-up only on active-LOW button pins (P26 and P32)
        if (_pins[i] == 26 || _pins[i] == 32) {
            pinMode(_pins[i], INPUT_PULLUP);
        } else {
            pinMode(_pins[i], INPUT);
        }
    }
}

void RCReceiver::update() {
    for (uint8_t i = 0; i < 6; i++) {
        _states[i] = digitalRead(_pins[i]);
    }
}

uint8_t RCReceiver::getRawState(uint8_t index) const {
    return (index < 6) ? _states[index] : 0;
}

// Pin indices for RC_PINS = { 22, 24, 26, 28, 30, 32 }:
// [0]=P22, [1]=P24, [2]=P26 (BTN1), [3]=P28, [4]=P30, [5]=P32 (BTN2)
float RCReceiver::getPitch() {
    bool p22 = (_states[0] == HIGH);
    bool p24 = (_states[1] == HIGH);
    bool p28 = (_states[3] == HIGH);
    bool p30 = (_states[4] == HIGH);

    // Pitch UP: P24 and P28 HIGH (while P22 and P30 LOW)
    if (p24 && p28 && !p22 && !p30) return  1.0f;

    // Pitch DOWN: P22 and P30 HIGH (while P24 and P28 LOW)
    if (p22 && p30 && !p24 && !p28) return -1.0f;

    return 0.0f;
}

float RCReceiver::getRoll() {
    bool p22 = (_states[0] == HIGH);
    bool p24 = (_states[1] == HIGH);
    bool p28 = (_states[3] == HIGH);
    bool p30 = (_states[4] == HIGH);

    // Roll LEFT: P24 and P30 HIGH (while P22 and P28 LOW)
    if (p24 && p30 && !p22 && !p28) return  1.0f;

    // Roll RIGHT: P22 and P28 HIGH (while P24 and P30 LOW)
    if (p22 && p28 && !p24 && !p30) return -1.0f;

    return 0.0f;
}

// Button 1 (Kill Switch) is Pin 26 (index 2), goes LOW when pressed
bool RCReceiver::isButton1Pressed() {
    return (_states[2] == LOW);
}
