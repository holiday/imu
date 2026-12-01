#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

class Motors {
  private:
    uint16_t _top;
    uint16_t _esc_low_us;
    uint16_t _esc_high_us;

    uint16_t percentToTicks(float percent);

  public:
    Motors(uint16_t frequency_hz = 250, uint16_t esc_low_us = 1000, uint16_t esc_high_us = 2000);

    void init();

    // Individual motor speed setters by percentage (0.0 to 1.0)
    void setSpeedFL(float percent); // Pin 2
    void setSpeedRL(float percent); // Pin 3
    void setSpeedFR(float percent); // Pin 5
    void setSpeedRR(float percent); // Pin 6

    // Set all 4 motors at once by percentage (0.0 to 1.0)
    void setSpeedsPercent(float fl, float rl, float fr, float rr);

    // Set all 4 motors directly in microseconds (1000 to 2000 µs)
    void setSpeedsUs(uint16_t fl, uint16_t rl, uint16_t fr, uint16_t rr);

    void stop();
};

#endif
