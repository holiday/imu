#include "Motors.h"

Motors::Motors(uint16_t frequency_hz, uint16_t esc_low_us, uint16_t esc_high_us) {
  // With prescaler = 1 at 16 MHz, timer runs at 16,000,000 ticks/sec (16 ticks = 1 us)
  // Max TOP for 16-bit timer is 65535 -> supports frequencies >= 245 Hz (e.g. 250 Hz or 400 Hz)
  _top = (16000000UL / frequency_hz) - 1;
  _esc_low_us = esc_low_us;
  _esc_high_us = esc_high_us;
}

uint16_t Motors::percentToTicks(float percent) {
  float clamped = constrain(percent, 0.0f, 1.0f);

  float us = _esc_low_us + (clamped * (_esc_high_us - _esc_low_us));
  return (uint16_t)(constrain(us, (float)_esc_low_us, (float)_esc_high_us) * 16.0f);
}

void Motors::init() {
  pinMode(5, OUTPUT); // FL -> Hardware OCR3A
  pinMode(3, OUTPUT); // FR -> Hardware OCR3C
  pinMode(6, OUTPUT); // RR -> Hardware OCR4A
  pinMode(2, OUTPUT); // RL -> Hardware OCR3B

  // Timer 3: Fast PWM (Mode 14), Non-inverting on A, B, C, Prescaler = 1 (CS30)
  TCCR3A = _BV(WGM31) | _BV(COM3A1) | _BV(COM3B1) | _BV(COM3C1);
  TCCR3B = _BV(WGM33) | _BV(WGM32) | _BV(CS30);
  ICR3 = _top;

  // Timer 4: Fast PWM (Mode 14), Non-inverting on A, Prescaler = 1 (CS40)
  TCCR4A = _BV(WGM41) | _BV(COM4A1);
  TCCR4B = _BV(WGM43) | _BV(WGM42) | _BV(CS40);
  ICR4 = _top;

  // Arm ESCs at minimum throttle
  stop();
  delay(3000);
}

void Motors::setSpeedFL(float percent) {
  OCR3A = percentToTicks(percent); // Pin 5
}

void Motors::setSpeedFR(float percent) {
  OCR3C = percentToTicks(percent); // Pin 3
}

void Motors::setSpeedRR(float percent) {
  OCR4A = percentToTicks(percent); // Pin 6
}

void Motors::setSpeedRL(float percent) {
  OCR3B = percentToTicks(percent); // Pin 2
}

void Motors::setSpeedsPercent(float fl, float rl, float fr, float rr) {
  setSpeedFL(fl);
  setSpeedRL(rl);
  setSpeedFR(fr);
  setSpeedRR(rr);
}

void Motors::setSpeedsUs(uint16_t fl, uint16_t rl, uint16_t fr, uint16_t rr) {
  OCR3A = constrain(fl, _esc_low_us, _esc_high_us) * 16; // Pin 5 (FL)
  OCR3B = constrain(rl, _esc_low_us, _esc_high_us) * 16; // Pin 2 (RL)
  OCR3C = constrain(fr, _esc_low_us, _esc_high_us) * 16; // Pin 3 (FR)
  OCR4A = constrain(rr, _esc_low_us, _esc_high_us) * 16; // Pin 6 (RR)
}

void Motors::stop() {
  setSpeedsUs(_esc_low_us, _esc_low_us, _esc_low_us, _esc_low_us);
}
