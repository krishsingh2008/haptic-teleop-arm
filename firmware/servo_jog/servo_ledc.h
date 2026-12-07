// Stand-in for the ESP32Servo calls these sketches use (setPeriodHertz, attach, write).
// Why: ESP32Servo counts 16 PWM channels but the ESP32-S3 has 8, so servos 3 and 4 landed on the same channels as
// servos 1 and 2 (index moved ring, middle moved pinky). Here the esp32 core (3.x) picks a free channel per pin.
#pragma once
#include <Arduino.h>

// Servos that close clockwise (seen from the spool side): these count down from the top of the pulse range instead
// of up from the bottom, so 0 (open) leaves each servo all its travel in its own closing direction.
// If a finger opens when it should close, add or remove its pin here (pins: 11 thumb, 12 index, 13 middle, 14 ring, 15 pinky).
const int REVERSED_PINS[] = {11, 13, 14};

// Lowest pulse ever sent. 500 = the normal full range. (Dec 3: tried 1000 for an end-stop theory; the dead spots
// moved with it, so it wasn't the cause.)
const int PULSE_MIN = 500;

// Hard stops for servos that can't use the full range: {pin, lowest deg, highest deg}. Every sketch obeys these.
// 16 thumb swing: measured Dec 5 as 40-95 with the old capped sketch (1000 us + 10.6 us/deg) = 1422-2003 us = 83-135 here.
// 11 thumb curl: 0 = open, 100 = fully closed (Dec 7). Applied before the reversal, so it's in the same degrees as the page.
const int LIMITS[][3] = {{16, 83, 135}, {11, 0, 100}};

class Servo {
  int pin_ = -1, lo_ = 500, hi_ = 2500;
  bool rev_ = false;
  int min_ = 0, max_ = 180;
 public:
  void setPeriodHertz(int) {}                       // always 50 Hz
  bool attach(int pin, int lo = 500, int hi = 2500) {   // 500-2500 us = the full 180 deg on these MG90S
    pin_ = pin; lo_ = lo; hi_ = hi;
    for (int p : REVERSED_PINS) if (p == pin) rev_ = true;
    for (auto& L : LIMITS) if (L[0] == pin) { min_ = L[1]; max_ = L[2]; }
    return ledcAttach(pin, 50, 14);                 // 14 bits over 20 ms = ~1.2 us steps
  }
  void write(int deg) {
    if (pin_ < 0) return;
    deg = constrain(deg, min_, max_);
    float k = (hi_ - lo_) / 180.0f;                 // us per degree, so 1 step here is ~1 real degree
    long us = rev_ ? lroundf(hi_ - deg * k) : lroundf(PULSE_MIN + deg * k);
    us = constrain(us, (long)PULSE_MIN, (long)hi_);
    ledcWrite(pin_, (uint32_t)(us * 16384 / 20000));
  }
};
