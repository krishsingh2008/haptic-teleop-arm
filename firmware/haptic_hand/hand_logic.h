// Shared logic for the glove and hand boards (ESP32-S3). No Arduino calls here,
// so the same code runs on the boards and in the PC simulator (sim/sim.cpp).
#pragma once
#include <stdint.h>
#include <math.h>

const int N_FINGERS = 5;   // thumb, index, middle, ring, pinky
const int N_SERVOS  = 6;   // 5 curl servos + thumb rotation (driven by the thumb sensor)

// ---- tuning (change these after testing) ----
const float FIST_DEG    = 125.0f;  // default fist angle: ~34 mm of line on the r 15.8 spool, what the finger geometry needs. Raise per finger
                                   // on the tuning card only until it just closes (stretchy mono needs more); past that the servo stalls
                                   // against a closed finger, gets hot, and six stalled servos can brown out the 5 V rail
const float F_TOUCH     = 0.3f;    // N at the fingertip that counts as "touching"
const float F_LIMIT     = 1.0f;    // N: stop squeezing harder than this (friction leaves ~1-2 N at the tip, so 3 N never tripped)
const float F_HAPTIC_MAX = 1.5f;   // N that gives full-strength buzz on the glove
const uint32_t LINK_TIMEOUT_MS = 250;  // no glove data for this long -> open the hand

#pragma pack(push, 1)
struct GlovePacket { uint8_t magic; uint8_t seq; uint16_t bend[N_FINGERS]; };   // glove -> hand, raw ADC 0-4095
struct HandPacket  { uint8_t magic; uint8_t seq; uint16_t force_cN[N_FINGERS]; }; // hand -> glove, centinewtons
#pragma pack(pop)
const uint8_t MAGIC = 0xA5;

// Per-finger bend-sensor calibration: raw ADC reading with the hand open and in a fist.
struct BendCal { uint16_t open, fist; };

inline float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }

// Raw bend reading -> how closed the finger should be (0 = open, 1 = fist).
inline float bendToClosure(uint16_t raw, BendCal c) {
  if (c.fist == c.open) return 0;
  return clamp01((float)((int)raw - (int)c.open) / (float)((int)c.fist - (int)c.open));
}

// FSR 400 on a 10k pull-down divider from 3.3 V: ADC reading -> force in newtons.
// shortcut: generic FSR curve R = 10k / F^0.9; calibrate with a kitchen scale for real numbers.
const float F_MAX_READ = 10.0f;   // N: clamp, so a shorted FSR (raw 4095) can't return inf
inline float fsrForceN(uint16_t raw) {
  if (raw < 20) return 0;
  if (raw >= 4090) return F_MAX_READ;
  float v = raw / 4095.0f;                      // fraction of 3.3 V
  float r_fsr = 10000.0f * (1 - v) / v;         // ohms
  float f = powf(10000.0f / r_fsr, 1 / 0.9f);  // invert R = 10k / F^0.9
  return f < F_MAX_READ ? f : F_MAX_READ;
}

// One finger on the hand board: follows the glove, but never squeezes past F_LIMIT.
struct FingerCtl {
  float limit_deg = 180;  // ceiling on the command, lowered while the fingertip is over F_LIMIT
  float cmd_deg = 0;
  float fist_deg = FIST_DEG;  // per servo: set from the tuning card (angle where that finger just makes a fist)
  float touch_deg = -1;       // command when the fingertip first touched; the squeeze is capped 10 deg past it

  // dt_s: loop period; target_closure: from the glove (0-1); force_n: this fingertip; link_ok: glove data fresh
  float update(float target_closure, float force_n, bool link_ok, float dt_s) {
    float target = link_ok ? target_closure * fist_deg : 0;   // failsafe: relax when the link drops
    if (force_n > F_LIMIT) limit_deg = cmd_deg - 40 * dt_s;   // back off 40 deg/s while over the limit
    else if (force_n < 0.8f * F_LIMIT) limit_deg += 120 * dt_s;
    if (limit_deg > 180) limit_deg = 180;
    if (limit_deg < 0) limit_deg = 0;
    if (force_n >= F_TOUCH && touch_deg < 0) touch_deg = cmd_deg;
    if (touch_deg >= 0 && target < touch_deg - 5) touch_deg = -1;          // finger let go
    float cap = touch_deg >= 0 && touch_deg + 10 < limit_deg ? touch_deg + 10 : limit_deg;
    float goal = target < cap ? target : cap;
    // No position feedback from an MG90S, so never let the command run ahead of what the servo
    // can follow under load (~250 deg/s closing). Otherwise the force limit acts too late.
    float up = 250 * dt_s, down = 300 * dt_s;   // opening capped at 300 deg/s: upright, the elastic reopens slower than an
                                                // unloaded servo unwinds, and slack line can jump off the spool
    cmd_deg += goal > cmd_deg ? (goal - cmd_deg < up ? goal - cmd_deg : up) : (cmd_deg - goal < down ? goal - cmd_deg : -down);
    return cmd_deg;
  }
};

// Glove side: fingertip force -> vibration strength 0-255 (0 below F_TOUCH).
inline uint8_t hapticDuty(float force_n) {
  if (force_n < F_TOUCH) return 0;
  return (uint8_t)(60 + 195 * clamp01((force_n - F_TOUCH) / (F_HAPTIC_MAX - F_TOUCH)));  // 60 = weakest buzz you can feel
}
