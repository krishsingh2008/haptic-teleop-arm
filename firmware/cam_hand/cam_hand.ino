// Webcam control: cam_hand.html (in Chrome) tracks your hand and sends one line per frame over USB:
//   "H t i m r p s"  = bend 0..100 for thumb, index, middle, ring, pinky, then thumb swing 0..100
// Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled.
// Upload, CLOSE the Serial Monitor, open cam_hand.html in Chrome, press Connect.
// You can also type a line like "H 0 100 0 0 0 0" in the Serial Monitor (New Line) to test without the webcam.
#include "servo_ledc.h"   // not ESP32Servo: it mixes up channels on the S3

const int SERVO_PIN[6] = {11, 12, 13, 14, 15, 16};   // thumb, index, middle, ring, pinky, thumb swing (same as haptic_hand)
const float OPEN[5] = {0, 0, 0, 0, 0};                // servo angle where each line is just snug; copy from haptic_hand
const float FIST[5] = {110, 141, 141, 141, 141};      // degrees past OPEN for a full fist; copy from haptic_hand
const float S6_OUT = 83, S6_IN = 135;                   // thumb swing servo angle: out to the side (open hand), in toward the palm. Measure with hand_keys
const float MAX_STEP = 8;                             // deg per 20 ms tick (400 deg/s, a full fist in 0.35 s): a tracking glitch can't yank the line
const uint32_t TIMEOUT_MS = 1000;                     // no message for 1 s (hand left the frame, page closed) -> hand opens

Servo sv[6];
float cur[6] = {}, target[6] = {};
uint32_t last_rx = 0, last_tick = 0;
char buf[64];
int len = 0;

float servoDeg(int i, int pct) {
  pct = constrain(pct, 0, 100);
  if (i < 5) return fminf(OPEN[i] + FIST[i] * pct / 100.0f, 180);
  return S6_OUT + (S6_IN - S6_OUT) * pct / 100.0f;
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 6; i++) {                       // one at a time: six starting together can trip the supply
    cur[i] = target[i] = servoDeg(i, 0);
    sv[i].setPeriodHertz(50);
    sv[i].attach(SERVO_PIN[i], 500, 2500);
    sv[i].write((int)cur[i]);
    delay(150);
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (len < (int)sizeof(buf) - 1) buf[len++] = c; continue; }
    buf[len] = 0; len = 0;
    int v[6];
    if (sscanf(buf, "H %d %d %d %d %d %d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
      for (int i = 0; i < 6; i++) target[i] = servoDeg(i, v[i]);
      last_rx = millis();
    }
  }
  if (millis() - last_rx > TIMEOUT_MS)
    for (int i = 0; i < 6; i++) target[i] = servoDeg(i, 0);
  if (millis() - last_tick < 20) return;
  last_tick = millis();
  for (int i = 0; i < 6; i++) {
    float d = constrain(target[i] - cur[i], -MAX_STEP, MAX_STEP);
    if (fabsf(d) < 0.5f) continue;
    cur[i] += d;
    sv[i].write((int)roundf(cur[i]));
  }
}
