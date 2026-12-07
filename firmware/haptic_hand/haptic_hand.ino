// Haptic robot hand: ONE sketch for both ESP32-S3 boards.
// Set ROLE_HAND below, upload to the hand board; flip it to 0, upload to the glove board.
// Arduino IDE: board "ESP32S3 Dev Module", Flash Size 16MB, PSRAM "OPI PSRAM",
// esp32 core 3.x. Upload through the USB-C port labelled UART/COM.
#define ROLE_HAND 1   // 1 = hand board, 0 = glove board

#include "hand_logic.h"
#include "link.h"

// Pin rules: analog inputs on ADC1 only (GPIO1-10; ADC2 stops working while the radio is on).
// Never use 0, 3, 45, 46 (boot straps), 19/20 (USB), 35-37 (PSRAM on N16R8), 43/44 (USB serial).
// Every sensor divider runs from 3V3, never 5 V: these pins are not 5 V tolerant.
const int SENSOR_PIN[N_FINGERS] = {1, 2, 4, 5, 6};        // thumb..pinky: FSRs on the hand, bend sensors on the glove
const int LINK_TX = 17, LINK_RX = 18;                      // cable mode: TX of one board -> RX of the other, plus GND

#if ROLE_HAND
#include "servo_ledc.h"   // not ESP32Servo: it mixes up channels on the S3
const int SERVO_PIN[N_SERVOS] = {11, 12, 13, 14, 15, 16};  // signal wires only; servo power comes straight from the 5 V 5 A supply
const float S6_OUT = 83, S6_IN = 135;                        // thumb swing servo angle: out to the side (open hand), in toward the palm. Measure with hand_keys
const float THUMB_ROT_DEG = fabsf(S6_IN - S6_OUT);         // swing travel at full thumb bend
const float OPEN[N_FINGERS] = {0, 0, 0, 0, 0};             // thumb..pinky: servo angle where that line is just snug (find it with servo_jog). 0.24 mm of line per deg (thumb 0.23)
const float FIST[N_FINGERS] = {100, 141, 141, 141, 141};   // thumb..pinky: degrees PAST OPEN for a full fist. fingers 141 = full fist on the r 14 drum; thumb on r 13
const bool HAVE_FSR = false;                               // true once the fingertip FSRs are wired; false = no force limit, reads 0 N
float s6_cmd = 0;
uint16_t fsr_zero[N_FINGERS];                              // unloaded FSR reading at boot (tare)
// Bend calibration (open hand, fist) per finger: set ROLE_HAND 0 + CAL true on the glove and copy the numbers here.
BendCal cal[N_FINGERS] = {{1200, 2600}, {1200, 2600}, {1200, 2600}, {1200, 2600}, {1200, 2600}};
Servo servo[N_SERVOS];
FingerCtl ctl[N_FINGERS];
float last_deg[N_FINGERS] = {};
GlovePacket glove = {};
#else
const int BUZZ_PIN[N_FINGERS] = {11, 12, 13, 14, 15};      // each drives a transistor + flyback diode, never a motor directly
const bool CAL = false;                                    // true: print raw bend readings for calibration
HandPacket hand = {};
uint16_t smooth[N_FINGERS];
uint8_t seq = 0;
#endif
uint32_t last_rx_ms = 0;
#if ROLE_HAND
int s6(float deg) { deg = deg < 0 ? 0 : (deg > THUMB_ROT_DEG ? THUMB_ROT_DEG : deg); return (int)lroundf(S6_IN > S6_OUT ? S6_OUT + deg : S6_OUT - deg); }
#endif

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
#if ROLE_HAND
  // one servo at a time: six starting together can trip the supply's overload cutoff
  for (int i = 0; i < N_SERVOS; i++) { servo[i].setPeriodHertz(50); servo[i].attach(SERVO_PIN[i], 500, 2500); servo[i].write(i == 5 ? s6(0) : (int)OPEN[i]); delay(150); }
  for (int i = 0; i < N_FINGERS; i++) { ctl[i].fist_deg = FIST[i]; fsr_zero[i] = analogRead(SENSOR_PIN[i]); }  // boot with nothing touching the tips
#else
  for (int i = 0; i < N_FINGERS; i++) { pinMode(BUZZ_PIN[i], OUTPUT); smooth[i] = analogRead(SENSOR_PIN[i]); }
#endif
  linkBegin(LINK_RX, LINK_TX);
}

void loop() {
  static uint32_t last = millis();
  uint32_t now = millis();
  if (now - last < 10) return;  // 100 Hz
  [[maybe_unused]] float dt = (now - last) / 1000.0f;   // only the hand uses it
  last = now;

#if ROLE_HAND
  if (linkRead(glove)) last_rx_ms = now;
  bool link_ok = now - last_rx_ms < LINK_TIMEOUT_MS;   // glove silent -> fingers relax
  HandPacket out = {MAGIC, glove.seq, {}};
  for (int i = 0; i < N_FINGERS; i++) {
    int raw = analogRead(SENSOR_PIN[i]) - fsr_zero[i];
    float f = HAVE_FSR ? fsrForceN(raw > 0 ? raw : 0) : 0;   // unwired pins float and fake forces
    float closure = bendToClosure(glove.bend[i], cal[i]);
    float deg = ctl[i].update(closure, f, link_ok, dt);
    if (fabsf(deg - last_deg[i]) >= 1.0f || (deg == 0 && last_deg[i] != 0)) { servo[i].write((int)lroundf(fminf(OPEN[i] + deg, 180))); last_deg[i] = deg; }   // 1 deg deadband: sensor noise can't make it buzz
    out.force_cN[i] = (uint16_t)(f * 100);
  }
  float s6_goal = link_ok ? bendToClosure(glove.bend[0], cal[0]) * THUMB_ROT_DEG : 0;
  float s6_step = 120 * dt;                                  // 120 deg/s max, so the thumb never slams
  s6_cmd += s6_goal > s6_cmd ? fminf(s6_goal - s6_cmd, s6_step) : -fminf(s6_cmd - s6_goal, s6_step);
  servo[5].write(s6(s6_cmd));
  linkSend(out);
#else
  GlovePacket out = {MAGIC, seq++, {}};
  for (int i = 0; i < N_FINGERS; i++) out.bend[i] = smooth[i] = (smooth[i] * 3 + analogRead(SENSOR_PIN[i])) / 4;  // ~30 ms smoothing
  linkSend(out);
  if (linkRead(hand)) last_rx_ms = now;
  bool fresh = now - last_rx_ms < LINK_TIMEOUT_MS;
  for (int i = 0; i < N_FINGERS; i++) analogWrite(BUZZ_PIN[i], fresh ? hapticDuty(hand.force_cN[i] / 100.0f) : 0);
  if (CAL) { for (int i = 0; i < N_FINGERS; i++) { Serial.print(out.bend[i]); Serial.print(' '); } Serial.println(); }
#endif
}
