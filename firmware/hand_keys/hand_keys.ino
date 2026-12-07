// Hand keys: move any of the six servos from the keyboard with hand_keys.html, to check the build.
// Upload this, CLOSE the Serial Monitor, open hand_keys.html in Chrome, press Connect.
// Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled.
// Serial Monitor works too (Newline):  "S 1 40" = S1 to 40 deg,  "?" = print all angles.
#include "servo_ledc.h"   // not ESP32Servo: it mixes up channels on the S3

const int PIN[7] = {-1, 12, 13, 14, 15, 11, 16};          // S1 index, S2 middle, S3 ring, S4 pinky, S5 thumb curl, S6 thumb swing
const int MIN_DEG[7] = {0, 0, 0, 0, 0, 0, 83};            // thumb swing only moves 83-135 (hard stop is in servo_ledc.h)
const int MAX_DEG[7] = {0, 180, 180, 180, 180, 100, 135};          // thumb curl stops at 100 (fully closed)

Servo sv[7];
int deg[7];
char buf[32];
int len = 0;

void put(int i, int d) {
  deg[i] = constrain(d, MIN_DEG[i], MAX_DEG[i]);
  sv[i].write(deg[i]);
}

void report() { Serial.printf("A %d %d %d %d %d %d\n", deg[1], deg[2], deg[3], deg[4], deg[5], deg[6]); }

void setup() {
  Serial.begin(115200);
  for (int i = 1; i <= 6; i++) {          // one at a time: six starting together can trip the supply
    sv[i].setPeriodHertz(50);
    sv[i].attach(PIN[i], 500, 2500);
    put(i, MIN_DEG[i]);
    delay(150);
  }
  report();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (len < (int)sizeof(buf) - 1) buf[len++] = c; continue; }
    buf[len] = 0; len = 0;
    int i, d;
    if (sscanf(buf, "S %d %d", &i, &d) == 2 && i >= 1 && i <= 6) { put(i, d); report(); }
    else if (buf[0] == '?') report();
  }
}
