// Servo jog: a build-time tool for the hand board (ESP32-S3). Moves one servo at a time from the Serial Monitor.
// Board "ESP32S3 Dev Module", Serial Monitor at 115200 with "Newline".
// Type:  3 40  -> S3 to 40 deg     a 0  -> S1-S5 (the curl servos) to 0 deg     ? -> print all angles
// S6 (thumb swing, 0-40 deg only) moves only when you name it, e.g. 6 20. Every servo starts at 0 deg.
// S1-S6 match the labels on the forearm tray. Servo power comes from the 5 V supply, never the board's 5V pin.
#include "servo_ledc.h"   // not ESP32Servo: it mixes up channels on the S3

const bool S6_REVERSED = false;   // true if the thumb swung away from the fingers (palm section, step 10)

const int PIN[7] = {-1, 12, 13, 14, 15, 11, 16};   // S1 index, S2 middle, S3 ring, S4 little, S5 thumb curl, S6 thumb swing
Servo s[7];
int deg[7];

void put(int i, int d) {             // S6 always takes its logical angle, 0 = rest, 40 = across the palm
  deg[i] = d;
  s[i].write(i == 6 && S6_REVERSED ? 180 - d : d);
}

void setup() {
  Serial.begin(115200);
  for (int i = 1; i <= 6; i++) {           // one at a time: six starting together can trip the supply
    s[i].setPeriodHertz(50);
    s[i].attach(PIN[i], 500, 2400);
    put(i, 0);
    delay(150);
  }
  Serial.println("ready: '<servo 1-6> <deg>', 'a <deg>', '?'");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "?") {
    for (int i = 1; i <= 6; i++) { Serial.printf("S%d=%d  ", i, deg[i]); }
    Serial.println();
    return;
  }
  int sp = line.indexOf(' ');
  if (sp < 0) return;
  int d = constrain(line.substring(sp + 1).toInt(), 0, 180);
  if (line[0] == 'a') {
    for (int i = 1; i <= 5; i++) { put(i, d); delay(150); }   // never S6: past 40 deg the thumb hits the palm
  } else {
    int n = line.substring(0, sp).toInt();
    if (n < 1 || n > 6) return;
    if (n == 6) d = constrain(d, 0, 40);  // past 40 deg the thumb hits the palm
    put(n, d);
  }
  Serial.printf("ok %s\n", line.c_str());
}
