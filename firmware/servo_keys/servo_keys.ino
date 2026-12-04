// Servo keys: drive one servo from the keyboard.
// Upload this, CLOSE the Arduino Serial Monitor, then open servo_keys.html in Chrome and press Connect.
// Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled.
// Also works from the Serial Monitor (New Line): a / d = -5 / +5 deg, A / D = -1 / +1, c = 90, or type a number.
#include "servo_ledc.h"   // not ESP32Servo: it mixes up channels on the S3

const int SERVO_PIN = 14;      // orange wire. 14 is the pin next to 5V and G; change it if you move the wire

Servo sv;
int ang = 90;
String num;

void go(int a) {
  ang = constrain(a, 0, 180);
  sv.write(ang);
  Serial.printf("angle %d\n", ang);
}

void setup() {
  Serial.begin(115200);
  sv.setPeriodHertz(50);
  sv.attach(SERVO_PIN, 500, 2400);
  go(90);                       // starts in the middle so either arrow key has room
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') go(ang - 5);
    else if (c == 'd') go(ang + 5);
    else if (c == 'A') go(ang - 1);
    else if (c == 'D') go(ang + 1);
    else if (c == 'c') go(90);
    else if (c == '?') Serial.printf("angle %d\n", ang);
    else if (isDigit(c)) num += c;
    else if (c == '\n' || c == '\r') { if (num.length()) go(num.toInt()); num = ""; }
  }
}
