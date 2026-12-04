// ESP32 check: is this board alive, and is it the right one (ESP32-S3, 16 MB flash, 8 MB PSRAM)?
// Board "ESP32S3 Dev Module", Flash Size 16MB, PSRAM "OPI PSRAM". Upload through the USB-C port labelled UART/COM.
// Serial Monitor at 115200. Nothing else needs to be wired.
#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(1500);                                   // time to open the Serial Monitor
  Serial.printf("\nchip   %s rev %d, %d cores\n", ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores());
  Serial.printf("flash  %u MB   (want 16)\n", ESP.getFlashChipSize() / (1024 * 1024));
  Serial.printf("psram  %u MB   (want 8; 0 = PSRAM setting isn't OPI, or the board has none)\n", ESP.getPsramSize() / (1024 * 1024));
  uint64_t mac = ESP.getEfuseMac();               // write this on a sticker: the wireless link needs each board's MAC
  Serial.print("mac    ");
  for (int i = 0; i < 6; i++) Serial.printf("%02X%s", (uint8_t)(mac >> (8 * i)), i < 5 ? ":" : "\n");
}

void loop() {
  static int n = 0;
  Serial.printf("alive %d\n", n++);
#ifdef RGB_BUILTIN                                 // the on-board RGB LED cycles red, green, blue (some boards have none)
  const uint8_t c[3][3] = {{20, 0, 0}, {0, 20, 0}, {0, 0, 20}};
  rgbLedWrite(RGB_BUILTIN, c[n % 3][0], c[n % 3][1], c[n % 3][2]);
#endif
  delay(1000);
}
