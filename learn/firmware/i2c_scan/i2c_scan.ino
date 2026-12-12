// Lists every I2C address that answers. Expected on the Macaroon board: 0x40 (left PCA9685),
// 0x41 (right PCA9685) and 0x70 (the PCA9685 all-call address). Stage 8 adds 0x44 and 0x6A.
#include <Wire.h>

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin();
  Serial.println("Scanning...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X\n", addr);
      found++;
    }
  }
  Serial.printf("%d device(s)\n", found);
}

void loop() {}
