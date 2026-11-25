// Sensor bring-up test: INA260 #1 (0x44) + LSM6DSOX IMU (0x6A).
// No libraries needed: talks to the chip registers directly over I2C.
// Servos stay relaxed (both PCA9685 OE pins HIGH). Serial monitor at 115200.
#include <Wire.h>

const int OE_LEFT = 19, OE_RIGHT = 26;
const uint8_t INA = 0x44, IMU = 0x6A;

// ---- small I2C helpers ----
bool write8(uint8_t dev, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(dev); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool write16be(uint8_t dev, uint8_t reg, uint16_t v) {     // INA260 is big-endian
  Wire.beginTransmission(dev); Wire.write(reg); Wire.write(v >> 8); Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}
bool readN(uint8_t dev, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(dev); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;      // repeated start
  if (Wire.requestFrom(dev, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
uint16_t read16be(uint8_t dev, uint8_t reg) {
  uint8_t b[2] = {0, 0};
  readN(dev, reg, b, 2);
  return (uint16_t)(b[0] << 8 | b[1]);
}

bool ina_ok = false, imu_ok = false;

// Look for both chips and set them up. Called at start and again every 2 s while one is missing.
void detect() {
  Wire.beginTransmission(INA);
  uint8_t ina_ack = Wire.endTransmission();
  Wire.beginTransmission(IMU);
  uint8_t imu_ack = Wire.endTransmission();
  Serial.printf("ack (0 = answered): INA260 %u, IMU %u\n", ina_ack, imu_ack);

  // INA260: ID registers, then average 16 samples (~35 ms per reading, plenty for 10 Hz)
  uint16_t mfg = read16be(INA, 0xFE), die = read16be(INA, 0xFF);
  ina_ok = (mfg == 0x5449);                                // "TI"
  Serial.printf("INA260 @0x%02X: manufacturer 0x%04X die 0x%04X -> %s\n",
                INA, mfg, die, ina_ok ? "OK" : "NOT FOUND (expect 0x5449)");
  if (ina_ok) write16be(INA, 0x00, 0x6527);                // AVG=16, 1.1 ms conversions, continuous

  // LSM6DSOX: WHO_AM_I must be 0x6C
  uint8_t who = 0;
  bool got = readN(IMU, 0x0F, &who, 1);
  imu_ok = (who == 0x6C);
  Serial.printf("LSM6DSOX @0x%02X: read %s, WHO_AM_I 0x%02X -> %s\n",
                IMU, got ? "ok" : "FAILED", who, imu_ok ? "OK" : "NOT FOUND (expect 0x6C)");
  if (imu_ok) {
    write8(IMU, 0x12, 0x44);   // CTRL3_C: block data update + auto-increment address
    write8(IMU, 0x10, 0x48);   // CTRL1_XL: accel 104 Hz, +-4 g
    write8(IMU, 0x11, 0x44);   // CTRL2_G:  gyro  104 Hz, +-500 dps
  }
  Serial.println("\n   I_mA     V_bus    P_W  |  gx_dps  gy_dps  gz_dps |  ax_ms2  ay_ms2  az_ms2");
}

void setup() {
  pinMode(OE_LEFT, OUTPUT);  digitalWrite(OE_LEFT, HIGH);
  pinMode(OE_RIGHT, OUTPUT); digitalWrite(OE_RIGHT, HIGH);
  Serial.begin(115200);
  delay(500);
  Wire.begin(21, 22);
  Wire.setClock(100000);        // slow and safe while testing

  delay(2000);                 // time to open the serial monitor before the first report
  detect();
}

uint32_t last_detect = 0;

void loop() {
  if ((!ina_ok || !imu_ok) && millis() - last_detect > 2000) {
    last_detect = millis();
    detect();                                              // try again until both answer
  }
  float i_ma = NAN, v = NAN, p = NAN;
  if (ina_ok) {
    i_ma = (int16_t)read16be(INA, 0x01) * 1.25f;           // 1.25 mA per bit, signed
    v    = read16be(INA, 0x02) * 1.25e-3f;                 // 1.25 mV per bit
    p    = read16be(INA, 0x03) * 10e-3f;                   // 10 mW per bit
  }
  float g[3] = {NAN, NAN, NAN}, a[3] = {NAN, NAN, NAN};
  uint8_t b[12];
  if (imu_ok && readN(IMU, 0x22, b, 12)) {                 // gyro x,y,z then accel x,y,z
    for (int k = 0; k < 3; k++) {
      int16_t rg = (int16_t)(b[2 * k + 1] << 8 | b[2 * k]);        // little-endian
      int16_t ra = (int16_t)(b[6 + 2 * k + 1] << 8 | b[6 + 2 * k]);
      g[k] = rg * 17.50e-3f;                               // 17.50 mdps per bit at +-500 dps
      a[k] = ra * 0.122e-3f * 9.80665f;                    // 0.122 mg per bit at +-4 g
    }
  }
  Serial.printf("%8.1f %8.3f %6.2f  | %7.2f %7.2f %7.2f | %7.2f %7.2f %7.2f\n",
                i_ma, v, p, g[0], g[1], g[2], a[0], a[1], a[2]);
  delay(100);
}
