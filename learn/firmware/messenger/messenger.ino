// Messenger firmware for Build + Stages 0-6: the laptop does the math, the ESP32 only relays.
// Board: ESP32 Dev Module. Library: Adafruit PWM Servo Driver Library.
//
// Protocol (115200 baud, one line per frame):
//   "p0,p1,...,p17\n"  18 pulse widths in us, order R1 R2 R3 L1 L2 L3, each coxa femur tibia
//                      -> "OK" if all 18 are in 500-2500 (then the servos move), else "ERR"
//   "R\n"              relax every servo (no pulses) -> "RELAXED"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Measure these in Stage 0 (Nano timing the pulses). 25 MHz is the datasheet value.
const float OSC_LEFT_HZ = 25000000;
const float OSC_RIGHT_HZ = 25000000;

const int OE_LEFT = 19, OE_RIGHT = 26;   // output enable, active LOW
const int N = 18;
const int US_MIN = 500, US_MAX = 2500;

// PCA9685 channel of each servo, in protocol order. R legs on the right board, L legs on the left.
const uint8_t CH[N] = {10, 9, 8,  13, 14, 15,  7, 6, 5,     // R1 R2 R3 (0x41)
                       1, 2, 3,   5, 6, 7,     9, 8, 10};   // L1 L2 L3 (0x40)

Adafruit_PWMServoDriver left(0x40), right(0x41);
bool firstFrame = true;   // after reset or relax, switch servos on one at a time

uint16_t usToTicks(int us) {
  return (uint16_t)lround(us / (20000.0 / 4096));   // 50 Hz frame = 20000 us = 4096 ticks
}

Adafruit_PWMServoDriver &board(int i) { return i < 9 ? right : left; }

void relaxAll() {
  for (int i = 0; i < N; i++) board(i).setPWM(CH[i], 0, 4096);   // 4096 = fully off
  firstFrame = true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  left.begin();
  left.setOscillatorFrequency(OSC_LEFT_HZ);
  left.setPWMFreq(50);
  right.begin();
  right.setOscillatorFrequency(OSC_RIGHT_HZ);
  right.setPWMFreq(50);
  relaxAll();
  pinMode(OE_LEFT, OUTPUT);
  pinMode(OE_RIGHT, OUTPUT);
  digitalWrite(OE_LEFT, LOW);
  digitalWrite(OE_RIGHT, LOW);
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  if (line == "R") { relaxAll(); Serial.println("RELAXED"); return; }

  char buf[160];
  line.toCharArray(buf, sizeof(buf));
  int us[N];
  int n = 0;
  for (char *tok = strtok(buf, ","); tok != NULL; tok = strtok(NULL, ",")) {
    if (n == N) { Serial.println("ERR"); return; }   // too many values
    us[n++] = atoi(tok);
  }
  if (n != N) { Serial.println("ERR"); return; }
  for (int i = 0; i < N; i++) {
    if (us[i] < US_MIN || us[i] > US_MAX) { Serial.println("ERR"); return; }
  }
  // Whole frame checked: only now move anything.
  for (int i = 0; i < N; i++) {
    board(i).setPWM(CH[i], 0, usToTicks(us[i]));
    if (firstFrame) delay(50);   // spread the inrush current when every servo starts at once
  }
  firstFrame = false;
  Serial.println("OK");
}
