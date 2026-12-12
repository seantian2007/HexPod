// Stage 0: one servo on an Arduino Nano.
// Type a pulse width in microseconds (500-2500) in the Serial Monitor (115200 baud, "Newline").
// Wiring: servo signal -> D9, servo power from the bench supply, supply GND joined to Nano GND.
#include <Servo.h>

const int PIN = 9;
Servo servo;

void setup() {
  Serial.begin(115200);
  servo.attach(PIN, 500, 2500);   // default limits are 544-2400 us; widen them
  servo.writeMicroseconds(1500);  // start at center
  Serial.println("READY: type 500-2500");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  for (char c : line) {
    if (!isDigit(c)) { Serial.println("ERR not a number"); return; }
  }
  long us = line.toInt();
  if (us < 500 || us > 2500) { Serial.println("ERR out of range"); return; }
  servo.writeMicroseconds(us);
  Serial.print("OK ");
  Serial.println(us);
}
