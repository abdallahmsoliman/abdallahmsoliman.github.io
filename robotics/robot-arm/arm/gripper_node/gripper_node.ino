// Gripper node: closes the parallel gripper (../../gripper) until the servo current shows contact.
//
// Wiring: servo D9 | ACS712-05B in the servo supply line, output to A0
// UART 9600 to the STM32: 'o' open, 'c' close. Answers 'O' open, 'H' holding, 'E' closed on nothing.
#include <Servo.h>

const int   US_OPEN = 1000, US_CLOSED = 1390;   // 35 deg of link travel
const int   STEP_US = 6;                        // every 10 ms: full stroke in 0.65 s
const float CONTACT_A = 0.55;                   // above the free-running current of the MG996R
const int   SQUEEZE_US = 25;                    // extra travel after contact sets the holding force
const int   RELAX_US = 12;

Servo servo;
int   pos = US_OPEN;
float zeroV = 2.5, current = 0;

float readVolts() { return analogRead(A0) * (5.0 / 1023.0); }

void sampleCurrent() {                          // 10 ms of samples, servo current is pulsed
  float s = 0;
  const uint32_t t0 = millis();
  uint16_t n = 0;
  while (millis() - t0 < 10) { s += readVolts(); ++n; }
  current += 0.3 * ((s / n - zeroV) / 0.185 - current);   // 185 mV/A
}

void openGripper() {
  while (pos > US_OPEN) { pos = max(US_OPEN, pos - 2 * STEP_US); servo.writeMicroseconds(pos); delay(10); }
  Serial.write('O');
}

void closeGripper() {
  uint8_t hits = 0, steps = 0;
  while (pos < US_CLOSED) {
    pos = min(US_CLOSED, pos + STEP_US);
    servo.writeMicroseconds(pos);
    sampleCurrent();
    if (++steps < 12) continue;                 // skip the inrush current at the start
    hits = current > CONTACT_A ? hits + 1 : 0;
    if (hits >= 3) {
      pos = min(US_CLOSED, pos + SQUEEZE_US);
      servo.writeMicroseconds(pos);
      delay(150);
      pos -= RELAX_US;                          // keeps hold with less heating
      servo.writeMicroseconds(pos);
      Serial.write('H');
      return;
    }
  }
  Serial.write('E');
}

void setup() {
  Serial.begin(9600);
  float s = 0;                                  // current sensor zero, servo not attached yet
  for (int i = 0; i < 200; ++i) { s += readVolts(); delay(1); }
  zeroV = s / 200;
  servo.writeMicroseconds(pos);
  servo.attach(9);
}

void loop() {
  if (!Serial.available()) return;
  const char c = Serial.read();
  if (c == 'o') openGripper();
  if (c == 'c') closeGripper();
}
