// Motor vibration monitor: MPU-6050 on the motor housing, 128-point FFT, unbalance alarm.
//
// Rotor unbalance shows up as a force at the rotation frequency (the "1x" line), so the sketch
// learns the healthy 1x amplitude at start-up and raises an alarm when it grows.
//
// Wiring: MPU-6050 SDA A4, SCL A5, VCC 3V3 | buzzer D8 | red LED D9 | green LED D10
#include <Wire.h>
#include "fft128.h"

const float    FS = 512.0;                 // sample rate [Hz], bin width 4 Hz
const uint32_t TS_US = 1953;               // 1/512 s
const float    MG_PER_LSB = 1000.0 / 8192; // +-4 g range
const uint8_t  BIN_LO = 5, BIN_HI = 30;    // search 20..120 Hz = 1200..7200 rpm
const uint8_t  LEARN_FRAMES = 12;
const float    ALARM_RATIO = 3.0;          // 1x amplitude relative to healthy
const float    MIN_BASE_MG = 5.0;          // do not alarm on noise if the baseline is tiny
const uint8_t  CONFIRM = 3;                // consecutive frames before switching state

const uint8_t PIN_BUZZER = 8, PIN_RED = 9, PIN_GREEN = 10;

int16_t re[FFT_N], im[FFT_N];
float   baseline = 0;
uint8_t learned = 0, streak = 0;
bool    alarm = false;

#ifdef SIM
// Synthetic housing vibration: 49 Hz rotation (2940 rpm), 2x line, noise. Unbalance added from frame 30.
uint32_t simN = 0;
uint16_t lfsr = 0xACE1;
bool readAccel(int16_t &z) {
  const float t = simN / FS;
  const float a1 = simN < 30UL * FFT_N ? 40.0 : 190.0;                  // mg
  for (uint8_t i = 0; i < 4; ++i) lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
  const float noise = ((int16_t)(lfsr & 0x3FF) - 512) / 512.0 * 25.0;
  const float ph = 6.2831853 * fmod(49.0 * t, 1.0);
  z = (int16_t)((1000 + a1 * sin(ph) + 12 * sin(2 * ph + 0.7) + noise) / MG_PER_LSB);
  ++simN;
  return true;
}
#else
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool readAccel(int16_t &z) {
  Wire.beginTransmission(0x68); Wire.write(0x3F);          // ACCEL_ZOUT_H
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x68, 2) != 2) return false;
  const uint8_t hi = Wire.read();
  z = (int16_t)((uint16_t)hi << 8 | Wire.read());
  return true;
}
#endif

bool acquire() {
  int32_t sum = 0;
  uint32_t next = micros();
  for (uint8_t i = 0; i < FFT_N; ++i) {
    if (!readAccel(re[i])) return false;
#ifndef SIM
    next += TS_US;
    while ((int32_t)(micros() - next) < 0) {}
#endif
    sum += re[i];
  }
  const int16_t mean = sum / FFT_N;                        // gravity and offset
  for (uint8_t i = 0; i < FFT_N; ++i) { re[i] -= mean; im[i] = 0; }
  (void)next;
  return true;
}

float powerAt(uint8_t k) { return (float)re[k] * re[k] + (float)im[k] * im[k]; }

void setAlarm(bool on) {
  alarm = on;
  digitalWrite(PIN_RED, on);
  digitalWrite(PIN_GREEN, !on);
  if (on) tone(PIN_BUZZER, 2000); else noTone(PIN_BUZZER);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_RED, OUTPUT); pinMode(PIN_GREEN, OUTPUT);
#ifndef SIM
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  // wake up, 188 Hz filter, +-4 g
  while (!(writeReg(0x6B, 0x01) && writeReg(0x1A, 0x01) && writeReg(0x1C, 0x08))) {
    Serial.println(F("MPU-6050 not found")); delay(500);
  }
#endif
  setAlarm(false);
  Serial.println(F("frame,freq_hz,amp_1x_mg,rms_mg,ratio,alarm"));
}

void loop() {
  static uint16_t frame = 0;
  if (!acquire()) { Serial.println(F("sensor read error")); delay(200); return; }

  float ms = 0;
  for (uint8_t i = 0; i < FFT_N; ++i) ms += (float)re[i] * re[i];
  const float rms = sqrt(ms / FFT_N) * MG_PER_LSB;

  hann128(re);
  for (uint8_t i = 0; i < FFT_N; ++i) re[i] *= 4;          // use more of the 16 bits (limit about 1 g)
  fft128(re, im);

  uint8_t pk = BIN_LO;
  for (uint8_t k = BIN_LO; k <= BIN_HI; ++k) if (powerAt(k) > powerAt(pk)) pk = k;
  // Hann spreads a tone over 3 bins: use their energy for amplitude, their centroid for frequency
  const float pl = powerAt(pk - 1), pc = powerAt(pk), pr = powerAt(pk + 1), ps = pl + pc + pr;
  const float freq = ps > 0 ? (pk + (pr - pl) / ps) * FS / FFT_N : 0;
  // Hann energy sum = A^2/4 * 3/8, then undo the factor 4
  const float amp = sqrt(ps * 32.0 / 3.0) / 4.0 * MG_PER_LSB;

  float ratio = 0;
  if (learned < LEARN_FRAMES) {
    baseline += amp / LEARN_FRAMES;
    ++learned;
  } else {
    ratio = amp / max(baseline, MIN_BASE_MG);
    const bool bad = alarm ? ratio > 0.8 * ALARM_RATIO : ratio > ALARM_RATIO;   // hysteresis
    streak = bad != alarm ? streak + 1 : 0;
    if (streak >= CONFIRM) { setAlarm(bad); streak = 0; }
  }
  Serial.print(frame++); Serial.print(',');
  Serial.print(freq, 1); Serial.print(',');
  Serial.print(amp, 1);  Serial.print(',');
  Serial.print(rms, 1);  Serial.print(',');
  Serial.print(ratio, 2); Serial.print(',');
  Serial.println(alarm);
#ifdef SIM
  if (frame == 50) { Serial.flush(); cli(); asm("sleep"); }
#endif
}
