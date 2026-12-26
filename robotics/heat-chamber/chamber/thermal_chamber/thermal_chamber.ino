// Closed-loop temperature chamber (small insulated box, 30..60 C).
//
// Heater: 12 V, 25 W cartridge via logic-level MOSFET on D5 (PWM)
// Fan:    12 V, 60 mm via MOSFET on D6 (PWM), used for cooling
// Sensor: 10k NTC (B3950) with 10k 1 % resistor to 5 V, on A0
// SAFETY: wire a 75 C thermal cutoff in series with the heater. The checks below are software only
//         and cannot help if the MOSFET fails short.
//
// pid.c / pid.h are copied from ../../pid-library.
#include "pid.h"

const uint8_t PIN_HEATER = 5, PIN_FAN = 6, PIN_NTC = A0;
const float DT = 0.5;                    // control period [s]
const float T_MAX = 70.0;
enum Fault : uint8_t { OK, SENSOR, OVERTEMP, RUNAWAY };

pid_ctrl_t pid;
float setpoint = 40.0;
Fault fault = OK;

#ifdef SIM
// Lumped model: heater block -> air -> walls -> room
float Th = 22, Ta = 22, Tw = 22, simHeat = 0, simFan = 0, simDoor = 0;
extern float simAdc;
void simStep() {
  const float P = simHeat * 25.0, room = 22.0;
  for (uint8_t i = 0; i < 5; ++i) {
    const float h = DT / 5;
    Th += h * (P - 0.9 * (Th - Ta)) / 25.0;
    Ta += h * (0.9 * (Th - Ta) - 0.8 * (Ta - Tw) - (0.6 * simFan + simDoor) * (Ta - room)) / 18.0;
    Tw += h * (0.8 * (Ta - Tw) - 0.35 * (Tw - room)) / 180.0;
  }
  const float r = 10000.0 * exp(3950.0 * (1.0 / (Ta + 273.15) - 1.0 / 298.15));
  simAdc = 1023.0 * r / (r + 10000.0);
}
float simAdc = 512;                      // updated once per step, exp() is slow on AVR
int readNtc() { return (int)(simAdc + random(1000) / 1000.0 - 0.5 + random(3) - 1 + 0.5); }
#else
int readNtc() { return analogRead(PIN_NTC); }
#endif

// Average 16 readings, then the B-parameter equation. NAN if the sensor is open or shorted.
float readTemperature() {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 16; ++i) sum += readNtc();
  const float adc = sum / 16.0;
  if (adc < 20 || adc > 1003) return NAN;
  const float r = 10000.0 * adc / (1023.0 - adc);
  return 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 3950.0) - 273.15;
}

// One signed output: positive heats, negative runs the fan.
void actuate(float u) {
  const float heat = u > 0 ? u : 0;
  const float fan = u < -0.05 ? -u : 0;  // fan does not start below about 5 %
  analogWrite(PIN_HEATER, (int)(heat * 255));
  analogWrite(PIN_FAN, (int)(fan * 255));
#ifdef SIM
  simHeat = heat; simFan = fan;
#endif
}

// Heater near full power for 60 s without the air warming by 1 C: sensor fell off or heater is dead.
bool runaway(float temp, float u) {
  static float tRef = 0; static uint16_t n = 0;
  if (u < 0.9) { n = 0; return false; }
  if (n == 0) tRef = temp;
  if (++n < (uint16_t)(60 / DT)) return false;
  const bool bad = temp - tRef < 1.0;
  n = 0;
  return bad;
}

void readCommand() {                     // "45.5\n" sets the temperature
  if (!Serial.available()) return;
  const float v = Serial.parseFloat();
  if (v >= 25 && v <= 60) setpoint = v;
  while (Serial.available()) Serial.read();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_HEATER, OUTPUT); pinMode(PIN_FAN, OUTPUT);
  actuate(0);
  const pid_config_t cfg = {0.12, 0.0012, 0.9, DT, 2.0, 0.02, -1.0, 1.0};
  pid_init(&pid, &cfg);
  Serial.println(F("t_s,setpoint,temp,output,fault"));
}

void loop() {
  static uint32_t next = millis(), k = 0;
#ifdef SIM
  simStep();
  if (k == 1800) setpoint = 50;          // 15 min
  simDoor = (k >= 3000 && k < 3040) ? 1.5 : 0;   // door open for 20 s at 25 min
  if (k == 3900) setpoint = 35;
  if (k == 5400) { Serial.flush(); cli(); asm("sleep"); }
#else
  while ((int32_t)(millis() - next) < 0) {}
  next += (uint32_t)(DT * 1000);
  readCommand();
#endif
  const float t = readTemperature();
  float u = 0;
  if (isnan(t)) fault = SENSOR;
  else if (t > T_MAX) fault = OVERTEMP;
  if (fault == OK) {
    u = pid_update(&pid, setpoint, t, 0);
    if (runaway(t, u)) { fault = RUNAWAY; u = 0; }
  }
  actuate(fault == OVERTEMP ? -1.0 : u); // faults latch until reset
  if (k % 4 == 0) {
    Serial.print(k * DT, 1); Serial.print(',');
    Serial.print(setpoint, 1); Serial.print(',');
    Serial.print(t, 2); Serial.print(',');
    Serial.print(u, 3); Serial.print(',');
    Serial.println(fault);
  }
  ++k; (void)next;
}
