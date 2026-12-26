// Ball-on-plate balancer: 4-wire resistive touch panel, two MG996R servos, Arduino Uno, 50 Hz loop.
//
// Wiring: panel X+ A0, Y+ A1, X- A2, Y- A3 | servo X D9, servo Y D10 | separate 5-6 V servo supply
// Serial: "l" LQI, "p" PID, "c" circle, "0" centre
#include <Servo.h>
#include "gains.h"
#include "pid.h"

const uint8_t XP = A0, YP = A1, XM = A2, YM = A3;
const float PANEL_W = 0.184, PANEL_H = 0.142;       // active area [m]
const float LINK_RATIO = 70.0 / 20.0;               // servo angle / plate angle (arm 70 mm, horn 20 mm)
const int   TRIM_X = 0, TRIM_Y = 0;                 // [us], level the plate with these
const uint8_t LOST_LIMIT = 15;                      // samples without contact before levelling the plate

struct Axis {
  float pos = 0, vel = 0, angle = 0, integ = 0, cmd = 0, ref = 0, refV = 0, refA = 0;
  pid_ctrl_t pid;
};
Axis ax[2];
Servo servo[2];
bool useLqi = true, circle = false;
uint8_t lost = 255;

#ifdef SIM
// Ball simulation: same model as matlab/design.m plus a plate that is not level
float bx[2] = {0.06, -0.04}, bv[2] = {0, 0}, pa[2] = {0, 0};
const float level[2] = {0.0087, -0.005};
void simStep() {
  for (uint8_t a = 0; a < 2; ++a)
    for (uint8_t i = 0; i < 4; ++i) {
      const float h = DT / 4;
      pa[a] += h / TAU_SERVO * (ax[a].cmd - pa[a]);
      bv[a] += h * 5.0 / 7.0 * 9.81 * sin(pa[a] + level[a]);
      bx[a] += h * bv[a];
    }
}
bool readBall(float &x, float &y) {
  x = bx[0] + (random(7) - 3) * 1e-4; y = bx[1] + (random(7) - 3) * 1e-4;
  return true;
}
#else
int median3(uint8_t pin) {
  int a = analogRead(pin), b = analogRead(pin), c = analogRead(pin);
  return max(min(a, b), min(max(a, b), c));
}
// Drive one layer as a voltage divider, read the other as a probe
int readLayer(uint8_t hi, uint8_t lo, uint8_t probe, uint8_t idle) {
  pinMode(probe, INPUT); pinMode(idle, INPUT);
  pinMode(hi, OUTPUT); pinMode(lo, OUTPUT);
  digitalWrite(hi, HIGH); digitalWrite(lo, LOW);
  delayMicroseconds(150);                            // panel capacitance
  return median3(probe);
}
bool touched() {
  pinMode(XP, INPUT_PULLUP); pinMode(XM, INPUT); pinMode(YP, INPUT);
  pinMode(YM, OUTPUT); digitalWrite(YM, LOW);
  delayMicroseconds(200);
  const bool t = analogRead(XP) < 600;               // ball pulls X layer towards Y layer (low)
  digitalWrite(XP, LOW);
  return t;
}
bool readBall(float &x, float &y) {
  if (!touched()) return false;
  const int rx = readLayer(XP, XM, YP, YM), ry = readLayer(YP, YM, XP, XM);
  // usable ADC range of the panel, measure yours at the corners
  x = ((rx - 90) / (930.0 - 90) - 0.5) * PANEL_W;
  y = ((ry - 110) / (910.0 - 110) - 0.5) * PANEL_H;
  return true;
}
#endif

void control(Axis &a, float meas) {
  a.vel += 0.4 * ((meas - a.pos) / DT - a.vel);
  a.pos = meas;
  if (useLqi) {
    const float u = -K_X * (a.pos - a.ref) - K_V * (a.vel - a.refV) - K_A * a.angle + a.integ
                    + (1 + K_A) * a.refA / (5.0 / 7.0 * 9.81);     // plate angle the path needs
    a.cmd = constrain(u, -A_MAX, A_MAX);
    if (a.cmd == u) a.integ += DT * K_I * (a.ref - a.pos);   // conditional integration
  } else {
    a.cmd = pid_update(&a.pid, a.ref, a.pos, 0);
  }
  a.angle += DT / TAU_SERVO * (a.cmd - a.angle);     // model of the servo lag, not measured
}

void resetAxes() {
  for (uint8_t i = 0; i < 2; ++i) { ax[i].integ = ax[i].vel = ax[i].cmd = 0; pid_reset(&ax[i].pid); }
}

void setup() {
  Serial.begin(115200);
  servo[0].attach(9, 900, 2100);
  servo[1].attach(10, 900, 2100);
  const pid_config_t c = {PID_KP, PID_KI, PID_KD, DT, 0.03, 2.0, -A_MAX, A_MAX};
  pid_init(&ax[0].pid, &c); pid_init(&ax[1].pid, &c);
  Serial.println(F("t_s,ref_x,ref_y,x_mm,y_mm,ax_deg,ay_deg"));
}

void loop() {
  static uint32_t next = micros(), k = 0;
#ifdef SIM
  simStep();
  if (k == 250) circle = true;                       // centre for 5 s, then a circle
  if (k == 900) { Serial.flush(); cli(); asm("sleep"); }
#else
  while ((int32_t)(micros() - next) < 0) {}
  next += (uint32_t)(DT * 1e6);
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'l' || c == 'p') { useLqi = c == 'l'; resetAxes(); }
    if (c == 'c') circle = true;
    if (c == '0') circle = false;
  }
#endif
  const float w = 1.6 * k * DT;                      // 3.9 s per lap, 30 mm radius
  ax[0].ref = circle ? 0.03 * cos(w) : 0;
  ax[1].ref = circle ? 0.03 * sin(w) : 0;
  ax[0].refV = -1.6 * ax[1].ref;  ax[1].refV = 1.6 * ax[0].ref;
  ax[0].refA = -2.56 * ax[0].ref; ax[1].refA = -2.56 * ax[1].ref;

  float x, y;
  if (readBall(x, y)) {
    if (lost >= LOST_LIMIT) { resetAxes(); ax[0].pos = x; ax[1].pos = y; }  // ball was put back
    lost = 0;
    control(ax[0], x); control(ax[1], y);
  } else if (lost < LOST_LIMIT && ++lost == LOST_LIMIT) {
    resetAxes();                                     // ball gone: plate level
  }
  servo[0].writeMicroseconds(1500 + TRIM_X + (int)(ax[0].cmd * LINK_RATIO * 636.6));  // 1000 us per 90 deg
  servo[1].writeMicroseconds(1500 + TRIM_Y + (int)(ax[1].cmd * LINK_RATIO * 636.6));

  if (k % 2 == 0) {
    Serial.print(k * DT, 2);              Serial.print(',');
    Serial.print(ax[0].ref * 1000, 1);    Serial.print(',');
    Serial.print(ax[1].ref * 1000, 1);    Serial.print(',');
    Serial.print(ax[0].pos * 1000, 1);    Serial.print(',');
    Serial.print(ax[1].pos * 1000, 1);    Serial.print(',');
    Serial.print(ax[0].cmd * 57.296, 2);  Serial.print(',');
    Serial.println(ax[1].cmd * 57.296, 2);
  }
  ++k; (void)next;
}
