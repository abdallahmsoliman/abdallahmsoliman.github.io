// Software-in-the-loop test: the firmware's balance.c against a nonlinear robot with noisy sensors.
//   sim run     writes a CSV with start, push and drive
//   sim test    pass/fail checks
extern "C" {
#include "../firmware/src/balance.h"
#include "../firmware/src/gains.h"
}
#include "plant_params.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

struct Robot {
    double x = 0, v = 0, th = 0, w = 0, push = 0, volts = 0, ax = 0, aw = 0;
    void step(double h) {
        const double rel = v / rw - w, tau = Kt / Rm * (volts - Ke * rel) - bm * rel - Tc * std::tanh(rel / 0.2);
        const double J2 = 2 * Jm, a = mb + 2 * mw + 2 * Iw / (rw * rw) + J2 / (rw * rw);
        const double b = mb * lc * std::cos(th) - J2 / rw, d = Ib + mb * lc * lc + J2;
        const double f1 = 2 * tau / rw + mb * lc * w * w * std::sin(th) + push;      // push acts at the centre of mass
        const double f2 = -2 * tau + mb * 9.80665 * lc * std::sin(th) + push * lc * std::cos(th);
        const double det = a * d - b * b;
        ax = (f1 * d - b * f2) / det; aw = (a * f2 - b * f1) / det;
        v += h * ax; w += h * aw; x += h * v; th += h * w;
    }
};

struct Sim {
    Robot r; balance_t b; std::mt19937 rng{5}; std::normal_distribution<double> n{0, 1};
    double t = 0, u_next = 0; long cnt = 0; double bias = 0.01, imu_h = 0.053;   // gyro bias left after calibration
    bool held = false;
    explicit Sim(double th0) { r.th = th0; balance_init(&b); cnt = counts(); }
    long counts() const { return std::lround(std::floor((r.x / rw - r.th) * 1320 / (2 * M_PI))); }
    void tick(double v_cmd) {
        // IMU sits 53 mm above the axle
        const double s = std::sin(r.th), c = std::cos(r.th);
        const double af = r.ax * c + imu_h * r.aw - 9.80665 * s, au = r.ax * s - imu_h * r.w * r.w + 9.80665 * c;
        const long now = counts();
        const double u = balance_step(&b, af + 0.08 * n(rng), au + 0.08 * n(rng), r.w + bias + 0.003 * n(rng), now - cnt, v_cmd);
        cnt = now;
        for (int i = 0; i < 50; ++i) {
            if (i == 5) r.volts = u;                                             // 0.5 ms from sample to PWM
            if (held) { r.w = r.v = 0; r.ax = r.aw = 0; } else r.step(CTRL_DT / 50);
        }
        t += CTRL_DT;
    }
    // hold upright by hand until armed, then let go
    void arm() { held = true; for (int i = 0; i < 110; ++i) tick(0); held = false; }
};

static bool recovers(double impulse) {
    Sim s(0.0); s.arm();
    for (int i = 0; i < 400; ++i) s.tick(0);
    s.r.push = impulse / 0.05; for (int i = 0; i < 10; ++i) s.tick(0); s.r.push = 0;
    for (int i = 0; i < 1000; ++i) s.tick(0);
    return s.b.armed && std::fabs(s.r.th) < 0.05;
}

int main(int argc, char **argv) {
    if (argc > 1 && !std::strcmp(argv[1], "run")) {
        Sim s(0.05); s.arm(); const double t0 = s.t;
        std::puts("t,pitch_deg,est_deg,pos_mm,ref_mm,volts,push_N");
        while (s.t - t0 < 12) {
            const double t = s.t - t0;
            s.r.push = t > 3 && t < 3.05 ? 8 : 0;                                // 0.4 N s
            s.tick(t > 6 && t < 9 ? 0.25 : 0);
            std::printf("%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.1f\n", t, s.r.th * 57.29578, s.b.kf.angle * 57.29578, s.b.pos * 1e3, s.b.pos_ref * 1e3, s.r.volts, s.r.push);
        }
        return 0;
    }
    int fail = 0;
    auto check = [&](bool ok, const char *what) { std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what); fail += !ok; };
    { Sim s(0.05); s.arm(); double rms = 0, e = 0;
      for (int i = 0; i < 2000; ++i) { s.tick(0); if (i >= 1000) { rms += s.r.th * s.r.th; e += std::pow(s.r.th - s.b.kf.angle, 2); } }
      std::printf("  standing: pitch RMS %.2f deg, estimate error RMS %.2f deg\n", 57.3 * std::sqrt(rms / 1000), 57.3 * std::sqrt(e / 1000));
      check(s.b.armed && std::sqrt(rms / 1000) < 0.03, "stands still for 10 s from a 3 deg start"); }
    { Sim s(0.6); s.held = true; for (int i = 0; i < 300; ++i) s.tick(0); check(!s.b.armed, "does not arm when tilted 34 deg"); }
    { Sim s(0); s.arm(); for (int i = 0; i < 200; ++i) s.tick(0); s.r.th = 1.0; s.b.kf.angle = 1.0f; s.tick(0); check(!s.b.armed && s.r.volts == 0, "cuts the motors after a fall"); }
    { Sim s(0); s.arm(); for (int i = 0; i < 1400; ++i) s.tick(0.25); double x0 = s.r.x; for (int i = 0; i < 400; ++i) s.tick(0.25);
      const double v = (s.r.x - x0) / 2; std::printf("  commanded 0.250 m/s, got %.3f m/s\n", v); check(std::fabs(v - 0.25) < 0.03, "tracks a speed command"); }
    double best = 0; for (double p = 0.05; p < 3; p += 0.05) { if (!recovers(p)) break; best = p; }
    std::printf("  largest push it recovers from: %.2f N s\n", best); check(best >= 0.4, "recovers from a 0.4 N s push");
    std::puts(fail ? "TESTS FAILED" : "all balancing tests passed");
    return fail != 0;
}
