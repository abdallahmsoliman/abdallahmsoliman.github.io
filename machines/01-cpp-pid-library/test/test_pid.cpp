#include "pid.hpp"
#include <cmath>
#include <cstdio>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("  FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

static pid_config_t base() { return {1, 0, 0, 0.01f, 0, 0, -1000, 1000}; }

static void proportional_only() {
    auto c = base(); c.kp = 2.5f;
    CHECK(near(Pid(c).update(4, 1), 7.5f, 1e-5f));
}
static void integral_ramps() {
    auto c = base(); c.kp = 0; c.ki = 3;
    Pid p(c); float u = 0;
    for (int i = 0; i <= 100; ++i) u = p.update(1, 0);
    CHECK(near(u, 3.0f, 1e-3f));               // 3 * 1 s
}
static void no_derivative_kick() {
    auto c = base(); c.kp = 0; c.kd = 5;
    Pid p(c); p.update(0, 1);
    CHECK(near(p.update(100, 1), 0, 1e-6f));   // setpoint step, measurement still
}
static void derivative_of_ramp() {
    auto c = base(); c.kp = 0; c.kd = 2; c.tau_d = 0.02f;
    Pid p(c); float u = 0;
    for (int i = 0; i < 200; ++i) u = p.update(0, 0.03f * i); // slope 3 /s
    CHECK(near(u, -6.0f, 1e-2f));
}
static void output_saturates() {
    auto c = base(); c.kp = 100; c.out_min = -12; c.out_max = 12;
    Pid p(c);
    CHECK(p.update(5, 0) == 12.0f);
    CHECK(p.update(-5, 0) == -12.0f);
}
static void reset_clears_state() {
    auto c = base(); c.ki = 10; Pid p(c);
    for (int i = 0; i < 50; ++i) p.update(1, 0);
    p.reset();
    CHECK(p.integral() == 0.0f);
}
// Plant: y' = (-y + u)/0.5, actuator limited to 1.5. Returns overshoot of a 0->1 step
static float overshoot(float kaw) {
    pid_config_t c{4, 8, 0, 0.01f, 0, kaw, -1.2f, 1.2f};
    Pid p(c); float y = 0, peak = 0;
    for (int i = 0; i < 1000; ++i) { y += 0.01f * (-y + p.update(1, y)) / 0.5f; peak = std::fmax(peak, y); }
    CHECK(near(y, 1, 0.01f));
    return peak - 1;
}
static void antiwindup_reduces_overshoot() {
    const float off = overshoot(0), on = overshoot(5);
    std::printf("  overshoot: no anti-windup %.1f %%, with %.1f %%\n", 100 * off, 100 * on);
    CHECK(on < 0.5f * off);
}

int main() {
    proportional_only(); integral_ramps(); no_derivative_kick(); derivative_of_ramp();
    output_saturates(); reset_clears_state(); antiwindup_reduces_overshoot();
    std::puts(failures ? "TESTS FAILED" : "all PID tests passed");
    return failures != 0;
}
