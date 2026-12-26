// Writes a CSV comparing a saturated step with and without anti-windup.
#include "pid.hpp"
#include <cstdio>
int main() {
    pid_config_t c{4, 8, 0, 0.01f, 0, 0, -1.2f, 1.2f};
    Pid off(c); c.kaw = 5; Pid on(c);
    float y1 = 0, y2 = 0;
    std::puts("t,y_no_aw,y_aw,u_no_aw,u_aw");
    for (int i = 0; i < 600; ++i) {
        const float u1 = off.update(1, y1), u2 = on.update(1, y2);
        std::printf("%.2f,%.4f,%.4f,%.4f,%.4f\n", i * 0.01, y1, y2, u1, u2);
        y1 += 0.01f * (-y1 + u1) / 0.5f; y2 += 0.01f * (-y2 + u2) / 0.5f;
    }
}
