// PC tests for arm_kin.c. "test_arm traj" writes the pick and place trajectory that matlab/arm_study.m plots.
extern "C" {
#include "../firmware/src/arm_kin.h"
#include "../firmware/src/demo_points.h"
}
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("  FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)
static float dist(pose_t a, pose_t b) { return std::sqrt((a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y) + (a.z-b.z)*(a.z-b.z)); }

int main(int argc, char **argv) {
    if (argc > 1 && !std::strcmp(argv[1], "traj")) {
        const float down = -1.5708f, *a = demo_pick, *b = demo_drop;
        const pose_t way[] = {{a[0],a[1],a[2]+DEMO_LIFT,down},{a[0],a[1],a[2],down},{a[0],a[1],a[2]+DEMO_LIFT,down},
                              {b[0],b[1],b[2]+DEMO_LIFT,down},{b[0],b[1],b[2],down},{b[0],b[1],b[2]+DEMO_LIFT,down}};
        float q[4] = {0, 1.5708f, -1.9199f, -0.5236f}, to[4], out[4], t0 = 0; const float home[4] = {q[0], q[1], q[2], q[3]};
        std::puts("t,q1,q2,q3,q4");
        for (int k = 0; k < 7; ++k) {
            if (k < 6) { if (arm_ik(&way[k], to) != IK_OK) return 1; } else std::memcpy(to, home, sizeof to);
            traj_t tr; traj_plan(&tr, q, to, 1.6f, 5.0f);
            for (int i = 0; i < std::ceil(tr.T / 0.02f); ++i) { traj_eval(&tr, i * 0.02f, out); std::printf("%.3f,%.5f,%.5f,%.5f,%.5f\n", t0 + i * 0.02f, out[0], out[1], out[2], out[3]); }
            t0 += std::ceil(tr.T / 0.02f) * 0.02f; std::memcpy(q, to, sizeof q);
        }
        return 0;
    }
    // against the MATLAB DH model
    float q[4], r[4]; pose_t p, ref; int rows = 0; float worst = 0;
    if (FILE *f = std::fopen("dh_reference.csv", "r")) {
        while (std::fscanf(f, "%f,%f,%f,%f,%f,%f,%f,%f", q, q+1, q+2, q+3, &ref.x, &ref.y, &ref.z, &ref.pitch) == 8) {
            arm_fk(q, &p); worst = std::fmax(worst, dist(p, ref)); ++rows;
        }
        std::fclose(f);
    }
    std::printf("  %d poses against MATLAB DH model, largest difference %.4f mm\n", rows, worst);
    CHECK(rows == 200 && worst < 0.01f);
    // FK(IK(p)) = p over the joint range
    std::mt19937 g(3); std::uniform_real_distribution<float> u(0, 1); int solved = 0; worst = 0;
    for (int n = 0; n < 20000; ++n) {
        for (int i = 0; i < 4; ++i) q[i] = arm_qmin[i] + u(g) * (arm_qmax[i] - arm_qmin[i]);
        arm_fk(q, &p);
        const float rad = p.x * std::cos(q[0]) + p.y * std::sin(q[0]);
        const ik_status_t s = arm_ik(&p, r);
        if (rad > 1) CHECK(s == IK_OK);              // in front of the base every generated pose must be solved
        if (s != IK_OK) continue;
        pose_t b; arm_fk(r, &b); worst = std::fmax(worst, dist(p, b)); ++solved;
    }
    std::printf("  %d IK round trips, largest error %.4f mm\n", solved, worst);
    CHECK(worst < 0.05f);
    for (const float *d : {demo_pick, demo_drop}) for (float l : {0.0f, DEMO_LIFT}) { const pose_t w{d[0], d[1], d[2] + l, -1.5708f}; CHECK(arm_ik(&w, q) == IK_OK); }
    const pose_t far_{500, 0, 100, 0}, low{100, 0, -200, 1.0f};
    CHECK(arm_ik(&far_, q) == IK_UNREACHABLE); CHECK(arm_ik(&low, q) != IK_OK);
    // trajectory limits
    const float a[4] = {0, 0, 0, 0}, b[4] = {1.2f, 0.8f, -1.5f, 0.1f}; traj_t t; traj_plan(&t, a, b, 1.6f, 5.0f);
    float prev[4] = {0}, vp[4] = {0}, vm = 0, am = 0; const float h = 1e-3f;
    for (float x = h; x < t.T; x += h) { traj_eval(&t, x, q); for (int i = 0; i < 4; ++i) { const float v = (q[i]-prev[i])/h; vm = std::fmax(vm, std::fabs(v)); if (x > 5*h) am = std::fmax(am, std::fabs(v-vp[i])/h); vp[i] = v; prev[i] = q[i]; } }
    CHECK(vm <= 1.61f); CHECK(am <= 5.5f); CHECK(traj_eval(&t, t.T, q) == 1 && std::fabs(q[2] + 1.5f) < 1e-6f);
    std::puts(failures ? "TESTS FAILED" : "all arm tests passed"); return failures != 0;
}
