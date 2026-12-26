#include "planner.hpp"
#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("  FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static PlanResult run(const GridMap &m, Heuristic h = Heuristic::Octile) { return planAStar(m, m.start(), m.goal(), h); }

int main() {
    // straight line and pure diagonal
    CHECK(std::fabs(run(GridMap::parse({"S...G"})).cost - 4) < 1e-9);
    CHECK(std::fabs(run(GridMap::parse({"S..", "...", "..G"})).cost - 2 * std::sqrt(2.0)) < 1e-9);
    // blocked
    CHECK(!run(GridMap::parse({"S#G"})).found);
    // diagonal gap between two walls must not be used
    CHECK(!run(GridMap::parse({"S#", "#G"})).found);
    // inflation closes a gap that is too narrow for the robot
    const GridMap gap = GridMap::parse({"..#..", "S...G", "..#.."});
    CHECK(run(gap).found);
    CHECK(!run(gap.inflated(1)).found);
    // bad input
    bool threw = false;
    try { GridMap::parse({"S.", "G"}); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw);
    // random maps: A* must match Dijkstra, paths must be collision free, smoothing never longer
    std::mt19937 rng(7);
    int solved = 0;
    for (int k = 0; k < 300; ++k) {
        std::vector<std::string> rows(25, std::string(25, '.'));
        for (auto &r : rows) for (auto &c : r) if (rng() % 100 < 28) c = '#';
        rows[0][0] = 'S'; rows[24][24] = 'G';
        const GridMap m = GridMap::parse(rows);
        const PlanResult a = run(m), d = run(m, Heuristic::Zero);
        CHECK(a.found == d.found);
        if (!a.found) continue;
        ++solved;
        CHECK(std::fabs(a.cost - d.cost) < 1e-9);
        CHECK(a.expanded <= d.expanded);
        CHECK(std::fabs(pathLength(a.path) - a.cost) < 1e-9);
        const auto s = smoothPath(m, a.path);
        CHECK(pathLength(s) <= a.cost + 1e-9);
        for (size_t i = 1; i < s.size(); ++i) CHECK(m.lineFree(s[i - 1], s[i]));
    }
    std::printf("  300 random maps, %d solvable\n", solved);
    std::puts(failures ? "TESTS FAILED" : "all planner tests passed");
    return failures != 0;
}
