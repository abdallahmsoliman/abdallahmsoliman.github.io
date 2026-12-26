#include "planner.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

static void save(const std::string &file, const std::vector<Cell> &p) {
    std::ofstream f(file);
    f << "x,y\n";
    for (Cell c : p) f << c.x << ',' << c.y << '\n';
}

int main(int argc, char **argv) try {
    if (argc < 2) { std::cerr << "usage: planner <map.txt> [robot_radius_cells] [output_prefix]\n"; return 2; }
    const double radius = argc > 2 ? std::stod(argv[2]) : 0.0;
    const std::string prefix = argc > 3 ? argv[3] : "path";
    const GridMap raw = GridMap::load(argv[1]);
    const GridMap map = raw.inflated(radius);

    const auto t0 = std::chrono::steady_clock::now();
    const PlanResult a = planAStar(map, map.start(), map.goal());
    const auto t1 = std::chrono::steady_clock::now();
    const PlanResult d = planAStar(map, map.start(), map.goal(), Heuristic::Zero);
    if (!a.found) { std::cout << "no path\n"; return 1; }
    const auto s = smoothPath(map, a.path);
    std::cout << "map            " << map.width() << " x " << map.height() << ", robot radius " << radius << " cells\n"
              << "A* cost        " << a.cost << " cells, " << a.expanded << " nodes expanded, "
              << std::chrono::duration<double, std::micro>(t1 - t0).count() << " us\n"
              << "Dijkstra cost  " << d.cost << " cells, " << d.expanded << " nodes expanded\n"
              << "smoothed       " << pathLength(s) << " cells, " << s.size() << " waypoints\n";
    save(prefix + "_astar.csv", a.path);
    save(prefix + "_smooth.csv", s);
} catch (const std::exception &e) { std::cerr << "error: " << e.what() << '\n'; return 2; }
