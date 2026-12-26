#pragma once
#include "grid_map.hpp"
#include <vector>

struct PlanResult {
    bool found = false;
    double cost = 0;          // path length in cells
    int expanded = 0;         // closed nodes, to compare A* with Dijkstra
    std::vector<Cell> path;
};

enum class Heuristic { Zero, Octile };   // Zero turns A* into Dijkstra

PlanResult planAStar(const GridMap &map, Cell start, Cell goal, Heuristic h = Heuristic::Octile);

// Greedy line-of-sight shortcutting: removes the staircase from a grid path.
std::vector<Cell> smoothPath(const GridMap &map, const std::vector<Cell> &path);
double pathLength(const std::vector<Cell> &path);
