#include "planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace {
const double kSqrt2 = std::sqrt(2.0);

double octile(Cell a, Cell b) {
    const int dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y);
    return std::max(dx, dy) + (kSqrt2 - 1) * std::min(dx, dy);
}
struct Node {
    double f, g;
    Cell c;
    bool operator>(const Node &o) const { return f > o.f || (f == o.f && g < o.g); }
};
}  // namespace

PlanResult planAStar(const GridMap &map, Cell start, Cell goal, Heuristic h) {
    PlanResult res;
    if (map.occupied(start) || map.occupied(goal)) return res;
    const size_t n = static_cast<size_t>(map.width()) * map.height();
    std::vector<double> g(n, std::numeric_limits<double>::infinity());
    std::vector<int> parent(n, -1);
    std::vector<char> closed(n, 0);
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    auto heur = [&](Cell c) { return h == Heuristic::Zero ? 0.0 : octile(c, goal); };

    g[map.index(start)] = 0;
    open.push({heur(start), 0, start});
    while (!open.empty()) {
        const Cell c = open.top().c;
        open.pop();
        const int ci = map.index(c);
        if (closed[ci]) continue;       // stale queue entry
        closed[ci] = 1;
        ++res.expanded;
        if (c == goal) { res.found = true; break; }
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                if (!dx && !dy) continue;
                const Cell nb{c.x + dx, c.y + dy};
                if (map.occupied(nb)) continue;
                // no squeezing diagonally between or around wall corners
                if (dx && dy && (map.occupied({c.x + dx, c.y}) || map.occupied({c.x, c.y + dy}))) continue;
                const double ng = g[ci] + (dx && dy ? kSqrt2 : 1.0);
                const int ni = map.index(nb);
                if (ng < g[ni] - 1e-12) {
                    g[ni] = ng;
                    parent[ni] = ci;
                    open.push({ng + heur(nb), ng, nb});
                }
            }
    }
    if (!res.found) return res;
    res.cost = g[map.index(goal)];
    for (int i = map.index(goal); i != -1; i = parent[i]) res.path.push_back({i % map.width(), i / map.width()});
    std::reverse(res.path.begin(), res.path.end());
    return res;
}

std::vector<Cell> smoothPath(const GridMap &map, const std::vector<Cell> &path) {
    if (path.size() < 3) return path;
    std::vector<Cell> out{path.front()};
    size_t i = 0;
    while (i + 1 < path.size()) {
        size_t j = path.size() - 1;
        while (j > i + 1 && !map.lineFree(path[i], path[j])) --j;
        out.push_back(path[j]);
        i = j;
    }
    return out;
}

double pathLength(const std::vector<Cell> &p) {
    double s = 0;
    for (size_t i = 1; i < p.size(); ++i) s += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
    return s;
}
