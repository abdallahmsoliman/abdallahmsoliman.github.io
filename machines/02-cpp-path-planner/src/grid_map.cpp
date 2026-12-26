#include "grid_map.hpp"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <stdexcept>

GridMap GridMap::load(const std::string &path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open map " + path);
    std::vector<std::string> rows;
    for (std::string line; std::getline(f, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) rows.push_back(line);
    }
    return parse(rows);
}

GridMap GridMap::parse(const std::vector<std::string> &rows) {
    if (rows.empty()) throw std::runtime_error("empty map");
    GridMap m;
    m.h_ = static_cast<int>(rows.size());
    m.w_ = static_cast<int>(rows[0].size());
    m.occ_.assign(static_cast<size_t>(m.w_) * m.h_, 0);
    for (int y = 0; y < m.h_; ++y) {
        if (static_cast<int>(rows[y].size()) != m.w_) throw std::runtime_error("map rows differ in length");
        for (int x = 0; x < m.w_; ++x) {
            const char c = rows[y][x];
            if (c == '#') m.occ_[m.index({x, y})] = 1;
            if (c == 'S') m.start_ = {x, y};
            if (c == 'G') m.goal_ = {x, y};
        }
    }
    if (m.start_.x < 0 || m.goal_.x < 0) throw std::runtime_error("map needs both S and G");
    return m;
}

GridMap GridMap::inflated(double radius) const {
    GridMap out = *this;
    const int r = static_cast<int>(std::ceil(radius));
    for (int y = 0; y < h_; ++y)
        for (int x = 0; x < w_; ++x) {
            if (!occ_[index({x, y})]) continue;
            for (int dy = -r; dy <= r; ++dy)
                for (int dx = -r; dx <= r; ++dx) {
                    const Cell n{x + dx, y + dy};
                    if (inside(n) && dx * dx + dy * dy <= radius * radius) out.occ_[index(n)] = 1;
                }
        }
    return out;
}

bool GridMap::lineFree(Cell a, Cell b) const {
    // Supercover traversal: also checks both cells when the line passes through a corner.
    int x = a.x, y = a.y;
    const int dx = std::abs(b.x - a.x), dy = std::abs(b.y - a.y);
    const int sx = b.x > a.x ? 1 : -1, sy = b.y > a.y ? 1 : -1;
    int ix = 0, iy = 0;
    if (occupied(a)) return false;
    while (ix < dx || iy < dy) {
        const int cmp = (1 + 2 * ix) * dy - (1 + 2 * iy) * dx;
        if (cmp == 0) {
            if (occupied({x + sx, y}) || occupied({x, y + sy})) return false;
            x += sx; y += sy; ++ix; ++iy;
        } else if (cmp < 0) { x += sx; ++ix; }
        else { y += sy; ++iy; }
        if (occupied({x, y})) return false;
    }
    return true;
}
