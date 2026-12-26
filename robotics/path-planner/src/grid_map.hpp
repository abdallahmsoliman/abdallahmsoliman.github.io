#pragma once
#include <string>
#include <vector>

struct Cell {
    int x, y;
    bool operator==(const Cell &o) const { return x == o.x && y == o.y; }
};

// Occupancy grid. Text format: '#' wall, '.' free, 'S' start, 'G' goal.
class GridMap {
public:
    static GridMap load(const std::string &path);
    static GridMap parse(const std::vector<std::string> &rows);

    int width() const { return w_; }
    int height() const { return h_; }
    bool inside(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < w_ && c.y < h_; }
    bool occupied(Cell c) const { return !inside(c) || occ_[index(c)]; }
    int index(Cell c) const { return c.y * w_ + c.x; }
    Cell start() const { return start_; }
    Cell goal() const { return goal_; }

    // Grow obstacles by the robot radius (in cells) so the robot can be planned as a point.
    GridMap inflated(double radius) const;
    // True if the straight segment a-b touches no occupied cell.
    bool lineFree(Cell a, Cell b) const;

private:
    int w_ = 0, h_ = 0;
    std::vector<char> occ_;
    Cell start_{-1, -1}, goal_{-1, -1};
};
