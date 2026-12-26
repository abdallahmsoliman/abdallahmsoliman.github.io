# 2D path planner (C++17)

**Status:** finished, tested on a PC.

A* on an occupancy grid. Obstacles grow by the robot radius, diagonal moves cannot cut wall corners, and a line-of-sight pass removes the staircase shape.

![](results/path.png)

## Results

- Same path cost as Dijkstra on 300 random maps, 182 of them solvable
- 80 x 50 map: 563 nodes expanded, against 2175 for Dijkstra
- Smoothing shortens the path from 105.2 to 100.8 cells and leaves 10 waypoints

## Run

```
cmake -S . -B build && cmake --build build
./build/planner maps/workshop.txt 2 results/workshop
```
