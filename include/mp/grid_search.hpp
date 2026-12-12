#pragma once
// Optimal and any-angle search on 8-connected grids: Dijkstra, (weighted) A*,
// Jump Point Search, Theta* and Lazy Theta*. Diagonal moves may not cut a blocked corner.

#include <cstdint>
#include <vector>

#include "mp/grid.hpp"

namespace mp {

struct SearchResult {
    bool found = false;
    double cost = 0.0;
    // Start to goal. Dijkstra and A*: every cell. JPS: jump points (expand_path fills the
    // runs between them). Theta*: the turning points of the any-angle path.
    std::vector<Cell> path;
    long expanded = 0;  // nodes taken off the open list and expanded
    long pushed = 0;    // open-list insertions
};

// Owns per-node scratch arrays sized to the grid; reuse one object for many queries.
class GridSearch {
public:
    explicit GridSearch(const Grid& grid);
    SearchResult dijkstra(Cell start, Cell goal) { return best_first(start, goal, 0.0); }
    SearchResult astar(Cell start, Cell goal, double weight = 1.0) { return best_first(start, goal, weight); }
    SearchResult jps(Cell start, Cell goal);
    SearchResult theta_star(Cell start, Cell goal);
    SearchResult lazy_theta_star(Cell start, Cell goal);
    long los_checks() const { return los_checks_; }  // line-of-sight tests in the last any-angle search

private:
    struct Entry {
        double f, g;
        int id;
    };
    void begin();
    void push(double f, double g, int id);
    Entry pop();
    double octile_to(int id, int goal) const;
    double euclid(int a, int b) const;
    int jump_straight(int id, int dx, int dy, int goal) const;
    int jump_diagonal(int id, int dx, int dy, int goal) const;
    SearchResult best_first(Cell start, Cell goal, double weight);
    SearchResult finish(int goal, long expanded, long pushed) const;

    const Grid& grid_;
    int stride_;
    std::vector<double> g_;
    std::vector<int> parent_;
    std::vector<uint32_t> seen_, closed_;
    uint32_t gen_ = 0;
    long los_checks_ = 0;
    std::vector<Entry> heap_;
};

std::vector<Cell> expand_path(const std::vector<Cell>& waypoints);  // fill straight and diagonal runs
bool valid_grid_path(const Grid& grid, const std::vector<Cell>& cells);   // unit 8-moves, no corner cutting
bool valid_any_angle_path(const Grid& grid, const std::vector<Cell>& points);  // centre-to-centre segments
double path_length(const std::vector<Cell>& points);                            // Euclidean, point to point

}  // namespace mp
