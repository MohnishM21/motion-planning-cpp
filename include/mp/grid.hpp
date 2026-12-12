#pragma once
// 2D occupancy grids and the Moving AI benchmark formats.

#include <cstdint>
#include <string>
#include <vector>

namespace mp {

struct Cell {
    int x = 0, y = 0;
    bool operator==(const Cell& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Cell& o) const { return !(*this == o); }
};

// Cell (x, y) covers the square [x, x+1) x [y, y+1). Storage carries a one-cell
// blocked border, so neighbour lookups by padded index never leave the array.
class Grid {
public:
    Grid() = default;
    Grid(int width, int height, const std::vector<uint8_t>& blocked);  // row-major, nonzero = blocked
    static Grid load_movingai(const std::string& path);                // '.', 'G', 'S' passable

    int width() const { return w_; }
    int height() const { return h_; }
    int stride() const { return w_ + 2; }
    int size() const { return (w_ + 2) * (h_ + 2); }
    int id(int x, int y) const { return (y + 1) * (w_ + 2) + (x + 1); }   // valid for -1 <= x <= w, -1 <= y <= h
    int id(Cell c) const { return id(c.x, c.y); }
    Cell cell(int id) const { return {id % (w_ + 2) - 1, id / (w_ + 2) - 1}; }
    bool open(int id) const { return open_[id] != 0; }
    bool free(int x, int y) const { return x >= 0 && y >= 0 && x < w_ && y < h_ && open_[id(x, y)]; }
    bool free(Cell c) const { return free(c.x, c.y); }
    long free_count() const;

private:
    int w_ = 0, h_ = 0;
    std::vector<uint8_t> open_;
};

// One line of a Moving AI .scen file. `optimal` is the published shortest path length for
// 8-connected moves (diagonal cost sqrt 2) where a diagonal may not cut a blocked corner.
struct Scenario {
    int bucket = 0;
    std::string map;
    Cell start, goal;
    double optimal = 0.0;
};
std::vector<Scenario> load_scenarios(const std::string& path);

double octile(Cell a, Cell b);
double euclidean(Cell a, Cell b);

// Is the straight segment from (x0, y0) to (x1, y1) (cell units) clear of blocked cells?
// Conservative: where the segment passes exactly through a grid vertex, both cells that
// meet it only at that corner must also be free, which matches the no-corner-cutting rule.
bool segment_free(const Grid& grid, double x0, double y0, double x1, double y1);
inline bool line_of_sight(const Grid& grid, Cell a, Cell b) {
    return segment_free(grid, a.x + 0.5, a.y + 0.5, b.x + 0.5, b.y + 0.5);
}

}  // namespace mp
