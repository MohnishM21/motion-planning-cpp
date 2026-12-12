#pragma once
// The continuous plane over a Grid, as a configuration space for the sampling planners:
// a point is free when the cell under it is free.

#include "mp/geometry.hpp"
#include "mp/grid.hpp"

namespace mp {

struct GridSpace {
    static constexpr std::size_t dim = 2;
    const Grid& grid;
    Vec2 lo() const { return {0.0, 0.0}; }
    Vec2 hi() const { return {static_cast<double>(grid.width()), static_cast<double>(grid.height())}; }
    bool free(const Vec2& p) const {
        return p[0] >= 0 && p[1] >= 0 && grid.free(static_cast<int>(p[0]), static_cast<int>(p[1]));
    }
    bool segment_free(const Vec2& a, const Vec2& b) const { return mp::segment_free(grid, a[0], a[1], b[0], b[1]); }
    double free_measure() const { return static_cast<double>(grid.free_count()); }
};

}  // namespace mp
