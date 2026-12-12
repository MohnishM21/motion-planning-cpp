#pragma once
// A 3D world of axis-aligned boxes for a drone of radius r. The planners treat the drone as
// a point and the boxes as grown by r (a conservative stand-in for the exact Minkowski sum).

#include <cstdint>
#include <vector>

#include "mp/geometry.hpp"
#include "mp/grid.hpp"

namespace mp {

struct Box {
    Vec3 lo, hi;
};

class World3D {
public:
    static constexpr std::size_t dim = 3;
    World3D(const Vec3& lo, const Vec3& hi, std::vector<Box> boxes, double radius);

    // Region the drone's centre may occupy: the bounds shrunk by the radius.
    Vec3 lo() const { return free_lo_; }
    Vec3 hi() const { return free_hi_; }
    bool free(const Vec3& p) const;
    bool segment_free(const Vec3& a, const Vec3& b) const;
    double free_measure() const { return measure_; }
    // Distance from p to the nearest real (not grown) box surface, floor, ceiling or wall.
    double clearance(const Vec3& p) const;

    const std::vector<Box>& boxes() const { return boxes_; }
    double radius() const { return radius_; }
    Vec3 bounds_lo() const { return lo_; }
    Vec3 bounds_hi() const { return hi_; }

private:
    Vec3 lo_, hi_, free_lo_, free_hi_;
    std::vector<Box> boxes_, grown_;
    double radius_, measure_;
    // xy bins listing the grown boxes that overlap them (broad phase)
    double bin_;
    int nbx_, nby_;
    std::vector<std::vector<int>> bins_;
};

struct VoxelResult {
    bool found = false;
    double cost = 0.0;
    std::vector<Vec3> path;  // start, voxel centres, goal
    long expanded = 0;
    double build_ms = 0.0, search_ms = 0.0;
    long voxels = 0;
};

// A* on a voxel grid, 26-connected. A voxel is free when its whole cube misses every grown
// box, and a diagonal move also needs every voxel of the 2x2(x2) block it crosses to be free,
// so the segment between two voxel centres stays inside free cubes.
class VoxelPlanner {
public:
    VoxelPlanner(const World3D& world, double resolution);
    VoxelResult plan(const Vec3& start, const Vec3& goal);
    double build_ms() const { return build_ms_; }
    long voxels() const { return static_cast<long>(nx_) * ny_ * nz_; }

private:
    int id(int i, int j, int k) const { return (k * ny_ + j) * nx_ + i; }
    Vec3 centre(int id) const;
    int entry(const Vec3& p) const;  // free voxel near p whose centre p can reach in a straight line
    bool move_ok(int i, int j, int k, int di, int dj, int dk) const;
    bool open(int i, int j, int k) const {
        return i >= 0 && j >= 0 && k >= 0 && i < nx_ && j < ny_ && k < nz_ && open_[id(i, j, k)];
    }

    const World3D& world_;
    double res_;
    int nx_, ny_, nz_;
    std::vector<uint8_t> open_;
    double build_ms_ = 0.0;
};

}  // namespace mp
