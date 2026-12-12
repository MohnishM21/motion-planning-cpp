#include "check.hpp"
#include "mp/sampling.hpp"
#include "mp/world3d.hpp"

namespace {
// 6 x 4 x 3 m room with a wall at x = 3 that has a door of the given width centred at y = 2.
mp::World3D room(double door, double radius = 0.1) {
    const double y0 = 2.0 - door / 2, y1 = 2.0 + door / 2;
    std::vector<mp::Box> boxes{{{2.9, 0.0, 0.0}, {3.1, y0, 3.0}}, {{2.9, y1, 0.0}, {3.1, 4.0, 3.0}},
                               {{2.9, y0, 2.0}, {3.1, y1, 3.0}}};
    return mp::World3D({0, 0, 0}, {6, 4, 3}, boxes, radius);
}
}  // namespace

TEST(world_inflates_obstacles_by_the_radius) {
    const auto w = room(1.0);
    CHECK(w.free({1.0, 1.0, 1.0}));
    CHECK(!w.free({2.85, 1.0, 1.0}));  // within 0.1 m of the wall
    CHECK(!w.free({1.0, 1.0, 0.05}));  // too close to the floor
    CHECK(w.free({3.0, 2.0, 1.0}));    // middle of the door
    CHECK(!w.segment_free({1, 1, 1}, {5, 1, 1}));
    CHECK(w.segment_free({1, 2, 1}, {5, 2, 1}));
    CHECK_NEAR(w.clearance({2.5, 1.0, 1.0}), 0.4, 1e-12);
    CHECK_NEAR(w.clearance({3.0, 2.0, 1.0}), 0.5, 1e-12);
}

TEST(voxel_astar_needs_resolution_for_a_narrow_door) {
    const auto w = room(0.5);  // 0.3 m of free gap for the drone's centre
    const mp::Vec3 a{1, 2, 1}, b{5, 2, 1};
    mp::VoxelPlanner fine(w, 0.05);
    const auto r = fine.plan(a, b);
    CHECK(r.found);
    for (size_t i = 1; i < r.path.size(); ++i) CHECK(w.segment_free(r.path[i - 1], r.path[i]));
    CHECK(r.cost >= 4.0 - 1e-9);
    mp::VoxelPlanner coarse(w, 0.4);
    CHECK(!coarse.plan(a, b).found);
    mp::SamplingOptions opt;
    opt.step = 0.5;
    opt.time_ms = 2000;
    const auto c = mp::rrt_connect(w, a, b, opt);
    CHECK(c.found);
    const auto s = mp::shortcut(w, c.path);
    for (size_t i = 1; i < s.size(); ++i) CHECK(w.segment_free(s[i - 1], s[i]));
    CHECK(mp::path_cost<3>(s) <= c.cost + 1e-9);
}
