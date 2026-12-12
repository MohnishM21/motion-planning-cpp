#include "check.hpp"
#include "mp/trajectory.hpp"

namespace {
std::vector<mp::Vec3> zigzag() { return {{0, 0, 1}, {1, 0.5, 1.2}, {2, -0.3, 1.0}, {3, 0.4, 1.5}, {4.5, 0, 1}}; }
std::vector<double> times() { return {1.0, 0.8, 1.3, 1.1}; }
}  // namespace

TEST(rest_to_rest_single_segment_matches_closed_form) {
    // min jerk: 10 t^3 - 15 t^4 + 6 t^5; min snap: 35 t^4 - 84 t^5 + 70 t^6 - 20 t^7
    const auto j = mp::min_derivative({{0, 0, 0}, {1, 2, 3}}, {2.0}, 3);
    const double cj[6] = {0, 0, 0, 10, -15, 6};
    for (int i = 0; i < 6; ++i) CHECK_NEAR(j.coeffs[0][0][i], cj[i], 1e-9);
    const auto s = mp::min_derivative({{0, 0, 0}, {1, 2, 3}}, {2.0}, 4);
    const double cs[8] = {0, 0, 0, 0, 35, -84, 70, -20};
    for (int i = 0; i < 8; ++i) CHECK_NEAR(s.coeffs[0][2][i], 3.0 * cs[i], 1e-8);
}

TEST(trajectory_hits_waypoints_and_starts_and_ends_at_rest) {
    for (int k = 2; k <= 4; ++k) {
        const auto t = mp::min_derivative(zigzag(), times(), k);
        double T = 0.0;
        for (size_t i = 0; i < zigzag().size(); ++i) {
            const auto p = t.eval(T);
            for (int a = 0; a < 3; ++a) CHECK_NEAR(p[a], zigzag()[i][a], 1e-9);
            if (i < times().size()) T += times()[i];
        }
        for (int r = 1; r < k; ++r) {
            CHECK_NEAR(mp::norm<3>(t.eval(0.0, r)), 0.0, 1e-8);
            CHECK_NEAR(mp::norm<3>(t.eval(t.duration(), r)), 0.0, 1e-8);
        }
    }
}

TEST(optimum_is_smooth_up_to_derivative_2k_minus_2) {
    for (int k = 2; k <= 4; ++k) {
        const auto t = mp::min_derivative(zigzag(), times(), k);
        double T = 0.0;
        for (size_t s = 0; s + 1 < times().size(); ++s) {
            T += times()[s];
            for (int r = 1; r <= 2 * k - 2; ++r) {
                const auto before = t.eval(T - 1e-9, r), after = t.eval(T + 1e-9, r);
                const double scale = 1.0 + mp::norm<3>(before);
                CHECK(mp::dist<3>(before, after) / scale < 1e-4);
            }
            // one order higher is generally discontinuous
            const auto b = t.eval(T - 1e-9, 2 * k - 1), a = t.eval(T + 1e-9, 2 * k - 1);
            CHECK(mp::dist<3>(b, a) > 1e-3);
        }
    }
}

TEST(splitting_at_a_point_on_the_optimum_keeps_the_cost) {
    const auto t = mp::min_derivative(zigzag(), times(), 4);
    auto wp = zigzag();
    auto T = times();
    const mp::Vec3 mid = t.eval(1.0 + 0.3);  // 0.3 s into the second segment
    wp.insert(wp.begin() + 2, mid);
    T = {1.0, 0.3, 0.5, 1.3, 1.1};
    const auto u = mp::min_derivative(wp, T, 4);
    CHECK_NEAR(u.cost(), t.cost(), 1e-6 * t.cost());
    wp[2][1] += 0.05;  // move it off the optimum: strictly worse
    CHECK(mp::min_derivative(wp, T, 4).cost() > t.cost() * (1 + 1e-6));
}

TEST(time_scaling_divides_speed_and_acceleration) {
    auto t = mp::min_derivative(zigzag(), times(), 4);
    const double v = t.peak(1, 0.001), a = t.peak(2, 0.001);
    t.scale_time(2.0);
    CHECK_NEAR(t.peak(1, 0.002), v / 2.0, 1e-3 * v);
    CHECK_NEAR(t.peak(2, 0.002), a / 4.0, 1e-3 * a);
}

TEST(planned_trajectory_is_collision_free_and_within_limits) {
    std::vector<mp::Box> boxes{{{2.9, 0.0, 0.0}, {3.1, 1.6, 3.0}}, {{2.9, 2.4, 0.0}, {3.1, 4.0, 3.0}}};
    const mp::World3D w({0, 0, 0}, {6, 4, 3}, boxes, 0.15);
    // corner path through the door; the smooth curve swings wide unless midpoints are added
    const std::vector<mp::Vec3> wp{{1.0, 0.5, 1.0}, {2.7, 2.0, 1.0}, {3.3, 2.0, 1.0}, {5.0, 3.5, 1.0}};
    const auto plan = mp::plan_trajectory(w, wp, 4, 1.5, 3.0);
    CHECK(plan.collision_free);
    CHECK(mp::first_collision(w, plan.traj, 0.001) < 0);
    CHECK(plan.traj.peak(1, 0.001) <= 1.5 * 1.01);
    CHECK(plan.traj.peak(2, 0.001) <= 3.0 * 1.01);
}
