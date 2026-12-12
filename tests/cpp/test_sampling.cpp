#include "check.hpp"
#include "mp/grid_space.hpp"
#include "mp/sampling.hpp"
#include "util.hpp"

namespace {
// 60 x 40 room split by a wall at x = 30 with a 4-cell gap at the top.
mp::Grid walled() {
    std::vector<std::string> rows(40, std::string(60, '.'));
    for (int y = 4; y < 40; ++y) rows[y][30] = '@';
    return grid_from(rows);
}

template <class R>
bool path_ok(const mp::GridSpace& sp, const R& r, const mp::Vec2& a, const mp::Vec2& b) {
    if (!r.found || r.path.front() != a || r.path.back() != b) return false;
    for (size_t i = 1; i < r.path.size(); ++i)
        if (!sp.segment_free(r.path[i - 1], r.path[i])) return false;
    return std::abs(mp::path_cost<2>(r.path) - r.cost) < 1e-9;
}
}  // namespace

TEST(rrt_and_rrt_connect_find_valid_paths) {
    const auto g = walled();
    const mp::GridSpace sp{g};
    const mp::Vec2 a{5.5, 30.5}, b{55.5, 30.5};
    for (unsigned seed = 1; seed <= 10; ++seed) {
        mp::SamplingOptions opt;
        opt.step = 3.0;
        opt.seed = seed;
        CHECK(path_ok(sp, mp::rrt(sp, a, b, opt), a, b));
        CHECK(path_ok(sp, mp::rrt_connect(sp, a, b, opt), a, b));
    }
}

TEST(rrt_star_cost_only_improves) {
    const auto g = walled();
    const mp::GridSpace sp{g};
    const mp::Vec2 a{5.5, 30.5}, b{55.5, 30.5};
    for (bool informed : {false, true}) {
        mp::SamplingOptions opt;
        opt.step = 3.0;
        opt.max_iterations = 20000;
        opt.time_ms = 1e9;
        opt.informed = informed;
        const auto r = mp::rrt_star(sp, a, b, opt);
        CHECK(path_ok(sp, r, a, b));
        CHECK(r.cost <= r.first_cost + 1e-9);
        for (size_t i = 1; i < r.trace.size(); ++i) CHECK(r.trace[i].cost < r.trace[i - 1].cost);
        // through the gap: (5.5,30.5) -> (30,4) -> (31,4) -> (55.5,30.5) is a lower bound
        const double lb = std::hypot(24.5, 26.5) + 1.0 + std::hypot(24.5, 26.5);
        CHECK(r.cost >= lb - 1e-9);
        CHECK(r.cost < 1.05 * lb);
    }
}

TEST(informed_samples_stay_in_the_ellipse) {
    const mp::Vec3 a{0, 0, 0}, b{3, 4, 0};
    const mp::detail::Ellipse<3> e(a, b);
    std::mt19937_64 rng(3);
    for (int i = 0; i < 20000; ++i) {
        const auto p = e.sample(6.0, rng);
        CHECK(mp::dist<3>(p, a) + mp::dist<3>(p, b) <= 6.0 + 1e-9);
    }
}

TEST(bucket_index_matches_brute_force) {
    std::mt19937_64 rng(5);
    const mp::Vec2 lo{0, 0}, hi{100, 50};
    mp::NearIndex<2> idx(lo, hi, 3.0);
    std::vector<mp::Vec2> pts;
    for (int i = 0; i < 2000; ++i) {
        pts.push_back(mp::detail::uniform_box<2>(lo, hi, rng));
        idx.insert(i, pts.back());
    }
    std::vector<int> near;
    for (int q = 0; q < 300; ++q) {
        const auto x = mp::detail::uniform_box<2>(lo, hi, rng);
        int best = 0;
        for (int i = 1; i < 2000; ++i)
            if (mp::dist<2>(pts[i], x) < mp::dist<2>(pts[best], x)) best = i;
        CHECK(idx.nearest(x, pts) == best);
        idx.within(x, 4.0, pts, near);
        int count = 0;
        for (int i = 0; i < 2000; ++i) count += mp::dist<2>(pts[i], x) <= 4.0;
        CHECK(static_cast<int>(near.size()) == count);
    }
}

TEST(bucket_index_finds_a_far_away_small_cluster) {
    const mp::Vec2 lo{0, 0}, hi{1000, 1000};
    mp::NearIndex<2> idx(lo, hi, 2.0);
    std::vector<mp::Vec2> pts{{990, 990}, {995, 991}, {993, 999}};
    for (int i = 0; i < 3; ++i) idx.insert(i, pts[i]);
    CHECK(idx.nearest({1, 1}, pts) == 0);
    CHECK(idx.nearest({999, 999}, pts) == 2);
}
