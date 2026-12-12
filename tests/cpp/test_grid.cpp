#include <cstdio>
#include <fstream>

#include "check.hpp"
#include "mp/grid_search.hpp"
#include "util.hpp"

TEST(astar_matches_octile_distance_on_an_empty_grid) {
    mp::Grid g(30, 20, std::vector<uint8_t>(600, 0));
    mp::GridSearch s(g);
    std::mt19937 rng(1);
    for (int i = 0; i < 50; ++i) {
        const mp::Cell a = random_free(g, rng), b = random_free(g, rng);
        CHECK_NEAR(s.astar(a, b).cost, mp::octile(a, b), 1e-9);
        CHECK_NEAR(s.jps(a, b).cost, mp::octile(a, b), 1e-9);
        CHECK_NEAR(s.theta_star(a, b).cost, mp::euclidean(a, b), 1e-9);  // everything is in sight
        CHECK_NEAR(s.lazy_theta_star(a, b).cost, mp::euclidean(a, b), 1e-9);
    }
}

TEST(diagonal_moves_never_cut_a_blocked_corner) {
    auto g = grid_from({".@", "@."});
    mp::GridSearch s(g);
    CHECK(!s.astar({0, 0}, {1, 1}).found);
    CHECK(!s.jps({0, 0}, {1, 1}).found);
    CHECK(!s.theta_star({0, 0}, {1, 1}).found);
    CHECK(!mp::line_of_sight(g, {0, 0}, {1, 1}));
    auto h = grid_from({"..", "@."});
    mp::GridSearch t(h);
    CHECK_NEAR(t.astar({0, 0}, {1, 1}).cost, 2.0, 1e-12);
    CHECK_NEAR(t.jps({0, 0}, {1, 1}).cost, 2.0, 1e-12);
}

TEST(segment_through_a_vertex_needs_both_side_cells) {
    auto g = grid_from({"..", ".."});
    CHECK(mp::segment_free(g, 0.5, 0.5, 1.5, 1.5));
    auto h = grid_from({".@", ".."});
    CHECK(!mp::segment_free(h, 0.5, 0.5, 1.5, 1.5));
    CHECK(mp::segment_free(h, 0.2, 0.5, 0.9, 1.8));  // stays in the left column
}

TEST(all_searches_agree_on_random_grids) {
    std::mt19937 rng(7);
    int solved = 0;
    for (int trial = 0; trial < 400; ++trial) {
        const auto g = random_grid(48, 32, 0.12 + 0.25 * (trial % 4) / 3.0, rng);
        mp::GridSearch s(g);
        const mp::Cell a = random_free(g, rng), b = random_free(g, rng);
        const auto d = s.dijkstra(a, b), as = s.astar(a, b), j = s.jps(a, b), w = s.astar(a, b, 2.0),
                   th = s.theta_star(a, b), lz = s.lazy_theta_star(a, b);
        CHECK(d.found == as.found && as.found == j.found && j.found == w.found && w.found == th.found);
        CHECK(lz.found == d.found);
        if (!d.found) continue;
        ++solved;
        CHECK_NEAR(as.cost, d.cost, 1e-9);
        CHECK_NEAR(j.cost, d.cost, 1e-9);
        CHECK(valid_grid_path(g, as.path));
        CHECK(valid_grid_path(g, mp::expand_path(j.path)));
        CHECK_NEAR(mp::path_length(as.path), as.cost, 1e-9);
        CHECK(w.cost <= 2.0 * d.cost + 1e-9);
        CHECK(valid_grid_path(g, w.path));
        CHECK(th.cost <= d.cost + 1e-9);
        CHECK(th.cost >= mp::euclidean(a, b) - 1e-9);
        CHECK(valid_any_angle_path(g, th.path));
        CHECK_NEAR(mp::path_length(th.path), th.cost, 1e-9);
        CHECK(valid_any_angle_path(g, lz.path));
        CHECK_NEAR(mp::path_length(lz.path), lz.cost, 1e-9);
        CHECK(lz.cost <= d.cost + 1e-9);
        CHECK(j.expanded <= as.expanded);
        CHECK(as.expanded <= d.expanded);
    }
    CHECK(solved > 150);
}

TEST(movingai_files_parse) {
    const char* map = "mp_test_tmp.map";
    const char* scen = "mp_test_tmp.map.scen";
    {
        std::ofstream m(map);
        // the T and @ cells block the middle row and corners cannot be cut: 0,1 -> 0,0 -> ... -> 3,1
        m << "type octile\nheight 3\nwidth 4\nmap\n....\n.@T.\n....\n";
        std::ofstream s(scen);
        s << "version 1\n0\tmp_test_tmp.map\t4\t3\t0\t1\t3\t1\t5.00000000\n";
    }
    const auto g = mp::Grid::load_movingai(map);
    CHECK(g.width() == 4 && g.height() == 3);
    CHECK(g.free(0, 1) && !g.free(1, 1) && !g.free(2, 1) && g.free(3, 1));
    const auto sc = mp::load_scenarios(scen);
    CHECK(sc.size() == 1);
    mp::GridSearch s(g);
    CHECK_NEAR(s.astar(sc[0].start, sc[0].goal).cost, sc[0].optimal, 1e-6);
    std::remove(map);
    std::remove(scen);
}
