#include "mp/capi.h"

#include <chrono>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "mp/grid_search.hpp"
#include "mp/grid_space.hpp"
#include "mp/sampling.hpp"
#include "mp/trajectory.hpp"
#include "mp/world3d.hpp"

namespace {

thread_local std::string g_error;

struct GridHandle {
    mp::Grid grid;
    std::unique_ptr<mp::GridSearch> search;
    explicit GridHandle(mp::Grid g) : grid(std::move(g)), search(new mp::GridSearch(grid)) {}
};

template <class F>
int guarded(F&& f) {
    try {
        return f();
    } catch (const std::exception& e) {
        g_error = e.what();
    } catch (...) {
        g_error = "unknown error";
    }
    return -2;
}

template <std::size_t D>
int emit(const mp::SamplingResult<D>& r, double* pts, int max_pts, double* trace, int max_trace, double* stats) {
    int nt = 0;
    for (const auto& tp : r.trace) {
        if (nt >= max_trace) break;
        trace[3 * nt] = tp.time_ms;
        trace[3 * nt + 1] = static_cast<double>(tp.iteration);
        trace[3 * nt + 2] = tp.cost;
        ++nt;
    }
    const double s[7] = {r.found ? r.cost : -1.0, r.first_time_ms, r.found ? r.first_cost : -1.0,
                         static_cast<double>(r.iterations), static_cast<double>(r.nodes), r.time_ms,
                         static_cast<double>(nt)};
    for (int i = 0; i < 7; ++i) stats[i] = s[i];
    if (!r.found) return -1;
    const int n = static_cast<int>(r.path.size());
    for (int i = 0; i < n && i < max_pts; ++i)
        for (std::size_t k = 0; k < D; ++k) pts[D * i + k] = r.path[i][k];
    return n;
}

template <class Space, std::size_t D = Space::dim>
mp::SamplingResult<D> run_sampler(const Space& space, int algo, const mp::Vec<D>& s, const mp::Vec<D>& g,
                                  const mp::SamplingOptions& opt) {
    switch (algo) {
        case 0: return mp::rrt(space, s, g, opt);
        case 1: return mp::rrt_connect(space, s, g, opt);
        case 2: return mp::rrt_star(space, s, g, opt);
        default: {
            mp::SamplingOptions o = opt;
            o.informed = true;
            return mp::rrt_star(space, s, g, o);
        }
    }
}

}  // namespace

extern "C" {

const char* mp_last_error(void) { return g_error.c_str(); }

void* mp_grid_new(int width, int height, const uint8_t* blocked) {
    try {
        std::vector<uint8_t> b(blocked, blocked + static_cast<size_t>(width) * height);
        return new GridHandle(mp::Grid(width, height, b));
    } catch (const std::exception& e) {
        g_error = e.what();
        return nullptr;
    }
}

void* mp_grid_load(const char* path) {
    try {
        return new GridHandle(mp::Grid::load_movingai(path));
    } catch (const std::exception& e) {
        g_error = e.what();
        return nullptr;
    }
}

void mp_grid_delete(void* grid) { delete static_cast<GridHandle*>(grid); }

void mp_grid_shape(void* grid, int* width, int* height) {
    const auto& g = static_cast<GridHandle*>(grid)->grid;
    *width = g.width();
    *height = g.height();
}

void mp_grid_blocked(void* grid, uint8_t* out) {
    const auto& g = static_cast<GridHandle*>(grid)->grid;
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) out[static_cast<size_t>(y) * g.width() + x] = !g.free(x, y);
}

int mp_grid_search(void* grid, int algo, double weight, int sx, int sy, int gx, int gy, int* xy, int max_pts,
                   double* stats) {
    return guarded([&] {
        auto* h = static_cast<GridHandle*>(grid);
        const mp::Cell s{sx, sy}, t{gx, gy};
        const auto t0 = std::chrono::steady_clock::now();
        mp::SearchResult r;
        switch (algo) {
            case 0: r = h->search->dijkstra(s, t); break;
            case 1: r = h->search->astar(s, t); break;
            case 2: r = h->search->astar(s, t, weight); break;
            case 3: r = h->search->jps(s, t); break;
            case 4: r = h->search->theta_star(s, t); break;
            case 5: r = h->search->lazy_theta_star(s, t); break;
            default: throw std::invalid_argument("unknown search algorithm");
        }
        stats[3] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        stats[0] = r.found ? r.cost : -1.0;
        stats[1] = static_cast<double>(r.expanded);
        stats[2] = static_cast<double>(r.pushed);
        stats[4] = static_cast<double>(algo >= 4 ? h->search->los_checks() : 0);
        if (!r.found) return -1;
        const int n = static_cast<int>(r.path.size());
        for (int i = 0; i < n && i < max_pts; ++i) xy[2 * i] = r.path[i].x, xy[2 * i + 1] = r.path[i].y;
        return n;
    });
}

int mp_grid_sample(void* grid, int algo, const double* start, const double* goal, double step, double time_ms,
                   long max_iterations, unsigned seed, double* pts, int max_pts, double* trace, int max_trace,
                   double* stats) {
    return guarded([&] {
        mp::GridSpace space{static_cast<GridHandle*>(grid)->grid};
        mp::SamplingOptions opt;
        opt.step = step;
        opt.time_ms = time_ms;
        opt.max_iterations = max_iterations;
        opt.seed = seed;
        auto r = run_sampler(space, algo, mp::Vec2{start[0], start[1]}, mp::Vec2{goal[0], goal[1]}, opt);
        return emit<2>(r, pts, max_pts, trace, max_trace, stats);
    });
}

int mp_grid_shortcut(void* grid, int n, const double* pts, double* out, double* time_ms) {
    return guarded([&] {
        const mp::GridSpace space{static_cast<GridHandle*>(grid)->grid};
        std::vector<mp::Vec2> path;
        for (int i = 0; i < n; ++i) path.push_back({pts[2 * i], pts[2 * i + 1]});
        const auto t0 = std::chrono::steady_clock::now();
        const auto s = mp::shortcut(space, path);
        *time_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        for (size_t i = 0; i < s.size(); ++i) out[2 * i] = s[i][0], out[2 * i + 1] = s[i][1];
        return static_cast<int>(s.size());
    });
}

void* mp_world_new(const double* lo, const double* hi, int n_boxes, const double* boxes, double radius) {
    try {
        std::vector<mp::Box> b;
        for (int i = 0; i < n_boxes; ++i) {
            const double* q = boxes + 6 * i;
            b.push_back({{q[0], q[1], q[2]}, {q[3], q[4], q[5]}});
        }
        return new mp::World3D({lo[0], lo[1], lo[2]}, {hi[0], hi[1], hi[2]}, b, radius);
    } catch (const std::exception& e) {
        g_error = e.what();
        return nullptr;
    }
}

void mp_world_delete(void* world) { delete static_cast<mp::World3D*>(world); }

void mp_world_query(void* world, int n, const double* pts, uint8_t* free_out, double* clearance_out) {
    const auto* w = static_cast<mp::World3D*>(world);
    for (int i = 0; i < n; ++i) {
        const mp::Vec3 p{pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]};
        if (free_out) free_out[i] = w->free(p);
        if (clearance_out) clearance_out[i] = w->clearance(p);
    }
}

int mp_world_segment_free(void* world, const double* a, const double* b) {
    return static_cast<mp::World3D*>(world)->segment_free({a[0], a[1], a[2]}, {b[0], b[1], b[2]});
}

int mp_world_plan(void* world, int algo, double param, double time_ms, long max_iterations, unsigned seed,
                  const double* start,
                  const double* goal, double* pts, int max_pts, double* trace, int max_trace, double* stats) {
    return guarded([&] {
        const auto& w = *static_cast<mp::World3D*>(world);
        const mp::Vec3 s{start[0], start[1], start[2]}, g{goal[0], goal[1], goal[2]};
        if (algo == 0) {
            mp::VoxelPlanner planner(w, param);
            const auto r = planner.plan(s, g);
            const double st[5] = {r.found ? r.cost : -1.0, static_cast<double>(r.expanded), r.build_ms,
                                  r.search_ms, static_cast<double>(r.voxels)};
            for (int i = 0; i < 5; ++i) stats[i] = st[i];
            if (!r.found) return -1;
            const int n = static_cast<int>(r.path.size());
            for (int i = 0; i < n && i < max_pts; ++i)
                for (int k = 0; k < 3; ++k) pts[3 * i + k] = r.path[i][k];
            return n;
        }
        mp::SamplingOptions opt;
        opt.step = param;
        opt.time_ms = time_ms;
        opt.max_iterations = max_iterations;
        opt.seed = seed;
        auto r = run_sampler(w, algo - 1, s, g, opt);
        return emit<3>(r, pts, max_pts, trace, max_trace, stats);
    });
}

int mp_world_shortcut(void* world, int n, const double* pts, double* out) {
    return guarded([&] {
        std::vector<mp::Vec3> path;
        for (int i = 0; i < n; ++i) path.push_back({pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]});
        const auto s = mp::shortcut(*static_cast<mp::World3D*>(world), path);
        for (size_t i = 0; i < s.size(); ++i)
            for (int k = 0; k < 3; ++k) out[3 * i + k] = s[i][k];
        return static_cast<int>(s.size());
    });
}

static void copy_coeffs(const mp::PolyTrajectory& t, double* coeffs) {
    const int N = 2 * t.k;
    for (size_t s = 0; s < t.coeffs.size(); ++s)
        for (int a = 0; a < 3; ++a)
            for (int j = 0; j < N; ++j) coeffs[(s * 3 + a) * N + j] = t.coeffs[s][a][j];
}

int mp_min_derivative(int n_wp, const double* wp, const double* durations, int k, double* coeffs) {
    return guarded([&] {
        std::vector<mp::Vec3> w;
        for (int i = 0; i < n_wp; ++i) w.push_back({wp[3 * i], wp[3 * i + 1], wp[3 * i + 2]});
        const auto t = mp::min_derivative(w, std::vector<double>(durations, durations + n_wp - 1), k);
        copy_coeffs(t, coeffs);
        return n_wp - 1;
    });
}

int mp_plan_trajectory(void* world, int n_wp, const double* wp, int k, double v_max, double a_max, int max_insertions,
                       double* wp_out, int max_wp, double* durations, double* coeffs, int* insertions) {
    return guarded([&] {
        std::vector<mp::Vec3> w;
        for (int i = 0; i < n_wp; ++i) w.push_back({wp[3 * i], wp[3 * i + 1], wp[3 * i + 2]});
        const auto plan = mp::plan_trajectory(*static_cast<mp::World3D*>(world), w, k, v_max, a_max,
                                              std::min(max_insertions, max_wp - n_wp));
        const int n = static_cast<int>(plan.waypoints.size());
        for (int i = 0; i < n; ++i)
            for (int a = 0; a < 3; ++a) wp_out[3 * i + a] = plan.waypoints[i][a];
        for (int s = 0; s + 1 < n; ++s) durations[s] = plan.traj.durations[s];
        copy_coeffs(plan.traj, coeffs);
        *insertions = plan.insertions;
        return plan.collision_free ? n : -1;
    });
}

}  // extern "C"
