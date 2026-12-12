#pragma once
// Sampling-based planners, templated on the configuration space:
// RRT (LaValle 1998), RRT-Connect (Kuffner & LaValle 2000), RRT* (Karaman & Frazzoli 2011)
// and Informed RRT* (Gammell et al. 2014).
//
// A Space provides: static constexpr std::size_t dim; Vec<dim> lo(), hi() (sampling box);
// bool free(p); bool segment_free(a, b); double free_measure() (volume of free space).

#include <algorithm>
#include <cstddef>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

#include "mp/geometry.hpp"

namespace mp {

struct SamplingOptions {
    double step = 1.0;           // longest edge added when steering (eta)
    double goal_bias = 0.05;     // probability of sampling the goal itself
    double time_ms = 1000.0;     // wall-clock budget
    long max_iterations = 0;     // 0 = no limit
    double rewire_factor = 1.1;  // RRT* radius over its theoretical minimum
    bool informed = false;       // RRT*: sample the informed ellipse once a solution exists
    unsigned seed = 1;
};

struct TracePoint {
    double time_ms;
    long iteration;
    double cost;
};

template <std::size_t D>
struct SamplingResult {
    bool found = false;
    double cost = std::numeric_limits<double>::infinity();
    std::vector<Vec<D>> path;
    long iterations = 0;
    long nodes = 0;
    double first_time_ms = -1.0;
    double first_cost = std::numeric_limits<double>::infinity();
    double time_ms = 0.0;
    std::vector<TracePoint> trace;  // every improvement of the best cost
};

class Stopwatch {
public:
    Stopwatch() : t0_(std::chrono::steady_clock::now()) {}
    double ms() const {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_).count();
    }

private:
    std::chrono::steady_clock::time_point t0_;
};

// Uniform bucket grid for nearest-neighbour and radius queries. A nearest query searches
// rings of buckets outwards; when the rings would visit more buckets than there are points
// (a small tree far from the query, as in RRT-Connect's connect step) it scans the points.
template <std::size_t D>
class NearIndex {
public:
    NearIndex(const Vec<D>& lo, const Vec<D>& hi, double cell) : lo_(lo), cell_(cell) {
        size_t total = 1;
        for (std::size_t k = 0; k < D; ++k) {
            n_[k] = std::max(1, static_cast<int>(std::ceil((hi[k] - lo[k]) / cell)));
            total *= static_cast<size_t>(n_[k]);
        }
        buckets_.resize(total);
    }
    void insert(int id, const Vec<D>& p) {
        buckets_[index(coords(p))].push_back(id);
        ids_.push_back(id);
    }

    int nearest(const Vec<D>& q, const std::vector<Vec<D>>& pts) const {
        const auto c = coords(q);
        int best = -1;
        double best_d2 = std::numeric_limits<double>::infinity();
        auto consider = [&](int id) {
            double d2 = 0;
            for (std::size_t k = 0; k < D; ++k) d2 += (pts[id][k] - q[k]) * (pts[id][k] - q[k]);
            if (d2 < best_d2) best_d2 = d2, best = id;
        };
        int max_r = 0;
        for (std::size_t k = 0; k < D; ++k) max_r = std::max(max_r, n_[k]);
        size_t visited = 0;
        const size_t budget = ids_.size() + 32;
        for (int r = 0; r <= max_r; ++r) {
            std::array<int, D> a, b;
            for (std::size_t k = 0; k < D; ++k) a[k] = std::max(0, c[k] - r), b[k] = std::min(n_[k] - 1, c[k] + r);
            for_each(a, b, [&](const std::array<int, D>& cc) {
                ++visited;
                int cheb = 0;
                for (std::size_t k = 0; k < D; ++k) cheb = std::max(cheb, std::abs(cc[k] - c[k]));
                if (cheb != r) return;
                for (int id : buckets_[index(cc)]) consider(id);
            });
            if (best >= 0 && std::sqrt(best_d2) <= r * cell_) return best;
            if (visited > budget) break;
        }
        for (int id : ids_) consider(id);
        return best;
    }

    void within(const Vec<D>& q, double radius, const std::vector<Vec<D>>& pts, std::vector<int>& out) const {
        out.clear();
        std::array<int, D> a, b;
        for (std::size_t k = 0; k < D; ++k) {
            a[k] = std::max(0, static_cast<int>(std::floor((q[k] - radius - lo_[k]) / cell_)));
            b[k] = std::min(n_[k] - 1, static_cast<int>(std::floor((q[k] + radius - lo_[k]) / cell_)));
            if (a[k] > b[k]) return;
        }
        const double r2 = radius * radius;
        for_each(a, b, [&](const std::array<int, D>& cc) {
            for (int id : buckets_[index(cc)]) {
                double d2 = 0;
                for (std::size_t k = 0; k < D; ++k) d2 += (pts[id][k] - q[k]) * (pts[id][k] - q[k]);
                if (d2 <= r2) out.push_back(id);
            }
        });
    }

private:
    std::array<int, D> coords(const Vec<D>& p) const {
        std::array<int, D> c;
        for (std::size_t k = 0; k < D; ++k)
            c[k] = std::min(n_[k] - 1, std::max(0, static_cast<int>(std::floor((p[k] - lo_[k]) / cell_))));
        return c;
    }
    size_t index(const std::array<int, D>& c) const {
        size_t i = 0;
        for (std::size_t k = D; k-- > 0;) i = i * static_cast<size_t>(n_[k]) + static_cast<size_t>(c[k]);
        return i;
    }
    template <class F>
    static void for_each(const std::array<int, D>& a, const std::array<int, D>& b, F&& f) {
        std::array<int, D> c = a;
        while (true) {
            f(c);
            std::size_t k = 0;
            for (; k < D; ++k) {
                if (++c[k] <= b[k]) break;
                c[k] = a[k];
            }
            if (k == D) return;
        }
    }
    Vec<D> lo_;
    double cell_;
    std::array<int, D> n_;
    std::vector<std::vector<int>> buckets_;
    std::vector<int> ids_;
};

namespace detail {

template <std::size_t D>
Vec<D> steer(const Vec<D>& from, const Vec<D>& to, double step, bool* reached = nullptr) {
    const double d = dist<D>(from, to);
    if (reached) *reached = d <= step;
    if (d <= step) return to;
    return from + (step / d) * (to - from);
}

template <std::size_t D, class Rng>
Vec<D> uniform_box(const Vec<D>& lo, const Vec<D>& hi, Rng& rng) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    Vec<D> p;
    for (std::size_t k = 0; k < D; ++k) p[k] = lo[k] + u(rng) * (hi[k] - lo[k]);
    return p;
}

inline double unit_ball_volume(int d) { return std::pow(3.14159265358979323846, d / 2.0) / std::tgamma(d / 2.0 + 1.0); }

// Uniform samples from the prolate hyperspheroid {x : |x - a| + |x - b| <= c}.
template <std::size_t D>
class Ellipse {
public:
    Ellipse(const Vec<D>& a, const Vec<D>& b) : centre_(0.5 * (a + b)), c_min_(dist<D>(a, b)) {
        basis_[0] = (1.0 / std::max(c_min_, 1e-12)) * (b - a);
        std::size_t m = 1;
        for (std::size_t axis = 0; axis < D && m < D; ++axis) {  // Gram-Schmidt on the coordinate axes
            Vec<D> v{};
            v[axis] = 1.0;
            for (std::size_t j = 0; j < m; ++j) v = v - dot<D>(v, basis_[j]) * basis_[j];
            const double n = norm<D>(v);
            if (n > 1e-6) basis_[m++] = (1.0 / n) * v;
        }
    }
    double c_min() const { return c_min_; }
    template <class Rng>
    Vec<D> sample(double c_best, Rng& rng) const {
        std::normal_distribution<double> g(0.0, 1.0);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        Vec<D> x;
        for (std::size_t k = 0; k < D; ++k) x[k] = g(rng);
        const double scale = std::pow(u(rng), 1.0 / D) / norm<D>(x);
        const double r1 = 0.5 * c_best, r2 = 0.5 * std::sqrt(std::max(0.0, c_best * c_best - c_min_ * c_min_));
        Vec<D> p = centre_;
        for (std::size_t k = 0; k < D; ++k) p = p + (scale * x[k] * (k == 0 ? r1 : r2)) * basis_[k];
        return p;
    }

private:
    Vec<D> centre_;
    double c_min_;
    std::array<Vec<D>, D> basis_;
};

template <std::size_t D>
bool inside(const Vec<D>& p, const Vec<D>& lo, const Vec<D>& hi) {
    for (std::size_t k = 0; k < D; ++k)
        if (p[k] < lo[k] || p[k] > hi[k]) return false;
    return true;
}

template <std::size_t D>
std::vector<Vec<D>> trace_back(const std::vector<Vec<D>>& pts, const std::vector<int>& parent, int leaf) {
    std::vector<Vec<D>> out;
    for (int v = leaf; v != -1; v = parent[v]) out.push_back(pts[v]);
    std::reverse(out.begin(), out.end());
    return out;
}

}  // namespace detail

template <std::size_t D>
double path_cost(const std::vector<Vec<D>>& path) {
    double c = 0.0;
    for (size_t i = 1; i < path.size(); ++i) c += dist<D>(path[i - 1], path[i]);
    return c;
}

// Greedy shortcutting: from each kept point jump to the farthest point still in sight.
template <class Space, std::size_t D = Space::dim>
std::vector<Vec<D>> shortcut(const Space& space, const std::vector<Vec<D>>& path) {
    if (path.size() < 3) return path;
    std::vector<Vec<D>> out{path.front()};
    size_t i = 0;
    while (i + 1 < path.size()) {
        size_t j = path.size() - 1;
        while (j > i + 1 && !space.segment_free(path[i], path[j])) --j;
        out.push_back(path[j]);
        i = j;
    }
    return out;
}

template <class Space, std::size_t D = Space::dim>
SamplingResult<D> rrt(const Space& space, const Vec<D>& start, const Vec<D>& goal, const SamplingOptions& opt) {
    Stopwatch clock;
    SamplingResult<D> res;
    if (!space.free(start) || !space.free(goal)) return res;
    std::mt19937_64 rng(opt.seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::vector<Vec<D>> pts{start};
    std::vector<int> parent{-1};
    NearIndex<D> index(space.lo(), space.hi(), opt.step);
    index.insert(0, start);
    long it = 0;
    while ((opt.max_iterations <= 0 || it < opt.max_iterations) && clock.ms() < opt.time_ms) {
        ++it;
        const Vec<D> q = u(rng) < opt.goal_bias ? goal : detail::uniform_box<D>(space.lo(), space.hi(), rng);
        const int nn = index.nearest(q, pts);
        const Vec<D> x = detail::steer<D>(pts[nn], q, opt.step);
        if (!space.segment_free(pts[nn], x)) continue;
        const int id = static_cast<int>(pts.size());
        pts.push_back(x);
        parent.push_back(nn);
        index.insert(id, x);
        if (dist<D>(x, goal) <= opt.step && space.segment_free(x, goal)) {
            res.path = detail::trace_back<D>(pts, parent, id);
            if (dist<D>(x, goal) > 0) res.path.push_back(goal);
            res.found = true;
            res.cost = res.first_cost = path_cost<D>(res.path);
            res.first_time_ms = clock.ms();
            res.trace.push_back({res.first_time_ms, it, res.cost});
            break;
        }
    }
    res.iterations = it;
    res.nodes = static_cast<long>(pts.size());
    res.time_ms = clock.ms();
    return res;
}

template <class Space, std::size_t D = Space::dim>
SamplingResult<D> rrt_connect(const Space& space, const Vec<D>& start, const Vec<D>& goal, const SamplingOptions& opt) {
    Stopwatch clock;
    SamplingResult<D> res;
    if (!space.free(start) || !space.free(goal)) return res;
    struct Tree {
        std::vector<Vec<D>> pts;
        std::vector<int> parent;
        NearIndex<D> index;
    };
    Tree ta{{start}, {-1}, NearIndex<D>(space.lo(), space.hi(), opt.step)};
    Tree tb{{goal}, {-1}, NearIndex<D>(space.lo(), space.hi(), opt.step)};
    ta.index.insert(0, start);
    tb.index.insert(0, goal);
    enum Status { Trapped, Advanced, Reached };
    auto extend = [&](Tree& t, const Vec<D>& q, int& added) {
        const int nn = t.index.nearest(q, t.pts);
        bool reached = false;
        const Vec<D> x = detail::steer<D>(t.pts[nn], q, opt.step, &reached);
        if (!space.segment_free(t.pts[nn], x)) return Trapped;
        added = static_cast<int>(t.pts.size());
        t.pts.push_back(x);
        t.parent.push_back(nn);
        t.index.insert(added, x);
        return reached ? Reached : Advanced;
    };
    std::mt19937_64 rng(opt.seed);
    Tree* a = &ta;
    Tree* b = &tb;
    long it = 0;
    while ((opt.max_iterations <= 0 || it < opt.max_iterations) && clock.ms() < opt.time_ms) {
        ++it;
        const Vec<D> q = detail::uniform_box<D>(space.lo(), space.hi(), rng);
        int ia = -1;
        if (extend(*a, q, ia) == Trapped) {
            std::swap(a, b);
            continue;
        }
        int ib = -1;
        Status s;
        do {
            s = extend(*b, a->pts[ia], ib);
        } while (s == Advanced);
        if (s == Reached) {
            auto pa = detail::trace_back<D>(a->pts, a->parent, ia);
            auto pb = detail::trace_back<D>(b->pts, b->parent, ib);  // root .. joint (duplicate of pa.back())
            pb.pop_back();
            std::reverse(pb.begin(), pb.end());
            pa.insert(pa.end(), pb.begin(), pb.end());
            if (a != &ta) std::reverse(pa.begin(), pa.end());  // a grew from the goal
            res.path = pa;
            res.found = true;
            res.cost = res.first_cost = path_cost<D>(res.path);
            res.first_time_ms = clock.ms();
            res.trace.push_back({res.first_time_ms, it, res.cost});
            break;
        }
        std::swap(a, b);
    }
    res.iterations = it;
    res.nodes = static_cast<long>(ta.pts.size() + tb.pts.size());
    res.time_ms = clock.ms();
    return res;
}

template <class Space, std::size_t D = Space::dim>
SamplingResult<D> rrt_star(const Space& space, const Vec<D>& start, const Vec<D>& goal, const SamplingOptions& opt) {
    Stopwatch clock;
    SamplingResult<D> res;
    if (!space.free(start) || !space.free(goal)) return res;
    const double inf = std::numeric_limits<double>::infinity();
    std::mt19937_64 rng(opt.seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::vector<Vec<D>> pts{start};
    std::vector<int> parent{-1};
    std::vector<double> cost{0.0};
    std::vector<std::vector<int>> children(1);
    NearIndex<D> index(space.lo(), space.hi(), opt.step);
    index.insert(0, start);
    const double gamma = opt.rewire_factor * std::pow(2.0 * (1.0 + 1.0 / D), 1.0 / D) *
                         std::pow(space.free_measure() / detail::unit_ball_volume(D), 1.0 / D);
    const detail::Ellipse<D> ellipse(start, goal);
    std::vector<int> goal_nodes, near, stack;
    std::vector<std::pair<double, int>> cands;
    double best = inf;
    int best_node = -1;
    long it = 0;
    while ((opt.max_iterations <= 0 || it < opt.max_iterations) && clock.ms() < opt.time_ms) {
        ++it;
        Vec<D> q;
        if (opt.informed && best < inf) {
            do q = ellipse.sample(best, rng);
            while (!detail::inside<D>(q, space.lo(), space.hi()));
        } else {
            q = u(rng) < opt.goal_bias ? goal : detail::uniform_box<D>(space.lo(), space.hi(), rng);
        }
        const int nn = index.nearest(q, pts);
        const Vec<D> x = detail::steer<D>(pts[nn], q, opt.step);
        if (!space.segment_free(pts[nn], x)) continue;
        const double n = static_cast<double>(pts.size() + 1);
        const double radius = std::min(gamma * std::pow(std::log(n) / n, 1.0 / D), opt.step);
        index.within(x, radius, pts, near);
        // Choose the parent giving the cheapest arrival, checking edges in order of cost.
        cands.clear();
        cands.push_back({cost[nn] + dist<D>(pts[nn], x), nn});
        for (int i : near)
            if (i != nn) cands.push_back({cost[i] + dist<D>(pts[i], x), i});
        std::sort(cands.begin(), cands.end());
        int par = nn;
        double c_new = cands.front().first;
        for (const auto& [c, i] : cands) {
            if (i == nn || space.segment_free(pts[i], x)) {
                par = i;
                c_new = c;
                break;
            }
        }
        const int id = static_cast<int>(pts.size());
        pts.push_back(x);
        parent.push_back(par);
        cost.push_back(c_new);
        children.emplace_back();
        children[par].push_back(id);
        index.insert(id, x);
        // Rewire neighbours through the new node where that is cheaper.
        for (int i : near) {
            if (i == par) continue;
            const double c = c_new + dist<D>(x, pts[i]);
            if (c < cost[i] - 1e-9 && space.segment_free(x, pts[i])) {
                auto& sib = children[parent[i]];
                sib.erase(std::find(sib.begin(), sib.end(), i));
                parent[i] = id;
                children[id].push_back(i);
                const double delta = c - cost[i];
                stack.assign(1, i);
                while (!stack.empty()) {
                    const int v = stack.back();
                    stack.pop_back();
                    cost[v] += delta;
                    stack.insert(stack.end(), children[v].begin(), children[v].end());
                }
            }
        }
        if (dist<D>(x, goal) <= opt.step && space.segment_free(x, goal)) goal_nodes.push_back(id);
        double c_best = inf;
        int b = -1;
        for (int g : goal_nodes) {
            const double c = cost[g] + dist<D>(pts[g], goal);
            if (c < c_best) c_best = c, b = g;
        }
        if (c_best < best - 1e-9) {
            best = c_best;
            best_node = b;
            const double t = clock.ms();
            if (res.first_time_ms < 0) res.first_time_ms = t, res.first_cost = best;
            res.trace.push_back({t, it, best});
        } else if (b >= 0) {
            best_node = b;
        }
    }
    if (best_node >= 0) {
        res.found = true;
        res.path = detail::trace_back<D>(pts, parent, best_node);
        if (dist<D>(pts[best_node], goal) > 0) res.path.push_back(goal);
        res.cost = path_cost<D>(res.path);
    }
    res.iterations = it;
    res.nodes = static_cast<long>(pts.size());
    res.time_ms = clock.ms();
    return res;
}

}  // namespace mp
