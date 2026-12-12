#include "mp/world3d.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mp {
namespace {

bool segment_hits_box(const Vec3& a, const Vec3& b, const Box& box) {
    double t0 = 0.0, t1 = 1.0;
    for (int k = 0; k < 3; ++k) {
        const double d = b[k] - a[k];
        if (std::abs(d) < 1e-15) {
            if (a[k] < box.lo[k] || a[k] > box.hi[k]) return false;
        } else {
            double ta = (box.lo[k] - a[k]) / d, tb = (box.hi[k] - a[k]) / d;
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta);
            t1 = std::min(t1, tb);
            if (t0 > t1) return false;
        }
    }
    return true;
}

bool point_in_box(const Vec3& p, const Box& b) {
    return p[0] >= b.lo[0] && p[0] <= b.hi[0] && p[1] >= b.lo[1] && p[1] <= b.hi[1] && p[2] >= b.lo[2] &&
           p[2] <= b.hi[2];
}

double now_ms() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

World3D::World3D(const Vec3& lo, const Vec3& hi, std::vector<Box> boxes, double radius)
    : lo_(lo), hi_(hi), boxes_(std::move(boxes)), radius_(radius) {
    for (int k = 0; k < 3; ++k) {
        free_lo_[k] = lo[k] + radius;
        free_hi_[k] = hi[k] - radius;
        if (free_lo_[k] >= free_hi_[k]) throw std::invalid_argument("world: bounds smaller than the drone");
    }
    measure_ = (free_hi_[0] - free_lo_[0]) * (free_hi_[1] - free_lo_[1]) * (free_hi_[2] - free_lo_[2]);
    for (const Box& b : boxes_) {
        Box g{b.lo - Vec3{radius, radius, radius}, b.hi + Vec3{radius, radius, radius}};
        grown_.push_back(g);
        double v = 1.0;  // free volume estimate ignores overlaps, which only enlarges the RRT* radius
        for (int k = 0; k < 3; ++k)
            v *= std::max(0.0, std::min(g.hi[k], free_hi_[k]) - std::max(g.lo[k], free_lo_[k]));
        measure_ -= v;
    }
    measure_ = std::max(measure_, 1e-9);
    bin_ = 1.0;
    nbx_ = std::max(1, static_cast<int>(std::ceil((hi[0] - lo[0]) / bin_)));
    nby_ = std::max(1, static_cast<int>(std::ceil((hi[1] - lo[1]) / bin_)));
    bins_.assign(static_cast<size_t>(nbx_) * nby_, {});
    for (int n = 0; n < static_cast<int>(grown_.size()); ++n) {
        const Box& g = grown_[n];
        const int i0 = std::max(0, static_cast<int>(std::floor((g.lo[0] - lo[0]) / bin_)));
        const int i1 = std::min(nbx_ - 1, static_cast<int>(std::floor((g.hi[0] - lo[0]) / bin_)));
        const int j0 = std::max(0, static_cast<int>(std::floor((g.lo[1] - lo[1]) / bin_)));
        const int j1 = std::min(nby_ - 1, static_cast<int>(std::floor((g.hi[1] - lo[1]) / bin_)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) bins_[static_cast<size_t>(j) * nbx_ + i].push_back(n);
    }
}

bool World3D::free(const Vec3& p) const {
    for (int k = 0; k < 3; ++k)
        if (p[k] < free_lo_[k] || p[k] > free_hi_[k]) return false;
    const int i = std::min(nbx_ - 1, std::max(0, static_cast<int>((p[0] - lo_[0]) / bin_)));
    const int j = std::min(nby_ - 1, std::max(0, static_cast<int>((p[1] - lo_[1]) / bin_)));
    for (int n : bins_[static_cast<size_t>(j) * nbx_ + i])
        if (point_in_box(p, grown_[n])) return false;
    return true;
}

bool World3D::segment_free(const Vec3& a, const Vec3& b) const {
    if (!free(a) || !free(b)) return false;  // the free region is a box, so the segment stays inside it
    const int i0 = std::max(0, static_cast<int>((std::min(a[0], b[0]) - lo_[0]) / bin_));
    const int i1 = std::min(nbx_ - 1, static_cast<int>((std::max(a[0], b[0]) - lo_[0]) / bin_));
    const int j0 = std::max(0, static_cast<int>((std::min(a[1], b[1]) - lo_[1]) / bin_));
    const int j1 = std::min(nby_ - 1, static_cast<int>((std::max(a[1], b[1]) - lo_[1]) / bin_));
    if ((i1 - i0 + 1) * (j1 - j0 + 1) > static_cast<int>(grown_.size())) {
        for (const Box& g : grown_)
            if (segment_hits_box(a, b, g)) return false;
        return true;
    }
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i)
            for (int n : bins_[static_cast<size_t>(j) * nbx_ + i])
                if (segment_hits_box(a, b, grown_[n])) return false;
    return true;
}

double World3D::clearance(const Vec3& p) const {
    double c = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) c = std::min({c, p[k] - lo_[k], hi_[k] - p[k]});
    for (const Box& b : boxes_) {
        double out2 = 0.0, in = std::numeric_limits<double>::infinity();
        bool inside = true;
        for (int k = 0; k < 3; ++k) {
            const double d = std::max({b.lo[k] - p[k], 0.0, p[k] - b.hi[k]});
            out2 += d * d;
            if (d > 0) inside = false;
            in = std::min({in, p[k] - b.lo[k], b.hi[k] - p[k]});
        }
        c = std::min(c, inside ? -in : std::sqrt(out2));
    }
    return c;
}

VoxelPlanner::VoxelPlanner(const World3D& world, double resolution) : world_(world), res_(resolution) {
    const double t0 = now_ms();
    const Vec3 lo = world.bounds_lo(), hi = world.bounds_hi();
    nx_ = static_cast<int>(std::floor((hi[0] - lo[0]) / res_));
    ny_ = static_cast<int>(std::floor((hi[1] - lo[1]) / res_));
    nz_ = static_cast<int>(std::floor((hi[2] - lo[2]) / res_));
    if (nx_ <= 0 || ny_ <= 0 || nz_ <= 0) throw std::invalid_argument("voxel: resolution too coarse");
    open_.assign(static_cast<size_t>(nx_) * ny_ * nz_, 1);
    const double r = world.radius();
    const int n[3] = {nx_, ny_, nz_};
    int lim_lo[3], lim_hi[3];
    for (int a = 0; a < 3; ++a) {  // the cube must lie inside the shrunk bounds
        lim_lo[a] = static_cast<int>(std::ceil(r / res_ - 1e-9));
        lim_hi[a] = static_cast<int>(std::floor((hi[a] - lo[a] - r) / res_ + 1e-9)) - 1;
    }
    for (int k = 0; k < nz_; ++k)
        for (int j = 0; j < ny_; ++j)
            for (int i = 0; i < nx_; ++i)
                if (i < lim_lo[0] || i > lim_hi[0] || j < lim_lo[1] || j > lim_hi[1] || k < lim_lo[2] || k > lim_hi[2])
                    open_[id(i, j, k)] = 0;
    for (const Box& b : world.boxes()) {
        int a0[3], a1[3];
        for (int a = 0; a < 3; ++a) {
            a0[a] = std::max(0, static_cast<int>(std::floor((b.lo[a] - r - lo[a]) / res_)));
            a1[a] = std::min(n[a] - 1, static_cast<int>(std::floor((b.hi[a] + r - lo[a]) / res_)));
        }
        for (int k = a0[2]; k <= a1[2]; ++k)
            for (int j = a0[1]; j <= a1[1]; ++j)
                for (int i = a0[0]; i <= a1[0]; ++i) open_[id(i, j, k)] = 0;
    }
    build_ms_ = now_ms() - t0;
}

Vec3 VoxelPlanner::centre(int v) const {
    const int i = v % nx_, j = (v / nx_) % ny_, k = v / (nx_ * ny_);
    const Vec3 lo = world_.bounds_lo();
    return {lo[0] + (i + 0.5) * res_, lo[1] + (j + 0.5) * res_, lo[2] + (k + 0.5) * res_};
}

int VoxelPlanner::entry(const Vec3& p) const {
    const Vec3 lo = world_.bounds_lo();
    const int ci = static_cast<int>(std::floor((p[0] - lo[0]) / res_));
    const int cj = static_cast<int>(std::floor((p[1] - lo[1]) / res_));
    const int ck = static_cast<int>(std::floor((p[2] - lo[2]) / res_));
    int best = -1;
    double best_d = std::numeric_limits<double>::infinity();
    for (int dk = -1; dk <= 1; ++dk)
        for (int dj = -1; dj <= 1; ++dj)
            for (int di = -1; di <= 1; ++di) {
                if (!open(ci + di, cj + dj, ck + dk)) continue;
                const int v = id(ci + di, cj + dj, ck + dk);
                const double d = dist<3>(p, centre(v));
                if (d < best_d && world_.segment_free(p, centre(v))) best_d = d, best = v;
            }
    return best;
}

bool VoxelPlanner::move_ok(int i, int j, int k, int di, int dj, int dk) const {
    for (int a = 0; a <= std::abs(di); ++a)
        for (int b = 0; b <= std::abs(dj); ++b)
            for (int c = 0; c <= std::abs(dk); ++c)
                if (!open(i + a * di, j + b * dj, k + c * dk)) return false;
    return true;
}

VoxelResult VoxelPlanner::plan(const Vec3& start, const Vec3& goal) {
    const double t0 = now_ms();
    VoxelResult res;
    res.build_ms = build_ms_;
    res.voxels = voxels();
    const int s = entry(start), t = entry(goal);
    if (s < 0 || t < 0) {
        res.search_ms = now_ms() - t0;
        return res;
    }
    const size_t N = open_.size();
    std::vector<double> g(N, std::numeric_limits<double>::infinity());
    std::vector<int> parent(N, -1);
    std::vector<uint8_t> closed(N, 0);
    const int ti = t % nx_, tj = (t / nx_) % ny_, tk = t / (nx_ * ny_);
    auto h = [&](int v) {
        int d[3] = {std::abs(v % nx_ - ti), std::abs((v / nx_) % ny_ - tj), std::abs(v / (nx_ * ny_) - tk)};
        std::sort(d, d + 3);
        return res_ * ((std::sqrt(3.0) - std::sqrt(2.0)) * d[0] + (std::sqrt(2.0) - 1.0) * d[1] + d[2]);
    };
    struct E {
        double f, g;
        int v;
    };
    auto worse = [](const E& a, const E& b) { return a.f > b.f || (a.f == b.f && a.g < b.g); };
    std::vector<E> heap{{h(s), 0.0, s}};
    g[s] = 0.0;
    while (!heap.empty()) {
        std::pop_heap(heap.begin(), heap.end(), worse);
        const E e = heap.back();
        heap.pop_back();
        if (closed[e.v]) continue;
        closed[e.v] = 1;
        ++res.expanded;
        if (e.v == t) break;
        const int i = e.v % nx_, j = (e.v / nx_) % ny_, k = e.v / (nx_ * ny_);
        for (int dk = -1; dk <= 1; ++dk)
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di) {
                    if (!di && !dj && !dk) continue;
                    if (!open(i + di, j + dj, k + dk)) continue;
                    const int n = id(i + di, j + dj, k + dk);
                    if (closed[n] || !move_ok(i, j, k, di, dj, dk)) continue;
                    const double ng = e.g + res_ * std::sqrt(static_cast<double>(di * di + dj * dj + dk * dk));
                    if (ng < g[n]) {
                        g[n] = ng;
                        parent[n] = e.v;
                        heap.push_back({ng + h(n), ng, n});
                        std::push_heap(heap.begin(), heap.end(), worse);
                    }
                }
    }
    if (closed[t]) {
        res.found = true;
        std::vector<Vec3> mid;
        for (int v = t; v != -1; v = parent[v]) mid.push_back(centre(v));
        std::reverse(mid.begin(), mid.end());
        res.path.push_back(start);
        res.path.insert(res.path.end(), mid.begin(), mid.end());
        res.path.push_back(goal);
        for (size_t n = 1; n < res.path.size(); ++n) res.cost += dist<3>(res.path[n - 1], res.path[n]);
    }
    res.search_ms = now_ms() - t0;
    return res;
}

}  // namespace mp
