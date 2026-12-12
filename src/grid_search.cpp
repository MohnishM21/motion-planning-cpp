#include "mp/grid_search.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace mp {
namespace {
const double SQRT2 = std::sqrt(2.0);
const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};

// Lower priority first: larger f, then (on ties) smaller g, so deeper nodes win ties.
bool worse(double fa, double ga, double fb, double gb) { return fa > fb || (fa == fb && ga < gb); }
}  // namespace

GridSearch::GridSearch(const Grid& grid)
    : grid_(grid), stride_(grid.stride()), g_(grid.size()), parent_(grid.size()),
      seen_(grid.size(), 0), closed_(grid.size(), 0) {}

void GridSearch::begin() {
    if (++gen_ == 0) {  // wrapped: clear the stamps once every 2^32 queries
        std::fill(seen_.begin(), seen_.end(), 0);
        std::fill(closed_.begin(), closed_.end(), 0);
        gen_ = 1;
    }
    heap_.clear();
}

void GridSearch::push(double f, double g, int id) {
    heap_.push_back({f, g, id});
    std::push_heap(heap_.begin(), heap_.end(),
                   [](const Entry& a, const Entry& b) { return worse(a.f, a.g, b.f, b.g); });
}

GridSearch::Entry GridSearch::pop() {
    std::pop_heap(heap_.begin(), heap_.end(),
                  [](const Entry& a, const Entry& b) { return worse(a.f, a.g, b.f, b.g); });
    Entry e = heap_.back();
    heap_.pop_back();
    return e;
}

double GridSearch::octile_to(int id, int goal) const {
    int dx = std::abs(id % stride_ - goal % stride_), dy = std::abs(id / stride_ - goal / stride_);
    return std::max(dx, dy) + (SQRT2 - 1.0) * std::min(dx, dy);
}

double GridSearch::euclid(int a, int b) const {
    return std::hypot(a % stride_ - b % stride_, a / stride_ - b / stride_);
}

SearchResult GridSearch::finish(int goal, long expanded, long pushed) const {
    SearchResult r;
    r.found = true;
    r.cost = g_[goal];
    r.expanded = expanded;
    r.pushed = pushed;
    for (int v = goal; v != -1; v = parent_[v]) r.path.push_back(grid_.cell(v));
    std::reverse(r.path.begin(), r.path.end());
    return r;
}

SearchResult GridSearch::best_first(Cell start, Cell goal, double weight) {
    SearchResult none;
    if (!grid_.free(start) || !grid_.free(goal)) return none;
    begin();
    const int s = grid_.id(start), t = grid_.id(goal);
    int off[8];
    double step[8];
    for (int d = 0; d < 8; ++d) {
        off[d] = DX[d] + DY[d] * stride_;
        step[d] = d < 4 ? 1.0 : SQRT2;
    }
    g_[s] = 0.0;
    parent_[s] = -1;
    seen_[s] = gen_;
    push(weight * octile_to(s, t), 0.0, s);
    long expanded = 0, pushed = 1;
    while (!heap_.empty()) {
        Entry e = pop();
        if (closed_[e.id] == gen_) continue;  // stale duplicate
        closed_[e.id] = gen_;
        ++expanded;
        if (e.id == t) return finish(t, expanded, pushed);
        for (int d = 0; d < 8; ++d) {
            const int n = e.id + off[d];
            if (!grid_.open(n) || closed_[n] == gen_) continue;
            if (d >= 4 && (!grid_.open(e.id + DX[d]) || !grid_.open(e.id + DY[d] * stride_))) continue;
            const double ng = e.g + step[d];
            if (seen_[n] != gen_ || ng < g_[n]) {
                seen_[n] = gen_;
                g_[n] = ng;
                parent_[n] = e.id;
                push(ng + weight * octile_to(n, t), ng, n);
                ++pushed;
            }
        }
    }
    none.expanded = expanded;
    none.pushed = pushed;
    return none;
}

// Jump Point Search (Harabor & Grastien 2011), no-corner-cutting variant: a diagonal move
// needs both side cells free, so diagonal moves have no forced neighbours, and a straight
// move has one where a side cell is free but the cell behind it is blocked.
int GridSearch::jump_straight(int id, int dx, int dy, int goal) const {
    const int S = stride_, step = dx + dy * S;
    for (int n = id + step;; n += step) {
        if (!grid_.open(n)) return -1;
        if (n == goal) return n;
        if (dx != 0) {
            if ((grid_.open(n + S) && !grid_.open(n - dx + S)) || (grid_.open(n - S) && !grid_.open(n - dx - S)))
                return n;
        } else {
            if ((grid_.open(n + 1) && !grid_.open(n - dy * S + 1)) || (grid_.open(n - 1) && !grid_.open(n - dy * S - 1)))
                return n;
        }
    }
}

int GridSearch::jump_diagonal(int id, int dx, int dy, int goal) const {
    const int S = stride_;
    for (int n = id;;) {
        if (!grid_.open(n + dx) || !grid_.open(n + dy * S)) return -1;  // would cut a corner
        n += dx + dy * S;
        if (!grid_.open(n)) return -1;
        if (n == goal) return n;
        if (jump_straight(n, dx, 0, goal) >= 0 || jump_straight(n, 0, dy, goal) >= 0) return n;
    }
}

SearchResult GridSearch::jps(Cell start, Cell goal) {
    SearchResult none;
    if (!grid_.free(start) || !grid_.free(goal)) return none;
    begin();
    const int S = stride_, s = grid_.id(start), t = grid_.id(goal);
    g_[s] = 0.0;
    parent_[s] = -1;
    seen_[s] = gen_;
    push(octile_to(s, t), 0.0, s);
    long expanded = 0, pushed = 1;
    int dirs[8][2];
    while (!heap_.empty()) {
        Entry e = pop();
        if (closed_[e.id] == gen_) continue;
        closed_[e.id] = gen_;
        ++expanded;
        if (e.id == t) return finish(t, expanded, pushed);
        const int id = e.id;
        int nd = 0;
        if (parent_[id] < 0) {
            for (int d = 0; d < 8; ++d) dirs[nd][0] = DX[d], dirs[nd++][1] = DY[d];
        } else {
            const int px = parent_[id] % S, py = parent_[id] / S;
            const int dx = (id % S > px) - (id % S < px), dy = (id / S > py) - (id / S < py);
            if (dx != 0 && dy != 0) {
                dirs[nd][0] = dx, dirs[nd++][1] = 0;
                dirs[nd][0] = 0, dirs[nd++][1] = dy;
                dirs[nd][0] = dx, dirs[nd++][1] = dy;
            } else if (dx != 0) {
                dirs[nd][0] = dx, dirs[nd++][1] = 0;
                for (int side : {1, -1})
                    if (grid_.open(id + side * S) && !grid_.open(id - dx + side * S)) {
                        dirs[nd][0] = 0, dirs[nd++][1] = side;
                        dirs[nd][0] = dx, dirs[nd++][1] = side;
                    }
            } else {
                dirs[nd][0] = 0, dirs[nd++][1] = dy;
                for (int side : {1, -1})
                    if (grid_.open(id + side) && !grid_.open(id - dy * S + side)) {
                        dirs[nd][0] = side, dirs[nd++][1] = 0;
                        dirs[nd][0] = side, dirs[nd++][1] = dy;
                    }
            }
        }
        for (int k = 0; k < nd; ++k) {
            const int dx = dirs[k][0], dy = dirs[k][1];
            const int j = (dx != 0 && dy != 0) ? jump_diagonal(id, dx, dy, t) : jump_straight(id, dx, dy, t);
            if (j < 0 || closed_[j] == gen_) continue;
            const double ng = e.g + octile_to(id, j);
            if (seen_[j] != gen_ || ng < g_[j]) {
                seen_[j] = gen_;
                g_[j] = ng;
                parent_[j] = id;
                push(ng + octile_to(j, t), ng, j);
                ++pushed;
            }
        }
    }
    none.expanded = expanded;
    none.pushed = pushed;
    return none;
}

// Theta* (Nash et al. 2007): A* whose parent pointers may skip to any visible ancestor.
SearchResult GridSearch::theta_star(Cell start, Cell goal) {
    SearchResult none;
    los_checks_ = 0;
    if (!grid_.free(start) || !grid_.free(goal)) return none;
    begin();
    const int S = stride_, s = grid_.id(start), t = grid_.id(goal);
    g_[s] = 0.0;
    parent_[s] = -1;
    seen_[s] = gen_;
    push(euclid(s, t), 0.0, s);
    long expanded = 0, pushed = 1;
    while (!heap_.empty()) {
        Entry e = pop();
        if (closed_[e.id] == gen_) continue;
        closed_[e.id] = gen_;
        ++expanded;
        if (e.id == t) return finish(t, expanded, pushed);
        const int p = parent_[e.id] < 0 ? e.id : parent_[e.id];
        const Cell pc = grid_.cell(p);
        for (int d = 0; d < 8; ++d) {
            const int n = e.id + DX[d] + DY[d] * S;
            if (!grid_.open(n) || closed_[n] == gen_) continue;
            if (d >= 4 && (!grid_.open(e.id + DX[d]) || !grid_.open(e.id + DY[d] * S))) continue;
            int par = e.id;
            double ng = e.g + (d < 4 ? 1.0 : SQRT2);
            if (p != e.id && (++los_checks_, line_of_sight(grid_, pc, grid_.cell(n)))) {
                par = p;
                ng = g_[p] + euclid(p, n);
            }
            if (seen_[n] != gen_ || ng < g_[n] - 1e-12) {
                seen_[n] = gen_;
                g_[n] = ng;
                parent_[n] = par;
                push(ng + euclid(n, t), ng, n);
                ++pushed;
            }
        }
    }
    none.expanded = expanded;
    none.pushed = pushed;
    return none;
}

// Lazy Theta* (Nash, Koenig & Tovey 2010): assume every neighbour can see the expanded node's
// parent, and test line of sight only when a node is expanded. If the test fails, the node
// takes the best already-closed neighbour as its parent instead.
SearchResult GridSearch::lazy_theta_star(Cell start, Cell goal) {
    SearchResult none;
    los_checks_ = 0;
    if (!grid_.free(start) || !grid_.free(goal)) return none;
    begin();
    const int S = stride_, s = grid_.id(start), t = grid_.id(goal);
    g_[s] = 0.0;
    parent_[s] = -1;
    seen_[s] = gen_;
    push(euclid(s, t), 0.0, s);
    long expanded = 0, pushed = 1;
    auto move_ok = [&](int from, int d) {
        const int n = from + DX[d] + DY[d] * S;
        return grid_.open(n) && (d < 4 || (grid_.open(from + DX[d]) && grid_.open(from + DY[d] * S)));
    };
    while (!heap_.empty()) {
        Entry e = pop();
        if (closed_[e.id] == gen_ || e.g > g_[e.id] + 1e-12) continue;
        const int v = e.id;
        const int p = parent_[v];
        if (p >= 0 && (++los_checks_, !line_of_sight(grid_, grid_.cell(p), grid_.cell(v)))) {
            double best = std::numeric_limits<double>::infinity();
            int best_parent = -1;
            for (int d = 0; d < 8; ++d) {  // a diagonal crosses the same 2x2 block in either direction
                const int n = v + DX[d] + DY[d] * S;
                if (closed_[n] != gen_ || !move_ok(v, d)) continue;
                const double c = g_[n] + (d < 4 ? 1.0 : SQRT2);
                if (c < best) best = c, best_parent = n;
            }
            g_[v] = best;
            parent_[v] = best_parent;
        }
        closed_[v] = gen_;
        ++expanded;
        if (v == t) return finish(t, expanded, pushed);
        const int pv = parent_[v] < 0 ? v : parent_[v];
        for (int d = 0; d < 8; ++d) {
            if (!move_ok(v, d)) continue;
            const int n = v + DX[d] + DY[d] * S;
            if (closed_[n] == gen_) continue;
            const double ng = g_[pv] + euclid(pv, n);
            if (seen_[n] != gen_ || ng < g_[n] - 1e-12) {
                seen_[n] = gen_;
                g_[n] = ng;
                parent_[n] = pv;
                push(ng + euclid(n, t), ng, n);
                ++pushed;
            }
        }
    }
    none.expanded = expanded;
    none.pushed = pushed;
    return none;
}

std::vector<Cell> expand_path(const std::vector<Cell>& waypoints) {
    std::vector<Cell> out;
    for (size_t i = 0; i < waypoints.size(); ++i) {
        if (i == 0) {
            out.push_back(waypoints[0]);
            continue;
        }
        Cell a = waypoints[i - 1];
        const Cell b = waypoints[i];
        const int dx = (b.x > a.x) - (b.x < a.x), dy = (b.y > a.y) - (b.y < a.y);
        while (a != b) {
            a.x += dx;
            a.y += dy;
            out.push_back(a);
        }
    }
    return out;
}

bool valid_grid_path(const Grid& grid, const std::vector<Cell>& cells) {
    for (size_t i = 0; i < cells.size(); ++i) {
        if (!grid.free(cells[i])) return false;
        if (i == 0) continue;
        const int dx = cells[i].x - cells[i - 1].x, dy = cells[i].y - cells[i - 1].y;
        if (std::abs(dx) > 1 || std::abs(dy) > 1 || (dx == 0 && dy == 0)) return false;
        if (dx != 0 && dy != 0 && (!grid.free(cells[i - 1].x + dx, cells[i - 1].y) || !grid.free(cells[i - 1].x, cells[i - 1].y + dy)))
            return false;
    }
    return true;
}

bool valid_any_angle_path(const Grid& grid, const std::vector<Cell>& points) {
    for (size_t i = 1; i < points.size(); ++i)
        if (!line_of_sight(grid, points[i - 1], points[i])) return false;
    return !points.empty();
}

double path_length(const std::vector<Cell>& points) {
    double len = 0.0;
    for (size_t i = 1; i < points.size(); ++i) len += euclidean(points[i - 1], points[i]);
    return len;
}

}  // namespace mp
