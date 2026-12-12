#include "mp/grid.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace mp {

Grid::Grid(int width, int height, const std::vector<uint8_t>& blocked)
    : w_(width), h_(height), open_(static_cast<size_t>(width + 2) * (height + 2), 0) {
    if (width <= 0 || height <= 0 || blocked.size() != static_cast<size_t>(width) * height)
        throw std::invalid_argument("grid: size does not match data");
    for (int y = 0; y < h_; ++y)
        for (int x = 0; x < w_; ++x) open_[id(x, y)] = blocked[static_cast<size_t>(y) * w_ + x] ? 0 : 1;
}

Grid Grid::load_movingai(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    int w = -1, h = -1;
    std::string key;
    while (in >> key) {
        if (key == "height") in >> h;
        else if (key == "width") in >> w;
        else if (key == "type") in >> key;
        else if (key == "map") break;
    }
    if (w <= 0 || h <= 0) throw std::runtime_error("bad map header: " + path);
    std::string line;
    std::getline(in, line);
    std::vector<uint8_t> blocked(static_cast<size_t>(w) * h);
    for (int y = 0; y < h; ++y) {
        if (!std::getline(in, line)) throw std::runtime_error("map truncated: " + path);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (static_cast<int>(line.size()) < w) throw std::runtime_error("short map row: " + path);
        for (int x = 0; x < w; ++x) {
            char c = line[x];
            blocked[static_cast<size_t>(y) * w + x] = !(c == '.' || c == 'G' || c == 'S');
        }
    }
    return Grid(w, h, blocked);
}

long Grid::free_count() const {
    long n = 0;
    for (auto v : open_) n += v;
    return n;
}

std::vector<Scenario> load_scenarios(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    std::vector<Scenario> out;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line.rfind("version", 0) == 0) continue;
        std::istringstream ss(line);
        Scenario s;
        int w, h;
        if (ss >> s.bucket >> s.map >> w >> h >> s.start.x >> s.start.y >> s.goal.x >> s.goal.y >> s.optimal)
            out.push_back(s);
    }
    return out;
}

double octile(Cell a, Cell b) {
    int dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y);
    return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
}

double euclidean(Cell a, Cell b) { return std::hypot(a.x - b.x, a.y - b.y); }

bool segment_free(const Grid& grid, double x0, double y0, double x1, double y1) {
    int cx = static_cast<int>(std::floor(x0)), cy = static_cast<int>(std::floor(y0));
    const int ex = static_cast<int>(std::floor(x1)), ey = static_cast<int>(std::floor(y1));
    if (!grid.free(cx, cy) || !grid.free(ex, ey)) return false;
    const double dx = x1 - x0, dy = y1 - y0;
    const int sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0), sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    const double inf = std::numeric_limits<double>::infinity();
    const double tdx = sx ? 1.0 / std::abs(dx) : inf, tdy = sy ? 1.0 / std::abs(dy) : inf;
    double tmx = sx > 0 ? (cx + 1 - x0) / dx : (sx < 0 ? (x0 - cx) / -dx : inf);
    double tmy = sy > 0 ? (cy + 1 - y0) / dy : (sy < 0 ? (y0 - cy) / -dy : inf);
    const double eps = 1e-9;
    int guard = std::abs(ex - cx) + std::abs(ey - cy) + 2;
    while ((cx != ex || cy != ey) && guard-- > 0) {
        if (std::abs(tmx - tmy) < eps) {  // through a vertex: the two side cells touch the segment
            if (!grid.free(cx + sx, cy) || !grid.free(cx, cy + sy)) return false;
            cx += sx;
            cy += sy;
            tmx += tdx;
            tmy += tdy;
        } else if (tmx < tmy) {
            cx += sx;
            tmx += tdx;
        } else {
            cy += sy;
            tmy += tdy;
        }
        if (!grid.free(cx, cy)) return false;
    }
    return cx == ex && cy == ey;
}

}  // namespace mp
