#pragma once
#include <random>
#include <string>
#include <vector>

#include "mp/grid.hpp"

inline mp::Grid grid_from(const std::vector<std::string>& rows) {
    const int h = static_cast<int>(rows.size()), w = static_cast<int>(rows[0].size());
    std::vector<uint8_t> b(static_cast<size_t>(w) * h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) b[static_cast<size_t>(y) * w + x] = rows[y][x] == '@';
    return mp::Grid(w, h, b);
}

inline mp::Grid random_grid(int w, int h, double density, std::mt19937& rng) {
    std::bernoulli_distribution blocked(density);
    std::vector<uint8_t> b(static_cast<size_t>(w) * h);
    for (auto& v : b) v = blocked(rng);
    return mp::Grid(w, h, b);
}

inline mp::Cell random_free(const mp::Grid& g, std::mt19937& rng) {
    std::uniform_int_distribution<int> X(0, g.width() - 1), Y(0, g.height() - 1);
    while (true) {
        mp::Cell c{X(rng), Y(rng)};
        if (g.free(c)) return c;
    }
}
