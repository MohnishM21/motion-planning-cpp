#pragma once
// Small fixed-size vectors shared by the sampling planners and the 3D world.

#include <array>
#include <cmath>
#include <cstddef>

namespace mp {

template <std::size_t D>
using Vec = std::array<double, D>;
using Vec2 = Vec<2>;
using Vec3 = Vec<3>;

template <std::size_t D>
inline Vec<D> operator+(const Vec<D>& a, const Vec<D>& b) {
    Vec<D> r;
    for (std::size_t k = 0; k < D; ++k) r[k] = a[k] + b[k];
    return r;
}
template <std::size_t D>
inline Vec<D> operator-(const Vec<D>& a, const Vec<D>& b) {
    Vec<D> r;
    for (std::size_t k = 0; k < D; ++k) r[k] = a[k] - b[k];
    return r;
}
template <std::size_t D>
inline Vec<D> operator*(double s, const Vec<D>& a) {
    Vec<D> r;
    for (std::size_t k = 0; k < D; ++k) r[k] = s * a[k];
    return r;
}
template <std::size_t D>
inline double dot(const Vec<D>& a, const Vec<D>& b) {
    double s = 0;
    for (std::size_t k = 0; k < D; ++k) s += a[k] * b[k];
    return s;
}
template <std::size_t D>
inline double norm(const Vec<D>& a) { return std::sqrt(dot<D>(a, a)); }
template <std::size_t D>
inline double dist(const Vec<D>& a, const Vec<D>& b) { return norm<D>(a - b); }

}  // namespace mp
