#include "mp/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "mp/linalg.hpp"

namespace mp {
namespace {

double falling(int j, int r) {  // j! / (j - r)!
    double f = 1.0;
    for (int i = 0; i < r; ++i) f *= (j - i);
    return f;
}

}  // namespace

double PolyTrajectory::duration() const {
    double t = 0.0;
    for (double d : durations) t += d;
    return t;
}

Vec3 PolyTrajectory::eval(double t, int r) const {
    if (durations.empty()) return {0, 0, 0};
    size_t s = 0;
    t = std::max(0.0, t);
    while (s + 1 < durations.size() && t > durations[s]) t -= durations[s++];
    const double T = durations[s];
    const double tau = std::min(1.0, t / T);
    Vec3 out{0, 0, 0};
    for (int a = 0; a < 3; ++a) {
        const auto& c = coeffs[s][a];
        double v = 0.0;
        for (int j = static_cast<int>(c.size()) - 1; j >= r; --j) v = v * tau + c[j] * falling(j, r);
        out[a] = v / std::pow(T, r);
    }
    return out;
}

double PolyTrajectory::peak(int r, double dt) const {
    double m = 0.0;
    const double T = duration();
    for (double t = 0.0; t <= T; t += dt) m = std::max(m, norm<3>(eval(t, r)));
    return std::max(m, norm<3>(eval(T, r)));
}

double PolyTrajectory::cost() const {
    double J = 0.0;
    const int N = 2 * k;
    for (size_t s = 0; s < durations.size(); ++s) {
        const double T = durations[s];
        for (int a = 0; a < 3; ++a) {
            const auto& c = coeffs[s][a];
            double q = 0.0;
            for (int i = k; i < N; ++i)
                for (int j = k; j < N; ++j)
                    q += c[i] * c[j] * falling(i, k) * falling(j, k) / (i + j - 2 * k + 1);
            J += q * std::pow(T, 1 - 2 * k);
        }
    }
    return J;
}

void PolyTrajectory::scale_time(double factor) {
    for (double& d : durations) d *= factor;  // tau-coefficients are unchanged
}

PolyTrajectory min_derivative(const std::vector<Vec3>& wp, const std::vector<double>& durations, int k) {
    const int M = static_cast<int>(wp.size()) - 1;  // segments
    if (M < 1 || static_cast<int>(durations.size()) != M) throw std::invalid_argument("min_derivative: sizes");
    if (k < 1 || k > 6) throw std::invalid_argument("min_derivative: k out of range");
    const int N = 2 * k;
    // Endpoint map in normalised time: rows are d^r p / d tau^r at tau = 0 and tau = 1.
    Matrix A(N, N);
    for (int r = 0; r < k; ++r)
        for (int j = r; j < N; ++j) {
            if (j == r) A(r, j) = falling(j, r);
            A(k + r, j) = falling(j, r);
        }
    const Matrix Ainv = solve(A, Matrix::identity(N));
    Matrix Q(N, N);
    for (int i = k; i < N; ++i)
        for (int j = k; j < N; ++j) Q(i, j) = falling(i, k) * falling(j, k) / (i + j - 2 * k + 1);
    const Matrix AtQA = transpose(Ainv) * Q * Ainv;

    double mean = 0.0;  // work in units of the mean segment time for conditioning
    for (double T : durations) {
        if (!(T > 0)) throw std::invalid_argument("min_derivative: durations must be positive");
        mean += T / M;
    }
    // R = sum over segments of S^T (A^-T Q A^-1) S T^(1-2k), on the stacked waypoint derivatives.
    const int n = (M + 1) * k;
    Matrix R(n, n);
    for (int s = 0; s < M; ++s) {
        const double T = durations[s] / mean;
        std::vector<double> S(N);
        for (int l = 0; l < N; ++l) S[l] = std::pow(T, l % k);
        const double w = std::pow(T, 1 - 2 * k);
        for (int a = 0; a < N; ++a)
            for (int b = 0; b < N; ++b) R(s * k + a, s * k + b) += w * S[a] * AtQA(a, b) * S[b];
    }
    std::vector<int> fixed, freev;
    for (int m = 0; m <= M; ++m)
        for (int r = 0; r < k; ++r) (r == 0 || m == 0 || m == M ? fixed : freev).push_back(m * k + r);
    Matrix d(n, 3);
    for (int m = 0; m <= M; ++m)
        for (int a = 0; a < 3; ++a) d(m * k, a) = wp[m][a];  // other fixed derivatives stay zero
    if (!freev.empty()) {
        const int p = static_cast<int>(freev.size());
        Matrix Rpp(p, p), rhs(p, 3);
        for (int i = 0; i < p; ++i) {
            for (int j = 0; j < p; ++j) Rpp(i, j) = R(freev[i], freev[j]);
            for (int a = 0; a < 3; ++a) {
                double s = 0.0;
                for (int f : fixed) s += R(freev[i], f) * d(f, a);
                rhs(i, a) = -s;
            }
        }
        const Matrix sol = solve(Rpp, rhs);
        for (int i = 0; i < p; ++i)
            for (int a = 0; a < 3; ++a) d(freev[i], a) = sol(i, a);
    }
    PolyTrajectory out;
    out.k = k;
    out.durations = durations;
    out.coeffs.resize(M);
    for (int s = 0; s < M; ++s) {
        const double T = durations[s] / mean;
        for (int a = 0; a < 3; ++a) {
            std::vector<double> ds(N);
            for (int l = 0; l < N; ++l) ds[l] = std::pow(T, l % k) * d(s * k + l, a);  // tau-derivatives
            std::vector<double> c(N, 0.0);
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j) c[i] += Ainv(i, j) * ds[j];
            out.coeffs[s][a] = c;
        }
    }
    return out;
}

std::vector<double> trapezoid_times(const std::vector<Vec3>& wp, double v, double a) {
    std::vector<double> T;
    for (size_t i = 1; i < wp.size(); ++i) {
        const double L = dist<3>(wp[i - 1], wp[i]);
        T.push_back(L >= v * v / a ? L / v + v / a : 2.0 * std::sqrt(L / a));
        T.back() = std::max(T.back(), 1e-3);
    }
    return T;
}

double first_collision(const World3D& world, const PolyTrajectory& traj, double dt) {
    const double T = traj.duration();
    for (double t = 0.0; t <= T + 1e-12; t += dt)
        if (!world.free(traj.eval(t))) return t;
    return world.free(traj.eval(T)) ? -1.0 : T;
}

TrajectoryPlan plan_trajectory(const World3D& world, std::vector<Vec3> wp, int k, double v_max, double a_max,
                               int max_insertions) {
    TrajectoryPlan plan;
    for (int ins = 0;; ++ins) {
        PolyTrajectory traj = min_derivative(wp, trapezoid_times(wp, v_max, a_max), k);
        traj.scale_time(std::max(traj.peak(1) / v_max, std::sqrt(traj.peak(2) / a_max)));
        plan.traj = traj;
        plan.waypoints = wp;
        plan.insertions = ins;
        const double t_hit = first_collision(world, traj);
        if (t_hit < 0) {
            plan.collision_free = true;
            return plan;
        }
        if (ins == max_insertions) return plan;
        size_t s = 0;
        double t = t_hit;
        while (s + 1 < traj.durations.size() && t > traj.durations[s]) t -= traj.durations[s++];
        wp.insert(wp.begin() + static_cast<long>(s) + 1, 0.5 * (wp[s] + wp[s + 1]));
    }
}

}  // namespace mp
