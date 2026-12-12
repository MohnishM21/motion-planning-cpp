#pragma once
// Minimum-derivative polynomial trajectories through waypoints (Mellinger & Kumar 2011),
// solved in the unconstrained form of Richter, Bry & Roy (2013): the free derivatives at
// interior waypoints are found in closed form, so no QP solver is needed.

#include <array>
#include <vector>

#include "mp/geometry.hpp"
#include "mp/world3d.hpp"

namespace mp {

struct PolyTrajectory {
    int k = 4;  // minimised derivative: 2 acceleration, 3 jerk, 4 snap; polynomials of degree 2k-1
    std::vector<double> durations;
    // coeffs[segment][axis][j]: p(tau) = sum_j c_j tau^j with tau = t / T_segment in [0, 1]
    std::vector<std::array<std::vector<double>, 3>> coeffs;

    double duration() const;
    Vec3 eval(double t, int derivative = 0) const;
    double peak(int derivative, double dt = 0.005) const;  // largest norm of a derivative, sampled
    double cost() const;                                   // integral of |k-th derivative|^2
    void scale_time(double factor);                        // T <- factor T
};

// Waypoints fixed; the vehicle starts and ends at rest (derivatives 1..k-1 are zero).
PolyTrajectory min_derivative(const std::vector<Vec3>& waypoints, const std::vector<double>& durations, int k);

// Per-segment time of a rest-to-rest trapezoidal speed profile.
std::vector<double> trapezoid_times(const std::vector<Vec3>& waypoints, double v_max, double a_max);

struct TrajectoryPlan {
    PolyTrajectory traj;
    std::vector<Vec3> waypoints;  // after any inserted midpoints
    int insertions = 0;
    bool collision_free = false;
};

// Fit a minimum-derivative trajectory, scale time so the tighter of the speed and acceleration
// limits is just met, and where the curve leaves free space add the midpoint of that straight
// segment and refit (Richter et al. 2013).
TrajectoryPlan plan_trajectory(const World3D& world, std::vector<Vec3> waypoints, int k, double v_max,
                               double a_max, int max_insertions = 40);

// First time at which the trajectory leaves free space, or -1.
double first_collision(const World3D& world, const PolyTrajectory& traj, double dt = 0.005);

}  // namespace mp
