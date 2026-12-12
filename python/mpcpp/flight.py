"""Fly trajectories on the quadrotor simulator of quadrotor-control-benchmark (`quadbench`):
rigid-body dynamics of a Crazyflie 2.x with rotor saturation, first-order motor lag and drag,
tracked by the geometric SE(3) controller (Lee et al. 2010) with flatness feedforward."""

import bisect
import math

import numpy as np
from quadbench.controllers.geometric import GeometricSE3
from quadbench.dynamics import P, PlantConfig
from quadbench.flatness import flat_state
from quadbench.dynamics import Q as QUAT, F as ROTORS, make_state
from quadbench.params import QuadParams
from quadbench.rotations import quat_to_rotmat, rotmat_to_quat
from quadbench.simulator import Scenario, simulate
from quadbench.trajectories import Reference, Trajectory

PLANT = PlantConfig(motor_tau=0.03, linear_drag=0.01)  # as in the benchmark's lag and drag scenarios
AIRFRAME_RADIUS = 0.07  # m, rotor tips of a Crazyflie 2.x


class PolyReference(Trajectory):
    """Reference from a PolyTrajectory: position and derivatives up to snap; holds the end point."""

    def __init__(self, traj):
        self.T = traj.durations.copy()
        self.t0 = list(np.concatenate([[0.0], np.cumsum(self.T)]))
        self.end = self.t0[-1]
        N = traj.coeffs.shape[2]
        self.powers = np.arange(N)
        # d^r/dt^r of sum c_j tau^j, as tau-polynomial coefficients divided by T^r
        self.d = []
        for r in range(5):
            fall = np.array([math.perm(j, r) if j >= r else 0.0 for j in range(N)])
            shifted = np.zeros_like(traj.coeffs)
            if r < N:
                shifted[:, :, :N - r] = (traj.coeffs * fall)[:, :, r:]
            self.d.append(shifted / self.T[:, None, None] ** r)
        self.final = self._eval(len(self.T) - 1, 1.0, 0)

    def _eval(self, s, tau, r):
        return self.d[r][s] @ (tau ** self.powers)

    def __call__(self, t):
        if t >= self.end:
            z = np.zeros(3)
            return Reference(self.final.copy(), z, z, z, z, 0.0)
        t = max(t, 0.0)
        s = min(bisect.bisect_right(self.t0, t) - 1, len(self.T) - 1)
        tau = (t - self.t0[s]) / self.T[s]
        return Reference(*(self._eval(s, tau, r) for r in range(5)), 0.0)


class StopAndGo(Trajectory):
    """Straight lines between waypoints, each flown rest to rest with a trapezoidal speed
    profile. Acceleration jumps at the ends of the ramps, so jerk and snap are impulses (not
    representable; reported as zero)."""

    def __init__(self, waypoints, v_max, a_max):
        self.wp = np.asarray(waypoints, float)
        self.v, self.a = v_max, a_max
        self.L = np.linalg.norm(np.diff(self.wp, axis=0), axis=1)
        self.T = np.array([L / v_max + v_max / a_max if L >= v_max ** 2 / a_max else 2 * math.sqrt(L / a_max)
                           for L in self.L])
        self.t0 = list(np.concatenate([[0.0], np.cumsum(self.T)]))
        self.end = self.t0[-1]

    def __call__(self, t):
        z = np.zeros(3)
        if t >= self.end:
            return Reference(self.wp[-1].copy(), z, z, z, z, 0.0)
        t = max(t, 0.0)
        s = min(bisect.bisect_right(self.t0, t) - 1, len(self.T) - 1)
        u = (self.wp[s + 1] - self.wp[s]) / self.L[s]
        tau, T, L, a = t - self.t0[s], self.T[s], self.L[s], self.a
        vpk = min(self.v, math.sqrt(L * a))
        tr = vpk / a  # ramp time
        if tau < tr:
            d, v, acc = 0.5 * a * tau ** 2, a * tau, a
        elif tau < T - tr:
            d, v, acc = 0.5 * a * tr ** 2 + vpk * (tau - tr), vpk, 0.0
        else:
            rem = T - tau
            d, v, acc = L - 0.5 * a * rem ** 2, a * rem, -a
        return Reference(self.wp[s] + d * u, v * u, acc * u, z, z, 0.0)


def _start_on(traj, params):
    ref = flat_state(traj, 0.0, params)
    x = make_state(position=ref.pos, velocity=ref.vel, omega=ref.omega, params=params)
    x[QUAT] = rotmat_to_quat(ref.R)
    x[ROTORS] = ref.thrust / 4.0
    return x


def fly(reference, duration, world=None, settle=1.0, params=None, plant=PLANT):
    """Simulate the geometric controller tracking `reference`; returns the log and metrics."""
    params = params or QuadParams()
    scen = Scenario("flight", "", reference, duration + settle, lambda p: _start_on(reference, p), plant=plant)
    res = simulate(GeometricSE3(params), scen, params, max_error=1.0)
    pos = res.x[:, P]
    err = np.linalg.norm(pos - res.ref_pos, axis=1)
    tilt = np.degrees(np.array([math.acos(np.clip(quat_to_rotmat(q)[2, 2], -1, 1)) for q in res.x[:, QUAT]]))
    out = {"duration": float(duration), "crashed": bool(res.crashed), "rms_error": float(np.sqrt(np.mean(err ** 2))),
           "max_error": float(err.max()), "max_tilt_deg": float(tilt.max()),
           "saturated_pct": float(100 * res.saturated.mean())}
    if world is not None:
        clear = world.clearance(pos)
        out["min_clearance"] = float(clear.min())
        out["collided"] = bool(clear.min() < AIRFRAME_RADIUS)
    return res, out
