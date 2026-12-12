"""Python bindings for the C++ planning library, through its C interface (ctypes).

Build the library first (it is written next to this file):

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build
"""

import ctypes
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_LIB_NAME = {"win32": "libmpc.dll", "darwin": "libmpc.dylib"}.get(sys.platform, "libmpc.so")
_lib = ctypes.CDLL(str(_HERE / _LIB_NAME))

_dp = np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS")
_ip = np.ctypeslib.ndpointer(np.int32, flags="C_CONTIGUOUS")
_up = np.ctypeslib.ndpointer(np.uint8, flags="C_CONTIGUOUS")
_vp, _i, _d, _l, _u = ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_long, ctypes.c_uint


def _sig(name, restype, *argtypes):
    fn = getattr(_lib, name)
    fn.restype, fn.argtypes = restype, list(argtypes)
    return fn


_last_error = _sig("mp_last_error", ctypes.c_char_p)
_grid_new = _sig("mp_grid_new", _vp, _i, _i, _up)
_grid_load = _sig("mp_grid_load", _vp, ctypes.c_char_p)
_grid_delete = _sig("mp_grid_delete", None, _vp)
_grid_shape = _sig("mp_grid_shape", None, _vp, ctypes.POINTER(_i), ctypes.POINTER(_i))
_grid_blocked = _sig("mp_grid_blocked", None, _vp, _up)
_grid_search = _sig("mp_grid_search", _i, _vp, _i, _d, _i, _i, _i, _i, _ip, _i, _dp)
_grid_sample = _sig("mp_grid_sample", _i, _vp, _i, _dp, _dp, _d, _d, _l, _u, _dp, _i, _dp, _i, _dp)
_grid_shortcut = _sig("mp_grid_shortcut", _i, _vp, _i, _dp, _dp, ctypes.POINTER(_d))
_world_new = _sig("mp_world_new", _vp, _dp, _dp, _i, _dp, _d)
_world_delete = _sig("mp_world_delete", None, _vp)
_world_query = _sig("mp_world_query", None, _vp, _i, _dp, _up, _dp)
_world_segment_free = _sig("mp_world_segment_free", _i, _vp, _dp, _dp)
_world_plan = _sig("mp_world_plan", _i, _vp, _i, _d, _d, _l, _u, _dp, _dp, _dp, _i, _dp, _i, _dp)
_world_shortcut = _sig("mp_world_shortcut", _i, _vp, _i, _dp, _dp)
_min_derivative = _sig("mp_min_derivative", _i, _i, _dp, _dp, _i, _dp)
_plan_trajectory = _sig("mp_plan_trajectory", _i, _vp, _i, _dp, _i, _d, _d, _i, _dp, _i, _dp, _dp,
                        ctypes.POINTER(_i))

SEARCHES = {"dijkstra": 0, "astar": 1, "wastar": 2, "jps": 3, "theta": 4, "lazy_theta": 5}
SAMPLERS = {"rrt": 0, "rrt_connect": 1, "rrt_star": 2, "informed_rrt_star": 3}
WORLD_PLANNERS = {"voxel_astar": 0, "rrt": 1, "rrt_connect": 2, "rrt_star": 3, "informed_rrt_star": 4}
_MAX_TRACE = 200_000


def _check(code):
    if code == -2:
        raise RuntimeError(_last_error().decode())
    return code


def _points(a, dim):
    return np.ascontiguousarray(np.asarray(a, dtype=np.float64).reshape(-1, dim))


@dataclass
class SearchResult:
    found: bool
    cost: float
    path: np.ndarray  # (n, 2) cells as (x, y)
    expanded: int
    pushed: int
    time_ms: float
    los_checks: int = 0


@dataclass
class SampleResult:
    found: bool
    cost: float
    path: np.ndarray
    first_time_ms: float
    first_cost: float
    iterations: int
    nodes: int
    time_ms: float
    trace: np.ndarray = field(repr=False)  # rows: time_ms, iteration, best cost


@dataclass
class VoxelResult:
    found: bool
    cost: float
    path: np.ndarray
    expanded: int
    build_ms: float
    search_ms: float
    voxels: int


def _sample_result(n, pts, stats, trace, dim):
    nt = int(stats[6])
    found = n >= 0
    return SampleResult(found, stats[0] if found else np.inf, pts[:dim * max(n, 0)].reshape(-1, dim).copy(),
                        stats[1], stats[2] if found else np.inf, int(stats[3]), int(stats[4]), stats[5],
                        trace[:nt].copy())


@dataclass
class Shortcut:
    path: np.ndarray
    cost: float
    time_ms: float


def _length(path):
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) > 1 else 0.0


class Grid:
    """8-connected occupancy grid. `blocked` is (height, width), indexed [y, x]."""

    def __init__(self, blocked=None, _handle=None):
        if _handle is None:
            b = np.ascontiguousarray(np.asarray(blocked, dtype=np.uint8))
            _handle = _grid_new(b.shape[1], b.shape[0], b.ravel())
        if not _handle:
            raise RuntimeError(_last_error().decode())
        self._h = _handle
        w, h = _i(), _i()
        _grid_shape(self._h, ctypes.byref(w), ctypes.byref(h))
        self.width, self.height = w.value, h.value

    @classmethod
    def load(cls, path):
        """A Moving AI .map file."""
        return cls(_handle=_grid_load(str(path).encode()))

    def __del__(self):
        if getattr(self, "_h", None):
            _grid_delete(self._h)
            self._h = None

    @property
    def blocked(self):
        out = np.zeros(self.width * self.height, np.uint8)
        _grid_blocked(self._h, out)
        return out.reshape(self.height, self.width).astype(bool)

    def search(self, start, goal, algo="astar", weight=1.0):
        stats = np.zeros(5)
        cap = 4 * (self.width + self.height)
        while True:
            xy = np.zeros(2 * cap, np.int32)
            n = _check(_grid_search(self._h, SEARCHES[algo], weight, int(start[0]), int(start[1]),
                                    int(goal[0]), int(goal[1]), xy, cap, stats))
            if n <= cap:
                break
            cap = n
        path = xy[:2 * max(n, 0)].reshape(-1, 2).copy()
        return SearchResult(n >= 0, stats[0] if n >= 0 else np.inf, path, int(stats[1]), int(stats[2]), stats[3],
                            int(stats[4]))

    def sample(self, start, goal, algo="rrt_star", step=5.0, time_ms=1000.0, max_iterations=0, seed=1):
        """Sampling planner on the continuous plane; a point is free when the cell under it is."""
        stats, trace, cap = np.zeros(7), np.zeros(3 * _MAX_TRACE), 100_000
        while True:
            pts = np.zeros(2 * cap)
            n = _check(_grid_sample(self._h, SAMPLERS[algo], _points(start, 2).ravel(), _points(goal, 2).ravel(),
                                    step, time_ms, max_iterations, seed, pts, cap, trace, _MAX_TRACE, stats))
            if n <= cap:
                break
            cap = n
        return _sample_result(n, pts, stats, trace.reshape(-1, 3), 2)

    def shortcut(self, path):
        """Greedy shortcutting: from each kept point, jump to the farthest point still in sight."""
        p = _points(path, 2)
        out, ms = np.zeros_like(p), _d()
        n = _check(_grid_shortcut(self._h, len(p), p.ravel(), out.ravel(), ctypes.byref(ms)))
        return Shortcut(out[:n].copy(), _length(out[:n]), ms.value)


class World:
    """Axis-aligned boxes (n, 6: lo xyz, hi xyz) inside bounds, for a drone of the given radius."""

    def __init__(self, lo, hi, boxes, radius):
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)
        self.boxes = _points(boxes, 6) if len(boxes) else np.zeros((0, 6))
        self.radius = float(radius)
        self._h = _world_new(_points(lo, 3).ravel(), _points(hi, 3).ravel(), len(self.boxes),
                             self.boxes.ravel() if len(self.boxes) else np.zeros(6), self.radius)
        if not self._h:
            raise RuntimeError(_last_error().decode())

    def __del__(self):
        if getattr(self, "_h", None):
            _world_delete(self._h)
            self._h = None

    def free(self, points):
        p = _points(points, 3)
        out = np.zeros(len(p), np.uint8)
        _world_query(self._h, len(p), p.ravel(), out, np.zeros(len(p)))
        return out.astype(bool)

    def clearance(self, points):
        """Distance to the nearest real (not grown) surface; negative inside a box."""
        p = _points(points, 3)
        out = np.zeros(len(p))
        _world_query(self._h, len(p), p.ravel(), np.zeros(len(p), np.uint8), out)
        return out

    def segment_free(self, a, b):
        return bool(_world_segment_free(self._h, _points(a, 3).ravel(), _points(b, 3).ravel()))

    def plan(self, start, goal, algo="rrt_connect", param=0.5, time_ms=1000.0, seed=1, max_iterations=0):
        """`param` is the voxel size for voxel_astar and the steering step for the samplers.
        Samplers stop at `time_ms` or after `max_iterations` (0 = no limit), whichever comes first."""
        stats, trace, cap = np.zeros(7), np.zeros(3 * _MAX_TRACE), 200_000
        pts = np.zeros(3 * cap)
        n = _check(_world_plan(self._h, WORLD_PLANNERS[algo], param, time_ms, max_iterations, seed,
                               _points(start, 3).ravel(),
                               _points(goal, 3).ravel(), pts, cap, trace, _MAX_TRACE, stats))
        if algo == "voxel_astar":
            return VoxelResult(n >= 0, stats[0] if n >= 0 else np.inf, pts[:3 * max(n, 0)].reshape(-1, 3).copy(),
                               int(stats[1]), stats[2], stats[3], int(stats[4]))
        return _sample_result(n, pts, stats, trace.reshape(-1, 3), 3)

    def shortcut(self, path):
        p = _points(path, 3)
        out = np.zeros_like(p)
        n = _check(_world_shortcut(self._h, len(p), p.ravel(), out.ravel()))
        return out[:n].copy()

    def trajectory(self, waypoints, k=4, v_max=1.5, a_max=3.0, max_insertions=40):
        """Minimum-derivative trajectory, time-scaled to the limits, with midpoints added where it collides."""
        wp = _points(waypoints, 3)
        cap = len(wp) + max_insertions
        wp_out, durations = np.zeros(3 * cap), np.zeros(cap)
        coeffs = np.zeros(cap * 3 * 2 * k)
        ins = _i()
        n = _check(_plan_trajectory(self._h, len(wp), wp.ravel(), k, v_max, a_max, max_insertions, wp_out, cap,
                                    durations, coeffs, ctypes.byref(ins)))
        if n < 0:
            return None
        traj = PolyTrajectory(durations[:n - 1].copy(), coeffs[:(n - 1) * 3 * 2 * k].reshape(n - 1, 3, 2 * k).copy())
        traj.waypoints, traj.insertions = wp_out[:3 * n].reshape(n, 3).copy(), ins.value
        return traj


class PolyTrajectory:
    """Piecewise polynomial; coeffs[segment, axis, j] multiply tau^j with tau = t / T_segment."""

    def __init__(self, durations, coeffs):
        self.durations = np.asarray(durations, float)
        self.coeffs = np.asarray(coeffs, float)
        self.k = self.coeffs.shape[2] // 2
        self._t0 = np.concatenate([[0.0], np.cumsum(self.durations)])
        self.waypoints, self.insertions = None, 0

    @property
    def duration(self):
        return float(self._t0[-1])

    def __call__(self, t, derivative=0):
        """Position (or a derivative) at times t; derivatives are zero after the end."""
        t = np.atleast_1d(np.asarray(t, float))
        seg = np.clip(np.searchsorted(self._t0, t, side="right") - 1, 0, len(self.durations) - 1)
        T = self.durations[seg]
        tau = np.clip((t - self._t0[seg]) / T, 0.0, 1.0)
        j = np.arange(self.coeffs.shape[2])
        r = derivative
        fall = np.array([np.prod(np.arange(jj - r + 1, jj + 1)) if jj >= r else 0.0 for jj in j])
        basis = fall * tau[:, None] ** np.maximum(j - r, 0)
        out = np.einsum("nj,naj->na", basis, self.coeffs[seg]) / T[:, None] ** r
        if r > 0:
            out[t > self.duration] = 0.0
        return out


def min_derivative(waypoints, durations, k=4):
    """Rest-to-rest trajectory through the waypoints minimising the integral of |d^k p / dt^k|^2."""
    wp = _points(waypoints, 3)
    d = np.ascontiguousarray(np.asarray(durations, float))
    coeffs = np.zeros((len(wp) - 1) * 3 * 2 * k)
    _check(_min_derivative(len(wp), wp.ravel(), d, k, coeffs))
    return PolyTrajectory(d.copy(), coeffs.reshape(len(wp) - 1, 3, 2 * k))
