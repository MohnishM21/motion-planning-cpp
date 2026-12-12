import numpy as np
import pytest

import mpcpp
from mpcpp.worlds import random_room, warehouse


def corridor():
    b = np.zeros((20, 30), bool)
    b[5:, 10] = True   # wall with a gap at the top
    b[:15, 20] = True  # wall with a gap at the bottom
    return b


def test_grid_round_trip_and_searches_agree():
    b = corridor()
    g = mpcpp.Grid(b)
    assert (g.width, g.height) == (30, 20)
    assert (g.blocked == b).all()
    costs = {a: g.search((2, 18), (28, 2), a) for a in ("dijkstra", "astar", "jps", "theta", "lazy_theta")}
    assert all(r.found for r in costs.values())
    assert costs["astar"].cost == pytest.approx(costs["dijkstra"].cost)
    assert costs["jps"].cost == pytest.approx(costs["dijkstra"].cost)
    assert costs["theta"].cost < costs["astar"].cost
    assert costs["lazy_theta"].cost < costs["astar"].cost
    assert costs["jps"].expanded < costs["astar"].expanded < costs["dijkstra"].expanded
    p = costs["astar"].path
    assert tuple(p[0]) == (2, 18) and tuple(p[-1]) == (28, 2)
    assert not b[p[:, 1], p[:, 0]].any()


def test_no_path_through_a_closed_wall():
    b = np.zeros((10, 10), bool)
    b[:, 5] = True
    g = mpcpp.Grid(b)
    assert not g.search((1, 1), (8, 8)).found
    assert not g.sample((1.5, 1.5), (8.5, 8.5), "rrt_connect", step=2.0, time_ms=50).found


def test_samplers_return_paths_between_the_endpoints():
    g = mpcpp.Grid(corridor())
    for algo in mpcpp.SAMPLERS:
        r = g.sample((2.5, 18.5), (28.5, 2.5), algo, step=2.0, time_ms=200, seed=3)
        assert r.found, algo
        assert np.allclose(r.path[0], (2.5, 18.5)) and np.allclose(r.path[-1], (28.5, 2.5))
        assert r.cost == pytest.approx(np.linalg.norm(np.diff(r.path, axis=0), axis=1).sum())
        s = g.shortcut(r.path)
        assert s.cost <= r.cost + 1e-9


def test_rrt_star_trace_is_decreasing():
    g = mpcpp.Grid(corridor())
    r = g.sample((2.5, 18.5), (28.5, 2.5), "informed_rrt_star", step=2.0, time_ms=300)
    assert len(r.trace) >= 2
    assert (np.diff(r.trace[:, 2]) < 0).all()
    assert r.cost == pytest.approx(r.trace[-1, 2])


def test_world_planners_and_trajectory():
    sc = warehouse()
    w = sc.world()
    assert w.free([sc.start, sc.goal]).all()
    v = w.plan(sc.start, sc.goal, "voxel_astar", 0.2)
    assert v.found and v.cost > np.linalg.norm(sc.goal - sc.start)
    r = w.plan(sc.start, sc.goal, "rrt_connect", 0.5, time_ms=500)
    assert r.found
    path = w.shortcut(r.path)
    assert all(w.segment_free(a, b) for a, b in zip(path[:-1], path[1:]))
    traj = w.trajectory(path, k=4, v_max=2.0, a_max=4.0)
    assert traj is not None
    t = np.linspace(0, traj.duration, 3000)
    assert w.free(traj(t)).all()
    assert np.allclose(traj(0.0)[0], sc.start) and np.allclose(traj(traj.duration)[0], sc.goal)
    assert np.linalg.norm(traj(t, 1), axis=1).max() <= 2.0 * 1.01
    assert np.linalg.norm(traj(t, 2), axis=1).max() <= 4.0 * 1.01


def test_coarse_voxels_miss_the_door():
    w = warehouse().world()
    sc = warehouse()
    assert not w.plan(sc.start, sc.goal, "voxel_astar", 0.4).found


def test_polynomial_derivatives_match_finite_differences():
    wp = [[0, 0, 1], [1, 1, 1.5], [2, 0, 1], [3, 1, 2]]
    traj = mpcpp.min_derivative(wp, [1.0, 0.7, 1.2], k=4)
    t = np.linspace(0.05, traj.duration - 0.05, 50)
    h = 1e-5
    for r in range(1, 4):
        fd = (traj(t + h, r - 1) - traj(t - h, r - 1)) / (2 * h)
        assert np.allclose(traj(t, r), fd, atol=1e-4 * (1 + np.abs(fd).max()))


def test_random_rooms_are_reproducible():
    a, b = random_room(3), random_room(3)
    assert np.array_equal(a.boxes, b.boxes) and np.array_equal(a.start, b.start)


def test_flight_tracks_a_min_snap_trajectory():
    pytest.importorskip("quadbench")
    from mpcpp.flight import PolyReference, fly
    sc = warehouse()
    w = sc.world()
    path = w.shortcut(w.plan(sc.start, sc.goal, "rrt_connect", 0.5, time_ms=500).path)
    traj = w.trajectory(path, k=4, v_max=1.0, a_max=2.0)
    _, m = fly(PolyReference(traj), traj.duration, w)
    assert not m["crashed"] and not m["collided"]
    assert m["max_error"] < 0.1
