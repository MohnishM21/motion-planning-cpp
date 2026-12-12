"""3D planning and flight benchmark at Crazyflie scale.

    python scripts/drone_benchmark.py [--rooms 30] [--workers 8]

1. Planners: voxel A* at four resolutions against RRT, RRT-Connect, RRT* and Informed RRT*
   (5 seeds, 1 s budget for the asymptotically optimal two) in the warehouse and in random
   rooms. Every path is shortcut greedily before its length is compared.
2. Flights: the same route turned into minimum-acceleration, minimum-jerk and minimum-snap
   trajectories, and into straight stop-and-go segments, each scaled to the same speed and
   acceleration limits, then flown by the geometric SE(3) controller on the simulated
   Crazyflie (motor lag and drag on). The warehouse route is flown at 1 to 5 m/s; random rooms
   at 3 m/s.
Writes results/drone/planners.csv, flights.csv and warehouse_flight.npz (for the animation).
"""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "drone"
RESOLUTIONS = (0.4, 0.2, 0.1, 0.05)
SAMPLERS = ("rrt", "rrt_connect", "rrt_star", "informed_rrt_star")
STEP = 0.5
BUDGET_MS = 1000.0
CHECKPOINTS_MS = (1, 10, 100, 1000)
SPEEDS = (1.0, 2.0, 3.0, 4.0, 5.0)
KINDS = ("min_accel", "min_jerk", "min_snap", "stop_and_go")


def scene(name):
    from mpcpp.worlds import random_room, warehouse
    return warehouse() if name == "warehouse" else random_room(int(name[4:]))


def length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def plan_scene(name):
    sc = scene(name)
    w = sc.world()
    rows = []
    for res in RESOLUTIONS:
        r = w.plan(sc.start, sc.goal, "voxel_astar", res)
        rows.append({"scene": name, "planner": f"voxel_astar_{res}", "seed": 0, "found": r.found,
                     "first_ms": r.build_ms + r.search_ms, "build_ms": r.build_ms, "raw_length": r.cost,
                     "shortcut_length": length(w.shortcut(r.path)) if r.found else np.inf, "voxels": r.voxels})
    for algo in SAMPLERS:
        for seed in range(1, 6):
            budget = BUDGET_MS if algo in ("rrt_star", "informed_rrt_star") else 2000.0
            r = w.plan(sc.start, sc.goal, algo, STEP, time_ms=budget, seed=seed)
            row = {"scene": name, "planner": algo, "seed": seed, "found": r.found, "first_ms": r.first_time_ms,
                   "raw_length": r.cost, "first_length": r.first_cost,
                   "shortcut_length": length(w.shortcut(r.path)) if r.found else np.inf}
            for ms in CHECKPOINTS_MS:
                hit = r.trace[r.trace[:, 0] <= ms, 2] if len(r.trace) else []
                row[f"length@{ms}"] = float(min(hit)) if len(hit) else np.inf
            rows.append(row)
    return rows


def route(sc, w):
    """Reference route for the flights: Informed RRT* (seed 1, 30,000 iterations, so the route does
    not depend on how fast the machine is), shortcut."""
    r = w.plan(sc.start, sc.goal, "informed_rrt_star", STEP, time_ms=1e9, seed=1, max_iterations=30_000)
    return w.shortcut(r.path) if r.found else None


def fly_one(job):
    from mpcpp.flight import PolyReference, StopAndGo, fly
    name, path, kind, v, keep_log = job
    sc = scene(name)
    w = sc.world()
    a = 2.0 * v
    base = {"scene": name, "kind": kind, "v_max": v, "a_max": a}
    if kind == "stop_and_go":
        ref = StopAndGo(path, v, a)
        T, ins = ref.end, 0
    else:
        traj = w.trajectory(path, k={"min_accel": 2, "min_jerk": 3, "min_snap": 4}[kind], v_max=v, a_max=a)
        if traj is None:
            return {**base, "planned": False}, None
        ref, T, ins = PolyReference(traj), traj.duration, traj.insertions
    res, m = fly(ref, T, w)
    log = None
    if keep_log:
        log = {"t": res.t, "pos": res.x[:, :3], "ref": res.ref_pos, "quat": res.x[:, 6:10], "path": path}
    return {**base, "planned": True, "insertions": ins, **m}, log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rooms", type=int, default=30)
    ap.add_argument("--flight-rooms", type=int, default=20)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--part", choices=("all", "planners", "flights"), default="all")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    names = ["warehouse"] + [f"room{i}" for i in range(args.rooms)]

    if args.part in ("all", "planners"):
        rows = []
        with ProcessPoolExecutor(args.workers) as ex:
            for out in ex.map(plan_scene, names):
                rows += out
                print("planned", out[0]["scene"], flush=True)
        write(OUT / "planners.csv", rows)
    if args.part == "planners":
        return

    jobs = []
    for name in ["warehouse"] + names[1:1 + args.flight_rooms]:
        sc = scene(name)
        path = route(sc, sc.world())
        if path is None:
            continue
        speeds = SPEEDS if name == "warehouse" else (3.0,)
        for v in speeds:
            for kind in KINDS:
                jobs.append((name, path, kind, v, name == "warehouse" and v == 3.0))
    flights, logs = [], {}
    with ProcessPoolExecutor(args.workers) as ex:
        for row, log in ex.map(fly_one, jobs):
            flights.append(row)
            if log is not None:
                logs[row["kind"]] = log
            print("flew", row["scene"], row["kind"], row["v_max"], flush=True)
    write(OUT / "flights.csv", flights)
    np.savez_compressed(OUT / "warehouse_flight.npz",
                        **{f"{k}_{f}": v for k, log in logs.items() for f, v in log.items()})


def write(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
