"""Sampling planners against grid search on Moving AI maps.

    python scripts/sampling_benchmark.py [--budget-ms 2000] [--seeds 3] [--workers 8]

Picks long scenarios from the street, game (dao) and maze sets (mazes with corridors 1 to 32
cells wide), then runs RRT, RRT-Connect, RRT* and Informed RRT* with several seeds, and
A*, JPS, Theta* and Lazy Theta* once. Costs are divided by the published optimal 8-connected
length, so values below 1 are any-angle paths shorter than the best grid path.
Writes results/sampling/runs.csv and results/sampling/scenarios.csv.
"""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "movingai"
OUT = ROOT / "results" / "sampling"
SAMPLERS = ("rrt", "rrt_connect", "rrt_star", "informed_rrt_star")
SEARCHES = ("astar", "jps", "theta", "lazy_theta")
CHECKPOINTS_MS = (1, 3, 10, 30, 100, 300, 1000, 2000)


def load_scen(path):
    rows = []
    for line in path.read_text().splitlines()[1:]:
        f = line.split("\t")
        if len(f) == 9:
            rows.append({"bucket": int(f[0]), "map": f[1], "start": (int(f[4]), int(f[5])),
                         "goal": (int(f[6]), int(f[7])), "optimal": float(f[8])})
    return rows


def pick(per_group=10, seed=0):
    """Long scenarios (top fifth of each map's buckets), a few maps per group."""
    rng = np.random.default_rng(seed)
    groups = {"street": sorted((DATA / "street").glob("*.scen")), "dao": sorted((DATA / "dao").glob("*.scen"))}
    for width in (1, 4, 16, 32):
        groups[f"maze-{width}"] = sorted((DATA / "maze").glob(f"maze512-{width}-*.scen"))
    chosen = []
    for group, files in groups.items():
        for f in rng.choice(files, size=min(per_group, len(files)), replace=False):
            rows = load_scen(f)
            top = max(r["bucket"] for r in rows)
            long = [r for r in rows if r["bucket"] >= 0.8 * top]
            r = long[rng.integers(len(long))]
            chosen.append({"group": group, "set": f.parent.name, **r})
    return chosen


def run(job):
    import mpcpp
    scen, budget_ms, seeds = job
    grid = mpcpp.Grid.load(DATA / scen["set"] / scen["map"])
    step = max(grid.width, grid.height) / 32.0
    start = np.array(scen["start"]) + 0.5
    goal = np.array(scen["goal"]) + 0.5
    rows = []
    base = {"group": scen["group"], "map": scen["map"], "optimal": scen["optimal"], "step": step}
    for algo in SEARCHES:
        r = grid.search(scen["start"], scen["goal"], algo)
        rows.append({**base, "planner": algo, "seed": 0, "found": r.found, "first_ms": r.time_ms,
                     "first_cost": r.cost, "final_cost": r.cost, "time_ms": r.time_ms,
                     "expanded": r.expanded, "los_checks": r.los_checks})
    for algo in SAMPLERS:
        for seed in range(1, seeds + 1):
            r = grid.sample(start, goal, algo, step=step, time_ms=budget_ms, seed=seed)
            row = {**base, "planner": algo, "seed": seed, "found": r.found, "first_ms": r.first_time_ms,
                   "first_cost": r.first_cost, "final_cost": r.cost, "time_ms": r.time_ms}
            if r.found and algo in ("rrt", "rrt_connect"):  # greedy shortcut, timed separately
                sc = grid.shortcut(r.path)
                row["shortcut_cost"], row["shortcut_ms"] = sc.cost, sc.time_ms
            for ms in CHECKPOINTS_MS:  # best cost found by each time
                hit = r.trace[r.trace[:, 0] <= ms, 2] if len(r.trace) else []
                row[f"cost@{ms}"] = float(min(hit)) if len(hit) else np.inf
            rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--budget-ms", type=float, default=2000.0)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--per-group", type=int, default=10)
    ap.add_argument("--workers", type=int, default=8)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    scens = pick(args.per_group)
    with open(OUT / "scenarios.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, ["group", "set", "map", "bucket", "start", "goal", "optimal"])
        w.writeheader()
        for s in scens:
            w.writerow(s)
    rows = []
    with ProcessPoolExecutor(args.workers) as ex:
        for i, out in enumerate(ex.map(run, [(s, args.budget_ms, args.seeds) for s in scens]), 1):
            rows += out
            print(f"{i}/{len(scens)} {out[0]['group']} {out[0]['map']}", flush=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(OUT / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {len(rows)} rows")


if __name__ == "__main__":
    main()
