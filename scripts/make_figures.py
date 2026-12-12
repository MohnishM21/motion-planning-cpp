"""README figures, each in a light and a dark version, from the files in results/.

    python scripts/make_figures.py
"""

import csv
import math
from collections import defaultdict
from pathlib import Path

import matplotlib
import matplotlib.ticker

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
FIG = RES / "figures"

# Same categorical order and steps as the other repositories in this portfolio, checked for
# colour-vision-deficiency separation on both surfaces. Identity is also carried by labels.
THEMES = {
    "light": {"surface": "#ffffff", "text": "#0b0b0b", "muted": "#52514e", "grid": "#e8e7e3", "faint": "#d6d5d0",
              "series": ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]},
    "dark": {"surface": "#0d1117", "text": "#ffffff", "muted": "#c3c2b7", "grid": "#262b33", "faint": "#3a3f47",
             "series": ["#3987e5", "#d95926", "#199e70", "#c98500"]},
}
NAMES = {"dijkstra": "Dijkstra", "astar": "A*", "jps": "JPS", "theta": "Theta*", "lazy_theta": "Lazy Theta*",
         "wastar1.5": "Weighted A* (1.5)", "wastar3": "Weighted A* (3)", "rrt": "RRT", "rrt_connect": "RRT-Connect",
         "rrt_star": "RRT*", "informed_rrt_star": "Informed RRT*", "min_accel": "Minimum acceleration",
         "min_jerk": "Minimum jerk", "min_snap": "Minimum snap", "stop_and_go": "Straight lines, stop at corners"}


def apply(theme):
    th = THEMES[theme]
    plt.rcParams.update({
        "figure.facecolor": th["surface"], "axes.facecolor": th["surface"], "savefig.facecolor": th["surface"],
        "text.color": th["text"], "axes.labelcolor": th["muted"], "axes.edgecolor": th["grid"],
        "xtick.color": th["muted"], "ytick.color": th["muted"], "axes.grid": True, "grid.color": th["grid"],
        "axes.axisbelow": True, "grid.linewidth": 0.8, "axes.spines.top": False, "axes.spines.right": False,
        "font.size": 10, "axes.titlesize": 11, "axes.titleweight": "bold", "legend.frameon": False,
        "lines.linewidth": 2.0,
    })
    return th


def save(fig, stem, theme):
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / f"{stem}_{theme}.png", dpi=150, bbox_inches="tight")
    plt.close(fig)


def read(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


# ---------------------------------------------------------------- grid search speed

GRID_ALGOS = ["astar", "lazy_theta", "jps", "dijkstra"]  # fixed colour slots 1-4


def summarize_grid():
    """Median time per length bin from the raw timing rows (large, not committed)."""
    raw = RES / "raw" / "grid_timing.csv"
    out = RES / "grid" / "timing_summary.csv"
    if raw.exists():
        edges = 2.0 ** np.arange(0, 21)  # power-of-two length bins, 1 to 2^20 cells
        groups = defaultdict(list)
        for r in read(raw):
            b = int(np.searchsorted(edges, float(r["optimal"]), side="right")) - 1
            groups[(r["set"], b, r["algo"])].append((float(r["time_us"]), float(r["expanded"]),
                                                     float(r["cost"]) / max(float(r["optimal"]), 1e-9)))
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["set", "length_lo", "length_hi", "algo", "queries", "median_ms", "median_expanded",
                        "median_cost_ratio"])
            for (s, b, a), v in sorted(groups.items()):
                v = np.array(v)
                w.writerow([s, edges[b], edges[b + 1], a, len(v), np.median(v[:, 0]) / 1000, np.median(v[:, 1]),
                            np.median(v[:, 2])])
        per_set = defaultdict(list)
        for (s, _, a), v in groups.items():
            per_set[(s, a)] += v
        with open(RES / "grid" / "timing_by_set.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["set", "algo", "queries", "median_ms", "mean_ms", "p95_ms", "median_expanded",
                        "median_cost_ratio", "max_cost_ratio"])
            for (s, a), v in sorted(per_set.items()):
                v = np.array(v)
                t = v[:, 0] / 1000
                w.writerow([s, a, len(v), f"{np.median(t):.4f}", f"{t.mean():.4f}", f"{np.percentile(t, 95):.4f}",
                            int(np.median(v[:, 1])), f"{np.median(v[:, 2]):.4f}", f"{v[:, 2].max():.4f}"])
    return read(out)


def grid_speed(rows, theme):
    th = apply(theme)
    sets = [("street", "Street maps (city blocks)"), ("dao", "Game maps (Dragon Age)"), ("maze", "Mazes")]
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.6), sharey=True)
    for ax, (s, title) in zip(axes, sets):
        for i, a in enumerate(GRID_ALGOS):
            pts = sorted((math.sqrt(num(r["length_lo"]) * num(r["length_hi"])), num(r["median_ms"]))
                         for r in rows if r["set"] == s and r["algo"] == a and int(r["queries"]) >= 20)
            if pts:
                x, y = zip(*pts)
                ax.plot(x, y, color=th["series"][i], label=NAMES[a], marker="o", markersize=4)
        ax.set_xscale("log", base=2)
        ax.set_yscale("log")
        ax.set_xticks([4, 16, 64, 256, 1024, 4096])
        ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:,.0f}"))
        ax.xaxis.set_minor_locator(matplotlib.ticker.NullLocator())
        ax.yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}"))
        ax.set_title(title, loc="left")
        ax.set_xlabel("optimal path length (cells)")
    axes[0].set_ylabel("median time per query (ms)")
    handles, labels = axes[0].get_legend_handles_labels()
    order = [labels.index(NAMES[a]) for a in ("dijkstra", "astar", "jps", "lazy_theta")]
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.legend([handles[i] for i in order], [labels[i] for i in order], loc="lower center", ncol=4,
               labelcolor=th["text"])
    save(fig, "grid_speed", theme)


# ---------------------------------------------------------------- sampling vs search (2D)

def anytime(rows, theme):
    """Path quality against time on the open maps (street and game sets). Success rates on the
    mazes are a table in the README (all or nothing, so bars add little)."""
    th = apply(theme)
    fig, ax = plt.subplots(figsize=(8.4, 4.6))
    open_maps = [r for r in rows if r["group"] in ("street", "dao")]
    checkpoints = sorted(int(k.split("@")[1]) for k in rows[0] if k.startswith("cost@"))
    for i, algo in enumerate(("rrt_star", "informed_rrt_star")):
        runs = [r for r in open_maps if r["planner"] == algo]
        ratio = np.array([[num(r[f"cost@{c}"]) / num(r["optimal"]) for c in checkpoints] for r in runs])
        med = np.median(ratio, axis=0)  # inf (no path yet) counts as worse than any path
        ok = np.isfinite(med)
        ax.plot(np.array(checkpoints)[ok], med[ok], color=th["series"][i], marker="o", markersize=4,
                label=f"{NAMES[algo]}: best path so far")
    # (planner, cost column, label offset in points, horizontal alignment)
    marks = [("jps", "first_cost", (6, 5), "left"), ("astar", "first_cost", (6, 5), "left"),
             ("lazy_theta", "first_cost", (0, -14), "center"), ("theta", "first_cost", (0, 7), "center"),
             ("rrt_connect", "first_cost", (-7, 4), "right"), ("rrt", "first_cost", (7, 4), "left"),
             ("rrt_connect", "shortcut_cost", (6, 6), "left"), ("rrt", "shortcut_cost", (6, -13), "left")]
    for algo, ccol, offset, ha in marks:
        runs = [r for r in open_maps if r["planner"] == algo and r["found"] == "True"]
        t = np.median([num(r["first_ms"]) + (num(r.get("shortcut_ms")) if ccol == "shortcut_cost" else 0) for r in runs])
        c = np.median([num(r[ccol]) / num(r["optimal"]) for r in runs])
        search = algo in ("astar", "jps", "theta", "lazy_theta")
        ax.scatter([t], [c], s=46, color=th["text"] if search else th["series"][2], edgecolor=th["surface"],
                   linewidth=2, zorder=3, marker="s" if search else "D")
        label = NAMES[algo] + (" + shortcut" if ccol == "shortcut_cost" else "")
        ax.annotate(label, (t, c), xytext=offset, textcoords="offset points", fontsize=8.5, color=th["text"], ha=ha)
    ax.axhline(1.0, color=th["muted"], linewidth=1, linestyle=(0, (4, 3)))
    ax.annotate("optimal 8-connected path", (2000, 1.0), xytext=(0, 4), textcoords="offset points", fontsize=8,
                color=th["muted"], ha="right")
    ax.set_xscale("log")
    ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}"))
    ax.set_ylim(0.925, 1.29)
    ax.set_xlabel("time (ms)")
    ax.set_ylabel("path length / optimal 8-connected length")
    ax.set_title("Path quality against time, street and game maps (median of 20 queries)", loc="left")
    ax.scatter([], [], s=46, color=th["text"], marker="s", label="grid search (exact or any-angle)")
    ax.scatter([], [], s=46, color=th["series"][2], marker="D", label="RRT and RRT-Connect, first path")
    ax.legend(loc="upper right", fontsize=8.5, labelcolor=th["text"])
    save(fig, "anytime", theme)


def example_paths(theme):
    import mpcpp
    th = apply(theme)
    grid = mpcpp.Grid.load(ROOT / "data" / "movingai" / "street" / "Berlin_0_512.map")
    s, g = (10, 10), (500, 480)
    a = grid.search(s, g, "astar")
    lt = grid.search(s, g, "lazy_theta")
    rc = grid.sample(np.add(s, 0.5), np.add(g, 0.5), "rrt_connect", step=16, seed=2)
    ir = grid.sample(np.add(s, 0.5), np.add(g, 0.5), "informed_rrt_star", step=16, time_ms=1000, seed=2)
    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    img = np.where(grid.blocked, 1.0, 0.0)
    cmap = matplotlib.colors.ListedColormap([th["surface"], th["faint"]])
    ax.imshow(img, cmap=cmap, origin="upper", interpolation="nearest")
    series = [(a.path + 0.5, f"A* {a.cost:.0f} cells, {a.time_ms:.0f} ms", 0),
              (lt.path + 0.5, f"Lazy Theta* {lt.cost:.0f}, {lt.time_ms:.0f} ms", 1),
              (rc.path, f"RRT-Connect {rc.cost:.0f}, {rc.first_time_ms:.1f} ms", 2),
              (ir.path, f"Informed RRT* {ir.cost:.0f} after 1 s", 3)]
    for path, label, i in series:  # Informed RRT* dashed: it converges onto the Lazy Theta* path
        ax.plot(path[:, 0] - 0.5, path[:, 1] - 0.5, color=th["series"][i], label=label,
                linewidth=2.4 if i == 1 else 1.8, linestyle=(0, (3, 2)) if i == 3 else "-")
    ax.scatter([s[0], g[0]], [s[1], g[1]], s=40, color=th["text"], zorder=4)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_title("Berlin 512 x 512, one query", loc="left")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.17), ncol=2, fontsize=8.5, labelcolor=th["text"])
    save(fig, "example_paths", theme)


# ---------------------------------------------------------------- 3D planners and flights

def planners_3d(rows, theme):
    th = apply(theme)
    scenes = sorted({r["scene"] for r in rows})
    best = {s: min(num(r["shortcut_length"]) for r in rows if r["scene"] == s) for s in scenes}
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    planners = [f"voxel_astar_{x}" for x in ("0.4", "0.2", "0.1", "0.05")] + \
        ["rrt", "rrt_connect", "rrt_star", "informed_rrt_star"]
    vox = []
    for p in planners:
        runs = [r for r in rows if r["planner"] == p]
        found = [r for r in runs if r["found"] == "True"]
        if not found:
            continue
        t = np.median([num(r["first_ms"]) if p.startswith("voxel") or p in ("rrt", "rrt_connect") else 1000.0
                       for r in found])
        y = np.median([num(r["shortcut_length"]) / best[r["scene"]] for r in found])
        rate = f"\n{100 * len(found) / len(runs):.0f}% found a path" if len(found) < len(runs) else ""
        voxel = p.startswith("voxel")
        colour = th["series"][0] if voxel else th["series"][1]
        ax.scatter([t], [y], s=50, color=colour, edgecolor=th["surface"], linewidth=2, zorder=3,
                   marker="s" if voxel else "D")
        name = f"voxel A* {p.split('_')[-1]} m" if voxel else NAMES[p] + (" (1 s)" if "star" in p else "")
        left = p in ("rrt_star", "informed_rrt_star")
        ax.annotate(f"{name}{rate}", (t, y), xytext=(-8, 0) if left else (7, 2), textcoords="offset points",
                    fontsize=8.5, color=th["text"], ha="right" if left else "left",
                    va="center" if left else "bottom")
        if voxel:
            vox.append((t, y))
    if vox:
        ax.plot(*zip(*vox), color=th["series"][0], linewidth=1.2, zorder=2)
    ax.set_xscale("log")
    ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}"))
    ax.set_xlim(right=4000)
    ax.set_ylim(0.995, 1.145)
    ax.set_xlabel("time to a path (ms; voxel times include building the grid; RRT* variants run their full 1 s)")
    ax.set_ylabel("length after shortcutting / best found")
    ax.set_title(f"3D planning in {len(scenes)} scenes (median over scenes and seeds)", loc="left")
    ax.scatter([], [], s=50, color=th["series"][0], marker="s", label="voxel A* (resolution)")
    ax.scatter([], [], s=50, color=th["series"][1], marker="D", label="sampling (continuous space)")
    ax.legend(loc="upper right", fontsize=8.5, labelcolor=th["text"])
    save(fig, "planners_3d", theme)


KINDS = ["min_snap", "stop_and_go", "min_jerk", "min_accel"]  # colour slots 1-4


def speed_sweep(rows, theme):
    """Warehouse flights, one point per speed limit. x is the average speed along the route, so the
    trajectory types are compared at equal flight time rather than at equal limits."""
    th = apply(theme)
    route = np.load(RES / "drone" / "warehouse_flight.npz")["stop_and_go_path"]
    length = float(np.linalg.norm(np.diff(route, axis=0), axis=1).sum())
    wh = [r for r in rows if r["scene"] == "warehouse" and r.get("planned") == "True"]
    panels = [("rms_error", 100, "RMS tracking error (cm)"), ("saturated_pct", 1, "time at a rotor limit (%)"),
              ("min_clearance", 100, "closest approach to an obstacle (cm)")]
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.6))
    for ax, (key, scale, label) in zip(axes, panels):
        for i, kind in enumerate(KINDS):
            pts = sorted((length / num(r["duration"]), scale * num(r[key])) for r in wh if r["kind"] == kind)
            if pts:
                ax.plot(*zip(*pts), color=th["series"][i], marker="o", markersize=5, label=NAMES[kind])
        ax.set_xlabel(f"average speed over the {length:.1f} m route (m/s)")
        ax.set_title(label, loc="left")
    axes[2].axhline(7, color=th["muted"], linewidth=1, linestyle=(0, (4, 3)))
    axes[2].annotate("rotor tips touch (7 cm)", (axes[2].get_xlim()[0], 7), xytext=(4, 4), textcoords="offset points",
                     fontsize=8, color=th["muted"])
    handles, labels = axes[0].get_legend_handles_labels()
    order = [labels.index(NAMES[k]) for k in ("min_accel", "min_jerk", "min_snap", "stop_and_go") if NAMES[k] in labels]
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.legend([handles[i] for i in order], [labels[i] for i in order], loc="lower center", ncol=4,
               labelcolor=th["text"])
    save(fig, "speed_sweep", theme)


def box_faces(b):
    x0, y0, z0, x1, y1, z1 = b
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    idx = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]
    return [v[i] for i in idx]


def flight_gif(theme, kind="min_snap", fps=12, scale=5.0):
    from mpcpp.worlds import warehouse
    th = apply(theme)
    data = np.load(RES / "drone" / "warehouse_flight.npz")
    t, pos, quat, path = (data[f"{kind}_{f}"] for f in ("t", "pos", "quat", "path"))
    sc = warehouse()
    fig = plt.figure(figsize=(7.6, 5.0))
    ax = fig.add_subplot(projection="3d", computed_zorder=False)
    fig.subplots_adjust(0, 0, 1, 1)
    faces = [f for b in sc.boxes for f in box_faces(b)]
    ax.add_collection3d(Poly3DCollection(faces, facecolor=th["faint"], edgecolor=th["grid"], linewidth=0.4,
                                         alpha=0.55))
    ax.plot(*path.T, color=th["muted"], linewidth=1.0, linestyle=(0, (3, 3)))
    trail, = ax.plot([], [], [], color=th["series"][0], linewidth=2.2)
    arms = [ax.plot([], [], [], color=th["series"][1], linewidth=2.4)[0] for _ in range(2)]
    label = fig.text(0.03, 0.905, "", color=th["text"], fontsize=10, family="monospace")
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 8)
    ax.set_zlim(0, 3)
    ax.set_box_aspect((12, 8, 3.6), zoom=1.08)
    ax.view_init(elev=42, azim=-58)
    fig.text(0.03, 0.95, "Minimum-snap trajectory through the warehouse, flown by the geometric controller",
             color=th["text"], fontsize=10.5, fontweight="bold")
    fig.text(0.03, 0.03, "room 12 x 8 x 3 m    dashed: planned route (Informed RRT* + shortcut)    drone drawn 5x actual size",
             color=th["muted"], fontsize=8.5)
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_pane_color(matplotlib.colors.to_rgba(th["surface"]))
        axis.line.set_color(th["grid"])
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_zticks([])
    ax.grid(False)
    speed = np.linalg.norm(np.gradient(pos, t, axis=0), axis=1)
    step = max(1, int(round(1.0 / fps / (t[1] - t[0]))))
    frames = list(range(0, len(t), step))
    frames += [frames[-1]] * fps  # hold the last frame for a second

    def quat_R(q):
        w, x, y, z = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    def draw(i):
        trail.set_data_3d(*pos[: i + 1].T)
        R = quat_R(quat[i])
        L = 0.0397 * scale * 2  # arm length, drawn enlarged so the attitude is visible
        for k, d in enumerate(([1, 1, 0], [1, -1, 0])):
            a = R @ (np.array(d) / math.sqrt(2) * L)
            arms[k].set_data_3d(*np.array([pos[i] - a, pos[i] + a]).T)
        label.set_text(f"t = {t[i]:4.1f} s   speed {speed[i]:3.1f} m/s")
        return [trail, *arms, label]

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    FIG.mkdir(parents=True, exist_ok=True)
    anim.save(FIG / f"flight_{theme}.gif", writer=PillowWriter(fps=fps), dpi=90)
    plt.close(fig)


def main():
    grid_rows = summarize_grid() if (RES / "raw" / "grid_timing.csv").exists() or \
        (RES / "grid" / "timing_summary.csv").exists() else None
    samp = read(RES / "sampling" / "runs.csv") if (RES / "sampling" / "runs.csv").exists() else None
    plan3 = read(RES / "drone" / "planners.csv") if (RES / "drone" / "planners.csv").exists() else None
    flights = read(RES / "drone" / "flights.csv") if (RES / "drone" / "flights.csv").exists() else None
    for theme in ("light", "dark"):
        if grid_rows:
            grid_speed(grid_rows, theme)
        if samp:
            anytime(samp, theme)
        if (ROOT / "data" / "movingai" / "street").exists():
            example_paths(theme)
        if plan3:
            planners_3d(plan3, theme)
        if flights:
            speed_sweep(flights, theme)
        if (RES / "drone" / "warehouse_flight.npz").exists():
            flight_gif(theme)
    print("figures in", FIG)


if __name__ == "__main__":
    main()
