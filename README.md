# Motion Planning in C++: from Grid Search to Flyable Drone Trajectories

[![ci](https://github.com/MohnishM21/motion-planning-cpp/actions/workflows/ci.yml/badge.svg)](https://github.com/MohnishM21/motion-planning-cpp/actions/workflows/ci.yml)

A C++17 motion-planning library, written from scratch with no dependencies, and
three experiments on it:
- **grid search on the Moving AI benchmarks**: Dijkstra, A\*, weighted A\*, Jump Point Search,
  Theta\* and Lazy Theta\*, checked against the published optimal length of
  every scenario in three benchmark sets (980,110 queries);
- **search against sampling** on the same maps: RRT, RRT-Connect, RRT\* and Informed RRT\*;
- **planning and flying in 3D**: voxel A\* and the samplers in a cluttered warehouse,
  then minimum-acceleration, minimum-jerk and minimum-snap trajectories flown by
  a simulated Crazyflie with a geometric controller.

The planners are a C++ library ([`include/mp`](include/mp), [`src`](src)) with a
small C API. A Python package (`mpcpp`, ctypes, no build step beyond CMake)
runs the experiments and makes the figures. The flight simulator and controller
come from my [quadrotor control benchmark](https://github.com/MohnishM21/quadrotor-control-benchmark).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/flight_dark.gif">
  <img alt="A simulated quadrotor flies a minimum-snap trajectory through a warehouse: over shelves, through a door in a wall and between pillars to the far corner." src="results/figures/flight_light.gif">
</picture>

*The warehouse route at a 3 m/s speed limit: Informed RRT\* finds a path in 3D,
shortcutting removes detours, and a minimum-snap polynomial through the
remaining waypoints is flown by the geometric controller. Peak speed is 2.97 m/s,
RMS tracking error 3.4 cm, and the rotors never saturate.*

## Findings

1. **A\* and JPS are exact on every benchmark scenario.** On all 980,110
   scenarios of the street, maze and game-map sets they return the published
   optimal length to within 5.3 × 10⁻⁷ cells (floating-point rounding), and
   every path is checked cell by cell for collisions.
2. **Jump Point Search is the fastest exact search by an order of magnitude.**
   At the median it is 15 to 23 times faster than A\* and returns the same
   optimal paths. Weighted A\* with w = 3 is slightly faster at the median on
   street maps (0.22 against 0.29 ms), but its paths are up to 68% longer and its slow queries are much slower
   (95th percentile 9.1 ms against 2.7 ms). JPS has one weak spot: on open maps,
   for paths under about 64 cells it is slower than plain A\*, because every jump
   scans far across open space before finding a reason to stop.
3. **On 2D maps, search beats sampling.** On open maps the samplers' strength
   is the first path: RRT-Connect finds one in 0.4 ms on street maps, but it is
   25% longer than optimal. To match the any-angle path that Lazy Theta\*
   returns in 45 ms, Informed RRT\* needs about 100 ms and RRT\* about 2 s. In
   mazes with corridors 1 to 16 cells wide, no sampler found a path in any of
   360 runs; JPS solves the same queries in 1 to 6 ms.
4. **In 3D, sampling wins.** In a warehouse and 30 random rooms, RRT-Connect
   finds a path in 0.1 to 0.2 ms, every time. Voxel A\* needs 0.2 m voxels just
   to fit through the warehouse door, and each halving of the voxel size costs
   8 times the voxels and 5 to 12 times the time. In the warehouse, even 5 cm
   voxels (2.3 million, 0.3 s) give a path 4% longer than the one Informed RRT\*
   finds in 1 s.
5. **Smoother is not more accurate at the same speed.** Flown at the same
   average speed, minimum-acceleration, minimum-jerk and minimum-snap
   trajectories track equally well (about 5 cm RMS at 2.0 to 2.2 m/s). What
   smoothness buys is headroom. Minimum acceleration has a jump in jerk at
   every waypoint, which the controller turns into rotor saturation (1.3% of
   the time at 2.5 m/s); minimum snap never saturated in any of the 25 flights
   it made. The cost is time: under the same speed and acceleration limits a
   minimum-snap flight takes 17 to 40% longer than a minimum-acceleration one,
   because its speed profile is more peaked. For one rest-to-rest segment, peak
   speed is 1.5 times the average for minimum acceleration and 2.19 times for
   minimum snap.
6. **Stopping at corners is the worst option at speed.** Straight lines flown
   rest to rest take about as long as minimum-acceleration polynomials under the
   same limits. But at 2.4 m/s average they spend 37% of the flight at a rotor
   limit, the error grows to 27 cm RMS and the drone flies into an obstacle. At
   the same speed the polynomials stay at 6 cm or less.

## Grid search on the Moving AI benchmarks

The [Moving AI benchmarks](https://movingai.com/benchmarks/grids.html) are
the standard test set for grid pathfinding: maps from real cities, games and
mazes, each with thousands of start-goal queries and their optimal lengths.
Moves are 8-connected, diagonals cost √2, and a diagonal move may not cut the
corner of a blocked cell. Every planner here uses the same rule, so the
published lengths are ground truth.

| Set | Maps | Scenarios | A\* = optimal | JPS = optimal | Invalid paths |
|---|---:|---:|---:|---:|---:|
| Street (city maps, 256 to 1024 cells) | 90 | 197,490 | 197,490 | 197,490 | 0 |
| Maze (corridor widths 1 to 32) | 60 | 627,000 | 627,000 | 627,000 | 0 |
| Dragon Age: Origins | 156 | 155,620 | 155,620 | 155,620 | 0 |

**Speed.** Every 20th scenario of every map (49,082 queries) was timed with
every search, one query at a time on one thread. Median time per query, and
path length relative to the published optimum:

| Search | Street | Game maps | Mazes | Path length / optimal: median per set, worst |
|---|---:|---:|---:|---|
| Dijkstra | 34.2 ms | 2.79 ms | 19.2 ms | 1, 1 |
| A\* | 6.82 ms | 1.99 ms | 20.4 ms | 1, 1 |
| Weighted A\*, w = 1.5 | 0.45 ms | 0.74 ms | 17.7 ms | 1.01 to 1.02, 1.25 |
| Weighted A\*, w = 3 | 0.22 ms | 0.40 ms | 13.9 ms | 1.03 to 1.05, 1.68 |
| **JPS** | **0.29 ms** | **0.10 ms** | **1.12 ms** | 1, 1 |
| Theta\* | 29.6 ms | 7.02 ms | 45.5 ms | 0.95 to 0.97, 1 |
| Lazy Theta\* | 9.86 ms | 3.04 ms | 30.6 ms | 0.95 to 0.97, 1 |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/grid_speed_dark.png">
  <img alt="Median query time against optimal path length on street, game and maze maps for Dijkstra, A*, JPS and Lazy Theta*. JPS is fastest beyond about 64 cells on every set; on mazes A* is no faster than Dijkstra." src="results/figures/grid_speed_light.png">
</picture>

- **Heuristics help only where there is open space.** On street maps A\* expands
  9 times fewer cells than Dijkstra. In mazes the straight-line distance says
  almost nothing about the distance along the corridors: A\* expands only 17%
  fewer cells and is no faster.
- **Any-angle paths are 3.5 to 5% shorter** than the best 8-connected path
  (median), and in 49,082 queries never longer. Lazy Theta\* makes 3 to 4
  times fewer line-of-sight checks than Theta\*, which makes it 1.6 to 3 times
  faster. Its paths are not identical but almost: 0.02% longer at the median,
  and between 1.9% shorter and 1.3% longer in the extreme cases.

Full tables: [`results/grid/timing_by_set.csv`](results/grid/timing_by_set.csv)
and, by path length, [`results/grid/timing_summary.csv`](results/grid/timing_summary.csv).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/example_paths_dark.png">
  <img alt="One query on the Berlin map: the A* path follows the 8-connected grid; Lazy Theta* and Informed RRT* take straight lines between building corners and are 5% shorter; RRT-Connect's path is jagged." src="results/figures/example_paths_light.png">
</picture>

*One query on the Berlin map. A\* is restricted to eight directions; Lazy
Theta\* and Informed RRT\* (after 1 s) cut straight between building corners
and are 5% shorter; RRT-Connect is fastest but jagged.*

## Search against sampling (2D)

Sixty long queries (from the top fifth of each map's length buckets): ten
each from street maps, game maps and mazes with corridors 32, 16, 4 and 1 cell
wide. The samplers steer in continuous space with a step of 1/32 of the map
width (16 cells on 512 × 512 maps). Each runs with 3 seeds and a 2 s budget.
Lengths are divided by the optimal 8-connected length, so values below 1 are
any-angle paths that beat the best grid path.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/anytime_dark.png">
  <img alt="Path length against time on street and game maps. JPS gives the optimal grid path in under a millisecond; Lazy Theta* gives a 5% shorter path in about 9 ms; RRT and RRT-Connect find paths 25% longer within 3 ms; RRT* and Informed RRT* fall below the grid optimum after about 30 ms and reach the Lazy Theta* length after about 1 s." src="results/figures/anytime_light.png">
</picture>

| Median over 10 queries | Street: time | Street: length | Game maps: time | Game maps: length |
|---|---:|---:|---:|---:|
| JPS | 1.07 ms | 1 | 0.15 ms | 1 |
| Lazy Theta\* | 45 ms | 0.949 | 3.9 ms | 0.957 |
| RRT-Connect (+ shortcut) | 0.37 ms | 1.249 (1.040) | 1.4 ms | 1.243 (1.059) |
| RRT (+ shortcut) | 1.4 ms | 1.257 (1.026) | 6.2 ms | 1.221 (1.046) |
| RRT\* after 100 ms / 2 s | | 0.962 / 0.950 | | 0.981 / 0.961 |
| Informed RRT\* after 100 ms / 2 s | | 0.952 / 0.948 | | 0.963 / 0.952 |

Mazes are the opposite of open maps:

| Corridor width (cells) | 32 | 16 | 4 | 1 |
|---|---:|---:|---:|---:|
| JPS, median time | 0.80 ms | 1.0 ms | 2.5 ms | 6.3 ms |
| RRT, runs that found a path in 2 s | 30 / 30 | 0 / 30 | 0 / 30 | 0 / 30 |
| RRT-Connect | 30 / 30 | 0 / 30 | 0 / 30 | 0 / 30 |
| RRT\* and Informed RRT\* (each) | 27 / 30 | 0 / 30 | 0 / 30 | 0 / 30 |

This is the narrow-passage problem in its purest form: almost every random
sample lies behind a wall from the nearest tree node. Halving the step to fit
the corridors does not help, nor does 10 times the time. In a 4-cell maze,
RRT-Connect drew 2.2 million samples in 20 s; 10,716 of them extended a tree,
and the trees never met.

## Planning in 3D

Two kinds of scene, at Crazyflie scale. The warehouse (12 × 8 × 3 m) has shelves, a
wall with one 0.8 m door, pillars, crates and a duct. Each of 30 random rooms
(10 × 10 × 3 m) has 14 pillars, 10 boxes and 4 beams. Every obstacle is padded by
0.2 m. Voxel A\* runs at four resolutions; the samplers steer 0.5 m at a time with
5 seeds; RRT\* and Informed RRT\* get 1 s. Every path is shortcut before
lengths are compared, and lengths are divided by the best path found in that
scene.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/planners_3d_dark.png">
  <img alt="Path length after shortcutting against planning time in 3D. Voxel A* trades time for length from 0.4 m (0.4 ms, 7% longer, fails in 2 of 31 scenes) to 5 cm (63 ms, 1% longer). RRT-Connect finds paths in 0.2 ms that are 11% longer; Informed RRT* reaches the best path in 1 s." src="results/figures/planners_3d_light.png">
</picture>

| Median | Warehouse: time | Warehouse: length | 30 rooms: time | 30 rooms: length |
|---|---:|---:|---:|---:|
| Voxel A\*, 0.4 m | no path | | 0.43 ms | 1.074 (29 of 30 found) |
| Voxel A\*, 0.2 m | 3.5 ms | 1.073 | 2.2 ms | 1.037 |
| Voxel A\*, 0.1 m | 41 ms | 1.049 | 11 ms | 1.020 |
| Voxel A\*, 0.05 m | 331 ms | 1.043 | 63 ms | 1.011 |
| RRT | 0.90 ms | 1.069 | 0.42 ms | 1.131 |
| RRT-Connect | 0.10 ms | 1.072 | 0.17 ms | 1.111 |
| RRT\*, 1 s | | 1.014 | | 1.009 |
| Informed RRT\*, 1 s | | 1.001 | | 1.001 |

Voxel times include building the grid (5 ms for 2.3 million voxels). In the
warehouse, RRT-Connect plus a shortcut gives the same length as 0.2 m voxels
35 times faster.

## From path to flight

Each route is turned into a trajectory in three steps:

1. **Fit.** A piecewise polynomial through the waypoints that minimizes the
   integral of the squared k-th derivative: acceleration (k = 2), jerk (3) or
   snap (4). This uses the unconstrained closed form of Richter, Bry and Roy:
   the derivatives at interior waypoints are free and solved for in one linear
   system, with the drone at rest at both ends.
2. **Time.** Segment durations start from a trapezoidal speed profile, then
   the whole trajectory is stretched or compressed until its peak speed and
   peak acceleration just meet the limits.
3. **Repair.** If the polynomial swings into an obstacle between waypoints
   (checked every 5 ms against the padded obstacles), the midpoint of that
   segment is added as a waypoint and the fit is repeated.

The trajectories are flown in closed loop by the geometric SE(3) controller of
the [quadrotor control benchmark](https://github.com/MohnishM21/quadrotor-control-benchmark),
with differential-flatness feedforward of acceleration, jerk and snap, on a
Crazyflie 2.x model with rotor limits, motor lag and drag. The baseline flies
straight lines between the same waypoints, stopping at each one, with a
trapezoidal speed profile under the same limits.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="results/figures/speed_sweep_dark.png">
  <img alt="Tracking error, rotor saturation and obstacle clearance against average speed for four trajectory types. The three polynomials overlap on error; stop-and-go error and saturation rise steeply above 1.5 m/s and its clearance drops below zero at 2.4 m/s." src="results/figures/speed_sweep_light.png">
</picture>

Warehouse route, speed limits 1 to 5 m/s with an acceleration limit of twice
the speed limit. Each point is one flight.

| Speed limit 3 m/s, accel 6 m/s² | Flight time | RMS error | Max error | Max tilt | At a rotor limit | Closest approach |
|---|---:|---:|---:|---:|---:|---:|
| Minimum acceleration | 7.3 s | 4.3 cm | 6.7 cm | 26° | 0.4% | 24.8 cm |
| Minimum jerk | 8.7 s | 3.7 cm | 6.7 cm | 15° | 0.1% | 22.9 cm |
| Minimum snap | 10.1 s | 3.4 cm | 6.7 cm | 15° | 0.0% | 21.3 cm |
| Straight lines, stop at corners | 7.5 s | 7.3 cm | 18.6 cm | 66° | 8.8% | 18.6 cm |

The same comparison on 20 random rooms (10 × 10 × 3 m with pillars, boxes and
beams, 3 m/s limit) agrees. No flight collides, but stop-and-go has a median
maximum error of 17.7 cm and spends a median 9.1% of the flight at a rotor limit,
against 6.5 cm and 0% for minimum snap.

Clearance is measured from the drone's centre to the real (unpadded) obstacle
surfaces; the planner pads every obstacle by 0.2 m, and the rotor tips are
7 cm from the centre.

## How it works

**Grids.** A map is stored with a one-cell blocked border, so neighbour lookups
need no bounds checks. Per-query arrays (g, parent, closed) carry a generation
stamp instead of being cleared, so a query on a 1024 × 1024 map costs only the
cells it touches.

**A\* family.** One binary heap with lazy deletion, the octile-distance
heuristic, and ties broken towards larger g (deeper nodes), which matters on
open maps where thousands of nodes share the same f. Dijkstra is A\* with a zero
heuristic; weighted A\* multiplies the heuristic by w and returns paths at most w
times optimal.

**Jump Point Search** (Harabor and Grastien) expands only "jump points" and skips
the symmetric paths in between. The original rules allow corner cutting; with
the benchmark rule (a diagonal move needs both side cells free) diagonal moves
have no forced neighbours, and a straight move gets one where a side cell is
free but the cell behind it is blocked. Paths are expanded back to unit moves
and checked like every other path.

**Any-angle search.** Theta\* lets a node take any visible ancestor as its
parent, so paths are straight lines between obstacle corners rather than
8-connected moves. Lazy Theta\* postpones the line-of-sight test until a node is
expanded, which cuts the number of tests by 3 to 4 times. Line of sight walks
the cells under the segment (Amanatides and Woo) and is conservative at exact
cell corners: a segment through a corner needs both cells beside it to be
free, the same no-corner-cutting rule as the grid search.

**Sampling planners** are templates over a state space (`GridSpace` in 2D,
`World3D` in 3D), so the same code runs in both. RRT\* uses the Karaman and
Frazzoli connection radius, γ (log n / n)^(1/d) with
γ = 1.1 · (2(1 + 1/d))^(1/d) (μ(free) / ζ_d)^(1/d), capped at the steering step.
Informed RRT\* draws samples uniformly from the prolate hyperspheroid that
contains every point that could shorten the current best path. Nearest
neighbours come from a uniform bucket grid searched in rings. Paths from
RRT and RRT-Connect can be shortcut greedily, jumping from each kept point to
the farthest point still in sight.

**3D world.** Obstacles are axis-aligned boxes, padded by the planning radius
(0.2 m: 7 cm of airframe plus room for tracking error), with a 1 m grid of bins
in x and y to skip far boxes. Segment checks are exact slab tests, not
sampled. Voxel A\* is 26-connected; a voxel is blocked if any part of it touches a
padded box, and a diagonal move needs every voxel of the 2 × 2 (× 2) block it
crosses to be free.

**Trajectories** use the unconstrained minimum-derivative formulation of
Richter, Bry and Roy. Each segment is a polynomial of degree 2k - 1 in
normalised time; the cost ∫‖p⁽ᵏ⁾‖² dt becomes a quadratic in the derivatives
at the waypoints, the fixed ones (positions, and rest at the ends) are
separated from the free ones, and the free ones come from a single linear
solve. The small dense solver (Gaussian elimination with partial pivoting) is
in [`src/linalg.cpp`](src/linalg.cpp).

## What went wrong first

- **My first test was wrong, not the planner.** I wrote down 1 + 2√2 for a small
  test map; the planner said 5. The benchmark rules forbid cutting corners, and
  5 is right. A planner that cuts corners would "beat" the published optima,
  which is why every planner here and the line-of-sight test follow the same rule.
- **A k-d tree made RRT\* 2.5 times slower.** Points arrive one at a time,
  starting at the root, so the tree ends up badly unbalanced. A uniform bucket
  grid is faster, but it has its own trap: RRT-Connect asks for the nearest point
  of the other tree, which can be far from the query, and searching rings of
  empty buckets took 1.5 s per plan. The index now falls back to a linear scan
  when the rings would visit more buckets than there are points.
- **Coarse voxels close doors.** At 0.4 m resolution voxel A\* finds no path in
  the warehouse: after padding, the 0.8 m door leaves a 0.4 m gap, and
  conservative voxels only fit through it if they line up exactly. It needs
  0.2 m voxels, which is where its cost starts to grow quickly.
- **My first maze comparison was unfair to the samplers.** Their step was 16
  cells, wider than most corridors, so every extension hit a wall. I re-ran
  with the step at half the corridor width, and with 20 s instead of 2. They
  still found nothing, so the result stands, but it needed checking.
- **The flight route depended on the computer.** The route for the flights came
  from Informed RRT\* with a one-second budget, so a faster machine would get a
  different route. It now stops after a fixed number of iterations (30,000).

## Run it

```bash
git clone https://github.com/MohnishM21/motion-planning-cpp.git
cd motion-planning-cpp
cmake -S . -B build              # Release by default; tested with g++ (Linux CI, MinGW on Windows)
cmake --build build -j
ctest --test-dir build           # 18 C++ tests
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
pip install git+https://github.com/MohnishM21/quadrotor-control-benchmark   # for the flights
pytest                           # 9 tests of the Python bindings
python scripts/download_data.py  # Moving AI street, maze and game sets, about 15 MB
./build/bench_grid data/movingai results/raw/none.csv results/grid/verification.json 0 8   # check all 980,110
./build/bench_grid data/movingai results/raw/grid_timing.csv results/raw/timed.json 20 8 --time-only
python scripts/sampling_benchmark.py
python scripts/drone_benchmark.py
python scripts/make_figures.py
```

The first `bench_grid` run checks A\* and JPS against every published optimum
(about an hour on 8 threads); the second times every search on every 20th
scenario.

```python
import mpcpp
grid = mpcpp.Grid.load("data/movingai/street/Berlin_0_512.map")
r = grid.search((10, 10), (500, 480), "jps")
print(r.cost, r.expanded, r.time_ms)
```

## Layout

```
include/mp/            headers: grid, grid_search, sampling (templated), world3d, trajectory, capi.h
src/                   map loading and line of sight, the grid searches, 3D world and voxel A*,
                       minimum-derivative fit, C API
apps/bench_grid.cpp    multithreaded correctness check and timing on Moving AI
tests/cpp/             C++ tests (no framework)
python/mpcpp/          ctypes bindings, test scenes (worlds.py), closed-loop flights (flight.py)
scripts/               download, benchmarks, figures
results/               summaries and figures; per-query timings stay local
```

## Limitations

- Paths are geometric. The samplers do not plan with dynamics (no kinodynamic
  RRT); dynamics enter only when the path becomes a trajectory.
- Informed RRT\* focuses its sampling but does not prune the tree.
- There is no any-angle search in 3D. Voxel A\* moves between voxel centres in
  26 directions, which is part of why its raw paths are long; Lazy Theta\* in 3D
  would close some of the gap to sampling.
- Segment times come from a trapezoid profile scaled uniformly to the limits;
  Richter et al. also optimize the split of time between segments, which
  would shorten the minimum-snap flights.
- The flights are simulated with perfect state feedback and the nominal mass.
  Motor lag and drag are in the plant but not in the controller's model. There is
  no wind or sensor noise.
- Times are from one laptop (AMD Ryzen 7 8845HS, one thread per query, g++ 16 -O3).
  Compare them with each other, not with numbers from other papers.

## Data and references

- **Benchmarks:** N. Sturtevant, "Benchmarks for Grid-Based Pathfinding,"
  *IEEE Trans. Computational Intelligence and AI in Games*, 4(2), 2012.
  [movingai.com/benchmarks](https://movingai.com/benchmarks/grids.html)
- P. Hart, N. Nilsson and B. Raphael, "A Formal Basis for the Heuristic
  Determination of Minimum Cost Paths," *IEEE Trans. Systems Science and Cybernetics*, 1968.
- D. Harabor and A. Grastien, "Online Graph Pruning for Pathfinding on Grid
  Maps," AAAI 2011.
- A. Nash, K. Daniel, S. Koenig and A. Felner, "Theta\*: Any-Angle Path Planning
  on Grids," AAAI 2007.
- A. Nash, S. Koenig and C. Tovey, "Lazy Theta\*: Any-Angle Path Planning and
  Path Length Analysis in 3D," AAAI 2010.
- J. Amanatides and A. Woo, "A Fast Voxel Traversal Algorithm for Ray
  Tracing," Eurographics 1987.
- S. LaValle, "Rapidly-Exploring Random Trees: A New Tool for Path Planning,"
  TR 98-11, Iowa State University, 1998.
- J. Kuffner and S. LaValle, "RRT-Connect: An Efficient Approach to
  Single-Query Path Planning," ICRA 2000.
- S. Karaman and E. Frazzoli, "Sampling-Based Algorithms for Optimal Motion
  Planning," *International Journal of Robotics Research*, 30(7), 2011.
- J. Gammell, S. Srinivasa and T. Barfoot, "Informed RRT\*: Optimal
  Sampling-Based Path Planning Focused via Direct Sampling of an Admissible
  Ellipsoidal Heuristic," IROS 2014.
- D. Mellinger and V. Kumar, "Minimum Snap Trajectory Generation and Control
  for Quadrotors," ICRA 2011.
- C. Richter, A. Bry and N. Roy, "Polynomial Trajectory Planning for
  Aggressive Quadrotor Flight in Dense Indoor Environments," ISRR 2013
  (Springer Tracts in Advanced Robotics 114, 2016).
- T. Lee, M. Leok and N. H. McClamroch, "Geometric Tracking Control of a
  Quadrotor UAV on SE(3)," CDC 2010.

## License

MIT. The Moving AI benchmark maps are not included; `scripts/download_data.py`
fetches them from the original site.
