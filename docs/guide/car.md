# Car-like robots

A car can't turn on the spot. It turns along arcs no tighter than its minimum
turning radius \( r \), and it can drive backwards. `ReedsSheppSpace` plans for
exactly that robot. Every motion between two poses is the shortest
**Reeds-Shepp path**: at most five pieces, each an arc of radius \( r \) or a
straight line, with up to two changes of direction (cusps).

![A car parallel-parks: it drives past the gap, then reverses into it along an S-curve](../assets/car_parking.png)

## Plan

This is the golden Reeds-Shepp scene from the test suite: a car with
\( r = 1 \) weaving between two walls.

```python
import math

import detplan as dp

space = dp.ReedsSheppSpace(dp.Bounds([0.0, 0.0, -math.pi], [10.0, 10.0, math.pi]),
                           turning_radius=1.0)
world = dp.World(2)  # the car is a point: grow obstacles by its radius
world.add_box([3.0, 0.0], [4.0, 6.0])
world.add_box([6.0, 4.0], [7.0, 10.0])
params = dp.PlannerParams()
params.seed = 3
params.step_size = 0.5
params.max_samples = 5000

r = dp.RRTConnect().solve(dp.State([1.0, 1.0, math.pi / 2]), dp.State([9.0, 9.0, -math.pi / 2]),
                          space, world, params)
short = dp.shortcut(r, space, world, params)  # 45 -> 5 waypoints, length 17.80
print(hex(r.solution_digest))                  # 0x9e5c250d0c8db12f, every run
```

A state is `(x, y, θ)` with θ in radians; `(x, y)` is the point the turning
radius refers to (for a real car, the middle of the rear axle). Consecutive
waypoints are joined by the Reeds-Shepp path between them, so to drive the
plan, follow `space.interpolate(path[i], path[i + 1], t)` for `t` from 0 to 1.

The same in C++:

```cpp
#include <detplan/reeds_shepp_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/world.hpp>

using namespace detplan;
constexpr double kPi = 3.14159265358979323846;

ReedsSheppSpace space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}}, /*turning_radius=*/1.0);
World           world(2);
world.add_box({3.0, 0.0}, {4.0, 6.0});
world.add_box({6.0, 4.0}, {7.0, 10.0});

PlannerParams params;
params.seed        = 3;
params.step_size   = 0.5;
params.max_samples = 5000;

RRTConnect       planner;
const PlanResult r = solve(planner, State{{1.0, 1.0, kPi / 2}}, State{{9.0, 9.0, -kPi / 2}},
                           space, world, params);
const PlanResult short_path = shortcut(r, space, world, params);
const State pose = space.interpolate(short_path.path[0], short_path.path[1], 0.3);
```

## How curved motions are checked

`World` checks straight segments exactly. For a curve, `solve()` and
`shortcut(result, space, world, params)` call
`world.is_motion_valid(space, a, b)`, which checks the polyline
`a → space.motion_polyline(a, b) → b`. Its vertices lie on the path. Every cusp
and every join between pieces is a vertex, and arcs are split so that each
chord stays within `chord_tolerance` (default `1e-3`) of the arc. A straight
piece is one exact chord. Chords cut the inside of an arc, so grow the
obstacles by `chord_tolerance` if that margin matters.

!!! warning "Pass the world, not `world.is_motion_valid`"
    `world.is_motion_valid(a, b)` checks the straight segment from `a` to `b`,
    not the curve the car drives. With a curved space, use
    `dp.shortcut(r, space, world, params)` or
    `world.is_motion_valid(space, a, b)`.

## A real footprint

`World` treats the robot as a point. Covering the car with one circle wastes a
lot of room in tight spaces. [`examples/plan_car.py`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/plan_car.py)
covers a 4.2 m × 1.8 m car with three discs along its axis instead. Each disc
centre must stay outside the obstacles grown by the disc radius. The callbacks
check every disc along every chord of `space.motion_polyline(a, b)`. With
callbacks, set `params.env_hash = world.hash()` yourself. The example
parallel-parks the car and draws the figure above:

```bash
PYTHONPATH=build-extras/bindings python examples/plan_car.py parking.png
```

## Choosing a planner

Use `RRTConnect`, then `shortcut`. `DPRMStar` returns valid paths in a
`ReedsSheppSpace`, but it weights roadmap edges with the nearest-neighbour
metric (SE(2) distance with `angular_weight` \( = r^2 \)), not the Reeds-Shepp
length, so its paths are not the shortest.

Reeds-Shepp, not Dubins (a car that only drives forwards), because both
planners need motions that are the same in either direction. RRT-Connect
replays the goal tree's edges backwards, and D-PRM\* checks each undirected
edge once. A Reeds-Shepp path from `b` to `a` is the path from `a` to `b`
driven in reverse, and `ReedsSheppSpace` keeps that exact to the last bit.

`Trajectory` times paths in \( \mathbb{R}^n \) only; it does not time
Reeds-Shepp paths.

## Determinism

The same query gives the same path and digests on every run (T1), like every
other space. The Reeds-Shepp formulas use `sin`, `cos`, `atan2`, `asin` and
`acos`, and different paths often tie for shortest, so a one-ulp difference in
a platform's maths library could pick the other one. Cross-platform agreement
(T2) for this space rests on the CI comparison of the golden Reeds-Shepp scene.

The formulas follow OMPL's `ReedsSheppStateSpace` (BSD-3-Clause; the notice is
kept in `src/spaces/reeds_shepp_space.cpp`), and the distance is checked
against OMPL on 30 000 pose pairs in the differential test.
