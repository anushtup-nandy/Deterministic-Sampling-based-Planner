# API reference

The public surface is deliberately small: the headers under
`include/detplan/`. Everything else (`KdTree`, the PRNG, Halton/
Sobol, quantisation, digests) is an implementation detail in `src/` and not
installed.

## Core types — `<detplan/state.hpp>`

```cpp
struct State {
  std::vector<double> values;
  double&     operator[](std::size_t i);
  double      operator[](std::size_t i) const;
  std::size_t dim() const;              // == values.size()
};

struct Bounds {
  std::vector<double> low;
  std::vector<double> high;
};
```

## Callbacks — `<detplan/validity.hpp>`

```cpp
using ValidityFn       = std::function<bool(const State&)>;
using MotionValidityFn = std::function<bool(const State&, const State&)>;
```

Both must be deterministic, side-effect-free functions of their arguments —
they are part of the reproducibility contract.

## `StateSpace` — `<detplan/state_space.hpp>`

```cpp
class StateSpace {
 public:
  virtual std::size_t   dim() const = 0;
  virtual Bounds        bounds() const = 0;
  virtual double        distance(const State& a, const State& b) const = 0;
  virtual State         interpolate(const State& a, const State& b, double t) const = 0;
  virtual void          enforce_bounds(State& s) const = 0;
  virtual std::uint64_t id() const = 0;   // feeds input_digest

  // Index of the first angular component; [angle_start_index, dim) are angles.
  virtual std::size_t angle_start_index() const;  // default: dim() (no angles)
  // Weight applied to squared angular differences in the metric.
  virtual double angular_weight() const;          // default: 1.0
  // Vertices strictly between a and b of a polyline that follows the motion
  // a -> b, for collision checking. Empty: a straight segment.
  virtual std::vector<State> motion_polyline(const State& a, const State& b) const;  // default: {}
};
```

In Python, every space has `distance(a, b)`, `interpolate(a, b, t)` and
`motion_polyline(a, b)`.

### Concrete spaces

| Class | Header | States | `id()` |
|---|---|---|---|
| `RealVectorSpace(Bounds)` | `<detplan/real_vector_space.hpp>` | R<sup>n</sup>, L2 metric | `0x0001` |
| `SE2Space(Bounds, double angular_weight = 1.0)` | `<detplan/se2_space.hpp>` | `(x, y, θ)`, θ ∈ [-π, π) | `0x0002` |
| `ReedsSheppSpace(Bounds, double turning_radius, double chord_tolerance = 1e-3)` | `<detplan/reeds_shepp_space.hpp>` | `(x, y, θ)` for a car that reverses | `0x0003` |

`SE2Space` requires 3-component bounds; `enforce_bounds` clamps x, y and
*wraps* θ.

`ReedsSheppSpace` moves along the shortest Reeds-Shepp path: arcs of the turning
radius \( r \) and straight lines, with up to two reversals. `distance` is its
length, exactly symmetric in `a` and `b`. `motion_polyline` returns points on
the path, every cusp included, such that each chord stays within
`chord_tolerance` of the arc it replaces. `angular_weight()` is \( r^2 \), used
only by the nearest-neighbour search. It throws `std::invalid_argument` for
bounds that are not 3 finite intervals with `low < high`, \( r \le 0 \), or a
tolerance outside \( (0, r) \). See [Car-like robots](../guide/car.md).

## Parameters and results — `<detplan/planner.hpp>`

```cpp
enum class Status : std::uint8_t { kSolved, kApproximate, kTimeout, kInvalid };
```

### `PlannerParams`

| Field | Default | Meaning |
|---|---|---|
| `seed` | `42` | seeds the deterministic sample stream |
| `env_hash` | `0` | caller-supplied environment identity, folded into `input_digest` |
| `position_quantum` | `1e-3` | grid for hashing positional components |
| `angle_quantum` | `1e-3` | grid for hashing angular components |
| `max_samples` | `10000` | sample budget |
| `goal_bias` | `0.05` | RRT-Connect goal-sampling probability |
| `step_size` | `0.1` | RRT-Connect extension step (must be > 0) |
| `connection_gamma` | `2.0` | D-PRM* radius safety factor (> 1 keeps optimality) |

### `PlanResult`

| Field | Type | Meaning |
|---|---|---|
| `status` | `Status` | outcome |
| `path` | `std::vector<State>` | start → goal waypoints; empty unless solved |
| `cost` | `double` | path length in the space's metric |
| `input_digest` | `std::uint64_t` | self-describing input identity |
| `solution_digest` | `std::uint64_t` | the value CI pins |
| `stats` | `PlannerStats` | non-contractual counters + `solve_time_ms` |

## Planners

```cpp
class Planner {
 public:
  virtual PlanResult solve(const State& start, const State& goal,
                           const StateSpace& space, const ValidityFn& is_valid,
                           const MotionValidityFn& is_motion_valid,
                           const PlannerParams& params) = 0;
};
```

Both implementations are stateless — `solve()` is a pure function.

| Class | Header | Algorithm |
|---|---|---|
| `RRTConnect` | `<detplan/rrt_connect.hpp>` | bidirectional RRT-Connect, deterministic PRNG stream, fixed alternation |
| `DPRMStar` | `<detplan/dprm_star.hpp>` | Halton-sampled PRM*, radius \( r_n = \gamma^* n^{-1/d} \), Dijkstra keyed on `(cost, node_index)` |

`DPRMStar` assumes `is_motion_valid` is symmetric (each undirected edge checked
once) — true for geometric checkers. It weights edges by the nearest-neighbour
metric, which for `ReedsSheppSpace` is only a heuristic: paths are valid but not
shortest. Use `RRTConnect` (then `shortcut`) for cars.

## Collision world — `<detplan/world.hpp>`

```cpp
class World {
 public:
  explicit World(std::size_t dim);
  void add_box(std::vector<double> low, std::vector<double> high);  // closed box
  void add_sphere(std::vector<double> center, double radius);       // closed ball
  std::size_t   dim() const;
  bool          is_valid(const State& s) const;
  bool          is_motion_valid(const State& a, const State& b) const;
  bool          is_motion_valid(const StateSpace& space, const State& a, const State& b) const;
  std::uint64_t hash() const;
};

PlanResult solve(Planner& planner, const State& start, const State& goal,
                 const StateSpace& space, const World& world, PlannerParams params);
PlanResult shortcut(const PlanResult& result, const StateSpace& space, const World& world,
                    const PlannerParams& params);
```

- A point robot: inflate obstacles by the robot's radius.
- A `State` is placed by its first `dim` coordinates; extra ones (SE(2)'s θ) are
  ignored. A `State` shorter than `dim` is invalid.
- `is_motion_valid(a, b)` is exact against the straight segment, with no
  resolution to tune, so a wall thinner than the step size is never skipped.
- `is_motion_valid(space, a, b)` checks each straight piece of
  `a → space.motion_polyline(a, b) → b`: the same exact check for straight-line
  spaces, the curve within `chord_tolerance` for `ReedsSheppSpace`. `solve()` and
  `shortcut(result, space, world, params)` use it.
- Bad input (`dim == 0`, wrong corner size, `low > high`, negative radius) throws
  `std::invalid_argument` (`ValueError` in Python).
- `hash()` is FNV-1a over `dim` and every obstacle's exact bits, in insertion
  order. It is part of the digest contract.
- `solve()` replaces `params.env_hash` with `world.hash()`, so the environment
  identity can't go stale.

```python
world = dp.World(3)
world.add_box([4.0, 0.0, 0.0], [6.0, 8.0, 10.0])
r = dp.RRTConnect().solve(start, goal, space, world, params)
```

## Path shortcutting — `<detplan/shortcut.hpp>`

```cpp
PlanResult shortcut(const PlanResult& result, const StateSpace& space,
                    const MotionValidityFn& is_motion_valid, const PlannerParams& params);
```

From each kept waypoint, jump to the farthest later waypoint reachable by a valid
motion. Deterministic, with no seed. Returns `result` unchanged unless it is
`kSolved` with ≥ 3 waypoints. It recomputes `path`, `cost` and
`solution_digest`, keeps `input_digest`, and adds its checks to
`stats.collision_checks`. Worst case \( O(n^2) \) motion checks for \( n \)
waypoints.

The result is only as good as the motion check: a checker that samples a segment
can approve one that clips an obstacle between samples. With a `World`, pass the
world itself (the overload in `<detplan/world.hpp>`), which also follows curved
motions.

```python
short = dp.shortcut(r, space, world, params)
```

## Timing — `<detplan/trajectory.hpp>`

```cpp
class Trajectory {
 public:
  Trajectory(std::vector<State> path, std::vector<double> max_velocity,
             std::vector<double> max_acceleration);
  double                     duration() const;
  const std::vector<double>& waypoint_times() const;  // front() 0, back() duration()
  State                      position(double t) const;  // t clamped to [0, duration()]
  State                      velocity(double t) const;
};
```

Rest-to-rest timing of an \( \mathbb{R}^n \) path: it stops at every waypoint,
so it never leaves the checked segments, and each segment is time-optimal under
per-joint \( |v_i| \le \) `max_velocity[i]` and \( |a_i| \le \)
`max_acceleration[i]`. It throws `std::invalid_argument` (`ValueError`) for an
empty path, mismatched sizes, a non-finite waypoint, or a limit that is not
finite and positive. See [Timing a path](../guide/trajectory.md).

## Divergence tracing — `<detplan/trace.hpp>`

```cpp
struct TraceEntry { std::uint64_t input; bool result; };

class CallTrace {  // non-copyable, non-movable
 public:
  ValidityFn                     wrap_valid(ValidityFn f);
  MotionValidityFn               wrap_motion(MotionValidityFn f);
  const std::vector<TraceEntry>& entries() const;
};

std::optional<std::size_t> first_divergence(const std::vector<TraceEntry>& a,
                                            const std::vector<TraceEntry>& b);
```

Wrap both callbacks for each run, then compare the traces. On one build the
planner is deterministic, so at the first differing entry:

| Entry at `k` | Meaning |
|---|---|
| same `input`, different `result` | your checker answered the same question differently (nondeterministic checker) |
| different `input` | the planner asked a different question (cross-platform floating-point drift) |

`input` hashes the exact bits of the queried state(s), so entries from different
processes or machines compare directly. Dump them to compare.

In C++, the trace must outlive the callbacks it wrapped. In Python, a wrapped
callable keeps its trace alive.

```python
a, b = dp.CallTrace(), dp.CallTrace()
dp.RRTConnect().solve(start, goal, space, a.wrap_valid(free), a.wrap_motion(motion), params)
dp.RRTConnect().solve(start, goal, space, b.wrap_valid(free), b.wrap_motion(motion), params)
k = dp.first_divergence(a.entries(), b.entries())  # None when the runs agree
```

## Version — `<detplan/version.hpp>`

Generated at configure time:

```cpp
#define DETPLAN_VERSION_MAJOR 0
#define DETPLAN_VERSION_MINOR 2
#define DETPLAN_VERSION_PATCH 0
#define DETPLAN_VERSION "0.2.0"
```
