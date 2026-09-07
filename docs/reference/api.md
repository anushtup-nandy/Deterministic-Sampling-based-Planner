# API reference

The public surface is deliberately tiny: five headers under
`include/detplan/`, eleven types. Everything else (`KdTree`, the PRNG, Halton/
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
};
```

### Concrete spaces

| Class | Header | States | `id()` |
|---|---|---|---|
| `RealVectorSpace(Bounds)` | `<detplan/real_vector_space.hpp>` | R<sup>n</sup>, L2 metric | `0x0001` |
| `SE2Space(Bounds, double angular_weight = 1.0)` | `<detplan/se2_space.hpp>` | `(x, y, θ)`, θ ∈ [-π, π) | `0x0002` |

`SE2Space` requires 3-component bounds; `enforce_bounds` clamps x, y and
*wraps* θ.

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
once) — true for geometric checkers.

## Version — `<detplan/version.hpp>`

Generated at configure time:

```cpp
#define DETPLAN_VERSION_MAJOR 0
#define DETPLAN_VERSION_MINOR 1
#define DETPLAN_VERSION_PATCH 0
#define DETPLAN_VERSION "0.1.0"
```
