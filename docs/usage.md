# Usage

All code on this page is compiled and executed by CI — it comes verbatim from
[`examples/`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/tree/main/examples).

## Install

```bash
cmake --preset release
cmake --build --preset release
cmake --install build   # headers + libdetplan.a + detplanConfig.cmake
```

Consume from CMake:

```cmake
find_package(detplan REQUIRED)
target_link_libraries(my_app PRIVATE detplan::detplan)
```

## The five things you provide

`solve()` is a pure function of exactly these inputs — nothing else can affect
the result:

| Input | Type | Notes |
|---|---|---|
| start / goal | `State` | `values` sized to `space.dim()` |
| space | `RealVectorSpace` or `SE2Space` | metric, interpolation, bounds |
| validity | `ValidityFn` | your collision checker — must itself be deterministic |
| motion validity | `MotionValidityFn` | edge checker (e.g. segment sampling) |
| params | `PlannerParams` | `seed`, `env_hash`, quanta, budgets |

## Plan in R² (RRT-Connect)

From `examples/01_rrt_r2.cpp`:

```cpp
RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});

ValidityFn is_valid = [](const State& s) {
  return !(s[0] >= 4.0 && s[0] <= 6.0 && s[1] >= 4.0 && s[1] <= 6.0);
};
MotionValidityFn motion_valid = [&](const State& a, const State& b) {
  for (int i = 0; i <= 32; ++i) {
    State m;
    m.values = {a[0] + (b[0] - a[0]) * i / 32.0, a[1] + (b[1] - a[1]) * i / 32.0};
    if (!is_valid(m)) return false;
  }
  return true;
};

PlannerParams params;
params.seed        = 42;
params.max_samples = 5000;

RRTConnect planner;
const PlanResult r = planner.solve(State{{1.0, 1.0}}, State{{9.0, 9.0}}, space,
                                   is_valid, motion_valid, params);
// r.status, r.path, r.cost, r.input_digest, r.solution_digest, r.stats
```

## Plan in SE(2) (D-PRM*)

From `examples/02_dprm_se2.cpp` — states are `(x, y, θ)`, θ periodic on
`[-π, π)`; `angular_weight` trades radians against metres in the metric
`d = √(Δx² + Δy² + w·Δθ²)`, and the nearest-neighbour structure uses the same
weighted geodesic metric:

```cpp
SE2Space space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}}, /*angular_weight=*/0.5);

PlannerParams params;
params.seed        = 7;
params.max_samples = 2000;
params.env_hash    = 0xC0FFEE;  // your scene's identity, folded into input_digest

DPRMStar planner;
const PlanResult r = planner.solve(State{{1.0, 1.0, 0.0}}, State{{9.0, 9.0, 1.5}},
                                   space, is_valid, motion_valid, params);
```

## Pin a digest in your CI

The pattern detplan exists for (`examples/03_digest_regression.cpp`): run once,
copy `solution_digest` into a constant, and fail the build if it ever changes.

```cpp
constexpr std::uint64_t kPinned = 0x83378e206a7c81e2;
// ... solve() ...
if (r.solution_digest != kPinned) return 1;  // planner output changed
```

## Python

Build with `-DDETPLAN_BUILD_BINDINGS=ON`; the module exposes the same surface
and — because the planner core is the same compiled code — produces the *same
digests* (`examples/plan_2d.py`):

```python
import detplan as dp

space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
params = dp.PlannerParams()
params.seed = 42
params.max_samples = 5000

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                          space, is_valid, motion_valid, params)
print(hex(r.solution_digest))  # == the C++ digest for the same query
```

Callbacks cross the C++/Python boundary on every collision check, so Python
planning is for prototyping and testing, not tight loops. The GIL is held for
the duration of `solve()`.

## Reading `PlanResult`

| Field | Meaning |
|---|---|
| `status` | `SOLVED`, `TIMEOUT` (budget exhausted), `INVALID` (bad input) |
| `path` | waypoints start → goal (empty unless solved) |
| `cost` | path length in the space's metric |
| `input_digest` | hash of `(space id, start, goal, env_hash, seed, quanta)` |
| `solution_digest` | hash of the quantised waypoint sequence — the thing you pin |
| `stats` | samples, NN queries, collision checks, nodes, wall time (non-contractual) |
