# detplan

A deterministic sampling-based motion planning library in C++17.

**Guarantee:** identical `(start, goal, environment, seed)` produces a byte-identical path, every run, forever.

**Docs:** <https://anushtup-nandy.github.io/Deterministic-Sampling-based-Planner/>

![Two independent runs produce byte-identical paths](docs/assets/deterministic_paths.png)

## Why

Sampling-based planners (RRT, PRM) rely on randomness. "Just set a seed" does not make them deterministic — non-determinism hides in distribution implementations, container iteration order, NN tie-breaking, FP reduction order, and transcendental functions. detplan closes all of these.

Use cases:
- **CI / regression testing** — golden-master digests that break if a path changes.
- **Safety certification** — the certified system produces the same plan.
- **Debugging** — reproduce failures exactly.
- **Deterministic replay** — the planner is a pure function, safe inside simulation harnesses.

## Determinism Tiers

| Tier | Guarantee | Status |
|------|-----------|--------|
| **T0** | Same binary, same machine | Implicit |
| **T1** | Across restarts, ASLR, process state | **Hard contract** |
| **T2** | Across compilers / OS / CPU | Best-effort; matched on 4 toolchains in CI |

Every CI run compares the golden digests across toolchains. They are byte-identical on
Ubuntu/GCC, Ubuntu/Clang, macOS/Clang (arm64) and Windows/MSVC, including the SE(2) scene,
which uses `sin`, `cos`, `tgamma` and `pow`:

| Scene | `input_digest` | `solution_digest` |
|-------|----------------|-------------------|
| `rrt_connect_r2` | `0xed6219fe5277810e` | `0x83378e206a7c81e2` |
| `dprm_star_r2` | `0xbd8aed754e34620d` | `0x9336014b20140b5b` |
| `dprm_star_se2` | `0xa85746e8d2e6358e` | `0x52894e9e4f3c4705` |

That is 3 scenes, so it is evidence for T2, not a proof.

## Planners

- **Deterministic RRT-Connect** — bidirectional RRT with deterministic sampling, NN tie-breaking by node index, and fixed tree alternation.
- **D-PRM\*** — Halton-sequence PRM\* with dispersion-scaled connection radius. Simultaneously deterministic and asymptotically optimal.

## Tools

- **`World`** — boxes and spheres in 2D/3D with exact segment collision checks (a wall thinner than the step size is never skipped). Sets `env_hash` from its contents.
- **`shortcut()`** — deterministic path shortcutting, no seed.
- **`ReedsSheppSpace`** — car-like robots that drive forwards and backwards with a minimum turning radius. `World` checks the curved motions, reversals included. [`examples/plan_car.py`](examples/plan_car.py) parallel-parks a car:

![A car parallel-parks: it drives past the gap, then reverses into it along an S-curve](docs/assets/car_parking.png)

- **`Trajectory`** — times a path under per-joint velocity and acceleration limits. It stops at each waypoint, so the motion stays on the collision-checked segments.
- **`CallTrace`** — records every collision-check call; `first_divergence()` finds the first call where two runs differ.
- **Your own checker** — pass `is_valid` / `is_motion_valid` callbacks instead of a `World`. [`examples/plan_arm_mujoco.py`](examples/plan_arm_mujoco.py) plans a 7-joint arm with MuJoCo checking collisions:

![A 7-joint arm swings over a pillar: planned with MuJoCo as the collision checker, shortcut to 3 waypoints, timed with Trajectory](docs/assets/arm_mujoco.gif)

## Build

```bash
cmake --preset release
cmake --build --preset release
ctest --preset release
```

Requirements: C++17 compiler (GCC 9+, Clang 10+, MSVC 2019+), CMake 3.21+.
Other presets: `dev` (Debug + compile_commands), `san` (ASan+UBSan), `cov` (coverage).

Optional targets (all `OFF` by default):

| CMake option | Builds |
|---|---|
| `DETPLAN_BUILD_EXAMPLES` | `examples/` — R², SE(2), and digest-pinning programs |
| `DETPLAN_BUILD_BENCHMARKS` | `benchmarks/bench_rrt_vs_dprm` (Google Benchmark) |
| `DETPLAN_BUILD_BINDINGS` | Python module via nanobind |
| `DETPLAN_BUILD_FUZZERS` | libFuzzer harness on the `solve()` surface (Clang) |

## Quick Example

```cpp
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/world.hpp>

using namespace detplan;

int main() {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  World           world(2);  // exact collision checks; sets params.env_hash
  world.add_box({4.0, 4.0}, {6.0, 6.0});

  PlannerParams params;
  params.seed = 42;

  RRTConnect planner;
  auto r = solve(planner, State{{1.0, 1.0}}, State{{9.0, 9.0}}, space, world, params);
  // r.solution_digest is identical across runs, restarts, and machines (T1)
}
```

### Python

Build with `-DDETPLAN_BUILD_BINDINGS=ON`, then:

```python
import detplan as dp

space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
world = dp.World(2)
world.add_box([4.0, 4.0], [6.0, 6.0])
params = dp.PlannerParams()
params.seed = 42

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]), space, world, params)
short = dp.shortcut(r, space, world.is_motion_valid, params)  # 136 waypoints -> 3
# same digests as the C++ example
```

## Project Structure

```
include/detplan/   Public headers (interfaces + POD structs)
src/               Compiled core (PRNG, Halton/Sobol samplers, NN, planners, hashing)
tests/             Determinism test suite (headline, golden master, metamorphic)
examples/          Runnable examples (R2 RRT, SE(2) D-PRM*, CI digest pinning, Python, MuJoCo arm, car parking)
benchmarks/        Google Benchmark: RRT-Connect vs D-PRM*
bindings/          Python bindings (nanobind)
fuzz/              libFuzzer harness (never crashes, digests stable, paths valid)
docs/              mkdocs-material site (determinism inventory, spec, architecture)
```

## Testing

Every `PlanResult` carries a `solution_digest` — a hash over the quantised waypoint sequence — and an `input_digest` over `(space id, start, goal, env_hash, seed, quanta)`. The test suite verifies:

- **Headline property:** N runs of the same query produce identical digests.
- **Cross-restart:** separate processes (fresh ASLR) produce identical digests.
- **Golden master:** Digests match checked-in reference values. A digest change is a major version bump.
- **Metamorphic:** Translating a problem translates the solution.
- **Cross-language:** the Python bindings reproduce the C++ golden digests.
- **Differential vs OMPL:** on 3 fixed scenes, paths are independently re-checked for collisions and cost lands within 1.6× of OMPL RRT-Connect's simplified median (D-PRM* is within ~1% in practice).
- **Fuzzing:** libFuzzer asserts no crashes, digest stability, and waypoint validity.
- **Sanitizers:** ASan, UBSan, clang-tidy, and a ≥90% coverage gate in CI.

## License

MIT
