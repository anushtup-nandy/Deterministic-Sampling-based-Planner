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

using namespace detplan;

int main() {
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
  params.seed     = 42;
  params.env_hash = 0x1234;  // your environment's identity, folded into input_digest

  RRTConnect planner;
  State      start{{1.0, 1.0}}, goal{{9.0, 9.0}};
  auto r = planner.solve(start, goal, space, is_valid, motion_valid, params);
  // r.solution_digest is identical across runs, restarts, and machines (T1)
}
```

### Python

Build with `-DDETPLAN_BUILD_BINDINGS=ON`, then:

```python
import detplan as dp

space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
params = dp.PlannerParams()
params.seed = 42

free = lambda s: not (4.0 <= s.values[0] <= 6.0 and 4.0 <= s.values[1] <= 6.0)
motion = lambda a, b: all(
    free(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / 32,
                   a.values[1] + (b.values[1] - a.values[1]) * i / 32]))
    for i in range(33))

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                          space, free, motion, params)
# a Python callback produces the SAME digests as the C++ golden master
```

## Project Structure

```
include/detplan/   Public headers (interfaces + POD structs)
src/               Compiled core (PRNG, Halton/Sobol samplers, NN, planners, hashing)
tests/             Determinism test suite (headline, golden master, metamorphic)
examples/          Runnable examples (R2 RRT, SE(2) D-PRM*, CI digest pinning, Python)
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
