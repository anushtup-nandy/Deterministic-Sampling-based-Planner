# detplan

A deterministic sampling-based motion planning library in C++17.

**Guarantee:** identical `(start, goal, environment, seed)` produces a byte-identical path, every run, forever.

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
| **T2** | Across compilers / OS / CPU | Best-effort, documented |

## Planners

- **Deterministic RRT-Connect** — bidirectional RRT with deterministic sampling, NN tie-breaking by node index, and fixed tree alternation.
- **D-PRM\*** — Halton-sequence PRM\* with dispersion-scaled connection radius. Simultaneously deterministic and asymptotically optimal.

## Build

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

Requirements: C++17 compiler (GCC 9+, Clang 10+, MSVC 2019+), CMake 3.20+.

## Quick Example

```cpp
#include <detplan/planner.hpp>
#include <detplan/state.hpp>

// 1. Define your collision checker
detplan::ValidityFn is_valid = [](const detplan::State& s) {
    // return true if state is collision-free
};

// 2. Pick a space and planner
// RealVectorSpace<2> space;
// RRTConnect planner;

// 3. Solve — pure function, deterministic
// auto result = planner.solve(start, goal, space, is_valid, motion_valid, params);
// result.solution_digest is identical across runs
```

## Project Structure

```
include/detplan/   Public headers (interfaces + POD structs)
src/               Compiled core (PRNG, samplers, NN, planners, hashing)
tests/             Determinism test suite (headline, golden master, metamorphic)
benchmarks/        Performance benchmarks
bindings/          Python bindings (nanobind)
adapters/          Optional collision adapters (FCL)
```

## Testing

Every `PlanResult` carries a `solution_digest` — a hash over the quantised waypoint sequence. The test suite verifies:

- **Headline property:** N runs of the same query produce identical digests.
- **Golden master:** Digests match checked-in reference values. A digest change is a major version bump.
- **Metamorphic:** Translating a problem translates the solution.
- **Sanitizers:** ASan, UBSan, and coverage in CI.

## License

Apache-2.0
