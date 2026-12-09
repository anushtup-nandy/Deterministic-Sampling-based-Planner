# Getting started

The C++ below is a trimmed copy of
[`examples/01_rrt_r2.cpp`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/01_rrt_r2.cpp),
which CI builds and runs on every commit.

## Requirements

- A C++17 compiler — GCC 9+, Clang 10+, MSVC 2019+ (all four cells run in CI)
- CMake 3.21+
- No runtime dependencies. Tests fetch GoogleTest; bindings fetch nanobind.

## Build

```bash
git clone https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner.git
cd Deterministic-Sampling-based-Planner
cmake --preset release
cmake --build --preset release
ctest --preset release        # all suites green
```

## Install and consume

```bash
cmake --install build         # headers + libdetplan.a + detplanConfig.cmake
```

```cmake
find_package(detplan REQUIRED)
target_link_libraries(my_app PRIVATE detplan::detplan)
```

!!! note "Why a compiled library and not header-only?"
    The determinism contract needs compiler flags the *library* controls —
    `-ffp-contract=off -fno-fast-math` are applied `PRIVATE` to the `detplan`
    target. A header-only core would inherit the consumer's flags, and one
    `-ffast-math` downstream would silently void the guarantee.

## Your first plan

A 10×10 arena with a 2×2 obstacle. You provide the state space, the obstacles
and the parameters; `solve()` is a pure function of exactly those inputs.
`World` checks collisions exactly and sets `env_hash` from its contents.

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

Run it twice. Compare `r.solution_digest`. That equality — across processes,
machines, and (best-effort) compilers — is the entire point of the library.

`World` covers boxes and spheres for a point robot. For anything else (meshes,
robot arms), pass your own `is_valid` / `is_motion_valid` callbacks: see
[Planning basics](guide/planning.md) and the MuJoCo arm example,
[`examples/plan_arm_mujoco.py`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/plan_arm_mujoco.py).

## Verify the claim yourself

```bash
GOLDEN_DUMP=1 ./build/tests/test_golden_master   # prints the frozen digests
ctest --preset release -R cross_restart          # two processes must agree
```

## Where next

- [Planning basics](guide/planning.md) — the five inputs and `PlanResult` in detail
- [SE(2) planning](guide/se2.md) — periodic angles and the weighted metric
- [Digest pinning in CI](guide/digest-pinning.md) — the regression pattern detplan exists for
- [Python bindings](guide/python.md) — the same digests from Python
