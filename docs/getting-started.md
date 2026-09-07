# Getting started

Everything on this page is executed by CI on every commit — the C++ comes from
[`examples/01_rrt_r2.cpp`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/01_rrt_r2.cpp).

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
ctest --preset release        # 13 suites, all green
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

A 10×10 arena with a 2×2 obstacle. You provide the state space, a validity
checker, an edge checker, and the parameters; `solve()` is a pure function of
exactly those inputs.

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

Run it twice. Compare `r.solution_digest`. That equality — across processes,
machines, and (best-effort) compilers — is the entire point of the library.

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
