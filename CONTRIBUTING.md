# Contributing to detplan

## The contract you must not break

detplan's product is a guarantee: same `(start, goal, environment, seed)` →
byte-identical path, forever (T1). Every PR is reviewed against that first.

### Determinism invariants (CI-enforced)

1. No `<random>` distributions — use `src/prng/` (the engine's raw bits are
   standard-mandated; the distributions are not).
2. No `std::unordered_map` / `std::unordered_set` in algorithmic paths.
3. No `std::hash` — use `src/hash/` (FNV-1a, portable).
4. No parallel reductions, `std::thread`, `std::async`, or `<execution>` in `src/`.
5. No branching on wall-clock time or memory addresses. Time may be *measured*
   into `PlannerStats`, never *branched on*.
6. NN ties break by `(distance, node_index)` — never pointer or insertion order.
7. `solve()` is a pure function: no globals, no static mutable state.
8. Fixed FP evaluation order; the library builds with `-ffp-contract=off
   -fno-fast-math` (do not weaken `cmake/CompilerFlags.cmake`).

### Golden digests = API

A change to any digest in `tests/test_golden_master.cpp` is a **breaking
change**: it requires a major version bump and a deliberate update of the
constants (`GOLDEN_DUMP=1 ./build/tests/test_golden_master` prints the new
values). PRs that change digests without saying so are rejected.

## Workflow

```bash
cmake --preset release && cmake --build --preset release
ctest --preset release
```

- Warnings are errors (`-Wall -Wextra -Wpedantic -Werror`).
- clang-format (pinned in CI) is a hard gate: `pip install clang-format==22.1.5`,
  or `pre-commit install`.
- Conventional commits (`feat:`, `fix:`, `ci:`, `test:`, ...).
- Run the sanitizer preset before pushing planner/NN changes:
  `cmake --preset san && cmake --build --preset san && ctest --preset san`.
