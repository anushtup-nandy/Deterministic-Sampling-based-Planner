# Validation & benchmarks

Determinism alone could hide a bad planner. This page is the evidence that
detplan's paths are also *valid* and *competitive*.

## Differential validity vs OMPL

The differential suite (`-DDETPLAN_DIFFERENTIAL=ON`, run in CI against
`libompl-dev`) plans three fixed scenes and checks, per scene:

1. every detplan path segment is **independently re-collision-checked** at
   128 samples per segment — not with the planner's own checker resolution;
2. endpoints equal start and goal exactly;
3. cost is at least the straight-line lower bound and at most 1.6× the median
   **simplified** OMPL RRT-Connect cost over 10 seeds.

Measured (macOS, OMPL 2.0 — CI reproduces on Linux, OMPL 1.6):

| Scene | Straight line | OMPL median (simplified) | detplan RRT-Connect | detplan D-PRM* |
|---|---:|---:|---:|---:|
| center_box | 11.314 | 11.692 | 13.480 | **11.754** |
| corridor | 8.000 | 8.000 | 8.010 | **8.041** |
| two_boxes | 11.314 | 11.504 | 12.147 | **11.542** |

D-PRM\* lands within ~1% of OMPL's *simplified* cost — while detplan's paths
are raw (no post-simplification) and byte-for-byte reproducible. This is not a
determinism comparison: OMPL is not deterministic, which is the gap detplan
fills.

## Benchmarks

`-DDETPLAN_BUILD_BENCHMARKS=ON` builds a Google Benchmark target
(`bench_rrt_vs_dprm`). Representative single-thread numbers (Apple Silicon,
Release):

| Benchmark | Time | Path cost |
|---|---:|---:|
| RRT-Connect, 5000-sample budget | ≈ 0.25 ms | 13.48 |
| D-PRM*, 500 samples | ≈ 0.65 ms | 11.81 |
| D-PRM*, 1500 samples | ≈ 2.9 ms | 11.75 |

Speed is deliberately **not** the headline claim — reproducibility is. The
numbers are here to show determinism costs nothing exotic.

## Fuzzing

A libFuzzer harness (`-DDETPLAN_BUILD_FUZZERS=ON`, run in CI under
ASan+UBSan) drives `solve()` with arbitrary starts, goals, seeds, and budgets
and asserts: never crashes; two solves of the same input produce identical
digests; a solved path starts and ends exactly at start/goal with every
waypoint valid.

## Sanitizers, coverage, lint

Every commit runs ASan+UBSan (with LeakSanitizer on Linux), a ≥90% line
coverage gate on `src/`, pinned clang-format and clang-tidy gates, and a grep
gate that bans `unordered_*`, `std::hash`, `<random>` distributions, and
threading primitives from the core. The `t2-report` CI job additionally diffs
golden digests across all build matrix cells (GCC/Clang/MSVC × Linux/macOS/
Windows) as the running T2 evidence base.
