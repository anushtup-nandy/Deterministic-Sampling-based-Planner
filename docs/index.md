# detplan

![Two independent runs produce byte-identical paths](assets/deterministic_paths.png)

A deterministic sampling-based motion planning library in C++17.

**Guarantee:** identical `(start, goal, environment, seed)` produces a
byte-identical path, every run, forever.

## Why

Sampling-based planners (RRT, PRM) rely on randomness, and "just set a seed"
does not make them deterministic — non-determinism hides in distribution
implementations, container iteration order, NN tie-breaking, FP reduction
order, and transcendental functions. detplan closes all of these; the
[Determinism](determinism.md) page is the inventory, and [Usage](usage.md)
walks through the runnable examples.

## Planners

- **Deterministic RRT-Connect** — bidirectional RRT with deterministic
  sampling, NN tie-breaking by node index, and fixed tree alternation.
- **D-PRM\*** — Halton-sequence PRM\* with dispersion-scaled connection radius
  \( r_n \propto n^{-1/d} \). Simultaneously deterministic and asymptotically
  optimal (Janson, Ichter & Pavone, IJRR 2018).

## Build

```bash
cmake --preset release
cmake --build --preset release
ctest --preset release
```

Requirements: C++17 compiler, CMake 3.21+. No runtime dependencies.

## Provenance digests

Every `PlanResult` carries `input_digest` (over space id, quantised start/goal,
`env_hash`, seed, quanta) and `solution_digest` (over the quantised waypoint
sequence). CI asserts on these; **a digest change is a major version bump**.
