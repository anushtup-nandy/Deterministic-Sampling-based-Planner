# detplan

**Deterministic sampling-based motion planning in C++17.** Identical
`(start, goal, environment, seed)` produces a byte-identical path — every run,
every restart, forever.

![Two independent runs produce byte-identical paths](assets/deterministic_paths.png)

"Just set a seed" does not make a sampling-based planner deterministic. The
non-determinism hides in `<random>` distribution implementations, container
iteration order, nearest-neighbour tie-breaking, floating-point reduction
order, and transcendental functions. detplan closes every one of them and
ships the test suite that proves it.

<div class="grid cards" markdown>

-   :material-rocket-launch: **Getting started**

    ---

    Build the library, plan your first path, and verify the digest — in five
    minutes.

    [:octicons-arrow-right-24: Getting started](getting-started.md)

-   :material-book-open-variant: **Guide**

    ---

    Task-oriented walkthroughs: R² and SE(2) planning, digest pinning in CI,
    and the Python bindings.

    [:octicons-arrow-right-24: Planning basics](guide/planning.md)

-   :material-api: **Reference**

    ---

    The complete public API — every type, field, and default — plus all CMake
    options and presets.

    [:octicons-arrow-right-24: API reference](reference/api.md)

-   :material-scale-balance: **Why trust it?**

    ---

    The determinism tiers, the non-determinism inventory, and validation
    against OMPL.

    [:octicons-arrow-right-24: Determinism](determinism.md)

</div>

## The guarantee, in tiers

| Tier | Guarantee | Status |
|------|-----------|--------|
| **T0** | Same binary, same machine | Implicit |
| **T1** | Across restarts, ASLR, process state | **Hard contract** |
| **T2** | Across compilers / OS / CPU | Best-effort, documented |

Every `PlanResult` carries a `solution_digest` over the quantised waypoint
sequence and an `input_digest` over `(space id, start, goal, env_hash, seed,
quanta)`. A digest change is, by definition, a **major version bump**.

## Planners

- **Deterministic RRT-Connect** — bidirectional RRT with deterministic
  sampling, index-based NN tie-breaking, and fixed tree alternation.
- **D-PRM\*** — Halton-sequence PRM\* with connection radius
  \( r_n \propto n^{-1/d} \): simultaneously deterministic and asymptotically
  optimal (Janson, Ichter & Pavone, IJRR 2018). Within ~1% of OMPL's
  simplified path cost on the [validation scenes](validation.md).

## Use cases

- **CI / regression testing** — golden-master digests that break if a path changes.
- **Safety certification** — the certified system produces the same plan.
- **Debugging** — reproduce failures exactly.
- **Deterministic replay** — `solve()` is a pure function, safe inside simulation harnesses.

Licensed under [Apache-2.0](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/LICENSE).
