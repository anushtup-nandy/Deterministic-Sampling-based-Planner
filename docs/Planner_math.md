# Deterministic Sampling-Based Planner — Project Spec status: draft

# Deterministic Sampling-Based Planner

> A small C++ planning library whose headline guarantee is **bit-for-bit reproducibility**: identical `(start, goal, environment, seed)` produces a byte-identical path, every run, forever. Sampling-based planners that are also _provably deterministic_ do not exist as a clean, tested open-source package. This is the gap.

The point of the project is not "another RRT." It is to treat **determinism as a first-class, tested property** and to do the software engineering around it to a standard that most robotics code never reaches. That combination — a real but unglamorous pain point, solved with visible rigour — is what earns recognition.

---

## 1. Thesis & positioning

OMPL is the incumbent and is excellent, but it treats reproducibility as a logging/database concern, not an algorithmic guarantee; its planners are seeded but determinism across runs/builds is not a contract you can lean on. The value proposition here is narrow and sharp:

- **What people actually want.** Reproducible planning for CI/regression testing, for safety cases ("the certified system produces the same plan"), for debugging ("I cannot reproduce the failure"), and for the increasingly common requirement that a planner be a _pure function_ of its inputs so it can sit inside a deterministic replay/simulation harness.
- **Why it's hard enough to be interesting.** Naïve "just set a seed" does not work. The non-determinism lives in places that look innocent — distribution sampling, container iteration order, floating-point reduction order, transcendental functions, and tie-breaking in nearest-neighbour queries. Closing all of them is a genuine engineering problem with a satisfying, demonstrable result.
- **Why it fits you.** You have already solved the conceptually hardest piece in production (position-quantised PRNG seeding to defeat float-rounding sensitivity). This is extracting and generalising something you understand, not learning a new domain on a deadline.

**Non-goals.** Not competing with OMPL on planner breadth. Not a perception/collision-geometry library (wrap an existing one). Not torque-level or kinodynamic planning in v1 — geometric planning only.

---

## 2. Determinism: the technical core

Define the guarantee in **tiers**, and be explicit in the README about which tier the library promises. This honesty is itself a selling point.

|Tier|Guarantee|Difficulty|v1 scope|
|---|---|---|---|
|**T0 — Repeatability**|Same binary, same machine → identical output|Trivial-ish|Implicit|
|**T1 — Run-independence**|Across restarts, address layouts, wall-clock, regardless of process state → identical output|Moderate|**Hard contract**|
|**T2 — Build/platform-independence**|Across compilers / OS / CPU → byte-identical output|Hard|**Best-effort, documented**|

T1 is the headline promise and is fully achievable. T2 is the research-grade stretch; treat it as a documented aspiration with a clearly-stated constraint set, not a silent claim.

### 2.1 Inventory of non-determinism sources

This list _is_ the design. Each item is both a hazard and a test target.

1. **PRNG portability.** `std::mt19937` is well-defined and portable in its raw output, but `std::uniform_real_distribution` and `std::normal_distribution` are **not** portable — the standard does not fix the algorithm, so the same engine + same seed yields different reals across libstdc++/libc++/MSVC. _Decision:_ implement the distribution transforms in-library (canonical $[0,1)$ mapping via fixed bit manipulation), never rely on `<random>` distributions. This single decision buys most of T2 on the sampling side.
    
2. **Seed derivation from physical state.** Deriving the stream seed from `(start, goal)` must be insensitive to float rounding. Quantise positions to a fixed resolution (your 1 mm hash) and angles to a fixed grid before hashing, so two callers that compute the "same" query through different float paths still seed identically. The quantum is a public, documented parameter.
    
3. **Container iteration order.** Any iteration over a hash-based container (`unordered_map/set`) leaks allocator/hash state into control flow. _Decision:_ ban hash-ordered iteration in algorithmic paths; iterate over ordered containers or explicitly index-sorted views.
    
4. **Nearest-neighbour tie-breaking.** When two candidates are equidistant (exactly, after quantisation, or within tolerance), the choice must be a pure function of the data — break ties by ascending node index, never by insertion/memory order. The NN structure (k-d tree / GNAT) must itself build deterministically.
    
5. **Floating-point reduction order.** $\sum$ over neighbours, cost accumulation, and any reduction must use a **fixed evaluation order**. No unordered parallel reductions. Compile with contraction disabled (`-ffp-contract=off`) so FMA fusion does not silently change results between targets; document this as a build requirement for T2.
    
6. **Transcendental functions.** SE(2)/SE(3) interpolation calls `sin/cos/atan2`, and libm implementations are not bit-identical across platforms. This is the true T2 blocker. _Decision:_ for T1, the platform's libm is fine. For T2, offer an optional vendored, correctly-rounded math path (or restrict the angle quantum and use a fixed table) and document the trade-off. Do **not** pretend T2 holds while calling the system `sin`.
    
7. **Threading.** The deterministic core is **single-threaded by contract.** Any parallelism (e.g. parallel edge validation) is opt-in and must use a deterministic reduction with fixed work partitioning, or it is excluded from the determinism guarantee. State this loudly.
    

### 2.2 The provenance hash

Every `PlanResult` carries a `solution_digest`: a hash over the canonicalised waypoint sequence (quantised coordinates, fixed serialisation order). This is the object that tests assert on and that users put in CI golden files. Also expose an `input_digest` over `(state_space_id, start, goal, env_hash, seed, params)` so a result is self-describing: _this output came from exactly this input._

---

## 3. Planners (v1)

Two, deliberately. One familiar planner made deterministic (credibility/onboarding), one planner whose structure is _naturally_ suited to determinism (the interesting one).

### 3.1 Deterministic RRT-Connect (the patch)

Standard bidirectional RRT-Connect, but every stochastic decision — sample, goal-bias coin, extension step — draws from the single deterministic stream; NN ties broken by index; tree node ordering fixed. This is the "I made the planner you already use reproducible" result. Easy to explain, easy to benchmark against OMPL's `RRTConnect` for _validity_ parity.

### 3.2 D-PRM* (low-dispersion deterministic PRM*)

The theoretically grounded one. Replace i.i.d. random sampling with a **low-dispersion deterministic sequence** (Halton, then Sobol). The relevant quantity for planning is **dispersion**, not discrepancy: $$ \delta(P; X) ;=; \sup_{x \in X}; \min_{p \in P}; \lVert x - p\rVert, $$ which controls resolution completeness, whereas discrepancy controls integration error. Low-dispersion sequences achieve $\delta(P_n) \sim n^{-1/d}$.

The pay-off is not just reproducibility. Deterministic low-dispersion sampling admits asymptotic optimality with a connection radius that scales as $$ r_n ;\propto; n^{-1/d}, $$ i.e. _without_ the $\big(\tfrac{\log n}{n}\big)^{1/d}$ factor that i.i.d. PRM* requires (Janson, Ichter & Pavone, IJRR 2018). So D-PRM* is simultaneously **deterministic** and **theoretically at least as good** as randomised PRM* — that framing is the headline of the eventual writeup, and it is defensible.

The `*` (rewiring) gives anytime cost improvement; ship it but make rewiring deterministic via fixed candidate ordering.

---

## 4. API surface

Keep the core tiny and orthogonal — this is where "good software practice" is visible. The user supplies a state space, a validity checker, and a distance metric; the planner is generic over them.

```cpp
// State space: representation, sampling, interpolation, distance.
// Implementations: RealVectorSpace<N>, SE2Space, SE3Space (v1).
class StateSpace {
  virtual std::size_t dim() const = 0;
  virtual void        enforce_bounds(State&) const = 0;
  virtual double      distance(const State&, const State&) const = 0;
  virtual State       interpolate(const State& a, const State& b, double t) const = 0;
  virtual std::uint64_t id() const = 0;   // feeds input_digest
};

// Determinism lives here: a portable, in-house sampler, NOT std::distributions.
class LowDiscrepancySampler {     // Halton / Sobol
  explicit LowDiscrepancySampler(std::uint64_t seed, std::size_t dim);
  void next(std::span<double> unit_cube_point);   // deterministic, index-driven
};

// User-provided; must itself be deterministic & side-effect-free.
using ValidityFn = std::function<bool(const State&)>;
using MotionValidityFn = std::function<bool(const State&, const State&)>;

struct PlannerParams {
  std::uint64_t seed;
  double        position_quantum = 1e-3;   // metres, for seed derivation
  double        angle_quantum     = 1e-3;   // radians
  std::size_t   max_samples       = 10000;
  // planner-specific knobs (goal_bias, connection_radius_gamma, ...)
};

struct PlanResult {
  Status              status;          // Solved / Approximate / Timeout / Invalid
  std::vector<State>  path;
  double              cost;
  std::uint64_t       input_digest;    // self-describing
  std::uint64_t       solution_digest; // the thing CI asserts on
  PlannerStats        stats;           // samples, NN queries, time (non-contractual)
};

class Planner {                        // RRTConnect, DPRMStar implement this
  PlanResult solve(const State& start, const State& goal,
                   const StateSpace&, const ValidityFn&,
                   const MotionValidityFn&, const PlannerParams&);
};
```

Design rules worth enforcing as project conventions:

- `solve()` is a **pure function** of its arguments. No globals, no clocks in control flow, no `static` mutable state. (Time may be _measured_ into `stats`, never _branched on_.)
- Collision geometry is the user's job; ship an optional adapter for one library (FCL) as an example, not a hard dependency.
- Python bindings via **nanobind** (lighter, modern) exposing the same surface, returning the digests so determinism is testable from Python too.

---

## 5. Test strategy — the part that earns respect

This section is the differentiator. Most planning repos have a demo `main()` and no tests. Yours will have a determinism suite that _proves the headline claim_.

1. **The headline property test.** $\forall$ problem $q$ in a corpus, $\forall$ repeats $k$: `solve(q).solution_digest` is identical across all $k$ runs, across process restarts, and across `LD_PRELOAD`/ASLR perturbation. This is the one-line claim the README makes, mechanically verified.
    
2. **Golden-master regression.** Canonical problem set with checked-in expected digests. CI fails if any digest changes — so _any_ accidental non-determinism (a new `unordered_map`, an unintended `-ffast-math`) is caught at PR time. This is the test that makes the property _stay_ true.
    
3. **Metamorphic / equivariance tests.** Translating the whole problem by $v$ translates the solution by $v$ (for `RealVectorSpace`); rotating an SE(2) problem rotates the path. These catch subtle frame/quantisation bugs that golden tests alone miss, and they read as genuinely thoughtful.
    
4. **Differential testing vs OMPL.** Not for determinism (OMPL isn't deterministic) but for **validity parity**: on shared benchmark scenes, your paths are collision-free, connect start→goal, and land within a cost factor of OMPL's. Establishes you aren't deterministic-but-wrong.
    
5. **Cross-platform CI matrix.** `{ubuntu, macos, windows} × {gcc, clang, msvc}`. T1 must pass on every cell. The matrix doubling as the T2 evidence base (which cells achieve byte-identity) is honest and informative.
    
6. **Sanitizers & fuzzing.** ASan/UBSan in CI; a libFuzzer target on the input surface (random spaces/obstacles) asserting "never crashes, never returns an invalid path." TSan only on the opt-in parallel path.
    
7. **Coverage gate** (e.g. ≥90% on the core) and **clang-tidy/clang-format** as required checks.
    

---

## 6. Engineering scaffolding (the "teaches good practice" checklist)

- **Build:** CMake with presets; library + tests + bindings as separate targets; `FetchContent` for test deps only.
- **CI:** GitHub Actions running the matrix above, sanitizers, coverage, lint, and a docs build, all required to merge.
- **Versioning:** SemVer; the determinism guarantee tier is part of the API contract — a digest change is by definition a **major** version bump, and you document it that way. (This rule is itself a memorable, quotable design decision.)
- **Docs:** mkdocs-material site with a "Determinism" page that _is_ the tier table plus the non-determinism inventory. Doxygen for API reference.
- **Hygiene:** conventional commits, a CHANGELOG, a CONTRIBUTING that explains the determinism invariants a PR must not break, pre-commit hooks.

---

## 7. Milestones (~1 month of evenings, ~40–60 h)

Scoped so there is an _announceable_ artifact even if weeks 3–4 slip. MVP is end of Week 2.

**Week 1 — skeleton + determinism harness.** `RealVectorSpace<N>`, the portable sampler (uniform + Halton), `ValidityFn` interface, repo scaffolding, CI green on an empty test. Land the headline property test against a trivial straight-line planner first — _build the determinism test before the planner._ This ordering is the whole philosophy.

**Week 2 — Deterministic RRT-Connect (MVP, announceable).** Working planner in 2D/3D, headline + golden + one metamorphic test passing on the full CI matrix at **T1**. Docs site live with the tier table. _This is a shippable "show HN / r/robotics" post on its own:_ "A motion planner that returns the same path every time, with the tests to prove it."

**Week 3 — D-PRM*.** Halton-sampled PRM* with deterministic rewiring; dispersion-scaled connection radius; SE(2) space. Differential-validity tests vs OMPL on 2–3 standard scenes. Benchmark page (success rate, cost, time distributions with proper statistics, not single numbers).

**Week 4 — bindings, polish, T2 evidence, launch.** nanobind Python API returning digests; Sobol sampler; the T2 study (which CI cells achieve byte-identity, the libm caveat written up honestly); README/announcement. Optional stretch: SE(3) space.

**Explicit cuts if time runs short:** SE(3), Sobol, the parallel path, and FCL adapter are all deferrable. RRT-Connect + the proven T1 guarantee + clean tests is already a complete, defensible release.

---

## 8. Risks & honest caveats

- **T2 may not be fully reachable without a vendored math library.** That's fine — say so. "T1 guaranteed, T2 best-effort with these constraints" is more credible than a silent over-claim and is itself a talking point.
- **Differential testing scope creep.** Resist building an OMPL-comparison framework; a handful of fixed scenes is enough to establish validity parity.
- **Naming/positioning.** Lead every description with _reproducible / deterministic_, not _fast_. Speed is not the claim and inviting that comparison loses against OMPL.
- **IP cleanliness.** This is generic geometric planning with no armatrix specifics — keep it that way (no internal scene formats, no `super_planner.py` lineage) and it stays unambiguously yours.

---

## 9. Open decisions (for the next iteration of this doc)

- Header-only core vs compiled? (Leaning compiled core + thin headers, for the FP-flag control T2 needs.)
- Name. (Candidates to bikeshed later; lead with the determinism framing whatever it is.)
- License: ~~Apache-2.0 vs MIT~~ — **decided 2026-09-08: MIT** (owner preference; relicensed while sole-author).
- Whether the goal-region abstraction is a `ValidityFn` on the goal or a first-class `GoalRegion` (affects the API's longevity).
