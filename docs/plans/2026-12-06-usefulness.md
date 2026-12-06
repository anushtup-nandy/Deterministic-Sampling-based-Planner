# Usefulness Phase Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task, in ponytail **ultra** mode, with a **thermocode** review of each task's diff before its commit. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make detplan useful for real 2D/3D and robot-arm planning (roadmap §1–§4) before it is packaged or promoted.

**Architecture:** Every feature sits *beside* the planners, never inside them: a native `World` that produces the validity callbacks and the `env_hash`, a pure `shortcut()` post-pass over a `PlanResult`, and a `CallTrace` that wraps the callbacks. `RRTConnect::solve` and `DPRMStar::solve` stay untouched, so the existing golden digests cannot move.

**Tech Stack:** C++17, CMake presets, GoogleTest, nanobind v2.4.0, MuJoCo (Python example only).

**Spec:** [`docs/future.md`](../future.md) §1–§4. Deviations are listed below; this plan wins where they conflict.

## Ponytail-ultra cuts (deviations from `future.md`)

| Roadmap item | Decision | Revisit when |
|---|---|---|
| Arm: per-axis wrap mask + weights | **Dropped.** Panda-class arms have finite joint limits; `RealVectorSpace(7)` already models them | An arm with a continuous joint shows up |
| Batched Python validity | **Dropped.** The native `World` removes the per-state Python call; in MuJoCo scenes the cost is the physics call, not the binding | A profiler says the binding dominates |
| World: occupancy / voxel grid | **Deferred.** Boxes + spheres, point robot (inflate obstacles by the robot radius) | A user brings a map |
| World motion check resolution | **Removed.** Exact segment-vs-box / segment-vs-sphere tests; no step size to tune | — |
| Divergence report via a per-iteration planner trace | **Reframed:** wrap the callbacks, zero planner changes. On one build the planner is T1-deterministic, so callbacks are the only divergence source; across platforms the recorded *inputs* show the first drift | — |
| Dataset-generation API | **Dropped.** A Python loop over queries is the API | — |
| Cached roadmaps, multithreading | **Deferred** | A multi-query user / a profiler |
| PyPI wheels, launch, SE(3) | **Out of scope** (roadmap §5–§6, §3 SE(3)); separate plans | This plan is done |

## Global Constraints

- C++17, `-Wall -Wextra -Wpedantic -Werror`; clang-format 22.1.5 clean; clang-tidy (CI, 22.1.8) clean.
- Determinism rules 1–7 in `CLAUDE.md` apply to all new `src/` code (no `<random>`, no unordered containers, no `std::hash`, fixed evaluation order, no wall-clock branching, pure functions).
- The three existing golden digests in `tests/test_golden_master.cpp` must not change.
- FP code lives in `src/` (built with `-ffp-contract=off -fno-fast-math`); `include/detplan/` holds declarations only.
- No new runtime dependency for `libdetplan`. MuJoCo is an example-only Python dependency.
- Invalid user input at construction raises `std::invalid_argument` (nanobind maps it to `ValueError`); invalid *queries* return `Status::kInvalid` as today.
- Max 5 files per editing phase; verify green after each.
- Commits: short conventional subject (≤ 60 chars), one logical change each, no `Co-Authored-By:`.
- Once Task 3 lands, the `World::hash()` byte layout is part of the digest contract: changing it is a major bump.

## Review Focus

1. **Zero-length motion** (`a == b`): `is_motion_valid(a, a)` must equal `is_valid(a)`. Test in Task 2.
2. **Grazing a face**: a segment lying exactly on a box face (axis component 0, coordinate `== low`) collides, because boxes are closed. Test in Task 2.
3. **Start or goal inside an obstacle**: `solve(..., world, ...)` returns `kInvalid` with `input_digest` still set. Test in Task 2.
4. **Thin wall between waypoints**: both endpoints free, segment crosses a 1e-3-thick box: invalid (the case discretised checkers miss). Test in Task 2.
5. **State/world dimension mismatch**: extra coordinates (SE(2) θ) are ignored; a state shorter than the world is invalid, never an out-of-bounds read. Test in Task 2.

## Verification (every task)

```bash
cmake --build --preset release && ctest --preset release        # all green
cmake --build --preset san && ctest --preset san                # ASan+UBSan green
clang-format --dry-run -Werror <changed C++ files>              # no output
```

Python tasks also run:

```bash
cmake -B build-extras -DCMAKE_BUILD_TYPE=Release -DDETPLAN_BUILD_BINDINGS=ON \
      -DDETPLAN_BUILD_EXAMPLES=ON -DDETPLAN_BUILD_TESTS=OFF
cmake --build build-extras --parallel
PYTHONPATH=build-extras/bindings python3 bindings/test_bindings.py
```

---

### Task 1: README leads with the cross-platform digest table

**Files:**
- Modify: `README.md` (Determinism Tiers section)

- [ ] **Step 1:** Under the tier table, add the 3-row digest table from `docs/future.md` ("The strongest result is buried") with the sentence: identical on Ubuntu/GCC, Ubuntu/Clang, macOS/Clang (arm64), Windows/MSVC in CI; 3 scenes, so evidence, not proof. Change the T2 status cell to `Best-effort; matched on 4 toolchains in CI`.
- [ ] **Step 2:** Commit: `docs: show cross-platform digest match in README`
- [ ] **Step 3 (owner, not the agent):** tag and publish v0.2.0 from the current `[Unreleased]` before Task 2's entries land in it. A release is outward-facing.

---

### Task 2: Native `World` with exact motion checks and `solve()` overload

**Files:**
- Create: `include/detplan/world.hpp`, `src/collision/world.cpp`, `tests/test_world.cpp`
- Modify: `src/CMakeLists.txt` (add `collision/world.cpp`), `tests/CMakeLists.txt` (add `test_world`)

**Interfaces:**
- Produces:
  ```cpp
  namespace detplan {
  // Axis-aligned boxes and spheres in R^dim. A State is placed by its first `dim`
  // coordinates (a point robot); extra coordinates (e.g. SE(2) theta) are ignored.
  class World {
   public:
    explicit World(std::size_t dim);                                      // dim >= 1
    void add_box(std::vector<double> low, std::vector<double> high);       // closed AABB
    void add_sphere(std::vector<double> center, double radius);           // closed ball
    std::size_t   dim() const;
    bool          is_valid(const State& s) const;
    bool          is_motion_valid(const State& a, const State& b) const;  // exact, straight segment
    std::uint64_t hash() const;
  };
  // Sets params.env_hash = world.hash() and plans against the world.
  PlanResult solve(Planner& planner, const State& start, const State& goal,
                   const StateSpace& space, const World& world, PlannerParams params);
  }
  ```

- [ ] **Step 1: Write the failing tests** in `tests/test_world.cpp`:
  - `World.PointInsideBoxAndSphereInvalid`: `World w(2)`, box `{4,4}-{6,6}`, sphere `{8,8}` r=1. `(5,5)` and `(8,8.5)` invalid; `(1,1)` valid; `(4,5)` (on face) invalid.
  - `World.ThinWallCrossingDetected`: box `{5,0}-{5.001,10}`; `is_motion_valid((1,5),(9,5))` false; `is_valid` of both endpoints true.
  - `World.ZeroLengthMotionMatchesPointCheck`: for `(5,5)` and `(1,1)`, `is_motion_valid(p,p) == is_valid(p)`.
  - `World.GrazingFaceCollides`: box `{4,4}-{6,6}`; segment `(4,0)→(4,10)` invalid; `(3.999,0)→(3.999,10)` valid.
  - `World.SegmentMissesSphere`: sphere `{5,5}` r=1; `(0,7)→(10,7)` valid; `(0,5.5)→(10,5.5)` invalid.
  - `World.ExtraCoordsIgnoredShortStateInvalid`: `World(2)`, box `{4,4}-{6,6}`; `(1,1,3.0)` valid, `(5,5,0.0)` invalid, `State{{1.0}}` invalid, motion with a 1-D endpoint invalid.
  - `World.ConstructionRejectsBadInput`: `EXPECT_THROW` `std::invalid_argument` for `World(0)`, box with wrong dim, box with `low > high`, sphere with wrong dim, negative radius.
  - `World.HashIdentityAndSensitivity`: two identically built worlds → equal hash; changing a radius by 1e-12 → different; empty `World(2)` vs `World(3)` → different; same obstacles in a different order → different (documented: order is part of identity).
  - `World.SolveUsesWorldHashAndIsDeterministic`: R³ `RealVectorSpace {0,0,0}-{10,10,10}`, `World(3)` with box `{4,0,0}-{6,8,10}`; `solve(RRTConnect, (1,1,1), (9,1,1), ...)` twice → `kSolved`, equal digests, every consecutive path pair passes `world.is_motion_valid`; a second world with an extra sphere gives a different `input_digest`; a caller-set `params.env_hash = 99` is overridden (digest equals the run with `env_hash = 0`).
  - `World.StartInObstacleIsInvalid`: start `(5,5)` inside a box → `kInvalid`, `input_digest != 0`.
- [ ] **Step 2: Run** `cmake --build --preset release && ctest --preset release -R test_world` → FAIL (does not compile: `detplan/world.hpp` missing).
- [ ] **Step 3: Implement** `World` and `solve()` in `src/collision/world.cpp`.
  - Constructor and `add_*` validate and throw `std::invalid_argument` (Global Constraints).
  - `is_valid`: `s.dim() < dim_` → false; else false if inside any box (`low ≤ p ≤ high` on every axis) or sphere (`|p−c|² ≤ r²`).
  - `is_motion_valid`: either endpoint shorter than `dim_` → false. Box, slab test over `t ∈ [0,1]` with `d = b−a`:
    ```
    tmin = 0, tmax = 1
    for each axis i:
      if d_i == 0: if a_i < low_i or a_i > high_i: no hit; else continue
      t1 = (low_i − a_i)/d_i, t2 = (high_i − a_i)/d_i; order so t1 ≤ t2
      tmin = max(tmin, t1); tmax = min(tmax, t2); if tmin > tmax: no hit
    hit
    ```
    Sphere, closest point: `f = a−c`; `t = dd == 0 ? 0 : clamp(−(f·d)/(d·d), 0, 1)`; hit if `|f + t·d|² ≤ r²`. Accumulate dot products in axis order.
  - `hash()`: `hash::fnv1a` over, in order: `le64(dim)`; then each obstacle in insertion order as `le64(kind)` (box = 1, sphere = 2) followed by its doubles as `le64` of the IEEE-754 bit pattern (`std::memcpy` into `uint64_t`): box `low[0..dim) high[0..dim)`, sphere `center[0..dim) radius`. Reuse `hash::append_le64`.
  - `solve()`: copy params, set `env_hash = world.hash()`, call `planner.solve` with lambdas capturing `world` by reference.
- [ ] **Step 4: Run** the Verification block → all green, including the 3 untouched golden digests.
- [ ] **Step 5: Thermocode review** of the diff; fix structural findings.
- [ ] **Step 6: Commit:** `feat: native World with exact motion checks`

---

### Task 3: Golden 3D world scene + `World` in Python

**Files:**
- Modify: `tests/test_golden_master.cpp`, `bindings/python_bindings.cpp`, `bindings/test_bindings.py`

**Interfaces:**
- Consumes: `World`, `detplan::solve` (Task 2).
- Produces: Python `dp.World(dim)` with `add_box`, `add_sphere`, `dim`, `is_valid`, `is_motion_valid`, `hash`; `planner.solve(start, goal, space, world, params)` overload on both bound planners.

- [ ] **Step 1:** Add `GoldenMaster.RRTConnectR3World`: the scene from `World.SolveUsesWorldHashAndIsDeterministic` (seed 7, `max_samples` 5000), checked via `check("rrt_connect_r3_world", ...)`. Placeholder constants; run with `GOLDEN_DUMP=1 ./build/tests/test_golden_master`, paste the printed digests, re-run → PASS. The CI T2 job now compares this scene across all toolchains with no workflow change.
- [ ] **Step 2: Commit:** `test: golden digest for a 3D World scene`
- [ ] **Step 3:** Extend `test_bindings.py`: build the same world in Python, `RRTConnect().solve(start, goal, space, world, params)` → equals the new C++ golden digests; `dp.World(0)` raises `ValueError`.
- [ ] **Step 4:** Bind `World` (`nb::class_<World>`), and add the `World` overload of `solve` inside the existing `bind_planner` lambda (calls `detplan::solve(self, ...)`). Run the Python verification → PASS.
- [ ] **Step 5: Thermocode review**, then commit: `feat(py): bind World`

---

### Task 4: Deterministic `shortcut()`

**Files:**
- Create: `include/detplan/shortcut.hpp`, `src/planners/shortcut.cpp`, `tests/test_shortcut.cpp`
- Modify: `src/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  // Greedy deterministic shortcut. Returns `result` unchanged unless it is kSolved
  // with >= 3 waypoints. Recomputes path, cost (sum of space.distance) and
  // solution_digest (params quanta, space.angle_start_index()); keeps input_digest;
  // adds its motion checks to stats.collision_checks.
  PlanResult shortcut(const PlanResult& result, const StateSpace& space,
                      const MotionValidityFn& is_motion_valid, const PlannerParams& params);
  ```

- [ ] **Step 1: Write the failing tests** in `tests/test_shortcut.cpp` (use `World` from Task 2 for the scenes):
  - `Shortcut.EmptyWorldCollapsesToStraightLine`: R², empty `World(2)`, RRT `(1,1)→(9,9)` → shortcut path is exactly `{start, goal}`, cost `== space.distance(start, goal)`.
  - `Shortcut.ObstacleSceneShorterAndValid`: R², box `{4,4}-{6,6}`, RRT seed 42 → same endpoints, `path.size() <=` original, `cost <=` original, every segment passes `world.is_motion_valid`, `input_digest` unchanged, `solution_digest == hash::compute_solution_digest(path, 1e-3, 1e-3, 2)`.
  - `Shortcut.Deterministic`: two shortcuts of the same result → identical `solution_digest`.
  - `Shortcut.NonSolvedUnchanged`: a `kTimeout` result (`max_samples = 1`, walled-off goal) and a 2-waypoint solved result are returned with identical path and digests.
  - `Shortcut.WorksOnDPRMStar`: same obstacle scene via `DPRMStar` → valid, `cost <=` original.
- [ ] **Step 2: Run** → FAIL (header missing).
- [ ] **Step 3: Implement** in `src/planners/shortcut.cpp`. Greedy farthest-reachable pull; original consecutive segments are known valid, so `j = i+1` needs no check:
  ```
  out = [p0]; i = 0
  while i < n−1:
    j = n−1
    while j > i+1 and !is_motion_valid(p_i, p_j): j−−   // count each check
    out.push(p_j); i = j
  ```
  Mark it `// ponytail: O(n^2) motion checks worst case; switch to randomized/partial shortcutting if paths get long.`
- [ ] **Step 4: Run** the Verification block → green.
- [ ] **Step 5: Thermocode review**, then commit: `feat: deterministic greedy path shortcut`

---

### Task 5: 7-DOF arm example (MuJoCo) + `shortcut` in Python

**Files:**
- Create: `examples/plan_arm_mujoco.py`
- Modify: `bindings/python_bindings.cpp`, `bindings/test_bindings.py`, `.github/workflows/ci.yml` (extras job)

**Interfaces:**
- Consumes: `shortcut` (Task 4).
- Produces: Python `dp.shortcut(result, space, is_motion_valid, params)`.

- [ ] **Step 1:** Bind `shortcut` as a module function; add a `test_bindings.py` assertion that shortcutting the golden RRT result keeps `input_digest` and does not increase `cost`. Commit: `feat(py): bind shortcut`
- [ ] **Step 2:** Write `examples/plan_arm_mujoco.py`: an inline MJCF 7-joint capsule arm (no model download) with finite joint ranges and one box obstacle. `is_valid` sets `qpos`, runs `mj_kinematics` + `mj_collision`, returns `data.ncon == 0`. `is_motion_valid` checks interpolated configs at ≤ 0.05 rad max-joint spacing. Plan with `RRTConnect` over `RealVectorSpace` built from the joint ranges, then `shortcut`. Asserts: start and goal valid, `SOLVED`, two solves give equal digests, shortcut path no longer than the raw one and every segment valid. Prints both digests and waypoint counts.
- [ ] **Step 3:** CI extras job: `pip install mujoco`, then `PYTHONPATH=build-extras/bindings python examples/plan_arm_mujoco.py`.
- [ ] **Step 4:** Run the Python verification block and the example locally → green. Commit: `docs(examples): 7-DOF arm planning with MuJoCo`

---

### Task 6: `CallTrace` — locate where two runs diverged

**Files:**
- Create: `include/detplan/trace.hpp`, `src/trace/call_trace.cpp`, `tests/test_call_trace.cpp`
- Modify: `src/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Produces:
  ```cpp
  struct TraceEntry {
    std::uint64_t input;   // FNV-1a: kind byte (1 = state, 2 = motion) + exact IEEE bits of the state(s)
    bool          result;  // what the user's callback returned
  };
  class CallTrace {  // non-copyable, non-movable: wrapped callbacks capture `this`
   public:
    ValidityFn       wrap_valid(ValidityFn f);
    MotionValidityFn wrap_motion(MotionValidityFn f);
    const std::vector<TraceEntry>& entries() const;
  };
  // First index where a and b differ (input or result); the shorter length if one
  // is a strict prefix of the other; nullopt if identical.
  std::optional<std::size_t> first_divergence(const std::vector<TraceEntry>& a,
                                              const std::vector<TraceEntry>& b);
  ```

- [ ] **Step 1: Write the failing tests** in `tests/test_call_trace.cpp` (golden RRT R² scene):
  - `CallTrace.RecordingDoesNotChangeResult`: wrapped solve digests == unwrapped digests; `entries()` non-empty.
  - `CallTrace.IdenticalRunsDoNotDiverge`: two traced runs → `first_divergence == std::nullopt`.
  - `CallTrace.FlakyCheckerLocated`: run B's motion checker flips its answer on its 50th call → `first_divergence` returns some `k` with `a[k].input == b[k].input` and `a[k].result != b[k].result`.
  - `CallTrace.PrefixDiverges`: `a = {e1, e2}`, `b = {e1}` → `1`.
- [ ] **Step 2: Run** → FAIL (header missing).
- [ ] **Step 3: Implement** in `src/trace/call_trace.cpp`; hash with `hash::fnv1a` + `append_le64` over `std::memcpy`'d bits.
- [ ] **Step 4: Run** the Verification block → green.
- [ ] **Step 5: Thermocode review**, then commit: `feat: CallTrace to locate run divergence`

---

### Task 7: `CallTrace` in Python

**Files:**
- Modify: `bindings/python_bindings.cpp`, `bindings/test_bindings.py`

- [ ] **Step 1:** Test: a Python `free`/`motion` pair wrapped by `dp.CallTrace` reproduces the golden digests; a second run with a checker that flips on call 50 gives `dp.first_divergence(a.entries(), b.entries()) == k` with matching inputs at `k`.
- [ ] **Step 2:** Bind `TraceEntry` (read-only `input`, `result`), `CallTrace` (`wrap_valid` / `wrap_motion` with `nb::keep_alive<0, 1>()` so the returned callable keeps the trace alive), and `first_divergence`. Run the Python verification → PASS.
- [ ] **Step 3: Thermocode review**, then commit: `feat(py): bind CallTrace`

---

## Done when

All 7 tasks are committed on `feat/usefulness`, CI is green on every cell (including the T2 comparison, which now covers the 3D World scene), and a final commit `docs: changelog for World, shortcut, CallTrace` adds them and the arm example to `CHANGELOG.md` `[Unreleased]`.
