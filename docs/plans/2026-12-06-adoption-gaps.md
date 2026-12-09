# Adoption Gaps Implementation Plan (timing, visuals, car-like robots)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans, in ponytail **ultra** mode, with a **thermocode** review of each task's diff before its commit. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Close three adoption gaps: waypoints have no timing (gap 2), nothing shows a plan executing (gap 3), car-like robots are unsupported (gap 5).

**Architecture:** `Trajectory` and the Reeds-Shepp space sit beside the planners; neither planner changes. `World` learns to check curved motions through one new `StateSpace` virtual whose default (1 chord) reproduces today's exact straight-segment check bit-for-bit, so every existing golden digest stays fixed.

**Tech Stack:** C++17, GoogleTest, nanobind, MuJoCo + Pillow (example only), matplotlib (example only), OMPL (cross-validation only, behind `DETPLAN_DIFFERENTIAL`).

**Spec:** the gaps list in the 2026-12-06 session ("How developers will use it"); `docs/future.md` (local only).

## Decisions (ponytail ultra)

| Question | Decision | Why |
|---|---|---|
| Timing: built-in or TOPP-RA/ruckig? | Built-in **rest-to-rest** profile per straight segment | A spline through 3 shortcut waypoints bulges off the collision-checked segments; rest-to-rest stays exactly on them, is time-optimal per segment, deterministic, `sqrt`-only. Docs show TOPP-RA/ruckig for non-stop motion, with the re-check caveat |
| Trajectory over SE(2)/car paths | **R^n only** (arm joint space, point robots) | Curved/periodic timing is a separate problem; add when asked |
| Dubins or Reeds-Shepp? | **Reeds-Shepp** | Both planners assume symmetric motions (RRT-Connect replays goal-tree edges backwards; D-PRM\* checks each undirected edge once). Reeds-Shepp is symmetric; Dubins is not and would need directed planners |
| Symmetry exactness | Compute the RS path for a canonical (lexicographic) order of the endpoints and reverse it for the other order | `interpolate(b, a, t)` must trace exactly the curve of `interpolate(a, b, 1 − t)` |
| World + curved motions | `StateSpace::motion_chords(a, b)`; World checks the polyline through `interpolate(a, b, k/n)` | Default 1 = today's exact check. RS returns enough chords for sagitta ≤ `chord_tolerance` |
| D-PRM\* with Reeds-Shepp | Supported but **not recommended** (edge costs use the SE(2) NN metric); documented | Fixing needs D-PRM\* edge-cost changes that risk golden digests |
| Car demo visual | Static PNG of car poses along the path; arm gets the GIF | Cheapest clear picture of a reversing manoeuvre |

## Global Constraints

- Same as [`2026-12-06-usefulness.md`](2026-12-06-usefulness.md): C++17 `-Werror`, clang-format 22.1.5, clang-tidy 22.1.8, determinism rules 1–7, FP code in `src/`, ≤ 5 files per phase, short modular commits, no `Co-Authored-By:`.
- The 4 existing golden digests must not change.
- Reeds-Shepp formulas follow OMPL's `ReedsSheppStateSpace` (BSD-3-Clause, Rice University): keep its notice in the source file.
- Python examples: ruff clean, `mypy --strict --ignore-missing-imports` clean; MuJoCo/Pillow/matplotlib never become library dependencies.

## Review Focus

1. **Duplicate consecutive waypoints** (zero-length segment): `Trajectory` gives it zero duration, no NaN. Test in Task 1.
2. **One joint not moving** in a segment (`Δq_i = 0`): it must not divide by zero or constrain the speed. Test in Task 1.
3. **RS symmetry**: `distance(a, b) == distance(b, a)` bit-for-bit and `interpolate(b, a, t) == interpolate(a, b, 1 − t)` on random pairs. Test in Task 5.
4. **Heading wrap**: an RS goal at θ = π − ε from a start at −π + ε is a short turn, not a full circle. Test in Task 5.
5. **Thin wall across an RS arc**: World with a 1e-3-thick wall crossing the curve between waypoints is detected. Test in Task 5.

---

### Task 1: `Trajectory` (gap 2)

**Files:** create `include/detplan/trajectory.hpp`, `src/trajectory/trajectory.cpp`, `tests/test_trajectory.cpp`; modify `src/CMakeLists.txt`, `tests/CMakeLists.txt`.

**Produces:**
```cpp
// Rest-to-rest timing along the straight segments of an R^n path (arm joint
// space, point robots): stops at every waypoint, so the motion never leaves the
// validated segments. Time-optimal per segment under |v_i| <= max_velocity[i],
// |a_i| <= max_acceleration[i]. Bad input throws std::invalid_argument.
class Trajectory {
 public:
  Trajectory(std::vector<State> path, std::vector<double> max_velocity,
             std::vector<double> max_acceleration);
  double                     duration() const;
  const std::vector<double>& waypoint_times() const;  // arrival time of each waypoint
  State                      position(double t) const;  // t clamped to [0, duration]
  State                      velocity(double t) const;
};
```
Per segment with `Δ = q_b − q_a`: `ṡ_max = min_i v_i/|Δ_i|`, `s̈_max = min_i a_i/|Δ_i|` over `Δ_i ≠ 0`. Triangle if `ṡ_max² ≥ s̈_max` (`t_acc = √(1/s̈_max)`, `T = 2 t_acc`), else trapezoid (`t_acc = ṡ_max/s̈_max`, `T = 1/ṡ_max + ṡ_max/s̈_max`). Segment lookup: `std::upper_bound` on `waypoint_times`.

- [x] Tests: `Trajectory.TriangleProfile` (0→1, v=a=1: T=2, x(1)=0.5, v(1)=1); `Trajectory.TrapezoidProfile` (0→4, v=a=1: T=5); `Trajectory.SlowestJointSetsPace` (Δ=(1,4), v=(1,1): both joints finish together, T matches the 0→4 case); `Trajectory.LimitsRespected` (random 7-D path, 1 kHz samples: |v_i| ≤ v_max_i(1+1e-12), finite-difference |a_i| ≤ a_max_i·1.01); `Trajectory.StaysOnSegments` (every sample lies on its segment: residual ≤ 1e-12); `Trajectory.RestAtWaypoints` (velocity 0 at every waypoint time; position equals the waypoint); `Trajectory.DuplicateWaypointZeroDuration` and `Trajectory.StillJoint` (Review Focus 1–2); `Trajectory.RejectsBadInput` (empty path, dim mismatch, v or a ≤ 0, non-finite).
- [x] Implement, verify (release + san + format + tidy), thermocode, commit `feat: rest-to-rest Trajectory`.

### Task 2: `Trajectory` in Python + timing guide

**Files:** `bindings/python_bindings.cpp`, `bindings/test_bindings.py`, create `docs/guide/trajectory.md`, `mkdocs.yml`.

- [x] Bind `Trajectory`; test: golden RRT path after `shortcut` → `Trajectory` with v = a = 1 → `position(0)`/`position(duration)` equal the endpoints, `velocity` 0 at waypoint times. Commit `feat(py): bind Trajectory`.
- [x] Guide page: why rest-to-rest (stays on the validated path), C++ and Python usage, and TOPP-RA/ruckig for non-stop motion with the "re-check the smoothed path" caveat. Snippets executed. `mkdocs build --strict`. Commit `docs: waypoints-to-trajectory guide`.

### Task 3: Arm GIF (gap 3)

**Files:** `examples/plan_arm_mujoco.py`, create `docs/assets/arm_mujoco.gif`, `README.md`.

- [x] The example times the shortcut path with `Trajectory` (v = 1.5 rad/s, a = 3 rad/s² per joint) and prints the duration. `python examples/plan_arm_mujoco.py out.gif` renders it with `mujoco.Renderer` + Pillow at 25 fps (visual-only floor, a fixed camera); with no argument nothing is rendered, so CI stays headless.
- [x] Render the GIF (≤ 3 MB), embed it in the README. Commit `docs(examples): render the arm plan to a GIF`.

### Task 4: World checks curved motions

**Files:** `include/detplan/state_space.hpp`, `include/detplan/world.hpp`, `src/collision/world.cpp`, `tests/test_world.cpp`.

**Produces:**
```cpp
// StateSpace: straight chords whose polyline through interpolate(a, b, k/n)
// approximates the motion a -> b. 1 means position moves in a straight line (exact).
virtual std::size_t motion_chords(const State& a, const State& b) const { return 1; }

// World: checks a -> b as `space` moves; endpoints are a and b themselves.
bool is_motion_valid(const StateSpace& space, const State& a, const State& b) const;
PlanResult shortcut(const PlanResult& result, const StateSpace& space, const World& world,
                    const PlannerParams& params);
```
- [x] Tests: `World.CurvedMotionUsesChords` (a stub space returning 2 chords with a bent interpolate detects a box the straight segment misses); `World.ShortcutOverloadMatches` (equals `shortcut(…, motion lambda, …)` on the golden scene). All golden digests unchanged. Commit `feat: World checks curved motions`.

### Task 5: `ReedsSheppSpace` (gap 5)

**Files:** create `include/detplan/reeds_shepp_space.hpp`, `src/spaces/reeds_shepp_space.cpp`, `tests/test_reeds_shepp.cpp`; modify both `CMakeLists.txt`.

**Produces:**
```cpp
// Car that drives forwards and backwards with a minimum turning radius:
// state (x, y, theta), theta in [-pi, pi). distance = shortest Reeds-Shepp path
// length, symmetric bit-for-bit. id() = 0x0003, angle_start_index() = 2,
// angular_weight() = r^2 (NN heuristic). motion_chords: chord arc length
// L = 2r·acos(1 − chord_tolerance/r), so World's polyline stays within
// chord_tolerance of the curve.
class ReedsSheppSpace : public StateSpace {
 public:
  ReedsSheppSpace(Bounds bounds, double turning_radius, double chord_tolerance = 1e-3);
};
```
- [x] Tests: `ReedsShepp.EndpointsExact` (interpolate at 0 and 1 hits a and b within 1e-9 on 2000 random pairs); `ReedsShepp.Symmetric` (Review Focus 3); `ReedsShepp.LowerBounds` (≥ Euclidean, ≥ r·|wrapped Δθ|); `ReedsShepp.KnownValues` (straight ahead d → d, straight back d → d, quarter turn → r·π/2); `ReedsShepp.HeadingWrap` (Review Focus 4); `ReedsShepp.ThinWallOnArc` (Review Focus 5, via `World::is_motion_valid(space, …)`); `ReedsShepp.RejectsBadInput` (r ≤ 0, tolerance ≤ 0 or ≥ r, bad bounds). Commit `feat: Reeds-Shepp state space`.

### Task 6: Cross-validate against OMPL

**Files:** `tests/test_ompl_differential.cpp`.

- [x] `ReedsSheppParity.DistanceMatchesOmpl`: 10 000 random pairs, r ∈ {0.5, 1, 2}: `|ours − OMPL| ≤ 1e-9·max(1, OMPL)`. Commit `test: Reeds-Shepp parity with OMPL`.

### Task 7: Golden car scene + Python

**Files:** `tests/test_golden_master.cpp`, `bindings/python_bindings.cpp`, `bindings/test_bindings.py`.

- [x] `GoldenMaster.RRTConnectReedsShepp`: RS (r = 1) in a 10×10 World with two boxes, RRT-Connect, fixed seed; digests from `GOLDEN_DUMP`. Commit `test: golden digest for a Reeds-Shepp scene`.
- [x] Bind `ReedsSheppSpace` and the World `shortcut` overload; Python reproduces the new golden digests. Commit `feat(py): bind ReedsSheppSpace`.

### Task 8: Car example (gaps 3 + 5)

**Files:** create `examples/plan_car.py`, create `docs/assets/car_parking.png`, `.github/workflows/ci.yml`, `README.md`.

- [x] Parallel-parking scene: real obstacles drawn, planning against obstacles inflated by the car's circumscribed radius (point-robot World). RRT-Connect + World `shortcut`; asserts solved, deterministic, the path reverses at least once. `python examples/plan_car.py out.png` draws car outlines along the path. CI runs it without output. Commit `docs(examples): Reeds-Shepp parking`.

### Task 9: Docs

**Files:** `CHANGELOG.md`, `docs/reference/api.md`, create `docs/guide/car.md`, `mkdocs.yml`.

- [x] CHANGELOG + API reference (`Trajectory`, `motion_chords`, World overloads, `ReedsSheppSpace`, D-PRM\* caveat). Car guide. Snippets executed, `mkdocs build --strict`. Commits: `docs: changelog for timing and car-like robots`, `docs: car-like robots guide and API`.

---

## Status (2026-12-07): done, with these deviations

- **`motion_polyline`, not `motion_chords`.** Uniform chords through `interpolate(a, b, k/n)` can cut across a cusp, missing its tip by up to half a chord. The space now returns the polyline's vertices itself, with every cusp and segment join as a vertex (`ReedsShepp.PolylineHugsPath`).
- **RRT-Connect did change.** Its connect phase re-queried the nearest node every step, which loops forever when the nearest-neighbour metric is only a heuristic for `space.distance` (Reeds-Shepp). It now steps from the node it just added; all existing golden digests are unchanged.
- **Shared angle wrap.** `wrap_angle` moved to `src/spaces/angle.hpp` (it would have been the third copy).
- **OMPL parity covers distance only.** Different Reeds-Shepp paths often tie for shortest, and OMPL (built with FMA) can round to the other one, so midpoints are not comparable. All 18 words occur in the 30 000 test pairs.
- **Car footprint.** The parking example covers the car with three discs checked through callbacks: inflating by the circumscribed radius left the parked car 1.4 m from the kerb.
- **T2 hardening.** Rebuilding with every `sin`/`cos`/`atan2`/`asin`/`acos` nudged ±1 ulp (a stand-in for another platform's libm) changed the golden Reeds-Shepp digest in 8 of 40 trials: near-ties between words flipped. Treating lengths within 1e-10 (relative) as tied fixes it: 0 of 400 trials change, and the golden digest is the same. The cross-toolchain CI job is still the real test.
