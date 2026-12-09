# Changelog

All notable changes to detplan are documented here. Format: [Keep a
Changelog](https://keepachangelog.com/en/1.1.0/); versioning: SemVer, with one
extra rule — **any change to a golden solution digest is a major bump**, even
if no API changed.

## [0.2.0] — 2026-12-09

### Added
- `PlannerParams::env_hash` — caller-supplied environment identity folded into
  `input_digest` (default `0` keeps existing digests unchanged).
- `StateSpace::angular_weight()` threaded into the k-d tree, so nearest-neighbour
  queries match a weighted SE(2) metric.
- `PlannerStats::solve_time_ms` now measured (never branched on).
- Sobol sampler (`src/sampling/sobol.*`).
- Cross-restart T1 test, benchmarks, fuzz target, CI: Windows/MSVC cell,
  T2 cross-cell digest comparison, clang-tidy job.
- `examples/` (R² RRT-Connect, SE(2) D-PRM*, digest-pinning regression pattern,
  Python) behind `DETPLAN_BUILD_EXAMPLES`; docs Usage page generated from them.
- Differential validity vs OMPL (3 fixed scenes) behind `DETPLAN_DIFFERENTIAL`,
  run in CI; `examples/visualize.py` renders the README figure.
- `World` (`<detplan/world.hpp>`): native boxes and spheres in Rⁿ for a point
  robot, exact segment motion checks, content hash. `solve(planner, …, world,
  params)` sets `env_hash` from it. New golden 3D World scene, included in the CI
  cross-toolchain comparison.
- `shortcut()` (`<detplan/shortcut.hpp>`): deterministic greedy path shortcutting.
- `CallTrace` and `first_divergence()` (`<detplan/trace.hpp>`): record
  validity-callback calls and find where two runs diverged.
- Python: `World`, `shortcut`, `CallTrace`, `TraceEntry`, `first_divergence`.
- `examples/plan_arm_mujoco.py`: 7-joint arm planning with MuJoCo as the
  collision checker, run in CI. It times the path with `Trajectory` and can
  render it to a GIF.
- `Trajectory` (`<detplan/trajectory.hpp>`): rest-to-rest timing of an Rⁿ path
  under per-joint velocity and acceleration limits.
- `ReedsSheppSpace` (`<detplan/reeds_shepp_space.hpp>`): car-like robots that
  drive forwards and backwards. Formulas follow OMPL's `ReedsSheppStateSpace`
  (BSD-3-Clause, notice kept in the source); distance matches OMPL on 30 000
  pose pairs in the differential test. New golden Reeds-Shepp scene.
- `StateSpace::motion_polyline()`, `World::is_motion_valid(space, a, b)` and
  `shortcut(result, space, world, params)`: `World` checks curved motions.
  `solve(…, world, …)` uses them; straight-line spaces are checked as before.
- Python: `Trajectory`, `ReedsSheppSpace`, `StateSpace.distance` /
  `interpolate` / `motion_polyline`, the `World` overloads above.
- `examples/plan_car.py`: Reeds-Shepp parallel parking with a 3-disc car
  footprint, run in CI.

### Fixed
- `RRTConnect`'s connect phase steps from the node it just added instead of
  re-querying the nearest node, which could loop forever when the
  nearest-neighbour metric is only a heuristic for the space's distance
  (Reeds-Shepp). Golden digests are unchanged.
- `DPRMStar::solve` rejects dimension-mismatched start/goal (was UB-adjacent).
- `collision_checks` stat counts each predicate call.
- k-d tree searches are iterative — no stack overflow on degenerate insert order.

## [0.1.0] — 2026-06-28

Initial release: deterministic RRT-Connect and D-PRM* over `RealVectorSpace`
and `SE2Space`, portable PRNG/Halton sampling, FNV-1a provenance digests,
determinism test suite (headline, golden master, metamorphic), CI with
sanitizers and coverage gate.
