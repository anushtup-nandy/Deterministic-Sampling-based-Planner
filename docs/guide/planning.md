# Planning basics

## The five inputs

`solve()` is a pure function of exactly these — nothing else (no globals, no
clock, no process state) can affect the result:

| Input | Type | Notes |
|---|---|---|
| start / goal | `State` | `values` sized to `space.dim()` |
| space | `RealVectorSpace` or `SE2Space` | metric, interpolation, bounds |
| validity | `ValidityFn` | your collision checker |
| motion validity | `MotionValidityFn` | edge checker (e.g. segment sampling) |
| params | `PlannerParams` | `seed`, `env_hash`, quanta, budgets |

!!! warning "Your callbacks are part of the contract"
    detplan guarantees determinism *of the planner*. If your validity checker
    reads a clock, races a thread, or iterates an unordered container, the
    combined system is no longer deterministic. Keep callbacks pure.

## Choosing a planner

| | RRT-Connect | D-PRM* |
|---|---|---|
| Sampling | portable MT19937-64 stream | Halton low-discrepancy sequence |
| Strength | fast first solution | asymptotically optimal cost |
| Typical use | feasibility, tight budgets | quality paths, repeatable roadmaps |

Both are deterministic; both fill the same `PlanResult`.

## Reading `PlanResult`

| Field | Meaning |
|---|---|
| `status` | `kSolved`, `kTimeout` (budget exhausted), `kInvalid` (bad input) |
| `path` | waypoints start → goal (empty unless solved) |
| `cost` | path length in the space's metric |
| `input_digest` | hash of `(space id, start, goal, env_hash, seed, quanta)` |
| `solution_digest` | hash of the quantised waypoint sequence — the thing you pin |
| `stats` | samples, NN queries, collision checks, nodes, wall time (non-contractual) |

`stats.solve_time_ms` is *measured* into the result but never *branched on* —
Determinism Rule #5.

## The quanta

`position_quantum` (default `1e-3`) and `angle_quantum` (default `1e-3`)
control how waypoints are snapped to an integer grid before hashing. Two
callers that compute the "same" query through different float paths still
produce the same digests as long as they agree within the quantum. Both are
public parameters and part of `input_digest`.
