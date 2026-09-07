# Determinism

## Tiers

| Tier | Guarantee | Status |
|------|-----------|--------|
| **T0** | Same binary, same machine | Implicit |
| **T1** | Across restarts, ASLR, process state | **Hard contract** |
| **T2** | Across compilers / OS / CPU | Best-effort, documented |

T1 is the headline promise, verified by `test_headline_property` (50 in-process
repeats), `test_cross_restart` (separate processes), and `test_golden_master`
(digests frozen as checked-in constants). T2 is tracked informationally by the
CI job that diffs golden digests across matrix cells.

## Deterministic, but is it good?

Determinism alone could hide a bad planner. The differential suite
(`DETPLAN_DIFFERENTIAL=ON`, run in CI against `libompl-dev`) plans 3 fixed
scenes, independently re-checks every detplan segment for collisions, and
bounds cost against OMPL RRT-Connect's simplified median — D-PRM* lands within
~1% of it in practice.

## The non-determinism inventory

Each item is both a hazard and a test target.

1. **PRNG portability.** `std::mt19937_64`'s raw output is standard-mandated;
   `std::uniform_real_distribution` is not. detplan implements distributions
   in-library: `[0,1)` via the top-53-bit mapping, integers via rejection
   sampling. No `<random>` distribution is ever called (CI grep gate).
2. **Seed/digest quantisation.** Positions and angles are quantised to public
   quanta (`position_quantum`, `angle_quantum`) before hashing, so float-path
   differences below the quantum cannot change a digest.
3. **Container iteration order.** Hash-ordered containers are banned in
   algorithmic paths (CI grep gate). Ordered containers or index-sorted views only.
4. **NN tie-breaking.** The k-d tree orders candidates by `(distance,
   node_index)`; structure is a pure function of insertion order.
5. **FP reduction order.** Fixed ascending-index accumulation; the library is
   compiled with `-ffp-contract=off -fno-fast-math` (PRIVATE flags — consumers
   cannot break them).
6. **Transcendental functions.** The true T2 blocker: libm `sin/cos/pow/tgamma`
   are not bit-identical across platforms. SE(2) wrapping uses `std::fmod` only
   (IEEE-exact). Remaining T2 exposure: `pow`/`tgamma` in the D-PRM* connection
   radius. T1 is unaffected.
7. **Threading.** `solve()` is single-threaded by contract (CI grep gate bans
   `std::thread`, `std::async`, `<execution>` in `src/`).
