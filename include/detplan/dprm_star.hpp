#pragma once

#include <detplan/planner.hpp>

/*
 * Deterministic PRM* (D-PRM*).
 *
 * Milestones are drawn from a Halton low-discrepancy sequence seeded from
 * params.seed (index-driven, no engine state beyond the counter). The
 * connection radius is the Karaman-Frazzoli PRM* rule in its deterministic-
 * sampling form
 *
 *     r_n = factor * 2 * ((1 + 1/d) * mu(X) / zeta_d)^(1/d) * n^(-1/d)
 *
 * where the i.i.d. log(n) factor is dropped because the sequence is low-
 * dispersion rather than i.i.d. (Janson et al., IJRR 2018). Deriving the
 * coefficient from the space measure mu(X) and unit-ball volume zeta_d is what
 * makes shortest-path-over-the-roadmap asymptotically optimal (the "*"), with
 * params.connection_gamma a dimensionless safety factor (> 1). The roadmap is an
 * index-addressed adjacency list with neighbour lists sorted by target index,
 * and the shortest-path query is a Dijkstra whose priority queue is keyed on
 * the total order (cost, node_index). No floating-point comparison ever
 * decides node identity, so the produced path is bit-for-bit reproducible.
 *
 * Precondition: is_motion_valid is assumed symmetric --
 * is_motion_valid(a, b) == is_motion_valid(b, a) -- so each undirected edge is
 * checked once. This holds for geometric (holonomic) edge checkers; a directed
 * checker would need both calls.
 */

namespace detplan {

class DPRMStar : public Planner {
public:
  PlanResult solve(
      const State&            start,
      const State&            goal,
      const StateSpace&       space,
      const ValidityFn&       is_valid,
      const MotionValidityFn& is_motion_valid,
      const PlannerParams&    params) override;
};

} // namespace detplan
