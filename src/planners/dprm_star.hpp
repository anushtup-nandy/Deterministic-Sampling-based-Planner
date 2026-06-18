#pragma once

#include <detplan/planner.hpp>

/*
 * Deterministic PRM* (D-PRM*).
 *
 * Milestones are drawn from a Halton low-discrepancy sequence seeded from
 * params.seed (index-driven, no engine state beyond the counter). The
 * connection radius follows the low-dispersion bound
 *
 *     r_n = gamma * n^(-1/d)
 *
 * (Janson et al., IJRR 2018) which is admissible precisely because the
 * sample sequence is low-dispersion rather than i.i.d. The roadmap is an
 * index-addressed adjacency list with neighbour lists sorted by target index,
 * and the shortest-path query is a Dijkstra whose priority queue is keyed on
 * the total order (cost, node_index). No floating-point comparison ever
 * decides node identity, so the produced path is bit-for-bit reproducible.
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
