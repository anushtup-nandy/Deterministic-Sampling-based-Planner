#pragma once

#include <detplan/planner.hpp>

/*
 * Deterministic bidirectional RRT-Connect.
 *
 * Every stochastic decision (sample, goal-bias coin, extension) draws from a
 * single deterministic PRNG stream seeded from params.seed. Tree nodes are
 * stored in an index-addressed vector (parent links are indices, never
 * pointers), and nearest-neighbour ties are broken by node_index via KdTree.
 */

namespace detplan {

class RRTConnect : public Planner {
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
