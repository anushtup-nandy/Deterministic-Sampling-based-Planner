#pragma once

#include <detplan/planner.hpp>
#include <detplan/state_space.hpp>
#include <detplan/validity.hpp>

namespace detplan {

// Greedy deterministic shortcut: from each kept waypoint, jump to the farthest
// later waypoint reachable by a valid motion. Returns `result` unchanged unless
// it is kSolved with >= 3 waypoints. Recomputes path, cost (sum of
// space.distance) and solution_digest (params' quanta); keeps input_digest; adds
// its motion checks to stats.collision_checks.
PlanResult shortcut(const PlanResult& result, const StateSpace& space,
                    const MotionValidityFn& is_motion_valid, const PlannerParams& params);

}  // namespace detplan
