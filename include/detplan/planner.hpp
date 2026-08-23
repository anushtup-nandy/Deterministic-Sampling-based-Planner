#pragma once

#include "validity.hpp"
#include <cstddef>
#include <detplan/state.hpp>
#include <detplan/state_space.hpp>
#include <cstdint>
#include <vector>

namespace detplan {

enum class Status : std::uint8_t { kSolved, kApproximate, kTimeout, kInvalid };

struct PlannerParams {
  std::uint64_t seed             = 42;
  std::uint64_t env_hash         = 0;     // caller-supplied environment identity
  double        position_quantum = 1e-3;  // meters
  double        angle_quantum    = 1e-3;  // radians
  std::size_t   max_samples      = 10000;
  double        goal_bias        = 0.05;
  double        step_size        = 0.1;
  double connection_gamma = 2.0;  // D-PRM* radius safety factor (>1 keeps optimality)
};

struct PlannerStats {
  std::size_t samples_drawn    = 0;
  std::size_t nn_queries       = 0;
  std::size_t collision_checks = 0;
  std::size_t nodes_in_tree    = 0;
  double      solve_time_ms    = 0.0;
};

struct PlanResult {
  Status             status = Status::kInvalid;
  std::vector<State> path;
  double             cost            = 0.0;
  std::uint64_t      input_digest    = 0;
  std::uint64_t      solution_digest = 0;
  PlannerStats       stats;
};

class Planner {
 public:
  virtual ~Planner() = default;

  virtual PlanResult solve(const State& start, const State& goal, const StateSpace& space,
                           const ValidityFn&       is_valid,
                           const MotionValidityFn& is_motion_valid,
                           const PlannerParams&    params) = 0;
};
}  // namespace detplan
