#include <detplan/shortcut.hpp>

#include "../hash/digest.hpp"

#include <utility>
#include <vector>

namespace detplan {

PlanResult shortcut(const PlanResult& result, const StateSpace& space,
                    const MotionValidityFn& is_motion_valid,
                    const PlannerParams&    params) {
  const std::vector<State>& p = result.path;
  if (result.status != Status::kSolved || p.size() < 3) return result;

  PlanResult         out = result;
  std::vector<State> pulled{p.front()};
  // O(n^2) motion checks worst case; switch to randomized/partial
  // shortcutting if paths get long. Consecutive input waypoints are already
  // valid, so j == i + 1 needs no check and the loop always advances.
  for (std::size_t i = 0; i + 1 < p.size();) {
    std::size_t j = p.size() - 1;
    for (; j > i + 1; --j) {
      ++out.stats.collision_checks;
      if (is_motion_valid(p[i], p[j])) break;
    }
    pulled.push_back(p[j]);
    i = j;
  }

  out.cost = 0.0;
  for (std::size_t k = 1; k < pulled.size(); ++k) {
    out.cost += space.distance(pulled[k - 1], pulled[k]);
  }
  out.solution_digest = hash::compute_solution_digest(
      pulled, params.position_quantum, params.angle_quantum, space.angle_start_index());
  out.path = std::move(pulled);
  return out;
}

}  // namespace detplan
