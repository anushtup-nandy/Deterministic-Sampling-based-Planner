// D-PRM* on SE(2) = R^2 x SO(2): plan (x, y, theta) with a weighted angular
// metric. Halton sampling makes the roadmap deterministic AND asymptotically
// optimal (radius ~ n^(-1/d), Janson et al. IJRR 2018).
#include <detplan/dprm_star.hpp>
#include <detplan/se2_space.hpp>

#include <cmath>
#include <cstdio>

using namespace detplan;

int main() {
  constexpr double kPi = 3.14159265358979323846;

  // theta is periodic; angular_weight trades radians against metres in the
  // metric d = sqrt(dx^2 + dy^2 + w * dtheta^2) -- and the NN structure uses
  // the same weighted metric.
  SE2Space space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}}, /*angular_weight=*/0.5);

  // A corridor: only |y - 5| < 1.5 is free between x = 3 and x = 7.
  ValidityFn is_valid = [](const State& s) {
    if (s[0] > 3.0 && s[0] < 7.0) return std::fabs(s[1] - 5.0) < 1.5;
    return true;
  };
  MotionValidityFn motion_valid = [&](const State& a, const State& b) {
    for (int i = 0; i <= 16; ++i) {
      const double t = i / 16.0;
      State        m;
      m.values = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, 0.0};
      if (!is_valid(m)) return false;
    }
    return true;
  };

  PlannerParams params;
  params.seed        = 7;
  params.max_samples = 2000;
  params.env_hash    = 0xC0FFEE;  // your scene's identity, folded into input_digest

  State start{{1.0, 1.0, 0.0}};
  State goal{{9.0, 9.0, 1.5}};

  DPRMStar         planner;
  const PlanResult r = planner.solve(start, goal, space, is_valid, motion_valid, params);

  if (r.status != Status::kSolved) {
    std::printf("no path found\n");
    return 1;
  }
  std::printf("solved: %zu waypoints, cost %.4f (roadmap: %zu nodes)\n", r.path.size(),
              r.cost, r.stats.nodes_in_tree);
  std::printf("solution_digest = 0x%016llx\n",
              static_cast<unsigned long long>(r.solution_digest));
  for (const State& wp : r.path) {
    std::printf("  (%.3f, %.3f, theta=%.3f)\n", wp[0], wp[1], wp[2]);
  }
  return 0;
}
