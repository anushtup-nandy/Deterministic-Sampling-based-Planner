// Minimal detplan usage: RRT-Connect in R^2 around a box obstacle.
// Run it twice -- the digests (and every waypoint) are identical.
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>

#include <cstdio>

using namespace detplan;

int main() {
  // 10x10 arena, 2x2 obstacle in the centre.
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});

  ValidityFn is_valid = [](const State& s) {
    return !(s[0] >= 4.0 && s[0] <= 6.0 && s[1] >= 4.0 && s[1] <= 6.0);
  };
  // Edge checker: sample the segment. Must itself be deterministic.
  MotionValidityFn motion_valid = [&](const State& a, const State& b) {
    for (int i = 0; i <= 32; ++i) {
      State m;
      m.values = {a[0] + (b[0] - a[0]) * i / 32.0, a[1] + (b[1] - a[1]) * i / 32.0};
      if (!is_valid(m)) return false;
    }
    return true;
  };

  PlannerParams params;
  params.seed        = 42;
  params.max_samples = 5000;

  State start{{1.0, 1.0}};
  State goal{{9.0, 9.0}};

  RRTConnect       planner;
  const PlanResult r = planner.solve(start, goal, space, is_valid, motion_valid, params);

  if (r.status != Status::kSolved) {
    std::printf("no path found\n");
    return 1;
  }
  std::printf("solved: %zu waypoints, cost %.4f, %.2f ms\n", r.path.size(), r.cost,
              r.stats.solve_time_ms);
  std::printf("input_digest    = 0x%016llx\n",
              static_cast<unsigned long long>(r.input_digest));
  std::printf("solution_digest = 0x%016llx\n",
              static_cast<unsigned long long>(r.solution_digest));
  for (std::size_t i = 0; i < r.path.size(); i += r.path.size() / 8 + 1) {
    std::printf("  wp[%3zu] = (%.3f, %.3f)\n", i, r.path[i][0], r.path[i][1]);
  }
  return 0;
}
