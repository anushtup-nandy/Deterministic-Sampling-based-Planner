// The CI/regression pattern detplan exists for: pin a digest once, and any
// future change to the planner's observable output fails this check.
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>

#include <cstdio>

using namespace detplan;

// Frozen at pin time. If this program ever exits 1, the planner's output for
// this exact query changed -- which for detplan is a MAJOR version event.
constexpr std::uint64_t kPinnedSolutionDigest = 0x83378e206a7c81e2;

int main() {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});

  ValidityFn is_valid = [](const State& s) {
    return !(s[0] >= 4.0 && s[0] <= 6.0 && s[1] >= 4.0 && s[1] <= 6.0);
  };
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

  RRTConnect       planner;
  const PlanResult r = planner.solve(State{{1.0, 1.0}}, State{{9.0, 9.0}}, space,
                                     is_valid, motion_valid, params);

  if (r.solution_digest != kPinnedSolutionDigest) {
    std::printf("REGRESSION: solution_digest 0x%016llx != pinned 0x%016llx\n",
                static_cast<unsigned long long>(r.solution_digest),
                static_cast<unsigned long long>(kPinnedSolutionDigest));
    return 1;
  }
  std::printf("digest matches pin: 0x%016llx\n",
              static_cast<unsigned long long>(r.solution_digest));
  return 0;
}
