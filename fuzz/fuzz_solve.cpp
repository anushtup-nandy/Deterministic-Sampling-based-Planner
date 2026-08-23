// libFuzzer harness over the solve() input surface. Invariants checked:
// never crashes, a solved path starts/ends exactly at start/goal with every
// waypoint valid, and two runs of the same input produce identical digests.
#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>

#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace {

using namespace detplan;

double unit(const std::uint8_t* p) {  // 8 bytes -> [0, 1)
  std::uint64_t u;
  std::memcpy(&u, p, 8);
  return static_cast<double>(u >> 11) * 0x1.0p-53;
}

bool free_box(const State& s) {
  const double x = s.values[0];
  const double y = s.values[1];
  return !(x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
}

bool motion_box(const State& a, const State& b) {
  for (int i = 0; i <= 16; ++i) {
    const double t = static_cast<double>(i) / 16;
    State        mid;
    mid.values = {a.values[0] + (b.values[0] - a.values[0]) * t,
                  a.values[1] + (b.values[1] - a.values[1]) * t};
    if (!free_box(mid)) return false;
  }
  return true;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  if (size < 41) return 0;

  State start, goal;
  start.values = {unit(data) * 10.0, unit(data + 8) * 10.0};
  goal.values  = {unit(data + 16) * 10.0, unit(data + 24) * 10.0};

  PlannerParams params;
  std::memcpy(&params.seed, data + 32, 8);
  params.max_samples = 64 + (data[40] & 0x3F);  // small budget: throughput

  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  RRTConnect      rrt;
  DPRMStar        prm;
  Planner&        planner =
      (data[40] & 0x40) ? static_cast<Planner&>(prm) : static_cast<Planner&>(rrt);

  const PlanResult a = planner.solve(start, goal, space, free_box, motion_box, params);
  const PlanResult b = planner.solve(start, goal, space, free_box, motion_box, params);

  if (a.input_digest != b.input_digest || a.solution_digest != b.solution_digest ||
      a.status != b.status) {
    std::abort();  // determinism violated
  }
  if (a.status == Status::kSolved) {
    if (a.path.size() < 2) std::abort();
    if (a.path.front().values != start.values) std::abort();
    if (a.path.back().values != goal.values) std::abort();
    for (const State& s : a.path) {
      if (!free_box(s)) std::abort();  // invalid waypoint
    }
  } else if (a.status == Status::kInvalid && !a.path.empty()) {
    std::abort();
  }
  return 0;
}
