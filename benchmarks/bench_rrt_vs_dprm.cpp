#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>

#include <benchmark/benchmark.h>

namespace {

using namespace detplan;

// The canonical 10x10 arena with a central 2x2 obstacle (same as the tests).
bool free_box(const State& s) {
  const double x = s.values[0];
  const double y = s.values[1];
  return !(x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
}

bool motion_box(const State& a, const State& b) {
  constexpr int kSteps = 32;
  for (int i = 0; i <= kSteps; ++i) {
    const double t = static_cast<double>(i) / kSteps;
    State        mid;
    mid.values = {a.values[0] + (b.values[0] - a.values[0]) * t,
                  a.values[1] + (b.values[1] - a.values[1]) * t};
    if (!free_box(mid)) return false;
  }
  return true;
}

State pt(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}

template <typename PlannerT>
void run(benchmark::State& bench) {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  PlannerParams   params;
  params.seed        = 42;
  params.max_samples = static_cast<std::size_t>(bench.range(0));

  PlannerT planner;
  double   cost = 0.0;
  for (auto _ : bench) {
    PlanResult r =
        planner.solve(pt(1.0, 1.0), pt(9.0, 9.0), space, free_box, motion_box, params);
    benchmark::DoNotOptimize(r);
    cost = r.cost;
  }
  bench.counters["path_cost"] = cost;
}

}  // namespace

BENCHMARK(run<RRTConnect>)->Arg(1000)->Arg(5000)->Unit(benchmark::kMillisecond);
BENCHMARK(run<DPRMStar>)->Arg(500)->Arg(1500)->Unit(benchmark::kMillisecond);
