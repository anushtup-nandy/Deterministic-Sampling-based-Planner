#include <detplan/planner.hpp>

#include <detplan/rrt_connect.hpp>
#include <detplan/real_vector_space.hpp>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

// A square obstacle in the centre of a 10x10 arena.
bool free_of_obstacle(const State& s) {
  const double x      = s.values[0];
  const double y      = s.values[1];
  const bool   in_box = (x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
  return !in_box;
}

// Linear motion validity: sample the segment at a fixed resolution
bool motion_free(const State& a, const State& b) {
  constexpr int kSteps = 32;
  for (int i = 0; i <= kSteps; ++i) {
    const double t = static_cast<double>(i) / kSteps;
    State        mid;
    mid.values = {a.values[0] + (b.values[0] - a.values[0]) * t,
                  a.values[1] + (b.values[1] - a.values[1]) * t};
    if (!free_of_obstacle(mid)) return false;
  }
  return true;
}

PlanResult run_once() {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});

  State start;
  start.values = {1.0, 1.0};
  State goal;
  goal.values = {9.0, 9.0};

  PlannerParams params;
  params.seed        = 12345;
  params.step_size   = 0.5;
  params.max_samples = 5000;
  params.goal_bias   = 0.05;

  RRTConnect planner;
  return planner.solve(start, goal, space, free_of_obstacle, motion_free, params);
}

}  // namespace

TEST(HeadlineProperty, SolveActuallySucceeds) {
  const PlanResult r = run_once();
  ASSERT_EQ(r.status, Status::kSolved);
  ASSERT_GE(r.path.size(), 2u);
}

TEST(HeadlineProperty, IdenticalDigestsAcrossRepeats) {
  constexpr int    kRepeats = 50;
  const PlanResult first    = run_once();

  for (int i = 1; i < kRepeats; ++i) {
    const PlanResult r = run_once();
    EXPECT_EQ(r.input_digest, first.input_digest) << "input_digest diverged at run " << i;
    EXPECT_EQ(r.solution_digest, first.solution_digest)
        << "solution_digest diverged at run " << i;
    EXPECT_EQ(r.status, first.status) << "status diverged at run " << i;
    EXPECT_EQ(r.path.size(), first.path.size()) << "path length diverged at run " << i;
  }
}
