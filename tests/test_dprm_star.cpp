#include <detplan/planner.hpp>

#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

// Same scene as the RRT-Connect headline test: a square obstacle centred in a
// 10x10 arena, so the two planners are directly comparable.
bool free_of_obstacle(const State& s) {
  const double x      = s.values[0];
  const double y      = s.values[1];
  const bool   in_box = (x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
  return !in_box;
}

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
  params.max_samples = 1500;
  // connection_gamma left at its 2.0 default: the PRM* radius is derived from
  // the space measure, so no hand-tuning is needed to connect the roadmap.

  DPRMStar planner;
  return planner.solve(start, goal, space, free_of_obstacle, motion_free, params);
}

}  // namespace

TEST(DPRMStar, SolveActuallySucceeds) {
  const PlanResult r = run_once();
  ASSERT_EQ(r.status, Status::kSolved);
  ASSERT_GE(r.path.size(), 2u);
  EXPECT_GT(r.cost, 0.0);
}

TEST(DPRMStar, IdenticalDigestsAcrossRepeats) {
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

// No path exists when the radius is too small to bridge any milestones.
TEST(DPRMStar, UnreachableGoalTimesOut) {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  State           start;
  start.values = {1.0, 1.0};
  State goal;
  goal.values = {9.0, 9.0};

  PlannerParams params;
  params.seed             = 7;
  params.max_samples      = 50;
  params.connection_gamma = 1e-6;  // r_n ~ 0 -> isolated nodes

  DPRMStar         planner;
  const PlanResult r =
      planner.solve(start, goal, space, free_of_obstacle, motion_free, params);
  EXPECT_EQ(r.status, Status::kTimeout);
  EXPECT_TRUE(r.path.empty());
}
