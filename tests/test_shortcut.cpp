#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/shortcut.hpp>
#include <detplan/world.hpp>

#include "hash/digest.hpp"

#include <gtest/gtest.h>

namespace {

using namespace detplan;

// Straight segments never lengthen a path; allow FP rounding on collinear runs.
constexpr double kCostSlack = 1e-9;

const RealVectorSpace kSpace(Bounds{{0.0, 0.0}, {10.0, 10.0}});
const State           kStart{{1.0, 1.0}};
const State           kGoal{{9.0, 9.0}};

World box_world() {
  World w(2);
  w.add_box({4.0, 4.0}, {6.0, 6.0});
  return w;
}

MotionValidityFn motion(const World& w) {
  return [&w](const State& a, const State& b) { return w.is_motion_valid(a, b); };
}

std::vector<std::vector<double>> values(const std::vector<State>& path) {
  std::vector<std::vector<double>> out;
  for (const State& s : path) out.push_back(s.values);
  return out;
}

PlanResult plan(Planner& planner, const World& w, std::uint64_t seed,
                std::size_t max_samples) {
  PlannerParams params;
  params.seed        = seed;
  params.max_samples = max_samples;
  return solve(planner, kStart, kGoal, kSpace, w, params);
}

void expect_valid_shortcut(const PlanResult& raw, const PlanResult& sc, const World& w) {
  ASSERT_EQ(sc.status, Status::kSolved);
  EXPECT_EQ(sc.path.front().values, kStart.values);
  EXPECT_EQ(sc.path.back().values, kGoal.values);
  EXPECT_LE(sc.path.size(), raw.path.size());
  EXPECT_LE(sc.cost, raw.cost + kCostSlack);
  for (std::size_t i = 1; i < sc.path.size(); ++i) {
    EXPECT_TRUE(w.is_motion_valid(sc.path[i - 1], sc.path[i])) << "segment " << i;
  }
}

}  // namespace

TEST(Shortcut, EmptyWorldCollapsesToStraightLine) {
  const World      w(2);
  RRTConnect       rrt;
  const PlanResult raw = plan(rrt, w, 42, 5000);
  ASSERT_EQ(raw.status, Status::kSolved);
  ASSERT_GT(raw.path.size(), 2U);

  const PlanResult sc = shortcut(raw, kSpace, motion(w), PlannerParams{});
  ASSERT_EQ(sc.path.size(), 2U);
  EXPECT_EQ(values(sc.path), values({kStart, kGoal}));
  EXPECT_EQ(sc.cost, kSpace.distance(kStart, kGoal));
}

TEST(Shortcut, ObstacleSceneShorterAndValid) {
  const World      w = box_world();
  RRTConnect       rrt;
  const PlanResult raw = plan(rrt, w, 42, 5000);
  const PlanResult sc  = shortcut(raw, kSpace, motion(w), PlannerParams{});

  expect_valid_shortcut(raw, sc, w);
  EXPECT_LT(sc.path.size(), raw.path.size());
  EXPECT_EQ(sc.input_digest, raw.input_digest);
  EXPECT_EQ(sc.solution_digest, hash::compute_solution_digest(sc.path, 1e-3, 1e-3, 2));
  EXPECT_GT(sc.stats.collision_checks, raw.stats.collision_checks);
}

TEST(Shortcut, Deterministic) {
  const World      w = box_world();
  RRTConnect       rrt;
  const PlanResult raw = plan(rrt, w, 42, 5000);
  EXPECT_EQ(shortcut(raw, kSpace, motion(w), PlannerParams{}).solution_digest,
            shortcut(raw, kSpace, motion(w), PlannerParams{}).solution_digest);
}

TEST(Shortcut, NonSolvedUnchanged) {
  World wall(2);
  wall.add_box({4.0, 0.0}, {6.0, 10.0});  // goal unreachable
  RRTConnect       rrt;
  const PlanResult timeout = plan(rrt, wall, 42, 200);
  ASSERT_EQ(timeout.status, Status::kTimeout);

  PlanResult two_point;
  two_point.status = Status::kSolved;
  two_point.path   = {kStart, kGoal};

  for (const PlanResult& r : {timeout, two_point}) {
    const PlanResult sc = shortcut(r, kSpace, motion(wall), PlannerParams{});
    EXPECT_EQ(sc.status, r.status);
    EXPECT_EQ(values(sc.path), values(r.path));
    EXPECT_EQ(sc.solution_digest, r.solution_digest);
    EXPECT_EQ(sc.stats.collision_checks, r.stats.collision_checks);
  }
}

TEST(Shortcut, WorksOnDPRMStar) {
  const World      w = box_world();
  DPRMStar         prm;
  const PlanResult raw = plan(prm, w, 12345, 1500);
  ASSERT_EQ(raw.status, Status::kSolved);
  expect_valid_shortcut(raw, shortcut(raw, kSpace, motion(w), PlannerParams{}), w);
}
