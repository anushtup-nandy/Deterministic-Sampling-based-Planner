#include <detplan/planner.hpp>

#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>

#include "nn/kd_tree.hpp"

#include <gtest/gtest.h>

namespace {

using namespace detplan;

State p2(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}

const auto kAllFree       = [](const State&) { return true; };
const auto kAllMotionFree = [](const State&, const State&) { return true; };

RealVectorSpace square() {
  return RealVectorSpace(Bounds{{0.0, 0.0}, {10.0, 10.0}});
}

PlannerParams default_params() {
  PlannerParams p;
  p.seed        = 1;
  p.max_samples = 100;
  return p;
}

}  // namespace

// --- Invalid-input early returns (Status::kInvalid) --------------------------

TEST(EdgeCases, DPRMStarZeroDimensionIsInvalid) {
  RealVectorSpace  empty(Bounds{{}, {}});  // dim() == 0
  DPRMStar         planner;
  const PlanResult r =
      planner.solve(State{}, State{}, empty, kAllFree, kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
  EXPECT_TRUE(r.path.empty());
}

TEST(EdgeCases, DPRMStarRejectsInvalidEndpoint) {
  const auto       start_blocked = [](const State& s) { return !(s.values[0] == 1.0); };
  DPRMStar         planner;
  const PlanResult r = planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), start_blocked,
                                     kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
}

TEST(EdgeCases, RRTConnectZeroDimensionIsInvalid) {
  RealVectorSpace  empty(Bounds{{}, {}});  // dim() == 0
  RRTConnect       planner;
  const PlanResult r =
      planner.solve(State{}, State{}, empty, kAllFree, kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
  EXPECT_TRUE(r.path.empty());
}

TEST(EdgeCases, RRTConnectRejectsDimensionMismatch) {
  // A 3-vector start in a 2-D space must be rejected before any OOB indexing.
  State start3;
  start3.values = {1.0, 1.0, 1.0};
  RRTConnect       planner;
  const PlanResult r = planner.solve(start3, p2(9.0, 9.0), square(), kAllFree,
                                     kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
}

TEST(EdgeCases, RRTConnectRejectsNonPositiveStepSize) {
  PlannerParams params = default_params();
  params.step_size     = 0.0;
  RRTConnect       planner;
  const PlanResult r = planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), kAllFree,
                                     kAllMotionFree, params);
  EXPECT_EQ(r.status, Status::kInvalid);
}

TEST(EdgeCases, RRTConnectRejectsInvalidEndpoint) {
  const auto       all_blocked = [](const State&) { return false; };
  RRTConnect       planner;
  const PlanResult r = planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), all_blocked,
                                     kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
}

// Even an invalid result carries a reproducible input_digest.
TEST(EdgeCases, InvalidResultStillDigestsInput) {
  PlannerParams params = default_params();
  params.step_size     = -1.0;
  RRTConnect       planner;
  const PlanResult a = planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), kAllFree,
                                     kAllMotionFree, params);
  const PlanResult b = planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), kAllFree,
                                     kAllMotionFree, params);
  EXPECT_EQ(a.status, Status::kInvalid);
  EXPECT_EQ(a.input_digest, b.input_digest);
  EXPECT_NE(a.input_digest, 0u);
}

// --- StateSpace corners ------------------------------------------------------

TEST(EdgeCases, RealVectorEnforceBoundsClamps) {
  const RealVectorSpace space = square();
  State                 s     = p2(-5.0, 15.0);
  space.enforce_bounds(s);
  EXPECT_DOUBLE_EQ(s.values[0], 0.0);
  EXPECT_DOUBLE_EQ(s.values[1], 10.0);
}

// --- KdTree corners ----------------------------------------------------------

TEST(EdgeCases, KdTreeNearestOnEmptyReturnsFalse) {
  nn::KdTree            tree(2);
  nn::KdTree::Neighbour out{};
  EXPECT_FALSE(tree.nearest(p2(0.0, 0.0), out));
  EXPECT_TRUE(tree.empty());
  EXPECT_EQ(tree.size(), 0u);
}

TEST(EdgeCases, DPRMStarRejectsDimensionMismatch) {
  State start3;
  start3.values = {1.0, 1.0, 1.0};
  DPRMStar         planner;
  const PlanResult r = planner.solve(start3, p2(9.0, 9.0), square(), kAllFree,
                                     kAllMotionFree, default_params());
  EXPECT_EQ(r.status, Status::kInvalid);
  EXPECT_TRUE(r.path.empty());
}

// env_hash participates in input_digest; changing it must change the digest.
TEST(EdgeCases, EnvHashChangesInputDigest) {
  PlannerParams a = default_params();
  PlannerParams b = default_params();
  b.env_hash      = 0xDEADBEEF;
  RRTConnect       planner;
  const PlanResult ra =
      planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), kAllFree, kAllMotionFree, a);
  const PlanResult rb =
      planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), square(), kAllFree, kAllMotionFree, b);
  EXPECT_NE(ra.input_digest, rb.input_digest);
  EXPECT_EQ(ra.solution_digest, rb.solution_digest);  // same problem, same path
}
