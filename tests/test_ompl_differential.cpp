// Differential validity vs OMPL (spec 5.4). Not a determinism test -- OMPL is
// not deterministic. It answers "deterministic, but is it any good?":
//   1. detplan paths are collision-free under an independent fine-grained check
//      and connect start to goal exactly;
//   2. detplan path cost is within a constant factor of OMPL RRT-Connect's
//      median simplified cost on the same scene (and never below the
//      straight-line lower bound).
// Three fixed scenes, per the spec: no comparison framework.
// Also checks ReedsSheppSpace's distance against OMPL's ReedsSheppStateSpace.
#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/reeds_shepp_space.hpp>
#include <detplan/rrt_connect.hpp>

#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/spaces/ReedsSheppStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <random>
#include <vector>

#include <gtest/gtest.h>

namespace {

using namespace detplan;
namespace ob = ompl::base;
namespace og = ompl::geometric;

using FreeFn = std::function<bool(double, double)>;

struct Scene {
  const char* name;
  FreeFn      free;
  double      sx, sy, gx, gy;
};

// The three fixed scenes.
bool center_box(double x, double y) {
  return !(x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
}
bool corridor(double x, double y) {
  if (x > 4.0 && x < 6.0) return y > 4.25 && y < 5.75;
  return true;
}
bool two_boxes(double x, double y) {
  if (x >= 2.0 && x <= 4.5 && y >= 0.0 && y <= 6.0) return false;
  if (x >= 5.5 && x <= 8.0 && y >= 4.0 && y <= 10.0) return false;
  return true;
}

const Scene kScenes[] = {
    {"center_box", center_box, 1.0, 1.0, 9.0, 9.0},
    {"corridor", corridor, 1.0, 5.0, 9.0, 5.0},
    {"two_boxes", two_boxes, 1.0, 9.0, 9.0, 1.0},
};

constexpr double kCostFactor = 1.6;  // detplan cost <= factor * OMPL median

State pt(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}

double straight_line(const Scene& sc) {
  return std::hypot(sc.gx - sc.sx, sc.gy - sc.sy);
}

// Independent validity re-check: dense sampling, finer than the planner's own.
void assert_path_valid(const Scene& sc, const std::vector<State>& path) {
  ASSERT_GE(path.size(), 2u);
  EXPECT_EQ(path.front().values, (std::vector<double>{sc.sx, sc.sy}));
  EXPECT_EQ(path.back().values, (std::vector<double>{sc.gx, sc.gy}));
  for (std::size_t i = 1; i < path.size(); ++i) {
    for (int k = 0; k <= 128; ++k) {
      const double t = k / 128.0;
      const double x = path[i - 1][0] + (path[i][0] - path[i - 1][0]) * t;
      const double y = path[i - 1][1] + (path[i][1] - path[i - 1][1]) * t;
      ASSERT_TRUE(sc.free(x, y))
          << sc.name << ": segment " << i << " collides at (" << x << ", " << y << ")";
    }
  }
}

PlanResult solve_detplan(Planner& planner, const Scene& sc, std::size_t max_samples) {
  RealVectorSpace  space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  ValidityFn       valid  = [&sc](const State& s) { return sc.free(s[0], s[1]); };
  MotionValidityFn motion = [&](const State& a, const State& b) {
    for (int i = 0; i <= 32; ++i) {
      const double t = i / 32.0;
      if (!sc.free(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)) return false;
    }
    return true;
  };
  PlannerParams params;
  params.seed        = 42;
  params.max_samples = max_samples;
  return planner.solve(pt(sc.sx, sc.sy), pt(sc.gx, sc.gy), space, valid, motion, params);
}

// Median simplified RRT-Connect cost over several OMPL runs.
double ompl_median_cost(const Scene& sc, int runs) {
  ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
  std::vector<double> costs;
  for (int r = 0; r < runs; ++r) {
    ompl::RNG::setSeed(1000u + static_cast<unsigned>(r));
    auto                 space = std::make_shared<ob::RealVectorStateSpace>(2);
    ob::RealVectorBounds b(2);
    b.setLow(0.0);
    b.setHigh(10.0);
    space->setBounds(b);

    og::SimpleSetup ss(space);
    ss.setStateValidityChecker([&sc](const ob::State* s) {
      const auto* rv = s->as<ob::RealVectorStateSpace::StateType>();
      return sc.free(rv->values[0], rv->values[1]);
    });
    ss.getSpaceInformation()->setStateValidityCheckingResolution(0.005);

    ob::ScopedState<> start(space), goal(space);
    start[0] = sc.sx;
    start[1] = sc.sy;
    goal[0]  = sc.gx;
    goal[1]  = sc.gy;
    ss.setStartAndGoalStates(start, goal);
    ss.setPlanner(std::make_shared<og::RRTConnect>(ss.getSpaceInformation()));

    if (ss.solve(2.0)) {
      ss.simplifySolution();
      costs.push_back(ss.getSolutionPath().length());
    }
  }
  EXPECT_GE(costs.size(), static_cast<std::size_t>(runs / 2)) << sc.name;
  std::sort(costs.begin(), costs.end());
  return costs.empty() ? 0.0 : costs[costs.size() / 2];
}

class Differential : public ::testing::TestWithParam<Scene> {};

TEST_P(Differential, ValidityAndCostParity) {
  const Scene& sc = GetParam();

  RRTConnect       rrt;
  DPRMStar         prm;
  const PlanResult r_rrt = solve_detplan(rrt, sc, 20000);
  const PlanResult r_prm = solve_detplan(prm, sc, 3000);
  ASSERT_EQ(r_rrt.status, Status::kSolved) << sc.name;
  ASSERT_EQ(r_prm.status, Status::kSolved) << sc.name;

  assert_path_valid(sc, r_rrt.path);
  assert_path_valid(sc, r_prm.path);

  const double ref = ompl_median_cost(sc, 10);
  ASSERT_GT(ref, 0.0) << sc.name << ": OMPL failed to solve";

  const double lo = straight_line(sc);
  EXPECT_GE(r_rrt.cost, lo) << sc.name;
  EXPECT_GE(r_prm.cost, lo) << sc.name;
  EXPECT_LE(r_rrt.cost, kCostFactor * ref)
      << sc.name << ": RRT cost " << r_rrt.cost << " vs OMPL median " << ref;
  EXPECT_LE(r_prm.cost, kCostFactor * ref)
      << sc.name << ": D-PRM* cost " << r_prm.cost << " vs OMPL median " << ref;

  std::printf("[%s] straight=%.3f ompl_median=%.3f rrt=%.3f dprm=%.3f\n", sc.name, lo,
              ref, r_rrt.cost, r_prm.cost);
}

INSTANTIATE_TEST_SUITE_P(Scenes, Differential, ::testing::ValuesIn(kScenes),
                         [](const auto& info) { return info.param.name; });

// Same shortest length as OMPL on random pose pairs. Only lengths are compared:
// where two different paths tie for shortest, rounding may pick either one.
TEST(ReedsSheppParity, DistanceMatchesOmpl) {
  constexpr double kPi = 3.14159265358979323846;
  std::mt19937_64  engine(11);
  const auto       u = [&engine](double lo, double hi) {
    return lo + (hi - lo) * static_cast<double>(engine() >> 11) * 0x1.0p-53;
  };
  for (const double r : {0.5, 1.0, 2.0}) {
    const ReedsSheppSpace ours(Bounds{{-10.0, -10.0, -kPi}, {10.0, 10.0, kPi}}, r);
    const auto            ompl = std::make_shared<ob::ReedsSheppStateSpace>(r);
    ob::ScopedState<ob::SE2StateSpace> a(ompl);
    ob::ScopedState<ob::SE2StateSpace> b(ompl);
    for (int k = 0; k < 10000; ++k) {
      const State  from{{u(-5.0, 5.0), u(-5.0, 5.0), u(-kPi, kPi)}};
      const double reach = k % 4 == 0 ? 0.5 * r : 5.0;  // short hops: cusps are common
      const State  to{
          {from[0] + u(-reach, reach), from[1] + u(-reach, reach), u(-kPi, kPi)}};
      a->setXY(from[0], from[1]);
      a->setYaw(from[2]);
      b->setXY(to[0], to[1]);
      b->setYaw(to[2]);
      const double expected = ompl->distance(a.get(), b.get());
      ASSERT_NEAR(ours.distance(from, to), expected, 1e-9 * std::max(1.0, expected))
          << "r=" << r << " pair " << k;
    }
  }
}

}  // namespace
