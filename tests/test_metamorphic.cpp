#include <detplan/planner.hpp>

#include <detplan/dprm_star.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/se2_space.hpp>

#include <cmath>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Translation equivariance (planner level, R^2).
//
//   T_v( solve(start, goal, env) ) == solve( T_v(start), T_v(goal), T_v(env) )
//
// Both planners sample by the affine map low + (high-low)*u, so translating the
// whole problem by v translates every sample by v (exact up to ULPs). The free
// region is the same scene shifted by v, so the roadmap/tree, the search, and
// the path are the translated originals. Asserted on waypoints within a
// tolerance far below the 1e-3 quantum but far above ULP noise. Positions are
// kept off any obstacle boundary so no collision check can flip under ULPs.
// ---------------------------------------------------------------------------

// A 2x2 square obstacle centred in a 10x10 arena, all shifted by (ox, oy).
bool free_shifted(const State& s, double ox, double oy) {
  const double x      = s.values[0] - ox;
  const double y      = s.values[1] - oy;
  const bool   in_box = (x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
  return !in_box;
}

bool motion_shifted(const State& a, const State& b, double ox, double oy) {
  constexpr int kSteps = 32;
  for (int i = 0; i <= kSteps; ++i) {
    const double t = static_cast<double>(i) / kSteps;
    State        mid;
    mid.values = {a.values[0] + (b.values[0] - a.values[0]) * t,
                  a.values[1] + (b.values[1] - a.values[1]) * t};
    if (!free_shifted(mid, ox, oy)) return false;
  }
  return true;
}

State p2(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}

template <typename Planner>
PlanResult solve_shifted(double ox, double oy) {
  RealVectorSpace space(Bounds{{ox, oy}, {ox + 10.0, oy + 10.0}});
  const State     start = p2(ox + 1.0, oy + 1.0);
  const State     goal  = p2(ox + 9.0, oy + 9.0);

  const auto is_valid  = [ox, oy](const State& s) { return free_shifted(s, ox, oy); };
  const auto is_motion = [ox, oy](const State& a, const State& b) {
    return motion_shifted(a, b, ox, oy);
  };

  PlannerParams params;
  params.seed        = 12345;
  params.max_samples = 1500;

  Planner planner;
  return planner.solve(start, goal, space, is_valid, is_motion, params);
}

template <typename Planner>
void expect_translation_equivariant(double vx, double vy) {
  const PlanResult base  = solve_shifted<Planner>(0.0, 0.0);
  const PlanResult moved = solve_shifted<Planner>(vx, vy);

  ASSERT_EQ(base.status, Status::kSolved);
  ASSERT_EQ(moved.status, Status::kSolved);
  ASSERT_EQ(base.path.size(), moved.path.size())
      << "path topology changed under translation";

  for (std::size_t i = 0; i < base.path.size(); ++i) {
    EXPECT_NEAR(moved.path[i].values[0], base.path[i].values[0] + vx, 1e-9)
        << "x diverged at waypoint " << i;
    EXPECT_NEAR(moved.path[i].values[1], base.path[i].values[1] + vy, 1e-9)
        << "y diverged at waypoint " << i;
  }
  EXPECT_NEAR(base.cost, moved.cost, 1e-9);
}

}  // namespace

TEST(Metamorphic, DPRMStarIsTranslationEquivariant) {
  expect_translation_equivariant<DPRMStar>(2.5, -1.5);
}

TEST(Metamorphic, RRTConnectIsTranslationEquivariant) {
  expect_translation_equivariant<RRTConnect>(2.5, -1.5);
}

// ---------------------------------------------------------------------------
// Rotation equivariance (space level, SE(2)).
//
// Planner-level rotation equivariance is intentionally NOT asserted: the
// sampler maps a low-discrepancy sequence onto an axis-aligned bounds box,
// which is not SO(2)-symmetric, so rotating the problem samples a different
// region and yields a different roadmap. What the rotation metamorphic relation
// DOES require -- and what the planner builds on -- is that the SE(2) metric and
// interpolation commute with a global rigid transform. Those building blocks
// are verified here (distance invariance is also covered in test_se2_space).
// ---------------------------------------------------------------------------

namespace {

State se2(double x, double y, double th) {
  State s;
  s.values = {x, y, th};
  return s;
}

// Rotate position about the origin by phi and add phi to the orientation.
State rigid(const State& s, double phi) {
  const double c = std::cos(phi), sn = std::sin(phi);
  return se2(c * s.values[0] - sn * s.values[1], sn * s.values[0] + c * s.values[1],
             s.values[2] + phi);
}

}  // namespace

TEST(Metamorphic, SE2InterpolationCommutesWithRotation) {
  const SE2Space space(Bounds{{-10.0, -10.0, -kPi}, {10.0, 10.0, kPi}});
  const State    a   = se2(2.0, 1.0, 0.4);
  const State    b   = se2(-3.0, 4.0, -1.2);
  const double   phi = 0.6;

  for (double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
    // interp(R a, R b, t) must equal R( interp(a, b, t) ), where equality is on
    // SE(2): positions exact-to-FP, orientation up to the [-pi, pi) wrap.
    const State lhs = space.interpolate(rigid(a, phi), rigid(b, phi), t);
    const State rhs = rigid(space.interpolate(a, b, t), phi);

    EXPECT_NEAR(lhs.values[0], rhs.values[0], 1e-9) << "x at t=" << t;
    EXPECT_NEAR(lhs.values[1], rhs.values[1], 1e-9) << "y at t=" << t;
    // Compare orientations through the space metric so the wrap is handled.
    const State lo = se2(0.0, 0.0, lhs.values[2]);
    const State ro = se2(0.0, 0.0, rhs.values[2]);
    EXPECT_NEAR(space.distance(lo, ro), 0.0, 1e-9) << "theta at t=" << t;
  }
}
