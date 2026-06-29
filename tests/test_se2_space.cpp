#include <detplan/planner.hpp>

#include <detplan/dprm_star.hpp>
#include <detplan/se2_space.hpp>

#include <cmath>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

constexpr double kPi = 3.14159265358979323846;

State make(double x, double y, double th) {
  State s;
  s.values = {x, y, th};
  return s;
}

// Full SE(2) bounds: a 10x10 arena, theta over the canonical [-pi, pi].
SE2Space full_space() {
  return SE2Space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}});
}

}  // namespace

TEST(SE2Space, Identity) {
  EXPECT_EQ(full_space().dim(), 3u);
  EXPECT_EQ(full_space().id(), 0x0002u);
  EXPECT_EQ(full_space().angle_start_index(), 2u);
}

TEST(SE2Space, DistanceIsSymmetricAndZeroOnSelf) {
  const SE2Space s = full_space();
  const State    a = make(1.0, 2.0, 0.5);
  const State    b = make(4.0, 6.0, -2.0);
  EXPECT_DOUBLE_EQ(s.distance(a, b), s.distance(b, a));
  EXPECT_DOUBLE_EQ(s.distance(a, a), 0.0);
}

// The angular term is the geodesic (shortest wrapped) difference, not the raw
// linear gap: theta = +3.0 and theta = -3.0 are 2*pi - 6.0 apart, not 6.0.
TEST(SE2Space, AngularDistanceTakesShortPathAcrossSeam) {
  const SE2Space s        = full_space();
  const State    a        = make(0.0, 0.0, 3.0);
  const State    b        = make(0.0, 0.0, -3.0);
  const double   expected = 2.0 * kPi - 6.0;  // ~0.2832
  EXPECT_NEAR(s.distance(a, b), expected, 1e-12);
}

// Left-invariance: rotating both positions about the origin by phi and adding
// phi to both orientations leaves the SE(2) distance unchanged. This is the
// property the rotation metamorphic test relies on.
TEST(SE2Space, DistanceInvariantUnderGlobalRigidTransform) {
  const SE2Space s = full_space();
  const State    a = make(1.0, 2.0, 0.3);
  const State    b = make(4.0, 5.0, -1.1);

  const double phi = 0.7;
  const double c = std::cos(phi), sn = std::sin(phi);
  const auto   rot = [&](const State& p) {
    return make(c * p.values[0] - sn * p.values[1], sn * p.values[0] + c * p.values[1],
                p.values[2] + phi);
  };

  EXPECT_NEAR(s.distance(a, b), s.distance(rot(a), rot(b)), 1e-12);
}

TEST(SE2Space, InterpolateEndpointsAndPositionMidpoint) {
  const SE2Space s = full_space();
  const State    a = make(0.0, 0.0, 0.0);
  const State    b = make(2.0, 4.0, 1.0);

  const State at0 = s.interpolate(a, b, 0.0);
  EXPECT_DOUBLE_EQ(at0.values[0], 0.0);
  EXPECT_DOUBLE_EQ(at0.values[2], 0.0);

  const State mid = s.interpolate(a, b, 0.5);
  EXPECT_DOUBLE_EQ(mid.values[0], 1.0);
  EXPECT_DOUBLE_EQ(mid.values[1], 2.0);
  EXPECT_DOUBLE_EQ(mid.values[2], 0.5);
}

// The geodesic midpoint of a pure rotation straddling the seam lands on the
// short arc and is equidistant from both endpoints.
TEST(SE2Space, InterpolateRotationFollowsGeodesicAcrossSeam) {
  const SE2Space s = full_space();
  const State    a = make(0.0, 0.0, 3.0);
  const State    b = make(0.0, 0.0, -3.0);

  const State mid = s.interpolate(a, b, 0.5);
  // Canonical interval is [-pi, pi); the seam midpoint lands on -pi.
  EXPECT_GE(mid.values[2], -kPi);
  EXPECT_LT(mid.values[2], kPi);
  EXPECT_NEAR(s.distance(a, mid), s.distance(mid, b), 1e-12);
  EXPECT_NEAR(s.distance(a, mid), 0.5 * s.distance(a, b), 1e-12);
}

TEST(SE2Space, EnforceBoundsClampsPositionAndWrapsAngle) {
  const SE2Space s = full_space();
  State          p = make(-3.0, 12.0, 3.0 * kPi);  // out of box; theta out of [-pi, pi)
  s.enforce_bounds(p);
  EXPECT_DOUBLE_EQ(p.values[0], 0.0);
  EXPECT_DOUBLE_EQ(p.values[1], 10.0);
  EXPECT_GE(p.values[2], -kPi);
  EXPECT_LT(p.values[2], kPi);
  EXPECT_NEAR(p.values[2], -kPi, 1e-9);  // 3*pi wraps to -pi (low boundary of [-pi, pi))
}

// End-to-end: planning on SE(2) is deterministic, and the digest path now
// quantises the third component as an angle (angle_start_index() == 2).
TEST(SE2Space, PlannerDigestsAreReproducible) {
  const auto run = []() {
    SE2Space      space = full_space();
    const State   start = make(1.0, 1.0, 0.0);
    const State   goal  = make(9.0, 9.0, 1.5);
    PlannerParams params;
    params.seed        = 4242;
    params.max_samples = 800;
    DPRMStar planner;
    return planner.solve(
        start, goal, space, [](const State&) { return true; },
        [](const State&, const State&) { return true; }, params);
  };

  const PlanResult first = run();
  EXPECT_EQ(first.status, Status::kSolved);
  for (int i = 0; i < 10; ++i) {
    const PlanResult r = run();
    EXPECT_EQ(r.input_digest, first.input_digest) << "input digest drift at " << i;
    EXPECT_EQ(r.solution_digest, first.solution_digest)
        << "solution digest drift at " << i;
  }
}
