#include <detplan/reeds_shepp_space.hpp>
#include <detplan/world.hpp>

#include "prng/portable_mt19937.hpp"
#include "prng/uniform_real.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using namespace detplan;

constexpr double kPi = 3.14159265358979323846;

const Bounds kBounds{{-10.0, -10.0, -kPi}, {10.0, 10.0, kPi}};

// Fixed random pose pairs; every 4th is a short hop, where cusps are common.
std::vector<std::pair<State, State>> pairs(std::size_t n) {
  prng::PortableMT19937 engine(7);
  const auto            u = [&](double lo, double hi) {
    return prng::uniform_real_range(engine, lo, hi);
  };
  std::vector<std::pair<State, State>> out;
  for (std::size_t k = 0; k < n; ++k) {
    State        a{{u(-5.0, 5.0), u(-5.0, 5.0), u(-kPi, kPi)}};
    const double reach = k % 4 == 0 ? 0.5 : 5.0;
    State        b{{a[0] + u(-reach, reach), a[1] + u(-reach, reach), u(-kPi, kPi)}};
    out.emplace_back(std::move(a), std::move(b));
  }
  return out;
}

double wrapped(double a) {
  return std::remainder(a, 2.0 * kPi);
}

double pose_gap(const State& p, const State& q) {
  return std::max(std::hypot(p[0] - q[0], p[1] - q[1]), std::fabs(wrapped(p[2] - q[2])));
}

double point_segment(double px, double py, const State& a, const State& b) {
  const double dx = b[0] - a[0];
  const double dy = b[1] - a[1];
  const double dd = dx * dx + dy * dy;
  const double t =
      dd == 0.0 ? 0.0 : std::clamp(((px - a[0]) * dx + (py - a[1]) * dy) / dd, 0.0, 1.0);
  return std::hypot(px - a[0] - t * dx, py - a[1] - t * dy);
}

TEST(ReedsShepp, PathReachesGoal) {
  const ReedsSheppSpace space(kBounds, 1.0);
  for (const auto& [a, b] : pairs(2000)) {
    EXPECT_EQ(space.interpolate(a, b, 0.0).values, a.values);
    EXPECT_EQ(space.interpolate(a, b, 1.0).values, b.values);
    ASSERT_LT(pose_gap(space.interpolate(a, b, 1e-12), a), 1e-9);
    ASSERT_LT(pose_gap(space.interpolate(a, b, 1.0 - 1e-12), b), 1e-9);
  }
}

TEST(ReedsShepp, Symmetric) {
  const ReedsSheppSpace space(kBounds, 1.0);
  for (const auto& [a, b] : pairs(2000)) {
    ASSERT_EQ(space.distance(a, b), space.distance(b, a));
    for (const double t : {0.125, 0.25, 0.5, 0.75, 0.875}) {  // 1 - t is exact
      ASSERT_EQ(space.interpolate(b, a, 1.0 - t).values,
                space.interpolate(a, b, t).values);
    }
    std::vector<State> back = space.motion_polyline(b, a);
    std::reverse(back.begin(), back.end());
    const std::vector<State> fwd = space.motion_polyline(a, b);
    ASSERT_EQ(back.size(), fwd.size());
    for (std::size_t i = 0; i < fwd.size(); ++i) ASSERT_EQ(back[i].values, fwd[i].values);
  }
}

TEST(ReedsShepp, LowerBounds) {
  for (const double r : {0.5, 1.0, 2.0}) {
    const ReedsSheppSpace space(kBounds, r);
    for (const auto& [a, b] : pairs(2000)) {
      const double d = space.distance(a, b);
      ASSERT_GE(d * (1.0 + 1e-12), std::hypot(a[0] - b[0], a[1] - b[1]));
      ASSERT_GE(d * (1.0 + 1e-12), r * std::fabs(wrapped(b[2] - a[2])));
    }
  }
}

TEST(ReedsShepp, KnownValues) {
  const ReedsSheppSpace unit(kBounds, 1.0);
  const State           origin{{0.0, 0.0, 0.0}};
  EXPECT_NEAR(unit.distance(origin, State{{3.0, 0.0, 0.0}}), 3.0,
              1e-12);  // straight ahead
  EXPECT_NEAR(unit.distance(origin, State{{-3.0, 0.0, 0.0}}), 3.0,
              1e-12);  // straight back
  EXPECT_NEAR(unit.distance(origin, State{{1.0, 1.0, kPi / 2}}), kPi / 2,
              1e-12);  // left arc
  const ReedsSheppSpace wide(kBounds, 2.0);
  EXPECT_NEAR(wide.distance(origin, State{{2.0, -2.0, -kPi / 2}}), kPi,
              1e-12);  // right arc
  EXPECT_EQ(unit.distance(origin, origin), 0.0);
}

TEST(ReedsShepp, HeadingWrap) {
  // A 0.1 rad turn across the +-pi seam costs the same as one away from it.
  const ReedsSheppSpace space(kBounds, 1.0);
  const double          across =
      space.distance(State{{0.0, 0.0, -kPi + 0.05}}, State{{0.0, 0.0, kPi - 0.05}});
  const double inside = space.distance(State{{0.0, 0.0, 0.05}}, State{{0.0, 0.0, -0.05}});
  EXPECT_NEAR(across, inside, 1e-9);
  EXPECT_LT(across, 1.0);
}

TEST(ReedsShepp, PolylineHugsPath) {
  constexpr double      kTol = 1e-3;
  const ReedsSheppSpace space(kBounds, 1.0, kTol);
  for (const auto& [a, b] : pairs(200)) {
    std::vector<State> poly{a};
    for (State& p : space.motion_polyline(a, b)) poly.push_back(std::move(p));
    poly.push_back(b);
    for (int k = 0; k <= 1000; ++k) {
      const State q    = space.interpolate(a, b, k / 1000.0);
      double      best = std::numeric_limits<double>::infinity();
      for (std::size_t i = 1; i < poly.size(); ++i) {
        best = std::min(best, point_segment(q[0], q[1], poly[i - 1], poly[i]));
      }
      ASSERT_LE(best, kTol * (1.0 + 1e-6)) << "sample " << k;
    }
  }
}

TEST(ReedsShepp, ThinWallOnArc) {
  // The quarter turn (0,0,0) -> (1,1,pi/2) is one left arc through
  // (0.7, 0.286); the straight chord y = x crosses x = 0.7 at y = 0.7.
  World w(2);
  w.add_box({0.7, 0.0}, {0.701, 0.4});
  const ReedsSheppSpace space(kBounds, 1.0);
  const State           a{{0.0, 0.0, 0.0}};
  const State           b{{1.0, 1.0, kPi / 2}};
  EXPECT_TRUE(w.is_motion_valid(a, b));
  EXPECT_FALSE(w.is_motion_valid(space, a, b));
  EXPECT_FALSE(w.is_motion_valid(space, b, a));
}

TEST(ReedsShepp, RejectsBadInput) {
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_THROW(ReedsSheppSpace(kBounds, 0.0), std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(kBounds, inf), std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(kBounds, 1.0, 0.0), std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(kBounds, 1.0, 1.0), std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(Bounds{{0.0, 0.0}, {1.0, 1.0}}, 1.0),
               std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(Bounds{{0.0, 0.0, -kPi}, {0.0, 1.0, kPi}}, 1.0),
               std::invalid_argument);
  EXPECT_THROW(ReedsSheppSpace(Bounds{{0.0, 0.0, -kPi}, {inf, 1.0, kPi}}, 1.0),
               std::invalid_argument);
}

}  // namespace
