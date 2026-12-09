#include <detplan/trajectory.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using namespace detplan;

constexpr double kTol = 1e-12;

// A fixed 7-joint path with uneven segments and limits.
std::vector<State> arm_path() {
  std::vector<State> path;
  for (int k = 0; k < 6; ++k) {
    State s;
    for (int i = 0; i < 7; ++i) s.values.push_back(2.0 * std::sin(1.7 * k + 0.9 * i));
    path.push_back(s);
  }
  return path;
}

std::vector<double> arm_vmax() {
  return {1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6};
}
std::vector<double> arm_amax() {
  return {2.0, 2.3, 2.6, 2.9, 3.2, 3.5, 3.8};
}

TEST(Trajectory, TriangleProfile) {
  const Trajectory traj({State{{0.0}}, State{{1.0}}}, {1.0}, {1.0});
  EXPECT_DOUBLE_EQ(traj.duration(), 2.0);
  EXPECT_DOUBLE_EQ(traj.position(1.0)[0], 0.5);
  EXPECT_DOUBLE_EQ(traj.velocity(1.0)[0], 1.0);
  EXPECT_DOUBLE_EQ(traj.position(0.5)[0], 0.125);
}

TEST(Trajectory, TrapezoidProfile) {
  // 1 s up to 1 m/s, 3 s cruising, 1 s down.
  const Trajectory traj({State{{0.0}}, State{{4.0}}}, {1.0}, {1.0});
  EXPECT_DOUBLE_EQ(traj.duration(), 5.0);
  EXPECT_DOUBLE_EQ(traj.position(2.5)[0], 2.0);
  EXPECT_DOUBLE_EQ(traj.velocity(2.5)[0], 1.0);
  EXPECT_DOUBLE_EQ(traj.position(4.5)[0], 3.875);
}

TEST(Trajectory, SlowestJointSetsPace) {
  const Trajectory traj({State{{0.0, 0.0}}, State{{1.0, 4.0}}}, {1.0, 1.0}, {1.0, 1.0});
  EXPECT_DOUBLE_EQ(traj.duration(), 5.0);
  const State v = traj.velocity(2.5);
  EXPECT_DOUBLE_EQ(v[0], 0.25);
  EXPECT_DOUBLE_EQ(v[1], 1.0);
}

TEST(Trajectory, LimitsRespected) {
  const std::vector<double> vmax = arm_vmax();
  const std::vector<double> amax = arm_amax();
  const Trajectory          traj(arm_path(), vmax, amax);
  constexpr double          kDt  = 1e-3;
  State                     prev = traj.velocity(0.0);
  for (double t = kDt; t <= traj.duration(); t += kDt) {
    const State v = traj.velocity(t);
    for (std::size_t i = 0; i < vmax.size(); ++i) {
      ASSERT_LE(std::fabs(v[i]), vmax[i] * (1.0 + kTol)) << "t=" << t << " joint " << i;
      ASSERT_LE(std::fabs(v[i] - prev[i]) / kDt, amax[i] * (1.0 + 1e-9))
          << "t=" << t << " joint " << i;
    }
    prev = v;
  }
}

TEST(Trajectory, StaysOnSegments) {
  const std::vector<State> path = arm_path();
  const Trajectory         traj(path, arm_vmax(), arm_amax());
  const auto&              times = traj.waypoint_times();
  for (std::size_t k = 0; k + 1 < path.size(); ++k) {
    const State& a = path[k];
    const State& b = path[k + 1];
    for (int j = 0; j <= 100; ++j) {
      const State p    = traj.position(times[k] + (times[k + 1] - times[k]) * j / 100.0);
      double      dot  = 0.0;
      double      len2 = 0.0;
      for (std::size_t i = 0; i < a.dim(); ++i) {
        dot += (p[i] - a[i]) * (b[i] - a[i]);
        len2 += (b[i] - a[i]) * (b[i] - a[i]);
      }
      const double s = dot / len2;
      ASSERT_GE(s, -kTol);
      ASSERT_LE(s, 1.0 + kTol);
      for (std::size_t i = 0; i < a.dim(); ++i) {
        ASSERT_NEAR(p[i], a[i] + s * (b[i] - a[i]), kTol) << "segment " << k;
      }
    }
  }
}

TEST(Trajectory, RestAtWaypoints) {
  const std::vector<State> path = arm_path();
  const Trajectory         traj(path, arm_vmax(), arm_amax());
  ASSERT_EQ(traj.waypoint_times().size(), path.size());
  EXPECT_EQ(traj.waypoint_times().front(), 0.0);
  EXPECT_EQ(traj.waypoint_times().back(), traj.duration());
  for (std::size_t k = 0; k < path.size(); ++k) {
    const double t = traj.waypoint_times()[k];
    EXPECT_EQ(traj.position(t).values, path[k].values) << "waypoint " << k;
    EXPECT_EQ(traj.velocity(t).values, std::vector<double>(7, 0.0)) << "waypoint " << k;
  }
  EXPECT_EQ(traj.position(-1.0).values, path.front().values);
  EXPECT_EQ(traj.position(traj.duration() + 1.0).values, path.back().values);
}

TEST(Trajectory, DuplicateWaypointZeroDuration) {
  const Trajectory traj({State{{0.0}}, State{{0.0}}, State{{1.0}}, State{{1.0}}}, {1.0},
                        {1.0});
  EXPECT_EQ(traj.waypoint_times(), (std::vector<double>{0.0, 0.0, 2.0, 2.0}));
  for (double t = 0.0; t <= 2.0; t += 0.25) {
    EXPECT_TRUE(std::isfinite(traj.position(t)[0]));
    EXPECT_TRUE(std::isfinite(traj.velocity(t)[0]));
  }
  EXPECT_EQ(traj.position(2.0)[0], 1.0);

  const Trajectory single({State{{3.0}}}, {1.0}, {1.0});
  EXPECT_EQ(single.duration(), 0.0);
  EXPECT_EQ(single.position(1.0)[0], 3.0);
  EXPECT_EQ(single.velocity(1.0)[0], 0.0);
}

TEST(Trajectory, StillJoint) {
  // Joint 1 does not move; its limits must not slow joint 0 or produce NaN.
  const Trajectory traj({State{{0.0, 2.0}}, State{{4.0, 2.0}}}, {1.0, 1e-9}, {1.0, 1e-9});
  EXPECT_DOUBLE_EQ(traj.duration(), 5.0);
  EXPECT_EQ(traj.velocity(2.5)[1], 0.0);
  EXPECT_EQ(traj.position(2.5)[1], 2.0);
}

TEST(Trajectory, RejectsBadInput) {
  const double             nan = std::numeric_limits<double>::quiet_NaN();
  const double             inf = std::numeric_limits<double>::infinity();
  const std::vector<State> ok{State{{0.0}}, State{{1.0}}};
  EXPECT_THROW(Trajectory({}, {1.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {}, {}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {1.0}, {1.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory({State{{0.0, 0.0}}}, {1.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {0.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {1.0}, {-1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {nan}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Trajectory(ok, {1.0}, {inf}), std::invalid_argument);
  EXPECT_THROW(Trajectory({State{{0.0}}, State{{nan}}}, {1.0}, {1.0}),
               std::invalid_argument);
}

}  // namespace
