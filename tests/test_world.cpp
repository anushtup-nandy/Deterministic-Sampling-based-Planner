#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/shortcut.hpp>
#include <detplan/world.hpp>

#include <stdexcept>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

State s(std::vector<double> v) {
  return State{std::move(v)};
}

World box_world() {
  World w(2);
  w.add_box({4.0, 4.0}, {6.0, 6.0});
  return w;
}

World wall_world_3d() {
  World w(3);
  w.add_box({4.0, 0.0, 0.0}, {6.0, 8.0, 10.0});  // gap at y in (8, 10]
  return w;
}

PlanResult solve_3d(const World& w, PlannerParams params) {
  RealVectorSpace space(Bounds{{0.0, 0.0, 0.0}, {10.0, 10.0, 10.0}});
  RRTConnect      planner;
  return solve(planner, s({1.0, 1.0, 1.0}), s({9.0, 1.0, 1.0}), space, w, params);
}

// Moves along a tent: a -> midpoint lifted 4 in y -> b.
class TentSpace : public RealVectorSpace {
 public:
  using RealVectorSpace::RealVectorSpace;
  std::vector<State> motion_polyline(const State& a, const State& b) const override {
    State peak = interpolate(a, b, 0.5);
    peak[1] += 4.0;
    return {peak};
  }
};

}  // namespace

TEST(World, PointInsideBoxAndSphereInvalid) {
  World w = box_world();
  w.add_sphere({8.0, 8.0}, 1.0);
  EXPECT_FALSE(w.is_valid(s({5.0, 5.0})));
  EXPECT_FALSE(w.is_valid(s({8.0, 8.5})));
  EXPECT_TRUE(w.is_valid(s({1.0, 1.0})));
  EXPECT_FALSE(w.is_valid(s({4.0, 5.0})));  // on the face: boxes are closed
}

TEST(World, ThinWallCrossingDetected) {
  World w(2);
  w.add_box({5.0, 0.0}, {5.001, 10.0});
  EXPECT_TRUE(w.is_valid(s({1.0, 5.0})));
  EXPECT_TRUE(w.is_valid(s({9.0, 5.0})));
  EXPECT_FALSE(w.is_motion_valid(s({1.0, 5.0}), s({9.0, 5.0})));
}

TEST(World, ZeroLengthMotionMatchesPointCheck) {
  const World w = box_world();
  for (const State& p : {s({5.0, 5.0}), s({1.0, 1.0})}) {
    EXPECT_EQ(w.is_motion_valid(p, p), w.is_valid(p));
  }
}

TEST(World, GrazingFaceCollides) {
  const World w = box_world();
  EXPECT_FALSE(w.is_motion_valid(s({4.0, 0.0}), s({4.0, 10.0})));
  EXPECT_TRUE(w.is_motion_valid(s({3.999, 0.0}), s({3.999, 10.0})));
}

TEST(World, SegmentMissesSphere) {
  World w(2);
  w.add_sphere({5.0, 5.0}, 1.0);
  EXPECT_TRUE(w.is_motion_valid(s({0.0, 7.0}), s({10.0, 7.0})));
  EXPECT_FALSE(w.is_motion_valid(s({0.0, 5.5}), s({10.0, 5.5})));
}

TEST(World, ExtraCoordsIgnoredShortStateInvalid) {
  const World w = box_world();
  EXPECT_TRUE(w.is_valid(s({1.0, 1.0, 3.0})));
  EXPECT_FALSE(w.is_valid(s({5.0, 5.0, 0.0})));
  EXPECT_FALSE(w.is_valid(s({1.0})));
  EXPECT_FALSE(w.is_motion_valid(s({1.0}), s({1.0, 1.0})));
}

TEST(World, ConstructionRejectsBadInput) {
  EXPECT_THROW(World(0), std::invalid_argument);
  World w(2);
  EXPECT_THROW(w.add_box({0.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(w.add_box({1.0, 0.0}, {0.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(w.add_sphere({0.0}, 1.0), std::invalid_argument);
  EXPECT_THROW(w.add_sphere({0.0, 0.0}, -1.0), std::invalid_argument);
}

TEST(World, HashIdentityAndSensitivity) {
  World a(2), b(2), nudged(2), reordered(2);
  a.add_sphere({1.0, 1.0}, 1.0);
  a.add_box({4.0, 4.0}, {6.0, 6.0});
  b.add_sphere({1.0, 1.0}, 1.0);
  b.add_box({4.0, 4.0}, {6.0, 6.0});
  nudged.add_sphere({1.0, 1.0}, 1.0 + 1e-12);
  nudged.add_box({4.0, 4.0}, {6.0, 6.0});
  reordered.add_box({4.0, 4.0}, {6.0, 6.0});
  reordered.add_sphere({1.0, 1.0}, 1.0);

  EXPECT_EQ(a.hash(), b.hash());
  EXPECT_NE(a.hash(), nudged.hash());
  EXPECT_NE(a.hash(), reordered.hash());  // insertion order is part of identity
  EXPECT_NE(World(2).hash(), World(3).hash());
}

TEST(World, SolveUsesWorldHashAndIsDeterministic) {
  const World      w = wall_world_3d();
  PlannerParams    params;
  const PlanResult r1 = solve_3d(w, params);
  const PlanResult r2 = solve_3d(w, params);

  ASSERT_EQ(r1.status, Status::kSolved);
  EXPECT_EQ(r1.input_digest, r2.input_digest);
  EXPECT_EQ(r1.solution_digest, r2.solution_digest);
  for (std::size_t i = 1; i < r1.path.size(); ++i) {
    EXPECT_TRUE(w.is_motion_valid(r1.path[i - 1], r1.path[i])) << "segment " << i;
  }

  World other = wall_world_3d();
  other.add_sphere({8.0, 9.0, 5.0}, 0.5);
  EXPECT_NE(solve_3d(other, params).input_digest, r1.input_digest);

  params.env_hash = 99;  // overridden by the world's own hash
  EXPECT_EQ(solve_3d(w, params).input_digest, r1.input_digest);
}

TEST(World, StartInObstacleIsInvalid) {
  const World      w = box_world();
  RealVectorSpace  space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  RRTConnect       planner;
  const PlanResult r = solve(planner, s({5.0, 5.0}), s({9.0, 9.0}), space, w, {});
  EXPECT_EQ(r.status, Status::kInvalid);
  EXPECT_NE(r.input_digest, 0U);
}

TEST(World, CurvedMotionUsesPolyline) {
  const World           w = box_world();
  const TentSpace       tent(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  const RealVectorSpace line(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  const State           a = s({1.0, 1.0});
  const State           b = s({9.0, 1.0});

  EXPECT_TRUE(w.is_motion_valid(a, b));  // the straight segment passes under the box
  EXPECT_FALSE(w.is_motion_valid(tent, a, b));  // the tent peaks at (5, 5), inside it
  EXPECT_TRUE(w.is_motion_valid(line, a, b));
  EXPECT_FALSE(w.is_motion_valid(line, a, s({9.0, 9.0})));
}

TEST(World, ShortcutOverloadMatches) {
  const World           w = box_world();
  const RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  PlannerParams         params;
  params.seed = 42;
  RRTConnect       planner;
  const PlanResult r = solve(planner, s({1.0, 1.0}), s({9.0, 9.0}), space, w, params);
  ASSERT_EQ(r.status, Status::kSolved);

  const PlanResult via_world = shortcut(r, space, w, params);
  const PlanResult via_fn    = shortcut(
      r, space, [&w](const State& x, const State& y) { return w.is_motion_valid(x, y); },
      params);
  ASSERT_EQ(via_world.path.size(), via_fn.path.size());
  for (std::size_t i = 0; i < via_fn.path.size(); ++i) {
    EXPECT_EQ(via_world.path[i].values, via_fn.path[i].values);
  }
  EXPECT_EQ(via_world.solution_digest, via_fn.solution_digest);
  EXPECT_EQ(via_world.stats.collision_checks, via_fn.stats.collision_checks);
}
