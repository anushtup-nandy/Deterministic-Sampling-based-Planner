#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/trace.hpp>
#include <detplan/world.hpp>

#include <cstddef>

#include <gtest/gtest.h>

namespace {

using namespace detplan;

// The golden RRT-Connect R^2 scene.
struct Scene {
  RealVectorSpace space{Bounds{{0.0, 0.0}, {10.0, 10.0}}};
  World           world{2};
  PlannerParams   params;
  Scene() {
    world.add_box({4.0, 4.0}, {6.0, 6.0});
    params.seed        = 42;
    params.max_samples = 5000;
  }
  ValidityFn valid() const {
    return [this](const State& s) { return world.is_valid(s); };
  }
  MotionValidityFn motion() const {
    return [this](const State& a, const State& b) { return world.is_motion_valid(a, b); };
  }
  PlanResult solve(const ValidityFn& v, const MotionValidityFn& m) const {
    RRTConnect planner;
    return planner.solve(State{{1.0, 1.0}}, State{{9.0, 9.0}}, space, v, m, params);
  }
};

}  // namespace

TEST(CallTrace, RecordingDoesNotChangeResult) {
  const Scene      scene;
  CallTrace        trace;
  const PlanResult plain = scene.solve(scene.valid(), scene.motion());
  const PlanResult traced =
      scene.solve(trace.wrap_valid(scene.valid()), trace.wrap_motion(scene.motion()));
  EXPECT_EQ(traced.input_digest, plain.input_digest);
  EXPECT_EQ(traced.solution_digest, plain.solution_digest);
  EXPECT_FALSE(trace.entries().empty());
}

TEST(CallTrace, IdenticalRunsDoNotDiverge) {
  const Scene scene;
  CallTrace   a;
  CallTrace   b;
  scene.solve(a.wrap_valid(scene.valid()), a.wrap_motion(scene.motion()));
  scene.solve(b.wrap_valid(scene.valid()), b.wrap_motion(scene.motion()));
  EXPECT_EQ(first_divergence(a.entries(), b.entries()), std::nullopt);
}

TEST(CallTrace, FlakyCheckerLocated) {
  const Scene            scene;
  const MotionValidityFn real  = scene.motion();
  std::size_t            calls = 0;
  const MotionValidityFn flaky = [&](const State& x, const State& y) {
    return ++calls == 50 ? !real(x, y) : real(x, y);
  };

  CallTrace a;
  CallTrace b;
  scene.solve(a.wrap_valid(scene.valid()), a.wrap_motion(real));
  scene.solve(b.wrap_valid(scene.valid()), b.wrap_motion(flaky));

  const std::optional<std::size_t> k = first_divergence(a.entries(), b.entries());
  ASSERT_TRUE(k.has_value());
  EXPECT_EQ(a.entries()[*k].input, b.entries()[*k].input);    // same question...
  EXPECT_NE(a.entries()[*k].result, b.entries()[*k].result);  // ...different answer
}

TEST(CallTrace, PrefixDiverges) {
  const std::vector<TraceEntry> ab{{1, true}, {2, false}};
  const std::vector<TraceEntry> a{{1, true}};
  EXPECT_EQ(first_divergence(ab, a), 1U);
  EXPECT_EQ(first_divergence(a, ab), 1U);
  EXPECT_EQ(first_divergence(ab, ab), std::nullopt);
  EXPECT_EQ(first_divergence(ab, {{1, true}, {2, true}}), 1U);
}
