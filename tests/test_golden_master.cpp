#include <detplan/planner.hpp>

#include <detplan/dprm_star.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/reeds_shepp_space.hpp>
#include <detplan/se2_space.hpp>
#include <detplan/world.hpp>

#include <cstdint>
#include <iostream>

#include <gtest/gtest.h>

// ---------------------------------------------------------------------------
// Golden master. Each canonical (start, goal, env, seed, params) below is
// frozen: its input_digest and solution_digest are checked-in constants. A
// change here means the planner's observable output changed -> it requires a
// MAJOR version bump and a deliberate update of these values (see CONTRIBUTING).
//
// Values are inlined constants rather than tests/golden/*.json: zero-dependency
// (no JSON parser in the determinism-critical core) and greppable. To refresh
// after an intentional change, set GOLDEN_DUMP=1 and read the printed values.
// ---------------------------------------------------------------------------

namespace {

using namespace detplan;

constexpr double kPi = 3.14159265358979323846;

// Shared 10x10 arena with a central 2x2 square obstacle.
bool free_box(const State& s) {
  const double x = s.values[0];
  const double y = s.values[1];
  return !(x >= 4.0 && x <= 6.0 && y >= 4.0 && y <= 6.0);
}

bool motion_box(const State& a, const State& b) {
  constexpr int kSteps = 32;
  for (int i = 0; i <= kSteps; ++i) {
    const double t = static_cast<double>(i) / kSteps;
    State        mid;
    mid.values = {a.values[0] + (b.values[0] - a.values[0]) * t,
                  a.values[1] + (b.values[1] - a.values[1]) * t};
    if (!free_box(mid)) return false;
  }
  return true;
}

State p2(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}
State p3(double x, double y, double th) {
  State s;
  s.values = {x, y, th};
  return s;
}

bool dump_enabled() {
  const char* v = std::getenv("GOLDEN_DUMP");
  return v != nullptr && v[0] == '1';
}

void check(const char* name, const PlanResult& r, std::uint64_t expect_input,
           std::uint64_t expect_solution) {
  if (dump_enabled()) {
    std::cerr << "GOLDEN " << name << " input=0x" << std::hex << r.input_digest
              << " solution=0x" << r.solution_digest << std::dec
              << " status=" << static_cast<int>(r.status) << "\n";
  }
  EXPECT_EQ(r.input_digest, expect_input) << name << " input_digest changed";
  EXPECT_EQ(r.solution_digest, expect_solution) << name << " solution_digest changed";
}

PlanResult rrt_r2() {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  PlannerParams   params;
  params.seed        = 42;
  params.max_samples = 5000;
  RRTConnect planner;
  return planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), space, free_box, motion_box, params);
}

PlanResult dprm_r2() {
  RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
  PlannerParams   params;
  params.seed        = 12345;
  params.max_samples = 1500;
  DPRMStar planner;
  return planner.solve(p2(1.0, 1.0), p2(9.0, 9.0), space, free_box, motion_box, params);
}

PlanResult dprm_se2() {
  SE2Space      space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}});
  PlannerParams params;
  params.seed        = 4242;
  params.max_samples = 800;
  const auto yes     = [](const State&) { return true; };
  const auto yes2    = [](const State&, const State&) { return true; };
  DPRMStar   planner;
  return planner.solve(p3(1.0, 1.0, 0.0), p3(9.0, 9.0, 1.5), space, yes, yes2, params);
}

// 3D wall with a gap at y in (8, 10]; also pins the World::hash() byte layout.
PlanResult rrt_r3_world() {
  RealVectorSpace space(Bounds{{0.0, 0.0, 0.0}, {10.0, 10.0, 10.0}});
  World           world(3);
  world.add_box({4.0, 0.0, 0.0}, {6.0, 8.0, 10.0});
  PlannerParams params;
  params.seed        = 7;
  params.max_samples = 5000;
  RRTConnect planner;
  return solve(planner, p3(1.0, 1.0, 1.0), p3(9.0, 1.0, 1.0), space, world, params);
}

// A car (turning radius 1) weaving between two walls.
World slalom_world() {
  World world(2);
  world.add_box({3.0, 0.0}, {4.0, 6.0});
  world.add_box({6.0, 4.0}, {7.0, 10.0});
  return world;
}

PlanResult rrt_reeds_shepp(const ReedsSheppSpace& space, const World& world) {
  PlannerParams params;
  params.seed        = 3;
  params.step_size   = 0.5;
  params.max_samples = 5000;
  RRTConnect planner;
  return solve(planner, p3(1.0, 1.0, kPi / 2), p3(9.0, 9.0, -kPi / 2), space, world,
               params);
}

// --- checked-in golden digests (placeholders; filled from GOLDEN_DUMP) ---
constexpr std::uint64_t kRrtR2Input            = 0xed6219fe5277810e;
constexpr std::uint64_t kRrtR2Solution         = 0x83378e206a7c81e2;
constexpr std::uint64_t kDprmR2Input           = 0xbd8aed754e34620d;
constexpr std::uint64_t kDprmR2Solution        = 0x9336014b20140b5b;
constexpr std::uint64_t kDprmSe2Input          = 0xa85746e8d2e6358e;
constexpr std::uint64_t kDprmSe2Solution       = 0x52894e9e4f3c4705;
constexpr std::uint64_t kRrtR3WorldInput       = 0xb6b17702afa6c1f1;
constexpr std::uint64_t kRrtR3WorldSolution    = 0x140010faa54fd4cd;
constexpr std::uint64_t kRrtReedsSheppInput    = 0x3f2c05bae53509b3;
constexpr std::uint64_t kRrtReedsSheppSolution = 0x9e5c250d0c8db12f;

}  // namespace

TEST(GoldenMaster, RRTConnectR2) {
  const PlanResult r = rrt_r2();
  ASSERT_EQ(r.status, Status::kSolved);
  check("rrt_connect_r2", r, kRrtR2Input, kRrtR2Solution);
}

TEST(GoldenMaster, DPRMStarR2) {
  const PlanResult r = dprm_r2();
  ASSERT_EQ(r.status, Status::kSolved);
  check("dprm_star_r2", r, kDprmR2Input, kDprmR2Solution);
}

TEST(GoldenMaster, DPRMStarSE2) {
  const PlanResult r = dprm_se2();
  ASSERT_EQ(r.status, Status::kSolved);
  check("dprm_star_se2", r, kDprmSe2Input, kDprmSe2Solution);
}

TEST(GoldenMaster, RRTConnectR3World) {
  const PlanResult r = rrt_r3_world();
  ASSERT_EQ(r.status, Status::kSolved);
  check("rrt_connect_r3_world", r, kRrtR3WorldInput, kRrtR3WorldSolution);
}

TEST(GoldenMaster, RRTConnectReedsShepp) {
  const ReedsSheppSpace space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}}, 1.0);
  const World           world = slalom_world();
  const PlanResult      r     = rrt_reeds_shepp(space, world);
  ASSERT_EQ(r.status, Status::kSolved);
  for (std::size_t i = 1; i < r.path.size(); ++i) {
    EXPECT_TRUE(world.is_motion_valid(space, r.path[i - 1], r.path[i]))
        << "segment " << i;
  }
  check("rrt_connect_reeds_shepp", r, kRrtReedsSheppInput, kRrtReedsSheppSolution);
}
