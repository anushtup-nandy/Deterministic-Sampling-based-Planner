#include <detplan/state.hpp>

#include "nn/kd_tree.hpp"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

namespace {

using detplan::State;
using detplan::nn::KdTree;

constexpr double kPi    = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;

// State layout (x, theta): axis 0 linear, axis 1 angular.
State pt(double x, double th) {
  State s;
  s.values = {x, th};
  return s;
}

// Three milestones straddling the +-pi seam:
//   A = (0, +3.10)  near +pi   (index 0)
//   B = (0, -3.10)  near -pi   (index 1)  -- geodesically ~0.083 from A
//   C = (0,  0.00)  origin     (index 2)  -- geodesically far from A
void fill(KdTree& tree) {
  tree.insert(pt(0.0, 3.10));
  tree.insert(pt(0.0, -3.10));
  tree.insert(pt(0.0, 0.0));
}

}  // namespace

// The wrapped geodesic gap between +3.10 and -3.10 is 2*pi - 6.20 ~ 0.0832,
// so a small radius around +3.10 must include the point near -pi.
TEST(KdTreeSO2, RadiusQueryCrossesSeam) {
  KdTree tree(2, /*angle_start_index=*/1);
  fill(tree);

  std::vector<KdTree::Neighbour> out;
  const std::size_t              n = tree.within_radius(pt(0.0, 3.10), 0.2, out);

  ASSERT_EQ(n, 2u);             // A (self) and B across the seam
  EXPECT_EQ(out[0].index, 0u);  // A, distance 0
  EXPECT_DOUBLE_EQ(out[0].distance, 0.0);
  EXPECT_EQ(out[1].index, 1u);  // B, the wrapped neighbour
  EXPECT_NEAR(out[1].distance, kTwoPi - 6.20, 1e-12);
}

// The SAME geometry in a plain Euclidean tree (no angular axis) treats theta
// linearly, so the -pi point is 6.20 away and falls outside the radius.
TEST(KdTreeSO2, EuclideanTreeMissesSeamNeighbour) {
  KdTree tree(2);  // default: no angular axes
  fill(tree);

  std::vector<KdTree::Neighbour> out;
  const std::size_t              n = tree.within_radius(pt(0.0, 3.10), 0.2, out);

  ASSERT_EQ(n, 1u);  // only A; B is linearly 6.20 away
  EXPECT_EQ(out[0].index, 0u);
}

// nearest() must also cross the seam. Query theta = 3.20 (just past +pi):
//   geodesic to A(+3.10) = 0.10; geodesic to B(-3.10) = wrap(6.30) ~ 0.0168.
// So the angular tree returns B, while a Euclidean tree returns A.
TEST(KdTreeSO2, NearestCrossesSeam) {
  KdTree angular(2, 1);
  fill(angular);
  KdTree euclidean(2);
  fill(euclidean);

  KdTree::Neighbour a{};
  ASSERT_TRUE(angular.nearest(pt(0.0, 3.20), a));
  EXPECT_EQ(a.index, 1u);  // B, reached across the seam
  EXPECT_NEAR(a.distance, std::fabs(std::fmod(6.30 + kPi, kTwoPi) - kPi), 1e-12);

  KdTree::Neighbour e{};
  ASSERT_TRUE(euclidean.nearest(pt(0.0, 3.20), e));
  EXPECT_EQ(e.index, 0u);  // A, linear nearest
}

TEST(KdTreeSO2, DeterministicAcrossRepeats) {
  KdTree tree(2, 1);
  fill(tree);

  std::vector<KdTree::Neighbour> first;
  tree.within_radius(pt(0.0, 3.10), 0.3, first);
  for (int rep = 0; rep < 20; ++rep) {
    std::vector<KdTree::Neighbour> out;
    tree.within_radius(pt(0.0, 3.10), 0.3, out);
    ASSERT_EQ(out.size(), first.size()) << "size diverged at rep " << rep;
    for (std::size_t i = 0; i < out.size(); ++i) {
      EXPECT_EQ(out[i].index, first[i].index) << "index diverged rep " << rep;
      EXPECT_EQ(out[i].distance, first[i].distance) << "dist diverged rep " << rep;
    }
  }
}

// Weighted metric: candidates A=(0.5, 0) (linear-near) vs B=(0, 1.0)
// (angular-near). d(q,A)^2 = 0.25; d(q,B)^2 = w * 1.0. Weight 0.1 -> B wins,
// weight 1 -> A wins: the tree must follow the space's weighted metric.
TEST(KdTreeSO2, AngularWeightMatchesSpaceMetric) {
  const State q = pt(0.0, 0.0);

  KdTree unit(2, 1, 1.0);
  unit.insert(pt(0.5, 0.0));  // A (index 0)
  unit.insert(pt(0.0, 1.0));  // B (index 1)
  KdTree::Neighbour n;
  ASSERT_TRUE(unit.nearest(q, n));
  EXPECT_EQ(n.index, 0u);
  EXPECT_DOUBLE_EQ(n.distance, 0.5);

  KdTree weighted(2, 1, 0.1);
  weighted.insert(pt(0.5, 0.0));
  weighted.insert(pt(0.0, 1.0));
  ASSERT_TRUE(weighted.nearest(q, n));
  EXPECT_EQ(n.index, 1u);
  EXPECT_DOUBLE_EQ(n.distance, std::sqrt(0.1));
}
