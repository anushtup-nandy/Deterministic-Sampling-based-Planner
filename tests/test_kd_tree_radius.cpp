#include <detplan/state.hpp>

#include "nn/kd_tree.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace {

using detplan::State;
using detplan::nn::KdTree;

State pt(double x, double y) {
  State s;
  s.values = {x, y};
  return s;
}

// Build a fixed 5x5 integer grid (25 points), inserted in row-major order so
// node_index is a deterministic function of coordinates: index = 5*row + col.
KdTree make_grid() {
  KdTree tree(2);
  for (int r = 0; r < 5; ++r) {
    for (int c = 0; c < 5; ++c) {
      tree.insert(pt(static_cast<double>(c), static_cast<double>(r)));
    }
  }
  return tree;
}

}  // namespace

TEST(KdTreeRadius, EmptyTreeYieldsNothing) {
  KdTree                         tree(2);
  std::vector<KdTree::Neighbour> out;
  EXPECT_EQ(tree.within_radius(pt(0.0, 0.0), 5.0, out), 0u);
  EXPECT_TRUE(out.empty());
}

TEST(KdTreeRadius, NegativeRadiusYieldsNothingAndClears) {
  KdTree                         tree = make_grid();
  std::vector<KdTree::Neighbour> out;
  out.push_back(KdTree::Neighbour{99, 1.0});  // stale content must be cleared
  EXPECT_EQ(tree.within_radius(pt(2.0, 2.0), -1.0, out), 0u);
  EXPECT_TRUE(out.empty());
}

TEST(KdTreeRadius, FindsExactlyThePointsInsideTheBall) {
  KdTree                         tree = make_grid();
  std::vector<KdTree::Neighbour> out;

  // Centre (2,2), radius 1.0: the centre itself + its 4 axis neighbours.
  // The diagonal neighbours are at sqrt(2) > 1, so excluded.
  const std::size_t n = tree.within_radius(pt(2.0, 2.0), 1.0, out);
  ASSERT_EQ(n, 5u);
  EXPECT_DOUBLE_EQ(out.front().distance, 0.0);  // the centre point itself
  for (const auto& nb : out) EXPECT_LE(nb.distance, 1.0);
}

TEST(KdTreeRadius, OutputSortedByDistanceThenIndex) {
  KdTree                         tree = make_grid();
  std::vector<KdTree::Neighbour> out;
  tree.within_radius(pt(2.0, 2.0), 2.5, out);

  for (std::size_t i = 1; i < out.size(); ++i) {
    const bool ordered =
        (out[i - 1].distance < out[i].distance) ||
        (out[i - 1].distance == out[i].distance && out[i - 1].index < out[i].index);
    EXPECT_TRUE(ordered) << "order violated at element " << i;
  }
}

TEST(KdTreeRadius, EquidistantTiesBreakByAscendingIndex) {
  KdTree                         tree = make_grid();
  std::vector<KdTree::Neighbour> out;

  // From the exact centre (2,2), the four axis neighbours are all at distance
  // 1.0. Their node indices: (2,1)->7, (1,2)->11, (3,2)->13, (2,3)->17.
  // The tie-break must order the distance-1.0 block as 7,11,13,17.
  tree.within_radius(pt(2.0, 2.0), 1.0, out);
  std::vector<std::size_t> at_unit;
  for (const auto& nb : out) {
    if (nb.distance == 1.0) at_unit.push_back(nb.index);
  }
  const std::vector<std::size_t> expected{7u, 11u, 13u, 17u};
  EXPECT_EQ(at_unit, expected);
}

TEST(KdTreeRadius, ByteIdenticalAcrossRepeatedQueries) {
  KdTree                         tree = make_grid();
  std::vector<KdTree::Neighbour> first;
  tree.within_radius(pt(2.3, 1.7), 2.0, first);

  for (int rep = 0; rep < 20; ++rep) {
    std::vector<KdTree::Neighbour> out;
    tree.within_radius(pt(2.3, 1.7), 2.0, out);
    ASSERT_EQ(out.size(), first.size()) << "size diverged at rep " << rep;
    for (std::size_t i = 0; i < out.size(); ++i) {
      EXPECT_EQ(out[i].index, first[i].index) << "index diverged rep " << rep;
      EXPECT_EQ(out[i].distance, first[i].distance) << "distance diverged rep " << rep;
    }
  }
}
