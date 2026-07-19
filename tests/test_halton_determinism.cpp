#include "sampling/halton.hpp"

#include <vector>

#include <gtest/gtest.h>

namespace {

using detplan::sampling::HaltonSampler;

}  // namespace

// Index 0 is skipped (seed+1), so seed=0 starts at Halton index 1. The first
// two points are the textbook radical inverses in bases 2, 3, 5:
//   idx 1 -> (1/2, 1/3, 1/5)
//   idx 2 -> (1/4, 2/3, 2/5)
// Expected values are written in the SAME arithmetic the sampler uses
// (digit * inv_base_pow), so EXPECT_DOUBLE_EQ holds bit-for-bit.
TEST(HaltonDeterminism, TabulatedFirstPointsBase235) {
  HaltonSampler       s(0, 3);
  std::vector<double> p;

  s.next(p);
  ASSERT_EQ(p.size(), 3u);
  EXPECT_DOUBLE_EQ(p[0], 0.5);
  EXPECT_DOUBLE_EQ(p[1], 1.0 / 3.0);
  EXPECT_DOUBLE_EQ(p[2], 0.2);

  s.next(p);
  EXPECT_DOUBLE_EQ(p[0], 0.25);
  EXPECT_DOUBLE_EQ(p[1], 2.0 * (1.0 / 3.0));
  EXPECT_DOUBLE_EQ(p[2], 2.0 * (1.0 / 5.0));

  s.next(p);  // idx 3 -> (3/4, 1/9, 3/5)
  EXPECT_DOUBLE_EQ(p[0], 0.75);
  EXPECT_DOUBLE_EQ(p[1], 1.0 / 9.0);
  EXPECT_DOUBLE_EQ(p[2], 0.6);
}

// Every coordinate is a radical inverse, hence in [0, 1).
TEST(HaltonDeterminism, AllCoordinatesInUnitInterval) {
  HaltonSampler       s(0, 5);
  std::vector<double> p;
  for (int i = 0; i < 10000; ++i) {
    s.next(p);
    for (double v : p) {
      ASSERT_GE(v, 0.0);
      ASSERT_LT(v, 1.0);
    }
  }
}

// The sequence is purely index-driven: the seed is an index offset, so
// seed=k reproduces the tail of seed=0 shifted by k draws.
TEST(HaltonDeterminism, SeedIsAnIndexOffset) {
  HaltonSampler zero(0, 3);
  HaltonSampler five(5, 3);

  std::vector<double> a, b;
  for (int i = 0; i < 5; ++i) zero.next(a);  // advance seed-0 by 5 draws
  for (int rep = 0; rep < 10; ++rep) {
    zero.next(a);
    five.next(b);
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t j = 0; j < a.size(); ++j) EXPECT_DOUBLE_EQ(a[j], b[j]);
  }
}

// Repeated identical construction yields byte-identical sequences.
TEST(HaltonDeterminism, Reproducible) {
  HaltonSampler       a(42, 4), b(42, 4);
  std::vector<double> pa, pb;
  for (int i = 0; i < 2000; ++i) {
    a.next(pa);
    b.next(pb);
    ASSERT_EQ(pa.size(), pb.size());
    for (std::size_t j = 0; j < pa.size(); ++j) EXPECT_DOUBLE_EQ(pa[j], pb[j]);
  }
}
