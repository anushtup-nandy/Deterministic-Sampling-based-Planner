#include "prng/portable_mt19937.hpp"
#include "prng/uniform_real.hpp"

#include <cstdint>

#include <gtest/gtest.h>

namespace {

using namespace detplan::prng;

}  // namespace

// The C++ standard fixes the 10000th output of a default-seeded (5489)
// mt19937_64. If this ever fails, the platform's <random> is non-conforming and
// the determinism contract (T2) cannot hold on it.
TEST(PrngPortability, StandardMandated10000thValue) {
  PortableMT19937 engine(5489);
  std::uint64_t   v = 0;
  for (int i = 0; i < 10000; ++i) v = engine();
  EXPECT_EQ(v, 9981545732273789042ull);
}

// Two engines with the same seed produce byte-identical streams.
TEST(PrngPortability, SameSeedSameStream) {
  PortableMT19937 a(12345), b(12345);
  for (int i = 0; i < 1000; ++i) EXPECT_EQ(a(), b());
}

// discard(n) advances exactly as n individual draws would.
TEST(PrngPortability, DiscardEqualsRepeatedDraw) {
  PortableMT19937 a(7), b(7);
  for (int i = 0; i < 500; ++i) a();
  b.discard(500);
  EXPECT_EQ(a(), b());
}

// uniform_real stays in [0, 1) via the top-53-bit map.
TEST(PrngPortability, UniformRealInUnitInterval) {
  PortableMT19937 engine(99);
  for (int i = 0; i < 100000; ++i) {
    const double u = uniform_real(engine);
    ASSERT_GE(u, 0.0);
    ASSERT_LT(u, 1.0);
  }
}

// uniform_real_range is the affine image low + (high-low)*u. The recomputation
// here is NOT bit-guaranteed against the library: -ffp-contract=off is PRIVATE
// to the detplan target, so this TU may fuse the multiply-add while the library
// did not. The library's own bit-stability is pinned by test_golden_master;
// here a few-ULP tolerance is the honest assertion.
TEST(PrngPortability, UniformRealRangeIsAffine) {
  PortableMT19937  a(3), b(3);
  constexpr double low = -2.5, high = 7.5;
  for (int i = 0; i < 1000; ++i) {
    const double r = uniform_real_range(a, low, high);
    const double u = uniform_real(b);
    EXPECT_NEAR(r, low + (high - low) * u, 1e-12);
    ASSERT_GE(r, low);
    ASSERT_LT(r, high);
  }
}

// uniform_int respects the inclusive [low, high] bounds.
TEST(PrngPortability, UniformIntInClosedRange) {
  PortableMT19937 engine(55);
  for (int i = 0; i < 100000; ++i) {
    const std::uint64_t x = uniform_int(engine, 10, 20);
    ASSERT_GE(x, 10ull);
    ASSERT_LE(x, 20ull);
  }
}
