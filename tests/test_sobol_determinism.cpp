#include "sampling/sobol.hpp"

#include <vector>

#include <gtest/gtest.h>

namespace {
using detplan::sampling::SobolSampler;
}

// Tabulated Joe-Kuo values, Gray-code order, indices 1..4, dims 1-2:
//   (0.5, 0.5), (0.75, 0.25), (0.25, 0.75), (0.375, 0.375)
TEST(Sobol, MatchesTabulatedValues) {
  SobolSampler        s(0, 2);
  std::vector<double> u;

  const double expect[4][2] = {{0.5, 0.5}, {0.75, 0.25}, {0.25, 0.75}, {0.375, 0.375}};
  for (const auto& row : expect) {
    s.next(u);
    EXPECT_DOUBLE_EQ(u[0], row[0]);
    EXPECT_DOUBLE_EQ(u[1], row[1]);
  }
}

TEST(Sobol, AllCoordsInUnitInterval) {
  SobolSampler        s(0, 8);
  std::vector<double> u;
  for (int i = 0; i < 1000; ++i) {
    s.next(u);
    for (const double c : u) {
      EXPECT_GE(c, 0.0);
      EXPECT_LT(c, 1.0);
    }
  }
}

TEST(Sobol, SeedIsIndexOffset) {
  SobolSampler        a(0, 3);
  SobolSampler        b(2, 3);
  std::vector<double> ua, ub;
  a.next(ua);
  a.next(ua);
  a.next(ua);  // a's 3rd point == b's 1st (index 3)
  b.next(ub);
  EXPECT_EQ(ua, ub);
}

TEST(Sobol, ReproducibleAcrossInstances) {
  std::vector<double> first;
  for (int rep = 0; rep < 3; ++rep) {
    SobolSampler        s(7, 5);
    std::vector<double> u, all;
    for (int i = 0; i < 100; ++i) {
      s.next(u);
      all.insert(all.end(), u.begin(), u.end());
    }
    if (rep == 0)
      first = all;
    else
      EXPECT_EQ(all, first);
  }
}
