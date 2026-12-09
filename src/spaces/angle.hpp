#pragma once

#include <cmath>

namespace detplan {

// Literal (not M_PI): bit-identical everywhere, no -Wpedantic surprise.
inline constexpr double kPi    = 3.14159265358979323846;
inline constexpr double kTwoPi = 6.28318530717958647692;

// Wrap an angle to the half-open canonical interval [-pi, pi). std::fmod is
// exact (IEEE-defined remainder), so this introduces no rounding beyond the
// input and is bit-stable across platforms.
inline double wrap_angle(double a) {
  double r = std::fmod(a + kPi, kTwoPi);  // (-2pi, 2pi)
  if (r < 0.0) r += kTwoPi;               // [0, 2pi)
  return r - kPi;                         // [-pi, pi)
}

}  // namespace detplan
