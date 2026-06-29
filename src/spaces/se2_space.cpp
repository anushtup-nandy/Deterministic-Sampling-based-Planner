#include <detplan/se2_space.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace detplan {
namespace {

// Literal (not M_PI): bit-identical everywhere, no -Wpedantic surprise.
constexpr double kPi    = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;

// Wrap an angle to the half-open canonical interval [-pi, pi). std::fmod is
// exact (IEEE-defined remainder), so this introduces no rounding beyond the
// input and is bit-stable across platforms.
double wrap_angle(double a) {
  double r = std::fmod(a + kPi, kTwoPi);  // (-2pi, 2pi)
  if (r < 0.0) r += kTwoPi;               // [0, 2pi)
  return r - kPi;                         // [-pi, pi)
}

// Signed shortest angular difference b - a, in [-pi, pi).
double angle_diff(double a, double b) {
  return wrap_angle(b - a);
}

}  // namespace

SE2Space::SE2Space(Bounds bounds, double angular_weight)
    : bounds_(std::move(bounds)), angular_weight_(angular_weight) {}

std::size_t SE2Space::dim() const {
  return 3;
}

Bounds SE2Space::bounds() const {
  return bounds_;
}

double SE2Space::distance(const State& a, const State& b) const {
  // Fixed accumulation order -> deterministic reduction.
  const double dx  = a.values[0] - b.values[0];
  const double dy  = a.values[1] - b.values[1];
  const double dth = angle_diff(a.values[2], b.values[2]);
  return std::sqrt(dx * dx + dy * dy + angular_weight_ * dth * dth);
}

State SE2Space::interpolate(const State& a, const State& b, double t) const {
  State out;
  out.values.resize(3);
  out.values[0] = a.values[0] + t * (b.values[0] - a.values[0]);
  out.values[1] = a.values[1] + t * (b.values[1] - a.values[1]);
  // Slerp along the SO(2) geodesic, then re-wrap into the canonical interval.
  out.values[2] = wrap_angle(a.values[2] + t * angle_diff(a.values[2], b.values[2]));
  return out;
}

void SE2Space::enforce_bounds(State& s) const {
  s.values[0] = std::max(bounds_.low[0], std::min(bounds_.high[0], s.values[0]));
  s.values[1] = std::max(bounds_.low[1], std::min(bounds_.high[1], s.values[1]));
  s.values[2] = wrap_angle(s.values[2]);  // SO(2) is periodic: wrap, never clamp.
}

std::uint64_t SE2Space::id() const {
  return 0x0002;
}

std::size_t SE2Space::angle_start_index() const {
  return 2;
}

}  // namespace detplan
