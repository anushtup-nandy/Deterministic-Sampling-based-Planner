#include <detplan/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace detplan {

namespace {

bool positive(double v) {
  return std::isfinite(v) && v > 0.0;
}

}  // namespace

Trajectory::Trajectory(std::vector<State> path, std::vector<double> max_velocity,
                       std::vector<double> max_acceleration)
    : path_(std::move(path)) {
  const std::size_t dim = max_velocity.size();
  if (path_.empty()) throw std::invalid_argument("Trajectory: empty path");
  if (dim == 0 || max_acceleration.size() != dim) {
    throw std::invalid_argument("Trajectory: limits must be non-empty and the same size");
  }
  for (std::size_t i = 0; i < dim; ++i) {
    if (!positive(max_velocity[i]) || !positive(max_acceleration[i])) {
      throw std::invalid_argument("Trajectory: limits must be finite and > 0");
    }
  }
  for (const State& s : path_) {
    if (s.dim() != dim)
      throw std::invalid_argument("Trajectory: waypoint size != limits size");
    if (!std::all_of(s.values.begin(), s.values.end(),
                     [](double v) { return std::isfinite(v); })) {
      throw std::invalid_argument("Trajectory: non-finite waypoint");
    }
  }

  times_.push_back(0.0);
  for (std::size_t k = 0; k + 1 < path_.size(); ++k) {
    // The path parameter s in [0, 1] moves every joint together, so the joint
    // with the least slack per unit of s sets the limits on ds/dt and d^2s/dt^2.
    double rate  = std::numeric_limits<double>::infinity();
    double accel = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < dim; ++i) {
      const double delta = std::fabs(path_[k + 1][i] - path_[k][i]);
      if (delta == 0.0) continue;
      rate  = std::min(rate, max_velocity[i] / delta);
      accel = std::min(accel, max_acceleration[i] / delta);
    }

    Segment seg{0.0, 0.0, 0.0, 0.0};
    if (std::isfinite(rate)) {
      seg.accel = accel;
      if (rate * rate >= accel) {  // full speed needs s >= 1 to reach and leave: triangle
        seg.t_accel  = std::sqrt(1.0 / accel);
        seg.peak     = accel * seg.t_accel;
        seg.duration = 2.0 * seg.t_accel;
      } else {  // trapezoid
        seg.t_accel  = rate / accel;
        seg.peak     = rate;
        seg.duration = 1.0 / rate + rate / accel;
      }
    }
    segments_.push_back(seg);
    times_.push_back(times_.back() + seg.duration);
  }
}

double Trajectory::duration() const {
  return times_.back();
}

const std::vector<double>& Trajectory::waypoint_times() const {
  return times_;
}

// Requires at least one segment.
Trajectory::Progress Trajectory::progress(double t) const {
  t = std::clamp(t, 0.0, duration());
  // The segment that starts at or before t; t == duration() lands on the last.
  const auto        after = std::upper_bound(times_.begin(), times_.end(), t);
  const std::size_t k     = std::min(static_cast<std::size_t>(after - times_.begin()) - 1,
                                     segments_.size() - 1);
  const Segment&    seg   = segments_[k];
  const double      tau   = t - times_[k];

  // times_ is a running sum, so t - times_[k] can land an ulp short of the
  // duration at the segment's end time; test the end time itself too.
  if (t >= times_[k + 1] || tau >= seg.duration) return {k, 1.0, 0.0};
  if (tau < seg.t_accel) return {k, 0.5 * seg.accel * tau * tau, seg.accel * tau};
  const double left = seg.duration - tau;
  if (left > seg.t_accel) {
    return {k,
            0.5 * seg.accel * seg.t_accel * seg.t_accel + seg.peak * (tau - seg.t_accel),
            seg.peak};
  }
  return {k, 1.0 - 0.5 * seg.accel * left * left, seg.accel * left};
}

State Trajectory::position(double t) const {
  if (segments_.empty()) return path_.front();
  const Progress p = progress(t);
  const State&   a = path_[p.segment];
  const State&   b = path_[p.segment + 1];
  State          out;
  out.values.reserve(a.dim());
  // (1 - s) a + s b hits both waypoints exactly at s = 0 and s = 1.
  for (std::size_t i = 0; i < a.dim(); ++i)
    out.values.push_back((1.0 - p.s) * a[i] + p.s * b[i]);
  return out;
}

State Trajectory::velocity(double t) const {
  State out{std::vector<double>(path_.front().dim(), 0.0)};
  if (segments_.empty()) return out;
  const Progress p = progress(t);
  const State&   a = path_[p.segment];
  const State&   b = path_[p.segment + 1];
  for (std::size_t i = 0; i < a.dim(); ++i) out[i] = p.rate * (b[i] - a[i]);
  return out;
}

}  // namespace detplan
