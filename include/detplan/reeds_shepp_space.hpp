#pragma once

#include <detplan/state.hpp>
#include <detplan/state_space.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace detplan {

// A car that drives forwards and backwards with a minimum turning radius r.
// A state is [x, y, theta] with theta wrapped to [-pi, pi). Motions follow the
// shortest Reeds-Shepp path: at most 5 arcs of radius r and straight lines,
// with up to 2 changes of direction (cusps).
//
// distance() is r times the Reeds-Shepp path length, symmetric bit-for-bit.
// interpolate() follows the path. motion_polyline() returns vertices on the
// path, including every cusp, such that each chord stays within
// chord_tolerance of the arcs it replaces: inflate obstacles by it.
// angular_weight() is r^2, so the nearest-neighbour metric counts a 1 rad turn
// like r of travel.
//
// bounds have size 3; bounds.{low,high}[2] delimit the sampled theta interval.
// Throws std::invalid_argument for bounds that are not finite with low < high,
// a turning radius that is not finite and > 0, or chord_tolerance not in (0, r).
class ReedsSheppSpace : public StateSpace {
 public:
  ReedsSheppSpace(Bounds bounds, double turning_radius, double chord_tolerance = 1e-3);

  std::size_t        dim() const override;
  Bounds             bounds() const override;
  double             distance(const State& a, const State& b) const override;
  State              interpolate(const State& a, const State& b, double t) const override;
  void               enforce_bounds(State& s) const override;
  std::uint64_t      id() const override;
  std::size_t        angle_start_index() const override;
  double             angular_weight() const override;
  std::vector<State> motion_polyline(const State& a, const State& b) const override;

 private:
  Bounds bounds_;
  double radius_;
  double chord_angle_;  // most a chord may turn: 2 acos(1 - chord_tolerance / r)
};

}  // namespace detplan
