#pragma once

#include <detplan/state.hpp>
#include <detplan/state_space.hpp>

/*
 * SE(2) = R^2 x SO(2). A state is [x, y, theta], theta in radians.
 *
 * Metric (left-invariant under a global rigid transform):
 *
 *     d(a, b) = sqrt( dx^2 + dy^2 + w * dtheta^2 )
 *
 * where dtheta is the geodesic angular difference wrapped to [-pi, pi) and w
 * (angular_weight) reconciles radians with translation units. The wrap uses
 * std::fmod only (exact and IEEE-defined -> no transcendental T2 risk), so the
 * metric is rotation-invariant: shifting both orientations by a constant phi
 * leaves dtheta unchanged, and rotating both positions leaves |dp| unchanged.
 *
 * Precondition: bounds must have size 3. bounds.{low,high}[2] delimit the
 * sampled theta interval; enforce_bounds wraps theta to [-pi, pi) regardless.
 */

namespace detplan {

class SE2Space : public StateSpace {
 public:
  explicit SE2Space(Bounds bounds, double angular_weight = 1.0);

  std::size_t   dim() const override;
  Bounds        bounds() const override;
  double        distance(const State& a, const State& b) const override;
  State         interpolate(const State& a, const State& b, double t) const override;
  void          enforce_bounds(State& s) const override;
  std::uint64_t id() const override;
  std::size_t   angle_start_index() const override;
  double        angular_weight() const override { return angular_weight_; }

 private:
  Bounds bounds_;
  double angular_weight_;
};

}  // namespace detplan
