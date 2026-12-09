#pragma once

#include <detplan/state.hpp>
#include <cstdint>
#include <vector>

/*
 * id() feeds input_digest and each conrete state space returns a compile time constant
 * example: 0x0001 for RealVectorSpace<2>, 0x0002 for SE(2)
 * */

namespace detplan {

class StateSpace {
 public:
  virtual ~StateSpace() = default;

  virtual std::size_t   dim() const                                                 = 0;
  virtual Bounds        bounds() const                                              = 0;
  virtual double        distance(const State& a, const State& b) const              = 0;
  virtual State         interpolate(const State& a, const State& b, double t) const = 0;
  virtual void          enforce_bounds(State& s) const                              = 0;
  virtual std::uint64_t id() const                                                  = 0;

  // Index of the first angular component. Components [angle_start_index, dim)
  virtual std::size_t angle_start_index() const { return dim(); }

  // Weight applied to squared angular differences in the metric.
  virtual double angular_weight() const { return 1.0; }

  // Vertices strictly between a and b of a polyline a -> ... -> b that follows
  // the motion from a to b closely enough for collision checking. Empty: the
  // position moves along the straight segment a -> b.
  virtual std::vector<State> motion_polyline(const State& /*a*/,
                                             const State& /*b*/) const {
    return {};
  }
};

}  // namespace detplan
