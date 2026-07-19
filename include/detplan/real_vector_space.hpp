#pragma once

#include <detplan/state_space.hpp>
#include <detplan/state.hpp>

namespace detplan {

// Euclidean R^n where Distance = L2 norm
class RealVectorSpace : public StateSpace {
 public:
  explicit RealVectorSpace(Bounds bounds);
  std::size_t   dim() const override;
  Bounds        bounds() const override;
  double        distance(const State& a, const State& b) const override;
  State         interpolate(const State& a, const State& b, double t) const override;
  void          enforce_bounds(State& s) const override;
  std::uint64_t id() const override;

 private:
  Bounds bounds_;
};

}  // namespace detplan