#include <detplan/real_vector_space.hpp>
#include <cmath>
#include <algorithm>

namespace detplan{
  RealVectorSpace::RealVectorSpace(Bounds bounds): bounds_(std::move(bounds)) {}

  std::size_t RealVectorSpace::dim() const {
    return bounds_.low.size();
  }

  Bounds RealVectorSpace::bounds() const {
    return bounds_;
  }

  double RealVectorSpace::distance(const State& a, const State& b) const{
    // L2 norm - fixed accumulation order - deterministic reduction
    double sum_q = 0.0;
    for (std::size_t i = 0; i < a.dim(); ++i){
      const double diff = a.values[i] - b.values[i];
      sum_q += diff * diff;
    }
    return std::sqrt(sum_q);
  }

  State RealVectorSpace::interpolate(const State& a, const State& b, double t) const{
    State out;
    out.values.reserve(a.dim());
    for (std::size_t i = 0; i < a.dim(); ++i){
      out.values.push_back(a.values[i] + t * (b.values[i] - a.values[i]));
    }
    return out;
  }

  void RealVectorSpace::enforce_bounds(State& s) const{
    for (std::size_t i = 0; i < s.dim(); ++i){
      s.values[i] = std::max(bounds_.low[i], std::min(bounds_.high[i], s.values[i]));
    }
  }

  std::uint64_t RealVectorSpace::id() const{
    return 0x0001; // RealVectorSpace has a fixed ID
  }
}