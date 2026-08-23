#include "quantise.hpp"
#include <cstddef>
#include <cmath>
#include <cstdint>

namespace detplan::hash {
std::int64_t quantise_scalar(double value, double quantum) {
  return static_cast<std::int64_t>(std::llround(value / quantum));
}
std::vector<std::int64_t> quantise_state(const State& s, double position_quantum,
                                         double      angle_quantum,
                                         std::size_t angle_start_idx) {
  std::vector<std::int64_t> q(s.dim());
  for (std::size_t i = 0; i < s.dim(); ++i) {
    const double quantum = (i >= angle_start_idx) ? angle_quantum : position_quantum;
    q[i]                 = quantise_scalar(s.values[i], quantum);
  }
  return q;
}

}  // namespace detplan::hash
