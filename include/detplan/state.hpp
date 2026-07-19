#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace detplan {

struct State {
  std::vector<double> values;
  double&             operator[](std::size_t i) { return values[i]; }
  double              operator[](std::size_t i) const { return values[i]; }
  std::size_t         dim() const { return values.size(); }
};

struct Bounds {
  std::vector<double> low;
  std::vector<double> high;
};
}  // namespace detplan
