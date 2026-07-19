#include "uniform_real.hpp"
#include "portable_mt19937.hpp"
#include <cstdint>

namespace detplan::prng {

double uniform_real(PortableMT19937& engine) {
  constexpr double kInv253 = 1.0 / (static_cast<std::uint64_t>(1) << 53);
  return static_cast<double>(engine() >> 11) * kInv253;
}

double uniform_real_range(PortableMT19937& engine, double low, double high) {
  return (low + (high - low) * uniform_real(engine));
}

std::uint64_t uniform_int(PortableMT19937& engine, std::uint64_t low,
                          std::uint64_t high) {
  // use rejection sampling - remove modulo bias
  const std::uint64_t range = high - low + 1;
  const std::uint64_t limit = (UINT64_MAX / range) * range;
  std::uint64_t       raw;
  do {
    raw = engine();
  } while (raw >= limit);
  return low + (raw % range);
}
}  // namespace detplan::prng
