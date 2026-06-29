#pragma once

#include "portable_mt19937.hpp"
#include <cstdint>

namespace detplan::prng {
// returns a double in [0, 1) - portably using the top 53 bits of a 64 bit draw
double uniform_real(PortableMT19937& engine);

// return double in [low, high)
double        uniform_real_range(PortableMT19937& engine, double low, double high);
std::uint64_t uniform_int(PortableMT19937& engine, std::uint64_t low, std::uint64_t high);

}  // namespace detplan::prng
