#include "portable_mt19937.hpp"
#include <cstdint>

namespace detplan::prng {

PortableMT19937::PortableMT19937(std::uint64_t seed)  // 64-bit Mersenne Twister algorithm
    : engine_(seed) {}

std::uint64_t PortableMT19937::operator()() {
  return engine_();
}

void PortableMT19937::discard(std::uint64_t n) {
  engine_.discard(n);
}
}  // namespace detplan::prng
