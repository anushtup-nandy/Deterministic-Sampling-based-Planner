#pragma once

#include <cstdint>
#include <random>

namespace detplan::prng {

class PortableMT19937 {
 public:
  explicit PortableMT19937(std::uint64_t seed);
  std::uint64_t operator()();
  void          discard(std::uint64_t n);

 private:
  std::mt19937_64 engine_;
};
}  // namespace detplan::prng
