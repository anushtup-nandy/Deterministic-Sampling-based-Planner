#include "halton.hpp"

namespace detplan::sampling {
namespace {

// First `n` primes by trial division - computed once at construction
std::vector<std::uint32_t> first_primes(std::size_t n) {
  std::vector<std::uint32_t> primes;
  primes.reserve(n);
  for (std::uint32_t candidate = 2; primes.size() < n; ++candidate) {
    bool is_prime = true;
    for (const std::uint32_t p : primes) {
      if (static_cast<std::uint64_t>(p) * p > candidate) break;
      if (candidate % p == 0) {
        is_prime = false;
        break;
      }
    }
    if (is_prime) primes.push_back(candidate);
  }
  return primes;
}

// Radical inverse of `i` in `base`: reflect i's base-b digits about the radix point,
// yielding a value in [0, 1).
double radical_inverse(std::uint64_t i, std::uint32_t base) {
  const double inv_base     = 1.0 / static_cast<double>(base);
  double       inv_base_pow = inv_base;
  double       result       = 0.0;
  while (i > 0) {
    const std::uint64_t digit = i % base;
    result += static_cast<double>(digit) * inv_base_pow;
    i /= base;
    inv_base_pow *= inv_base;
  }
  return result;
}

}  // namespace

HaltonSampler::HaltonSampler(std::uint64_t seed, std::size_t dim)
    : bases_(first_primes(dim)), index_(seed + 1) {}

void HaltonSampler::next(std::vector<double>& out) {
  out.resize(bases_.size());

  for (std::size_t j = 0; j < bases_.size(); ++j) {
    out[j] = radical_inverse(index_, bases_[j]);
  }
  ++index_;
}

}  // namespace detplan::sampling
