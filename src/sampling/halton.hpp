#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

/*
 * Halton low-discrepancy sampler.
 *
 * Provides deterministic, index-driven low-dispersion samples (delta ~ n^(-1/d)).
 * Each axis uses the j-th prime as base; coordinates are radical inverses
 * computed with IEEE-754 doubles. `seed` is an index offset; the first
 * returned point is at Halton index (seed + 1) (index 0 is skipped).
 */

namespace detplan::sampling {

class HaltonSampler {
 public:
  HaltonSampler(std::uint64_t seed, std::size_t dim);
  void next(std::vector<double>& out);

  std::size_t dim() const { return bases_.size(); }

 private:
  std::vector<std::uint32_t> bases_;
  std::uint64_t              index_;  // monotonic counter
};

}  // namespace detplan::sampling
