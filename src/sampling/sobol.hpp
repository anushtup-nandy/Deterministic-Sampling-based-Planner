#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

/*
 * Sobol low-discrepancy sampler (Joe & Kuo new-joe-kuo-6 direction numbers,
 * dims <= 8; 32-bit precision). Each point is a pure function of its index via
 * the Gray-code formula, so there is no mutable generator state beyond the
 * counter. `seed` is an index offset; the first returned point is at Sobol
 * index (seed + 1) (index 0, the all-zeros point, is skipped).
 */

namespace detplan::sampling {

class SobolSampler {
 public:
  static constexpr std::size_t kMaxDim = 8;

  // Precondition: 1 <= dim <= kMaxDim.
  SobolSampler(std::uint64_t seed, std::size_t dim);
  void next(std::vector<double>& out);

  std::size_t dim() const { return dirs_.size(); }

 private:
  std::vector<std::vector<std::uint32_t>> dirs_;  // per-axis direction integers
  std::uint64_t                           index_;
};

}  // namespace detplan::sampling
