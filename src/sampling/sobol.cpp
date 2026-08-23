#include "sobol.hpp"

namespace detplan::sampling {
namespace {

constexpr std::size_t kBits = 32;

struct Poly {
  std::uint32_t s;  // degree
  std::uint32_t a;  // middle coefficient bits
  std::uint32_t m[5];
};

// new-joe-kuo-6.21201, dimensions 2..8 (dimension 1 is van der Corput).
constexpr Poly kPolys[] = {
    {1, 0, {1, 0, 0, 0, 0}},  {2, 1, {1, 3, 0, 0, 0}}, {3, 1, {1, 3, 1, 0, 0}},
    {3, 2, {1, 1, 1, 0, 0}},  {4, 1, {1, 1, 3, 3, 0}}, {4, 4, {1, 3, 5, 13, 0}},
    {5, 2, {1, 1, 5, 5, 17}},
};

std::vector<std::uint32_t> direction_integers(std::size_t axis) {
  std::vector<std::uint32_t> v(kBits);
  if (axis == 0) {  // van der Corput: V[k] = 2^(31-k)
    for (std::size_t k = 0; k < kBits; ++k) v[k] = 1u << (31 - k);
    return v;
  }

  const Poly&                p = kPolys[axis - 1];
  std::vector<std::uint32_t> m(kBits + 1);
  for (std::uint32_t k = 1; k <= p.s; ++k) m[k] = p.m[k - 1];
  for (std::size_t k = p.s + 1; k <= kBits; ++k) {
    m[k] = m[k - p.s] ^ (m[k - p.s] << p.s);
    for (std::uint32_t i = 1; i < p.s; ++i) {
      m[k] ^= ((p.a >> (p.s - 1 - i)) & 1u) * (m[k - i] << i);
    }
  }
  for (std::size_t k = 0; k < kBits; ++k) v[k] = m[k + 1] << (31 - k);
  return v;
}

}  // namespace

SobolSampler::SobolSampler(std::uint64_t seed, std::size_t dim) : index_(seed + 1) {
  if (dim > kMaxDim) dim = kMaxDim;
  dirs_.reserve(dim);
  for (std::size_t j = 0; j < dim; ++j) dirs_.push_back(direction_integers(j));
}

void SobolSampler::next(std::vector<double>& out) {
  out.resize(dirs_.size());

  const std::uint64_t gray = index_ ^ (index_ >> 1);
  for (std::size_t j = 0; j < dirs_.size(); ++j) {
    std::uint32_t x = 0;
    for (std::size_t k = 0; k < kBits; ++k) {
      if ((gray >> k) & 1u) x ^= dirs_[j][k];
    }
    out[j] = static_cast<double>(x) * (1.0 / 4294967296.0);  // x / 2^32
  }
  ++index_;
}

}  // namespace detplan::sampling
