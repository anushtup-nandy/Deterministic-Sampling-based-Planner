#include <detplan/trace.hpp>

#include "../hash/digest.hpp"

#include <algorithm>
#include <utility>

namespace detplan {
namespace {

constexpr std::uint64_t kStateTag  = 1;
constexpr std::uint64_t kMotionTag = 2;

void append_state(std::vector<std::uint8_t>& buf, const State& s) {
  hash::append_le64(buf, static_cast<std::uint64_t>(s.dim()));
  for (const double v : s.values) hash::append_f64_bits(buf, v);
}

template <typename... States>
std::uint64_t input_of(std::uint64_t tag, const States&... states) {
  std::vector<std::uint8_t> buf;
  hash::append_le64(buf, tag);
  (append_state(buf, states), ...);
  return hash::fnv1a(buf);
}

}  // namespace

ValidityFn CallTrace::wrap_valid(ValidityFn f) {
  return [this, f = std::move(f)](const State& s) {
    const bool result = f(s);
    entries_.push_back({input_of(kStateTag, s), result});
    return result;
  };
}

MotionValidityFn CallTrace::wrap_motion(MotionValidityFn f) {
  return [this, f = std::move(f)](const State& a, const State& b) {
    const bool result = f(a, b);
    entries_.push_back({input_of(kMotionTag, a, b), result});
    return result;
  };
}

const std::vector<TraceEntry>& CallTrace::entries() const {
  return entries_;
}

std::optional<std::size_t> first_divergence(const std::vector<TraceEntry>& a,
                                            const std::vector<TraceEntry>& b) {
  const std::size_t n = std::min(a.size(), b.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (a[i].input != b[i].input || a[i].result != b[i].result) return i;
  }
  if (a.size() != b.size()) return n;
  return std::nullopt;
}

}  // namespace detplan
