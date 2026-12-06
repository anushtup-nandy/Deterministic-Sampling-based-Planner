#pragma once

#include <detplan/validity.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace detplan {

// One validity-callback call: what was asked and what the callback answered.
struct TraceEntry {
  std::uint64_t input;  // FNV-1a over a kind tag (1 = state, 2 = motion) and the
                        // exact IEEE-754 bits of the queried state(s)
  bool result;          // the callback's answer
};

// Records every call made through the callbacks it wraps. On one build the
// planner is deterministic, so if two runs' digests differ, comparing their
// traces with first_divergence() finds the first call whose answer changed
// (a nondeterministic checker) or whose question changed (cross-platform drift).
//
// Non-copyable and non-movable: wrapped callbacks hold a pointer to the trace,
// which must outlive them.
class CallTrace {
 public:
  CallTrace()                            = default;
  CallTrace(const CallTrace&)            = delete;
  CallTrace& operator=(const CallTrace&) = delete;

  ValidityFn                     wrap_valid(ValidityFn f);
  MotionValidityFn               wrap_motion(MotionValidityFn f);
  const std::vector<TraceEntry>& entries() const;

 private:
  std::vector<TraceEntry> entries_;
};

// First index where a and b differ (input or result); the shorter length if one
// is a strict prefix of the other; nullopt if identical.
std::optional<std::size_t> first_divergence(const std::vector<TraceEntry>& a,
                                            const std::vector<TraceEntry>& b);

}  // namespace detplan
