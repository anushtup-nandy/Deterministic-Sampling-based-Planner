#pragma once

#include <detplan/state.hpp>
#include <cstdint>
#include <vector>

/*
 * quantise positions and angles to a fixed grid before hasing
 * defeats float rounding sensitivity in seed derivation*/

namespace detplan::hash {
std::int64_t              quantise_scalar(double value, double quantum);
std::vector<std::int64_t> quantise_state(const State& s, double position_quantum,
                                         double      angle_quantum,
                                         std::size_t angle_start_idx);
}  // namespace detplan::hash
