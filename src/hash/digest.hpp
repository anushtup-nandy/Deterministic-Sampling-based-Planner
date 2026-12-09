#pragma once

#include <detplan/state.hpp>
#include <detplan/planner.hpp>
#include <cstdint>
#include <vector>

namespace detplan::hash {

// FNV-1a over a byte buffer.
std::uint64_t fnv1a(const std::vector<std::uint8_t>& data);

void append_le64(std::vector<std::uint8_t>& buf, std::uint64_t val);
void append_le64(std::vector<std::uint8_t>& buf, std::int64_t val);

// Exact IEEE-754 bits of v, little-endian. For identities, not tolerances.
void append_f64_bits(std::vector<std::uint8_t>& buf, double v);

std::uint64_t compute_input_digest(std::uint64_t space_id, const State& start,
                                   const State& goal, std::uint64_t env_hash,
                                   std::uint64_t seed, double position_quantum,
                                   double angle_quantum, std::size_t angle_start_idx);

std::uint64_t compute_solution_digest(const std::vector<State>& path,
                                      double position_quantum, double angle_quantum,
                                      std::size_t angle_start_idx);
}  // namespace detplan::hash
