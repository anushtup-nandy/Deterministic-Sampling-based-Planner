#include "digest.hpp"
#include "quantise.hpp"
#include <cstdint>
#include <cstring>

namespace detplan::hash {

std::uint64_t fnv1a(const std::vector<std::uint8_t>& data) {
  std::uint64_t h = 0xcbf29ce484222325ULL;
  for (auto byte : data) {
    h ^= byte;
    h *= 0x100000001b3ULL;
  }
  return h;
}

void append_le64(std::vector<std::uint8_t>& buf, std::uint64_t val) {
  for (int i = 0; i < 8; ++i) {
    buf.push_back(static_cast<std::uint8_t>(val & 0xFF));
    val >>= 8;
  }
}

void append_le64(std::vector<std::uint8_t>& buf, std::int64_t val) {
  append_le64(buf, static_cast<std::uint64_t>(val));
}

void append_f64_bits(std::vector<std::uint8_t>& buf, double v) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof bits);
  append_le64(buf, bits);
}

std::uint64_t compute_input_digest(std::uint64_t space_id, const State& start,
                                   const State& goal, std::uint64_t env_hash,
                                   std::uint64_t seed, double position_quantum,
                                   double angle_quantum, std::size_t angle_start_idx) {
  std::vector<std::uint8_t> buf;
  append_le64(buf, space_id);

  for (auto v : quantise_state(start, position_quantum, angle_quantum, angle_start_idx))
    append_le64(buf, v);
  for (auto v : quantise_state(goal, position_quantum, angle_quantum, angle_start_idx))
    append_le64(buf, v);

  append_le64(buf, env_hash);
  append_le64(buf, seed);
  return fnv1a(buf);
}

std::uint64_t compute_solution_digest(const std::vector<State>& path,
                                      double position_quantum, double angle_quantum,
                                      std::size_t angle_start_idx) {
  std::vector<std::uint8_t> buf;
  for (const auto& s : path) {
    for (auto v : quantise_state(s, position_quantum, angle_quantum, angle_start_idx)) {
      append_le64(buf, v);
    }
  }
  return fnv1a(buf);
}

}  // namespace detplan::hash
