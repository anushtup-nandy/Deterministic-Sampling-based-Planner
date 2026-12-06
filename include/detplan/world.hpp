#pragma once

#include <detplan/planner.hpp>
#include <detplan/state.hpp>
#include <detplan/state_space.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace detplan {

// Closed axis-aligned boxes and closed balls in R^dim, for a point robot
// (inflate obstacles by the robot radius). A State is placed by its first `dim`
// coordinates; extra coordinates (e.g. SE(2) theta) are ignored, and a State
// with fewer than `dim` coordinates is invalid.
//
// Motion checks are exact against the straight segment between the placed
// points, which is how every bundled StateSpace interpolates position.
//
// Bad construction input throws std::invalid_argument.
class World {
 public:
  explicit World(std::size_t dim);

  void add_box(std::vector<double> low, std::vector<double> high);
  void add_sphere(std::vector<double> center, double radius);

  std::size_t dim() const;
  bool        is_valid(const State& s) const;
  bool        is_motion_valid(const State& a, const State& b) const;

  // FNV-1a over dim and every obstacle (kind + exact IEEE-754 bits) in
  // insertion order. Part of the digest contract: a layout change is a major bump.
  std::uint64_t hash() const;

 private:
  struct Box {
    std::vector<double> low, high;
  };
  struct Sphere {
    std::vector<double> center;
    double              radius;
  };

  std::size_t               dim_;
  std::vector<Box>          boxes_;
  std::vector<Sphere>       spheres_;
  std::vector<std::uint8_t> identity_;  // bytes hashed by hash(), appended per add
};

// Plans against `world`: params.env_hash is replaced by world.hash().
PlanResult solve(Planner& planner, const State& start, const State& goal,
                 const StateSpace& space, const World& world, PlannerParams params);

}  // namespace detplan
