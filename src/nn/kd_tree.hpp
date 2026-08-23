#pragma once

#include <detplan/state.hpp>
#include <cstddef>
#include <vector>

/*
 * Deterministic k-d tree for nearest-neighbour queries in R^n (Euclidean).
 *
 * Determinism contract:
 *  - Tree structure is a pure function of INSERTION ORDER. The caller controls
 *    that via the deterministic sampler, so the tree is reproducible.
 *  - Split axis cycles by depth: axis = depth % dim. Never data-dependent.
 *  - NN ties (exactly equal distance) are broken by ascending node_index,
 *    never by insertion recency or memory layout. (Determinism Rule #6.)
 *
 * Metric: L2 on linear axes; geodesic SO(2) on angular axes. Axes in
 * [angle_start_index, dim) are angles (period 2*pi, canonical interval
 * [-pi, pi)); their distance contribution uses the wrapped difference. Pruning:
 * on a linear split axis the single-axis difference underestimates the full
 * distance, so it is an admissible bound. On an *angular* split axis the cell is
 * circular and the "far" subtree can still hold a geodesically near point across
 * the +-pi seam; proving otherwise would need per-node cell bounds the tree does
 * not track, so far-pruning is disabled on angular levels (always recurse both).
 * This is correct (never over-prunes); it only costs the pruning speed-up on
 * those levels. Squared angular contributions are scaled by angular_weight so
 * the NN metric matches the space's weighted metric (weight 1.0 is exact).
 *
 * angle_start_index defaults to "none" -> all axes linear -> RealVectorSpace
 * behaviour is bit-identical to the pure-Euclidean tree.
 */

namespace detplan::nn {

class KdTree {
 public:
  struct Neighbour {
    std::size_t index;     // node_index assigned at insertion (== insertion order)
    double      distance;  // distance to the query (geodesic on angular axes)
  };

  // angle_start_index: first angular axis. Default == no angular axes.
  explicit KdTree(std::size_t dim,
                  std::size_t angle_start_index = static_cast<std::size_t>(-1),
                  double      angular_weight    = 1.0);

  // Insert a point; returns the node_index assigned
  std::size_t insert(const State& point);

  // Nearest neighbour
  bool nearest(const State& query, Neighbour& out) const;

  // All neighbours within Euclidean radius
  std::size_t within_radius(const State& query, double radius,
                            std::vector<Neighbour>& out) const;

  std::size_t size() const { return nodes_.size(); }
  bool        empty() const { return nodes_.empty(); }

 private:
  static constexpr std::size_t kNil = static_cast<std::size_t>(-1);

  struct Node {
    State       point;
    std::size_t left  = kNil;
    std::size_t right = kNil;
  };

  // Iterative depth-first search. `visit` sees (node_index, dist_sq) for every
  // non-pruned node; `bound_sq` returns the current prune threshold.
  template <typename Visit, typename BoundSq>
  void search(const State& query, Visit&& visit, BoundSq&& bound_sq) const;

  double dist_sq(const State& a, const State& b) const;

  std::size_t       dim_;
  std::size_t       angle_start_;  // axes >= this are angular (SO(2))
  double            angular_weight_;
  std::vector<Node> nodes_;  // nodes_[i].point has node_index i
  std::size_t       root_ = kNil;
};

}  // namespace detplan::nn
