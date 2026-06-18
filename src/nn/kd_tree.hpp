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
 * Metric: L2. The pruning bound uses a single-axis difference, which
 * underestimates the full distance for Euclidean space -> admissible for
 * RealVectorSpace.
 */

namespace detplan::nn {

class KdTree {
public:
  struct Neighbour {
    std::size_t index;     // node_index assigned at insertion (== insertion order)
    double      distance;  // L2 distance to the query
  };

  explicit KdTree(std::size_t dim);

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

  // Recursive NN search
  void search(std::size_t node, const State& query, std::size_t depth,
              std::size_t& best_index, double& best_sq) const;

  // Recursive radius search
  void search_radius(std::size_t node, const State& query, std::size_t depth,
                     double radius_sq,
                     std::vector<Neighbour>& hits) const;

  double dist_sq(const State& a, const State& b) const;

  std::size_t       dim_;
  std::vector<Node> nodes_;     // nodes_[i].point has node_index i
  std::size_t       root_ = kNil;
};

} // namespace detplan::nn
