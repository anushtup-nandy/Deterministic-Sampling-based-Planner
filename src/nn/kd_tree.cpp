#include "kd_tree.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace detplan::nn {

KdTree::KdTree(std::size_t dim) : dim_(dim) {}

double KdTree::dist_sq(const State& a, const State& b) const {
  // Fixed ascending-index accumulation order -> deterministic reduction.
  double sum = 0.0;
  for (std::size_t i = 0; i < dim_; ++i) {
    const double d = a.values[i] - b.values[i];
    sum += d * d;
  }
  return sum;
}

std::size_t KdTree::insert(const State& point) {
  const std::size_t new_index = nodes_.size();

  if (root_ == kNil) {
    nodes_.push_back(Node{point, kNil, kNil});
    root_ = new_index;
    return new_index;
  }

  // Walk by index (not reference) so push_back cannot invalidate mid-descent.
  std::size_t cur   = root_;
  std::size_t depth = 0;
  while (true) {
    const std::size_t axis = depth % dim_;
    const bool go_left = point.values[axis] < nodes_[cur].point.values[axis];
    const std::size_t child = go_left ? nodes_[cur].left : nodes_[cur].right;

    if (child == kNil) {
      nodes_.push_back(Node{point, kNil, kNil});
      if (go_left) nodes_[cur].left = new_index;
      else         nodes_[cur].right = new_index;
      return new_index;
    }
    cur = child;
    ++depth;
  }
}

void KdTree::search(std::size_t node, const State& query, std::size_t depth,
                    std::size_t& best_index, double& best_sq) const {
  if (node == kNil) return;

  const double d_sq = dist_sq(nodes_[node].point, query);
  if (d_sq < best_sq || (d_sq == best_sq && node < best_index)) {
    best_sq    = d_sq;
    best_index = node;
  }

  const std::size_t axis = depth % dim_;
  const double diff = query.values[axis] - nodes_[node].point.values[axis];

  const std::size_t near = (diff < 0.0) ? nodes_[node].left  : nodes_[node].right;
  const std::size_t far  = (diff < 0.0) ? nodes_[node].right : nodes_[node].left;

  search(near, query, depth + 1, best_index, best_sq);
  if (diff * diff <= best_sq) {
    search(far, query, depth + 1, best_index, best_sq);
  }
}

void KdTree::search_radius(std::size_t node, const State& query,
                           std::size_t depth, double radius_sq,
                           std::vector<Neighbour>& hits) const {
  if (node == kNil) return;

  const double d_sq = dist_sq(nodes_[node].point, query);
  if (d_sq <= radius_sq) {
    hits.push_back(Neighbour{node, d_sq});
  }

  const std::size_t axis = depth % dim_;
  const double diff = query.values[axis] - nodes_[node].point.values[axis];

  const std::size_t near = (diff < 0.0) ? nodes_[node].left  : nodes_[node].right;
  const std::size_t far  = (diff < 0.0) ? nodes_[node].right : nodes_[node].left;

  search_radius(near, query, depth + 1, radius_sq, hits);
  
  if (diff * diff <= radius_sq) {
    search_radius(far, query, depth + 1, radius_sq, hits);
  }
}

std::size_t KdTree::within_radius(const State& query, double radius,
                                  std::vector<Neighbour>& out) const {
  out.clear();
  if (root_ == kNil || radius < 0.0) return 0;

  const double radius_sq = radius * radius;
  search_radius(root_, query, 0, radius_sq, out);

  // Total order on (dist_sq, node_index);
  std::sort(out.begin(), out.end(),
            [](const Neighbour& a, const Neighbour& b) {
              if (a.distance != b.distance) return a.distance < b.distance;
              return a.index < b.index;
            });

  for (Neighbour& n : out) n.distance = std::sqrt(n.distance);
  return out.size();
}

bool KdTree::nearest(const State& query, Neighbour& out) const {
  if (root_ == kNil) return false;

  std::size_t best_index = kNil;
  double      best_sq    = std::numeric_limits<double>::infinity();
  search(root_, query, 0, best_index, best_sq);

  out.index    = best_index;
  out.distance = std::sqrt(best_sq);
  return true;
}

}
