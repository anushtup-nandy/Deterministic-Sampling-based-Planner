#include "kd_tree.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace detplan::nn {
namespace {

// Literal (not M_PI): bit-identical everywhere, no -Wpedantic surprise.
constexpr double kPi    = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;

// Wrap a signed difference to [-pi, pi). std::fmod is exact (IEEE remainder),
// so this is bit-stable and matches SE2Space's metric.
double wrap_diff(double d) {
  double r = std::fmod(d + kPi, kTwoPi);  // (-2pi, 2pi)
  if (r < 0.0) r += kTwoPi;               // [0, 2pi)
  return r - kPi;                         // [-pi, pi)
}

}  // namespace

KdTree::KdTree(std::size_t dim, std::size_t angle_start_index, double angular_weight)
    : dim_(dim), angle_start_(angle_start_index), angular_weight_(angular_weight) {}

double KdTree::dist_sq(const State& a, const State& b) const {
  // Fixed ascending-index accumulation order -> deterministic reduction.
  double sum = 0.0;
  for (std::size_t i = 0; i < dim_; ++i) {
    double d = a.values[i] - b.values[i];
    if (i >= angle_start_) {
      d = wrap_diff(d);  // geodesic on SO(2) axes
      sum += angular_weight_ * (d * d);
    } else {
      sum += d * d;
    }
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
    const std::size_t axis    = depth % dim_;
    const bool        go_left = point.values[axis] < nodes_[cur].point.values[axis];
    const std::size_t child   = go_left ? nodes_[cur].left : nodes_[cur].right;

    if (child == kNil) {
      nodes_.push_back(Node{point, kNil, kNil});
      if (go_left)
        nodes_[cur].left = new_index;
      else
        nodes_[cur].right = new_index;
      return new_index;
    }
    cur = child;
    ++depth;
  }
}

// Iterative depth-first traversal, explicit stack (no recursion -> no stack
// overflow on degenerate insert order). LIFO with far pushed before near
// reproduces the recursive visit order exactly; a far child's single-plane
// bound (diff^2 on linear split axes; angular axes never prune) is re-checked
// against the CURRENT threshold when popped, i.e. after the near subtree.
template <typename Visit, typename BoundSq>
void KdTree::search(const State& query, Visit&& visit, BoundSq&& bound_sq) const {
  struct Todo {
    std::size_t node;
    std::size_t depth;
    double      bound;  // prune iff bound > bound_sq() at pop time
  };
  std::vector<Todo> stack;
  stack.push_back({root_, 0, 0.0});

  while (!stack.empty()) {
    const Todo t = stack.back();
    stack.pop_back();
    if (t.node == kNil || t.bound > bound_sq()) continue;

    visit(t.node, dist_sq(nodes_[t.node].point, query));

    const std::size_t axis = t.depth % dim_;
    const double      diff = query.values[axis] - nodes_[t.node].point.values[axis];

    const std::size_t near = (diff < 0.0) ? nodes_[t.node].left : nodes_[t.node].right;
    const std::size_t far  = (diff < 0.0) ? nodes_[t.node].right : nodes_[t.node].left;

    stack.push_back({far, t.depth + 1, (axis >= angle_start_) ? 0.0 : diff * diff});
    stack.push_back({near, t.depth + 1, 0.0});
  }
}

std::size_t KdTree::within_radius(const State& query, double radius,
                                  std::vector<Neighbour>& out) const {
  out.clear();
  if (root_ == kNil || radius < 0.0) return 0;

  const double radius_sq = radius * radius;
  search(
      query,
      [&](std::size_t node, double d_sq) {
        if (d_sq <= radius_sq) out.push_back(Neighbour{node, d_sq});
      },
      [&] { return radius_sq; });

  // Total order on (dist_sq, node_index);
  std::sort(out.begin(), out.end(), [](const Neighbour& a, const Neighbour& b) {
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
  search(
      query,
      [&](std::size_t node, double d_sq) {
        if (d_sq < best_sq || (d_sq == best_sq && node < best_index)) {
          best_sq    = d_sq;
          best_index = node;
        }
      },
      [&] { return best_sq; });

  out.index    = best_index;
  out.distance = std::sqrt(best_sq);
  return true;
}

}  // namespace detplan::nn
