#include "dprm_star.hpp"

#include "../nn/kd_tree.hpp"
#include "../sampling/halton.hpp"
#include "../hash/digest.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

namespace detplan {
namespace {

constexpr std::size_t kNil = static_cast<std::size_t>(-1);

struct Edge {
  std::size_t to;
  double      cost;
};

// Dijkstra frontier item. Ordered by the TOTAL order (cost, node)
struct QItem {
  double      cost;
  std::size_t node;
};

// A deterministic min-heap.
struct QGreater {
  bool operator()(const QItem& a, const QItem& b) const {
    if (a.cost != b.cost) return a.cost > b.cost;
    return a.node > b.node;
  }
};

} // namespace

PlanResult DPRMStar::solve(
    const State&            start,
    const State&            goal,
    const StateSpace&       space,
    const ValidityFn&       is_valid,
    const MotionValidityFn& is_motion_valid,
    const PlannerParams&    params) {
  const std::size_t dim = space.dim();

  PlanResult result;

  result.input_digest = hash::compute_input_digest(
      space.id(), start, goal, /*env_hash=*/0, params.seed,
      params.position_quantum, params.angle_quantum, dim);

  const auto finish = [&](Status status) -> PlanResult {
    result.status = status;
    result.solution_digest = hash::compute_solution_digest(
        result.path, params.position_quantum, params.angle_quantum, dim);
    return result;
  };

  if (dim == 0) return finish(Status::kInvalid);
  if (!is_valid(start) || !is_valid(goal)) return finish(Status::kInvalid);

  const Bounds bounds = space.bounds();

  // ---  start (0), goal (1), then collision-free Halton draws ---
  std::vector<State> milestones;
  milestones.reserve(params.max_samples + 2);
  milestones.push_back(start);
  milestones.push_back(goal);

  sampling::HaltonSampler sampler(params.seed, dim);
  std::vector<double> u;  // reused [0,1)^d draw
  for (std::size_t k = 0; k < params.max_samples; ++k) {
    sampler.next(u);
    ++result.stats.samples_drawn;

    State s;
    s.values.resize(dim);
    for (std::size_t i = 0; i < dim; ++i) {
      // Affine map [0,1) -> [low, high). Only + and *: T2-friendly.
      s.values[i] = bounds.low[i] + u[i] * (bounds.high[i] - bounds.low[i]);
    }

    ++result.stats.collision_checks;
    if (is_valid(s)) milestones.push_back(std::move(s));
  }

  const std::size_t n = milestones.size();

  // --- Connection radius r_n = gamma * n^(-1/d) (low-dispersion bound) ---
  const double r_n = params.connection_gamma *
                     std::pow(static_cast<double>(n),
                              -1.0 / static_cast<double>(dim));

  // --- 3Roadmap construction ---
  nn::KdTree nn(dim);
  for (const State& m : milestones) nn.insert(m);

  std::vector<std::vector<Edge>> adj(n);
  std::vector<nn::KdTree::Neighbour> hits;
  for (std::size_t i = 0; i < n; ++i) {
    nn.within_radius(milestones[i], r_n, hits);
    for (const nn::KdTree::Neighbour& h : hits) {
      if (h.index <= i) continue;
      ++result.stats.collision_checks;
      if (!is_motion_valid(milestones[i], milestones[h.index])) continue;
      adj[i].push_back({h.index, h.distance});
      adj[h.index].push_back({i, h.distance});
    }
  }
  for (auto& list : adj) {
    std::sort(list.begin(), list.end(),
              [](const Edge& a, const Edge& b) { return a.to < b.to; });
  }

  result.stats.nodes_in_tree = n;

  // --- Dijkstra query ---
  constexpr std::size_t kStart = 0;
  constexpr std::size_t kGoal  = 1;

  std::vector<double>      dist(n, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(n, kNil);
  std::priority_queue<QItem, std::vector<QItem>, QGreater> frontier;

  dist[kStart] = 0.0;
  frontier.push({0.0, kStart});

  while (!frontier.empty()) {
    const QItem cur = frontier.top();
    frontier.pop();
    ++result.stats.nn_queries;

    if (cur.cost > dist[cur.node]) continue;  // stale entry
    if (cur.node == kGoal) break;             // settled the goal

    for (const Edge& e : adj[cur.node]) {
      const double cand = dist[cur.node] + e.cost;
      if (cand < dist[e.to]) {
        dist[e.to]   = cand;
        parent[e.to] = cur.node;
        frontier.push({cand, e.to});
      }
    }
  }

  if (parent[kGoal] == kNil && kGoal != kStart) {
    return finish(Status::kTimeout);  // goal unreachable within sample budget
  }

  // Reconstruct goal -> start via parent links, then reverse to start -> goal.
  std::vector<State> rev;
  for (std::size_t i = kGoal; i != kNil; i = parent[i]) {
    rev.push_back(milestones[i]);
    if (i == kStart) break;
  }
  std::reverse(rev.begin(), rev.end());
  result.path = std::move(rev);
  result.cost = dist[kGoal];

  return finish(Status::kSolved);
}

}
