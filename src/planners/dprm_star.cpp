#include <detplan/dprm_star.hpp>

#include "../nn/kd_tree.hpp"
#include "../sampling/halton.hpp"
#include "../hash/digest.hpp"

#include <algorithm>
#include <chrono>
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

// Literal (not M_PI): bit-identical everywhere, no -Wpedantic surprise.
constexpr double kPi = 3.14159265358979323846;

// Volume of the unit d-ball: zeta_d = pi^(d/2) / Gamma(d/2 + 1).
double unit_ball_volume(std::size_t dim) {
  const double half_d = static_cast<double>(dim) / 2.0;
  return std::pow(kPi, half_d) / std::tgamma(half_d + 1.0);
}

// PRM* connection radius, deterministic-sampling form.
//
//   gamma* = 2 * ( (1 + 1/d) * mu(X) / zeta_d )^(1/d)
//   r_n    = factor * gamma* * n^(-1/d)
double connection_radius(std::size_t n, std::size_t dim, const Bounds& bounds,
                         double factor) {
  double mu = 1.0;
  for (std::size_t i = 0; i < dim; ++i) {
    mu *= (bounds.high[i] - bounds.low[i]);
  }
  if (!(mu > 0.0)) return 0.0;  // degenerate / inverted bounds (also traps NaN)

  const double d = static_cast<double>(dim);
  const double gamma_star =
      2.0 * std::pow((1.0 + 1.0 / d) * mu / unit_ball_volume(dim), 1.0 / d);
  return factor * gamma_star * std::pow(static_cast<double>(n), -1.0 / d);
}

}  // namespace

PlanResult DPRMStar::solve(const State& start, const State& goal, const StateSpace& space,
                           const ValidityFn&       is_valid,
                           const MotionValidityFn& is_motion_valid,
                           const PlannerParams&    params) {
  const std::size_t dim       = space.dim();
  const std::size_t angle_idx = space.angle_start_index();

  PlanResult result;

  result.input_digest = hash::compute_input_digest(
      space.id(), start, goal, params.env_hash, params.seed, params.position_quantum,
      params.angle_quantum, angle_idx);

  // Time is measured into stats only, never branched on (Determinism Rule #5).
  const auto t0 = std::chrono::steady_clock::now();

  const auto finish = [&](Status status) -> PlanResult {
    result.status          = status;
    result.solution_digest = hash::compute_solution_digest(
        result.path, params.position_quantum, params.angle_quantum, angle_idx);
    result.stats.solve_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
            .count();
    return result;
  };

  if (dim == 0) return finish(Status::kInvalid);
  if (start.dim() != dim || goal.dim() != dim) return finish(Status::kInvalid);
  if (!is_valid(start) || !is_valid(goal)) return finish(Status::kInvalid);

  const Bounds bounds = space.bounds();

  // --- Milestones: start (0), goal (1), then collision-free Halton draws ---
  std::vector<State> milestones;
  milestones.reserve(params.max_samples + 2);
  milestones.push_back(start);
  milestones.push_back(goal);

  sampling::HaltonSampler sampler(params.seed, dim);
  std::vector<double>     u;  // reused [0,1)^d draw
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

  // --- Connection radius ---
  const double r_n = connection_radius(n, dim, bounds, params.connection_gamma);

  // --- Roadmap construction (radius-connect; sorted adjacency) ---
  nn::KdTree nn(dim, angle_idx, space.angular_weight());
  for (const State& m : milestones) nn.insert(m);

  std::vector<std::vector<Edge>>     adj(n);
  std::vector<nn::KdTree::Neighbour> hits;
  for (std::size_t i = 0; i < n; ++i) {
    nn.within_radius(milestones[i], r_n, hits);
    ++result.stats.nn_queries;
    for (const nn::KdTree::Neighbour& h : hits) {
      // Each unordered pair is evaluated once; the radius is symmetric and
      // is_motion_valid is assumed symmetric, so both directions share a check.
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

  if (parent[kGoal] == kNil) {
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

}  // namespace detplan
