#include <detplan/rrt_connect.hpp>

#include "../nn/kd_tree.hpp"
#include "../prng/portable_mt19937.hpp"
#include "../prng/uniform_real.hpp"
#include "../hash/digest.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace detplan {
namespace {

constexpr std::size_t kNil = static_cast<std::size_t>(-1);

enum class ExtendResult : std::uint8_t { kReached, kAdvanced, kTrapped };

struct Tree {
  nn::KdTree               nn;
  std::vector<State>       verts;
  std::vector<std::size_t> parent;

  Tree(std::size_t dim, std::size_t angle_start, double angle_weight)
      : nn(dim, angle_start, angle_weight) {}

  std::size_t add(const State& s, std::size_t par) {
    const std::size_t idx = nn.insert(s);  // == verts.size() before push
    verts.push_back(s);
    parent.push_back(par);
    return idx;
  }
};

// Walk parent links from `idx` to the root: returns [leaf .. root].
std::vector<State> walk_to_root(const Tree& t, std::size_t idx) {
  std::vector<State> chain;
  for (std::size_t i = idx; i != kNil; i = t.parent[i]) {
    chain.push_back(t.verts[i]);
  }
  return chain;
}

}  // namespace

PlanResult RRTConnect::solve(const State& start, const State& goal,
                             const StateSpace& space, const ValidityFn& is_valid,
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

  // Reject degenerate / mismatched inputs before any State indexing
  if (dim == 0) return finish(Status::kInvalid);
  if (start.dim() != dim || goal.dim() != dim) return finish(Status::kInvalid);
  if (params.step_size <= 0.0) return finish(Status::kInvalid);
  if (!is_valid(start) || !is_valid(goal)) return finish(Status::kInvalid);

  const Bounds          bounds = space.bounds();
  prng::PortableMT19937 engine(params.seed);

  // --- deterministic local operations (capture immutable context + stats) ---
  const auto sample = [&]() -> State {
    ++result.stats.samples_drawn;
    if (prng::uniform_real(engine) < params.goal_bias) return goal;
    State s;
    s.values.resize(dim);
    for (std::size_t i = 0; i < dim; ++i) {
      s.values[i] = prng::uniform_real_range(engine, bounds.low[i], bounds.high[i]);
    }
    return s;
  };

  // Move at most step_size from `from` toward `to`. reached == landed on `to`.
  const auto steer = [&](const State& from, const State& to, bool& reached) -> State {
    const double d = space.distance(from, to);
    if (d <= params.step_size) {  // also covers d == 0 -> no divide-by-zero
      reached = true;
      return to;
    }
    reached = false;
    return space.interpolate(from, to, params.step_size / d);
  };

  // Step `tree` from node `from` toward q. On success records the new node index.
  const auto step = [&](Tree& tree, std::size_t from, const State& q,
                        std::size_t& out_index) -> ExtendResult {
    const State& q_near  = tree.verts[from];
    bool         reached = false;
    const State  q_new   = steer(q_near, q, reached);

    ++result.stats.collision_checks;
    if (!is_motion_valid(q_near, q_new)) return ExtendResult::kTrapped;
    ++result.stats.collision_checks;
    if (!is_valid(q_new)) return ExtendResult::kTrapped;
    out_index = tree.add(q_new, from);
    return reached ? ExtendResult::kReached : ExtendResult::kAdvanced;
  };

  // Extend `tree` one step toward q from its nearest node.
  const auto extend = [&](Tree& tree, const State& q,
                          std::size_t& out_index) -> ExtendResult {
    nn::KdTree::Neighbour near{};
    if (!tree.nn.nearest(q, near)) return ExtendResult::kTrapped;
    ++result.stats.nn_queries;
    return step(tree, near.index, q, out_index);
  };

  // Extend toward q, then keep stepping from the newest node until q is reached
  // or a step is blocked. Each step cuts space.distance to q by step_size, so
  // this ends even where the nearest-neighbour metric is only a heuristic for
  // that distance (Reeds-Shepp: re-querying the nearest node could return the
  // same node forever). Where the two agree, the newest node is the nearest.
  const auto connect = [&](Tree& tree, const State& q,
                           std::size_t& out_index) -> ExtendResult {
    ExtendResult s = extend(tree, q, out_index);
    while (s == ExtendResult::kAdvanced) s = step(tree, out_index, q, out_index);
    return s;
  };

  // --- bidirectional growth ---
  Tree start_tree(dim, angle_idx, space.angular_weight());
  Tree goal_tree(dim, angle_idx, space.angular_weight());
  start_tree.add(start, kNil);
  goal_tree.add(goal, kNil);

  Tree* Ta            = &start_tree;
  Tree* Tb            = &goal_tree;
  bool  grow_is_start = true;

  while (result.stats.samples_drawn < params.max_samples) {
    const State q_rand = sample();

    std::size_t idx_a = kNil;
    if (extend(*Ta, q_rand, idx_a) != ExtendResult::kTrapped) {
      const State q_new = Ta->verts[idx_a];
      std::size_t idx_b = kNil;
      if (connect(*Tb, q_new, idx_b) == ExtendResult::kReached) {
        // Connection. Resolve which physical tree is start vs goal.
        const Tree&       s_tree = grow_is_start ? *Ta : *Tb;
        const Tree&       g_tree = grow_is_start ? *Tb : *Ta;
        const std::size_t s_idx  = grow_is_start ? idx_a : idx_b;
        const std::size_t g_idx  = grow_is_start ? idx_b : idx_a;

        std::vector<State>       s_chain = walk_to_root(s_tree, s_idx);  // meeting->start
        const std::vector<State> g_chain = walk_to_root(g_tree, g_idx);  // meeting->goal

        std::reverse(s_chain.begin(), s_chain.end());  // start->meeting
        result.path = std::move(s_chain);
        // g_chain[0] is the meeting config
        for (std::size_t i = 1; i < g_chain.size(); ++i) {
          result.path.push_back(g_chain[i]);
        }

        double cost = 0.0;
        for (std::size_t i = 1; i < result.path.size(); ++i) {
          cost += space.distance(result.path[i - 1], result.path[i]);
        }
        result.cost                = cost;
        result.stats.nodes_in_tree = start_tree.verts.size() + goal_tree.verts.size();
        return finish(Status::kSolved);
      }
    }

    std::swap(Ta, Tb);
    grow_is_start = !grow_is_start;
  }

  result.stats.nodes_in_tree = start_tree.verts.size() + goal_tree.verts.size();
  return finish(Status::kTimeout);
}

}  // namespace detplan
