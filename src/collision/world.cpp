#include <detplan/world.hpp>

#include <detplan/shortcut.hpp>

#include "../hash/digest.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace detplan {
namespace {

constexpr std::uint64_t kBoxTag    = 1;
constexpr std::uint64_t kSphereTag = 2;

// Closed segment a + t(b - a), t in [0, 1], against a closed box (slab test).
bool segment_hits_box(const State& a, const State& b, const std::vector<double>& low,
                      const std::vector<double>& high) {
  double tmin = 0.0;
  double tmax = 1.0;
  for (std::size_t i = 0; i < low.size(); ++i) {
    const double d = b[i] - a[i];
    if (d == 0.0) {
      if (a[i] < low[i] || a[i] > high[i]) return false;
      continue;
    }
    double t1 = (low[i] - a[i]) / d;
    double t2 = (high[i] - a[i]) / d;
    if (t1 > t2) std::swap(t1, t2);
    tmin = std::max(tmin, t1);
    tmax = std::min(tmax, t2);
    if (tmin > tmax) return false;
  }
  return true;
}

// Closed segment against a closed ball, via the closest point on the segment.
bool segment_hits_sphere(const State& a, const State& b, const std::vector<double>& c,
                         double r) {
  double fd = 0.0;
  double dd = 0.0;
  for (std::size_t i = 0; i < c.size(); ++i) {
    const double d = b[i] - a[i];
    fd += (a[i] - c[i]) * d;
    dd += d * d;
  }
  const double t     = dd == 0.0 ? 0.0 : std::clamp(-fd / dd, 0.0, 1.0);
  double       dist2 = 0.0;
  for (std::size_t i = 0; i < c.size(); ++i) {
    const double e = a[i] - c[i] + t * (b[i] - a[i]);
    dist2 += e * e;
  }
  return dist2 <= r * r;
}

}  // namespace

World::World(std::size_t dim) : dim_(dim) {
  if (dim == 0) throw std::invalid_argument("World: dim must be >= 1");
  hash::append_le64(identity_, static_cast<std::uint64_t>(dim));
}

void World::add_box(std::vector<double> low, std::vector<double> high) {
  if (low.size() != dim_ || high.size() != dim_) {
    throw std::invalid_argument("World::add_box: corner dimension != world dim");
  }
  for (std::size_t i = 0; i < dim_; ++i) {
    if (!(low[i] <= high[i])) throw std::invalid_argument("World::add_box: low > high");
  }
  hash::append_le64(identity_, kBoxTag);
  for (const double v : low) hash::append_f64_bits(identity_, v);
  for (const double v : high) hash::append_f64_bits(identity_, v);
  boxes_.push_back({std::move(low), std::move(high)});
}

void World::add_sphere(std::vector<double> center, double radius) {
  if (center.size() != dim_) {
    throw std::invalid_argument("World::add_sphere: center dimension != world dim");
  }
  if (!(radius >= 0.0)) throw std::invalid_argument("World::add_sphere: radius < 0");
  hash::append_le64(identity_, kSphereTag);
  for (const double v : center) hash::append_f64_bits(identity_, v);
  hash::append_f64_bits(identity_, radius);
  spheres_.push_back({std::move(center), radius});
}

std::size_t World::dim() const {
  return dim_;
}

// A point is a zero-length segment: one collision path for both checks.
bool World::is_valid(const State& s) const {
  return is_motion_valid(s, s);
}

bool World::is_motion_valid(const State& a, const State& b) const {
  if (a.dim() < dim_ || b.dim() < dim_) return false;
  for (const Box& box : boxes_) {
    if (segment_hits_box(a, b, box.low, box.high)) return false;
  }
  for (const Sphere& sp : spheres_) {
    if (segment_hits_sphere(a, b, sp.center, sp.radius)) return false;
  }
  return true;
}

bool World::is_motion_valid(const StateSpace& space, const State& a,
                            const State& b) const {
  const std::vector<State> mid  = space.motion_polyline(a, b);
  const State*             prev = &a;
  for (const State& p : mid) {
    if (!is_motion_valid(*prev, p)) return false;
    prev = &p;
  }
  return is_motion_valid(*prev, b);
}

std::uint64_t World::hash() const {
  return hash::fnv1a(identity_);
}

PlanResult solve(Planner& planner, const State& start, const State& goal,
                 const StateSpace& space, const World& world, PlannerParams params) {
  params.env_hash = world.hash();
  return planner.solve(
      start, goal, space, [&world](const State& s) { return world.is_valid(s); },
      [&world, &space](const State& a, const State& b) {
        return world.is_motion_valid(space, a, b);
      },
      params);
}

PlanResult shortcut(const PlanResult& result, const StateSpace& space, const World& world,
                    const PlannerParams& params) {
  return shortcut(
      result, space,
      [&world, &space](const State& a, const State& b) {
        return world.is_motion_valid(space, a, b);
      },
      params);
}

}  // namespace detplan
