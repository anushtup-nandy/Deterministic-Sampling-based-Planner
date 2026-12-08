// Shortest Reeds-Shepp paths. The word formulas, their symmetries and the
// search order follow OMPL's ReedsSheppStateSpace.cpp (author: Mark Moll),
// which is distributed under this notice:
/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Rice University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Rice University nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include <detplan/reeds_shepp_space.hpp>

#include "angle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace detplan {
namespace {

// Nomenclature from Reeds & Shepp (1990), "Optimal paths for a car that goes
// both forwards and backwards". Lengths are in turning radii (radians of turn
// on an arc) and signed: negative means reversing.

constexpr double kHalfPi = 0.5 * kPi;
constexpr double kZero   = 10.0 * std::numeric_limits<double>::epsilon();

// fmod into [-pi, pi], as the formulas expect (wrap_angle maps +pi to -pi).
double mod2pi(double x) {
  const double v = std::fmod(x, kTwoPi);
  if (v < -kPi) return v + kTwoPi;
  if (v > kPi) return v - kTwoPi;
  return v;
}

void polar(double x, double y, double& r, double& theta) {
  r     = std::sqrt(x * x + y * y);
  theta = std::atan2(y, x);
}

void tau_omega(double u, double v, double xi, double eta, double phi, double& tau,
               double& omega) {
  const double delta = mod2pi(u - v);
  const double a     = std::sin(u) - std::sin(delta);
  const double b     = std::cos(u) - std::cos(delta) - 1.0;
  const double t1    = std::atan2(eta * a - xi * b, xi * a + eta * b);
  const double t2    = 2.0 * (std::cos(delta) - std::cos(v) - std::cos(u)) + 3.0;
  tau                = t2 < 0.0 ? mod2pi(t1 + kPi) : mod2pi(t1);
  omega              = mod2pi(tau - u + v - phi);
}

// Each formula solves one word for the goal pose (x, y, phi) in the start's
// frame, writing its segment lengths to (t, u, v); false if the word can't.

// 8.1: L+ S+ L+
bool lp_sp_lp(double x, double y, double phi, double& t, double& u, double& v) {
  polar(x - std::sin(phi), y - 1.0 + std::cos(phi), u, t);
  if (t < -kZero) return false;
  v = mod2pi(phi - t);
  return v >= -kZero;
}

// 8.2: L+ S+ R+
bool lp_sp_rp(double x, double y, double phi, double& t, double& u, double& v) {
  double r1 = 0.0;
  double t1 = 0.0;
  polar(x + std::sin(phi), y - 1.0 - std::cos(phi), r1, t1);
  const double r1_sq = r1 * r1;
  if (r1_sq < 4.0) return false;
  u = std::sqrt(r1_sq - 4.0);
  t = mod2pi(t1 + std::atan2(2.0, u));
  v = mod2pi(t - phi);
  return t >= -kZero && v >= -kZero;
}

// 8.3, with the paper's typo fixed: L+ R- L
bool lp_rm_l(double x, double y, double phi, double& t, double& u, double& v) {
  double r1    = 0.0;
  double theta = 0.0;
  polar(x - std::sin(phi), y - 1.0 + std::cos(phi), r1, theta);
  if (r1 > 4.0) return false;
  u = -2.0 * std::asin(0.25 * r1);
  t = mod2pi(theta + 0.5 * u + kPi);
  v = mod2pi(phi - t + u);
  return t >= -kZero && u <= kZero;
}

// 8.7: L+ R+ L- R-, middle arcs of equal length
bool lp_rup_lum_rm(double x, double y, double phi, double& t, double& u, double& v) {
  const double xi  = x + std::sin(phi);
  const double eta = y - 1.0 - std::cos(phi);
  const double rho = 0.25 * (2.0 + std::sqrt(xi * xi + eta * eta));
  if (rho > 1.0) return false;
  u = std::acos(rho);
  tau_omega(u, -u, xi, eta, phi, t, v);
  return t >= -kZero && v <= kZero;
}

// 8.8: L+ R- L- R+, middle arcs of equal length
bool lp_rum_lum_rp(double x, double y, double phi, double& t, double& u, double& v) {
  const double xi  = x + std::sin(phi);
  const double eta = y - 1.0 - std::cos(phi);
  const double rho = (20.0 - xi * xi - eta * eta) / 16.0;
  if (rho < 0.0 || rho > 1.0) return false;
  u = -std::acos(rho);
  if (u < -kHalfPi) return false;
  tau_omega(u, u, xi, eta, phi, t, v);
  return t >= -kZero && v >= -kZero;
}

// 8.9: L+ R-(pi/2) S- L-
bool lp_rm_sm_lm(double x, double y, double phi, double& t, double& u, double& v) {
  double rho   = 0.0;
  double theta = 0.0;
  polar(x - std::sin(phi), y - 1.0 + std::cos(phi), rho, theta);
  if (rho < 2.0) return false;
  const double r = std::sqrt(rho * rho - 4.0);
  u              = 2.0 - r;
  t              = mod2pi(theta + std::atan2(r, -2.0));
  v              = mod2pi(phi - kHalfPi - t);
  return t >= -kZero && u <= kZero && v <= kZero;
}

// 8.10: L+ R-(pi/2) S- R-
bool lp_rm_sm_rm(double x, double y, double phi, double& t, double& u, double& v) {
  const double xi    = x + std::sin(phi);
  const double eta   = y - 1.0 - std::cos(phi);
  double       rho   = 0.0;
  double       theta = 0.0;
  polar(-eta, xi, rho, theta);
  if (rho < 2.0) return false;
  t = theta;
  u = 2.0 - rho;
  v = mod2pi(t + kHalfPi - phi);
  return t >= -kZero && u <= kZero && v <= kZero;
}

// 8.11, with the paper's typo fixed: L+ R-(pi/2) S- L-(pi/2) R+
bool lp_rm_slm_rp(double x, double y, double phi, double& t, double& u, double& v) {
  const double xi    = x + std::sin(phi);
  const double eta   = y - 1.0 - std::cos(phi);
  double       rho   = 0.0;
  double       theta = 0.0;
  polar(xi, eta, rho, theta);
  if (rho < 2.0) return false;
  u = 4.0 - std::sqrt(rho * rho - 4.0);
  if (u > kZero) return false;
  t = mod2pi(std::atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta));
  v = mod2pi(t - phi);
  return t >= -kZero && v >= -kZero;
}

enum class Seg : std::uint8_t { kNone, kLeft, kRight, kStraight };
constexpr Seg kL = Seg::kLeft;
constexpr Seg kR = Seg::kRight;
constexpr Seg kS = Seg::kStraight;
constexpr Seg kN = Seg::kNone;

// OMPL's word table; the indices below refer to it.
constexpr std::array<std::array<Seg, 5>, 18> kWords = {{
    {{kL, kR, kL, kN, kN}},  // 0
    {{kR, kL, kR, kN, kN}},  // 1
    {{kL, kR, kL, kR, kN}},  // 2
    {{kR, kL, kR, kL, kN}},  // 3
    {{kL, kR, kS, kL, kN}},  // 4
    {{kR, kL, kS, kR, kN}},  // 5
    {{kL, kS, kR, kL, kN}},  // 6
    {{kR, kS, kL, kR, kN}},  // 7
    {{kL, kR, kS, kR, kN}},  // 8
    {{kR, kL, kS, kL, kN}},  // 9
    {{kR, kS, kR, kL, kN}},  // 10
    {{kL, kS, kL, kR, kN}},  // 11
    {{kL, kS, kR, kN, kN}},  // 12
    {{kR, kS, kL, kN, kN}},  // 13
    {{kL, kS, kL, kN, kN}},  // 14
    {{kR, kS, kR, kN, kN}},  // 15
    {{kL, kR, kS, kL, kR}},  // 16
    {{kR, kL, kS, kR, kL}},  // 17
}};

using Lengths = std::array<double, 5>;

struct Path {
  std::size_t word  = 0;
  Lengths     len   = {};
  double      total = std::numeric_limits<double>::infinity();  // sum of |len|
};

using Formula = bool (*)(double x, double y, double phi, double& t, double& u, double& v);
using ToLengths = Lengths (*)(double t, double u, double v);

// Tries `formula` on (x, y, phi) and its three symmetric images: timeflip
// (driving the word backwards) negates every length, reflect (swapping left and
// right) turns `word` into `mirror`. Keeps the first strictly shorter path, in
// OMPL's order. `lengths` maps the formula's (t, u, v) to the word's segments.
void search(Formula formula, ToLengths lengths, std::size_t word, std::size_t mirror,
            double x, double y, double phi, Path& best) {
  const auto consider = [&best](std::size_t w, Lengths len, bool timeflip) {
    double total = 0.0;
    for (double& l : len) {
      if (timeflip) l = -l;
      total += std::fabs(l);
    }
    // Different words often tie for shortest. Treating lengths within 1e-10
    // as equal keeps the first word found, so 1-ulp differences between
    // platforms' sin/cos/atan2/asin/acos don't flip the choice.
    if (best.total - total > 1e-10 * total) best = Path{w, len, total};
  };
  double t = 0.0;
  double u = 0.0;
  double v = 0.0;
  if (formula(x, y, phi, t, u, v)) consider(word, lengths(t, u, v), false);
  if (formula(-x, y, -phi, t, u, v)) consider(word, lengths(t, u, v), true);
  if (formula(x, -y, -phi, t, u, v)) consider(mirror, lengths(t, u, v), false);
  if (formula(-x, -y, phi, t, u, v)) consider(mirror, lengths(t, u, v), true);
}

// Shortest path to the goal pose (x, y, phi) in the start's frame, in turning radii.
Path shortest(double x, double y, double phi) {
  const auto tuv = [](double t, double u, double v) {
    return Lengths{t, u, v, 0.0, 0.0};
  };
  const auto vut = [](double t, double u, double v) {
    return Lengths{v, u, t, 0.0, 0.0};
  };
  const auto ccsc = [](double t, double u, double v) {
    return Lengths{t, -kHalfPi, u, v, 0.0};
  };
  const auto ccsc_bk = [](double t, double u, double v) {
    return Lengths{v, u, -kHalfPi, t, 0.0};
  };
  // "Backwards": the same words solved from the goal to the start, then reversed.
  const double xb = x * std::cos(phi) + y * std::sin(phi);
  const double yb = x * std::sin(phi) - y * std::cos(phi);

  Path best;
  search(lp_sp_lp, tuv, 14, 15, x, y, phi, best);  // CSC
  search(lp_sp_rp, tuv, 12, 13, x, y, phi, best);
  search(lp_rm_l, tuv, 0, 1, x, y, phi, best);  // CCC
  search(lp_rm_l, vut, 0, 1, xb, yb, phi, best);
  search(  // CCCC
      lp_rup_lum_rm,
      [](double t, double u, double v) { return Lengths{t, u, -u, v, 0.0}; }, 2, 3, x, y,
      phi, best);
  search(
      lp_rum_lum_rp,
      [](double t, double u, double v) { return Lengths{t, u, u, v, 0.0}; }, 2, 3, x, y,
      phi, best);
  search(lp_rm_sm_lm, ccsc, 4, 5, x, y, phi, best);  // CCSC
  search(lp_rm_sm_rm, ccsc, 8, 9, x, y, phi, best);
  search(lp_rm_sm_lm, ccsc_bk, 6, 7, xb, yb, phi, best);
  search(lp_rm_sm_rm, ccsc_bk, 10, 11, xb, yb, phi, best);
  search(  // CCSCC
      lp_rm_slm_rp,
      [](double t, double u, double v) { return Lengths{t, -kHalfPi, u, -kHalfPi, v}; },
      16, 17, x, y, phi, best);
  return best;
}

// Solving (a, b) and (b, a) separately can round or break ties differently, so
// both orders solve from the lexicographically smaller state.
bool reversed(const State& a, const State& b) {
  return b.values < a.values;
}

Path solve(const State& from, const State& to, double r) {
  const double dx = to[0] - from[0];
  const double dy = to[1] - from[1];
  const double c  = std::cos(from[2]);
  const double s  = std::sin(from[2]);
  return shortest((c * dx + s * dy) / r, (-s * dx + c * dy) / r, to[2] - from[2]);
}

// The pose `s` turning radii along `p` from `from`.
State pose_at(const State& from, const Path& p, double s, double r) {
  double x   = 0.0;
  double y   = 0.0;
  double phi = from[2];
  for (std::size_t i = 0; i < 5 && s > 0.0; ++i) {
    double v = 0.0;
    if (p.len[i] < 0.0) {
      v = std::max(-s, p.len[i]);
      s += v;
    } else {
      v = std::min(s, p.len[i]);
      s -= v;
    }
    switch (kWords[p.word][i]) {
      case Seg::kLeft:
        x += std::sin(phi + v) - std::sin(phi);
        y += -std::cos(phi + v) + std::cos(phi);
        phi += v;
        break;
      case Seg::kRight:
        x += -std::sin(phi - v) + std::sin(phi);
        y += std::cos(phi - v) - std::cos(phi);
        phi -= v;
        break;
      case Seg::kStraight:
        x += v * std::cos(phi);
        y += v * std::sin(phi);
        break;
      case Seg::kNone:
        break;
    }
  }
  return State{{from[0] + r * x, from[1] + r * y, wrap_angle(phi)}};
}

}  // namespace

ReedsSheppSpace::ReedsSheppSpace(Bounds bounds, double turning_radius,
                                 double chord_tolerance)
    : bounds_(std::move(bounds)), radius_(turning_radius), chord_angle_(0.0) {
  if (bounds_.low.size() != 3 || bounds_.high.size() != 3) {
    throw std::invalid_argument("ReedsSheppSpace: bounds must have size 3");
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(bounds_.low[i]) || !std::isfinite(bounds_.high[i]) ||
        !(bounds_.low[i] < bounds_.high[i])) {
      throw std::invalid_argument(
          "ReedsSheppSpace: bounds must be finite with low < high");
    }
  }
  if (!std::isfinite(radius_) || !(radius_ > 0.0)) {
    throw std::invalid_argument("ReedsSheppSpace: turning radius must be finite and > 0");
  }
  if (!(chord_tolerance > 0.0 && chord_tolerance < radius_)) {
    throw std::invalid_argument("ReedsSheppSpace: chord tolerance must be in (0, r)");
  }
  // A chord across an arc turning by angle a deviates r (1 - cos(a / 2)) from it.
  chord_angle_ = 2.0 * std::acos(1.0 - chord_tolerance / radius_);
}

std::size_t ReedsSheppSpace::dim() const {
  return 3;
}

Bounds ReedsSheppSpace::bounds() const {
  return bounds_;
}

double ReedsSheppSpace::distance(const State& a, const State& b) const {
  const Path p = reversed(a, b) ? solve(b, a, radius_) : solve(a, b, radius_);
  return radius_ * p.total;
}

State ReedsSheppSpace::interpolate(const State& a, const State& b, double t) const {
  if (t <= 0.0) return a;
  if (t >= 1.0) return b;
  const bool   flip = reversed(a, b);
  const State& from = flip ? b : a;
  const Path   p    = solve(from, flip ? a : b, radius_);
  return pose_at(from, p, (flip ? 1.0 - t : t) * p.total, radius_);
}

void ReedsSheppSpace::enforce_bounds(State& s) const {
  s.values[0] = std::max(bounds_.low[0], std::min(bounds_.high[0], s.values[0]));
  s.values[1] = std::max(bounds_.low[1], std::min(bounds_.high[1], s.values[1]));
  s.values[2] = wrap_angle(s.values[2]);  // SO(2) is periodic: wrap, never clamp.
}

std::uint64_t ReedsSheppSpace::id() const {
  return 0x0003;
}

std::size_t ReedsSheppSpace::angle_start_index() const {
  return 2;
}

double ReedsSheppSpace::angular_weight() const {
  return radius_ * radius_;
}

std::vector<State> ReedsSheppSpace::motion_polyline(const State& a,
                                                    const State& b) const {
  const bool   flip = reversed(a, b);
  const State& from = flip ? b : a;
  const Path   p    = solve(from, flip ? a : b, radius_);

  // Vertices at every segment end (cusps included); arcs are split further so
  // that no chord turns more than chord_angle_. Straight segments are exact.
  std::vector<State> out;
  double             done = 0.0;
  for (std::size_t i = 0; i < 5; ++i) {
    const double len = std::fabs(p.len[i]);
    if (len == 0.0) continue;
    const std::size_t n = kWords[p.word][i] == Seg::kStraight
                              ? 1
                              : static_cast<std::size_t>(std::ceil(len / chord_angle_));
    for (std::size_t k = 1; k <= n; ++k) {
      out.push_back(
          pose_at(from, p, done + len * (static_cast<double>(k) / static_cast<double>(n)),
                  radius_));
    }
    done += len;
  }
  if (!out.empty()) out.pop_back();  // the last vertex is the end of the motion
  if (flip) std::reverse(out.begin(), out.end());
  return out;
}

}  // namespace detplan
