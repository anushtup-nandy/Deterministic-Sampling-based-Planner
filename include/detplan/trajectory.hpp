#pragma once

#include <detplan/state.hpp>

#include <cstddef>
#include <vector>

namespace detplan {

// Rest-to-rest timing along the straight segments of an R^n path (arm joint
// space, point robots). The motion stops at every waypoint, so it never leaves
// the collision-checked segments. Each segment is time-optimal under
// |v_i| <= max_velocity[i] and |a_i| <= max_acceleration[i]: trapezoidal speed,
// triangular when the segment is too short to reach full speed.
// Throws std::invalid_argument on an empty path, a waypoint or limit whose size
// differs from max_velocity.size(), a non-finite waypoint, or a limit that is
// not finite and > 0.
class Trajectory {
 public:
  Trajectory(std::vector<State> path, std::vector<double> max_velocity,
             std::vector<double> max_acceleration);

  double duration() const;
  // When each waypoint is reached: front() == 0, back() == duration().
  const std::vector<double>& waypoint_times() const;
  // t is clamped to [0, duration()].
  State position(double t) const;
  State velocity(double t) const;

 private:
  // Progress s in [0, 1] along one segment: accelerate, cruise, decelerate.
  struct Segment {
    double accel;     // d^2s/dt^2 while speeding up and slowing down
    double peak;      // ds/dt while cruising
    double t_accel;   // time spent speeding up (and slowing down)
    double duration;  // 0 for a zero-length segment
  };
  struct Progress {
    std::size_t segment;
    double      s;
    double      rate;  // ds/dt
  };
  Progress progress(double t) const;

  std::vector<State>   path_;
  std::vector<Segment> segments_;
  std::vector<double>  times_;
};

}  // namespace detplan
