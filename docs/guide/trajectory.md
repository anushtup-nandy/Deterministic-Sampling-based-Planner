# From waypoints to a trajectory

A plan is a list of waypoints joined by straight segments, and every segment
was collision-checked. A controller needs more than that: a position and a
velocity at every time step. `Trajectory` adds the timing.

## What it does

`Trajectory` moves along each straight segment and **stops at every
waypoint** (rest-to-rest). The robot never leaves the segments that were
checked, so the timed motion is exactly as collision-free as the plan.

Each segment uses the fastest speed profile allowed by per-joint limits
\( |\dot q_i| \le v_i \) and \( |\ddot q_i| \le a_i \). All joints move
together along \( q(s) = q_a + s\,(q_b - q_a) \), \( s \in [0, 1] \), so the
joint with the least slack sets the pace:

$$
\dot s_{\max} = \min_{i:\,\Delta_i \ne 0} \frac{v_i}{|\Delta_i|}, \qquad
\ddot s_{\max} = \min_{i:\,\Delta_i \ne 0} \frac{a_i}{|\Delta_i|}, \qquad
\Delta = q_b - q_a .
$$

The profile is trapezoidal (speed up, cruise, slow down) with duration
\( T = 1/\dot s_{\max} + \dot s_{\max}/\ddot s_{\max} \). If the segment is
too short to reach full speed (\( \dot s_{\max}^2 \ge \ddot s_{\max} \)), it is
triangular with \( T = 2/\sqrt{\ddot s_{\max}} \). A joint that does not move
in a segment does not slow it down. A repeated waypoint takes zero time.

Like the planners, it is deterministic: only `+ - * /` and `sqrt`.

`Trajectory` is for paths in \( \mathbb{R}^n \): arm joint space and point
robots in a `RealVectorSpace`. It does not handle SE(2) headings.

## C++

```cpp
#include <detplan/real_vector_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/shortcut.hpp>
#include <detplan/trajectory.hpp>
#include <detplan/world.hpp>

using namespace detplan;

RealVectorSpace space(Bounds{{0.0, 0.0}, {10.0, 10.0}});
World           world(2);
world.add_box({4.0, 4.0}, {6.0, 6.0});
PlannerParams params;
params.seed = 42;

RRTConnect planner;
const PlanResult r = solve(planner, State{{1.0, 1.0}}, State{{9.0, 9.0}}, space, world, params);
const MotionValidityFn motion = [&world](const State& a, const State& b) {
  return world.is_motion_valid(a, b);
};
const PlanResult short_path = shortcut(r, space, motion, params);  // 136 waypoints -> 3

const Trajectory traj(short_path.path, /*max_velocity=*/{1.0, 1.0},
                      /*max_acceleration=*/{0.5, 0.5});
for (double t = 0.0; t < traj.duration(); t += 0.01) {
  const State q  = traj.position(t);  // send to the controller at 100 Hz
  const State qd = traj.velocity(t);  // feed-forward velocity
}
// traj.duration() == 14.038 s
```

`position(t)` and `velocity(t)` clamp `t` to `[0, duration()]`.
`waypoint_times()` gives the time each waypoint is reached. The constructor
throws `std::invalid_argument` for an empty path, mismatched sizes, a
non-finite waypoint, or a limit that is not finite and positive.

Shortcut the path first. Every waypoint is a full stop, so 3 waypoints are
much faster to execute than 136.

## Python

```python
import detplan as dp

space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
world = dp.World(2)
world.add_box([4.0, 4.0], [6.0, 6.0])
params = dp.PlannerParams()
params.seed = 42

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]), space, world, params)
path = dp.shortcut(r, space, world.is_motion_valid, params).path

traj = dp.Trajectory(path, max_velocity=[1.0, 1.0], max_acceleration=[0.5, 0.5])
print(f"{traj.duration():.3f} s")  # 14.038 s
print(traj.waypoint_times())       # [0.0, 7.024..., 14.037...]
q, qd = traj.position(1.0), traj.velocity(1.0)
```

A bad argument raises `ValueError`.
[`examples/plan_arm_mujoco.py`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/plan_arm_mujoco.py)
times a 7-joint arm path this way.

## Non-stop motion: TOPP-RA or ruckig

Stopping at every waypoint is safe but slow on long paths. To pass through
waypoints without stopping, fit a smooth curve and time it with
[TOPP-RA](https://github.com/hungpham2511/toppra) (time-optimal under velocity
and acceleration limits) or [ruckig](https://github.com/pantor/ruckig)
(jerk-limited).

!!! warning "Re-check the smoothed path"
    A smooth curve through the waypoints cuts corners and bulges outside the
    straight segments the planner checked. Sample the timed curve densely and
    check every step with the same checker before you execute it:

    ```python
    dt = 0.01
    samples = [traj.position(k * dt) for k in range(int(traj.duration() / dt) + 1)]
    samples.append(traj.position(traj.duration()))
    assert all(world.is_motion_valid(a, b) for a, b in zip(samples, samples[1:]))
    ```

    Here `traj` is the `Trajectory` above. Use the smoothed curve's samples
    instead. Choose `dt` so that the curve stays within your safety margin
    between samples. If a step fails, add waypoints near it or fall back to
    `Trajectory`.

The smoothing step is deterministic only if that library is. detplan's
guarantee covers the waypoints and `Trajectory`.
