"""Plan a 7-joint arm around a pillar with detplan, using MuJoCo as the collision checker.

Every joint has finite limits, so the configuration space is a box in R^7 and
RealVectorSpace models it directly. MuJoCo answers "is this configuration in
collision"; detplan plans, shortcuts and times the path, and the digests are
identical on every run.

Run (bindings built with -DDETPLAN_BUILD_BINDINGS=ON, `pip install mujoco`):
    PYTHONPATH=build-extras/bindings python examples/plan_arm_mujoco.py
Render the timed motion to a GIF (also `pip install pillow`):
    PYTHONPATH=build-extras/bindings python examples/plan_arm_mujoco.py arm.gif
"""

from __future__ import annotations

import math
import sys
from typing import Final

import detplan as dp
import mujoco

# Capsule arm, alternating yaw/pitch joints, and a pillar in front of the base.
ARM_XML: Final = """
<mujoco model="arm7">
  <compiler angle="radian"/>
  <default>
    <joint type="hinge"/>
    <geom type="capsule" size="0.035" rgba="0.3 0.45 0.65 1"/>
  </default>
  <visual>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="flat" width="8" height="8" rgb1="0.93 0.94 0.96"
             rgb2="0.93 0.94 0.96"/>
    <texture name="grid" type="2d" builtin="checker" width="256" height="256"
             rgb1="0.82 0.84 0.87" rgb2="0.74 0.77 0.8"/>
    <material name="grid" texture="grid" texrepeat="6 6"/>
  </asset>
  <worldbody>
    <light pos="0.5 -0.5 2" dir="-0.2 0.2 -1"/>
    <!-- Visual only: contype/conaffinity 0 keep the floor out of collision checks. -->
    <geom name="floor" type="plane" size="1.2 1.2 0.01" material="grid" rgba="1 1 1 1"
          contype="0" conaffinity="0"/>
    <geom name="pillar" type="box" pos="0.45 0 0.3" size="0.05 0.05 0.3" rgba="0.8 0.3 0.25 1"/>
    <body name="link1">
      <joint name="j1" axis="0 0 1" range="-2.8 2.8"/>
      <geom fromto="0 0 0.05 0 0 0.3"/>
      <body name="link2" pos="0 0 0.3">
        <joint name="j2" axis="0 1 0" range="-1.7 1.7"/>
        <geom fromto="0 0 0 0 0 0.3"/>
        <body name="link3" pos="0 0 0.3">
          <joint name="j3" axis="0 0 1" range="-2.8 2.8"/>
          <geom fromto="0 0 0 0 0 0.2"/>
          <body name="link4" pos="0 0 0.2">
            <joint name="j4" axis="0 1 0" range="-2.0 2.0"/>
            <geom fromto="0 0 0 0 0 0.2"/>
            <body name="link5" pos="0 0 0.2">
              <joint name="j5" axis="0 0 1" range="-2.8 2.8"/>
              <geom fromto="0 0 0 0 0 0.15"/>
              <body name="link6" pos="0 0 0.15">
                <joint name="j6" axis="0 1 0" range="-1.7 1.7"/>
                <geom fromto="0 0 0 0 0 0.1"/>
                <body name="link7" pos="0 0 0.1">
                  <joint name="j7" axis="0 0 1" range="-2.8 2.8"/>
                  <geom fromto="0 0 0 0 0 0.08" size="0.03"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""

START: Final = [-1.2, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0]  # reaching to the right of the pillar
GOAL: Final = [1.2, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0]  # mirror image, left of the pillar
MAX_JOINT_STEP: Final = 0.05  # rad between collision checks along a motion
MAX_VELOCITY: Final = [1.5] * 7  # rad/s per joint
MAX_ACCELERATION: Final = [3.0] * 7  # rad/s^2 per joint
FPS: Final = 25


def render_gif(model: mujoco.MjModel, data: mujoco.MjData, traj: dp.Trajectory,
               out: str) -> None:
    """Render the timed motion to an animated GIF (needs Pillow and OpenGL)."""
    from PIL import Image

    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.15, 0.0, 0.35]
    cam.distance, cam.azimuth, cam.elevation = 1.7, 120.0, -22.0
    frames = []
    with mujoco.Renderer(model, height=360, width=480) as renderer:
        for k in range(math.ceil(traj.duration() * FPS) + 1):
            data.qpos[:] = traj.position(k / FPS).values
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=cam)
            # 64 colours, no dithering: a small file for the README.
            frame = Image.fromarray(renderer.render())
            frames.append(frame.quantize(64, dither=Image.Dither.NONE))
    # Hold the first and last frames so the loop shows where the arm starts and ends.
    durations = [1000 // FPS] * len(frames)
    durations[0] = durations[-1] = 800
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=durations,
                   loop=0, optimize=True)


def main() -> None:
    model = mujoco.MjModel.from_xml_string(ARM_XML)
    data = mujoco.MjData(model)

    def is_valid(s: dp.State) -> bool:
        data.qpos[:] = s.values
        mujoco.mj_kinematics(model, data)
        mujoco.mj_collision(model, data)
        return bool(data.ncon == 0)

    def is_motion_valid(a: dp.State, b: dp.State) -> bool:
        qa, qb = a.values, b.values
        steps = max(1, math.ceil(max(abs(y - x) for x, y in zip(qa, qb)) / MAX_JOINT_STEP))
        return all(
            is_valid(dp.State([x + (y - x) * i / steps for x, y in zip(qa, qb)]))
            for i in range(1, steps + 1)
        )

    space = dp.RealVectorSpace(
        dp.Bounds(model.jnt_range[:, 0].tolist(), model.jnt_range[:, 1].tolist()))
    start, goal = dp.State(START), dp.State(GOAL)
    assert is_valid(start) and is_valid(goal), "start and goal must be collision-free"
    assert not is_motion_valid(start, goal), "the pillar must block the direct swing"

    params = dp.PlannerParams()
    params.seed = 1
    params.step_size = 0.2
    params.max_samples = 20000

    def plan() -> dp.PlanResult:
        return dp.RRTConnect().solve(start, goal, space, is_valid, is_motion_valid, params)

    raw, again = plan(), plan()
    assert raw.status == dp.Status.SOLVED, raw.status
    assert (raw.input_digest, raw.solution_digest) == (again.input_digest, again.solution_digest)

    short = dp.shortcut(raw, space, is_motion_valid, params)
    assert len(short.path) <= len(raw.path)
    assert all(is_motion_valid(a, b) for a, b in zip(short.path, short.path[1:]))

    print(f"raw:      {len(raw.path):3d} waypoints, cost {raw.cost:.3f} rad, "
          f"digest {raw.solution_digest:#018x}")
    print(f"shortcut: {len(short.path):3d} waypoints, cost {short.cost:.3f} rad, "
          f"digest {short.solution_digest:#018x}")

    # Rest-to-rest timing: stays on the checked segments, stops at each waypoint.
    traj = dp.Trajectory(short.path, MAX_VELOCITY, MAX_ACCELERATION)
    print(f"timed:    {traj.duration():.2f} s at 1.5 rad/s, 3 rad/s^2 per joint")
    if len(sys.argv) > 1:
        render_gif(model, data, traj, sys.argv[1])
        print(f"wrote {sys.argv[1]}")


if __name__ == "__main__":
    main()
