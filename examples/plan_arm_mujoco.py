"""Plan a 7-joint arm around a pillar with detplan, using MuJoCo as the collision checker.

Every joint has finite limits, so the configuration space is a box in R^7 and
RealVectorSpace models it directly. MuJoCo answers "is this configuration in
collision"; detplan plans, shortcuts, and the digests are identical on every run.

Run (bindings built with -DDETPLAN_BUILD_BINDINGS=ON, `pip install mujoco`):
    PYTHONPATH=build-extras/bindings python examples/plan_arm_mujoco.py
"""

from __future__ import annotations

import math
from typing import Final

import detplan as dp
import mujoco

# Capsule arm, alternating yaw/pitch joints, and a pillar in front of the base.
ARM_XML: Final = """
<mujoco model="arm7">
  <compiler angle="radian"/>
  <default>
    <joint type="hinge"/>
    <geom type="capsule" size="0.035"/>
  </default>
  <worldbody>
    <geom name="pillar" type="box" pos="0.45 0 0.3" size="0.05 0.05 0.3"/>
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


if __name__ == "__main__":
    main()
