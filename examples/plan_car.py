"""Parallel parking: a car that can reverse, planned with ReedsSheppSpace.

The car is a 4.2 m x 1.8 m box covered by 3 discs along its axis; each disc
centre must stay outside the obstacles grown by the disc radius. A World holds
the grown obstacles and checks the discs; the callbacks below follow each
Reeds-Shepp motion through space.motion_polyline(), so reversing arcs are
checked as driven. The plan and its digests are identical on every run.

Run (bindings built with -DDETPLAN_BUILD_BINDINGS=ON):
    PYTHONPATH=build-extras/bindings python examples/plan_car.py
Draw the manoeuvre (also `pip install matplotlib`):
    PYTHONPATH=build-extras/bindings python examples/plan_car.py parking.png
"""

from __future__ import annotations

import math
import sys
from itertools import pairwise
from typing import Final

import detplan as dp

PI: Final = 3.14159265358979323846
CAR_LENGTH: Final = 4.2
CAR_WIDTH: Final = 1.8
REAR_OVERHANG: Final = 0.9  # the state (x, y) is the middle of the rear axle
TURNING_RADIUS: Final = 3.5
# Three discs cover the car: centres along its axis, radius to the box corners.
DISC_RADIUS: Final = math.hypot(CAR_LENGTH / 6, CAR_WIDTH / 2)
DISC_OFFSETS: Final = [-REAR_OVERHANG + CAR_LENGTH * (2 * i + 1) / 6 for i in range(3)]

# (low, high) corners: kerb, two parked cars with a 7 m gap, far side of the street.
OBSTACLES: Final = [
    ([0.0, -1.0], [20.0, 0.0]),
    ([1.0, 0.2], [6.0, 2.0]),
    ([13.0, 0.2], [18.0, 2.0]),
    ([0.0, 7.0], [20.0, 8.0]),
]
START: Final = [2.5, 4.5, 0.0]  # driving along the street
GOAL: Final = [8.3, 1.25, 0.0]  # parked in the gap


def discs(s: dp.State) -> list[dp.State]:
    x, y, theta = s.values
    c, si = math.cos(theta), math.sin(theta)
    return [dp.State([x + o * c, y + o * si]) for o in DISC_OFFSETS]


def outline(s: dp.State) -> list[tuple[float, float]]:
    x, y, theta = s.values
    c, si = math.cos(theta), math.sin(theta)
    back, front, half = -REAR_OVERHANG, CAR_LENGTH - REAR_OVERHANG, CAR_WIDTH / 2
    return [(x + u * c - v * si, y + u * si + v * c)
            for u, v in ((back, -half), (front, -half), (front, half), (back, half))]


def reverses(space: dp.ReedsSheppSpace, path: list[dp.State]) -> bool:
    """True if the car drives backwards anywhere along the path."""
    for a, b in pairwise(path):
        poses = [space.interpolate(a, b, k / 200) for k in range(201)]
        for p, q in pairwise(poses):
            theta = p.values[2]
            dx, dy = q.values[0] - p.values[0], q.values[1] - p.values[1]
            if dx * math.cos(theta) + dy * math.sin(theta) < 0.0:
                return True
    return False


def draw(space: dp.ReedsSheppSpace, path: list[dp.State], out: str) -> None:
    """Plot the obstacles, the path (orange where reversing) and the car along it."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle

    fig, ax = plt.subplots(figsize=(10, 4.2))
    for (x0, y0), (x1, y1) in OBSTACLES:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="0.75"))
    poses: list[dp.State] = []  # about 5 cm apart, so every 30th pose is 1.5 m on
    for a, b in pairwise(path):
        n = max(1, math.ceil(space.distance(a, b) / 0.05))
        poses += [space.interpolate(a, b, k / n) for k in range(n)]
    poses.append(path[-1])
    for i, (p, q) in enumerate(pairwise(poses)):
        theta = p.values[2]
        forward = ((q.values[0] - p.values[0]) * math.cos(theta)
                   + (q.values[1] - p.values[1]) * math.sin(theta)) >= 0.0
        ax.plot([p.values[0], q.values[0]], [p.values[1], q.values[1]],
                color="tab:blue" if forward else "tab:orange", lw=2)
        if i % 30 == 0:
            ax.add_patch(Polygon(outline(p), fill=False, ec="tab:blue", alpha=0.35, lw=1))
    for s, color in ((path[0], "tab:green"), (path[-1], "tab:red")):
        ax.add_patch(Polygon(outline(s), fill=False, ec=color, lw=2))
    ax.set_xlim(0, 20)
    ax.set_ylim(-1, 8)
    ax.set_aspect("equal")
    ax.set_title("Reeds-Shepp parallel parking (blue: forwards, orange: reversing)")
    fig.tight_layout()
    fig.savefig(out, dpi=110)


def main() -> None:
    space = dp.ReedsSheppSpace(dp.Bounds([0.0, 0.0, -PI], [20.0, 7.0, PI]), TURNING_RADIUS)
    world = dp.World(2)
    for low, high in OBSTACLES:
        world.add_box([v - DISC_RADIUS for v in low], [v + DISC_RADIUS for v in high])

    def is_valid(s: dp.State) -> bool:
        return all(world.is_valid(d) for d in discs(s))

    def is_motion_valid(a: dp.State, b: dp.State) -> bool:
        # The polyline's poses turn at most 0.048 rad apart (chord_tolerance 1 mm
        # at r = 3.5 m). A disc 2.6 m ahead of the axle turns on a 4.4 m arc, so a
        # straight disc step stays within 1.3 mm of it: grow obstacles by that if
        # it matters.
        poses = [a, *space.motion_polyline(a, b), b]
        return all(world.is_motion_valid(p, q)
                   for u, v in pairwise(poses)
                   for p, q in zip(discs(u), discs(v)))

    start, goal = dp.State(START), dp.State(GOAL)
    assert is_valid(start) and is_valid(goal), "start and goal must be collision-free"

    params = dp.PlannerParams()
    params.seed = 5
    params.step_size = 1.0
    params.max_samples = 20000
    params.env_hash = world.hash()  # callbacks: set it yourself

    def plan() -> dp.PlanResult:
        return dp.RRTConnect().solve(start, goal, space, is_valid, is_motion_valid, params)

    raw, again = plan(), plan()
    assert raw.status == dp.Status.SOLVED, raw.status
    assert (raw.input_digest, raw.solution_digest) == (again.input_digest, again.solution_digest)

    short = dp.shortcut(raw, space, is_motion_valid, params)
    assert all(is_motion_valid(a, b) for a, b in pairwise(short.path))
    assert reverses(space, short.path), "parallel parking needs a reverse"

    print(f"raw:      {len(raw.path):3d} waypoints, length {raw.cost:.2f} m, "
          f"digest {raw.solution_digest:#018x}")
    print(f"shortcut: {len(short.path):3d} waypoints, length {short.cost:.2f} m, "
          f"digest {short.solution_digest:#018x}")
    if len(sys.argv) > 1:
        draw(space, short.path, sys.argv[1])
        print(f"wrote {sys.argv[1]}")


if __name__ == "__main__":
    main()
