"""Binding smoke test: a Python validity callback must reproduce the C++ golden digests."""
import sys

import detplan as dp

GOLDEN_INPUT = 0xED6219FE5277810E
GOLDEN_SOLUTION = 0x83378E206A7C81E2
WORLD_GOLDEN_INPUT = 0xB6B17702AFA6C1F1
WORLD_GOLDEN_SOLUTION = 0x140010FAA54FD4CD
RS_GOLDEN_INPUT = 0x3F2C05BAE53509B3
RS_GOLDEN_SOLUTION = 0x9E5C250D0C8DB12F


def free(s: dp.State) -> bool:
    x, y = s.values[0], s.values[1]
    return not (4.0 <= x <= 6.0 and 4.0 <= y <= 6.0)


def motion(a: dp.State, b: dp.State, steps: int = 32) -> bool:
    return all(
        free(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / steps,
                       a.values[1] + (b.values[1] - a.values[1]) * i / steps]))
        for i in range(steps + 1)
    )


def check_world() -> None:
    """The native World reproduces the C++ golden 3D scene; bad input raises ValueError."""
    space = dp.RealVectorSpace(dp.Bounds([0.0] * 3, [10.0] * 3))
    world = dp.World(3)
    world.add_box([4.0, 0.0, 0.0], [6.0, 8.0, 10.0])
    params = dp.PlannerParams()
    params.seed = 7
    params.max_samples = 5000

    r = dp.RRTConnect().solve(dp.State([1.0, 1.0, 1.0]), dp.State([9.0, 1.0, 1.0]),
                              space, world, params)
    assert r.status == dp.Status.SOLVED
    assert r.input_digest == WORLD_GOLDEN_INPUT, hex(r.input_digest)
    assert r.solution_digest == WORLD_GOLDEN_SOLUTION, hex(r.solution_digest)
    assert not world.is_valid(dp.State([5.0, 1.0, 1.0]))
    try:
        dp.World(0)
    except ValueError:
        pass
    else:
        raise AssertionError("World(0) must raise ValueError")


def check_trace(space: dp.RealVectorSpace, params: dp.PlannerParams) -> None:
    """Tracing keeps the golden digests and pinpoints a checker that flips one answer."""
    start, goal = dp.State([1.0, 1.0]), dp.State([9.0, 9.0])
    a = dp.CallTrace()
    r = dp.RRTConnect().solve(start, goal, space, a.wrap_valid(free), a.wrap_motion(motion),
                              params)
    assert (r.input_digest, r.solution_digest) == (GOLDEN_INPUT, GOLDEN_SOLUTION)

    calls = 0

    def flaky(x: dp.State, y: dp.State) -> bool:
        nonlocal calls
        calls += 1
        return motion(x, y) != (calls == 50)

    b = dp.CallTrace()
    dp.RRTConnect().solve(start, goal, space, b.wrap_valid(free), b.wrap_motion(flaky), params)
    assert dp.first_divergence(a.entries(), a.entries()) is None
    k = dp.first_divergence(a.entries(), b.entries())
    assert k is not None
    ea, eb = a.entries()[k], b.entries()[k]
    assert ea.input == eb.input and ea.result != eb.result

    refs = sys.getrefcount(a)
    held = a.wrap_valid(free)
    assert sys.getrefcount(a) == refs + 1, "a wrapped callable must keep its trace alive"
    del held
    assert sys.getrefcount(a) == refs


def check_reeds_shepp() -> None:
    """The car scene reproduces the C++ golden digests; curved motions are checked."""
    pi = 3.14159265358979323846
    space = dp.ReedsSheppSpace(dp.Bounds([0.0, 0.0, -pi], [10.0, 10.0, pi]), 1.0)
    world = dp.World(2)
    world.add_box([3.0, 0.0], [4.0, 6.0])
    world.add_box([6.0, 4.0], [7.0, 10.0])
    params = dp.PlannerParams()
    params.seed = 3
    params.step_size = 0.5
    params.max_samples = 5000

    r = dp.RRTConnect().solve(dp.State([1.0, 1.0, pi / 2]), dp.State([9.0, 9.0, -pi / 2]),
                              space, world, params)
    assert r.status == dp.Status.SOLVED
    assert r.input_digest == RS_GOLDEN_INPUT, hex(r.input_digest)
    assert r.solution_digest == RS_GOLDEN_SOLUTION, hex(r.solution_digest)
    short = dp.shortcut(r, space, world, params)
    assert len(short.path) <= len(r.path)
    assert all(world.is_motion_valid(space, a, b) for a, b in zip(short.path, short.path[1:]))

    # A quarter turn whose arc crosses a thin wall that its straight chord misses.
    wall = dp.World(2)
    wall.add_box([0.7, 0.0], [0.701, 0.4])
    a, b = dp.State([0.0, 0.0, 0.0]), dp.State([1.0, 1.0, pi / 2])
    assert wall.is_motion_valid(a, b) and not wall.is_motion_valid(space, a, b)
    assert abs(space.distance(a, b) - pi / 2) < 1e-12
    assert len(space.motion_polyline(a, b)) > 10


def check_trajectory(path: list[dp.State]) -> None:
    """Timing a path starts and ends on it and stops at every waypoint."""
    traj = dp.Trajectory(path, [1.0, 1.0], [1.0, 1.0])
    times = traj.waypoint_times()
    assert len(times) == len(path) and times[0] == 0.0 and times[-1] == traj.duration()
    assert traj.position(0.0).values == path[0].values
    assert traj.position(traj.duration()).values == path[-1].values
    assert all(traj.velocity(t).values == [0.0, 0.0] for t in times)
    try:
        dp.Trajectory(path, [1.0], [1.0])
    except ValueError:
        pass
    else:
        raise AssertionError("mismatched limits must raise ValueError")


def main() -> None:
    space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
    params = dp.PlannerParams()
    params.seed = 42
    params.max_samples = 5000

    start, goal = dp.State([1.0, 1.0]), dp.State([9.0, 9.0])
    r1 = dp.RRTConnect().solve(start, goal, space, free, motion, params)
    r2 = dp.RRTConnect().solve(start, goal, space, free, motion, params)

    assert r1.status == dp.Status.SOLVED
    assert (r1.input_digest, r1.solution_digest) == (r2.input_digest, r2.solution_digest)
    assert r1.input_digest == GOLDEN_INPUT, hex(r1.input_digest)
    assert r1.solution_digest == GOLDEN_SOLUTION, hex(r1.solution_digest)
    assert len(r1.path) >= 2 and r1.cost > 0.0
    sc = dp.shortcut(r1, space, motion, params)
    assert sc.input_digest == r1.input_digest
    assert len(sc.path) < len(r1.path) and sc.cost <= r1.cost + 1e-9
    assert all(motion(a, b) for a, b in zip(sc.path, sc.path[1:]))
    check_world()
    check_trace(space, params)
    check_trajectory(sc.path)
    check_reeds_shepp()
    print(f"detplan {dp.__version__}: Python digests match C++ golden master "
          f"(path={len(r1.path)} wp, cost={r1.cost:.4f})")


if __name__ == "__main__":
    main()
