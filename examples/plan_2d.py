"""RRT-Connect from Python: same problem as 01_rrt_r2.cpp, same digests.

Build the bindings first:
    cmake --preset release -DDETPLAN_BUILD_BINDINGS=ON
    cmake --build --preset release
    PYTHONPATH=build/bindings python examples/plan_2d.py
"""
import detplan as dp


def is_valid(s: dp.State) -> bool:
    return not (4.0 <= s.values[0] <= 6.0 and 4.0 <= s.values[1] <= 6.0)


def motion_valid(a: dp.State, b: dp.State, steps: int = 32) -> bool:
    return all(
        is_valid(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / steps,
                           a.values[1] + (b.values[1] - a.values[1]) * i / steps]))
        for i in range(steps + 1)
    )


def main() -> None:
    space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
    params = dp.PlannerParams()
    params.seed = 42
    params.max_samples = 5000

    r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                              space, is_valid, motion_valid, params)
    assert r.status == dp.Status.SOLVED
    print(f"solved: {len(r.path)} waypoints, cost {r.cost:.4f}")
    print(f"input_digest    = {r.input_digest:#018x}")
    print(f"solution_digest = {r.solution_digest:#018x}")
    # Identical to the C++ example's digests: the contract is cross-language.


if __name__ == "__main__":
    main()
