# Python bindings

Built with [nanobind](https://github.com/wjakob/nanobind); the module wraps the
same compiled core, so it produces the **same digests** as C++ for the same
query — CI asserts this on every commit.

## Build

```bash
cmake --preset release -DDETPLAN_BUILD_BINDINGS=ON
cmake --build --preset release
PYTHONPATH=build/bindings python examples/plan_2d.py
```

## Use

From [`examples/plan_2d.py`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/plan_2d.py), run by CI:

```python
import detplan as dp

space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
params = dp.PlannerParams()
params.seed = 42
params.max_samples = 5000

def is_valid(s: dp.State) -> bool:
    return not (4.0 <= s.values[0] <= 6.0 and 4.0 <= s.values[1] <= 6.0)

def motion_valid(a: dp.State, b: dp.State, steps: int = 32) -> bool:
    return all(
        is_valid(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / steps,
                           a.values[1] + (b.values[1] - a.values[1]) * i / steps]))
        for i in range(steps + 1))

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                          space, is_valid, motion_valid, params)
assert r.status == dp.Status.SOLVED
print(hex(r.solution_digest))  # == the C++ digest for the same query
```

The surface mirrors C++: `State`, `Bounds`, `PlannerParams`, `PlanResult`,
`PlannerStats`, `Status`, `RealVectorSpace`, `SE2Space`, `RRTConnect`,
`DPRMStar`, and `detplan.__version__`.

## Limitations

- **Callback overhead.** Your Python validity functions are called on every
  collision check across the C++/Python boundary. Fine for prototyping,
  testing, and visualization — not for tight control loops.
- **GIL.** The GIL is held for the duration of `solve()`.
- **Determinism.** The planner core is deterministic regardless of language,
  but your Python callbacks must be pure functions, same as in C++.
