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
world = dp.World(2)
world.add_box([4.0, 4.0], [6.0, 6.0])
params = dp.PlannerParams()
params.seed = 42
params.max_samples = 5000

r = dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                          space, world, params)
assert r.status == dp.Status.SOLVED
print(hex(r.solution_digest))  # == the C++ digest for the same query
```

For your own collision checker, pass Python callables instead of the world:
[`examples/plan_arm_mujoco.py`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/plan_arm_mujoco.py)
plans a 7-joint arm with MuJoCo checking collisions.

The surface mirrors C++: `State`, `Bounds`, `PlannerParams`, `PlanResult`,
`PlannerStats`, `Status`, `RealVectorSpace`, `SE2Space`, `RRTConnect`,
`DPRMStar`, `World`, `shortcut`, `CallTrace`, `TraceEntry`, `first_divergence`,
and `detplan.__version__`.

## Limitations

- **Callback overhead.** Your Python validity functions are called on every
  collision check across the C++/Python boundary. Fine for prototyping,
  testing, and visualization — not for tight control loops. A `World` avoids
  this: its checks run entirely in C++.
- **GIL.** The GIL is held for the duration of `solve()`.
- **Determinism.** The planner core is deterministic regardless of language,
  but your Python callbacks must be pure functions, same as in C++.
