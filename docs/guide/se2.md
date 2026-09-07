# SE(2) planning

States are `(x, y, θ)` with θ periodic on `[-π, π)`. From
[`examples/02_dprm_se2.cpp`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/02_dprm_se2.cpp),
run by CI:

```cpp
#include <detplan/dprm_star.hpp>
#include <detplan/se2_space.hpp>

constexpr double kPi = 3.14159265358979323846;

SE2Space space(Bounds{{0.0, 0.0, -kPi}, {10.0, 10.0, kPi}}, /*angular_weight=*/0.5);

PlannerParams params;
params.seed        = 7;
params.max_samples = 2000;
params.env_hash    = 0xC0FFEE;

DPRMStar planner;
const PlanResult r = planner.solve(State{{1.0, 1.0, 0.0}}, State{{9.0, 9.0, 1.5}},
                                   space, is_valid, motion_valid, params);
```

## The metric

$$ d(a, b) = \sqrt{\Delta x^2 + \Delta y^2 + w \cdot \Delta\theta^2} $$

where \( \Delta\theta \) is the geodesic angular difference wrapped to
`[-π, π)` and \( w \) (`angular_weight`) trades radians against metres. The
wrap uses `std::fmod` only — exact and IEEE-defined, so SE(2) adds **no**
transcendental-function risk to the T2 story.

## What the library handles for you

- **The seam.** The nearest-neighbour structure is SO(2)-aware: a query near
  θ = +π correctly finds neighbours near θ = −π.
- **The weight.** The k-d tree uses the *same* weighted metric as
  `space.distance()`, so NN results are consistent with steering and edge
  costs for any `angular_weight`.
- **Bounds.** `enforce_bounds` clamps x, y to the box and *wraps* θ — a
  periodic coordinate is never clamped.
- **Interpolation.** Linear on x, y; geodesic (shortest arc) on θ.

!!! info "Rotation equivariance"
    The SE(2) *metric and interpolation* are rotation-invariant, and the test
    suite asserts it. Planner-level rotation equivariance is **not** a property
    — samples are drawn in an axis-aligned bounds box, which is not
    SO(2)-symmetric. Translation equivariance at the planner level *is* tested.
