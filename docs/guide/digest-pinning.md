# Digest pinning in CI

This is the workflow detplan exists for: freeze a digest once, and any future
change to the planner's observable output — an "innocent" refactor, a new
compiler flag, an accidental `unordered_map` — fails your build instead of
silently changing your robot's path.

From [`examples/03_digest_regression.cpp`](https://github.com/anushtup-nandy/Deterministic-Sampling-based-Planner/blob/main/examples/03_digest_regression.cpp), run by CI:

```cpp
constexpr std::uint64_t kPinned = 0x83378e206a7c81e2;  // frozen at pin time

const PlanResult r = planner.solve(start, goal, space, is_valid, motion_valid, params);
if (r.solution_digest != kPinned) {
  std::printf("REGRESSION: 0x%016llx != pinned 0x%016llx\n", ...);
  return 1;  // fail the build
}
```

## The workflow

1. **Pin.** Run your canonical queries once; record each `solution_digest` as a
   constant next to the query definition.
2. **Gate.** Run the comparison in CI on every commit.
3. **On intentional change.** If a planner upgrade legitimately changes paths,
   update the constants *deliberately* — in detplan's own repo that is by
   definition a **major version bump**, and the same policy is a good default
   for yours.

## Pin the inputs too

`input_digest` covers `(space id, start, goal, env_hash, seed, quanta)`. Pin it
alongside `solution_digest` and a failure tells you *which side* changed: a
differing `input_digest` means the query drifted (bounds, quanta, seed,
environment); a differing `solution_digest` with a stable `input_digest` means
the planner's behaviour changed.

Set `params.env_hash` to a hash of your scene so environment edits are visible
in the input digest — detplan treats it as opaque identity.

!!! tip "Cross-language pins"
    The Python bindings return the same digests as C++ for the same query
    (verified in CI), so a Python-side pin protects a C++ deployment and vice
    versa.
