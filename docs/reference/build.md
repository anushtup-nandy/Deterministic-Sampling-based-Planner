# Build & CMake options

## Presets

| Preset | Build dir | What it is |
|---|---|---|
| `release` | `build/` | Release, the default workflow |
| `dev` | `build-dev/` | Debug + `compile_commands.json` |
| `san` | `build-san/` | Debug + ASan + UBSan |
| `cov` | `build-cov/` | Debug + coverage instrumentation |

```bash
cmake --preset release && cmake --build --preset release && ctest --preset release
```

## Options (all default `OFF` unless noted)

| Option | Default | Builds |
|---|---|---|
| `DETPLAN_BUILD_TESTS` | `ON` | GoogleTest determinism suite |
| `DETPLAN_BUILD_EXAMPLES` | `OFF` | `examples/` programs |
| `DETPLAN_BUILD_BENCHMARKS` | `OFF` | Google Benchmark target |
| `DETPLAN_BUILD_BINDINGS` | `OFF` | nanobind Python module |
| `DETPLAN_BUILD_FUZZERS` | `OFF` | libFuzzer harness (Clang only) |
| `DETPLAN_DIFFERENTIAL` | `OFF` | OMPL differential-validity test (needs an OMPL install) |
| `DETPLAN_SANITIZE` | `OFF` | ASan + UBSan, applied directory-wide |
| `DETPLAN_COVERAGE` | `OFF` | `--coverage -O0`, applied directory-wide |

## The flags that carry the contract

`cmake/CompilerFlags.cmake` applies, `PRIVATE` to the `detplan` target only:

```
-Wall -Wextra -Wpedantic -Werror
-ffp-contract=off      # no FMA fusion → no cross-target FP drift
-fno-fast-math         # no reassociation → fixed reduction order
```

(MSVC: `/W4 /WX /fp:precise`.) Consumers never inherit these — the compiled
`libdetplan.a` is deterministic regardless of how your application builds. The
library is also compiled with `POSITION_INDEPENDENT_CODE` so it links into
shared objects (the Python module).

## Install layout

```
${prefix}/include/detplan/*.hpp        public headers + generated version.hpp
${prefix}/lib/libdetplan.a
${prefix}/lib/cmake/detplan/detplanConfig.cmake   → find_package(detplan)
```
