# Future Work — Roadmap

Status: proposal, 2026-12-06. Internal planning doc (not in the mkdocs nav, like `PLAN.md`).

## Diagnosis

GitHub traffic showed **0 views over the 14 days to 2026-12-06**. Promotion would bring
visitors to a library that does too little for them to stay, so usefulness comes first.
The order of work:

1. **Useful:** cover the use cases people already have (3D worlds, smooth paths, robot
   arms).
2. **Installable:** `pip install`, once the APIs from step 1 have settled. A PyPI release
   is a compatibility promise for the Python API, so it should not freeze an API that is
   still changing.
3. **Seen:** a demo people want to share, a write-up, and a launch.

### The strongest result is buried

On the CI run for the PR #3 merge to `main` (run `34153934893`, 2026-09-07), all three
golden digests were **byte-identical on Ubuntu/GCC, Ubuntu/Clang, macOS/Clang (arm64) and
Windows/MSVC**:

| Scene            | `input_digest`       | `solution_digest`    |
|------------------|----------------------|----------------------|
| `rrt_connect_r2` | `0xed6219fe5277810e` | `0x83378e206a7c81e2` |
| `dprm_star_r2`   | `0xbd8aed754e34620d` | `0x9336014b20140b5b` |
| `dprm_star_se2`  | `0xa85746e8d2e6358e` | `0x52894e9e4f3c4705` |

The SE(2) scene uses `sin`, `cos`, `tgamma` and `pow` and still matches. The README still
calls cross-platform determinism (T2) "best-effort". Put this table at the top of the
README. It covers 3 test scenes, so it is evidence, not proof; say that too.

### Cleanup

- The CHANGELOG's `[Unreleased]` section is large. Release it as v0.2.0.
- **Decision (2026-12-06):** leave the GitHub repo homepage field unset. The current
  GitHub Pages site is not the code documentation; proper code docs come later, once the
  library is more mature.

---

## Roadmap

§1–§4 make the library useful, §5 makes it installable, §6 makes it seen.

### 1. Built-in collision world (2D/3D) that sets `env_hash` itself

Today every user writes a validity callback and must set `PlannerParams::env_hash` by
hand. If they forget, it stays `0` and `input_digest` cannot tell environments apart. Ship
a native `World` (boxes, spheres, occupancy/voxel grid) that:

- hashes its own contents, so `env_hash` cannot go stale;
- avoids the cost of calling from C++ into Python for every state checked;
- turns the demos into about 5 lines.

Keep the callbacks for real setups (MuJoCo, PyBullet, FCL). The `World` is a few simple
shapes for demos, tests and simple cases, not a geometry library.

### 2. Missing basics

- **Path shortcutting / smoothing**, deterministic (seeded or in a fixed order). Raw
  RRT-Connect paths look jagged, so every demo suffers. OMPL users expect the equivalent of
  `simplifySolution()`.
- **Batched validity checks in Python:** an `(N, d)` array in, an `(N,)` bool array out.
  D-PRM\* knows all its Halton samples in advance, so it can batch easily.

### 3. 3D, cheapest first

| Step                   | Work                                                                                                                                                                    | Value                                                  |
|------------------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------|--------------------------------------------------------|
| 3D point robot / drone | **Already works** (`RealVectorSpace` with dim=3). Needs only the 3D `World` from §1 and a demo                                                                           | Free                                                   |
| 6/7-joint robot arm    | Replace `StateSpace::angle_start_index()` (wrapping only works for the trailing axes) with a per-axis wrap mask and per-axis weights. Add a MuJoCo Franka Panda example | **Highest**: arms are where planners actually get used |
| SE(3) (full 3D pose)   | New state space and nearest-neighbour metric                                                                                                                            | Most work, do last                                     |

#### SE(3) design

SE(3) can avoid almost all trig, which keeps the cross-platform record intact.

- **Metric.** Chordal distance on unit quaternions, treating $q$ and $-q$ as the same
  rotation:

  $$d_{SO(3)}(q_1,q_2)=\min(\|q_1-q_2\|,\|q_1+q_2\|)=\sqrt{2-2|\langle q_1,q_2\rangle|}=2\sin(\theta/4)$$

  This is a valid metric on rotations, increases with the rotation angle
  $\theta\in[0,\pi]$, and needs only `sqrt`. Combine with position as
  $d_{SE(3)}=\sqrt{\|p_1-p_2\|^2+w\,d_{SO(3)}^2}$.
- **Interpolation.** Normalised linear interpolation (nlerp),
  $q(t)=\mathrm{normalize}\big((1-t)q_1+t\,s\,q_2\big)$ with
  $s=\operatorname{sign}\langle q_1,q_2\rangle$. It follows the same arc as slerp, only at
  uneven speed, which does not matter for collision checking. Again only `sqrt`.
- **Sampling.** The Hopf-fibration grids of Yershova, Jain, LaValle and Mitchell
  ("Generating Uniform Incremental Grids on SO(3) Using the Hopf Fibration", IJRR 2010):
  deterministic, evenly spread samples on rotations, the same idea D-PRM\* already uses.
  This is the only place trig is needed; keep it isolated.
- **Nearest neighbour.** Start with a brute-force $O(n)$ scan with `(distance, index)`
  tie-breaking. Quaternions do not fit the current per-axis k-d tree pruning. Switch to a
  k-d tree over $\mathbb{R}^7$ (quaternions normalised to $w\ge0$) only if profiling shows
  the scan is too slow.

### 4. Features that depend on determinism

OMPL cannot easily copy these, because they only work when every run is reproducible.

- **Finding where two runs diverged.** Keep a running digest per iteration. When two runs
  give different digests, compare the traces and report the first iteration that differs
  and what changed: the sample, the nearest-neighbour choice, or the validity result. That
  turns "I can't reproduce it" into "your collision checker gave a different answer at
  iteration 812". No planner we know of offers this.
- **Cached roadmaps.** A D-PRM\* roadmap depends only on `(space, n, γ, env_hash)`. Save it
  under its digest, reuse it across queries, and check the digest on load.
- **Reproducible training data.** Learned motion policies are trained on millions of
  planner-generated paths. A batch `generate(queries, seed)` API returning paths plus a
  digest per sample lets people regenerate a dataset bit-for-bit and check it.
  Robot-learning researchers are probably the largest pool of potential users.
- **Multithreading that stays deterministic.** D-PRM\* sample and edge checks are
  independent. Store each result by its index and combine them in a fixed order: threads
  without breaking the T1 guarantee.

### 5. `pip install detplan`

Comes after §1–§4 on purpose: publish once the `World`, shortcutting and arm APIs have
settled. It must ship **before** §6, though. The likely users (robot learning, simulation
CI) work in Python, and nobody will build nanobind through CMake to try a library.

Build wheels for Linux, macOS and Windows with scikit-build-core and cibuildwheel, and
publish them to PyPI. The wheel CI also adds cross-platform evidence for free: the same
digest from the wheel on every OS.

### 6. Getting seen

- **Main visual.** The cross-platform digest table above, plus a GIF of the same query on
  four OS/compiler combinations producing the same path and digest. Optionally contrast
  with a planner seeded through `std::` distributions on libstdc++ vs libc++. The standard
  leaves those algorithms up to each library, but **measure the difference before claiming
  it**.
- **Browser demo** (compiled to WebAssembly with Emscripten): place obstacles, plan, and see
  the digest match the native golden value. The 2D RRT-Connect path uses only `sqrt`,
  `fmod` and linear interpolation, so it should match; verify before publishing. A link
  people can click spreads better than a README.
- **A post on State Space:** "Your seeded RRT isn't reproducible: where the nondeterminism
  hides". [`determinism.md`](determinism.md) is already the outline. Then post to Show HN,
  r/robotics and ROS Discourse, and open PRs to the awesome-robotics and
  awesome-motion-planning lists.
- **One name.** The repo is `Deterministic-Sampling-based-Planner` but the package is
  `detplan`; pick one. Add a social preview image and badges. The homepage field stays
  unset until proper code docs exist (see Cleanup).

---

## Not building

- **More planners** (RRT\*, BIT\*, FMT\*). OMPL wins on breadth, and the spec
  ([`Planner_math.md`](Planner_math.md) §1) lists that as a non-goal. D-PRM\* already covers
  optimality.
- **Kinodynamic planning** (planning with velocities and dynamics). It is a different
  problem.
- **A MoveIt / ROS 2 plugin before PyPI.** Expensive and slow to get feedback on. Build it
  when people ask.

## Top 3 risks

1. **The user's collision checker is not deterministic** (forward kinematics using platform
   trig, a multithreaded physics engine). detplan gets blamed for drift it did not cause.
   Mitigation: the divergence report from §4, plus docs stating that the guarantee covers
   detplan, not the callback.
2. **Python callback cost dominates for 7-joint arms**, and detplan gets a reputation for
   being slow. Mitigation: the native `World` (§1) and batched validity checks (§2) before
   the arm demo ships.
3. **Building without an audience:** months on SE(3) for 0 visitors. Mitigation: SE(3)
   comes last, after PyPI (§5) and the launch (§6).

## Order of work

Status 2026-12-06: steps 1–4 are done on `feat/usefulness` (local; pushed once finished).
[`plans/2026-12-06-usefulness.md`](plans/2026-12-06-usefulness.md) lists what was cut and why.
Also done: timing (`Trajectory`), an arm GIF, and car-like robots (`ReedsSheppSpace`);
see [`plans/2026-12-06-adoption-gaps.md`](plans/2026-12-06-adoption-gaps.md). A ROS 2 /
MoveIt plugin is still not built.

1. **Done:** README cross-platform table. v0.2.0 is not tagged yet.
2. **Done:** `World` (sets `env_hash` itself) and `shortcut()`. Batched validity dropped:
   `World` already runs its checks in C++.
3. **Done:** MuJoCo 7-joint arm example. Wrap mask dropped: the arm's joints all have limits.
4. **Done:** divergence report (`CallTrace`). Dataset API dropped: a Python loop covers it.
5. PyPI wheels: the owner packages `pip install detplan` after the push.
6. Launch: cross-platform visual, browser demo, State Space post.
7. SE(3).
