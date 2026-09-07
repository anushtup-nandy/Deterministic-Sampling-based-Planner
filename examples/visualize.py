"""Render the launch figure: two independent solves overlaid (byte-identical),
plus an SE(2) path with headings.

    cmake --preset release -DDETPLAN_BUILD_BINDINGS=ON && cmake --build --preset release
    PYTHONPATH=build/bindings python examples/visualize.py [out.png]
"""
import math
import sys

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

import detplan as dp

BLUE, AMBER, GRAY, INK = "#2563eb", "#d97706", "#9ca3af", "#1f2937"


def solve_r2():
    space = dp.RealVectorSpace(dp.Bounds([0.0, 0.0], [10.0, 10.0]))
    free = lambda s: not (4.0 <= s.values[0] <= 6.0 and 4.0 <= s.values[1] <= 6.0)
    motion = lambda a, b: all(
        free(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / 32,
                       a.values[1] + (b.values[1] - a.values[1]) * i / 32]))
        for i in range(33))
    p = dp.PlannerParams()
    p.seed, p.max_samples = 42, 5000
    return dp.RRTConnect().solve(dp.State([1.0, 1.0]), dp.State([9.0, 9.0]),
                                 space, free, motion, p)


def solve_se2():
    kpi = math.pi
    space = dp.SE2Space(dp.Bounds([0.0, 0.0, -kpi], [10.0, 10.0, kpi]), 0.5)
    free = lambda s: abs(s.values[1] - 5.0) < 1.5 if 3.0 < s.values[0] < 7.0 else True
    motion = lambda a, b: all(
        free(dp.State([a.values[0] + (b.values[0] - a.values[0]) * i / 16,
                       a.values[1] + (b.values[1] - a.values[1]) * i / 16, 0.0]))
        for i in range(17))
    p = dp.PlannerParams()
    p.seed, p.max_samples = 7, 2000
    return dp.DPRMStar().solve(dp.State([1.0, 1.0, 0.0]), dp.State([9.0, 9.0, 1.5]),
                               space, free, motion, p)


def style(ax, title):
    ax.set_xlim(-0.3, 10.3)
    ax.set_ylim(-0.3, 10.3)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10, color=INK, loc="left")
    ax.grid(True, color="#e5e7eb", linewidth=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(colors="#6b7280", labelsize=7)
    for sp in ax.spines.values():
        sp.set_visible(False)


def main() -> None:
    out = sys.argv[1] if len(sys.argv) > 1 else "docs/assets/deterministic_paths.png"

    r1, r2 = solve_r2(), solve_r2()
    assert r1.solution_digest == r2.solution_digest, "determinism violated?!"
    se2 = solve_se2()
    assert se2.status == dp.Status.SOLVED

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 5), facecolor="white")

    # Panel A: two independent runs, overlaid.
    style(ax1, "RRT-Connect, two independent runs — byte-identical")
    ax1.add_patch(Rectangle((4, 4), 2, 2, color=GRAY, alpha=0.55, zorder=1))
    x1 = [wp.values[0] for wp in r1.path]
    y1 = [wp.values[1] for wp in r1.path]
    x2 = [wp.values[0] for wp in r2.path]
    y2 = [wp.values[1] for wp in r2.path]
    ax1.plot(x1, y1, color=BLUE, lw=2, label="run 1", zorder=2)
    ax1.plot(x2, y2, color=AMBER, lw=2, ls=(0, (4, 4)), label="run 2", zorder=3)
    ax1.plot(1, 1, "o", color=INK, ms=8, zorder=4)
    ax1.plot(9, 9, "*", color=INK, ms=13, zorder=4)
    ax1.annotate("start", (1, 1), (1.25, 0.55), fontsize=8, color=INK)
    ax1.annotate("goal", (9, 9), (8.2, 9.35), fontsize=8, color=INK)
    ax1.legend(loc="upper left", fontsize=8, frameon=False)
    ax1.set_xlabel(f"solution_digest = {r1.solution_digest:#018x}  (both runs)",
                   fontsize=8, color=INK, family="monospace")

    # Panel B: SE(2) corridor, headings shown.
    style(ax2, "D-PRM* on SE(2) — position + heading")
    ax2.add_patch(Rectangle((3, 0), 4, 3.5, color=GRAY, alpha=0.55, zorder=1))
    ax2.add_patch(Rectangle((3, 6.5), 4, 3.5, color=GRAY, alpha=0.55, zorder=1))
    xs = [wp.values[0] for wp in se2.path]
    ys = [wp.values[1] for wp in se2.path]
    th = [wp.values[2] for wp in se2.path]
    ax2.plot(xs, ys, color=BLUE, lw=2, zorder=2)
    ax2.quiver(xs, ys, [math.cos(t) for t in th], [math.sin(t) for t in th],
               color=AMBER, zorder=3, width=0.008, scale=14)
    ax2.plot(xs[0], ys[0], "o", color=INK, ms=8, zorder=4)
    ax2.plot(xs[-1], ys[-1], "*", color=INK, ms=13, zorder=4)
    ax2.set_xlabel(f"solution_digest = {se2.solution_digest:#018x}",
                   fontsize=8, color=INK, family="monospace")

    fig.suptitle("detplan: same (start, goal, environment, seed) → the same path, forever",
                 fontsize=12, color=INK)
    fig.tight_layout()
    fig.savefig(out, dpi=200, bbox_inches="tight")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
