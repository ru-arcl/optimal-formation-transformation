#!/usr/bin/env python3
"""Regenerate docs/media/concepts.png: the key ideas of our CDC 2012 / CDC 2013 papers, drawn from
the package's real outputs on the paper example (CDC'12 Fig. 1: a 6 x 7 grid with 5 holes, six
robots moving from the left column to the right column).

    python docs/media/make_concepts.py            # from the repository root (or any directory)

Dependencies: Python >= 3.9, matplotlib (the ``viewer`` extra); the package itself is imported from
this checkout. Uses only matplotlib's bundled DejaVu Sans font, so the PNG is byte-identical
between runs with the same matplotlib version (no timestamps in the metadata).

Panels (every number in the figure is computed here and checked with assertions):

(a) the instance: grid graph, holes, starts, goals;
(b) the distance-optimal path set Q of Algorithm 1 (+ Lemma 6) drawn as its induced DAG: edges
    oriented head -> tail, width = number of paths using the edge; no edge is used in both
    directions (Lemma 2) and the DAG is acyclic (Theorem 3); total distance 44;
(c) the CDC'13 vertex ordering: d_c(v) on every vertex of V(Q) (``distance_values``; it grows by
    exactly 1 along every path of Q, Theorem 8);
(d) the schedule (``ordered_move``, fixed code): which robot moves in which step; makespan 8
    against the bound n + l - 1 = 16;
(e) bug Q1 of the original ``orderedMove`` on its minimal 4 x 4 instance: at t = 3 robot 2
    steps onto robot 3, parked at its goal (a meet); the fixed scheduler hands the rest of path 2
    over to robot 3 instead. Robots are numbered from 1 in the figure; the Q1 note and ``meets()``
    use 0-based ids (robots 1 and 2 there).
"""
from __future__ import annotations

import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

import optimal_formation as of  # noqa: E402
from optimal_formation.schedulers.ordered_move import ordered_move  # noqa: E402

OUT = os.path.join(HERE, "concepts.png")

# Colors: the demo page's light-theme canvas tokens (docs/css/style.css) plus a single-hue
# sequential ramp for d_c. Robot identity is carried by numbers, never by color alone.
INK = "#18202c"
MUTED = "#5a6474"
EDGE = "#d6dbe3"
VERTEX = "#b9c0cc"
HOLE = "#8a93a2"
AGENT = "#2a78d6"
GOAL = "#0e9384"
PATH = "#1b2433"
MEET = "#d42a2a"
WAIT = "#e8ebf0"
BLUES = ["#eef4fc", "#d6e5f8", "#bcd4f3", "#9cc0ec", "#79a9e3", "#5590d9", "#3576cc", "#2560b0",
         "#1c4c8e", "#143a6e"]

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10.5,
    "axes.titlesize": 12,
    "axes.titleweight": "bold",
    "axes.titlelocation": "left",
    "axes.titlecolor": INK,
    "text.color": INK,
    "svg.hashsalt": "concepts",
})


# ----------------------------------------------------------------------------- data
def paper_example():
    res = of.solve("paper-example")  # ordered_move, compat="fixed", order="java"
    g = res.graph
    Q = [list(q) for q in res.path_set.ordered_paths]
    P = [list(row) for row in res.schedule.positions]
    dc = of.distance_values(Q)
    holes = list(of.load_map("paper-example").holes.cells)

    # The facts the figure states.
    assert (res.n, res.total_distance, res.optimal_total_distance) == (6, 44, 44)
    assert (res.makespan, res.ell, res.bound) == (8, 11, 16) and res.collision_free
    assert sum(len(q) - 1 for q in Q) == 44
    assert P[0] == [q[0] for q in Q] and P[-1] == [q[-1] for q in Q]
    arcs = Counter((q[k], q[k + 1]) for q in Q for k in range(len(q) - 1))
    assert not any((v, u) in arcs for (u, v) in arcs), "Lemma 2"
    assert _acyclic(arcs), "Theorem 3"
    for q in Q:  # Theorem 8: d_c grows by one along every path
        assert all(dc[q[k + 1]] == dc[q[k]] + 1 for k in range(len(q) - 1))
    moves = [[t for t in range(1, len(P)) if P[t][i] != P[t - 1][i]] for i in range(res.n)]
    assert sum(map(len, moves)) == 44
    return res, g, Q, P, dc, holes, arcs, moves


def _acyclic(arcs):
    out, indeg = {}, Counter()
    for u, v in arcs:
        out.setdefault(u, []).append(v)
        indeg[v] += 1
    nodes = {u for a in arcs for u in a}
    stack = [u for u in nodes if indeg[u] == 0]
    seen = 0
    while stack:
        u = stack.pop()
        seen += 1
        for v in out.get(u, []):
            indeg[v] -= 1
            if indeg[v] == 0:
                stack.append(v)
    return seen == len(nodes)


def q1_example():
    q = [[2, 6, 7, 8], [5, 6, 10, 11, 12], [13, 9, 10]]  # docs/notes/original-code-issues.md, Q1
    g = of.create_2d_grid_graph(4, 4)
    orig = ordered_move(q, compat="original")
    fixed = ordered_move(q)
    assert orig.meets() == [[3, 1, 2, 10]] and fixed.meets() == []
    assert orig.positions[3] == [8, 10, 10] and fixed.positions[3] == [8, 10, 11]
    assert (orig.makespan, fixed.makespan) == (5, 4)
    return g, q, orig, fixed


# ----------------------------------------------------------------------------- drawing helpers
def setup(ax, g, pad=0.55):
    ax.set_aspect("equal")
    ax.set_xlim(-pad, g.cols - 1 + pad)
    ax.set_ylim(g.rows - 1 + pad, -pad)  # y = row, origin top-left as in the papers
    ax.axis("off")


def draw_grid(ax, g, holes=(), faint=False):
    seen = set()
    for u, v in g.edges():
        if (v, u) in seen:
            continue
        seen.add((u, v))
        (x1, y1), (x2, y2) = g.xy(u), g.xy(v)
        ax.plot([x1, x2], [y1, y2], color=EDGE, lw=1.6 if not faint else 1.2, zorder=1,
                solid_capstyle="round")
    xs, ys = zip(*(g.xy(v) for v in g.vertex_ids()))
    ax.scatter(xs, ys, s=9, color=VERTEX, zorder=2, linewidths=0)
    for x, y in holes:
        ax.plot([x - 0.16, x + 0.16], [y - 0.16, y + 0.16], color=HOLE, lw=1.3, zorder=2)
        ax.plot([x - 0.16, x + 0.16], [y + 0.16, y - 0.16], color=HOLE, lw=1.3, zorder=2)


def robot(ax, xy, label, color=AGENT, r=0.27, z=5, fs=9):
    ax.add_patch(plt.Circle(xy, r, facecolor=color, edgecolor="white", lw=1.5, zorder=z))
    ax.text(*xy, label, ha="center", va="center", color="white", fontsize=fs, fontweight="bold",
            zorder=z + 1)


def goal(ax, xy, r=0.27, z=4):
    ax.add_patch(plt.Circle(xy, r, facecolor="white", edgecolor=GOAL, lw=2.0, zorder=z))


def arrow(ax, p, q, width=1.6, color=PATH, shrink=7, z=3):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=9 + 1.5 * width, lw=width,
                                 color=color, shrinkA=shrink, shrinkB=shrink, zorder=z,
                                 joinstyle="miter", capstyle="butt"))


def note(ax, text, y=-0.04, size=10):
    ax.text(0.0, y, text, transform=ax.transAxes, ha="left", va="top", color=MUTED, fontsize=size,
            linespacing=1.35)


# ----------------------------------------------------------------------------- panels
def panel_instance(ax, res, g, Q, holes):
    setup(ax, g)
    draw_grid(ax, g, holes)
    for i, q in enumerate(Q):
        goal(ax, g.xy(q[-1]))
    for v in res.starts:
        robot(ax, g.xy(v), "")
    ax.set_title("(a) Instance")
    note(ax, f"{g.rows}×{g.cols} grid, {len(holes)} holes (×), n = {res.n} robots\n"
             "filled: starts  ·  rings: goals")


def panel_dag(ax, g, Q, holes, arcs):
    setup(ax, g)
    draw_grid(ax, g, holes, faint=True)
    for (u, v), m in sorted(arcs.items()):
        arrow(ax, g.xy(u), g.xy(v), width=1.1 + 1.0 * (m - 1), shrink=5)
    for q in Q:
        goal(ax, g.xy(q[-1]), r=0.2)
        robot(ax, g.xy(q[0]), "", r=0.2)
    ax.set_title("(b) Path set Q as a DAG")
    widest = max(arcs.values())
    note(ax, f"Algorithm 1: total distance {sum(len(q) - 1 for q in Q)} (minimum)\n"
             f"{len(arcs)} arcs, width = paths per arc (up to {widest});\n"
             "no arc in both directions, no cycle")


def panel_dc(ax, g, Q, holes, arcs, dc):
    setup(ax, g)
    draw_grid(ax, g, holes, faint=True)
    for (u, v) in sorted(arcs):
        arrow(ax, g.xy(u), g.xy(v), width=1.0, color="#9aa3b2", shrink=9)
    top = max(dc.values())
    for v, d in sorted(dc.items()):
        x, y = g.xy(v)
        fill = BLUES[round(d * (len(BLUES) - 1) / top)]
        ax.add_patch(plt.Circle((x, y), 0.3, facecolor=fill, edgecolor="white", lw=1.2, zorder=5))
        ax.text(x, y, str(d), ha="center", va="center", fontsize=9.5, fontweight="bold",
                color="white" if d * (len(BLUES) - 1) / top >= 4.5 else INK, zorder=6)
    ax.set_title("(c) Vertex ordering $d_c$ (CDC'13)")
    note(ax, "distance_values(Q): +1 along every path of Q,\n"
             f"one ordering for all {len(Q)} paths (values 0–{top})")


def panel_schedule(ax, res, moves):
    n, T, bound = res.n, res.makespan, res.bound
    h = 0.62
    for i in range(n):
        for t in range(1, T + 1):
            moving = t in moves[i]
            ax.add_patch(Rectangle((t - 1 + 0.06, i - h / 2), 0.88, h, facecolor=AGENT if moving else WAIT,
                                   edgecolor="none", zorder=2))
        ax.text(-0.3, i, str(i + 1), ha="right", va="center", fontsize=10, color=INK)
        ax.text(T + 0.3, i, str(len(moves[i])), ha="left", va="center", fontsize=10, color=MUTED)
    ax.text(-0.3, -0.75, "robot", ha="right", va="center", fontsize=9.5, color=MUTED)
    ax.text(T + 0.3, -0.75, "moves", ha="left", va="center", fontsize=9.5, color=MUTED)
    ax.text(T + 0.3, n - 0.05, f"\u03a3 {sum(map(len, moves))}", ha="left", va="center", fontsize=10,
            color=INK, fontweight="bold")
    ax.axvline(T, color=INK, lw=1.4, zorder=3)
    ax.axvline(bound, color=MEET, lw=1.4, ls=(0, (4, 3)), zorder=3)
    ax.text(T - 0.15, -0.75, f"makespan {T}", ha="right", va="center", fontsize=10, fontweight="bold",
            color=INK)
    ax.text(bound - 0.2, 0.0, f"bound n + \u2113 \u2212 1\n= {n} + {res.ell} \u2212 1 = {bound}",
            ha="right", va="center", fontsize=10, color=MEET, linespacing=1.3)
    ax.set_xlim(-1.6, bound + 0.3)
    ax.set_ylim(n + 0.35, -1.2)
    ax.set_xticks(range(0, bound + 1, 2))
    ax.tick_params(axis="x", colors=MUTED, labelsize=9.5, length=3)
    ax.set_yticks([])
    for s in ("left", "right", "top"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(VERTEX)
    ax.spines["bottom"].set_bounds(0, bound)
    ax.set_xlabel("time step", color=MUTED, fontsize=9.5)
    ax.set_title("(d) Schedule (ordered_move): each robot moves (blue) or waits (gray)", pad=6)
    ax.text(bound - 0.2, 3.0, "robots in Lemma 6 order;\n\u03a3 moves = distance in (b)",
            ha="right", va="center", fontsize=9.5, color=MUTED, linespacing=1.3)


def panel_q1(ax, g, q, sched, title, sub, meet):
    setup(ax, g, pad=0.5)
    draw_grid(ax, g)
    shades = ["#9aa3b2", PATH, "#9aa3b2"]
    for i, path in enumerate(q):  # the paths, drawn slightly apart where they share an edge
        off = (i - 1) * 0.09
        pts = [(g.xy(v)[0] + off, g.xy(v)[1] + off) for v in path]
        for a, b in zip(pts, pts[1:]):
            arrow(ax, a, b, width=1.2, color=shades[i], shrink=4)
    for path in q:
        if path[-1] != meet:  # the meet marker replaces the goal ring there
            goal(ax, g.xy(path[-1]), r=0.24)
    pos = sched.positions[3]
    if meet:
        x, y = g.xy(meet)
        ax.add_patch(plt.Circle((x, y), 0.42, facecolor="none", edgecolor=MEET, lw=2.2, zorder=7))
        robot(ax, (x - 0.13, y - 0.13), "3", r=0.22, fs=8)
        robot(ax, (x + 0.13, y + 0.13), "2", r=0.22, fs=8)
        for i, v in enumerate(pos):
            if v != meet:
                robot(ax, g.xy(v), str(i + 1), r=0.24, fs=8)
    else:
        for i, v in enumerate(pos):
            robot(ax, g.xy(v), str(i + 1), r=0.24, fs=8)
    ax.set_title(title, fontsize=10.5)
    note(ax, sub, y=0.0, size=9.5)


def main():
    res, g, Q, P, dc, holes, arcs, moves = paper_example()
    g4, q4, orig, fixed = q1_example()

    fig = plt.figure(figsize=(11.0, 7.9), dpi=150, facecolor="white")
    gs = fig.add_gridspec(2, 3, height_ratios=[1.0, 0.86], hspace=0.42, wspace=0.08,
                          left=0.035, right=0.985, top=0.885, bottom=0.07)
    fig.suptitle("Distance Optimal Multi-Agent Formation Transformation",
                 x=0.035, y=0.975, ha="left", fontsize=15, fontweight="bold", color=INK)
    fig.text(0.035, 0.935, "All computed by optimal_formation (docs/media/make_concepts.py): "
             "(a)-(d) on the paper example, (e) on the minimal 4 x 4 instance of bug Q1.",
             ha="left", fontsize=9.5, color=MUTED)

    panel_instance(fig.add_subplot(gs[0, 0]), res, g, Q, holes)
    panel_dag(fig.add_subplot(gs[0, 1]), g, Q, holes, arcs)
    panel_dc(fig.add_subplot(gs[0, 2]), g, Q, holes, arcs, dc)

    sub = gs[1, :].subgridspec(1, 3, width_ratios=[1.9, 0.68, 0.68], wspace=0.2)
    panel_schedule(fig.add_subplot(sub[0, 0]), res, moves)
    panel_q1(fig.add_subplot(sub[0, 1]), g4, q4, orig, "(e) Bug Q1: original, t = 3",
             "4 x 4 instance: robot 2 (dark\npath) steps onto robot 3, parked\nat its goal: a meet (makespan 5)", meet=10)
    panel_q1(fig.add_subplot(sub[0, 2]), g4, q4, fixed, "fixed, t = 3",
             "hand-off: robot 3 takes over\nthe rest of the dark path\n(makespan 4, no collision)", meet=None)

    fig.savefig(OUT, dpi=150, facecolor="white", metadata={"Software": None})
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
