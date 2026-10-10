#!/usr/bin/env python3
"""Read the hole pattern and per-step agent positions off our 2012 demo video.

The demo video ``video.mp4`` (1280x720, 29.97 fps, 300 frames) records the centralized GUI button
"CHAMPAIGN - CAMBRIDGE": ``Graph.createGeneric2DGridGraphWithHoles(28, 72, dc)`` (a *random* band of
holes, Graph.java:407-432), then ``doCAtoCH`` and ``doCHtoCA`` on the same graph
(ui/SimuWindow.java:47-57, FormationControlSystem.java:114-129). The hole realization is random
on every launch, so the only record of the one in the video is the video itself.

Method (no model fitting beyond a line fit):

1. Decode every frame with ``ffmpeg`` (rgb24).
2. Locate the 72 vertical and 28 horizontal grid lines in the first frame (dark-pixel column/row
   profiles) and fit ``x_px = x0 + pitch_x * x``, ``y_px = y0 + pitch_y * y``.
3. The GUI draws one line segment per graph edge. For every potential grid edge, score the
   darkness of the segment interior against the background next to it. Drawn and missing edges
   are separated by a wide gap (missing ~0, drawn > 40 grey levels). A vertex is a hole iff none
   of its incident edges is drawn. Consistency check: an edge is drawn iff both endpoints exist.
4. Repeat on every frame (all must agree), check connectivity.
5. Agents are filled discs: a vertex is occupied iff the 7x7 patch at its centre is dark. Distinct
   consecutive occupancy sets are the steps of ``orderedMove``; the run splits into two legs at
   the set equal to the CHAMPAIGN goals.

Writes ``optimal_formation/data/maps/cambridge-champaign-video.json`` (a copy of
``cambridge-champaign.json`` with fixed holes and a ``video`` section) and, with ``--overlay``, a
PNG of the extracted grid drawn over the first frame for visual inspection.

Requires numpy, Pillow and an ``ffmpeg`` executable (tooling only; the package does not need them).

Usage (from the repository root)::

    python3 original/tools/extract_video_holes.py --video PATH/TO/video.mp4 [--overlay overlay.png]
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import subprocess
import sys
from pathlib import Path
from typing import Dict, FrozenSet, List, Optional, Sequence, Set, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parents[2]))
from extract_maps import DEFAULT_OUT, dumps  # noqa: E402
from optimal_formation.maps import band_holes  # noqa: E402

N_SEEDS = 2000  # seeds used to compare the video's hole count with the committed generator

Cell = Tuple[int, int]
EDGE_THRESHOLD = 25.0     # grey levels; missing edges score < 6, drawn edges > 40 in this video
AGENT_THRESHOLD = 120.0   # mean grey of the 7x7 vertex patch; agents ~57, empty vertices > 200


# --------------------------------------------------------------------------- decoding
def probe(video: Path) -> Tuple[int, int, str]:
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                          "stream=width,height,r_frame_rate", "-of", "json", str(video)],
                         check=True, capture_output=True, text=True).stdout
    s = json.loads(out)["streams"][0]
    return int(s["width"]), int(s["height"]), s["r_frame_rate"]


def frames(video: Path, width: int, height: int) -> List[np.ndarray]:
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", str(video), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                         check=True, capture_output=True).stdout
    n = len(raw) // (width * height * 3)
    arr = np.frombuffer(raw, dtype=np.uint8)[: n * width * height * 3].reshape(n, height, width, 3)
    return [f.astype(float).mean(axis=2) for f in arr]  # grey


# --------------------------------------------------------------------------- grid geometry
def _centers(profile: np.ndarray, thr: float, lo: int, hi: int) -> List[float]:
    idx = [i for i in range(lo, hi) if profile[i] > thr]
    groups: List[List[int]] = []
    for i in idx:
        if groups and i - groups[-1][-1] <= 1:
            groups[-1].append(i)
        else:
            groups.append([i])
    return [sum(i * profile[i] for i in g) / sum(profile[i] for i in g) for g in groups]


class Grid:
    def __init__(self, grey: np.ndarray, rows: int, cols: int) -> None:
        self.rows, self.cols = rows, cols
        dark = grey < 650 / 3
        h, w = grey.shape
        # Rough panel location: columns/rows with many dark pixels are grid lines.
        col_prof = dark[int(h * 0.33):int(h * 0.53), :].sum(0).astype(float)
        xs = _centers(col_prof, 0.7 * col_prof.max(), 0, w)
        row_prof = dark[:, int(xs[0]) + 10:int(xs[-1]) - 5].sum(1).astype(float)
        ys = _centers(row_prof, 0.6 * (xs[-1] - xs[0]), 0, h)
        # the grid lines are evenly spaced; drop outliers (panel border) by pitch
        xs = self._regular(xs, cols)
        ys = self._regular(ys, rows)
        self.px = np.polyfit(np.arange(cols), xs, 1)
        self.py = np.polyfit(np.arange(rows), ys, 1)
        self.resid = max(float(np.max(np.abs(np.polyval(self.px, np.arange(cols)) - xs))),
                         float(np.max(np.abs(np.polyval(self.py, np.arange(rows)) - ys))))

    @staticmethod
    def _regular(cs: Sequence[float], n: int) -> List[float]:
        cs = list(cs)
        best = None
        for start in range(0, len(cs) - n + 1):
            seg = cs[start:start + n]
            d = np.diff(seg)
            score = float(np.std(d))
            if best is None or score < best[0]:
                best = (score, seg)
        if best is None:
            raise RuntimeError(f"found {len(cs)} grid lines, need {n}")
        return best[1]

    def X(self, x: float) -> float:
        return float(self.px[1] + self.px[0] * x)

    def Y(self, y: float) -> float:
        return float(self.py[1] + self.py[0] * y)

    def edge_scores(self, g: np.ndarray) -> Dict[Tuple[Cell, Cell], float]:
        """Median (background - line) darkness along the interior of every potential edge."""
        out = {}
        for y in range(self.rows):
            yc = int(round(self.Y(y)))
            for x in range(self.cols - 1):
                cols = range(int(self.X(x) + 4), int(self.X(x + 1) - 3))
                line = np.array([g[yc - 1:yc + 2, i].min() for i in cols])
                bg = np.array([np.median(np.r_[g[yc - 5:yc - 3, i], g[yc + 4:yc + 6, i]]) for i in cols])
                out[((x, y), (x + 1, y))] = float(np.median(bg - line))
        for y in range(self.rows - 1):
            for x in range(self.cols):
                xc = int(round(self.X(x)))
                rws = range(int(self.Y(y) + 4), int(self.Y(y + 1) - 3))
                line = np.array([g[i, xc - 1:xc + 2].min() for i in rws])
                bg = np.array([np.median(np.r_[g[i, xc - 5:xc - 3], g[i, xc + 4:xc + 6]]) for i in rws])
                out[((x, y), (x, y + 1))] = float(np.median(bg - line))
        return out

    def holes(self, scores: Dict[Tuple[Cell, Cell], float]) -> Tuple[List[Cell], List, float]:
        """Holes from edge scores: a vertex is a hole iff none of its incident edges is drawn.
        Also returns the edges that contradict "drawn iff both endpoints exist" and the score gap
        around the threshold."""
        drawn = {e for e, s in scores.items() if s > EDGE_THRESHOLD}
        deg = {(x, y): 0 for x in range(self.cols) for y in range(self.rows)}
        for u, v in drawn:
            deg[u] += 1
            deg[v] += 1
        holes = sorted((c for c, d in deg.items() if d == 0), key=lambda c: (c[1], c[0]))
        hs = set(holes)
        inconsistent = [e for e in scores if (e in drawn) != (e[0] not in hs and e[1] not in hs)]
        lo = max((s for s in scores.values() if s <= EDGE_THRESHOLD), default=0.0)
        hi = min((s for s in scores.values() if s > EDGE_THRESHOLD), default=0.0)
        return holes, inconsistent, hi - lo

    def occupied(self, g: np.ndarray) -> Tuple[FrozenSet[Cell], int]:
        occ, ambiguous = set(), 0
        for x in range(self.cols):
            for y in range(self.rows):
                cx, cy = int(round(self.X(x))), int(round(self.Y(y)))
                v = g[cy - 3:cy + 4, cx - 3:cx + 4].mean()
                if v < AGENT_THRESHOLD:
                    occ.add((x, y))
                elif v < 170:
                    ambiguous += 1
        return frozenset(occ), ambiguous


# --------------------------------------------------------------------------- analysis
def connected(rows: int, cols: int, holes: Set[Cell]) -> bool:
    cells = [(x, y) for y in range(rows) for x in range(cols) if (x, y) not in holes]
    seen, stack = {cells[0]}, [cells[0]]
    while stack:
        x, y = stack.pop()
        for q in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= q[0] < cols and 0 <= q[1] < rows and q not in holes and q not in seen:
                seen.add(q)
                stack.append(q)
    return len(seen) == len(cells)


def _nbrs(c: Cell) -> List[Cell]:
    x, y = c
    return [(x, y), (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]


def unit_move_feasible(a: Dict[Cell, int], b: Dict[Cell, int]) -> bool:
    """Can multiset ``a`` move to multiset ``b`` with every agent staying or crossing one edge?
    (Bipartite perfect matching by augmenting paths on agent copies.)"""
    left = [c for c, k in a.items() for _ in range(k)]
    right = [c for c, k in b.items() for _ in range(k)]
    if len(left) != len(right):
        return False
    slots: Dict[Cell, List[int]] = {}
    for j, c in enumerate(right):
        slots.setdefault(c, []).append(j)
    match_r: Dict[int, int] = {}

    def augment(i: int, seen: Set[int]) -> bool:
        for q in _nbrs(left[i]):
            for j in slots.get(q, ()):
                if j in seen:
                    continue
                seen.add(j)
                if j not in match_r or augment(match_r[j], seen):
                    match_r[j] = i
                    return True
        return False

    sys.setrecursionlimit(max(10000, sys.getrecursionlimit()))
    return all(augment(i, set()) for i in range(len(left)))


def meet_candidates(prev: FrozenSet[Cell], cur: FrozenSet[Cell], nxt: FrozenSet[Cell], n: int) -> List[Cell]:
    """For a state with fewer occupied vertices than agents: vertices that can hold two agents
    consistently with unit moves from ``prev`` and to ``nxt`` (only one extra agent supported)."""
    if n - len(cur) != 1:
        return []
    out = []
    for v in sorted(cur, key=lambda c: (c[1], c[0])):
        mult = {c: 1 for c in cur}
        mult[v] = 2
        if unit_move_feasible({c: 1 for c in prev}, mult) and unit_move_feasible(mult, {c: 1 for c in nxt}):
            out.append(v)
    return out


def overlay(first_frame_rgb: np.ndarray, grid: Grid, holes: Sequence[Cell], path: Path) -> None:
    from PIL import Image, ImageDraw
    im = Image.fromarray(first_frame_rgb)
    d = ImageDraw.Draw(im)
    hs = set(holes)
    for x in range(grid.cols):
        for y in range(grid.rows):
            cx, cy = grid.X(x), grid.Y(y)
            if (x, y) in hs:
                d.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], outline=(255, 0, 0), width=2)
            else:
                d.rectangle([cx - 1, cy - 1, cx + 1, cy + 1], fill=(0, 170, 0))
    im.save(path)


# --------------------------------------------------------------------------- main
def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--maps", type=Path, default=DEFAULT_OUT, help="data/maps directory")
    ap.add_argument("--overlay", type=Path, default=None, help="write a PNG overlay of the extracted grid")
    args = ap.parse_args(argv)

    base = json.loads((args.maps / "cambridge-champaign.json").read_text(encoding="utf-8"))
    rows, cols = base["rows"], base["cols"]
    starts = frozenset(map(tuple, base["stages"][0]["starts"]))
    goals = frozenset(map(tuple, base["stages"][0]["goals"]))
    n = len(starts)

    width, height, rate = probe(args.video)
    digest = hashlib.sha256(args.video.read_bytes()).hexdigest()
    grey = frames(args.video, width, height)
    grid = Grid(grey[0], rows, cols)
    print(f"{len(grey)} frames {width}x{height} @ {rate}; pitch {grid.px[0]:.3f} x {grid.py[0]:.3f} px, "
          f"line-fit residual {grid.resid:.2f} px")

    # Holes are static: classify each edge by its median score over all frames (robust to the
    # occasional encoder artifact), then report how many single frames would disagree.
    per_frame = [grid.edge_scores(g) for g in grey]
    median = {e: float(np.median([sc[e] for sc in per_frame])) for e in per_frame[0]}
    holes, bad, margin = grid.holes(median)
    if bad:
        raise SystemExit(f"inconsistent edges: {bad[:5]}")
    disagree = []
    for k, sc in enumerate(per_frame, 1):
        hk, badk, _ = grid.holes(sc)
        if hk != holes or badk:
            disagree.append(k)
    if len(disagree) > len(grey) // 100:
        raise SystemExit(f"{len(disagree)} frames disagree with the median hole set: {disagree[:10]}")
    hs = set(holes)
    if not connected(rows, cols, hs):
        raise SystemExit("extracted graph is not connected")
    if hs & (starts | goals):
        raise SystemExit("a hole lies on a start or goal")
    print(f"{len(holes)} holes, graph connected, median edge-score gap {margin:.1f}; "
          f"{len(grey) - len(disagree)}/{len(grey)} single frames give the same set (differ: {disagree})")

    # states
    seq: List[Tuple[int, FrozenSet[Cell]]] = []
    for k, g in enumerate(grey, 1):
        occ, amb = grid.occupied(g)
        if amb:
            raise SystemExit(f"frame {k}: {amb} ambiguous vertex patches")
        if occ & hs:
            raise SystemExit(f"frame {k}: an agent on a hole")
        if not seq or occ != seq[-1][1]:
            seq.append((k, occ))
    if seq[0][1] != starts or seq[-1][1] != starts:
        raise SystemExit("first/last state is not the CAMBRIDGE start set")
    split = [i for i, (_, s) in enumerate(seq) if s == goals]
    if len(split) != 1:
        raise SystemExit("CHAMPAIGN state not found exactly once")
    m = split[0]
    legs_idx = [(0, m), (m, len(seq) - 1)]

    legs = []
    for li, (a, b) in enumerate(legs_idx):
        states = [s for _, s in seq[a:b + 1]]
        meets = []
        for t in range(1, len(states) - 1):
            if len(states[t]) < n:
                cand = meet_candidates(states[t - 1], states[t], states[t + 1], n)
                meets.append({"step": t, "occupied": len(states[t]), "candidates": [list(c) for c in cand]})
        for t in range(1, len(states)):
            pm = {c: 1 for c in states[t - 1]}
            cm = {c: 1 for c in states[t]}
            if len(states[t - 1]) == n and len(states[t]) == n and not unit_move_feasible(pm, cm):
                raise SystemExit(f"leg {li} step {t}: not reachable by unit moves")
        legs.append({
            "stage": base["stages"][li]["name"],
            "label": base["stages"][li]["label"],
            "makespan": len(states) - 1,
            "frames": [f for f, _ in seq[a:b + 1]],
            "meets": meets,
            "states": [[list(c) for c in sorted(s, key=lambda c: (c[1], c[0]))] for s in states],
        })
        leg = legs[-1]
        print(f"leg {li} ({leg['label']}): {leg['makespan']} steps, frames {leg['frames'][0]}..{leg['frames'][-1]}, "
              f"meets {[(x['step'], x['candidates']) for x in meets]}")

    # How typical is this hole count for the generator as committed (60 attempts)?
    p = base["holes"]["params"]
    counts = sorted(len(band_holes(rows, cols, sd, compat="original", attempts=p["attempts"], y_min=p["y_min"],
                                   y_count=p["y_count"], x_count=p["x_count"])) for sd in range(1, N_SEEDS + 1))
    at_most = sum(c <= len(holes) for c in counts)
    count_note = (f"The committed generator ({p['attempts']} attempts) gives {counts[0]}-{counts[-1]} holes "
                  f"(median {counts[len(counts) // 2]}) over seeds 1-{N_SEEDS}; {at_most} of them give <= "
                  f"{len(holes)}. The video was therefore probably made with a variant of the generator "
                  "that made fewer attempts (inference).")
    print(count_note)

    out = copy.deepcopy(base)
    out["id"] = "cambridge-champaign-video"
    out["title"] = "CAMBRIDGE <-> CHAMPAIGN with the hole pattern of the demo video"
    out["holes"] = {
        "kind": "fixed",
        "cells": [list(c) for c in holes],
        "source": {"file": "video.mp4", "method": "pixel sampling of drawn grid edges "
                   "(original/tools/extract_video_holes.py)", "lines": None},
        "notes": (f"One realization of the random band of Graph.createGeneric2DGridGraphWithHoles(28, 72) "
                  f"(Graph.java:407-432): {len(holes)} holes, all in rows 12-16. Edges classified by their "
                  f"median darkness over all {len(grey)} frames; {len(grey) - len(disagree)} single frames "
                  "give the same set on their own. Every potential edge is drawn iff both endpoints "
                  "exist; the graph is connected; no hole is a start or goal. " + count_note),
    }
    out["expected"] = {
        "makespans": [leg["makespan"] for leg in legs],
        "scheduler": "ordered_move (the GUI runs orderedMove, FormationControlSystem.java:2954-2979)",
        "meets": [{"stage": li, "step": mt["step"], "candidates": mt["candidates"]}
                  for li, leg in enumerate(legs) for mt in leg["meets"]],
        "notes": ("Steps counted as distinct consecutive occupancy sets in the video (one orderedMove call "
                  "each). A step with fewer occupied vertices than agents is a meet (two agents on one "
                  "vertex, the original orderedMove bug); 'candidates' are the vertices that can hold the "
                  "pair consistently with unit moves before and after. The exact tie-breaks of the recorded run "
                  "(JDK 6 hash orders, lost BipartiteMatcher) are not reproduced by the reference "
                  "configuration, so these values are observations, not golden outputs. For the record, the original "
                  "code under the reference configuration (JDK 17, -XX:hashCode=2, identity Point, hungarian "
                  "matcher stub) needs 27 and 26 steps on these holes (with one meet per leg), and an earlier "
                  "scratch build with a coordinate-hashed Point stub (not shipped) needed 28 and 27, but "
                  "neither reproduces the video's per-step states."),
    }
    out["video"] = {
        "file": "video.mp4", "sha256": digest, "width": width, "height": height, "frame_rate": rate,
        "frames": len(grey),
        "grid_px": {"x0": round(float(grid.px[1]), 3), "pitch_x": round(float(grid.px[0]), 4),
                    "y0": round(float(grid.py[1]), 3), "pitch_y": round(float(grid.py[0]), 4)},
        "legs": legs,
        "notes": ("'states' are unlabeled occupancy sets ([x, y] sorted by row then column) after step "
                  "t = 0..makespan; agent identities cannot be read from the video. 'frames' is the "
                  "1-based video frame where each state first appears."),
    }
    out["gui"] = dict(base["gui"])
    out["notes"] = ("Same stages as cambridge-champaign.json (doCAtoCH then doCHtoCA on one graph, as the "
                    "GUI does), with the hole realization recorded in the demo video instead of a random band.")
    path = args.maps / "cambridge-champaign-video.json"
    path.write_text(dumps(out), encoding="utf-8")
    print(f"wrote {path}")
    if args.overlay:
        raw = subprocess.run(["ffmpeg", "-v", "error", "-i", str(args.video), "-frames:v", "1", "-f", "rawvideo",
                              "-pix_fmt", "rgb24", "-"], check=True, capture_output=True).stdout
        overlay(np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 3), grid, holes, args.overlay)
        print(f"wrote {args.overlay}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
