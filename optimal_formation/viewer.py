"""Live matplotlib viewer: a goal formation follows the mouse and the robots replan on the fly.

``python -m optimal_formation viewer`` (needs the ``viewer`` extra, i.e. matplotlib) opens a grid
map with ``n`` robots. A goal *formation* (the map's goal shape, a word, or a small built-in
shape) is translated to follow the mouse: the cursor is snapped to the grid and the formation is
placed at the nearest translation whose cells are all free vertices (the dashed "ghost"). When the
cursor rests for :data:`DEBOUNCE_S` seconds, or on a click, the viewer replans with
:func:`optimal_formation.solve` from the robots' *current* vertices to the ghost's cells and
animates the new schedule step by step. Replanning while robots are moving waits for the step in
progress to finish (robots never jump), then starts from where they are.

Keys::

    1 2 3 4   method: ordered_move, schedule5, algorithm2, distributed (replans)
    o         toggle compat "fixed" / "original" (replans; meets are drawn in red)
    f         next formation shape          + / -   faster / slower
    space     pause / resume                r       reset robots to their start vertices
    q         close the window

The status line shows ``n``, the total distance of the current plan next to the optimum
(:attr:`Result.optimal_total_distance`, an independent assignment), the makespan, the CDC'12
bound ``n + l - 1`` and the number of collisions (meets + head-ons).

Command line (also ``python -m optimal_formation viewer --help``)::

    viewer [--map ID [--stage K] | --random ROWSxCOLS [--agents N] [--holes PCT]] [--seed S]
           [--method M] [--compat C] [--shape map|block|diamond|disk] [--word TEXT]
           [--speed STEPS_PER_S] [--headless] [--save PATH.png|PATH.gif]
           [--cursor X,Y] [--then X,Y] [--hover X,Y] [--at FRACTION]

``--headless``/``--save`` render without a display (Agg): the robots are sent to the formation
placed nearest to ``--cursor`` (default: the map's own goal placement, or the grid centre); with
``--then`` the cursor moves there at ``--at`` (a fraction of the first plan's makespan) and the
viewer replans mid-motion; ``--hover`` draws the ghost at another cell without replanning. A
``.png`` shows one frame (at ``--at``), a ``.gif`` the whole motion.

The logic lives in :class:`Session` (no matplotlib needed); :class:`ViewerApp` draws a session
on a matplotlib figure and turns mouse/keyboard/timer events into session calls, so tests can
drive it with synthetic events (``on_motion``, ``on_click``, ``on_key``, ``tick``).
"""
from __future__ import annotations

import argparse
import math
import random
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

from . import OriginalCodeError, Result, load_map, random_grid_instance, solve
from .graph import Graph

__all__ = [
    "VIEWER_METHODS",
    "DEBOUNCE_S",
    "Shape",
    "word_cells",
    "shape_cells",
    "Session",
    "ViewerApp",
    "build_session",
    "build_parser",
    "main",
]

#: Methods selectable with the keys 1-4.
VIEWER_METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")
#: The cursor must rest this long (seconds) before the viewer replans.
DEBOUNCE_S = 0.15

Cell = Tuple[int, int]

# ---------------------------------------------------------------------------------------------
# formation shapes
# ---------------------------------------------------------------------------------------------

#: A 5-row bitmap font (``#`` = cell) for ``--word``.
_FONT: Dict[str, Tuple[str, ...]] = {
    "A": (".#.", "#.#", "###", "#.#", "#.#"), "B": ("##.", "#.#", "##.", "#.#", "##."),
    "C": (".##", "#..", "#..", "#..", ".##"), "D": ("##.", "#.#", "#.#", "#.#", "##."),
    "E": ("###", "#..", "##.", "#..", "###"), "F": ("###", "#..", "##.", "#..", "#.."),
    "G": (".##", "#..", "#.#", "#.#", ".##"), "H": ("#.#", "#.#", "###", "#.#", "#.#"),
    "I": ("###", ".#.", ".#.", ".#.", "###"), "J": ("..#", "..#", "..#", "#.#", ".#."),
    "K": ("#.#", "#.#", "##.", "#.#", "#.#"), "L": ("#..", "#..", "#..", "#..", "###"),
    "M": ("#...#", "##.##", "#.#.#", "#...#", "#...#"), "N": ("#..#", "##.#", "#.##", "#..#", "#..#"),
    "O": (".#.", "#.#", "#.#", "#.#", ".#."), "P": ("##.", "#.#", "##.", "#..", "#.."),
    "Q": (".#.", "#.#", "#.#", "##.", ".##"), "R": ("##.", "#.#", "##.", "#.#", "#.#"),
    "S": (".##", "#..", ".#.", "..#", "##."), "T": ("###", ".#.", ".#.", ".#.", ".#."),
    "U": ("#.#", "#.#", "#.#", "#.#", "###"), "V": ("#.#", "#.#", "#.#", "#.#", ".#."),
    "W": ("#...#", "#...#", "#.#.#", "##.##", "#...#"), "X": ("#.#", "#.#", ".#.", "#.#", "#.#"),
    "Y": ("#.#", "#.#", ".#.", ".#.", ".#."), "Z": ("###", "..#", ".#.", "#..", "###"),
    "0": ("###", "#.#", "#.#", "#.#", "###"), "1": (".#.", "##.", ".#.", ".#.", "###"),
    "2": ("##.", "..#", ".#.", "#..", "###"), "3": ("##.", "..#", ".#.", "..#", "##."),
    "4": ("#.#", "#.#", "###", "..#", "..#"), "5": ("###", "#..", "##.", "..#", "##."),
    "6": (".##", "#..", "###", "#.#", "###"), "7": ("###", "..#", ".#.", ".#.", ".#."),
    "8": ("###", "#.#", "###", "#.#", "###"), "9": ("###", "#.#", "###", "..#", "##."),
    "-": ("...", "...", "###", "...", "..."), " ": ("..", "..", "..", "..", ".."),
}


def word_cells(text: str) -> List[Cell]:
    """The cells ``(x, y)`` of ``text`` in a 5-row bitmap font (one free column between letters);
    letters A-Z, digits, ``-`` and space."""
    cells: List[Cell] = []
    x0 = 0
    for ch in text.upper():
        glyph = _FONT.get(ch)
        if glyph is None:
            raise ValueError("no glyph for %r (letters A-Z, digits, '-' and space)" % ch)
        for y, row in enumerate(glyph):
            cells.extend((x0 + x, y) for x, c in enumerate(row) if c == "#")
        x0 += len(glyph[0]) + 1
    if not cells:
        raise ValueError("the word %r has no cells" % text)
    return cells


def shape_cells(kind: str, n: int) -> List[Cell]:
    """A compact built-in shape of exactly ``n`` cells: ``block`` (rows of ``ceil(sqrt(n))``),
    ``diamond`` (cells closest to a centre in the L1 metric) or ``disk`` (L2 metric)."""
    if n <= 0:
        raise ValueError("a shape needs at least one cell")
    if kind == "block":
        w = int(math.ceil(math.sqrt(n)))
        return [(k % w, k // w) for k in range(n)]
    if kind not in ("diamond", "disk"):
        raise ValueError("unknown shape %r (block, diamond, disk)" % kind)
    r = int(math.ceil(math.sqrt(n))) + 2
    cand = [(x, y) for y in range(-r, r + 1) for x in range(-r, r + 1)]
    if kind == "diamond":
        cand.sort(key=lambda c: (abs(c[0]) + abs(c[1]), c[0] * c[0] + c[1] * c[1], c[1], c[0]))
    else:
        cand.sort(key=lambda c: (c[0] * c[0] + c[1] * c[1], abs(c[0]) + abs(c[1]), c[1], c[0]))
    return cand[:n]


class Shape:
    """A formation: cells relative to the top-left corner of their bounding box, an optional home
    offset (where the map puts it) and a name."""

    def __init__(self, name: str, cells: Sequence[Cell], home: Optional[Cell] = None) -> None:
        if len(set(cells)) != len(cells):
            raise ValueError("shape %r repeats a cell" % name)
        mx = min(c[0] for c in cells)
        my = min(c[1] for c in cells)
        self.name = name
        self.cells: List[Cell] = [(x - mx, y - my) for x, y in cells]
        self.width = max(c[0] for c in self.cells) + 1
        self.height = max(c[1] for c in self.cells) + 1
        self.home: Optional[Cell] = None if home is None else (home[0] + mx, home[1] + my)

    @classmethod
    def absolute(cls, name: str, cells: Sequence[Cell]) -> "Shape":
        """A shape whose home is where ``cells`` are."""
        return cls(name, cells, home=(0, 0))

    @property
    def n(self) -> int:
        return len(self.cells)

    @property
    def anchor(self) -> Cell:
        """The cell of the bounding box that sits under the cursor."""
        return (self.width // 2, self.height // 2)

    def placed(self, offset: Cell) -> List[Cell]:
        return [(x + offset[0], y + offset[1]) for x, y in self.cells]

    def __repr__(self) -> str:
        return "Shape(%r, n=%d, %dx%d)" % (self.name, self.n, self.width, self.height)


# ---------------------------------------------------------------------------------------------
# session: the viewer's state machine (no matplotlib)
# ---------------------------------------------------------------------------------------------


class Session:
    """Robots on a grid graph, a formation that follows a cursor, and the schedule being executed.

    Time is measured in schedule steps: :attr:`t` is a float, robot ``k`` is drawn between
    ``traj[k][floor(t)]`` and ``traj[k][floor(t) + 1]``. Robots keep their identity ``k`` across
    replans (``traj`` is re-indexed by the robots' current vertices; the schedulers treat robots
    as unlabeled).
    """

    def __init__(self, graph: Graph, agents: Sequence[int], shapes: Sequence[Shape], *,
                 method: str = "ordered_move", compat: str = "fixed", title: str = "",
                 debounce: float = DEBOUNCE_S) -> None:
        if method not in VIEWER_METHODS:
            raise ValueError("method must be one of %s, got %r" % (", ".join(VIEWER_METHODS), method))
        if compat not in ("fixed", "original"):
            raise ValueError("compat must be 'fixed' or 'original', got %r" % compat)
        if len(set(agents)) != len(agents):
            raise ValueError("agents must be on distinct vertices")
        if not shapes:
            raise ValueError("give at least one formation shape")
        for v in agents:
            if graph.xy(v) is None:
                raise ValueError("agent vertex %r has no coordinates" % (v,))
        for s in shapes:
            if s.n != len(agents):
                raise ValueError("shape %r has %d cells for %d agents" % (s.name, s.n, len(agents)))
        self.graph = graph
        self.title = title
        self.method = method
        self.compat = compat
        self.debounce = debounce
        self.shapes: List[Shape] = list(shapes)
        self.shape_index = 0
        self.initial: List[int] = list(agents)
        self.id_of: Dict[Cell, int] = {(xy[0], xy[1]): v for v, xy in graph.coords.items() if xy is not None}
        self.free: Set[Cell] = set(self.id_of)
        self._valid_cache: Dict[int, List[Cell]] = {}
        self._proj_cache: Dict[Tuple[int, Cell], List[Cell]] = {}
        self.history: List[Dict[str, Any]] = []
        self.message = ""
        self._reset_motion()
        self.ghost_offset: Optional[Cell] = None
        self.ghost_exact = True
        self._hover_cell: Optional[Cell] = None
        self._last_change: Optional[float] = None
        self._dirty = False
        self._pending: Optional[str] = None  # why a replan is waiting for a step boundary
        self.place_home()

    # -- motion state -------------------------------------------------------------------------
    def _reset_motion(self) -> None:
        self.result: Optional[Result] = None
        self.traj: Optional[List[List[int]]] = None
        self.t = 0.0
        self.goals: Optional[List[int]] = None
        self._base: List[int] = list(self.initial)  # positions when traj is None

    @property
    def n(self) -> int:
        return len(self.initial)

    @property
    def shape(self) -> Shape:
        return self.shapes[self.shape_index]

    @property
    def end_step(self) -> int:
        """Last step of the current plan with motion (its makespan)."""
        return self.result.makespan if self.result is not None else 0

    @property
    def moving(self) -> bool:
        return self.traj is not None and self.t < self.end_step

    @property
    def at_boundary(self) -> bool:
        return abs(self.t - round(self.t)) < 1e-9

    def positions_at(self, step: int) -> List[int]:
        if self.traj is None:
            return list(self._base)
        step = max(0, min(step, len(self.traj[0]) - 1))
        return [tr[step] for tr in self.traj]

    def current_positions(self) -> List[int]:
        """Vertices of the robots at the current step boundary (the next one while a step is in
        progress: that is where a replan starts)."""
        return self.positions_at(int(math.ceil(self.t - 1e-9)))

    def current_xy(self) -> List[Tuple[float, float]]:
        """Interpolated ``(x, y)`` of every robot at time :attr:`t`."""
        g = self.graph
        if self.traj is None:
            return [g.xy(v) for v in self._base]  # type: ignore[misc]
        k = int(math.floor(self.t + 1e-9))
        f = self.t - k
        a = self.positions_at(k)
        b = self.positions_at(k + 1)
        out = []
        for u, v in zip(a, b):
            (x0, y0), (x1, y1) = g.xy(u), g.xy(v)  # type: ignore[misc]
            out.append((x0 + (x1 - x0) * f, y0 + (y1 - y0) * f))
        return out

    def remaining_paths(self) -> List[List[Tuple[float, float]]]:
        """For every robot: its interpolated position followed by the vertices it still visits."""
        if self.traj is None:
            return [[] for _ in range(self.n)]
        g = self.graph
        cur = self.current_xy()
        k = int(math.floor(self.t + 1e-9))
        out = []
        for i, tr in enumerate(self.traj):
            pts = [cur[i]]
            for v in tr[k + 1:self.end_step + 1]:
                xy = g.xy(v)
                if xy != pts[-1]:
                    pts.append(xy)  # type: ignore[arg-type]
            out.append(pts if len(pts) > 1 else [])
        return out

    def meeting_robots(self) -> Set[int]:
        """Robots sharing a vertex at the nearest step (``compat="original"`` meets)."""
        if self.traj is None:
            return set()
        pos = self.positions_at(int(round(self.t)))
        seen: Dict[int, List[int]] = {}
        for k, v in enumerate(pos):
            seen.setdefault(v, []).append(k)
        return {k for ks in seen.values() if len(ks) > 1 for k in ks}

    def meet_cells(self) -> List[Cell]:
        """Vertices of every meet of the current plan."""
        if self.result is None:
            return []
        return sorted({self.graph.xy(m[3]) for m in self.result.meets})  # type: ignore[misc]

    # -- formation placement ------------------------------------------------------------------
    def valid_offsets(self, shape: Optional[Shape] = None) -> List[Cell]:
        """Translations that put every cell of ``shape`` on a free vertex."""
        shape = shape or self.shape
        key = id(shape)
        if key not in self._valid_cache:
            g, free = self.graph, self.free
            out = []
            for oy in range(0, g.rows - shape.height + 1):
                for ox in range(0, g.cols - shape.width + 1):
                    if all((x + ox, y + oy) in free for x, y in shape.cells):
                        out.append((ox, oy))
            self._valid_cache[key] = out
        return self._valid_cache[key]

    def nearest_offset(self, cell: Cell) -> Tuple[Optional[Cell], bool]:
        """The valid translation whose anchor is nearest to ``cell`` (snapped cursor), and whether
        the shape fits anywhere at all (``False``: the translation is only clamped to the grid and
        :meth:`ghost_cells` projects the cells onto free vertices)."""
        sh = self.shape
        want = (cell[0] - sh.anchor[0], cell[1] - sh.anchor[1])
        valid = self.valid_offsets()
        if valid:
            best = min(valid, key=lambda o: ((o[0] - want[0]) ** 2 + (o[1] - want[1]) ** 2, o[1], o[0]))
            return best, True
        g = self.graph
        ox = min(max(want[0], 0), max(0, g.cols - sh.width))
        oy = min(max(want[1], 0), max(0, g.rows - sh.height))
        return (ox, oy), False

    def ghost_cells(self) -> List[Cell]:
        """The goal cells of the ghost formation (all free vertices)."""
        if self.ghost_offset is None:
            return []
        cells = self.shape.placed(self.ghost_offset)
        if self.ghost_exact:
            return cells
        key = (id(self.shape), self.ghost_offset)
        if key not in self._proj_cache:
            self._proj_cache[key] = self._project(cells)
        return list(self._proj_cache[key])

    def _project(self, cells: List[Cell]) -> List[Cell]:
        """Each cell to the nearest unused free vertex (fallback for shapes that fit nowhere)."""
        used: Set[Cell] = set()
        out = []
        free = sorted(self.free, key=lambda c: (c[1], c[0]))
        for c in cells:
            if c in self.free and c not in used:
                best = c
            else:
                best = min((f for f in free if f not in used),
                           key=lambda f: ((f[0] - c[0]) ** 2 + (f[1] - c[1]) ** 2, f[1], f[0]))
            used.add(best)
            out.append(best)
        return out

    def place_home(self) -> None:
        """Put the ghost at the shape's home (the map's placement) or nearest the grid centre."""
        sh = self.shape
        if sh.home is not None and sh.home in self.valid_offsets():
            self.ghost_offset, self.ghost_exact = sh.home, True
        else:
            g = self.graph
            self.ghost_offset, self.ghost_exact = self.nearest_offset((g.cols // 2, g.rows // 2))

    def hover(self, cell: Cell, now: float) -> bool:
        """The cursor is over grid cell ``cell`` at time ``now``; returns whether the ghost moved."""
        self._hover_cell = cell
        off, exact = self.nearest_offset(cell)
        if off == self.ghost_offset and exact == self.ghost_exact:
            return False
        self.ghost_offset, self.ghost_exact = off, exact
        self._last_change = now
        self._dirty = True
        return True

    def poll(self, now: float) -> bool:
        """Debounce: once the ghost has rested for :attr:`debounce` seconds, request a replan to
        it (unless it already is the current goal). Returns whether a replan was requested."""
        if not self._dirty or self._last_change is None or now - self._last_change < self.debounce:
            return False
        self._dirty = False
        if self.goals is not None and self._goal_ids() == self.goals:
            return False
        self.request_replan("cursor")
        return True

    def click(self, cell: Optional[Cell] = None) -> None:
        """Mouse click: move the ghost to ``cell`` (if given) and replan now."""
        if cell is not None:
            self.ghost_offset, self.ghost_exact = self.nearest_offset(cell)
        self._dirty = False
        self.request_replan("click")

    def next_shape(self) -> None:
        self.shape_index = (self.shape_index + 1) % len(self.shapes)
        if self._hover_cell is not None:
            self.ghost_offset, self.ghost_exact = self.nearest_offset(self._hover_cell)
        else:
            self.place_home()
        self.message = "shape %s" % self.shape.name
        self.request_replan("shape")

    # -- planning -------------------------------------------------------------------------------
    def _goal_ids(self) -> List[int]:
        return [self.id_of[c] for c in self.ghost_cells()]

    def request_replan(self, reason: str = "request") -> None:
        """Replan to the ghost now if the robots are on vertices, else at the end of this step."""
        self._pending = reason
        self.service()
        if self._pending is not None:
            self.message = "replan queued: the robots finish their current step first"

    def service(self) -> Optional[Result]:
        """Run a pending replan if the robots are at a step boundary."""
        if self._pending is None or not self.at_boundary:
            return None
        cur = self.current_positions()
        if len(set(cur)) != len(cur):
            if self.moving:
                return None  # robots overlap (an original-code meet): wait until they separate
            self._pending = None
            self.message = "cannot replan: robots overlap after a meet of the original code (r resets)"
            return None
        reason, self._pending = self._pending, None
        return self.replan(reason=reason)

    def replan(self, goals: Optional[Sequence[int]] = None, reason: str = "replan") -> Optional[Result]:
        """Plan from the robots' current vertices to ``goals`` (default: the ghost's cells) with the
        current method and compat mode, and start executing the new schedule. A step in progress
        is completed first (``t`` snaps to the next integer)."""
        self._pending = None
        if goals is None:
            if self.ghost_offset is None:
                return None
            goals = self._goal_ids()
        goals = list(goals)
        if len(goals) != self.n or len(set(goals)) != self.n:
            raise ValueError("need %d distinct goal vertices" % self.n)
        step = int(math.ceil(self.t - 1e-9))
        starts = self.positions_at(step)
        if len(set(starts)) != len(starts):
            self.message = "cannot replan: robots overlap after a meet of the original code (r resets)"
            return None
        # robots are unlabeled; pairs are listed with the shared vertices first (s == t), which
        # also satisfies the CDC'13 rule (start and goal sets disjoint apart from self-pairs) of
        # method="distributed"
        gset, sset = set(goals), set(starts)
        both = [v for v in starts if v in gset]
        s_list = both + [v for v in starts if v not in gset]
        t_list = both + [v for v in goals if v not in sset]
        mid = self.moving and step > 0
        from_step = step if self.traj is not None else None
        try:
            res = solve(self.graph, s_list, t_list, method=self.method, compat=self.compat, order="java")
        except OriginalCodeError as e:
            self.message = "original code throws %s: %s" % (e.java_name, e)
            return None
        except ValueError as e:
            self.message = "cannot plan: %s" % e
            return None
        sched = res.schedule.positions
        if res.n != self.n or not sched:
            self.message = "the %s rules rejected %d start/goal pair(s)" % (self.compat, self.n - res.n)
            return None
        slot = {v: k for k, v in enumerate(starts)}
        traj: List[Optional[List[int]]] = [None] * self.n
        for i, v in enumerate(sched[0]):
            traj[slot[v]] = [row[i] for row in sched]
        if any(tr is None for tr in traj):  # pragma: no cover - positions[0] is a permutation
            self.message = "internal error: schedule does not start at the robots"
            return None
        self.traj = traj  # type: ignore[assignment]
        self._base = list(starts)
        self.t = 0.0
        self.result = res
        self.goals = goals
        self.history.append({"reason": reason, "starts": list(starts), "goals": list(goals),
                             "result": res, "mid_motion": mid, "traj": traj,
                             "from_step": from_step})
        verb = "planned" if len(self.history) == 1 else "replanned mid-motion" if mid else "replanned"
        self.message = "%s (%s, %s)" % (verb, reason, self.method)
        return res

    def advance(self, steps: float) -> None:
        """Move the animation forward by ``steps`` schedule steps (stops at step boundaries where
        a replan is pending, and at the end of the plan)."""
        if self.traj is None or steps <= 0:
            return
        target = min(self.t + steps, float(self.end_step))
        if self._pending is not None:
            nxt = math.floor(self.t + 1e-9) + 1
            if target >= nxt:
                target = float(nxt)
        self.t = target
        if self.at_boundary:
            self.t = float(round(self.t))
            self.service()

    def run_to_end(self) -> None:
        while self.moving:
            self.advance(self.end_step - self.t)

    def set_method(self, method: str) -> None:
        if method not in VIEWER_METHODS:
            raise ValueError("unknown method %r" % method)
        self.method = method
        self.message = "method %s" % method
        self._replan_same()

    def toggle_compat(self) -> None:
        self.compat = "original" if self.compat == "fixed" else "fixed"
        self.message = "compat %s" % self.compat
        self._replan_same()

    def _replan_same(self) -> None:
        if self.ghost_offset is not None:
            self.request_replan("mode")

    def reset(self) -> None:
        """Robots back to their initial vertices; no plan."""
        self._reset_motion()
        self._pending = None
        self._dirty = False
        self.message = "reset"

    # -- reporting ----------------------------------------------------------------------------
    def stats(self) -> Dict[str, Any]:
        r = self.result
        if r is None:
            return {"n": self.n}
        return {"n": r.n, "total_distance": r.total_distance, "optimal": r.optimal_total_distance,
                "makespan": r.makespan, "bound": r.bound, "meets": len(r.meets),
                "head_ons": len(r.head_ons), "collisions": len(r.meets) + len(r.head_ons),
                "step": min(self.t, float(r.makespan))}

    def status_line(self) -> str:
        s = self.stats()
        if "makespan" not in s:
            return "n %d  ·  move the mouse to place the formation; rest it or click to plan" % s["n"]
        eq = "=" if s["total_distance"] == s["optimal"] else "≠"
        return ("n %d  ·  total distance %d %s optimal %d  ·  makespan %d  ·  n+l−1 %d  ·  "
                "collisions %d  ·  step %d/%d" % (s["n"], s["total_distance"], eq, s["optimal"],
                                                      s["makespan"], s["bound"], s["collisions"],
                                                      int(math.floor(s["step"] + 1e-9)), s["makespan"]))


# ---------------------------------------------------------------------------------------------
# matplotlib front end
# ---------------------------------------------------------------------------------------------

#: Light theme.
COLORS = {
    "figure": "#f6f5f1",
    "free": "#ffffff",
    "hole": "#59606b",
    "gridline": "#e3e2dc",
    "frame": "#c9c7bf",
    "agent": "#2563b8",
    "agent_edge": "#ffffff",
    "path": "#2563b8",
    "goal": "#d9eedf",
    "ghost": "#e07b24",
    "meet": "#d42a2a",
    "text": "#24272c",
    "muted": "#6b6f76",
}


class ViewerApp:
    """Draws a :class:`Session` on a matplotlib figure and routes events to it.

    ``fig`` defaults to a new :class:`matplotlib.figure.Figure` (no pyplot, works headless);
    :func:`run_interactive` passes a pyplot figure and starts the timer (``FuncAnimation``).
    ``clock`` is the time source for the debounce and the animation (injectable for tests).
    :meth:`redraw` only updates the artists; with ``interactive=True`` the event handlers also
    ask the canvas for a redraw (``draw_idle``), the timer's frames are drawn by ``FuncAnimation``.
    """

    def __init__(self, session: Session, fig: Any = None, *, speed: float = 5.0,
                 clock: Callable[[], float] = time.monotonic, interactive: bool = False) -> None:
        from matplotlib.collections import LineCollection
        from matplotlib.figure import Figure

        self.session = session
        self.speed = float(speed)
        self.paused = False
        self.clock = clock
        self._last_tick: Optional[float] = None
        self.anim: Any = None
        g = session.graph
        width, height, map_h, top, bottom = self._layout(g.rows, g.cols)
        if fig is None:
            from matplotlib.backends.backend_agg import FigureCanvasAgg

            fig = Figure(figsize=(width, height))
            FigureCanvasAgg(fig)
        else:
            fig.set_size_inches(width, height)
        self.fig = fig
        self.interactive = interactive
        fig.set_facecolor(COLORS["figure"])
        self.ax = ax = fig.add_axes([0.03, bottom / height, 0.94, map_h / height])
        ax.set_facecolor(COLORS["free"])
        self._draw_map()
        c = COLORS
        self.goal_art = ax.scatter([], [], marker="s", s=10, c=c["goal"], linewidths=0, zorder=2)
        self.path_art = LineCollection([], colors=c["path"], linewidths=0.9, alpha=0.38, zorder=3,
                                       capstyle="round", joinstyle="round")
        ax.add_collection(self.path_art)
        self.agent_art = ax.scatter([], [], s=10, c=c["agent"], edgecolors=c["agent_edge"],
                                    linewidths=0.8, zorder=5)
        self.ghost_art = ax.scatter([], [], s=10, facecolors="none", edgecolors=c["ghost"],
                                    linewidths=1.4, linestyles=(0, (2, 1.2)), zorder=6)
        self.meet_art = ax.scatter([], [], marker="x", s=10, c=c["meet"], linewidths=1.8, zorder=7)
        tx = 0.03
        self.title_art = fig.text(tx, 1 - 0.18 / height, "", ha="left", va="top", fontsize=12,
                                  color=c["text"], fontweight="bold")
        self.status_art = fig.text(tx, (bottom - 0.14) / height, "", ha="left", va="top", fontsize=10.5,
                                   color=c["text"])
        self.mode_art = fig.text(tx, (bottom - 0.42) / height, "", ha="left", va="top", fontsize=10,
                                 color=c["text"])
        self.message_art = fig.text(1 - tx, (bottom - 0.42) / height, "", ha="right", va="top",
                                    fontsize=9.5, color=c["muted"], style="italic")
        self._legend(fig, tx, (bottom - 0.66) / height)
        self.help_art = fig.text(tx, (bottom - 0.96) / height,
                                 "keys  1–4 method  ·  o compat  ·  f shape  ·  +/− speed  ·  "
                                 "space pause  ·  r reset  ·  q quit",
                                 ha="left", va="top", fontsize=9, color=c["muted"])
        self._title_chars = int(width * 8.5)
        self._marker_sizes()
        self.cids = [fig.canvas.mpl_connect("motion_notify_event", self.on_motion),
                     fig.canvas.mpl_connect("button_press_event", self.on_click),
                     fig.canvas.mpl_connect("key_press_event", self.on_key),
                     fig.canvas.mpl_connect("resize_event", self._on_resize)]
        self.redraw()

    # -- layout -----------------------------------------------------------------------------
    @staticmethod
    def _layout(rows: int, cols: int) -> Tuple[float, float, float, float, float]:
        top, bottom = 0.5, 1.22
        width = 11.0 if cols >= 30 else 9.0
        map_h = width * 0.94 * rows / cols
        if map_h > 7.0:
            map_h = 7.0
            width = max(9.0, map_h * cols / rows / 0.94)
        return width, map_h + top + bottom, map_h, top, bottom

    def _draw_map(self) -> None:
        import numpy as np
        from matplotlib.colors import to_rgba

        g, ax = self.session.graph, self.ax
        img = np.empty((g.rows, g.cols, 4))
        img[:, :] = to_rgba(COLORS["hole"])
        for (x, y) in self.session.free:
            if 0 <= x < g.cols and 0 <= y < g.rows:
                img[y, x] = to_rgba(COLORS["free"])
        ax.imshow(img, origin="upper", extent=(-0.5, g.cols - 0.5, g.rows - 0.5, -0.5),
                  interpolation="nearest", zorder=0)
        ax.set_xlim(-0.5, g.cols - 0.5)
        ax.set_ylim(g.rows - 0.5, -0.5)
        ax.set_aspect("equal")
        ax.set_xticks([x - 0.5 for x in range(1, g.cols)], minor=True)
        ax.set_yticks([y - 0.5 for y in range(1, g.rows)], minor=True)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.tick_params(which="both", length=0)
        ax.grid(which="minor", color=COLORS["gridline"], linewidth=0.6, zorder=1)
        ax.set_axisbelow(False)
        for sp in ax.spines.values():
            sp.set_color(COLORS["frame"])
            sp.set_linewidth(1.0)

    @staticmethod
    def _legend(fig: Any, x: float, y: float) -> None:
        from matplotlib.lines import Line2D

        c = COLORS
        handles = [
            Line2D([], [], ls="", marker="o", ms=8, mfc=c["agent"], mec=c["agent_edge"]),
            Line2D([], [], ls="", marker="o", ms=9, mfc="none", mec=c["ghost"], mew=1.4),
            Line2D([], [], ls="", marker="s", ms=9, mfc=c["goal"], mec=c["goal"]),
            Line2D([], [], color=c["path"], lw=1.2, alpha=0.6),
            Line2D([], [], ls="", marker="x", ms=7, mec=c["meet"], mew=1.8),
        ]
        labels = ["robot", "formation (mouse)", "planned goals", "remaining path", "meet"]
        fig.legend(handles, labels, loc="upper left", bbox_to_anchor=(x, y), ncol=5, frameon=False,
                   fontsize=9, handletextpad=0.3, columnspacing=1.1, borderaxespad=0.0, borderpad=0.0,
                   labelcolor=c["muted"])

    def _cell_points(self) -> float:
        bbox = self.ax.get_position(original=True)
        g = self.session.graph
        w_in = bbox.width * self.fig.get_figwidth()
        h_in = bbox.height * self.fig.get_figheight()
        return 72.0 * min(w_in / max(1, g.cols), h_in / max(1, g.rows))  # aspect "equal"

    def _marker_sizes(self) -> None:
        cp = self._cell_points()
        self.agent_art.set_sizes([(0.72 * cp) ** 2])
        self.agent_art.set_linewidths([max(0.4, 0.06 * cp)])
        self.ghost_art.set_sizes([(0.78 * cp) ** 2])
        self.ghost_art.set_linewidths([max(0.8, 0.09 * cp)])
        self.goal_art.set_sizes([(0.98 * cp) ** 2])
        self.meet_art.set_sizes([(0.9 * cp) ** 2])
        self.path_art.set_linewidths([max(0.6, min(1.6, 0.1 * cp))])

    def _on_resize(self, event: Any) -> None:
        self._marker_sizes()

    # -- events -------------------------------------------------------------------------------
    def _cell(self, event: Any) -> Optional[Cell]:
        if getattr(event, "inaxes", None) is not self.ax:
            return None
        x, y = getattr(event, "xdata", None), getattr(event, "ydata", None)
        if x is None or y is None:
            return None
        return (int(round(x)), int(round(y)))

    def on_motion(self, event: Any) -> None:
        cell = self._cell(event)
        if cell is not None and self.session.hover(cell, self.clock()):
            self._refresh()

    def on_click(self, event: Any) -> None:
        cell = self._cell(event)
        if cell is not None and getattr(event, "button", 1) in (1, None):
            self.session.click(cell)
            self._refresh()

    def on_key(self, event: Any) -> None:
        key = getattr(event, "key", None)
        s = self.session
        if key in ("1", "2", "3", "4"):
            s.set_method(VIEWER_METHODS[int(key) - 1])
        elif key == "o":
            s.toggle_compat()
        elif key in (" ", "space"):
            self.paused = not self.paused
            s.message = "paused" if self.paused else "resumed"
        elif key == "r":
            s.reset()
        elif key == "f":
            s.next_shape()
        elif key in ("+", "="):
            self.speed = min(40.0, self.speed * 1.5)
            s.message = "speed %.1f steps/s" % self.speed
        elif key in ("-", "_"):
            self.speed = max(0.5, self.speed / 1.5)
            s.message = "speed %.1f steps/s" % self.speed
        elif key in ("q", "escape"):
            try:
                import matplotlib.pyplot as plt

                plt.close(self.fig)
            except Exception:  # pragma: no cover - headless figure
                pass
            return
        else:
            return
        self._refresh()

    def tick(self, *_: Any) -> List[Any]:
        """Timer callback: advance the animation by the elapsed time, run the debounce, redraw."""
        now = self.clock()
        dt = 0.0 if self._last_tick is None else min(0.25, max(0.0, now - self._last_tick))
        self._last_tick = now
        s = self.session
        if not self.paused:
            s.advance(dt * self.speed)
        s.poll(now)
        s.service()
        self.redraw()
        return []

    # -- drawing ------------------------------------------------------------------------------
    def redraw(self) -> None:
        import numpy as np

        s, c = self.session, COLORS
        xy = s.current_xy()
        self.agent_art.set_offsets(np.array(xy, dtype=float).reshape(-1, 2))
        red = s.meeting_robots()
        self.agent_art.set_facecolors([c["meet"] if k in red else c["agent"] for k in range(s.n)])
        ghost = s.ghost_cells()
        self.ghost_art.set_offsets(np.array(ghost, dtype=float).reshape(-1, 2))
        goals = [s.graph.xy(v) for v in s.goals] if s.goals else []
        self.goal_art.set_offsets(np.array(goals, dtype=float).reshape(-1, 2))
        self.path_art.set_segments([np.array(p) for p in s.remaining_paths() if p])
        self.meet_art.set_offsets(np.array(s.meet_cells(), dtype=float).reshape(-1, 2))
        title = s.title if len(s.title) <= self._title_chars else s.title[:self._title_chars - 1] + "…"
        self.title_art.set_text(title)
        self.status_art.set_text(s.status_line())
        st = s.stats()
        self.status_art.set_color(c["meet"] if st.get("collisions") else c["text"])
        mode = "%s  ·  compat %s  ·  shape %s%s  ·  %.3g steps/s%s" % (
            s.method, s.compat, s.shape.name, "" if s.ghost_exact else " (fits nowhere: projected)",
            self.speed, "  ·  paused" if self.paused else "")
        self.mode_art.set_text(mode)
        self.message_art.set_text(s.message)

    def _refresh(self) -> None:
        self.redraw()
        if self.interactive:
            self.fig.canvas.draw_idle()

    # -- output -------------------------------------------------------------------------------
    def start(self, interval_ms: int = 30) -> Any:
        """Start the animation timer (``FuncAnimation``); keep the returned object alive."""
        from matplotlib.animation import FuncAnimation

        self._last_tick = None
        self.anim = FuncAnimation(self.fig, self.tick, interval=interval_ms, blit=False,
                                  cache_frame_data=False)
        return self.anim

    def save_png(self, path: str, dpi: int = 110) -> None:
        self.redraw()
        self.fig.savefig(path, dpi=dpi, facecolor=self.fig.get_facecolor())

    def frame_image(self, dpi: int = 80) -> Any:
        """The current frame as a ``PIL.Image`` (RGB)."""
        import io

        from PIL import Image

        self.redraw()
        buf = io.BytesIO()
        self.fig.savefig(buf, format="png", dpi=dpi, facecolor=self.fig.get_facecolor())
        buf.seek(0)
        return Image.open(buf).convert("RGB")


# ---------------------------------------------------------------------------------------------
# building sessions, CLI
# ---------------------------------------------------------------------------------------------


def _random_agents(graph: Graph, n: int, seed: int) -> List[int]:
    verts = sorted(v for v in graph.coords if graph.xy(v) is not None)
    if n > len(verts):
        raise ValueError("%d agents do not fit on %d vertices" % (n, len(verts)))
    return random.Random(seed).sample(verts, n)


def build_session(map_id: Optional[str] = "uiuc", *, random_size: Optional[Sequence[int]] = None,
                  agents: Optional[int] = None, holes: float = 0.0, seed: Optional[int] = None,
                  stage: Any = 0, method: str = "ordered_move", compat: str = "fixed",
                  shape: str = "auto", word: Optional[str] = None,
                  debounce: float = DEBOUNCE_S) -> Session:
    """A :class:`Session` for a built-in map (robots at the stage's starts, formation = the
    stage's goals, the other stages' goal shapes and the built-in shapes reachable with ``f``) or
    a seeded random grid (``random_size=(rows, cols)``, the original GUI's generator).

    ``shape``: ``auto`` (the map's goals; ``block`` on random grids), ``map``, ``block``,
    ``diamond`` or ``disk``; ``word`` overrides it (robots are re-placed at random if the word
    has a different number of cells than the map has robots).
    """
    note = ""
    map_shapes: List[Shape] = []
    if random_size is not None:
        rows, cols = int(random_size[0]), int(random_size[1])
        if not 0.0 <= holes < 100.0:
            raise ValueError("--holes must be in [0, 100)")
        n = 20 if agents is None else agents
        variant = "distributed" if method == "distributed" else "central"
        g, sets = random_grid_instance(rows, cols, n, holes=holes > 0, seed=1 if seed is None else seed,
                                       variant=variant, compat="fixed", hole_fraction=holes / 100.0)
        starts = list(sets.starts)
        map_shapes.append(Shape.absolute("random goals", [g.xy(v) for v in sets.goals]))  # type: ignore[misc]
        title = "random %dx%d grid, %d robots, %g%% holes, seed %d" % (rows, cols, n, holes,
                                                                      1 if seed is None else seed)
    else:
        spec = load_map(map_id or "uiuc")
        g = spec.build_graph(seed=seed, compat="fixed", order="java")
        title = "%s: %s" % (spec.id, spec.title)
        if spec.stages:
            st = spec.stage(stage)
            starts = [g.get_id(x, y) for x, y in st.starts]
            seen: List[Tuple[Cell, ...]] = []
            for s in [st] + [s for s in spec.stages if s is not st]:
                key = tuple(sorted(s.goals))
                if key not in seen:
                    seen.append(key)
                    map_shapes.append(Shape.absolute(s.label.split("->")[-1].strip() or s.name, s.goals))
            if len(set(starts)) != len(starts) or len(map_shapes[0].cells) != len(starts):
                raise ValueError("map %s stage %s has repeated starts or goals" % (spec.id, st.name))
            if agents is not None and agents != len(starts):
                starts = _random_agents(g, agents, 1 if seed is None else seed)
                map_shapes = []
                note = "random robots"
        else:
            starts = _random_agents(g, 20 if agents is None else agents, 1 if seed is None else seed)
    n = len(starts)
    builtins = [Shape("block", shape_cells("block", n)), Shape("diamond", shape_cells("diamond", n)),
                Shape("disk", shape_cells("disk", n))]
    if word:
        wshape = Shape(word.upper(), word_cells(word))
        if wshape.n != n:
            starts = _random_agents(g, wshape.n, 1 if seed is None else seed)
            n = wshape.n
            map_shapes = []
            builtins = [Shape("block", shape_cells("block", n)), Shape("diamond", shape_cells("diamond", n))]
            note = "%d random robots for the word" % n
        shapes = [wshape] + map_shapes + builtins
    else:
        if shape == "auto":
            shape = "block" if random_size is not None or not map_shapes else "map"
        if shape == "map":
            if not map_shapes:
                raise ValueError("this map has no goal formation; use --shape block|diamond|disk or --word")
            shapes = map_shapes + builtins
        else:
            first = [b for b in builtins if b.name == shape]
            if not first:
                raise ValueError("unknown shape %r" % shape)
            shapes = first + [b for b in builtins if b.name != shape] + map_shapes
    s = Session(g, starts, shapes, method=method, compat=compat, title=title, debounce=debounce)
    if note:
        s.message = note
    return s


def _cell_arg(text: str) -> Cell:
    parts = text.replace(" ", "").split(",")
    if len(parts) != 2 or not all(p.lstrip("-").isdigit() for p in parts):
        raise argparse.ArgumentTypeError("expected X,Y (column,row), got %r" % text)
    return (int(parts[0]), int(parts[1]))


def build_parser() -> argparse.ArgumentParser:
    from .__main__ import _rows_cols, _stage

    p = argparse.ArgumentParser(prog="python -m optimal_formation viewer",
                                description="Live viewer: the goal formation follows the mouse; robots "
                                            "replan from where they are (keys: 1-4 method, o compat, "
                                            "f shape, +/- speed, space pause, r reset).")
    src = p.add_mutually_exclusive_group()
    src.add_argument("--map", metavar="ID", default=None, help="built-in map id (default uiuc)")
    src.add_argument("--random", metavar="ROWSxCOLS", type=_rows_cols, help="seeded random grid instance")
    p.add_argument("--stage", type=_stage, default=0, help="map stage whose starts/goals are used (default 0)")
    p.add_argument("--agents", type=int, default=None, help="number of robots (random grid: default 20)")
    p.add_argument("--holes", type=float, default=0.0, metavar="PCT", help="random grid: percent of holes")
    p.add_argument("--seed", type=int, default=None, help="random instance / hole band seed (default 1)")
    p.add_argument("--method", choices=VIEWER_METHODS, default="ordered_move")
    p.add_argument("--compat", choices=("fixed", "original"), default="fixed")
    p.add_argument("--shape", choices=("auto", "map", "block", "diamond", "disk"), default="auto",
                   help="formation (default: the map's goal formation; block on random grids)")
    p.add_argument("--word", metavar="TEXT", default=None, help="use TEXT (5-row font) as the formation")
    p.add_argument("--speed", type=float, default=5.0, help="animation speed in steps per second")
    p.add_argument("--headless", action="store_true", help="render with Agg instead of opening a window")
    p.add_argument("--save", metavar="PATH", default=None, help="headless: write a .png frame or a .gif")
    p.add_argument("--cursor", type=_cell_arg, default=None, metavar="X,Y",
                   help="headless: cursor cell of the first plan (default: the map's placement)")
    p.add_argument("--then", type=_cell_arg, default=None, metavar="X,Y",
                   help="headless: move the cursor here at --at and replan mid-motion")
    p.add_argument("--hover", type=_cell_arg, default=None, metavar="X,Y",
                   help="headless .png: the cursor is over this cell (ghost drawn, not yet planned)")
    p.add_argument("--at", type=float, default=0.4, metavar="FRACTION",
                   help="headless: when to snapshot / move the cursor, as a fraction of the makespan")
    return p


def run_headless(session: Session, save: Optional[str] = None, *, cursor: Optional[Cell] = None,
                 then: Optional[Cell] = None, at: float = 0.4, speed: float = 5.0,
                 hover: Optional[Cell] = None, out: Any = None) -> ViewerApp:
    """Plan to the formation nearest ``cursor``, optionally re-target to ``then`` at ``at`` x the
    makespan (the viewer replans mid-motion), and write ``save``: a ``.png`` frame (at ``at``, or
    half-way through the second plan with ``then``) or a ``.gif`` of the whole motion. Needs no
    display (the figure is drawn on an Agg canvas)."""
    app = ViewerApp(session, speed=speed, clock=lambda: 0.0)  # a Figure on an Agg canvas
    if cursor is not None:
        session.click(cursor)
    else:
        session.request_replan("start")
    if session.result is None:
        raise ValueError(session.message or "no plan")
    stop = max(0, int(round(at * session.end_step)))

    def retarget() -> None:
        if then is not None:
            session.hover(then, 0.0)
            session.poll(session.debounce)  # the cursor rested

    if save is not None and save.lower().endswith(".gif"):
        sub, fps = 3, 12
        frames = [app.frame_image()] * 4
        retargeted = then is None
        limit = 4000
        while len(frames) < limit and (session.moving or not retargeted):
            if not retargeted and session.t >= stop:
                retarget()
                retargeted = True
                continue
            session.advance(1.0 / sub)
            frames.append(app.frame_image())
        frames += [frames[-1]] * 10
        frames[0].save(save, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0,
                       optimize=True)
    else:
        session.advance(stop)
        if then is not None:
            retarget()
            session.advance(0.5 * session.end_step)
        if hover is not None:
            session.hover(hover, 0.0)  # the ghost follows; the debounce has not fired yet
        if save is not None:
            app.save_png(save)
        else:
            app.fig.canvas.draw()
    if out is not None:
        out.write(session.status_line().replace("  ·  ", ", ") + "\n")
    return app


#: matplotlib backends that cannot open a window (matplotlib falls back to ``agg`` without a display).
NON_INTERACTIVE_BACKENDS = frozenset({"agg", "cairo", "pdf", "pgf", "ps", "svg", "template"})


def interactive_backend() -> Optional[str]:
    """The current matplotlib backend if it can open a window, else ``None``."""
    import matplotlib

    name = str(matplotlib.get_backend())
    return None if name.lower() in NON_INTERACTIVE_BACKENDS else name


def run_interactive(session: Session, speed: float = 5.0) -> ViewerApp:
    """Open a pyplot window (the default backend) and run the viewer until it is closed."""
    import matplotlib.pyplot as plt

    fig = plt.figure()
    try:
        fig.canvas.manager.set_window_title("optimal_formation viewer")
        fig.canvas.mpl_disconnect(fig.canvas.manager.key_press_handler_id)  # our keys, not pan/zoom
    except AttributeError:
        pass
    app = ViewerApp(session, fig, speed=speed, interactive=True)
    session.request_replan("start")
    app.start()
    plt.show()
    return app


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(list(sys.argv[1:] if argv is None else argv))
    try:
        import matplotlib
    except ImportError as e:
        sys.stderr.write("the viewer needs matplotlib (%s); install the 'viewer' extra\n" % e)
        return 2
    try:
        session = build_session(args.map, random_size=args.random, agents=args.agents, holes=args.holes,
                                seed=args.seed, stage=args.stage, method=args.method, compat=args.compat,
                                shape=args.shape, word=args.word)
        if args.headless or args.save:
            run_headless(session, args.save, cursor=args.cursor, then=args.then, at=args.at,
                         speed=args.speed, hover=args.hover, out=sys.stdout)
        elif interactive_backend() is None:
            sys.stderr.write("no display: matplotlib backend %r cannot open a window; use --headless "
                             "--save out.gif (or out.png) instead\n" % matplotlib.get_backend())
            return 2
        else:  # pragma: no cover - needs a display
            run_interactive(session, args.speed)
    except (ValueError, KeyError) as e:
        sys.stderr.write("error: %s\n" % (e.args[0] if e.args else e))
        return 2
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
