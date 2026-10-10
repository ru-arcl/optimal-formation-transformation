"""The result type shared by all schedulers.

A :class:`Schedule` is the sequence of joint states ``positions[t][i]`` = vertex id of robot ``i``
after ``t`` time steps (``positions[0]`` = the starts), plus what the scheduler started from and
how it ended. Robot indices are scheduler specific (docs/DESIGN.md sec. 4; golden README):
``ordered_move`` / ``schedule5`` use the Lemma-6 priority order, the legacy pipeline the
``startLocationSet`` order.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from .. import check as _check
from .._java import JavaArrayIndexOutOfBoundsException

__all__ = ["Schedule", "TERMINATIONS", "original_render"]

#: ``done`` (every robot at its goal), ``step_cap`` (``max_steps`` reached), ``no_progress``
#: (``idle_limit`` consecutive steps in which no robot changed its vertex: the original would spin
#: forever), ``plan_only`` (``max_steps=0``), ``exception`` (``compat="original"`` reproduced a
#: Java exception; the partial schedule is attached to it as ``.schedule``).
TERMINATIONS = ("done", "step_cap", "no_progress", "plan_only", "exception")

#: Where ``render`` is called at the end of every GUI tick, per original code path.
_RENDER_SITES = {
    "central": "FormationControlSystem.render:3515 <- runSimulation:256",
    "legacy": "FormationControlSystem.render:3515 <- runGenericSimulation:2807",
    "distributed": "distributed FormationControlSystem.render:419 <- runSimulation:64",
}


def original_render(graph: Any, site: str) -> None:
    """The ``render(g2d)`` call that ends every GUI tick of the original (CS
    FormationControlSystem.java:256 / :2807, DS FormationControlSystem.java:64), reduced to the
    only part that can fail: ``Graph.paint`` (Graph.java:289-311, identical in both copies) on a
    *generic* graph starts a drawing BFS at ``idVertexMap.values().toArray()[0]``, which throws
    ``ArrayIndexOutOfBoundsException`` when the graph has no vertex left (e.g. 100% random holes,
    or every cell removed). See docs/notes/original-code-issues.md Q32.

    Called by the schedulers in ``compat="original"`` only, after each tick; ``graph=None`` (no
    graph attached) is a no-op.
    """
    if graph is not None and getattr(graph, "generic", False) and len(graph) == 0:
        raise JavaArrayIndexOutOfBoundsException(
            "Graph.paint: the generic graph has no vertex, idVertexMap.values().toArray()[0] "
            "(Graph.java:309; %s)" % _RENDER_SITES[site])


@dataclass
class Schedule:
    """Joint positions over time and bookkeeping.

    Attributes
    ----------
    positions:
        ``positions[t][i]``: vertex of robot ``i`` after ``t`` steps (``-1`` stands for a Java
        ``null`` vertex in the legacy pipeline on graphs with holes).
    paths:
        The paths the scheduler started from, ``paths[i]`` for robot ``i`` (the legacy pipeline:
        its initial greedy plan).
    graph:
        The graph (used by the ``(x, y)`` helpers and the checks); may be ``None``.
    scheduler, compat:
        Which scheduler produced it, in which mode.
    terminated:
        One of :data:`TERMINATIONS`.
    fcs_moves:
        The original code's own step counter (``moves``; ``orderedMove`` increments it once per
        round in which some robot moved, CS FormationControlSystem.java:2972-2975; the legacy
        ``move()`` never increments it), or ``None``.
    events:
        Scheduler specific records (goal switches, hand-offs, ...), each a dict with key ``"t"``.
    log:
        Lines the original appends to the GUI's information pane (``GlobalConstants.sysInfo``).
    """

    positions: List[List[int]]
    paths: List[List[int]]
    graph: Any = None
    scheduler: str = ""
    compat: str = "fixed"
    terminated: str = "done"
    fcs_moves: Optional[int] = None
    events: List[Dict[str, Any]] = field(default_factory=list)
    log: List[str] = field(default_factory=list)

    # ------------------------------------------------------------------ basic metrics
    @property
    def n(self) -> int:
        return len(self.positions[0]) if self.positions else 0

    @property
    def steps_executed(self) -> int:
        """Number of recorded steps (including steps without motion)."""
        return max(0, len(self.positions) - 1)

    @property
    def makespan(self) -> int:
        """Last time step in which some robot moved."""
        m = 0
        for t in range(1, len(self.positions)):
            if self.positions[t] != self.positions[t - 1]:
                m = t
        return m

    @property
    def total_distance(self) -> int:
        """Number of unit moves (sum over robots of the edges traversed)."""
        return sum(sum(1 for a, b in zip(self.positions[t - 1], self.positions[t]) if a != b)
                   for t in range(1, len(self.positions)))

    @property
    def total_path_length(self) -> int:
        """Total length (edges) of :attr:`paths`."""
        return sum(max(0, len(p) - 1) for p in self.paths)

    @property
    def final_positions(self) -> List[int]:
        return list(self.positions[-1]) if self.positions else []

    def trajectories(self) -> List[List[int]]:
        """``traj[i][t]`` (transpose of :attr:`positions`)."""
        return [list(col) for col in zip(*self.positions)] if self.positions else []

    # ------------------------------------------------------------------ coordinates
    def xy(self, vid: int) -> Optional[Tuple[int, int]]:
        if self.graph is None:
            raise ValueError("schedule has no graph")
        return self.graph.xy(vid)

    def xy_positions(self) -> List[List[Optional[Tuple[int, int]]]]:
        """:attr:`positions` as ``(x, y)`` coordinates (``x`` = column, ``y`` = row)."""
        return [[self.xy(v) for v in row] for row in self.positions]

    # ------------------------------------------------------------------ checks (check.py)
    def meets(self) -> List[List[Any]]:
        """``[t, i, j, v]``: robots ``i < j`` on one vertex ``v`` after step ``t``."""
        return _check.find_meets(self.positions)

    def head_ons(self) -> List[List[int]]:
        """``[t, i, j]``: robots swapping along one edge in step ``t``."""
        return _check.find_head_ons(self.positions)

    def non_unit_moves(self) -> List[List[Any]]:
        if self.graph is None:
            raise ValueError("schedule has no graph")
        return _check.find_non_unit_moves(self.graph, self.positions)

    @property
    def collision_free(self) -> bool:
        return not self.meets() and not self.head_ons()

    def check(self, starts: Optional[List[int]] = None, goals: Optional[List[int]] = None,
              optimal: Optional[bool] = None) -> _check.ScheduleReport:
        """:func:`optimal_formation.check.check_schedule` on this schedule (default starts/goals:
        the endpoints of :attr:`paths`)."""
        if self.graph is None:
            raise ValueError("schedule has no graph")
        if starts is None:
            starts = [p[0] for p in self.paths]
        if goals is None and self.scheduler != "legacy_greedy":
            goals = [p[-1] for p in self.paths]
        return _check.check_schedule(self.graph, self.positions, starts, goals, optimal)

    def __repr__(self) -> str:
        return ("Schedule(%s, compat=%r, n=%d, makespan=%d, total_distance=%d, terminated=%r)"
                % (self.scheduler, self.compat, self.n, self.makespan, self.total_distance, self.terminated))
