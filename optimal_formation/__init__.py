"""Distance-optimal formation path planning and scheduling on graphs.

Python port of the code behind J. Yu and S. M. LaValle, *Distance Optimal Formation Control on
Graphs with a Tight Convergence Time Guarantee* (CDC 2012) and *Shortest Path Set Induced Vertex
Ordering and its Application to Distributed Distance Optimal Formation Path Planning and Control
on Graphs* (CDC 2013). See docs/DESIGN.md for the contract.

Quick start::

    >>> import optimal_formation as of
    >>> res = of.solve("paper-example")              # CDC'12 Fig. 1, ordered_move, compat="fixed"
    >>> res.n, res.total_distance, res.makespan, res.bound
    (6, 44, 8, 16)
    >>> g = of.create_2d_grid_graph(4, 4)
    >>> res = of.solve(g, [(0, 0), (1, 0)], [(3, 3), (2, 3)], method="algorithm2")
    >>> res.collision_free, res.total_distance == res.optimal_total_distance
    (True, True)

The pieces:

* graphs: :class:`Graph`, :func:`create_2d_grid_graph`, :func:`grid_with_holes`,
  :func:`random_grid_instance` (the original's seeded GUI instances), :class:`StartGoalSets`;
* built-in scenarios of the original demos: :func:`list_maps`, :func:`load_map`;
* planning (CDC'12 Algorithm 1 + Lemma 6): :func:`plan` -> :class:`PathSet`;
* scheduling: :func:`schedule` (``ordered_move``, ``schedule5``, ``algorithm2``, ``distributed``)
  -> :class:`Schedule`; ``legacy_greedy`` through :func:`solve`;
* everything at once: :func:`solve` -> :class:`Result`;
* CDC'13 vertex ordering: :func:`distance_values`;
* independent validators: :func:`check_schedule`, :func:`validate_paths`,
  :func:`optimal_total_distance`, :func:`find_meets`, :func:`find_head_ons`;
* ``compat="original"`` raises :class:`OriginalCodeError` subclasses where the Java code throws.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from . import check as _check
from ._java import (
    JavaArrayIndexOutOfBoundsException,
    JavaIllegalArgumentException,
    JavaNullPointerException,
    OriginalCodeError,
    OriginalCodeHang,
)
from .check import (
    ScheduleReport,
    check_schedule,
    find_head_ons,
    find_meets,
    optimal_total_distance,
    validate_paths,
)
from .graph import (
    COMPAT_MODES,
    ORDER_MODES,
    Graph,
    StartGoalSets,
    create_2d_grid_graph,
    grid_with_holes,
    random_grid_instance,
)
from .maps import MapSpec, list_maps, load_map
from .ordering import distance_values
from .planning import PathSet, plan
from .schedulers import METHODS, PATH_SET_METHODS, Schedule, schedule
from .schedulers import check_options as _check_options
from .schedulers.legacy import legacy_greedy as _legacy_greedy

__version__ = "1.0.0"

__all__ = [
    "__version__",
    # graphs and instances
    "Graph",
    "StartGoalSets",
    "create_2d_grid_graph",
    "grid_with_holes",
    "random_grid_instance",
    "MapSpec",
    "list_maps",
    "load_map",
    # pipeline
    "plan",
    "PathSet",
    "schedule",
    "Schedule",
    "solve",
    "Result",
    "METHODS",
    "PATH_SET_METHODS",
    "COMPAT_MODES",
    "ORDER_MODES",
    "distance_values",
    # validators
    "check_schedule",
    "ScheduleReport",
    "validate_paths",
    "optimal_total_distance",
    "find_meets",
    "find_head_ons",
    # original-code exceptions
    "OriginalCodeError",
    "OriginalCodeHang",
    "JavaNullPointerException",
    "JavaArrayIndexOutOfBoundsException",
    "JavaIllegalArgumentException",
]

Vertex = Union[int, Tuple[int, int]]


@dataclass
class Result:
    """Output of :func:`solve`.

    Attributes
    ----------
    graph:
        The graph the instance lives on.
    starts, goals:
        Accepted start/goal vertex ids, in ``addStartAndEnd`` call order.
    sets:
        The :class:`StartGoalSets`. ``sets.rejected`` counts ``addStartAndEnd`` calls the
        original's rules rejected: for map data, pairs that were skipped (see :func:`solve`); for
        :func:`random_grid_instance`, random draws that were retried.
    path_set:
        The :class:`PathSet` that was scheduled (``None`` for ``legacy_greedy``).
    schedule:
        The :class:`Schedule` (``positions[t][i]``).
    method, compat, order, map_id, stage:
        How it was produced (``map_id``/``stage`` only for built-in maps).
    """

    graph: Graph
    starts: List[int]
    goals: List[int]
    sets: StartGoalSets
    path_set: Optional[PathSet]
    schedule: Schedule
    method: str
    compat: str
    order: str
    map_id: Optional[str] = None
    stage: Optional[str] = None
    _ell: Optional[int] = field(default=None, init=False, repr=False, compare=False)
    _opt: Optional[int] = field(default=None, init=False, repr=False, compare=False)
    _dist: Optional[List[List[Optional[int]]]] = field(default=None, init=False, repr=False, compare=False)

    def _distances(self) -> List[List[Optional[int]]]:
        """The independent BFS distance matrix ``starts x goals`` (:func:`check.distance_matrix`),
        computed once and shared by :attr:`ell`, :attr:`optimal_total_distance` and
        :meth:`report` (one all-pairs BFS pass instead of three)."""
        if self._dist is None:
            self._dist = _check.distance_matrix(self.graph, self.starts, self.goals)
        return self._dist

    # ------------------------------------------------------------------ metrics
    @property
    def n(self) -> int:
        return len(self.starts)

    @property
    def total_distance(self) -> int:
        """Unit moves performed by all robots."""
        return self.schedule.total_distance

    @property
    def makespan(self) -> int:
        """Last time step with motion."""
        return self.schedule.makespan

    @property
    def ell(self) -> int:
        """``l = max_{s in S, t in T} dist(s, t)`` (independent BFS, :mod:`optimal_formation.check`)."""
        if self._ell is None:
            self._ell = (_check.ell(self.graph, self.starts, self.goals, self._distances()) or 0) if self.starts else 0
        return self._ell

    @property
    def bound(self) -> int:
        """``n + l - 1``, the CDC'12 makespan bound (Theorem 8 / CDC'13 Theorem 11)."""
        return self.n + self.ell - 1 if self.n else 0

    @property
    def optimal_total_distance(self) -> int:
        """Minimum total distance (independent min-cost assignment on BFS distances)."""
        if self._opt is None:
            self._opt = (optimal_total_distance(self.graph, self.starts, self.goals, dist=self._distances())
                         if self.starts else 0)
        return self._opt

    @property
    def meets(self) -> List[List[Any]]:
        return self.schedule.meets()

    @property
    def head_ons(self) -> List[List[int]]:
        return self.schedule.head_ons()

    @property
    def collision_free(self) -> bool:
        return not self.meets and not self.head_ons

    @property
    def terminated(self) -> str:
        return self.schedule.terminated

    def report(self, optimal: bool = True) -> ScheduleReport:
        """:func:`check_schedule` against the accepted starts and goals (goals not checked for
        ``legacy_greedy``, which is not a matching); ``optimal`` also computes the optimal total
        distance."""
        goals = None if self.method == "legacy_greedy" else self.goals
        return check_schedule(self.graph, self.schedule.positions, self.starts, goals,
                              optimal=optimal and goals is not None,
                              dist=None if goals is None else self._distances())

    def summary(self) -> Dict[str, Any]:
        """The headline numbers as a JSON-serializable dict."""
        rep = self.report(optimal=False)  # the optimum comes from the cached property below
        return {
            "map": self.map_id,
            "stage": self.stage,
            "method": self.method,
            "compat": self.compat,
            "order": self.order,
            "n": self.n,
            "rejected_attempts": self.sets.rejected,
            "terminated": self.terminated,
            "total_distance": self.total_distance,
            "optimal_total_distance": self.optimal_total_distance,
            "distance_optimal": self.total_distance == self.optimal_total_distance
            and rep.goals_reached and self.terminated == "done",
            "makespan": self.makespan,
            "ell": self.ell,
            "n_plus_ell_minus_1": self.bound,
            "within_bound": self.makespan <= self.bound,
            "meets": len(rep.meets),
            "head_ons": len(rep.head_on),
            "collision_free": rep.collision_free,
            "goals_reached": rep.goals_reached,
        }

    def to_dict(self, positions: bool = False) -> Dict[str, Any]:
        """:meth:`summary` plus the instance; with ``positions=True`` also the schedule as
        ``(x, y)`` coordinates (``x`` = column, ``y`` = row)."""
        d = self.summary()
        d["starts"] = [list(self.graph.xy(v) or (None, None)) for v in self.starts]
        d["goals"] = [list(self.graph.xy(v) or (None, None)) for v in self.goals]
        if positions:
            d["positions"] = [[list(self.graph.xy(v) or (None, None)) for v in row]
                              for row in self.schedule.positions]
        return d


def _vertex_id(graph: Graph, v: Vertex, compat: str = "original",
               by_xy: Optional[Dict[Tuple[int, int], int]] = None) -> int:
    """A vertex given as an id or as ``(x, y)``.

    ``compat="original"``: ``getId(x, y) = y*cols + x + 1`` without a bounds check, as the
    original's ``addStartAndEnd`` does (issue Q9: an out-of-range pair aliases another cell).
    ``"fixed"``: ``(x, y)`` is looked up among the graph's vertex coordinates (``by_xy``), so it
    works on custom graphs with coordinates too, and a cell without a vertex raises ``ValueError``.
    """
    if isinstance(v, (tuple, list)):
        if len(v) != 2:
            raise ValueError("a vertex is an id or an (x, y) pair, got %r" % (v,))
        x, y = int(v[0]), int(v[1])
        if compat == "original":
            return graph.get_id(x, y)
        if by_xy is None:
            by_xy = _xy_index(graph)
        vid = by_xy.get((x, y))
        if vid is None:
            raise ValueError("no vertex at (x, y) = (%d, %d)" % (x, y))
        return vid
    return int(v)


def _xy_index(graph: Graph) -> Dict[Tuple[int, int], int]:
    return {tuple(xy): vid for vid, xy in graph.coords.items() if xy is not None}  # type: ignore[misc]


def _check_sets_variant(sets: StartGoalSets, variant: str) -> None:
    """A :class:`StartGoalSets` built under the CDC'12 rules (starts and goals may overlap) used
    with ``method="distributed"``, whose code admits only pairs that keep the start and goal sets
    disjoint (DS FormationControlSystem.java:125-152): replay the CDC'13 rules and refuse the
    sets if any pair would have been rejected."""
    if variant != "distributed" or sets.variant == "distributed":
        return
    replay = StartGoalSets(sets.graph, "distributed", "original")
    for k, (s, t) in enumerate(zip(sets.starts, sets.goals)):
        if not replay.add_ids(s, t):
            raise ValueError("method='distributed' needs start/goal sets built under the CDC'13 rules "
                             "(starts and goals disjoint); pair %d (%d -> %d) violates them. Build the "
                             "instance with variant='distributed'." % (k, s, t))


def solve(
    graph_or_map: Union[Graph, MapSpec, str],
    starts: Optional[Union[Sequence[Vertex], StartGoalSets]] = None,
    goals: Optional[Sequence[Vertex]] = None,
    *,
    method: str = "ordered_move",
    compat: str = "fixed",
    order: Optional[str] = None,
    stage: Union[int, str] = 0,
    seed: Optional[int] = None,
    tiebreak: str = "hungarian",
    **options: Any,
) -> Result:
    """Plan and schedule one instance.

    Parameters
    ----------
    graph_or_map:
        A :class:`Graph`, a :class:`MapSpec` or the id of a built-in map (:func:`list_maps`).
    starts, goals:
        Start and goal vertices (ids or ``(x, y)`` pairs; robots are unlabeled, pairs are added
        with ``addStartAndEnd`` in the given order), or a :class:`StartGoalSets` as ``starts``
        (e.g. from :func:`random_grid_instance`). For a map they default to the stage's data.
    method:
        One of :data:`METHODS`: ``"ordered_move"`` (default; the CDC'12 code), ``"schedule5"``,
        ``"algorithm2"``, ``"distributed"`` (the CDC'13 code) or ``"legacy_greedy"``.
        ``"distributed"`` plans with the CDC'13 copy of Algorithm 1 (``plan(variant=
        "distributed")``, starts/goals in call order, no Lemma 6) and the CDC'13 start/goal rules
        (starts and goals disjoint); the others use the CDC'12 pipeline (Algorithm 1 + Lemma 6).
    compat:
        ``"fixed"`` (default) or ``"original"`` (exact reproduction, docs/DESIGN.md sec. 3).
        With ``"fixed"``, an invalid explicit start/goal pair raises ``ValueError``; map data is
        added as the original does (silently skipping a rejected pair, counted in
        ``result.sets.rejected``; only the UIUC cycle under ``"distributed"`` has one).
    order:
        ``"java"`` or ``"sorted"`` tie-breaks. Default: the graph's order for a :class:`Graph`,
        ``"java"`` otherwise. A given graph must already have this order.
    stage, seed:
        For maps: the stage (index or original method name) and the seed of the random hole band
        (``maps.DEFAULT_BAND_SEED`` if omitted).
    tiebreak:
        Matcher tie-break, ``"hungarian"`` (reference configuration) or ``"lexmin"``.
    options:
        Passed to the scheduler (e.g. ``max_steps``, ``idle_limit``, ``tie_break``).

    Raises :class:`OriginalCodeError` (``compat="original"``) or ``ValueError`` (``"fixed"``) where
    the original code would throw or hang.
    """
    if method not in METHODS:
        raise ValueError("unknown method %r; choose one of %s" % (method, ", ".join(METHODS)))
    if compat not in COMPAT_MODES:
        raise ValueError("compat must be one of %s, got %r" % (COMPAT_MODES, compat))
    if order is not None and order not in ORDER_MODES:
        raise ValueError("order must be one of %s, got %r" % (ORDER_MODES, order))
    variant = "distributed" if method == "distributed" else "central"

    map_id: Optional[str] = None
    stage_name: Optional[str] = None
    from_map = False
    if isinstance(graph_or_map, (str, MapSpec)):
        spec = load_map(graph_or_map) if isinstance(graph_or_map, str) else graph_or_map
        map_id = spec.id
        order = order or "java"
        g = spec.build_graph(seed=seed, compat=compat, order=order)
        if starts is None:
            if not spec.stages:
                raise ValueError("map %r has no start/goal data (graph only); give starts and goals" % spec.id)
            st = spec.stage(stage)
            stage_name = st.name
            starts, goals = list(st.starts), list(st.goals)
            from_map = True
    elif isinstance(graph_or_map, Graph):
        g = graph_or_map
        if order is None:
            order = g.order
        elif order != g.order:
            raise ValueError("the graph was built with order=%r, not %r" % (g.order, order))
    else:
        raise TypeError("graph_or_map must be a Graph, a MapSpec or a map id, got %r" % (type(graph_or_map),))
    if compat == "original" and order != "java":
        raise ValueError('compat="original" requires order="java" (docs/DESIGN.md sec. 3)')

    if isinstance(starts, StartGoalSets):
        if goals is not None:
            raise ValueError("give either a StartGoalSets or starts and goals")
        if starts.graph is not g:
            raise ValueError("the StartGoalSets belongs to another graph")
        sets = starts
        _check_sets_variant(sets, variant)
    else:
        if starts is None or goals is None:
            raise ValueError("starts and goals are required")
        if len(starts) != len(goals):
            raise ValueError("need as many goals as starts (%d != %d)" % (len(starts), len(goals)))
        strict = compat == "fixed" and not from_map
        sets = StartGoalSets(g, variant, compat, strict=strict)
        by_xy = _xy_index(g) if strict else None
        for s, t in zip(starts, goals):
            if strict:  # fixed mode, explicit input: coordinates looked up, never aliased
                sets.add_ids(_vertex_id(g, s, compat, by_xy), _vertex_id(g, t, compat, by_xy))
            elif isinstance(s, (tuple, list)) and isinstance(t, (tuple, list)):
                sets.add(int(s[0]), int(s[1]), int(t[0]), int(t[1]))
            else:
                sets.add_ids(_vertex_id(g, s), _vertex_id(g, t))

    _check_options(method, options)  # ValueError for options the scheduler does not take
    if method == "legacy_greedy":
        sched = _legacy_greedy(g, sets, compat=compat, **options)
        path_set = None
    else:
        path_set = plan(g, sets, compat=compat, tiebreak=tiebreak, variant=variant)
        sched = schedule(path_set, method, compat=compat, order=order, **options)
    return Result(graph=g, starts=list(sets.starts), goals=list(sets.goals), sets=sets, path_set=path_set,
                  schedule=sched, method=method, compat=compat, order=order, map_id=map_id, stage=stage_name)
