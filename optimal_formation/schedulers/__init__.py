"""Schedulers: turn a path set into collision-free joint motion (docs/DESIGN.md sec. 4).

=================  ===============================================================  =========
method             source                                                           input
=================  ===============================================================  =========
``ordered_move``   CDC'12 code ``orderedMove`` (CS FormationControlSystem.java:      path set
                   2954-2979), the Sec. V-C heuristic of Tables I/III and the video
``schedule5``      CDC'12 Schedule 5 (paper; not in the code, issue Q4)            path set
``algorithm2``     CDC'13 Algorithm 2 (paper; not in the code, issue Q3)           path set
``distributed``    CDC'13 Schedule 12 as coded (DS FormationControlSystem.java:     path set
                   186-302, lazy goal switch)
``legacy_greedy``  pre-paper ``planPaths`` + ``move()`` (CS FCS:2851-3266)          start/goal
                                                                                    sets
=================  ===============================================================  =========

Every scheduler returns a :class:`~optimal_formation.schedulers.common.Schedule`
(``positions[t][i]``). :func:`schedule` dispatches on the method name for a
:class:`~optimal_formation.planning.PathSet`; ``legacy_greedy`` plans its own paths and is
reached through :func:`optimal_formation.solve` or :func:`legacy_greedy` directly.
"""
from __future__ import annotations

import inspect
from typing import Any, Callable, Dict, Optional, Sequence, Union

from .algorithm2 import Algorithm2Result, algorithm2
from .common import TERMINATIONS, Schedule
from .distributed import DistributedResult, distributed_schedule
from .legacy import legacy_greedy
from .ordered_move import ordered_move
from .schedule5 import schedule5

__all__ = [
    "METHODS",
    "PATH_SET_METHODS",
    "Schedule",
    "TERMINATIONS",
    "Algorithm2Result",
    "DistributedResult",
    "schedule",
    "ordered_move",
    "schedule5",
    "algorithm2",
    "distributed_schedule",
    "legacy_greedy",
    "check_options",
]

#: Schedulers that take a path set (:func:`schedule`).
PATH_SET_METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")
#: Every scheduler name accepted by :func:`optimal_formation.solve`.
METHODS = PATH_SET_METHODS + ("legacy_greedy",)


def _check_method(method: str) -> None:
    if method not in METHODS:
        raise ValueError("unknown method %r; choose one of %s" % (method, ", ".join(METHODS)))


#: Arguments that :func:`schedule` itself supplies (not user options).
_SUPPLIED = {"paths", "Q", "compat", "order", "graph", "sets"}


def check_options(method: str, options: Dict[str, Any]) -> None:
    """Raise ``ValueError`` (not ``TypeError``) for options the scheduler ``method`` does not
    take, e.g. ``max_steps`` for ``schedule5``/``algorithm2``, whose makespans are bounded by
    construction (n + l - 1) and have no step cap."""
    fn: Callable[..., Any] = {"ordered_move": ordered_move, "schedule5": schedule5, "algorithm2": algorithm2,
                              "distributed": distributed_schedule, "legacy_greedy": legacy_greedy}[method]
    accepted = set(inspect.signature(fn).parameters) - _SUPPLIED
    bad = sorted(set(options) - accepted)
    if bad:
        raise ValueError("method %r does not take option(s) %s (it accepts: %s)"
                         % (method, ", ".join(bad), ", ".join(sorted(accepted)) or "none"))


def schedule(
    path_set: Any,
    method: str = "ordered_move",
    *,
    compat: str = "fixed",
    order: Optional[str] = None,
    graph: Any = None,
    **options: Any,
) -> Schedule:
    """Schedule a path set with one of :data:`PATH_SET_METHODS`.

    Parameters
    ----------
    path_set:
        A :class:`~optimal_formation.planning.PathSet` (from :func:`~optimal_formation.plan`), or a
        plain sequence of vertex paths in robot order (then ``graph`` may be given for the
        coordinate helpers and checks).
    method:
        ``"ordered_move"`` | ``"schedule5"`` | ``"algorithm2"`` | ``"distributed"``.
        ``ordered_move`` and ``schedule5`` use the Lemma-6 priority order
        (``PathSet.ordered_paths``; computed with
        :func:`~optimal_formation.planning.lemma6_update` when the path set has none and
        ``method="schedule5"``, whose guarantees need it). ``distributed`` and ``algorithm2`` use
        :attr:`PathSet.paths` in robot order. A plain path list is used as given: in fixed mode
        ``schedule5`` raises ``ValueError`` unless it is in a Lemma-6 order (order it with
        :func:`~optimal_formation.planning.order_injected_paths`), and every scheduler raises
        ``ValueError`` on input that is not a distance-optimal path set once it detects it.
    compat:
        ``"original"`` reproduces the original code (``ordered_move``, ``distributed``);
        ``"fixed"`` (default) is its repaired version. The paper-only schedulers
        (``schedule5``, ``algorithm2``) have no original implementation and give the same result
        in both modes.
    order:
        ``"java"`` or ``"sorted"`` tie-breaks for ``distributed`` (default: the path set's /
        graph's order, else ``"java"``). The other schedulers take their tie-breaks from the
        path order.
    options:
        Passed to the scheduler (e.g. ``max_steps``/``idle_limit`` for ``ordered_move`` and
        ``distributed``, ``tie_break``/``dc`` for ``algorithm2``).
    """
    _check_method(method)
    if compat not in ("original", "fixed"):
        raise ValueError("compat must be 'original' or 'fixed', got %r" % (compat,))
    if method != "legacy_greedy":
        check_options(method, options)
    if method == "legacy_greedy":
        raise ValueError("legacy_greedy plans its own (greedy) paths; use optimal_formation.solve(...) "
                         "or schedulers.legacy_greedy(graph, start_goal_sets)")
    paths: Sequence[Sequence[int]]
    if hasattr(path_set, "paths") and hasattr(path_set, "graph"):
        g = graph if graph is not None else path_set.graph
        if order is None:
            order = getattr(path_set, "order", None) or getattr(g, "order", "java")
        if method == "schedule5" and getattr(path_set, "ordered_paths", None) is None:
            from ..planning import lemma6_update  # local: planning is heavier than the schedulers

            matched = [p for p in (path_set.matched_paths or []) if p is not None]
            paths, _ = lemma6_update(g, matched, path_set.sources, path_set.targets,
                                     path_set.compat, g.order)
        else:
            paths = path_set.paths
    else:
        g = graph
        paths = [list(p) for p in path_set]
        if order is None:
            order = getattr(g, "order", None) or "java"
    if compat == "original" and order != "java":
        raise ValueError('compat="original" requires order="java" (docs/DESIGN.md sec. 3)')

    if method == "ordered_move":
        return ordered_move(paths, compat=compat, graph=g, **options)
    if method == "schedule5":
        return schedule5(paths, compat=compat, graph=g, **options)
    if method == "algorithm2":
        res: Union[Algorithm2Result, Schedule] = algorithm2(paths, graph=g, **options)
        res.compat = compat
        return res
    return distributed_schedule(paths, compat=compat, order=order, graph=g, **options)
