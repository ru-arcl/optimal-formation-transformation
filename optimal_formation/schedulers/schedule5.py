"""CDC'12 Schedule 5 (Algorithm 1, lines 6-8): the paper's reference schedule.

Not in the original code (issue Q4: the GUI runs :mod:`.ordered_move`). With the paths in a
Lemma-6 order ``q_1, ..., q_n`` (:func:`optimal_formation.planning.plan`), robot ``i`` (1-based)
waits at its start until ``t = i - 1`` and then follows ``q_i`` without stopping. In 0-based
terms robot ``i`` is at ``q_i[clamp(t - i, 0, |q_i|)]`` at time ``t``.

Guarantees (CDC'12 Lemma 7 and Theorem 8) for Lemma-6-ordered paths:

* collision-free: ``q_i`` never passes the start of a later robot (the Lemma-6 BFS stops at the
  *first* reachable remaining start) nor the goal of an earlier one (that goal was standalone),
  and when ``q_i`` passes the goal ``g_k`` of a later robot ``k`` it does so at
  ``t = i + d(s_i, g_k) < k + d(s_k, g_k)`` (``d(s_i, g_k) <= d(s_k, g_k)`` because ``q_i`` is a
  shortest start-to-standalone-goal path of the DAG), i.e. before ``k`` arrives;
* distance-optimal: robots only follow their paths, total = ``sum |q_i|``;
* makespan ``<= n + l - 1``: robot ``i`` arrives at ``i + |q_i| <= (n - 1) + l``.

Both properties are checked on random instances by the tests (``optimal_formation.check``).
"""
from __future__ import annotations

from typing import Any, List, Sequence

from .common import Schedule

__all__ = ["schedule5", "schedule5_positions"]


def schedule5_positions(paths: Sequence[Sequence[int]]) -> List[List[int]]:
    """``positions[t][i] = q_i[clamp(t - i, 0, |q_i|)]`` for ``t = 0..makespan``."""
    for k, p in enumerate(paths):
        if len(p) == 0:
            raise ValueError("path %d is empty" % k)
    makespan = max((i + len(p) - 1 for i, p in enumerate(paths) if len(p) > 1), default=0)
    return [[p[min(max(t - i, 0), len(p) - 1)] for i, p in enumerate(paths)] for t in range(makespan + 1)]


def schedule5(paths: Sequence[Sequence[int]], *, compat: str = "fixed", graph: Any = None) -> Schedule:
    """Strict Schedule 5 on ``paths`` (priority order).

    The original code has no Schedule 5, so both modes compute the paper's schedule; they differ
    only in input validation. ``compat="fixed"`` guarantees what the module docstring promises
    and therefore raises ``ValueError`` when the starts or the goals are not distinct, or when
    the paths are not in a Lemma-6 order (the strict schedule would collide, e.g. CDC'13 Fig. 3's
    ``Q`` as drawn); order a given path set first with
    :func:`optimal_formation.planning.order_injected_paths` (or plan it with
    :func:`optimal_formation.plan`). ``compat="original"`` schedules any input as given and
    leaves collisions to the checks."""
    if compat not in ("original", "fixed"):
        raise ValueError("compat must be 'original' or 'fixed'")
    positions = schedule5_positions(paths)
    if compat == "fixed":
        if len({p[0] for p in paths}) != len(paths) or len({p[-1] for p in paths}) != len(paths):
            raise ValueError("schedule5: starts and goals must be distinct vertices")
        from ..check import find_head_ons, find_meets  # local: check is not needed otherwise

        conflicts = find_meets(positions) + find_head_ons(positions)
        if conflicts:
            raise ValueError("schedule5: the paths are not in a Lemma-6 order (the strict schedule collides "
                             "at t=%d); order them with Lemma 6 first (order_injected_paths)" % conflicts[0][0])
    return Schedule(positions=positions, paths=[list(p) for p in paths], graph=graph,
                    scheduler="schedule5", compat=compat, terminated="done")
