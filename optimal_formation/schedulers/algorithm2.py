"""CDC'13 Algorithm 2 (SCHEDULESHORTESTPATHS): ordering-based scheduling with eager goal switch.

Not in the original code (issue Q3: the Java demo implements the lazy Schedule 12, see
:mod:`optimal_formation.schedulers.distributed`). This is the paper's algorithm (CDC'13 p.4
(2778), Sec. IV), driven by the vertex ordering ``d_c`` of :func:`optimal_formation.ordering.distance_values`
(Theorem 8). Pseudocode, for reference::

     1: let p_i(0) = head(q_i) for all i
     2: let v_i = next(q_i, head(q_i)) for all applicable q_i
     3: let t = 1
     4: while some q_i is not fully scheduled do
     5:    while some p_i(t) is not set for the current t do
     6:       pick a candidate path q_i with largest d_c(v_i)
     7:       if v_i is not the same as any p_j(t) already assigned then
     8:          p_i(t) = v_i
     9:          v_i = next(q_i, v_i) if q_i is not fully scheduled
    10:          if v_i == tail(q_i) and v_i falls on some q_j such that q_j has yet to reach v_i then
    11:             switch(q_i, q_j)
    13:       else p_i(t) = p_i(t - 1)
    17:    t = t + 1

``switch(q_i, q_j)`` (Fig. 3): agent ``i`` sits on ``w = tail(q_i)`` which lies ahead on
``q_j``; afterwards ``q_i`` continues along ``q_j``'s remainder after ``w`` and ``q_j`` ends at
``w``. Both new paths are shortest paths, the total length is unchanged, the goal set is
unchanged (agents are indistinguishable), and ``d_c`` still respects both (the union of the
remaining paths only shrinks), so the ordering stays valid.

Ambiguities of the pseudocode (paper erratum P7) and how they are resolved here
--------------------------------------------------------------------------------
1. **Parked agents' candidacy (lines 5-7).** A fully scheduled path (agent on its tail) is
   *not* a candidate; its vertex is assigned to it (``p_j(t) = p_j(t-1)``) *before* any
   candidate is processed. Otherwise a candidate whose next vertex is an occupied tail could be
   admitted at line 7 and cause a meet.
2. **When the tail check of line 10 fires.** On arrival: the switch is considered for an agent
   that *is* on its tail (Fig. 3: "when agent a1 reaches v1, we can dynamically switch"), not one
   step earlier. It is evaluated at the start of every time step for all parked agents, before
   the candidates are processed. This is equivalent to evaluating it right after the agent was
   placed on its tail (the switch changes no decision of the remaining candidates of that step:
   the partner has not reached ``w`` yet, so its next vertex is unchanged), and it also covers
   agents that start on their goal (zero-length ``q_i``, ``head = tail``) lying on another
   path -- the literal pseudocode only tests line 10 after a move, so such an agent would block
   ``q_j`` forever.
3. **Which q_j.** Among the paths that have yet to reach ``w``, the one whose agent is closest to
   ``w`` (fewest remaining edges), ties to the lower index. Switches are repeated until no parked
   agent qualifies (each switch un-parks one agent and parks none, so at most ``n`` per step).
4. **Ties on d_c(v_i) (line 6).** The paper leaves them arbitrary. ``tie_break="low"`` (default)
   processes the lower agent index first, ``"high"`` the higher one. With ``"high"`` and the
   Fig. 1 paths in Table I's agent order, the result is Table I cell for cell (tested).

Guarantees (Theorem 11): collision-free (no meet, no head-on), every agent follows its (switched)
shortest path without detours so the total distance is optimal, makespan ``<= n + l - 1``. The
implementation asserts its invariants (no vertex assigned twice, progress every step); the tests
check the bound and collision-freedom on random instances with an independent checker.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Hashable, List, Optional, Sequence, Tuple

from ..ordering import distance_values
from .common import Schedule

__all__ = ["Algorithm2Result", "algorithm2", "TIE_BREAKS"]

V = Hashable
TIE_BREAKS = ("low", "high")


@dataclass(repr=False)
class Algorithm2Result(Schedule):
    """A :class:`~optimal_formation.schedulers.common.Schedule` plus Algorithm 2 bookkeeping.

    ``positions[t][i]`` (alias :attr:`steps`) = vertex of agent ``i`` at time ``t``
    (``positions[0]`` = heads); ``paths`` = the input ``Q``. ``switches``: ``(t, i, j, w)`` --
    before computing step ``t`` agent ``i`` (parked on ``w``) took over the rest of ``q_j`` and
    ``q_j`` now ends at ``w`` (also in :attr:`events` as ``{"t", "switch": [i, j, w]}``).
    ``dc`` = the ordering used. Vertices may be any hashable labels.
    """

    switches: List[Tuple[int, int, int, V]] = field(default_factory=list)
    dc: Dict[V, int] = field(default_factory=dict)

    @property
    def steps(self) -> List[List[V]]:
        return self.positions

    @property
    def goals(self) -> List[V]:
        return list(self.positions[-1])

    @property
    def total_moves(self) -> int:
        return self.total_distance

    def trajectory(self, i: int) -> List[V]:
        """Scheduled path ``p_i`` (with waits)."""
        return [pos[i] for pos in self.positions]


def algorithm2(
    Q: Sequence[Sequence[V]],
    dc: Optional[Dict[V, int]] = None,
    tie_break: str = "low",
    length: Optional[Callable[[V, V], int]] = None,
    graph: Any = None,
) -> Algorithm2Result:
    """Schedule the unscheduled path set ``Q`` with CDC'13 Algorithm 2.

    Parameters
    ----------
    Q:
        ``Q[i]`` = path of agent ``i`` (head ... tail): shortest paths with distinct heads and
        distinct tails and minimal total length (Algorithm 1 output, Properties 2-4).
    dc:
        The vertex ordering; default :func:`~optimal_formation.ordering.distance_values` of ``Q``
        (raises ``ValueError`` if ``Q`` admits none).
    tie_break:
        ``"low"`` or ``"high"``: which agent index goes first on equal ``d_c(v_i)``.
    length:
        Edge length for the default ``dc`` (CDC'13 Sec. VI); unit by default.
    graph:
        Optional graph, only attached to the result (coordinate helpers, ``check()``).
    """
    if tie_break not in TIE_BREAKS:
        raise ValueError("tie_break must be one of %s" % (TIE_BREAKS,))
    routes: List[List[V]] = [list(q) for q in Q]
    n = len(routes)
    if any(not r for r in routes):
        raise ValueError("every path needs at least one vertex")
    if len({r[0] for r in routes}) != n or len({r[-1] for r in routes}) != n:
        raise ValueError("heads and tails must be distinct (CDC'13 Property 2)")
    if dc is None:
        dc = distance_values(routes, length)
    sign = 1 if tie_break == "low" else -1
    res = Algorithm2Result(positions=[[r[0] for r in routes]], paths=[list(q) for q in Q], graph=graph,
                           scheduler="algorithm2", compat="fixed", dc=dc)
    budget = sum(len(r) - 1 for r in routes)  # every step moves >= 1 agent; switches keep the total
    t = 0
    while any(len(r) > 1 for r in routes):
        t += 1
        if t > budget:  # pragma: no cover - would contradict the progress invariant
            raise RuntimeError("Algorithm 2 exceeded %d steps" % budget)
        _switch_parked(routes, t, res.switches)
        assigned: Dict[V, int] = {}
        for i, r in enumerate(routes):
            if len(r) == 1:  # fully scheduled: keeps its vertex (ambiguity 1)
                assigned[r[0]] = i
        cands = [i for i, r in enumerate(routes) if len(r) > 1]
        cands.sort(key=lambda i: (-dc[routes[i][1]], sign * i))
        moved = 0
        for i in cands:
            nxt = routes[i][1]
            if nxt not in assigned:  # line 7-9
                assigned[nxt] = i
                routes[i].pop(0)
                moved += 1
            else:  # line 13-14
                cur = routes[i][0]
                if cur in assigned:  # pragma: no cover - excluded by the d_c ordering
                    raise RuntimeError("ordering violated: vertex %r assigned twice at t=%d" % (cur, t))
                assigned[cur] = i
        if moved == 0:  # pragma: no cover - Proposition 10
            raise RuntimeError("Algorithm 2 made no progress at t=%d" % t)
        res.positions.append([r[0] for r in routes])
    res.events = [{"t": t, "switch": [i, j, w]} for t, i, j, w in res.switches]
    return res


def _switch_parked(
    routes: List[List[V]],
    t: int,
    log: List[Tuple[int, int, int, V]],
    busy: Optional[Sequence[bool]] = None,
) -> None:
    """Lines 10-11 for every parked agent (ambiguities 2 and 3), in place on ``routes``
    (``routes[i][0]`` = current vertex). ``busy[i]`` marks agents that are not parked even if
    their route has one vertex (in transit, used by ``weighted.schedule_unit_capacity``)."""
    while True:
        ahead: Dict[V, Tuple[int, int]] = {}  # vertex -> (distance, j) of the closest q_j yet to reach it
        for j, r in enumerate(routes):
            for k in range(1, len(r)):
                best = ahead.get(r[k])
                if best is None or (k, j) < best:
                    ahead[r[k]] = (k, j)
        for i, r in enumerate(routes):
            if len(r) == 1 and r[0] in ahead and not (busy is not None and busy[i]):
                w = r[0]
                k, j = ahead[w]
                routes[i] = [w] + routes[j][k + 1:]
                routes[j] = routes[j][:k + 1]
                log.append((t, i, j, w))
                break
        else:
            return
