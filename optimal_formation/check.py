"""Independent validators for path sets and schedules.

Nothing here uses the planning code (:mod:`optimal_formation.planning`, :mod:`.bfs`,
:mod:`.matching`): distances come from a BFS of its own, the optimal total distance from a
min-cost assignment of its own (successive shortest augmenting paths with Dijkstra and
potentials; brute force for tiny inputs), so the checks can serve as an oracle for the planner.

A graph is given either as an :class:`optimal_formation.graph.Graph` (only ``neighbors`` and
``vertex_ids`` are used) or as a mapping ``vertex -> iterable of neighbours``. Schedules are
``positions[t][i]`` = vertex of robot ``i`` after ``t`` steps (``positions[0]`` = starts).

Collision conventions (the same as the golden recorder, original/java/harness/src/harness/Recorder.java
``checks``): a *meet* is two robots on one vertex at the end of a step, reported as
``[t, first robot, other robot, vertex]`` (``first`` = lowest index on that vertex); a *head-on*
is two robots swapping along one edge in one step, ``[t, i, j]`` with ``i < j``; a *non-unit*
move goes between non-adjacent vertices, ``[t, robot, from, to]``.
"""
from __future__ import annotations

import heapq
import itertools
from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Any, Dict, Hashable, List, Mapping, Optional, Sequence, Set, Tuple

__all__ = [
    "adjacency_of",
    "bfs_distances",
    "distance_matrix",
    "ell",
    "path_problems",
    "validate_paths",
    "find_meets",
    "find_head_ons",
    "find_non_unit_moves",
    "min_cost_assignment",
    "brute_force_assignment",
    "optimal_total_distance",
    "is_shortest_path_set",
    "ScheduleReport",
    "check_schedule",
    "schedule5_conflicts",
]

Vertex = Hashable
Adjacency = Dict[Any, Set[Any]]


def adjacency_of(graph: Any) -> Adjacency:
    """Adjacency sets of a ``Graph`` or a mapping ``v -> neighbours``."""
    if isinstance(graph, Mapping):
        return {v: set(ns) for v, ns in graph.items()}
    adj: Adjacency = {}
    for v in graph.vertex_ids():
        adj[v] = set(graph.neighbors(v))
    return adj


def _adj(graph: Any) -> Adjacency:
    return graph if isinstance(graph, dict) and all(isinstance(s, set) for s in graph.values()) else adjacency_of(graph)


def bfs_distances(graph: Any, source: Vertex) -> Dict[Any, int]:
    """Hop distances from ``source`` (unreachable vertices are absent)."""
    adj = _adj(graph)
    dist = {source: 0}
    q = deque([source])
    while q:
        v = q.popleft()
        for w in adj.get(v, ()):
            if w not in dist:
                dist[w] = dist[v] + 1
                q.append(w)
    return dist


def distance_matrix(graph: Any, starts: Sequence[Vertex], goals: Sequence[Vertex]) -> List[List[Optional[int]]]:
    """``d[i][j]`` = distance ``starts[i] -> goals[j]`` (``None`` if unreachable)."""
    adj = _adj(graph)
    out = []
    for s in starts:
        d = bfs_distances(adj, s)
        out.append([d.get(g) for g in goals])
    return out


def ell(graph: Any, starts: Sequence[Vertex], goals: Sequence[Vertex],
        dist: Optional[Sequence[Sequence[Optional[int]]]] = None) -> Optional[int]:
    """``l = max_{s in S, t in T} dist(s, t)`` (CDC'12 eq. (1)); ``None`` if some pair is
    disconnected. ``dist``: a precomputed :func:`distance_matrix` (saves the BFS pass)."""
    best = 0
    for row in distance_matrix(graph, starts, goals) if dist is None else dist:
        for x in row:
            if x is None:
                return None
            best = max(best, x)
    return best


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------


def path_problems(graph: Any, paths: Sequence[Sequence[Vertex]], starts: Optional[Sequence[Vertex]] = None,
                  goals: Optional[Sequence[Vertex]] = None) -> List[str]:
    """Problems of a path set (empty list = valid): unknown vertices, non-edges, and -- when
    given -- endpoints that are not a bijection onto ``starts`` / ``goals``."""
    adj = _adj(graph)
    probs: List[str] = []
    for k, p in enumerate(paths):
        if len(p) == 0:
            probs.append("path %d is empty" % k)
            continue
        for v in p:
            if v not in adj:
                probs.append("path %d visits %r, which is not a vertex" % (k, v))
        for a, b in zip(p, p[1:]):
            if b not in adj.get(a, ()):
                probs.append("path %d uses %r -> %r, which is not an edge" % (k, a, b))
    if starts is not None and Counter(p[0] for p in paths if p) != Counter(starts):
        probs.append("path starts are not a bijection onto the starts")
    if goals is not None and Counter(p[-1] for p in paths if p) != Counter(goals):
        probs.append("path ends are not a bijection onto the goals")
    return probs


def validate_paths(graph: Any, paths: Sequence[Sequence[Vertex]], starts: Optional[Sequence[Vertex]] = None,
                   goals: Optional[Sequence[Vertex]] = None) -> None:
    """Raise ``ValueError`` listing the :func:`path_problems`, if any."""
    probs = path_problems(graph, paths, starts, goals)
    if probs:
        raise ValueError("; ".join(probs))


def is_shortest_path_set(graph: Any, paths: Sequence[Sequence[Vertex]]) -> bool:
    """Every path is a shortest path between its endpoints."""
    adj = _adj(graph)
    cache: Dict[Any, Dict[Any, int]] = {}
    for p in paths:
        d = cache.get(p[0])
        if d is None:
            d = cache[p[0]] = bfs_distances(adj, p[0])
        if d.get(p[-1]) != len(p) - 1:
            return False
    return True


# ---------------------------------------------------------------------------
# Collisions
# ---------------------------------------------------------------------------


def find_meets(positions: Sequence[Sequence[Vertex]]) -> List[List[Any]]:
    """``[t, first robot, other robot, vertex]`` for every robot sharing a vertex at time ``t``."""
    out: List[List[Any]] = []
    for t, pos in enumerate(positions):
        occ: Dict[Any, int] = {}
        for i, v in enumerate(pos):
            o = occ.get(v)
            if o is not None:
                out.append([t, o, i, v])
            else:
                occ[v] = i
    return out


def find_head_ons(positions: Sequence[Sequence[Vertex]]) -> List[List[int]]:
    """``[t, i, j]`` (``i < j``) for robots swapping along one edge during step ``t``."""
    out: List[List[int]] = []
    for t in range(1, len(positions)):
        prev, pos = positions[t - 1], positions[t]
        moves: Dict[Tuple[Any, Any], int] = {}
        for i, (a, b) in enumerate(zip(prev, pos)):
            if a != b:
                moves[(a, b)] = i
        for i, (a, b) in enumerate(zip(prev, pos)):
            if a != b:
                j = moves.get((b, a))
                if j is not None and i < j:
                    out.append([t, i, j])
    return out


def find_non_unit_moves(graph: Any, positions: Sequence[Sequence[Vertex]]) -> List[List[Any]]:
    """``[t, robot, from, to]`` for every move between non-adjacent vertices."""
    adj = _adj(graph)
    out: List[List[Any]] = []
    for t in range(1, len(positions)):
        for i, (a, b) in enumerate(zip(positions[t - 1], positions[t])):
            if a != b and b not in adj.get(a, ()):
                out.append([t, i, a, b])
    return out


# ---------------------------------------------------------------------------
# Optimal total distance (own min-cost assignment)
# ---------------------------------------------------------------------------


def min_cost_assignment(cost: Sequence[Sequence[float]]) -> Tuple[float, List[int]]:
    """Minimum-cost perfect assignment of a square matrix by successive shortest augmenting
    paths: one Dijkstra per row on the residual bipartite graph with reduced costs
    ``cost[r][c] + phi_r[r] - phi_c[c] >= 0`` (Johnson potentials). O(n^3 log n).
    Returns ``(total, assignment)`` with ``assignment[i]`` = column of row ``i``."""
    n = len(cost)
    if any(len(r) != n for r in cost):
        raise ValueError("cost matrix must be square")
    INF = float("inf")
    row_of = [-1] * n  # column -> matched row
    col_of = [-1] * n  # row -> matched column
    phi_r = [0.0] * n
    phi_c = [min(cost[i][j] for i in range(n)) for j in range(n)] if n else []
    for root in range(n):
        dist_c = [INF] * n
        dist_r = [INF] * n
        pred = [-1] * n  # column -> row it was reached from
        done = [False] * n
        dist_r[root] = 0.0
        heap: List[Tuple[float, int]] = []

        def relax(r: int) -> None:
            dr = dist_r[r]
            for c in range(n):
                if done[c] or c == col_of[r]:
                    continue
                nd = dr + cost[r][c] + phi_r[r] - phi_c[c]
                if nd < dist_c[c]:
                    dist_c[c] = nd
                    pred[c] = r
                    heapq.heappush(heap, (nd, c))

        relax(root)
        end = -1
        while heap:
            d, c = heapq.heappop(heap)
            if done[c] or d > dist_c[c]:
                continue
            done[c] = True
            if row_of[c] == -1:
                end = c
                break
            r2 = row_of[c]
            dist_r[r2] = d  # the matched (backward) edge is tight
            relax(r2)
        if end < 0:
            raise ValueError("no perfect assignment")
        d_end = dist_c[end]
        for r in range(n):
            phi_r[r] += min(dist_r[r], d_end)
        for c in range(n):
            phi_c[c] += min(dist_c[c], d_end) if done[c] else d_end
        c = end
        while True:  # flip the augmenting path
            r = pred[c]
            old = col_of[r]
            col_of[r] = c
            row_of[c] = r
            if r == root:
                break
            c = old
    total = sum(cost[i][col_of[i]] for i in range(n))
    return total, col_of


def brute_force_assignment(cost: Sequence[Sequence[float]]) -> Tuple[float, List[int]]:
    """Minimum-cost assignment by enumerating all permutations (for n <= 8)."""
    n = len(cost)
    if n > 8:
        raise ValueError("brute force is limited to n <= 8")
    best: Optional[Tuple[float, List[int]]] = None
    for perm in itertools.permutations(range(n)):
        s = sum(cost[i][perm[i]] for i in range(n))
        if best is None or s < best[0]:
            best = (s, list(perm))
    return best if best is not None else (0, [])


def optimal_total_distance(graph: Any, starts: Sequence[Vertex], goals: Sequence[Vertex],
                           method: str = "auto",
                           dist: Optional[Sequence[Sequence[Optional[int]]]] = None) -> int:
    """Minimum total distance of moving robots from ``starts`` to ``goals`` (unlabeled):
    the min-cost assignment on BFS distances. ``method``: ``"auto"`` (brute force for n <= 6,
    else Dijkstra assignment), ``"brute"`` or ``"assignment"``. ``dist``: a precomputed
    :func:`distance_matrix`."""
    if len(starts) != len(goals):
        raise ValueError("|S| != |T|")
    d = distance_matrix(graph, starts, goals) if dist is None else dist
    for i, row in enumerate(d):
        for j, x in enumerate(row):
            if x is None:
                raise ValueError("goal %r unreachable from start %r" % (goals[j], starts[i]))
    cost = [[float(x) for x in row] for row in d]  # type: ignore[arg-type]
    if method == "brute" or (method == "auto" and len(starts) <= 6):
        return int(brute_force_assignment(cost)[0])
    return int(round(min_cost_assignment(cost)[0]))


# ---------------------------------------------------------------------------
# Schedules
# ---------------------------------------------------------------------------


@dataclass
class ScheduleReport:
    """Result of :func:`check_schedule`."""

    meets: List[List[Any]] = field(default_factory=list)
    head_on: List[List[int]] = field(default_factory=list)
    non_unit: List[List[Any]] = field(default_factory=list)
    starts_ok: bool = True
    goals_reached: bool = True
    makespan: int = 0
    total_distance: int = 0
    optimal_distance: Optional[int] = None
    ell: Optional[int] = None
    n: int = 0
    invalid_states: List[str] = field(default_factory=list)

    @property
    def collision_free(self) -> bool:
        return not self.meets and not self.head_on

    @property
    def distance_optimal(self) -> Optional[bool]:
        if self.optimal_distance is None:
            return None
        return self.total_distance == self.optimal_distance

    @property
    def within_bound(self) -> Optional[bool]:
        """``makespan <= n + l - 1`` (CDC'12 Theorem 8; ``None`` if ``l`` is unknown). ``True`` for
        ``n = 0``, where the bound is vacuous (as :attr:`optimal_formation.Result.bound`, which is 0)."""
        if self.invalid_states:
            return None
        if self.n == 0:
            return True
        if self.ell is None:
            return None
        return self.makespan <= self.n + self.ell - 1

    @property
    def ok(self) -> bool:
        """Valid, collision-free, complete (and distance-optimal when that was checked)."""
        return (not self.invalid_states and self.collision_free and not self.non_unit
                and self.starts_ok and self.goals_reached
                and self.distance_optimal is not False)


def check_schedule(graph: Any, positions: Sequence[Sequence[Vertex]], starts: Optional[Sequence[Vertex]] = None,
                   goals: Optional[Sequence[Vertex]] = None, optimal: Optional[bool] = None,
                   dist: Optional[Sequence[Sequence[Optional[int]]]] = None) -> ScheduleReport:
    """Check a schedule ``positions[t][i]``.

    ``starts``/``goals`` (as sets; robots are unlabeled): the first state must be the starts and
    the last state the goals. ``optimal`` (default: whenever starts and goals are given and
    ``n <= 300``) also computes the optimal total distance for comparison with the number of
    unit moves. ``dist``: a precomputed :func:`distance_matrix` of ``starts`` x ``goals`` (one
    BFS pass is then saved for ``ell`` and one for the optimum). A schedule must contain an
    initial state (``[[]]`` for zero robots), keep the same robot count at every step, and use
    graph vertices. Structural failures appear in ``invalid_states`` and make ``ok`` false;
    distance and bound verdicts are not computed for these malformed schedules."""
    adj = _adj(graph)
    rep = ScheduleReport()
    rep.meets = find_meets(positions)
    rep.head_on = find_head_ons(positions)
    rep.non_unit = find_non_unit_moves(adj, positions)
    n = len(positions[0]) if positions else 0
    rep.n = n
    if not positions:
        rep.invalid_states.append("schedule has no initial state")
    for t, pos in enumerate(positions):
        if len(pos) != n:
            rep.invalid_states.append("t=%d: expected %d robots, got %d" % (t, n, len(pos)))
        for i, v in enumerate(pos):
            if v not in adj:
                rep.invalid_states.append("t=%d: robot %d is at %r, which is not a vertex" % (t, i, v))
    for t in range(1, len(positions)):
        moved = sum(1 for a, b in zip(positions[t - 1], positions[t]) if a != b)
        rep.total_distance += moved
        if moved:
            rep.makespan = t
    if starts is not None:
        rep.starts_ok = bool(positions) and Counter(positions[0]) == Counter(starts)
    if goals is not None:
        rep.goals_reached = bool(positions) and Counter(positions[-1]) == Counter(goals)
    if starts is not None and goals is not None and not rep.invalid_states:
        if n and dist is None:
            dist = distance_matrix(adj, starts, goals)
        rep.ell = ell(adj, starts, goals, dist) if n else 0
        if optimal is None:
            optimal = n <= 300
        if optimal:
            rep.optimal_distance = optimal_total_distance(adj, starts, goals, dist=dist)
    return rep


def schedule5_conflicts(paths: Sequence[Sequence[Vertex]]) -> List[List[Any]]:
    """Meets and head-ons of the strict CDC'12 Schedule 5 on ``paths`` (robot ``i`` waits at its
    start until ``t = i`` and then follows its path without stopping) -- a cheap independent check
    that ``paths`` is in a valid Lemma-6 order (an acceptance check of the golden recorder).
    Returns the meets followed by the head-ons, in :func:`find_meets` / :func:`find_head_ons` format."""
    if not paths:
        return []
    T = max(i + len(p) - 1 for i, p in enumerate(paths))
    pos = [[p[min(max(t - i, 0), len(p) - 1)] for i, p in enumerate(paths)] for t in range(T + 1)]
    return find_meets(pos) + find_head_ons(pos)  # type: ignore[operator]

