"""CDC'13 Sec. VI: integer edge lengths ``d(e)`` and capacities ``c(e)``, ``1 <= c(e) <= d(e)``.

Not in the original code (paper only). Model (CDC'13 p.5 (2779); the same model as the
independent verifier we used to derive ``tests/fixtures/paper/cdc13_weighted_bounds.json``):
discrete time; crossing edge ``e`` takes ``d(e)`` steps; at integer times a vertex holds at most
one agent; at most ``c(e)`` agents are inside ``e`` at any time and never two in opposite
directions (that would be a head-on collision inside the edge).

Algorithm 1 is insensitive to edge length (Sec. VI): :func:`weighted_shortest_path_set` uses
Dijkstra instead of BFS and the same min-cost assignment, giving a path set with Properties
2-5, so the vertex ordering ``d_c`` of Theorem 8 exists with weighted distances
(:func:`optimal_formation.ordering.distance_values` with ``length=``). The paper's two extreme
cases:

(a) ``c(e) = d(e)`` ("bumper to bumper"): subdivide every edge into ``d(e)`` unit edges
    (:func:`subdivide`) and solve the unit problem: Algorithm 1 + Algorithm 2 on the subdivided
    graph (:func:`schedule_subdivided`). Agents may wait at interior points of an edge.
    Bound (Theorem 11 on the subdivided graph): ``n + l - 1`` with ``l`` the largest weighted
    start-goal distance.
(b) ``c(e) = 1`` ("bottleneck bridges"): :func:`schedule_unit_capacity` extends Algorithm 2 to
    asynchronous edge traversals. At every integer time, agents that are at a vertex are
    processed in decreasing ``d_c`` of their next vertex (ties: ``tie_break``); an agent departs
    if its next vertex is not reserved and no agent is inside the edge. A departing agent frees
    its vertex immediately (so a follower may depart towards it in the same time step; it
    arrives one or more steps later) and reserves its next vertex until it leaves it again.
    Agents never stop inside an edge. Parked agents switch goals exactly as in Algorithm 2
    (:mod:`optimal_formation.schedulers.algorithm2`, ambiguity 2), also with agents that are
    inside an edge and have yet to reach the vertex. Bound (Corollary 15): ``l + (n-1) d_max``.
    Reservations make every schedule collision-free by construction; ``d_c`` provides progress
    (a waiting agent never waits for a vertex held by an agent that waits for it) and
    efficiency. The paper's literal suggestion -- "pretend all edges have length d_max", i.e.
    synchronous macro steps of ``d_max`` -- is not implemented: with unequal edge lengths it can
    exceed ``l + (n-1) d_max`` (every edge then costs ``d_max``).

For general ``1 <= c(e) <= d(e)`` (Theorem 16) :func:`schedule_weighted` uses (a) when
``c = d`` on every edge and otherwise (b), which treats every capacity as 1 and therefore stays
feasible and within ``l + (n-1) d_max`` (sufficiency).

Paper erratum P4: Lemma 14 / Theorem 16 call ``l + (n-1) d_max`` *necessary*; that holds only in
the worst case over instances. On the Lemma-14 star instances of the paper fixture the c = 1
schedules need exactly ``l + (n-1) d_max`` (8, 10, 15, 12) but with ``c = d`` the same instances
finish in ``n + l - 1`` (7, 8, 13, 10) -- strictly less (tested in ``tests/test_weighted.py``).

Vertices are arbitrary hashable labels.
"""
from __future__ import annotations

import heapq
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, Hashable, Iterable, List, NamedTuple, Optional, Sequence, Tuple, Union

from .graph import Graph
from .matching import min_cost_matching
from .ordering import distance_values
from .schedulers.algorithm2 import TIE_BREAKS, _switch_parked, algorithm2

__all__ = [
    "WeightedGraph",
    "EdgePoint",
    "WeightedSchedule",
    "dijkstra",
    "weighted_shortest_path_set",
    "weighted_ell",
    "subdivide",
    "schedule_subdivided",
    "schedule_unit_capacity",
    "schedule_weighted",
    "check_schedule",
    "unit_capacity_bound",
    "subdivided_bound",
]

V = Hashable


class EdgePoint(NamedTuple):
    """A point inside edge ``(u, w)`` at distance ``k`` from ``u`` (``0 < k < d(u, w)``),
    i.e. the position of an agent travelling from ``u`` to ``w`` (or waiting there, model (a))."""

    u: V
    w: V
    k: int


Position = Union[V, EdgePoint]


class WeightedGraph:
    """Undirected graph with integer edge lengths ``d(e) >= 1`` and capacities
    ``1 <= c(e) <= d(e)`` (CDC'13 Sec. VI). Neighbours iterate in insertion order."""

    def __init__(self) -> None:
        self._adj: Dict[V, Dict[V, int]] = {}
        self._cap: Dict[frozenset, int] = {}

    def add_vertex(self, v: V) -> None:
        self._adj.setdefault(v, {})

    def add_edge(self, u: V, w: V, length: int = 1, capacity: Optional[int] = None) -> None:
        """Add edge ``{u, w}``; ``capacity`` defaults to 1."""
        length = int(length)
        capacity = 1 if capacity is None else int(capacity)
        if u == w:
            raise ValueError("self-loops are not allowed")
        if length < 1 or not 1 <= capacity <= length:
            raise ValueError("need integer d(e) >= 1 and 1 <= c(e) <= d(e) (CDC'13 Sec. VI)")
        self.add_vertex(u)
        self.add_vertex(w)
        self._adj[u][w] = length
        self._adj[w][u] = length
        self._cap[frozenset((u, w))] = capacity

    @classmethod
    def from_edges(cls, edges: Iterable[Sequence], vertices: Iterable[V] = ()) -> "WeightedGraph":
        """``edges``: ``(u, w)``, ``(u, w, length)`` or ``(u, w, length, capacity)``."""
        g = cls()
        for v in vertices:
            g.add_vertex(v)
        for e in edges:
            g.add_edge(*e)
        return g

    @property
    def vertices(self) -> List[V]:
        return list(self._adj)

    def neighbors(self, v: V) -> List[V]:
        return list(self._adj[v])

    def has_edge(self, u: V, w: V) -> bool:
        return u in self._adj and w in self._adj[u]

    def length(self, u: V, w: V) -> int:
        return self._adj[u][w]

    def capacity(self, u: V, w: V) -> int:
        return self._cap[frozenset((u, w))]

    def edges(self) -> List[Tuple[V, V, int, int]]:
        out = []
        seen = set()
        for u, nb in self._adj.items():
            for w, d in nb.items():
                key = frozenset((u, w))
                if key not in seen:
                    seen.add(key)
                    out.append((u, w, d, self._cap[key]))
        return out

    @property
    def d_max(self) -> int:
        return max((d for _, _, d, _ in self.edges()), default=1)

    def capacity_equals_length(self) -> bool:
        return all(c == d for _, _, d, c in self.edges())


# ---------------------------------------------------------------------------
# Algorithm 1 with edge lengths
# ---------------------------------------------------------------------------


def dijkstra(g: WeightedGraph, source: V) -> Tuple[Dict[V, int], Dict[V, V]]:
    """Distances and shortest-path parents from ``source`` (ties: first relaxation wins,
    neighbours in insertion order, heap ties by discovery order -- deterministic)."""
    dist: Dict[V, int] = {source: 0}
    parent: Dict[V, V] = {source: source}
    heap: List[Tuple[int, int, V]] = [(0, 0, source)]
    counter = 1
    done = set()
    while heap:
        d, _, v = heapq.heappop(heap)
        if v in done:
            continue
        done.add(v)
        for w, le in g._adj[v].items():
            nd = d + le
            if w not in dist or nd < dist[w]:
                dist[w] = nd
                parent[w] = v
                heapq.heappush(heap, (nd, counter, w))
                counter += 1
    return dist, parent


def _walk(parent: Dict[V, V], t: V) -> List[V]:
    p = [t]
    while parent[p[-1]] != p[-1]:
        p.append(parent[p[-1]])
    return p[::-1]


def weighted_shortest_path_set(
    g: WeightedGraph, starts: Sequence[V], goals: Sequence[V], tiebreak: str = "lexmin"
) -> List[List[V]]:
    """Algorithm 1 with edge lengths: one shortest path from every start to every goal, then a
    minimum total-length assignment (``matching.min_cost_matching``). ``Q[i]`` starts at
    ``starts[i]``."""
    if len(starts) != len(goals):
        raise ValueError("need as many goals as starts")
    pss: List[List[List[V]]] = []
    for s in starts:
        dist, parent = dijkstra(g, s)
        row = []
        for t in goals:
            if t not in dist:
                raise ValueError("goal %r unreachable from %r" % (t, s))
            row.append(_walk(parent, t))
        pss.append(row)
    lengths = [[_path_length(g, p) for p in row] for row in pss]
    m = min_cost_matching(lengths, tiebreak)
    return [pss[i][m[i]] for i in range(len(starts))]


def _path_length(g: WeightedGraph, p: Sequence[V]) -> int:
    return sum(g.length(a, b) for a, b in zip(p, p[1:]))


def weighted_ell(g: WeightedGraph, starts: Sequence[V], goals: Sequence[V]) -> int:
    """``l`` (CDC'13 eq. (4)) with weighted distances: max over starts x goals."""
    best = 0
    for s in starts:
        dist, _ = dijkstra(g, s)
        best = max([best] + [dist[t] for t in goals])
    return best


def unit_capacity_bound(g: WeightedGraph, starts: Sequence[V], goals: Sequence[V]) -> int:
    """Corollary 15 / Theorem 16: ``l + (n - 1) d_max``; 0 for the empty instance."""
    return weighted_ell(g, starts, goals) + (len(starts) - 1) * g.d_max if starts else 0


def subdivided_bound(g: WeightedGraph, starts: Sequence[V], goals: Sequence[V]) -> int:
    """Case ``c = d`` (subdivision + Theorem 11): ``n + l - 1``; 0 for the empty instance."""
    return len(starts) + weighted_ell(g, starts, goals) - 1 if starts else 0


# ---------------------------------------------------------------------------
# Schedules
# ---------------------------------------------------------------------------


@dataclass
class WeightedSchedule:
    """``steps[t][i]`` = position of agent ``i`` at integer time ``t``: a vertex, or an
    :class:`EdgePoint` inside an edge. ``model`` = ``"subdivided"`` (c = d) or
    ``"unit_capacity"`` (c = 1). ``switches``: ``(t, i, j, w)`` as in
    :class:`~optimal_formation.schedulers.algorithm2.Algorithm2Result` -- at time ``t - 1``,
    before the moves towards time ``t``, agent ``i`` parked on ``w`` took over the rest of
    ``q_j`` (for ``"subdivided"``, ``w`` may be an :class:`EdgePoint`)."""

    steps: List[List[Position]]
    model: str
    switches: List[Tuple[int, int, int, V]] = field(default_factory=list)

    @property
    def makespan(self) -> int:
        return len(self.steps) - 1

    @property
    def goals(self) -> List[Position]:
        return list(self.steps[-1])

    def trajectory(self, i: int) -> List[Position]:
        return [s[i] for s in self.steps]


def subdivide(g: WeightedGraph) -> Tuple[Graph, Dict[V, int], Dict[int, Position]]:
    """Replace every edge ``e`` by a path of ``d(e)`` unit edges (CDC'13 Sec. VI, case (a)).

    Returns the unit :class:`~optimal_formation.graph.Graph` (``order="sorted"``), the id of every
    original vertex (``1..|V|`` in insertion order) and the inverse map id -> vertex or
    :class:`EdgePoint` (interior points are given relative to the edge's first-listed endpoint).
    """
    ids: Dict[V, int] = {v: k + 1 for k, v in enumerate(g.vertices)}
    back: Dict[int, Position] = {k: v for v, k in ids.items()}
    edges: List[Tuple[int, int]] = []
    nxt = len(ids) + 1
    for u, w, d, _ in g.edges():
        prev = ids[u]
        for k in range(1, d):
            back[nxt] = EdgePoint(u, w, k)
            edges.append((prev, nxt))
            prev = nxt
            nxt += 1
        edges.append((prev, ids[w]))
    coords = {k: None for k in sorted(back)}
    unit = Graph.from_edges(edges, coords=coords, order="sorted")
    return unit, ids, back


def schedule_subdivided(
    g: WeightedGraph,
    starts: Sequence[V],
    goals: Sequence[V],
    tiebreak: str = "lexmin",
    tie_break: str = "low",
) -> WeightedSchedule:
    """Case (a), ``c(e) = d(e)``: Algorithm 1 + Algorithm 2 on the subdivided unit graph."""
    from .schedulers.distributed import shortest_path_set  # Algorithm 1 (BFS + matching)

    unit, ids, back = subdivide(g)
    st = shortest_path_set(unit, [ids[s] for s in starts], [ids[t] for t in goals], "fixed", tiebreak)
    res = algorithm2(st.paths, tie_break=tie_break)
    steps = [[back[v] for v in pos] for pos in res.steps]
    sw = [(t, i, j, back[w]) for t, i, j, w in res.switches]
    return WeightedSchedule(steps, "subdivided", sw)


def schedule_unit_capacity(
    g: WeightedGraph,
    starts: Sequence[V],
    goals: Sequence[V],
    Q: Optional[Sequence[Sequence[V]]] = None,
    tiebreak: str = "lexmin",
    tie_break: str = "low",
) -> WeightedSchedule:
    """Case (b), ``c(e) = 1``: asynchronous extension of Algorithm 2 (see module doc).

    ``Q`` (optional) is the unscheduled path set; default :func:`weighted_shortest_path_set`.
    """
    if tie_break not in TIE_BREAKS:
        raise ValueError("tie_break must be one of %s" % (TIE_BREAKS,))
    if Q is None:
        Q = weighted_shortest_path_set(g, starts, goals, tiebreak)
    routes: List[List[V]] = [list(q) for q in Q]
    n = len(routes)
    if len({r[0] for r in routes}) != n or len({r[-1] for r in routes}) != n:
        raise ValueError("heads and tails must be distinct")
    for r in routes:
        for a, b in zip(r, r[1:]):
            if not g.has_edge(a, b):
                raise ValueError("path uses a non-edge %r-%r" % (a, b))
    dc = distance_values(routes, length=g.length)
    sign = 1 if tie_break == "low" else -1
    # routes[i][0]: current vertex, or the vertex being travelled to when in transit
    transit: List[Optional[Tuple[V, int, int]]] = [None] * n  # (from, depart time, arrive time)
    reserved: Dict[V, int] = {r[0]: i for i, r in enumerate(routes)}
    edge_busy: Dict[frozenset, int] = {}  # edge -> arrival time of the agent inside
    switches: List[Tuple[int, int, int, V]] = []
    steps: List[List[Position]] = []
    budget = sum(_path_length(g, r) for r in routes) * (n + 1) + 1

    def position(i: int, t: int) -> Position:
        tr = transit[i]
        if tr is None:
            return routes[i][0]
        u, dep, _ = tr
        return u if dep == t else EdgePoint(u, routes[i][0], t - dep)  # departing: still at u

    t = 0
    while True:
        # arrivals at time t
        for i in range(n):
            tr = transit[i]
            if tr is not None and tr[2] == t:
                del edge_busy[frozenset((tr[0], routes[i][0]))]
                transit[i] = None
        idle = [i for i in range(n) if transit[i] is None]
        if all(len(routes[i]) == 1 for i in idle) and len(idle) == n:
            steps.append([position(i, t) for i in range(n)])
            break
        # eager switch for parked agents (Algorithm 2 lines 10-11)
        _switch_parked(routes, t + 1, switches, [tr is not None for tr in transit])
        cands = [i for i in range(n) if transit[i] is None and len(routes[i]) > 1]
        cands.sort(key=lambda i: (-dc[routes[i][1]], sign * i))
        for i in cands:
            u, w = routes[i][0], routes[i][1]
            e = frozenset((u, w))
            if w in reserved or e in edge_busy:
                continue
            d = g.length(u, w)
            del reserved[u]
            reserved[w] = i
            edge_busy[e] = t + d
            transit[i] = (u, t, t + d)
            routes[i].pop(0)
        steps.append([position(i, t) for i in range(n)])
        t += 1
        if t > budget:  # pragma: no cover - progress argument
            raise RuntimeError("unit-capacity schedule exceeded %d steps" % budget)
    return WeightedSchedule(steps, "unit_capacity", switches)


def schedule_weighted(
    g: WeightedGraph, starts: Sequence[V], goals: Sequence[V], tiebreak: str = "lexmin", tie_break: str = "low"
) -> WeightedSchedule:
    """Theorem 16: ``c = d`` everywhere -> :func:`schedule_subdivided`; otherwise
    :func:`schedule_unit_capacity` (conservative: treats every capacity as 1)."""
    if g.capacity_equals_length():
        return schedule_subdivided(g, starts, goals, tiebreak, tie_break)
    return schedule_unit_capacity(g, starts, goals, None, tiebreak, tie_break)


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------


def check_schedule(g: WeightedGraph, sched: WeightedSchedule, starts: Sequence[V], goals: Sequence[V]) -> List[str]:
    """Independent validator; returns a list of violations (empty = valid).

    Both models: the schedule starts at ``starts`` and ends on the goal set; between integer
    times every agent waits or advances one unit along one edge; at integer times no two agents
    share a vertex or an interior point; within a unit interval no edge carries agents in both
    directions (head-on). ``"unit_capacity"``: no waiting inside an edge and at most one agent
    inside an edge during any unit interval. ``"subdivided"``: at most ``c(e)`` agents inside
    ``e`` (with ``c = d`` this is implied by the point capacity). Missing states, changes in
    robot count, unknown vertices, invalid interior points and unknown models are violations;
    a structurally invalid schedule is returned with these errors before checking its motion.
    """
    errs: List[str] = []
    steps = sched.steps
    orient = {frozenset((u, w)): (u, w, d) for u, w, d, _ in g.edges()}
    if sched.model not in ("unit_capacity", "subdivided"):
        errs.append("unknown schedule model %r" % sched.model)
    if not steps:
        errs.append("schedule has no initial state")
        return errs
    for t, pos in enumerate(steps):
        if len(pos) != len(starts):
            errs.append("t=%d: expected %d agents, got %d" % (t, len(starts), len(pos)))
        for i, p in enumerate(pos):
            if isinstance(p, EdgePoint):
                edge = orient.get(frozenset((p.u, p.w)))
                if edge is None or not isinstance(p.k, int) or not 0 < p.k < edge[2]:
                    errs.append("t=%d: agent %d has an invalid interior point %r" % (t, i, p))
            elif p not in g._adj:
                errs.append("t=%d: agent %d is at %r, which is not a vertex" % (t, i, p))
    if errs:
        return errs

    def coord(p: Position) -> Tuple:
        """("v", vertex) or ("e", edge, offset from the edge's first-listed endpoint)."""
        if isinstance(p, EdgePoint):
            e = frozenset((p.u, p.w))
            u0, _, d = orient[e]
            return ("e", e, p.k if p.u == u0 else d - p.k)
        return ("v", p)

    def offset_on(e: frozenset, c: Tuple) -> Optional[int]:
        u0, w0, d = orient[e]
        if c[0] == "e":
            return c[2] if c[1] == e else None
        return 0 if c[1] == u0 else (d if c[1] == w0 else None)

    if list(steps[0]) != list(starts):
        errs.append("does not start at the starts")
    if Counter(steps[-1]) != Counter(goals):
        errs.append("does not end on the goal set")
    for t, pos in enumerate(steps):
        cs = [coord(p) for p in pos]
        seen: Dict[Tuple, int] = {}
        for i, c in enumerate(cs):
            if c in seen:
                errs.append("t=%d: agents %d and %d both at %r" % (t, seen[c], i, pos[i]))
            seen[c] = i
        if t == 0:
            continue
        inside: Dict[frozenset, List[int]] = {}  # edge -> directions (+1/-1, 0 = waiting)
        for i, (a, b) in enumerate(zip([coord(p) for p in steps[t - 1]], cs)):
            if a == b:
                if a[0] == "e":
                    if sched.model == "unit_capacity":
                        errs.append("t=%d: agent %d waits inside an edge" % (t, i))
                    inside.setdefault(a[1], []).append(0)
                continue
            if a[0] == "v" and b[0] == "v":
                if not g.has_edge(a[1], b[1]):
                    errs.append("t=%d: agent %d jumps %r -> %r" % (t, i, a[1], b[1]))
                    continue
                e = frozenset((a[1], b[1]))
            else:
                e = a[1] if a[0] == "e" else b[1]
            oa, ob = offset_on(e, a), offset_on(e, b)
            if oa is None or ob is None or abs(oa - ob) != 1:
                errs.append("t=%d: agent %d makes an illegal move %r -> %r" % (t, i, steps[t - 1][i], pos[i]))
                continue
            inside.setdefault(e, []).append(ob - oa)
        for e, dirs in inside.items():
            if 1 in dirs and -1 in dirs:
                errs.append("t=%d: head-on inside edge %r" % (t, orient[e][:2]))
            cap = 1 if sched.model == "unit_capacity" else g.capacity(*orient[e][:2])
            if len(dirs) > cap:
                errs.append("t=%d: %d agents inside edge %r (capacity %d)" % (t, len(dirs), orient[e][:2], cap))
    return errs
