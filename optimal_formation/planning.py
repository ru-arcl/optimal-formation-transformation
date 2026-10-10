"""Distance-optimal path planning: CDC'12 Algorithm 1 (lines 1-5) and the Lemma-6 update.

Port of the planning half of ``original/java/src/projects/formation/system/FormationControlSystem.java``
("CS FCS"):

* :func:`all_pairs_shortest_paths` -- ``computeAllPairsShortestPaths`` / ``computeShortestPaths``
  (CS FCS:3418-3466): one BFS per start, one shortest path to every goal, including the special
  case "a start that is also a goal gets the zero-length path ``[s]``" (CS FCS:3453-3461).
  Algorithm 1, lines 1-3.
* :func:`shortest_path_set` -- ``getShortestPathSet`` (CS FCS:3399-3416): maximum-weight perfect
  matching on ``10000 - length`` (the reconstructed ``BipartiteMatcher``,
  :mod:`optimal_formation.matching`). Algorithm 1, line 4. Output in start (``S``) order.
* :func:`lemma6_update` -- ``getUpdatedShortestPathSet`` and its helpers ``addHead``,
  ``addShortestPathFromGoal``, ``reversePath``, ``buildDirectedGraph`` (CS FCS:3268-3397):
  re-pairs heads and tails inside the DAG induced by the path set so that ``q_1, ..., q_n`` is an
  order in which each ``q_i`` is a shortest DAG path from a remaining start to a *standalone*
  goal (CDC'12 Lemma 6 and Sec. V-A: reversed DAG, super source ``v0``, BFS). Algorithm 1,
  line 5. Total length is preserved.
* :func:`plan` -- the whole pipeline as run by ``createGridSystem2`` / ``createExampleGridSystem``
  / every ``do*`` map method (CS FCS:281-285, 629-645), or -- ``variant="distributed"`` -- the
  CDC'13 planning copy ``createGridSystem`` (``distributed/schedule/system/FormationControlSystem.java``,
  "DS FCS", :67-87), which feeds the matcher the starts/goals in ``addStartAndEnd`` call order and
  does not run Lemma 6. ``getShortestPathSet`` / ``computeAllPairsShortestPaths`` /
  ``computeShortestPaths`` of the DS copy (DS FCS:336-404) are identical to the CS ones.

Modes (docs/DESIGN.md sec. 3)
-----------------------------
``compat="original"`` reproduces the Java code under the reference configuration exactly,
including its exceptions, raised as :class:`~optimal_formation._java.OriginalCodeError`
subclasses where Java throws:

* an unreachable goal or ``|T| > |S|``: ``ArrayIndexOutOfBoundsException`` in
  ``computeAllPairsShortestPaths`` (CS FCS:3439-3440);
* ``|T| < |S|``: the matcher pairs some start with a column that has no path (weight 0), the
  matched path is ``null`` and ``buildDirectedGraph`` throws ``NullPointerException``
  (CS FCS:3387);
* no remaining start reachable from any standalone goal (input that is not a shortest path set):
  ``ArrayIndexOutOfBoundsException`` at ``lengthPathMap.values().toArray(...)[0]``
  (CS FCS:3319; issue Q14);
* an edge decremented that the DAG does not have: ``NullPointerException``
  (Graph.java:107).

``compat="fixed"`` (default) validates the input instead and raises ``ValueError`` with a clear
message (for Lemma 6: one path per start/goal pair over graph edges, every path simple, and the
union of the paths acyclic, as for every shortest path set; on such input the update cannot fail); on valid input it returns exactly the same result as ``"original"`` (the planning code
has no bug that changes a valid result; the "last zero-length path wins" rule, issue Q16, only
permutes robots that never move and is kept).

``order="java"`` (the graph's order) takes every tie-break from the emulated Java collection
orders: ``startLocationSet`` / ``endLocationSet`` / ``standAloneGoals`` are ``HashSet<Vertex>``
with identity hash 1 (``-XX:hashCode=2``; :class:`~optimal_formation._java.JavaHashSet` with
``key_kind="identity"``; issue Q5: the standalone goals iterate in *HashSet* order, not in T
order), adjacency sets are ``HashSet<Integer>``. ``order="sorted"`` uses ascending vertex ids for
all of them.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple, Union

from ._java import JavaArrayIndexOutOfBoundsException, JavaHashSet, JavaNullPointerException, OriginalCodeError
from .bfs import bfs_stopper, compute_all_pairs_shortest_paths
from .graph import COMPAT_MODES, ORDER_MODES, Graph, StartGoalSets
from .matching import MODES as TIEBREAK_MODES
from .matching import BipartiteMatcher

__all__ = [
    "PathSet",
    "Lemma6Iteration",
    "plan",
    "all_pairs_shortest_paths",
    "shortest_path_set",
    "lemma6_update",
    "build_directed_graph",
    "path_length",
    "order_injected_paths",
    "HEAD_ID",
]

Path = List[int]

#: Id of the Lemma-6 super source ``head`` (``new Vertex(new Point2D.Double(-1, -1), -1, dc)``;
#: the constructor's second argument is the radius, the id stays 0; CS FCS:3271). Grid ids are >= 1;
#: on a custom graph with a vertex 0, ``compat="fixed"`` picks a free id (see :func:`lemma6_update`).
HEAD_ID = 0


def path_length(p: Optional[Sequence[int]]) -> int:
    """Number of edges of a vertex-id path."""
    return 0 if not p else len(p) - 1


def _check(compat: str, order: str, tiebreak: Optional[str] = None) -> None:
    if compat not in COMPAT_MODES:
        raise ValueError("compat must be one of %s, got %r" % (COMPAT_MODES, compat))
    if order not in ORDER_MODES:
        raise ValueError("order must be one of %s, got %r" % (ORDER_MODES, order))
    if compat == "original" and order != "java":
        raise ValueError('compat="original" requires order="java" (docs/DESIGN.md sec. 3)')
    if tiebreak is not None and tiebreak not in TIEBREAK_MODES:
        raise ValueError("tiebreak must be one of %s, got %r" % (TIEBREAK_MODES, tiebreak))


# ---------------------------------------------------------------------------
# Result type
# ---------------------------------------------------------------------------


@dataclass
class Lemma6Iteration:
    """One iteration of the Lemma-6 extraction loop (CS FCS:3279-3342).

    ``sag``: the standalone goals (``count == 1``) in ``standAloneGoals`` iteration order;
    ``branch``: ``"zero"`` when a standalone goal is still a valid source (zero-length path, the
    *last* one in ``sag`` order wins: ``TreeMap.put(0, p)`` overwrites, CS FCS:3296-3303) or
    ``"bfs"`` (head ``v0`` + BFS, CS FCS:3304-3309); ``path``: the extracted ``q_i``, start to
    goal (after ``reversePath``).
    """

    sag: List[int]
    branch: str
    path: Optional[Path]  # None only for an iteration that threw (compat="original")

    def as_dict(self) -> Dict[str, object]:
        return {"sag": list(self.sag), "branch": self.branch,
                "path": None if self.path is None else list(self.path)}


@dataclass
class PathSet:
    """Output of :func:`plan` (and the pieces it is made of).

    Attributes
    ----------
    graph:
        The graph the paths live on.
    sources, targets:
        ``S`` and ``T`` in the order handed to the matcher (and to Lemma 6): the
        ``startLocationSet`` / ``endLocationSet`` ``toArray()`` order for the centralized code,
        ``addStartAndEnd`` call order for the distributed copy.
    pss:
        ``pss[i][j]`` = the BFS path ``S[i] -> T[j]`` (``None`` when absent); the original's
        ``|S| x |S|`` array in ``compat="original"``.
    matching:
        ``matching[i]`` = index into ``targets`` matched to ``sources[i]``.
    matched_paths:
        Algorithm 1 line 4 output (``paths[i] = pss[i][matching[i]]``), in ``S`` order.
    ordered_paths:
        Lemma-6 output ``q_1..q_n`` (priority order of the schedulers), or ``None`` when Lemma 6
        was not run.
    lemma6_trace:
        Per-iteration :class:`Lemma6Iteration` records.
    """

    graph: Graph
    sources: List[int]
    targets: List[int]
    pss: Optional[List[List[Optional[Path]]]] = None
    matching: Optional[List[int]] = None
    matched_paths: Optional[List[Optional[Path]]] = None
    ordered_paths: Optional[List[Path]] = None
    lemma6_trace: List[Lemma6Iteration] = field(default_factory=list)
    compat: str = "fixed"
    order: str = "java"
    tiebreak: str = "hungarian"
    variant: str = "central"

    @property
    def paths(self) -> List[Path]:
        """The paths a scheduler starts from: the Lemma-6 order if available, else the matched set."""
        if self.ordered_paths is not None:
            return self.ordered_paths
        return [p for p in (self.matched_paths or []) if p is not None]

    @property
    def n(self) -> int:
        return len(self.sources)

    @property
    def total_length(self) -> int:
        """Sum of path lengths (edges) of :attr:`paths`."""
        return sum(path_length(p) for p in self.paths)

    @property
    def ell_matched(self) -> int:
        """Longest matched path (edges)."""
        return max((path_length(p) for p in (self.matched_paths or []) if p is not None), default=0)

    def dist(self) -> Optional[List[List[int]]]:
        """``len(pss[i][j])`` in edges, ``-1`` for missing entries (the golden ``plan.dist``)."""
        if self.pss is None:
            return None
        return [[-1 if p is None else len(p) - 1 for p in row] for row in self.pss]

    def to_xy(self, paths: Optional[Sequence[Sequence[int]]] = None) -> List[List[Tuple[int, int]]]:
        """Paths as ``(x, y)`` lists (default: :attr:`paths`)."""
        ps = self.paths if paths is None else paths
        return [[self.graph.xy(v) for v in p] for p in ps]  # type: ignore[misc]


# ---------------------------------------------------------------------------
# Algorithm 1, lines 1-4
# ---------------------------------------------------------------------------


def _validate_endpoints(graph: Graph, sources: Sequence[int], targets: Sequence[int]) -> None:
    """``compat="fixed"`` input checks for Algorithm 1 (issue Q13)."""
    if len(sources) != len(targets):
        raise ValueError("need as many goals as starts (|S| = %d, |T| = %d)" % (len(sources), len(targets)))
    for name, vs in (("start", sources), ("goal", targets)):
        if len(set(vs)) != len(vs):
            raise ValueError("%ss must be distinct vertices: %r" % (name, list(vs)))
        for v in vs:
            if not graph.has_vertex(v):
                raise ValueError("%s %r is not a vertex of the graph" % (name, v))


def all_pairs_shortest_paths(
    graph: Graph, sources: Sequence[int], targets: Sequence[int], compat: str = "fixed",
    variant: str = "central",
) -> List[List[Optional[Path]]]:
    """Algorithm 1 lines 1-3: ``computeAllPairsShortestPaths`` (CS FCS:3418-3444).

    ``pss[i][j]`` is the BFS shortest path ``sources[i] -> targets[j]`` with the original
    tie-breaks (first discoverer in adjacency-set order, :mod:`optimal_formation.bfs`); a start
    that is also a goal gets ``[s]`` (CS FCS:3453-3461). ``compat="original"`` throws
    ``ArrayIndexOutOfBoundsException`` for an unreachable goal or ``|T| > |S|``;
    ``compat="fixed"`` raises ``ValueError`` (unreachable pairs would make the problem
    infeasible). ``variant`` only selects which copy's line numbers the exception cites.
    """
    if compat == "fixed":
        _validate_endpoints(graph, sources, targets)
        pss = compute_all_pairs_shortest_paths(graph, sources, targets, compat="fixed")
        for i, row in enumerate(pss):
            for j, p in enumerate(row):
                if p is None:
                    raise ValueError("goal %d is not reachable from start %d" % (targets[j], sources[i]))
        return pss
    return compute_all_pairs_shortest_paths(graph, sources, targets, compat="original", variant=variant)


def shortest_path_set(
    graph: Graph,
    sources: Sequence[int],
    targets: Sequence[int],
    compat: str = "fixed",
    tiebreak: str = "hungarian",
    pss: Optional[List[List[Optional[Path]]]] = None,
    variant: str = "central",
) -> Tuple[List[List[Optional[Path]]], List[int], List[Optional[Path]]]:
    """Algorithm 1 line 4: ``getShortestPathSet`` (CS FCS:3399-3416; DS FCS:336-353).

    Weights ``10000 - length`` (``int``, widened to ``double``) for every ``(i, j)`` with
    ``j < |T|``; the matcher is ``n x n`` with ``n = |S|``. Returns ``(pss, matching,
    paths)`` with ``paths[i] = pss[i][matching[i]]`` in ``S`` order. ``variant`` selects the
    copy whose line numbers ``compat="original"`` exceptions cite (CS / DS).
    """
    _check(compat, "java", tiebreak)
    if pss is None:
        pss = all_pairs_shortest_paths(graph, sources, targets, compat, variant)
    n = len(sources)
    bm = BipartiteMatcher(n)
    for i in range(n):
        for j in range(len(targets)):
            p = pss[i][j]
            if p is None:  # bm.setWeight(i, j, 10000 - pss[i][j].length)
                raise JavaNullPointerException("getShortestPathSet: no path S[%d] -> T[%d] "
                                               "(FormationControlSystem.java:%d)"
                                               % (i, j, 343 if variant == "distributed" else 3406))
            bm.set_weight(i, j, 10000 - (len(p) - 1))
    matching = bm.get_matching(tiebreak)
    paths: List[Optional[Path]] = []
    for i in range(n):
        m = matching[i]
        p = pss[i][m] if m < len(pss[i]) else None
        paths.append(None if p is None else list(p))
    if compat == "fixed" and any(p is None for p in paths):  # cannot happen after validation
        raise ValueError("matching left a start without a path")
    return pss, matching, paths


# ---------------------------------------------------------------------------
# Lemma 6
# ---------------------------------------------------------------------------


def build_directed_graph(paths: Sequence[Optional[Sequence[int]]], order: str = "java",
                         coords: Optional[Dict[int, Optional[Tuple[int, int]]]] = None
                         ) -> Tuple[Graph, Dict[int, int]]:
    """``buildDirectedGraph`` (CS FCS:3376-3397): the DAG of the path set with every edge
    *reversed* (goal -> start), edge multiplicities in ``edge_count``, and the per-vertex path
    counts (``Vertex.count``; reset to 0 for all graph vertices first, here: absent = 0).

    A ``None`` path throws ``NullPointerException`` (``p.vertexList``, CS FCS:3387).
    """
    dg = Graph(order=order)
    count: Dict[int, int] = {}
    for i, p in enumerate(paths):
        if p is None:
            raise JavaNullPointerException("buildDirectedGraph: path %d is null (FormationControlSystem.java:3387)" % i)
        vs = p[0]
        count[vs] = count.get(vs, 0) + 1
        for ve in p[1:]:
            count[ve] = count.get(ve, 0) + 1
            if coords is not None:
                dg.add_directed_edge(ve, vs, coords.get(ve), coords.get(vs))
            else:
                dg.add_directed_edge(ve, vs)
            vs = ve
    return dg, count


def _sag_order(targets: Sequence[int], count: Dict[int, int], order: str) -> List[int]:
    """``standAloneGoals`` (CS FCS:3284-3289): a fresh ``HashSet<Vertex>`` filled in ``targets``
    order with every goal whose count is 1, iterated by ``toArray()`` (CS FCS:3293)."""
    if order == "sorted":
        return sorted(t for t in set(targets) if count.get(t, 0) == 1)
    s: JavaHashSet[int] = JavaHashSet(key_kind="identity")
    for t in targets:
        if count.get(t, 0) == 1:
            s.add(t)
    return s.to_list()


def lemma6_update(
    graph: Graph,
    paths: Sequence[Optional[Sequence[int]]],
    sources: Sequence[int],
    targets: Sequence[int],
    compat: str = "fixed",
    order: Optional[str] = None,
    trace: Optional[List[Lemma6Iteration]] = None,
) -> Tuple[List[Path], List[Lemma6Iteration]]:
    """CDC'12 Lemma 6: ``getUpdatedShortestPathSet`` (CS FCS:3268-3344), exactly.

    Per iteration ``i = 0..|S|-1``:

    1. ``SAG`` = goals with ``count == 1`` in ``HashSet`` order (issue Q5);
    2. if some ``g`` in ``SAG`` is still a valid source, take ``[g]`` (the last such ``g`` in SAG
       order wins; CS FCS:3296-3303);
    3. otherwise add the head ``v0`` (id 0) with edges ``v0 -> g`` for ``g`` in SAG order
       (``addHead``, CS FCS:3346-3351; a fresh ``HashSet<Integer>`` because ``removeVertex(head)``
       deleted the old one), BFS from ``v0`` to the *first* discovered valid source
       (``bfsStopper``, BFS.java:58-83), drop ``v0`` and remove it from the DAG again
       (CS FCS:3364-3374, 3304-3309);
    4. ``q_i`` = the reversed path (start -> goal); its start leaves the valid sources;
    5. walking the found path goal -> start, every vertex's count drops by one; a vertex reaching
       0 is removed from the DAG (``Graph.removeVertex``: its set, its id in all sets, empty
       sets deleted), otherwise the edge to the next vertex loses one unit of multiplicity
       (``decrementEdgeCount``; removed, and the set deleted if empty, at 0) (CS FCS:3329-3341).

    Returns ``(ordered_paths, trace)``; a given ``trace`` list is filled in place (so that the
    iterations before an exception stay available).

    The head is vertex id 0 (:data:`HEAD_ID`), which cannot collide with a grid vertex (ids
    ``>= 1``). On a custom graph that has a vertex 0, ``compat="fixed"`` uses an id below every
    vertex id instead (with id 0 the head would merge with the real vertex and
    ``removeVertex(head)`` would delete it; docs/notes/original-code-issues.md Q33).
    """
    order = graph.order if order is None else order
    _check(compat, order)
    if compat == "fixed":
        _validate_lemma6_input(graph, paths, sources, targets)
    dg, count = build_directed_graph(paths, order, graph.coords)
    head = HEAD_ID
    if compat == "fixed" and (head in graph.coords or head in count):
        head = min(min(graph.coords, default=0), min(count, default=0)) - 1
    valid = set(sources)  # HashSet<Vertex> validSources; only membership is used
    out: List[Path] = []
    if trace is None:
        trace = []
    for _ in range(len(sources)):
        ss = [s for s in sources if s in valid]  # Vertex[] ss = validSources.toArray(): BFS targets
        sag = _sag_order(targets, count, order)
        it = Lemma6Iteration(sag=sag, branch="", path=[])
        trace.append(it)
        sp: Optional[Path] = None
        for g in sag:  # lengthPathMap.put(0, p): last wins
            if g in valid:
                sp = [g]
        if sp is not None:
            it.branch = "zero"
        else:
            it.branch = "bfs"
            dg.add_vertex(head)  # addHead
            for g in sag:
                dg.add_directed_edge(head, g)
            found = bfs_stopper(dg, head, ss)  # addShortestPathFromGoal
            dg.remove_vertex(head)
            if found is None:
                it.path = None  # type: ignore[assignment]  # as recorded: the iteration found no path
                msg = ("Lemma 6: no remaining start is reachable from a standalone goal "
                       "(the input is not a shortest path set)")
                if compat == "original":
                    raise JavaArrayIndexOutOfBoundsException(msg + " (FormationControlSystem.java:3319)")
                raise ValueError(msg)
            sp = found[1:]  # ps[i].vertexList.remove(0): drop the head
        rp = list(reversed(sp))  # reversePath
        it.path = rp
        out.append(rp)
        valid.discard(rp[0])
        for j, v in enumerate(sp):
            c = count.get(v, 0) - 1
            count[v] = c
            if c == 0:
                dg.remove_vertex(v)
            elif j < len(sp) - 1:
                try:
                    dg.decrement_edge_count(v, sp[j + 1])
                except JavaNullPointerException:
                    if compat == "original":
                        raise
                    raise ValueError("Lemma 6: inconsistent DAG edge %d -> %d" % (v, sp[j + 1]))
    if compat == "fixed":
        _check_lemma6_output(paths, out, sources, targets)
    return out, trace


def _check_lemma6_output(paths: Sequence[Optional[Sequence[int]]], out: Sequence[Path],
                         sources: Sequence[int], targets: Sequence[int]) -> None:
    """``compat="fixed"`` post-condition of Lemma 6 (CDC'12 Lemma 6: the update preserves the
    total length and the start/goal bijection). Cheap; guards against silent corruption."""
    if (sorted(p[0] for p in out) != sorted(sources) or sorted(p[-1] for p in out) != sorted(targets)
            or sum(len(p) - 1 for p in out) != sum(len(p) - 1 for p in paths if p is not None)):
        raise RuntimeError("Lemma 6 post-condition violated (internal error): the ordered paths do not "
                           "connect the starts to the goals with the input's total length")


def _validate_lemma6_input(graph: Graph, paths: Sequence[Optional[Sequence[int]]],
                           sources: Sequence[int], targets: Sequence[int]) -> None:
    _validate_endpoints(graph, sources, targets)
    if len(paths) != len(sources):
        raise ValueError("need one path per start (%d paths, %d starts)" % (len(paths), len(sources)))
    for k, p in enumerate(paths):
        if not p:
            raise ValueError("path %d is empty" % k)
        for a, b in zip(p, p[1:]):
            if b not in graph.neighbors(a):
                raise ValueError("path %d uses %d -> %d, which is not an edge" % (k, a, b))
        seen = set()
        for v in p:
            if v in seen:
                raise ValueError("path %d is not a simple path (vertex %s appears twice); Lemma 6 needs a "
                                 "shortest path set" % (k, v))
            seen.add(v)
    if sorted(p[0] for p in paths) != sorted(sources):  # type: ignore[index]
        raise ValueError("the paths must start at the starts, one path per start")
    if sorted(p[-1] for p in paths) != sorted(targets):  # type: ignore[index]
        raise ValueError("the paths must end at the goals, one path per goal")
    cycle = _directed_cycle(paths)  # type: ignore[arg-type]
    if cycle:
        raise ValueError("the paths are not a shortest path set: their union contains the directed cycle %s "
                         "(Lemma 6 needs an acyclic union)" % " -> ".join(str(v) for v in cycle))


def _directed_cycle(paths: Sequence[Sequence[int]]) -> Optional[List[int]]:
    """A directed cycle ``[u, ..., u]`` in the union of the paths' edges, or ``None``.

    CDC'12 Lemma 6 needs the input to be a shortest path set (Algorithm 1, line 4): a cycle in the
    union of a minimum-total-length path set could be cancelled, so its union is acyclic. On a
    cyclic union the update can shortcut through the cycle and lose length. Deterministic (DFS
    from the smallest vertex id, successors in ascending order) so that the browser engine
    reports the same cycle."""
    succ: Dict[int, List[int]] = {}
    for p in paths:
        for a, b in zip(p, p[1:]):
            succ.setdefault(a, [])
            if b not in succ[a]:
                succ[a].append(b)
    for vs in succ.values():
        vs.sort()
    state: Dict[int, int] = {}  # 1 = on the DFS stack, 2 = finished
    for root in sorted(succ):
        if root in state:
            continue
        trail = [root]
        nxt = [0]
        state[root] = 1
        while trail:
            u = trail[-1]
            vs = succ.get(u, [])
            if nxt[-1] == len(vs):
                state[u] = 2
                trail.pop()
                nxt.pop()
                continue
            v = vs[nxt[-1]]
            nxt[-1] += 1
            if state.get(v) == 1:
                return trail[trail.index(v):] + [v]
            if v not in state:
                state[v] = 1
                trail.append(v)
                nxt.append(0)
    return None


# ---------------------------------------------------------------------------
# Pipeline
# ---------------------------------------------------------------------------


def _endpoint_orders(starts: Union[StartGoalSets, Sequence[int]], goals: Optional[Sequence[int]],
                     variant: str, order: str) -> Tuple[List[int], List[int]]:
    if isinstance(starts, StartGoalSets):
        if goals is not None:
            raise ValueError("give either a StartGoalSets or starts and goals")
        if variant == "distributed":
            if order == "sorted":  # canonical: S/T are unlabeled sets (docs/DESIGN.md sec. 3)
                return sorted(starts.starts), sorted(starts.goals)
            # DS FCS:80-86: startVertexVector / goalVertexMap.values() (call order)
            return list(starts.starts), list(starts.goals)
        return starts.start_order(), starts.goal_order()
    if goals is None:
        raise ValueError("goals missing")
    s, t = list(starts), list(goals)
    if order == "sorted":
        s, t = sorted(s), sorted(t)
    return s, t


def plan(
    graph: Graph,
    starts: Union[StartGoalSets, Sequence[int]],
    goals: Optional[Sequence[int]] = None,
    *,
    compat: str = "fixed",
    tiebreak: str = "hungarian",
    lemma6: Optional[bool] = None,
    variant: str = "central",
) -> PathSet:
    """Algorithm 1 lines 1-5: BFS shortest paths, min-cost matching, Lemma-6 ordering.

    Parameters
    ----------
    graph:
        The graph (its ``order`` -- ``"java"`` or ``"sorted"`` -- decides every tie-break).
    starts, goals:
        A :class:`~optimal_formation.graph.StartGoalSets` (``S``/``T`` then come in the
        original's ``HashSet`` order, or call order for ``variant="distributed"``), or two
        vertex-id sequences taken as the ``S``/``T`` arrays (sorted when the graph is sorted).
    compat:
        ``"original"`` (exact, exceptions as :class:`OriginalCodeError`) or ``"fixed"``.
    tiebreak:
        Matcher tie-break, ``"hungarian"`` (reference configuration) or ``"lexmin"``.
    lemma6:
        Run the Lemma-6 update (default: ``True`` for ``variant="central"``, ``False`` for
        ``"distributed"``, whose code has no Lemma 6).
    variant:
        ``"central"`` (CS FCS:281-285, 629-645) or ``"distributed"`` (DS FCS:80-86).
    """
    order = graph.order
    _check(compat, order, tiebreak)
    if variant not in ("central", "distributed"):
        raise ValueError("variant must be 'central' or 'distributed'")
    if lemma6 is None:
        lemma6 = variant == "central"
    S, T = _endpoint_orders(starts, goals, variant, order)
    ps = PathSet(graph=graph, sources=S, targets=T, compat=compat, order=order, tiebreak=tiebreak, variant=variant)
    try:
        ps.pss, ps.matching, ps.matched_paths = shortest_path_set(graph, S, T, compat, tiebreak, variant=variant)
        if lemma6:
            ps.ordered_paths, ps.lemma6_trace = lemma6_update(graph, ps.matched_paths, S, T, compat, order,
                                                              trace=ps.lemma6_trace)
    except (OriginalCodeError, ValueError) as e:
        # the partial result (S/T, and the plan / Lemma-6 iterations reached so far), as the
        # golden recorder records it when the original throws
        e.path_set = ps  # type: ignore[attr-defined]
        raise
    return ps


def order_injected_paths(
    graph: Graph,
    paths: Sequence[Sequence[int]],
    sets: Optional[StartGoalSets] = None,
    compat: str = "fixed",
) -> PathSet:
    """Lemma 6 on a given path set ``Q`` (for example a paper figure): starts/goals are added
    with ``addStartAndEnd`` from the path endpoints (as the golden recorder does) unless ``sets``
    is given, and ``getUpdatedShortestPathSet(Q, startLocationSet, endLocationSet)`` runs."""
    if sets is None:
        sets = StartGoalSets(graph, "central", compat)
        for p in paths:
            sets.add_ids(p[0], p[-1])
    S, T = sets.start_order(), sets.goal_order()
    ps = PathSet(graph=graph, sources=S, targets=T, matched_paths=[list(p) for p in paths],
                 compat=compat, order=graph.order)
    try:
        ps.ordered_paths, _ = lemma6_update(graph, [list(p) for p in paths], S, T, compat, trace=ps.lemma6_trace)
    except (OriginalCodeError, ValueError) as e:
        e.path_set = ps  # type: ignore[attr-defined]  # partial: the iterations before the exception
        raise
    return ps

