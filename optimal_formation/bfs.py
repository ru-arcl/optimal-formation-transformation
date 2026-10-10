"""Breadth-first search with the original's tie-breaks (port of ``BFS.java`` + ``PathFinderWorker.java``).

``original/java/src/projects/formation/system/{BFS,PathFinderWorker,BFSWorker}.java`` and the
copies in ``original/java/src/projects/formation/distributed/schedule/system/`` are identical
apart from the package line (checked with ``diff``), so one port serves both
variants.

Semantics reproduced exactly:

* FIFO queue (``LinkedList``); neighbours in adjacency-set iteration order
  (:meth:`Graph.neighbors`, Java ``HashSet<Integer>`` order or sorted).
* The root is *not* put into the visited set (BFS.java:63-64, 90-91; issue
  Q24), so it is enqueued once more when first seen as a neighbour; harmless.
* ``worker.doWork(v, n)`` is called for *every* neighbour ``n`` of a dequeued
  ``v``, visited or not. ``PathFinderWorker.doWork`` (PathFinderWorker.java:
  22-45) sets ``n.parent = v`` only if ``n`` has no parent yet, and records the
  path root..n when ``n`` is a target. The caller marks the root as its own
  parent (``source.parentId = source.id``, FormationControlSystem.java:3448,
  3366), so the root is never recorded through ``doWork``.
* Stop rules are checked after every ``doWork``: ``bfsStopper`` (BFS.java:
  58-83) stops at the first recorded path; ``bfsStopper2`` (BFS.java:85-110)
  when the number of recorded paths equals ``stopSize`` (paths recorded before
  the search, such as the zero-length path of a source that is also a target,
  count -- but are only compared after the first ``doWork``).
* A neighbour id without a vertex makes ``doWork`` dereference ``null``
  (``NullPointerException``); never happens for graphs built through
  :class:`~optimal_formation.graph.Graph`.

``parentId`` lives on the shared ``Vertex`` objects in Java and is reset by the
callers before each search (all vertices of the searched graph,
FormationControlSystem.java:3429-3432, 3469-3475); a fresh parent map per call
is equivalent because a search only reaches vertices of its own graph.
"""
from __future__ import annotations

from collections import deque
from typing import Callable, Dict, Iterable, List, Optional, Sequence

from ._java import JavaArrayIndexOutOfBoundsException, JavaNullPointerException
from .graph import Graph

__all__ = [
    "bfs",
    "bfs_stopper",
    "bfs_stopper2",
    "compute_shortest_paths",
    "compute_all_pairs_shortest_paths",
    "walk_parents",
]

Path = List[int]


def walk_parents(parent: Dict[int, int], v: int) -> Path:
    """The path root..v recorded by ``PathFinderWorker.doWork`` (PathFinderWorker.java:26-39):
    follow parents until a vertex that is its own parent, then reverse."""
    out = []
    temp = v
    while True:  # do { add(temp); temp = parent(temp) } while (temp.parentId != temp.id)
        out.append(temp)
        temp = parent[temp]
        if parent[temp] == temp:
            break
    out.append(temp)
    out.reverse()
    return out


def bfs(graph: Graph, root: int, work: Callable[[int, int], bool]) -> None:
    """``BFS.bfs`` / ``bfsStopper*`` loop with a worker callback.

    ``work(v, n)`` is called for every neighbour ``n`` of every dequeued ``v``;
    returning ``True`` stops the search (the stoppers' check after ``doWork``).
    """
    visited = set()
    queue = deque([root])
    has_vertex = graph.has_vertex
    neighbors = graph.neighbors
    while queue:
        v = queue.popleft()
        for n in neighbors(v):
            if not has_vertex(n):
                raise JavaNullPointerException(
                    "BFS: neighbour id %d of %d has no vertex (PathFinderWorker.java:23)" % (n, v))
            if n not in visited:
                queue.append(n)
                visited.add(n)
            if work(v, n):
                return


def _search(graph: Graph, root: int, targets: Iterable[int], stop: Callable[[int], bool],
            preset: int = 0) -> List[Path]:
    """Run ``bfs`` with ``PathFinderWorker`` semantics; returns paths in the order
    they were recorded. ``stop(k)`` is evaluated with ``k`` = recorded paths
    (+ ``preset`` paths recorded before the search) after every ``doWork``."""
    target_set = set(targets)
    parent: Dict[int, int] = {root: root}
    found: List[Path] = []

    def work(v: int, n: int) -> bool:
        if n not in parent:
            parent[n] = v
            if n in target_set:
                found.append(walk_parents(parent, n))
        return stop(len(found) + preset)

    bfs(graph, root, work)
    return found


def bfs_stopper(graph: Graph, root: int, targets: Iterable[int]) -> Optional[Path]:
    """``BFS.bfsStopper`` + ``PathFinderWorker``: the first target reached, as the
    path root..target (``None`` if no target is reachable). Used by Lemma 6
    (``addShortestPathFromGoal``, FormationControlSystem.java:3364-3374)."""
    found = _search(graph, root, targets, lambda k: k > 0)
    return found[0] if found else None


def bfs_stopper2(graph: Graph, root: int, targets: Iterable[int], stop_size: int, preset: int = 0) -> List[Path]:
    """``BFS.bfsStopper2`` + ``PathFinderWorker``: paths root..t in the order the
    targets were reached, stopping when ``preset + len(paths) == stop_size``."""
    return _search(graph, root, targets, lambda k: k == stop_size, preset)


def compute_shortest_paths(graph: Graph, source: int, targets: Sequence[int]) -> List[Path]:
    """``computeShortestPaths`` (CS FormationControlSystem.java:3446-3466, DS :383-404).

    One BFS-shortest path from ``source`` to every reachable target: the
    zero-length path ``[source]`` once per occurrence of ``source`` in
    ``targets``, then the BFS paths in discovery order (``worker.pathSet`` is a
    ``HashSet<Path>``, whose order the callers never rely on)."""
    pre = [[source] for t in targets if t == source]
    return pre + bfs_stopper2(graph, source, targets, len(targets), preset=len(pre))


#: Source lines of the two ``computeAllPairsShortestPaths`` copies that can throw (CS / DS).
_APSP_LINES = {"central": (3439, 3440), "distributed": (376, 377)}


def compute_all_pairs_shortest_paths(
    graph: Graph, sources: Sequence[int], targets: Sequence[int], compat: str = "fixed",
    variant: str = "central",
) -> List[List[Optional[Path]]]:
    """``computeAllPairsShortestPaths`` (CS FormationControlSystem.java:3418-3444, DS :355-381):
    ``pss[i][j]`` = path from ``sources[i]`` to ``targets[j]`` (Algorithm 1, lines 1-3).

    The original sizes ``pss`` as ``sources.length x sources.length`` and reads
    ``ps[j]`` for ``j < targets.length``, so an unreachable target (fewer paths
    than targets) or ``|T| > |S|`` throws ``ArrayIndexOutOfBoundsException``
    (``compat="original"``; the message cites the line of the ``variant``'s copy, CS :3439/:3440
    or DS :376/:377). ``compat="fixed"`` returns ``None`` for unreachable
    pairs and an ``|S| x |T|`` table.
    """
    line_get, line_put = _APSP_LINES[variant]
    index: Dict[int, int] = {}
    for j, t in enumerate(targets):
        index[t] = j  # HashMap put: a duplicate target id keeps the last index
    n_cols = len(sources) if compat == "original" else len(targets)
    pss: List[List[Optional[Path]]] = [[None] * n_cols for _ in sources]
    for i, s in enumerate(sources):
        ps = compute_shortest_paths(graph, s, targets)
        if compat == "original":
            if len(ps) < len(targets):
                raise JavaArrayIndexOutOfBoundsException(
                    "computeAllPairsShortestPaths: %d of %d targets reachable from %d "
                    "(FormationControlSystem.java:%d)" % (len(ps), len(targets), s, line_get))
            for j in range(len(targets)):
                col = index[ps[j][-1]]
                if col >= n_cols:
                    raise JavaArrayIndexOutOfBoundsException(
                        "computeAllPairsShortestPaths: |T| > |S| (FormationControlSystem.java:%d)" % line_put)
                pss[i][col] = ps[j]
        else:
            for p in ps:
                pss[i][index[p[-1]]] = p
    return pss
