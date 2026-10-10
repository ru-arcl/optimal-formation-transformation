"""Shortest-path-set induced vertex ordering ``d_c`` (CDC'13 Sec. III, Lemma 7 / Theorem 8).

Given an unscheduled path set ``Q = {q_1, ..., q_n}`` (Algorithm 1 output: shortest paths
from starts to goals with minimal total length, CDC'13 Properties 2-4), each path ``q_i``
carries its own *distance value function* (CDC'13 eq. (1))::

    d_i(u) = dist(head(q_i), u)        for u on q_i

and a function ``d'`` *respects* ``d`` when ``d'(u) - d'(v) = d(u) - d(v)`` on ``d``'s domain
(eq. (2)). Theorem 8: on every path cluster (a maximal set of transitively intersecting
paths) there is one ``d_c`` that respects every ``d_i`` of the cluster. Clusters share no
vertex, so the per-cluster functions combine into one global ``d_c`` (CDC'13 p.3, Sec. IV).
Algorithm 2 (``schedulers/algorithm2.py``) schedules by decreasing ``d_c`` of the next vertex.

Construction (Lemma 7, eq. (3)): start from ``d_c = d_1`` of one path of the cluster; for a
path ``q_j`` that intersects the current domain in a vertex ``u*`` set
``d_c(u) = d_c(u*) + d_j(u) - d_j(u*)`` on ``q_j``; repeat until the cluster is covered.
:func:`distance_values` does exactly this and then verifies that the result respects every
``d_i`` (it does whenever ``Q`` satisfies Properties 2-4; otherwise a :class:`ValueError`
names the violated pair).

Paper erratum P2 (docs/notes/paper-errata.md): Theorem 8 states ``d_c : V(Q_c) -> Z+``, but
eq. (3) can produce negative values -- on CDC'12/13 Fig. 1, merging ``q_4`` into ``d_5`` at
``u* = (1,4)`` gives ``d_c((0,3)) = 1 + 0 - 2 = -1``. ``d_c`` is unique only up to an additive
constant per cluster, so we shift every cluster to have minimum 0 (``shift="cluster"``,
default); ``shift=None`` returns the raw eq. (3) values.

Edge lengths: CDC'13 Sec. VI keeps all of Sec. III for integer edge lengths ``d(e)``.
Pass ``length(u, v)`` to use ``d_i(u)`` = weighted distance along ``q_i`` (paths in ``Q``
are shortest paths, so the distance along the path equals ``dist`` on the graph).

Vertices may be any hashable labels (ints for grid graphs, names for custom graphs).
"""
from __future__ import annotations

from typing import Callable, Dict, Hashable, List, Optional, Sequence

__all__ = [
    "path_distance_values",
    "clusters",
    "lemma7_merge",
    "distance_values",
    "respects",
    "check_respects_all",
]

V = Hashable
LengthFn = Callable[[V, V], int]


def path_distance_values(q: Sequence[V], length: Optional[LengthFn] = None) -> Dict[V, int]:
    """``d_i`` of one path (CDC'13 eq. (1)): distance from ``head(q)`` along ``q``.

    ``q`` must be a simple path (a shortest path is); a repeated vertex raises ``ValueError``.
    """
    d: Dict[V, int] = {}
    acc = 0
    prev = None
    for k, u in enumerate(q):
        if k > 0:
            acc += 1 if length is None else int(length(prev, u))
        if u in d:
            raise ValueError("path visits %r twice; not a shortest path" % (u,))
        d[u] = acc
        prev = u
    return d


def clusters(Q: Sequence[Sequence[V]]) -> List[List[int]]:
    """Maximal path clusters of ``Q`` (CDC'13 Sec. III: ``q_i``, ``q_j`` are *linked* if they
    intersect, i.e. share a vertex, or are both linked to some ``q_k``).

    Returns lists of path indices; each list ascending, lists ordered by their smallest
    index. Paths that share an edge share its endpoints, so vertex sharing is the criterion.
    """
    parent = list(range(len(Q)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    owner: Dict[V, int] = {}
    for i, q in enumerate(Q):
        for u in q:
            j = owner.setdefault(u, i)
            if j != i:
                ri, rj = find(i), find(j)
                if ri != rj:
                    parent[max(ri, rj)] = min(ri, rj)
    groups: Dict[int, List[int]] = {}
    for i in range(len(Q)):
        groups.setdefault(find(i), []).append(i)
    return [groups[r] for r in sorted(groups)]


def lemma7_merge(
    Q: Sequence[Sequence[V]],
    cluster: Sequence[int],
    length: Optional[LengthFn] = None,
) -> Dict[V, int]:
    """Raw (unshifted) ``d_c`` of one cluster built with CDC'13 eq. (3).

    Start with ``d_c = d_i`` of the first path of ``cluster``; then repeatedly take the
    lowest-index unmerged path ``q_j`` that intersects the current domain, let ``u*`` be its
    first vertex (along ``q_j``) already in the domain, and set
    ``d_c(u) = d_c(u*) + d_j(u) - d_j(u*)`` for the *new* vertices of ``q_j``. Vertices already
    in the domain keep their value; :func:`check_respects_all` verifies consistency.
    """
    todo = list(cluster)
    if not todo:
        return {}
    di = {i: path_distance_values(Q[i], length) for i in todo}
    first = todo.pop(0)
    dc: Dict[V, int] = dict(di[first])
    missing = object()  # None is itself a valid hashable vertex label.
    while todo:
        for k, j in enumerate(todo):
            ustar = next((u for u in Q[j] if u in dc), missing)
            if ustar is not missing:
                break
        else:  # pragma: no cover - cluster() guarantees connectivity
            raise ValueError("paths %r do not form a cluster" % (list(cluster),))
        todo.pop(k)
        base = dc[ustar] - di[j][ustar]
        for u in Q[j]:
            if u not in dc:
                dc[u] = base + di[j][u]
    return dc


def respects(dc: Dict[V, int], d: Dict[V, int]) -> bool:
    """CDC'13 eq. (2): ``dc`` is defined on ``d``'s domain and differences agree."""
    if not d:
        return True
    items = list(d.items())
    u0, d0 = items[0]
    if u0 not in dc:
        return False
    off = dc[u0] - d0
    return all(u in dc and dc[u] - du == off for u, du in items)


def check_respects_all(dc: Dict[V, int], Q: Sequence[Sequence[V]], length: Optional[LengthFn] = None) -> None:
    """Raise ``ValueError`` unless ``dc`` respects ``d_i`` for every path of ``Q``."""
    for i, q in enumerate(Q):
        d = path_distance_values(q, length)
        if not respects(dc, d):
            bad = [u for u in q if u not in dc]
            if bad:
                raise ValueError("d_c undefined on vertex %r of path %d" % (bad[0], i))
            off = dc[q[0]] - d[q[0]]
            u = next(u for u in q if dc[u] - d[u] != off)
            raise ValueError(
                "no consistent vertex ordering: d_c does not respect d_%d at %r "
                "(Q is not a distance-optimal shortest path set? CDC'13 Theorem 8 needs "
                "Properties 2-4)" % (i, u))


def distance_values(
    Q: Sequence[Sequence[V]],
    length: Optional[LengthFn] = None,
    shift: Optional[str] = "cluster",
    check: bool = True,
) -> Dict[V, int]:
    """Global distance value function ``d_c`` of a path set (CDC'13 Theorem 8).

    Parameters
    ----------
    Q:
        Paths as vertex sequences, ``q[0] = head``, ``q[-1] = tail``.
    length:
        Optional integer edge length ``length(u, v)`` (CDC'13 Sec. VI); default 1 per edge.
    shift:
        ``"cluster"`` (default): add a constant per cluster so its minimum is 0 (``Z+`` as in
        Theorem 8; erratum P2). ``"global"``: one constant so the global minimum is 0.
        ``None``: raw eq. (3) values (may be negative).
    check:
        Verify that the result respects every ``d_i`` (raises ``ValueError`` otherwise).

    Returns a dict vertex -> value over ``V(Q)``.

    >>> dc = distance_values([[1, 2, 3], [5, 2, 3, 4]])
    >>> [dc[v] for v in (1, 5, 2, 3, 4)]
    [0, 0, 1, 2, 3]
    """
    dc: Dict[V, int] = {}
    for cl in clusters(Q):
        part = lemma7_merge(Q, cl, length)
        if shift == "cluster" and part:
            m = min(part.values())
            part = {u: x - m for u, x in part.items()}
        dc.update(part)
    if shift == "global" and dc:
        m = min(dc.values())
        dc = {u: x - m for u, x in dc.items()}
    elif shift not in (None, "cluster", "global"):
        raise ValueError("shift must be 'cluster', 'global' or None")
    if check:
        check_respects_all(dc, Q, length)
    return dc
