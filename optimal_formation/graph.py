"""Graphs, grid builders and random instance generators (port of ``Graph.java``).

Port of ``original/java/src/projects/formation/system/Graph.java`` (centralized, "CS") and
``original/java/src/projects/formation/distributed/schedule/system/Graph.java`` ("DS"). The two
files are identical except that only the CS copy has the city-map band-hole
builder (CS Graph.java:407-432); one :class:`Graph` class serves both.

Conventions (docs/DESIGN.md sec. 5): ``x`` = column, ``y`` = row, origin
top-left, vertex id ``getId(x, y) = y*cols + x + 1`` (Graph.java:239-241, no
bounds check). ``remove_vertex_rc(row, col)`` keeps the original's
``removeVertex(row, col)`` argument order.

Neighbour order. Every BFS tie-break of the original comes from the iteration
order of the per-vertex ``HashSet<Integer>`` adjacency sets
(``adjacencySetMap``, Graph.java:28). With ``order="java"`` each set is a
:class:`~optimal_formation._java.JavaHashSet` that receives *exactly* the
original sequence of ``add``/``remove`` calls (grid construction inserts
``id-1, id+1, id-cols, id+cols`` and then removes the off-grid ones,
Graph.java:149-172; vertex removal strips the id from every set and deletes
sets that become empty, Graph.java:42-81; ``decrementEdgeCount`` removes an
edge when its multiplicity drops to 0 and deletes the set if empty,
Graph.java:104-118; a deleted set is re-created empty by ``addDirectedEdge``,
Graph.java:86-90). With ``order="sorted"`` neighbours are returned in
ascending id order instead (canonical mode, docs/DESIGN.md sec. 3).

Vertices are plain ``int`` ids. ``HashSet<Vertex>`` orders elsewhere in the
original (start/goal sets, standalone goals) are identity-hash orders; under the
reference configuration (``-XX:hashCode=2``) they are emulated with
``JavaHashSet(key_kind="identity")`` keyed by vertex id (see
:class:`StartGoalSets`).
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional, Set, Tuple

from ._java import (
    JavaHashSet,
    JavaNullPointerException,
    JavaRandom,
    OriginalCodeHang,
    math_random_generator,
)

__all__ = [
    "Graph",
    "create_2d_grid_graph",
    "create_generic_2d_grid_graph",
    "create_example_generic_2d_grid_graph",
    "create_example_generic_2d_grid_graph2",
    "create_generic_2d_grid_graph_with_holes",
    "create_generic_2d_grid_graph_with_band_holes",
    "grid_with_holes",
    "StartGoalSets",
    "random_grid_instance",
    "COMPAT_MODES",
    "ORDER_MODES",
]

COMPAT_MODES = ("original", "fixed")
ORDER_MODES = ("java", "sorted")

XY = Tuple[int, int]


def _check_modes(compat: str, order: str) -> None:
    if compat not in COMPAT_MODES:
        raise ValueError("compat must be one of %s, got %r" % (COMPAT_MODES, compat))
    if order not in ORDER_MODES:
        raise ValueError("order must be one of %s, got %r" % (ORDER_MODES, order))
    if compat == "original" and order != "java":
        raise ValueError('compat="original" requires order="java" (docs/DESIGN.md sec. 3)')


class _SortedIntSet:
    """Adjacency set for ``order="sorted"``: iteration in ascending id order."""

    __slots__ = ("_s", "_cache")

    def __init__(self) -> None:
        self._s: Set[int] = set()
        self._cache: Optional[List[int]] = None

    def add(self, x: int) -> bool:
        if x in self._s:
            return False
        self._s.add(x)
        self._cache = None
        return True

    def remove(self, x: int) -> bool:
        if x not in self._s:
            return False
        self._s.discard(x)
        self._cache = None
        return True

    def __contains__(self, x: object) -> bool:
        return x in self._s

    def __len__(self) -> int:
        return len(self._s)

    def to_list(self) -> List[int]:
        if self._cache is None:
            self._cache = sorted(self._s)
        return list(self._cache)


class Graph:
    """Port of ``Graph.java``: vertex ids, coordinates and adjacency sets.

    Attributes mirror the Java fields: :attr:`coords` (``idVertexMap``: id ->
    ``(x, y)`` or ``None`` for vertices without coordinates, e.g. the Lemma-6
    head), adjacency sets (``adjacencySetMap``), edge multiplicities
    (``edgeCountMap``), :attr:`rows`, :attr:`cols`, :attr:`generic`.
    """

    def __init__(self, rows: int = 0, cols: int = 0, order: str = "java") -> None:
        if order not in ORDER_MODES:
            raise ValueError("order must be one of %s" % (ORDER_MODES,))
        self.rows = rows
        self.cols = cols
        self.order = order
        self.generic = False
        self.coords: Dict[int, Optional[XY]] = {}
        self._adj: Dict[int, object] = {}
        # reverse index: id -> keys whose adjacency set contains id (lets
        # remove_vertex skip sets where Java's remove(id) is a no-op)
        self._rev: Dict[int, Set[int]] = {}
        self._empty: Set[int] = set()  # keys of empty adjacency sets
        self.edge_count: Dict[Tuple[int, int], int] = {}
        self._nbr_cache: Dict[int, Tuple[int, ...]] = {}

    # ------------------------------------------------------------------ basics
    def get_id(self, x: int, y: int) -> int:
        """``getId(x, y) = y*columns + x + 1`` (Graph.java:239-241); no bounds check."""
        return y * self.cols + x + 1

    def xy(self, vid: int) -> Optional[XY]:
        return self.coords.get(vid)

    def __contains__(self, vid: object) -> bool:
        return vid in self.coords

    def has_vertex(self, vid: int) -> bool:
        return vid in self.coords

    def vertex_ids(self) -> List[int]:
        return list(self.coords)

    def __len__(self) -> int:
        return len(self.coords)

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.cols and 0 <= y < self.rows

    def neighbors(self, vid: int) -> Tuple[int, ...]:
        """``adjacencySetMap.get(id).toArray()``; ``()`` when there is no set."""
        c = self._nbr_cache.get(vid)
        if c is None:
            s = self._adj.get(vid)
            c = () if s is None else tuple(s.to_list())  # type: ignore[attr-defined]
            self._nbr_cache[vid] = c
        return c

    def has_adjacency_set(self, vid: int) -> bool:
        """Whether ``adjacencySetMap`` has a (possibly empty) set for ``vid``."""
        return vid in self._adj

    def adjacency(self) -> Dict[int, List[int]]:
        """All adjacency sets (ascending key order) with their iteration order."""
        return {k: list(self.neighbors(k)) for k in sorted(self._adj)}

    def edges(self) -> List[Tuple[int, int]]:
        return [(a, b) for a in sorted(self._adj) for b in self.neighbors(a)]

    # ------------------------------------------------------- adjacency set ops
    def _new_set(self) -> object:
        return JavaHashSet() if self.order == "java" else _SortedIntSet()

    def _put_set(self, vid: int) -> object:
        """``adjacencySetMap.put(id, new HashSet<Integer>())`` (replaces any old set)."""
        if vid in self._adj:
            self._delete_set(vid)
        s = self._new_set()
        self._adj[vid] = s
        self._empty.add(vid)
        self._nbr_cache.pop(vid, None)
        return s

    def _set_add(self, vid: int, s: object, x: int) -> None:
        if s.add(x):  # type: ignore[attr-defined]
            self._rev.setdefault(x, set()).add(vid)
            self._empty.discard(vid)
            self._nbr_cache.pop(vid, None)

    def _set_remove(self, vid: int, s: object, x: int) -> None:
        if s.remove(x):  # type: ignore[attr-defined]
            r = self._rev.get(x)
            if r is not None:
                r.discard(vid)
            if len(s) == 0:  # type: ignore[arg-type]
                self._empty.add(vid)
            self._nbr_cache.pop(vid, None)

    def _delete_set(self, vid: int) -> None:
        """``adjacencySetMap.remove(id)``."""
        s = self._adj.pop(vid, None)
        if s is None:
            return
        for x in s.to_list():  # type: ignore[attr-defined]
            r = self._rev.get(x)
            if r is not None:
                r.discard(vid)
        self._empty.discard(vid)
        self._nbr_cache.pop(vid, None)

    # ------------------------------------------------------------ Graph.java API
    def add_vertex(self, vid: int, xy: Optional[XY] = None) -> None:
        """``addVertex`` (Graph.java:124-127). Keeps known coordinates when ``xy`` is None."""
        if xy is not None or vid not in self.coords:
            self.coords[vid] = xy

    def add_directed_edge(self, a: int, b: int, xy_a: Optional[XY] = None, xy_b: Optional[XY] = None) -> None:
        """``addDirectedEdge`` (Graph.java:83-102): adds both vertices, the edge
        ``a -> b`` (creating ``a``'s set if absent) and increments its multiplicity."""
        self.add_vertex(a, xy_a)
        self.add_vertex(b, xy_b)
        s = self._adj.get(a)
        if s is None:
            s = self._put_set(a)
        self._set_add(a, s, b)
        key = (a, b)
        self.edge_count[key] = self.edge_count.get(key, 0) + 1

    def add_undirected_edge(self, a: int, b: int) -> None:
        """``addDirectedEdge(a, b)`` then ``addDirectedEdge(b, a)``."""
        self.add_directed_edge(a, b)
        self.add_directed_edge(b, a)

    def decrement_edge_count(self, a: int, b: int) -> None:
        """``decrementEdgeCount`` (Graph.java:104-118). An unknown edge throws a
        ``NullPointerException`` in Java (unboxing ``null``; issue Q14)."""
        key = (a, b)
        count = self.edge_count.get(key)
        if count is None:
            raise JavaNullPointerException("decrementEdgeCount: no edge %d -> %d (Graph.java:107)" % key)
        if count == 1:
            del self.edge_count[key]
            s = self._adj.get(a)
            if s is None:
                raise JavaNullPointerException("decrementEdgeCount: no adjacency set for %d (Graph.java:110)" % a)
            self._set_remove(a, s, b)
            if len(s) == 0:  # type: ignore[arg-type]
                self._delete_set(a)
        else:
            self.edge_count[key] = count - 1

    def remove_vertex(self, vid: int) -> None:
        """``removeVertex(Vertex)`` / ``removeVertex(row, col)`` (Graph.java:42-81).

        Removes the vertex and its set, removes ``vid`` from every other set and
        deletes every set that is empty afterwards. Java visits all sets; only
        the sets containing ``vid`` and the already-empty ones can change, so
        only those are touched here (same resulting state and orders).
        """
        self.coords.pop(vid, None)
        self._delete_set(vid)
        holders = sorted(self._rev.get(vid, ()))
        for k in holders:
            s = self._adj[k]
            self._set_remove(k, s, vid)
        for k in sorted(self._empty):
            self._delete_set(k)
        self._rev.pop(vid, None)

    def remove_vertex_rc(self, row: int, col: int) -> None:
        """``removeVertex(int row, int col)``: note the (row, col) order (Graph.java:42-43)."""
        self.remove_vertex(self.get_id(col, row))

    def is_connected_without_vertex(self, vid: int, compat: str = "fixed") -> bool:
        """``isConnectedWithoutVertex`` (Graph.java:318-333): are consecutive
        neighbours (in set order) pairwise connected avoiding ``vid``?

        A vertex without adjacency set throws a ``NullPointerException`` in the
        original (issue Q14); ``compat="fixed"`` returns ``True`` (removing an
        isolated vertex cannot disconnect anything).
        """
        if vid not in self._adj:
            if compat == "original":
                raise JavaNullPointerException("isConnectedWithoutVertex(%d): no neighbour set (Graph.java:323)" % vid)
            return True
        nbrs = self.neighbors(vid)
        if len(nbrs) == 1:
            return True
        for i in range(len(nbrs) - 1):
            if not self._connected_without(nbrs[i], nbrs[i + 1], vid):
                return False
        return True

    def _connected_without(self, a: int, b: int, avoid: int) -> bool:
        """``areVerticesConnectedWithoutV3`` (Graph.java:342-371)."""
        visited = {avoid}
        queue = [a]
        head = 0
        while head < len(queue):
            v = queue[head]
            head += 1
            for n in self.neighbors(v):
                if n not in visited:
                    if n == b:
                        return True
                    queue.append(n)
                    visited.add(n)
        return False

    # -------------------------------------------------------------- utilities
    def copy(self) -> "Graph":
        """Deep copy that preserves all adjacency orders (replays the sets)."""
        g = Graph(self.rows, self.cols, self.order)
        g.generic = self.generic
        g.coords = dict(self.coords)
        for k, s in self._adj.items():
            if isinstance(s, JavaHashSet):
                g._adj[k] = s.clone_exact()  # same table/bins, evolves identically
            else:
                ns = _SortedIntSet()
                for x in s.to_list():  # type: ignore[attr-defined]
                    ns.add(x)
                g._adj[k] = ns
        g._rev = {k: set(v) for k, v in self._rev.items()}
        g._empty = set(self._empty)
        g.edge_count = dict(self.edge_count)
        return g

    def removed_cells(self) -> List[XY]:
        """Grid cells ``(x, y)`` without a vertex (holes), sorted by id."""
        out = []
        for y in range(self.rows):
            for x in range(self.cols):
                if self.get_id(x, y) not in self.coords:
                    out.append((x, y))
        return out

    @classmethod
    def from_edges(
        cls,
        edges: Iterable[Tuple[int, int]],
        coords: Optional[Dict[int, Optional[XY]]] = None,
        order: str = "java",
        directed: bool = False,
    ) -> "Graph":
        """Custom graph from an edge list, built as the original code would be
        driven by a same-package builder: ``addVertex`` for every vertex in
        ``coords`` (in order), then per edge ``addDirectedEdge(a, b)`` and,
        unless ``directed``, ``addDirectedEdge(b, a)``. The edge order defines
        the adjacency insertion order."""
        g = cls(order=order)
        g.generic = True
        for vid, xy in (coords or {}).items():
            g.add_vertex(vid, xy)
        for a, b in edges:
            g.add_directed_edge(a, b)
            if not directed:
                g.add_directed_edge(b, a)
        return g

    def __repr__(self) -> str:
        return "Graph(rows=%d, cols=%d, |V|=%d, order=%r)" % (self.rows, self.cols, len(self.coords), self.order)


# ---------------------------------------------------------------------------
# Grid builders
# ---------------------------------------------------------------------------


def create_2d_grid_graph(rows: int, cols: int, order: str = "java", compat: str = "fixed") -> Graph:
    """``Graph.create2DGridGraph`` (Graph.java:135-180): vertex ``(x=j, y=i)``,
    neighbours inserted ``id-1, id+1, id-cols, id+cols`` and then the off-grid
    ones removed (top, left, bottom, right, in that order).

    Single-column grids (``cols == 1``, docs/notes/original-code-issues.md Q31): there
    ``id-1 == id-cols`` and ``id+1 == id+cols``, and every vertex is both in the first and the
    last column, so the original's left/right removals (Graph.java:163-170) also strip the
    vertical neighbours and the graph has *no edges*. ``compat="original"`` keeps that;
    ``"fixed"`` (default) skips the left/right removals when ``cols == 1``, giving the path graph
    (identical to the original for every ``cols >= 2``).
    """
    if compat not in COMPAT_MODES:
        raise ValueError("compat must be one of %s" % (COMPAT_MODES,))
    lr = cols > 1 or compat == "original"  # left/right removals (Q31)
    g = Graph(rows, cols, order)
    for i in range(rows):
        for j in range(cols):
            g.coords[g.get_id(j, i)] = (j, i)
    for i in range(rows):
        for j in range(cols):
            vid = g.get_id(j, i)
            s = g._put_set(vid)
            g._set_add(vid, s, vid - 1)
            g._set_add(vid, s, vid + 1)
            g._set_add(vid, s, vid - cols)
            g._set_add(vid, s, vid + cols)
            if i == 0:
                g._set_remove(vid, s, vid - cols)
            if j == 0 and lr:
                g._set_remove(vid, s, vid - 1)
            if i == rows - 1:
                g._set_remove(vid, s, vid + cols)
            if j == cols - 1 and lr:
                g._set_remove(vid, s, vid + 1)
    # ids outside the grid were only transiently in the sets
    for x in [x for x, r in g._rev.items() if not r]:
        del g._rev[x]
    return g


def grid_with_holes(rows: int, cols: int, holes: Iterable[XY], order: str = "java", compat: str = "fixed") -> Graph:
    """A ``create2DGridGraph`` grid with the cells ``(x, y)`` removed one by one
    in the given order (as the hard-coded maps do with ``removeVertex``)."""
    g = create_2d_grid_graph(rows, cols, order, compat)
    g.generic = True
    for x, y in holes:
        g.remove_vertex_rc(y, x)
    return g


def create_generic_2d_grid_graph(rows: int, cols: int, order: str = "java", compat: str = "fixed") -> Graph:
    """``Graph.createGeneric2DGridGraph`` (Graph.java:182-215): fixed blocks of holes."""
    g = create_2d_grid_graph(rows, cols, order, compat)
    g.generic = True
    r2, c2, r4, c4, r34, c34 = rows // 2, cols // 2, rows // 4, cols // 4, rows * 3 // 4, cols * 3 // 4
    for rr, cc in [
        (r2 - 1, c2 - 1), (r2 - 1, c2), (r2, c2 - 1), (r2, c2), (r2, c2 + 1), (r2 + 1, c2), (r2 + 1, c2 + 1),
        (r4 - 1, c4 - 1), (r4 - 1, c4), (r4, c4 - 1), (r4, c4),
        (r34, c34), (r34, c34 + 1), (r34 + 1, c34), (r34 + 1, c34 + 1),
        (r4 - 1, c34), (r4 - 1, c34 + 1), (r4, c34), (r4, c34 + 1),
        (r34, c4 - 1), (r34, c4), (r34 + 1, c4 - 1), (r34 + 1, c4),
    ]:
        g.remove_vertex_rc(rr, cc)
    return g


def create_example_generic_2d_grid_graph(order: str = "java") -> Graph:
    """``Graph.createExampleGeneric2DGridGraph`` (Graph.java:217-226): the 6x7
    graph of CDC'12 Fig. 1 (holes (x,y) = (3,1), (4,1), (4,2), (2,3), (3,5))."""
    g = create_2d_grid_graph(6, 7, order)
    g.generic = True
    for rr, cc in [(1, 3), (1, 4), (2, 4), (3, 2), (5, 3)]:
        g.remove_vertex_rc(rr, cc)
    return g


def create_example_generic_2d_grid_graph2(order: str = "java") -> Graph:
    """``Graph.createExampleGeneric2DGridGraph2`` (Graph.java:228-237), unused 5x6 variant."""
    g = create_2d_grid_graph(5, 6, order)
    g.generic = True
    for rr, cc in [(1, 2), (1, 3), (2, 3), (3, 1)]:
        g.remove_vertex_rc(rr, cc)
    return g


def _any_removable(g: Graph, compat: str) -> bool:
    for vid in g.vertex_ids():
        if not g.has_adjacency_set(vid) and compat == "original":
            return True  # drawing it throws (NPE) rather than looping forever
        if g.is_connected_without_vertex(vid, compat):
            return True
    return False


def create_generic_2d_grid_graph_with_holes(
    rows: int,
    cols: int,
    percent_obstacle: float,
    rng: JavaRandom,
    compat: str = "fixed",
    order: str = "java",
) -> Graph:
    """``Graph.createGeneric2DGridGraphWithHoles(rows, cols, pct)`` (Graph.java:381-397).

    Removes ``(int)(rows*cols*pct)`` random vertices, drawing ``y`` then ``x``
    with ``Math.random()`` (``rng.random()``) and skipping draws that are holes
    already or whose removal would disconnect the graph.

    Termination (issue Q12): a connected graph with >= 2 vertices always has
    a removable (non-cut) vertex, so the loop only stalls when *every* vertex
    is to be removed: the last vertex has no neighbour set and the original
    throws ``NullPointerException`` (Graph.java:323; verified on the JVM), while
    ``compat="fixed"`` removes it too (empty graph). A guard that raises
    :class:`OriginalCodeHang` / ``ValueError`` if no vertex is removable is kept
    for safety; it does not change the draw sequence.
    """
    _check_modes(compat, order)
    g = create_2d_grid_graph(rows, cols, order, compat)
    g.generic = True
    to_remove = int(rows * cols * percent_obstacle)
    fails = 0
    check_every = 4 * rows * cols + 64
    while to_remove > 0:
        y = int(rng.random() * rows)
        x = int(rng.random() * cols)
        vid = g.get_id(x, y)
        if vid in g.coords and g.is_connected_without_vertex(vid, compat):
            g.remove_vertex_rc(y, x)
            to_remove -= 1
            fails = 0
            continue
        fails += 1
        if fails >= check_every:
            fails = 0
            if not _any_removable(g, compat):
                msg = "createGeneric2DGridGraphWithHoles: %d more vertices to remove but none is removable" % to_remove
                if compat == "original":
                    raise OriginalCodeHang(msg + " (Graph.java:385 loops forever)")
                raise ValueError(msg)
    return g


def create_generic_2d_grid_graph_with_band_holes(
    rows: int,
    cols: int,
    rng: JavaRandom,
    compat: str = "fixed",
    order: str = "java",
) -> Graph:
    """``Graph.createGeneric2DGridGraphWithHoles(rows, cols)`` (CS Graph.java:407-432),
    the random "band" of holes of the city-word maps.

    60 attempts; each draws ``y = 12 + (int)(5*Math.random())`` then
    ``x = (int)(72*Math.random())`` and removes the vertex if it exists and is
    not a cut vertex. The width 72 is hard-coded (issue Q8): on narrower maps
    ``getId`` aliases ``x >= cols`` into the next row. ``compat="original"``
    keeps that; ``"fixed"`` draws ``x`` from ``[0, cols)`` (identical for
    ``cols == 72``, the CAMBRIDGE/CHAMPAIGN and SIEBEL/TALBOT maps).
    """
    _check_modes(compat, order)
    g = create_2d_grid_graph(rows, cols, order, compat)
    g.generic = True
    width = 72 if compat == "original" else cols
    for _ in range(60):
        y = 12 + int(rng.random() * 5)
        x = int(rng.random() * width)
        vid = g.get_id(x, y)
        if vid in g.coords and g.is_connected_without_vertex(vid, compat):
            g.remove_vertex_rc(y, x)
    return g


# ---------------------------------------------------------------------------
# Start / goal sets
# ---------------------------------------------------------------------------


class StartGoalSets:
    """Start/goal bookkeeping of ``addStartAndEnd`` / ``addRandomStartEnd``.

    Centralized: CS ``FormationControlSystem.java:2811-2849`` -- a start must
    not already be a start, a goal not already a goal; starts and goals *may*
    overlap and ``s == g`` is allowed (issue Q10, P8). Distributed (``variant=
    "distributed"``): DS ``FormationControlSystem.java:118-152`` -- in addition
    a start must not be a goal and vice versa (self-pairs ``s == g`` are still
    accepted).

    Attributes: :attr:`starts`, :attr:`goals` (accepted pairs in call order =
    DS ``startVertexVector``/``goalVertexVector``), :attr:`start_set`,
    :attr:`end_set` (``startLocationSet``/``endLocationSet``: ``HashSet<Vertex>``
    emulated with identity hash 1, so :meth:`start_order`/:meth:`goal_order`
    give their ``toArray()`` order -- the order the centralized code hands to
    the matcher), :attr:`rejected` (number of rejected ``addStartAndEnd`` calls) and
    :attr:`rejected_pairs` (their arguments ``[sx, sy, ex, ey]`` as passed, possibly out of range;
    for :meth:`add_ids` the vertices' coordinates, as the golden recorder's ``instance.rejected``).

    ``compat="original"``: coordinates go through ``getId`` without bounds
    check (aliasing) and invalid pairs are rejected silently. ``"fixed"``: out-of
    -range coordinates are rejected too; with ``strict=True`` every rejection
    raises ``ValueError`` (with the reason) instead of returning ``False``.
    """

    def __init__(self, graph: Graph, variant: str = "central", compat: str = "fixed", strict: bool = False) -> None:
        if variant not in ("central", "distributed"):
            raise ValueError("variant must be 'central' or 'distributed'")
        if compat not in COMPAT_MODES:
            raise ValueError("compat must be one of %s" % (COMPAT_MODES,))
        self.graph = graph
        self.variant = variant
        self.compat = compat
        self.strict = strict
        self.starts: List[int] = []
        self.goals: List[int] = []
        self.start_set: JavaHashSet[int] = JavaHashSet(key_kind="identity")
        self.end_set: JavaHashSet[int] = JavaHashSet(key_kind="identity")
        self.rejected = 0
        self.rejected_pairs: List[List[Optional[int]]] = []

    def __len__(self) -> int:
        return len(self.starts)

    def start_order(self) -> List[int]:
        """``startLocationSet.toArray()`` (reference configuration); ascending ids
        when the graph uses ``order="sorted"``."""
        if self.graph.order == "sorted":
            return sorted(self.starts)
        return self.start_set.to_list()

    def goal_order(self) -> List[int]:
        """``endLocationSet.toArray()`` (reference configuration); ascending ids
        when the graph uses ``order="sorted"``."""
        if self.graph.order == "sorted":
            return sorted(self.goals)
        return self.end_set.to_list()

    def _reject(self, reason: str, raw: Optional[List[Optional[int]]] = None) -> bool:
        self.rejected += 1
        self.rejected_pairs.append(list(raw) if raw is not None else [])
        if self.strict:
            raise ValueError("addStartAndEnd rejected: " + reason)
        return False

    def add(self, sx: int, sy: int, ex: int, ey: int) -> bool:
        """``addStartAndEnd(sx, sy, ex, ey)``; returns whether the pair was accepted."""
        g = self.graph
        raw: List[Optional[int]] = [sx, sy, ex, ey]
        if self.compat == "fixed" and not (g.in_bounds(sx, sy) and g.in_bounds(ex, ey)):
            return self._reject("coordinates out of range: (%d,%d) -> (%d,%d)" % (sx, sy, ex, ey), raw)
        return self.add_ids(g.get_id(sx, sy), g.get_id(ex, ey), _raw=raw)

    def add_ids(self, s: int, t: int, _raw: Optional[List[Optional[int]]] = None) -> bool:
        """``addStartAndEnd`` by vertex ids (no coordinate translation)."""
        g = self.graph
        if _raw is None:
            xs, xt = g.coords.get(s), g.coords.get(t)
            _raw = [*(xs or (None, None)), *(xt or (None, None))]
        if s not in g.coords or t not in g.coords:
            return self._reject("not a vertex: %d -> %d" % (s, t), _raw)
        if s in self.start_set or t in self.end_set:
            return self._reject("start already used or goal already used", _raw)
        if self.variant == "distributed" and (t in self.start_set or s in self.end_set):
            return self._reject("start/goal sets must be disjoint (distributed variant)", _raw)
        self.start_set.add(s)
        self.end_set.add(t)
        self.starts.append(s)
        self.goals.append(t)
        return True

    def add_random(self, rng: JavaRandom, rows: Optional[int] = None, cols: Optional[int] = None) -> int:
        """``addRandomStartEnd(rows, cols)``: retry until a pair is accepted.

        Each attempt draws four ``Math.random()`` values. The original draws
        ``sx, ex`` from ``[0, rows)`` and ``sy, ey`` from ``[0, cols)`` (x/y
        swapped, issue Q7, harmless on square grids); ``compat="fixed"`` draws
        x from ``[0, cols)`` and y from ``[0, rows)``. When no admissible pair is
        left the original retries forever (Q11): ``"original"`` raises
        :class:`OriginalCodeHang`, ``"fixed"`` raises ``ValueError``.
        Returns the number of attempts.
        """
        rows = self.graph.rows if rows is None else rows
        cols = self.graph.cols if cols is None else cols
        xr, yr = (rows, cols) if self.compat == "original" else (cols, rows)
        strict, self.strict = self.strict, False
        try:
            attempts = 0
            fails = 0
            check_every = None
            while True:
                attempts += 1
                sx = int(rng.random() * xr)
                sy = int(rng.random() * yr)
                ex = int(rng.random() * xr)
                ey = int(rng.random() * yr)
                if self.add(sx, sy, ex, ey):
                    return attempts
                fails += 1
                if check_every is None:
                    check_every = 4 * max(1, xr * yr) + 64
                if fails >= check_every:
                    fails = 0
                    if not self._feasible(xr, yr):
                        msg = "addRandomStartEnd: no admissible start/goal pair left (%d placed)" % len(self.starts)
                        if self.compat == "original":
                            line = 118 if self.variant == "distributed" else 2811  # DS / CS addRandomStartEnd
                            raise OriginalCodeHang(msg + " (FormationControlSystem.java:%d loops forever)" % line)
                        raise ValueError(msg)
        finally:
            self.strict = strict

    def _drawable(self, xr: int, yr: int) -> Set[int]:
        """The vertices ``addRandomStartEnd`` can draw (``get_id(x, y)`` for ``x < xr``, ``y < yr``)."""
        g = self.graph
        drawable = set()
        for x in range(xr):
            for y in range(yr):
                if self.compat == "fixed" and not g.in_bounds(x, y):
                    continue
                vid = g.get_id(x, y)
                if vid in g.coords:
                    drawable.add(vid)
        return drawable

    def _feasible(self, xr: int, yr: int) -> bool:
        return self._capacity(self._drawable(xr, yr)) > 0

    def _capacity(self, drawable: Set[int]) -> int:
        """An upper bound on the number of pairs that can still be drawn from ``drawable`` (0 iff
        no admissible pair is left): every further pair needs a start outside the start set and
        a goal outside the goal set, and in the distributed variant both outside start and goal
        sets (a self-pair uses one such vertex)."""
        if self.variant == "distributed":
            return sum(1 for v in drawable if v not in self.start_set and v not in self.end_set)
        return min(sum(1 for v in drawable if v not in self.start_set),
                   sum(1 for v in drawable if v not in self.end_set))


def random_grid_instance(
    rows: int,
    cols: int,
    n: int,
    holes: bool = False,
    seed: Optional[int] = None,
    rng: Optional[JavaRandom] = None,
    variant: str = "central",
    compat: str = "fixed",
    order: str = "java",
    hole_fraction: float = 0.2,
) -> Tuple[Graph, StartGoalSets]:
    """The random set-up of the GUI "Launch simulation" buttons.

    Centralized ``createGridSystem2`` (CS FormationControlSystem.java:613-627)
    and distributed ``createGridSystem`` (DS FormationControlSystem.java:67-79):
    a grid, optionally with ``(int)(rows*cols*0.2)`` random holes, then ``n``
    calls of ``addRandomStartEnd``, all drawn from ``Math.random()``. Pass
    ``seed`` to emulate the golden recorder's re-seeding of ``Math.random()``
    (or an explicit ``rng``).
    """
    _check_modes(compat, order)
    if rng is None:
        if seed is None:
            raise ValueError("give seed or rng")
        rng = math_random_generator(seed)
    if holes:
        g = create_generic_2d_grid_graph_with_holes(rows, cols, hole_fraction, rng, compat, order)
    else:
        g = create_2d_grid_graph(rows, cols, order, compat)
    sets = StartGoalSets(g, variant, compat)
    # More pairs requested than can ever fit: the original's retry loop (Q11) is certain to hang,
    # so report it before drawing instead of after spinning through the draws (the pairs placed
    # by a feasible run, and the draw sequence, are unchanged).
    drawable = sets._drawable(*((rows, cols) if compat == "original" else (cols, rows)))
    free_s = free_t = len(drawable)  # drawable vertices not yet a start / not yet a goal
    fresh = len(drawable)  # distributed: drawable vertices that are neither
    for i in range(n):
        cap = fresh if variant == "distributed" else min(free_s, free_t)  # = sets._capacity(drawable)
        if n - i > cap:
            msg = "addRandomStartEnd: %d start/goal pairs requested but at most %d fit (%d placed)" % (n, i + cap, i)
            if compat == "original":
                line = 118 if variant == "distributed" else 2811  # DS / CS addRandomStartEnd
                raise OriginalCodeHang(msg + " (FormationControlSystem.java:%d loops forever)" % line)
            raise ValueError(msg)
        sets.add_random(rng, rows, cols)
        s, t = sets.starts[-1], sets.goals[-1]  # both drawn, so both in ``drawable``
        free_s -= 1
        free_t -= 1
        fresh -= 1 if s == t else 2  # distributed: s and t were both unused
    return g, sets
