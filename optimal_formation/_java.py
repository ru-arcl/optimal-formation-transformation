"""Emulation of the Java library behaviour the original code depends on.

The original Java code takes every tie-break from the iteration order of
``java.util.HashSet`` / ``java.util.HashMap`` (BFS parents, matcher input
order, standalone-goal order, scheduling priority) and draws its random
instances from ``Math.random()``. This module reproduces both bit-exactly for
the reference configuration (docs/DESIGN.md sec. 6: JDK 17,
``-XX:+UnlockExperimentalVMOptions -XX:hashCode=2``):

* :class:`JavaHashMap` / :class:`JavaHashSet` -- a faithful port of JDK 17
  ``java.util.HashMap`` (``putVal``, ``resize`` with order-preserving lo/hi
  split, ``treeifyBin`` with ``MIN_TREEIFY_CAPACITY``, ``TreeNode.putTreeVal`` /
  ``treeify`` / ``untreeify`` / ``split`` / ``removeTreeNode``, the red-black
  ``balanceInsertion`` / ``balanceDeletion`` and ``moveRootToFront``). Iteration
  order is the table order, following ``next`` links inside a bin, exactly as
  ``HashMap.HashIterator``. Line references below are to
  ``java.base/java/util/HashMap.java`` of JDK 17.0.20.1 (``lib/src.zip``).
* :class:`JavaRandom` -- ``java.util.Random`` (48-bit LCG) and
  :func:`math_random_generator`, which reproduces ``Math.random()`` after the
  golden recorder re-seeds the hidden generator
  (``java.lang.Math$RandomNumberGeneratorHolder.randomNumberGenerator.setSeed(seed)``).
* :class:`OriginalCodeError` and subclasses -- Java exceptions of the original
  code, raised by ``compat="original"`` code paths (docs/DESIGN.md sec. 3).

Key kinds
---------
``key_kind="int"`` (``java.lang.Integer``; hash = value, ``Comparable``),
``"long"`` (``java.lang.Long``; hash = ``(int)(v ^ (v >>> 32))``, ``Comparable``)
and ``"identity"`` (any class that does not override ``equals``/``hashCode``,
e.g. ``Vertex``/``Path``; *not* ``Comparable``). Identity keys are compared with
Python ``==``/``hash`` and must therefore be unique tokens (vertex ids are fine).
Their Java ``hashCode()`` and ``System.identityHashCode`` are both the
constant ``1`` of ``-XX:hashCode=2``; another ``hashCode()`` can be modelled with
the ``hash_code`` callable (for instance a coordinate-based ``Point.hashCode``,
``hash_code=lambda v: 65536*x(v)+y(v)``; the shipped stubs have no such mode, their
``Point`` keeps identity ``hashCode``). ``System.identityHashCode`` stays
1, so ``tieBreakOrder`` always answers -1 (only that configuration can be
recorded deterministically, so no other is offered).

``java.util.TreeMap`` (used for ``lengthPathMap`` in
``FormationControlSystem.java:3291`` and ``goalVertexMap`` in the distributed
``FormationControlSystem.java:35``) iterates in ascending key order; ports use
a plain ``dict`` + ``sorted`` for it, no emulation is needed.
"""
from __future__ import annotations

import struct
from typing import Any, Callable, Dict, Generic, Iterable, Iterator, List, Optional, Tuple, TypeVar

__all__ = [
    "JavaHashMap",
    "JavaHashSet",
    "JavaRandom",
    "math_random_generator",
    "java_int",
    "java_long",
    "OriginalCodeError",
    "JavaNullPointerException",
    "JavaArrayIndexOutOfBoundsException",
    "JavaIllegalArgumentException",
    "OriginalCodeHang",
]

K = TypeVar("K")
V = TypeVar("V")

# ---------------------------------------------------------------------------
# Exceptions of the original code (compat="original")
# ---------------------------------------------------------------------------


class OriginalCodeError(RuntimeError):
    """An exception the original Java code throws at this point.

    ``java_name`` is the Java exception class; ``compat="original"`` code paths
    raise the matching subclass where the Java code would throw.
    """

    java_name = "java.lang.RuntimeException"


class JavaNullPointerException(OriginalCodeError):
    java_name = "java.lang.NullPointerException"


class JavaArrayIndexOutOfBoundsException(OriginalCodeError):
    java_name = "java.lang.ArrayIndexOutOfBoundsException"


class JavaIllegalArgumentException(OriginalCodeError):
    java_name = "java.lang.IllegalArgumentException"


class OriginalCodeHang(OriginalCodeError):
    """The original code would loop forever here (e.g. ``addRandomStartEnd``
    when no admissible pair is left, ``FormationControlSystem.java:2811``).

    Raised instead of hanging, once the emulation has *proven* that no draw can
    ever succeed.
    """

    java_name = "<infinite loop>"


# ---------------------------------------------------------------------------
# Java integer arithmetic helpers
# ---------------------------------------------------------------------------

_MASK32 = 0xFFFFFFFF
_MASK64 = 0xFFFFFFFFFFFFFFFF


def java_int(x: int) -> int:
    """Wrap a Python int to a Java ``int`` (two's complement, 32 bits)."""
    x &= _MASK32
    return x - (1 << 32) if x & 0x80000000 else x


def java_long(x: int) -> int:
    """Wrap a Python int to a Java ``long`` (two's complement, 64 bits)."""
    x &= _MASK64
    return x - (1 << 64) if x & 0x8000000000000000 else x


def _f32(x: float) -> float:
    """Round a double to the nearest float (Java ``(float)`` cast)."""
    return struct.unpack("f", struct.pack("f", x))[0]


# ---------------------------------------------------------------------------
# java.util.HashMap
# ---------------------------------------------------------------------------

_DEFAULT_INITIAL_CAPACITY = 16
_MAXIMUM_CAPACITY = 1 << 30
_DEFAULT_LOAD_FACTOR = 0.75
_TREEIFY_THRESHOLD = 8
_UNTREEIFY_THRESHOLD = 6
_MIN_TREEIFY_CAPACITY = 64
_INT_MAX = 0x7FFFFFFF


def _table_size_for(cap: int) -> int:
    """``HashMap.tableSizeFor`` (HashMap.java:377-380)."""
    c = cap - 1
    if c <= 0:  # numberOfLeadingZeros(c<=0) gives n = -1 -> 1 (cap 0 and 1)
        return 1
    n = (1 << c.bit_length()) - 1
    return _MAXIMUM_CAPACITY if n >= _MAXIMUM_CAPACITY else n + 1


class _Node:
    """``HashMap.Node`` and ``HashMap.TreeNode`` in one class.

    ``tree`` plays the role of ``instanceof TreeNode``. The JDK replaces node
    objects when it (un)treeifies a bin; doing it in place is equivalent
    because nothing observes node identity, and it keeps the key->node index
    of :class:`JavaHashMap` valid.
    """

    __slots__ = ("hash", "key", "value", "next", "tree", "parent", "left", "right", "prev", "red")

    def __init__(self, h: int, key: Any, value: Any, nxt: Optional["_Node"]) -> None:
        self.hash = h
        self.key = key
        self.value = value
        self.next = nxt
        self.tree = False
        self.parent: Optional[_Node] = None
        self.left: Optional[_Node] = None
        self.right: Optional[_Node] = None
        self.prev: Optional[_Node] = None
        self.red = False


class JavaHashMap(Generic[K, V]):
    """Exact port of JDK 17 ``java.util.HashMap`` iteration-order behaviour.

    Supported: ``put`` (value replacement keeps the position), ``get``,
    ``remove``, ``clear`` (keeps the table capacity, HashMap.java:856-863),
    ``in``, ``len`` and iteration (``keys``/``values``/``items``, i.e.
    ``keySet().toArray()`` order). Load factor is fixed at 0.75 (the only one
    the original code uses).

    Parameters
    ----------
    key_kind:
        ``"int"``, ``"long"`` or ``"identity"`` (see module docstring).
    initial_capacity:
        As ``new HashMap<>(initialCapacity)``; ``None`` for ``new HashMap<>()``.
    hash_code:
        Only for ``key_kind="identity"``: the Java ``hashCode()`` of a key
        (default: constant 1, the reference configuration ``-XX:hashCode=2``).
        Every identity key has the same class name and ``System.identityHashCode``
        1, so ``tieBreakOrder`` is always -1.
    """

    __slots__ = ("_kind", "_table", "_size", "_threshold", "_index", "_hash_code", "_cache")

    def __init__(
        self,
        key_kind: str = "int",
        initial_capacity: Optional[int] = None,
        *,
        hash_code: Optional[Callable[[Any], int]] = None,
    ) -> None:
        if key_kind not in ("int", "long", "identity"):
            raise ValueError("key_kind must be 'int', 'long' or 'identity'")
        if key_kind != "identity" and hash_code:
            raise ValueError("hash_code applies to identity keys only")
        self._kind = key_kind
        self._table: Optional[List[Optional[_Node]]] = None
        self._size = 0
        self._threshold = 0
        if initial_capacity is not None:
            if initial_capacity < 0:
                raise ValueError("Illegal initial capacity: %d" % initial_capacity)
            # HashMap(int, float): HashMap.java:441-452
            self._threshold = _table_size_for(min(initial_capacity, _MAXIMUM_CAPACITY))
        self._index: Dict[Any, _Node] = {}
        self._hash_code = hash_code
        self._cache: Optional[List[_Node]] = None

    # -- key semantics -------------------------------------------------------
    def _java_hash_code(self, key: Any) -> int:
        kind = self._kind
        if kind == "int":
            if not isinstance(key, int) or not -0x80000000 <= key <= _INT_MAX:
                raise TypeError("Integer key out of range: %r" % (key,))
            return key
        if kind == "long":
            if not isinstance(key, int) or not -(1 << 63) <= key < (1 << 63):
                raise TypeError("Long key out of range: %r" % (key,))
            u = key & _MASK64
            return java_int(u ^ (u >> 32))  # Long.hashCode
        return 1 if self._hash_code is None else java_int(self._hash_code(key))

    def _spread(self, key: Any) -> int:
        """``HashMap.hash`` (HashMap.java:336-339): ``h ^ (h >>> 16)``."""
        u = self._java_hash_code(key) & _MASK32
        return java_int(u ^ (u >> 16))

    @staticmethod
    def _tie_break_order(a: Any, b: Any) -> int:
        """``TreeNode.tieBreakOrder`` (HashMap.java:2048-2056): equal class names, and
        ``identityHashCode(a) == identityHashCode(b) == 1`` under ``-XX:hashCode=2``, give -1."""
        return -1

    def _compare_same_hash(self, k: Any, pk: Any) -> int:
        """Direction for equal hashes: ``compareComparables`` (Integer/Long
        ``compareTo``) and, when that is 0 or the key is not ``Comparable``,
        ``tieBreakOrder`` (HashMap.java:2083-2087, 2137-2148)."""
        if self._kind != "identity":
            d = (k > pk) - (k < pk)
            if d != 0:
                return d
        return self._tie_break_order(k, pk)

    # -- public API ------------------------------------------------------------
    def __len__(self) -> int:
        return self._size

    def __contains__(self, key: Any) -> bool:
        return key in self._index

    def get(self, key: Any, default: Any = None) -> Any:
        node = self._index.get(key)
        return default if node is None else node.value

    def __getitem__(self, key: Any) -> Any:
        return self._index[key].value

    def __setitem__(self, key: Any, value: Any) -> None:
        self.put(key, value)

    @property
    def capacity(self) -> int:
        """Current table length (0 before the first insertion)."""
        return 0 if self._table is None else len(self._table)

    def put(self, key: Any, value: Any = None) -> Any:
        """``HashMap.put`` / ``putVal`` (HashMap.java:623-661). Returns the old
        value (``None`` if the key was absent)."""
        node = self._index.get(key)
        if node is not None:  # existing mapping: value replaced, position kept
            old = node.value
            node.value = value
            return old
        h = self._spread(key)
        tab = self._table
        if tab is None or len(tab) == 0:
            tab = self._resize()
        n = len(tab)
        i = (n - 1) & h
        p = tab[i]
        if p is None:
            new = _Node(h, key, value, None)
            tab[i] = new
        elif p.tree:
            new = self._put_tree_val(tab, p, h, key, value)
        else:
            bin_count = 0
            while p.next is not None:
                p = p.next
                bin_count += 1
            new = _Node(h, key, value, None)
            p.next = new
            if bin_count >= _TREEIFY_THRESHOLD - 1:  # -1 for 1st
                self._treeify_bin(tab, h)
        self._index[key] = new
        self._cache = None
        self._size += 1
        if self._size > self._threshold:
            self._resize()
        return None

    def remove(self, key: Any) -> Any:
        """``HashMap.remove`` / ``removeNode`` (HashMap.java:796-848). Returns
        the removed value, or ``None`` when absent."""
        node = self._index.pop(key, None)
        if node is None:
            return None
        tab = self._table
        assert tab is not None
        index = (len(tab) - 1) & node.hash
        p = tab[index]
        if node.tree:
            self._remove_tree_node(node, tab, True)
        elif node is p:
            tab[index] = node.next
        else:
            assert p is not None
            while p.next is not node:
                p = p.next
                assert p is not None
            p.next = node.next
        self._size -= 1
        self._cache = None
        return node.value

    def pop(self, key: Any, default: Any = None) -> Any:
        if key not in self._index:
            return default
        return self.remove(key)

    def clear(self) -> None:
        """``HashMap.clear`` (HashMap.java:856-863): empties the bins, keeps the
        table (so the capacity, and future iteration order, persist)."""
        tab = self._table
        if tab is not None and self._size > 0:
            self._size = 0
            for i in range(len(tab)):
                tab[i] = None
        self._index.clear()
        self._cache = None

    def _nodes(self) -> List[_Node]:
        """Nodes in ``HashIterator`` order (bins in table order, ``next`` links)."""
        cache = self._cache
        if cache is None:
            cache = []
            tab = self._table
            if tab is not None and self._size > 0:
                append = cache.append
                for e in tab:
                    while e is not None:
                        append(e)
                        e = e.next
            self._cache = cache
        return cache

    def keys(self) -> List[Any]:
        """``keySet().toArray()``."""
        return [e.key for e in self._nodes()]

    def values(self) -> List[Any]:
        """``values().toArray()``."""
        return [e.value for e in self._nodes()]

    def items(self) -> List[Tuple[Any, Any]]:
        """``entrySet()`` in iteration order."""
        return [(e.key, e.value) for e in self._nodes()]

    def __iter__(self) -> Iterator[Any]:
        return iter(self.keys())

    def __repr__(self) -> str:
        return "JavaHashMap(%r)" % (self.items(),)

    def clone_exact(self) -> "JavaHashMap[K, V]":
        """Structural copy (same table length, bins, tree shape and colours), so
        the copy evolves exactly like the original under further operations.
        (Java's ``clone()`` re-inserts instead; this is a Python-side utility.)"""
        c: JavaHashMap[K, V] = JavaHashMap.__new__(JavaHashMap)
        c._kind = self._kind
        c._size = self._size
        c._threshold = self._threshold
        c._hash_code = self._hash_code
        c._cache = None
        c._index = {}
        if self._table is None:
            c._table = None
            return c
        mapping: Dict[int, _Node] = {}
        for e in self._nodes() if self._size else []:
            n = _Node(e.hash, e.key, e.value, None)
            n.tree, n.red = e.tree, e.red
            mapping[id(e)] = n
            c._index[e.key] = n

        def m(x: Optional[_Node]) -> Optional[_Node]:
            return None if x is None else mapping[id(x)]

        for e in self._nodes() if self._size else []:
            n = mapping[id(e)]
            n.next, n.parent, n.left, n.right, n.prev = m(e.next), m(e.parent), m(e.left), m(e.right), m(e.prev)
        c._table = [m(e) for e in self._table]
        return c

    # -- table maintenance ---------------------------------------------------
    def _resize(self) -> List[Optional[_Node]]:
        """``HashMap.resize`` (HashMap.java:675-746)."""
        old_tab = self._table
        old_cap = 0 if old_tab is None else len(old_tab)
        old_thr = self._threshold
        new_thr = 0
        if old_cap > 0:
            if old_cap >= _MAXIMUM_CAPACITY:
                self._threshold = _INT_MAX
                return old_tab  # type: ignore[return-value]
            new_cap = old_cap << 1
            if new_cap < _MAXIMUM_CAPACITY and old_cap >= _DEFAULT_INITIAL_CAPACITY:
                new_thr = java_int(old_thr << 1)
        elif old_thr > 0:
            new_cap = old_thr
        else:
            new_cap = _DEFAULT_INITIAL_CAPACITY
            new_thr = int(_DEFAULT_LOAD_FACTOR * _DEFAULT_INITIAL_CAPACITY)
        if new_thr == 0:
            ft = _f32(_f32(float(new_cap)) * _DEFAULT_LOAD_FACTOR)
            new_thr = int(ft) if (new_cap < _MAXIMUM_CAPACITY and ft < float(_MAXIMUM_CAPACITY)) else _INT_MAX
        self._threshold = new_thr
        new_tab: List[Optional[_Node]] = [None] * new_cap
        self._table = new_tab
        if old_tab is not None:
            for j in range(old_cap):
                e = old_tab[j]
                if e is None:
                    continue
                old_tab[j] = None
                if e.next is None:
                    new_tab[e.hash & (new_cap - 1)] = e
                elif e.tree:
                    self._split(e, new_tab, j, old_cap)
                else:  # preserve order
                    lo_head = lo_tail = hi_head = hi_tail = None
                    while e is not None:
                        nxt = e.next
                        if (e.hash & old_cap) == 0:
                            if lo_tail is None:
                                lo_head = e
                            else:
                                lo_tail.next = e
                            lo_tail = e
                        else:
                            if hi_tail is None:
                                hi_head = e
                            else:
                                hi_tail.next = e
                            hi_tail = e
                        e = nxt
                    if lo_tail is not None:
                        lo_tail.next = None
                        new_tab[j] = lo_head
                    if hi_tail is not None:
                        hi_tail.next = None
                        new_tab[j + old_cap] = hi_head
        return new_tab

    def _treeify_bin(self, tab: List[Optional[_Node]], h: int) -> None:
        """``HashMap.treeifyBin`` (HashMap.java:753-771): resize instead while
        the table is shorter than ``MIN_TREEIFY_CAPACITY``."""
        n = len(tab)
        if n < _MIN_TREEIFY_CAPACITY:
            self._resize()
            return
        index = (n - 1) & h
        e = tab[index]
        if e is None:
            return
        hd = e
        tl: Optional[_Node] = None
        while e is not None:  # replacementTreeNode, done in place
            e.tree = True
            e.prev = tl
            e.parent = e.left = e.right = None
            e.red = False
            tl = e
            e = e.next
        self._treeify(hd, tab)

    # -- TreeNode ---------------------------------------------------------------
    @staticmethod
    def _root(x: _Node) -> _Node:
        while x.parent is not None:
            x = x.parent
        return x

    @staticmethod
    def _move_root_to_front(tab: List[Optional[_Node]], root: Optional[_Node]) -> None:
        """``TreeNode.moveRootToFront`` (HashMap.java:1983-2003)."""
        if root is None or not tab:
            return
        index = (len(tab) - 1) & root.hash
        first = tab[index]
        if root is not first:
            tab[index] = root
            rp = root.prev
            rn = root.next
            if rn is not None:
                rn.prev = rp
            if rp is not None:
                rp.next = rn
            if first is not None:
                first.prev = root
            root.next = first
            root.prev = None

    def _treeify(self, head: _Node, tab: List[Optional[_Node]]) -> None:
        """``TreeNode.treeify`` (HashMap.java:2061-2097)."""
        root: Optional[_Node] = None
        x: Optional[_Node] = head
        while x is not None:
            nxt = x.next
            x.left = x.right = None
            if root is None:
                x.parent = None
                x.red = False
                root = x
            else:
                k, h = x.key, x.hash
                p = root
                while True:
                    ph = p.hash
                    if ph > h:
                        d = -1
                    elif ph < h:
                        d = 1
                    else:
                        d = self._compare_same_hash(k, p.key)
                    xp = p
                    p = p.left if d <= 0 else p.right
                    if p is None:
                        x.parent = xp
                        if d <= 0:
                            xp.left = x
                        else:
                            xp.right = x
                        root = _balance_insertion(root, x)
                        break
            x = nxt
        self._move_root_to_front(tab, root)

    @staticmethod
    def _untreeify(first: _Node) -> _Node:
        """``TreeNode.untreeify`` (HashMap.java:2103-2114), in place."""
        q: Optional[_Node] = first
        while q is not None:
            q.tree = False
            q.parent = q.left = q.right = q.prev = None
            q.red = False
            q = q.next
        return first

    def _put_tree_val(self, tab: List[Optional[_Node]], first: _Node, h: int, k: Any, v: Any) -> _Node:
        """``TreeNode.putTreeVal`` (HashMap.java:2119-2163) for an absent key.

        The JDK first searches both subtrees when hash and comparison tie
        (``searched``); the key is known to be absent here, so the search
        cannot succeed and is skipped.
        """
        root = self._root(first)
        p = root
        while True:
            ph = p.hash
            if ph > h:
                d = -1
            elif ph < h:
                d = 1
            else:
                d = self._compare_same_hash(k, p.key)
            xp = p
            p = p.left if d <= 0 else p.right
            if p is None:
                xpn = xp.next
                x = _Node(h, k, v, xpn)
                x.tree = True
                if d <= 0:
                    xp.left = x
                else:
                    xp.right = x
                xp.next = x
                x.parent = x.prev = xp
                if xpn is not None:
                    xpn.prev = x
                self._move_root_to_front(tab, _balance_insertion(root, x))
                return x

    def _remove_tree_node(self, node: _Node, tab: List[Optional[_Node]], movable: bool) -> None:
        """``TreeNode.removeTreeNode`` (HashMap.java:2175-2273)."""
        n = len(tab)
        if n == 0:
            return
        index = (n - 1) & node.hash
        first = tab[index]
        root = first
        succ, pred = node.next, node.prev
        if pred is None:
            tab[index] = first = succ
        else:
            pred.next = succ
        if succ is not None:
            succ.prev = pred
        if first is None:
            return
        assert root is not None
        if root.parent is not None:
            root = self._root(root)
        if root is None or (movable and (root.right is None or root.left is None or root.left.left is None)):
            tab[index] = self._untreeify(first)  # too small
            return
        p, pl, pr = node, node.left, node.right
        if pl is not None and pr is not None:
            s = pr
            while s.left is not None:  # find successor
                s = s.left
            c = s.red
            s.red = p.red
            p.red = c  # swap colors
            sr = s.right
            pp = p.parent
            if s is pr:  # p was s's direct parent
                p.parent = s
                s.right = p
            else:
                sp = s.parent
                p.parent = sp
                if sp is not None:
                    if s is sp.left:
                        sp.left = p
                    else:
                        sp.right = p
                s.right = pr
                if pr is not None:
                    pr.parent = s
            p.left = None
            p.right = sr
            if sr is not None:
                sr.parent = p
            s.left = pl
            if pl is not None:
                pl.parent = s
            s.parent = pp
            if pp is None:
                root = s
            elif p is pp.left:
                pp.left = s
            else:
                pp.right = s
            replacement = sr if sr is not None else p
        elif pl is not None:
            replacement = pl
        elif pr is not None:
            replacement = pr
        else:
            replacement = p
        if replacement is not p:
            pp = replacement.parent = p.parent
            if pp is None:
                root = replacement
                root.red = False
            elif p is pp.left:
                pp.left = replacement
            else:
                pp.right = replacement
            p.left = p.right = p.parent = None

        r = root if p.red else _balance_deletion(root, replacement)

        if replacement is p:  # detach
            pp = p.parent
            p.parent = None
            if pp is not None:
                if p is pp.left:
                    pp.left = None
                elif p is pp.right:
                    pp.right = None
        if movable:
            self._move_root_to_front(tab, r)

    def _split(self, b: _Node, tab: List[Optional[_Node]], index: int, bit: int) -> None:
        """``TreeNode.split`` (HashMap.java:2286-2332): relink into lo/hi lists
        preserving order; untreeify a half with <= 6 nodes, re-treeify a half
        only when the other half is non-empty."""
        lo_head = lo_tail = hi_head = hi_tail = None
        lc = hc = 0
        e: Optional[_Node] = b
        while e is not None:
            nxt = e.next
            e.next = None
            if (e.hash & bit) == 0:
                e.prev = lo_tail
                if lo_tail is None:
                    lo_head = e
                else:
                    lo_tail.next = e
                lo_tail = e
                lc += 1
            else:
                e.prev = hi_tail
                if hi_tail is None:
                    hi_head = e
                else:
                    hi_tail.next = e
                hi_tail = e
                hc += 1
            e = nxt
        if lo_head is not None:
            if lc <= _UNTREEIFY_THRESHOLD:
                tab[index] = self._untreeify(lo_head)
            else:
                tab[index] = lo_head
                if hi_head is not None:  # (else is already treeified)
                    self._treeify(lo_head, tab)
        if hi_head is not None:
            if hc <= _UNTREEIFY_THRESHOLD:
                tab[index + bit] = self._untreeify(hi_head)
            else:
                tab[index + bit] = hi_head
                if lo_head is not None:
                    self._treeify(hi_head, tab)


# -- red-black tree helpers (HashMap.java:2337-2516, "adapted from CLR") -----

def _rotate_left(root: _Node, p: Optional[_Node]) -> _Node:
    if p is not None:
        r = p.right
        if r is not None:
            rl = p.right = r.left
            if rl is not None:
                rl.parent = p
            pp = r.parent = p.parent
            if pp is None:
                root = r
                r.red = False
            elif pp.left is p:
                pp.left = r
            else:
                pp.right = r
            r.left = p
            p.parent = r
    return root


def _rotate_right(root: _Node, p: Optional[_Node]) -> _Node:
    if p is not None:
        lft = p.left
        if lft is not None:
            lr = p.left = lft.right
            if lr is not None:
                lr.parent = p
            pp = lft.parent = p.parent
            if pp is None:
                root = lft
                lft.red = False
            elif pp.right is p:
                pp.right = lft
            else:
                pp.left = lft
            lft.right = p
            p.parent = lft
    return root


def _balance_insertion(root: _Node, x: _Node) -> _Node:
    x.red = True
    while True:
        xp = x.parent
        if xp is None:
            x.red = False
            return x
        xpp = xp.parent
        if not xp.red or xpp is None:
            return root
        xppl = xpp.left
        if xp is xppl:
            xppr = xpp.right
            if xppr is not None and xppr.red:
                xppr.red = False
                xp.red = False
                xpp.red = True
                x = xpp
            else:
                if x is xp.right:
                    x = xp
                    root = _rotate_left(root, x)
                    xp = x.parent
                    xpp = None if xp is None else xp.parent
                if xp is not None:
                    xp.red = False
                    if xpp is not None:
                        xpp.red = True
                        root = _rotate_right(root, xpp)
        else:
            if xppl is not None and xppl.red:
                xppl.red = False
                xp.red = False
                xpp.red = True
                x = xpp
            else:
                if x is xp.left:
                    x = xp
                    root = _rotate_right(root, x)
                    xp = x.parent
                    xpp = None if xp is None else xp.parent
                if xp is not None:
                    xp.red = False
                    if xpp is not None:
                        xpp.red = True
                        root = _rotate_left(root, xpp)


def _balance_deletion(root: _Node, x: Optional[_Node]) -> _Node:
    while True:
        if x is None or x is root:
            return root
        xp = x.parent
        if xp is None:
            x.red = False
            return x
        if x.red:
            x.red = False
            return root
        xpl = xp.left
        if xpl is x:
            xpr = xp.right
            if xpr is not None and xpr.red:
                xpr.red = False
                xp.red = True
                root = _rotate_left(root, xp)
                xp = x.parent
                xpr = None if xp is None else xp.right
            if xpr is None:
                x = xp
            else:
                sl, sr = xpr.left, xpr.right
                if (sr is None or not sr.red) and (sl is None or not sl.red):
                    xpr.red = True
                    x = xp
                else:
                    if sr is None or not sr.red:
                        if sl is not None:
                            sl.red = False
                        xpr.red = True
                        root = _rotate_right(root, xpr)
                        xp = x.parent
                        xpr = None if xp is None else xp.right
                    if xpr is not None:
                        xpr.red = False if xp is None else xp.red
                        sr = xpr.right
                        if sr is not None:
                            sr.red = False
                    if xp is not None:
                        xp.red = False
                        root = _rotate_left(root, xp)
                    x = root
        else:  # symmetric
            if xpl is not None and xpl.red:
                xpl.red = False
                xp.red = True
                root = _rotate_right(root, xp)
                xp = x.parent
                xpl = None if xp is None else xp.left
            if xpl is None:
                x = xp
            else:
                sl, sr = xpl.left, xpl.right
                if (sl is None or not sl.red) and (sr is None or not sr.red):
                    xpl.red = True
                    x = xp
                else:
                    if sl is None or not sl.red:
                        if sr is not None:
                            sr.red = False
                        xpl.red = True
                        root = _rotate_left(root, xpl)
                        xp = x.parent
                        xpl = None if xp is None else xp.left
                    if xpl is not None:
                        xpl.red = False if xp is None else xp.red
                        sl = xpl.left
                        if sl is not None:
                            sl.red = False
                    if xp is not None:
                        xp.red = False
                        root = _rotate_right(root, xp)
                    x = root


# ---------------------------------------------------------------------------
# java.util.HashSet
# ---------------------------------------------------------------------------

_PRESENT = object()


class JavaHashSet(Generic[K]):
    """``java.util.HashSet`` = a :class:`JavaHashMap` with a dummy value.

    ``add``/``remove`` return booleans like Java; iteration (and
    :meth:`to_list`, i.e. ``toArray()``) follows the emulated HashMap order.
    ``clear`` keeps the capacity, which matters for sets that are cleared and
    refilled (e.g. ``forwardMovableSet``, distributed ``FormationControlSystem.java:204,208``).
    """

    __slots__ = ("_map",)

    def __init__(
        self,
        items: Optional[Iterable[K]] = None,
        key_kind: str = "int",
        initial_capacity: Optional[int] = None,
        **identity_options: Any,  # hash_code (identity keys)
    ) -> None:
        """``new HashSet<>()``, ``new HashSet<>(initialCapacity)``; with
        ``items``: ``new HashSet<>(Collection c)`` (HashSet.java:119-122),
        which pre-sizes to ``max((int)(c.size()/.75f) + 1, 16)``."""
        if items is not None:
            seq = list(items)
            if initial_capacity is not None:
                raise ValueError("give either items or initial_capacity")
            initial_capacity = max(int(_f32(_f32(float(len(seq))) / _f32(0.75))) + 1, 16)
        self._map: JavaHashMap[K, Any] = JavaHashMap(key_kind, initial_capacity, **identity_options)
        if items is not None:
            for x in seq:
                self.add(x)

    def add(self, x: K) -> bool:
        return self._map.put(x, _PRESENT) is None

    def remove(self, x: K) -> bool:
        """Java ``remove`` (returns whether ``x`` was present; never raises)."""
        return self._map.remove(x) is _PRESENT

    discard = remove

    def clear(self) -> None:
        self._map.clear()

    def __contains__(self, x: Any) -> bool:
        return x in self._map

    contains = __contains__

    def __len__(self) -> int:
        return len(self._map)

    def size(self) -> int:
        return len(self._map)

    def to_list(self) -> List[K]:
        """``toArray()``: elements in iteration order."""
        return self._map.keys()

    def __iter__(self) -> Iterator[K]:
        return iter(self._map.keys())

    @property
    def capacity(self) -> int:
        return self._map.capacity

    def clone_exact(self) -> "JavaHashSet[K]":
        """Structural copy (see :meth:`JavaHashMap.clone_exact`)."""
        c: JavaHashSet[K] = JavaHashSet.__new__(JavaHashSet)
        c._map = self._map.clone_exact()
        return c

    def __repr__(self) -> str:
        return "JavaHashSet(%r)" % (self.to_list(),)


# ---------------------------------------------------------------------------
# java.util.Random and Math.random()
# ---------------------------------------------------------------------------

_MULTIPLIER = 0x5DEECE66D
_ADDEND = 0xB
_MASK48 = (1 << 48) - 1
_DOUBLE_UNIT = 1.0 / (1 << 53)


class JavaRandom:
    """``java.util.Random`` (Random.java, JDK 17): 48-bit LCG.

    ``JavaRandom(seed)`` equals ``new Random(seed)`` and also the state of
    ``Math.random()``'s hidden generator after ``setSeed(seed)``.
    """

    __slots__ = ("_seed",)

    def __init__(self, seed: int) -> None:
        self._seed = 0
        self.set_seed(seed)

    def set_seed(self, seed: int) -> None:
        """``setSeed`` / constructor: ``initialScramble(seed)``."""
        self._seed = (seed ^ _MULTIPLIER) & _MASK48

    def next(self, bits: int) -> int:
        """``protected int next(int bits)`` (Random.java:203-211)."""
        self._seed = (self._seed * _MULTIPLIER + _ADDEND) & _MASK48
        return java_int(self._seed >> (48 - bits))

    def next_int(self, bound: Optional[int] = None) -> int:
        """``nextInt()`` or ``nextInt(bound)`` (Random.java:259-334)."""
        if bound is None:
            return self.next(32)
        if bound <= 0:
            raise JavaIllegalArgumentException("bound must be positive")
        r = self.next(31)
        m = bound - 1
        if (bound & m) == 0:  # power of two
            return java_int((bound * r) >> 31)
        u = r
        while True:
            r = u % bound
            if java_int(u - r + m) >= 0:
                return r
            u = self.next(31)

    def next_long(self) -> int:
        return java_long((self.next(32) << 32) + self.next(32))

    def next_boolean(self) -> bool:
        return self.next(1) != 0

    def next_float(self) -> float:
        return self.next(24) / float(1 << 24)

    def next_double(self) -> float:
        """``nextDouble`` (Random.java:462-464)."""
        return ((self.next(26) << 27) + self.next(27)) * _DOUBLE_UNIT

    # Math.random() is RandomNumberGeneratorHolder.randomNumberGenerator.nextDouble()
    random = next_double


def math_random_generator(seed: int) -> JavaRandom:
    """The generator behind ``Math.random()`` after the golden recorder's
    ``seedMathRandom(seed)``: reflection on
    ``java.lang.Math$RandomNumberGeneratorHolder.randomNumberGenerator`` and
    ``setSeed(seed)`` (original/java/harness/src/harness/Recorder.java:163-175). Call
    ``.random()`` for each ``Math.random()``."""
    return JavaRandom(seed)
