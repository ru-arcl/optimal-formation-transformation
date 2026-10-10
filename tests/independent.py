"""Independent oracles for the randomized tests (no code from ``optimal_formation``).

Distances come from networkx BFS, optimal assignments from scipy's ``linear_sum_assignment`` (or
brute force), and schedules are checked by the small collision checker below, written from the
problem statement (docs/DESIGN.md sec. 1) only. A graph is any mapping ``vertex -> neighbours``
(``optimal_formation.Graph.adjacency()`` gives one).
"""
from __future__ import annotations

import itertools
import random
from typing import Any, Dict, Hashable, Iterable, List, Mapping, Optional, Sequence, Tuple

import networkx as nx
import numpy as np
from scipy.optimize import linear_sum_assignment

V = Hashable


def to_nx(adj: Mapping[V, Iterable[V]]) -> nx.Graph:
    G = nx.Graph()
    G.add_nodes_from(adj)
    for a, nbrs in adj.items():
        for b in nbrs:
            G.add_edge(a, b)
    return G


def distance_matrix(G: nx.Graph, starts: Sequence[V], goals: Sequence[V]) -> np.ndarray:
    D = np.zeros((len(starts), len(goals)), dtype=np.int64)
    for i, s in enumerate(starts):
        d = nx.single_source_shortest_path_length(G, s)
        for j, t in enumerate(goals):
            D[i, j] = d[t]
    return D


def optimal_total(G: nx.Graph, starts: Sequence[V], goals: Sequence[V]) -> int:
    """Minimum total distance (unlabeled robots): scipy assignment on BFS distances."""
    if not starts:
        return 0
    D = distance_matrix(G, starts, goals)
    r, c = linear_sum_assignment(D)
    return int(D[r, c].sum())


def brute_force_total(G: nx.Graph, starts: Sequence[V], goals: Sequence[V]) -> int:
    D = distance_matrix(G, starts, goals)
    n = len(starts)
    return min(int(sum(D[i, p[i]] for i in range(n))) for p in itertools.permutations(range(n)))


def ell(G: nx.Graph, starts: Sequence[V], goals: Sequence[V]) -> int:
    """``l = max_{s in S, t in T} dist(s, t)``."""
    if not starts:
        return 0
    return int(distance_matrix(G, starts, goals).max())


def schedule_problems(G: nx.Graph, positions: Sequence[Sequence[V]], starts: Optional[Sequence[V]] = None,
                      goals: Optional[Sequence[V]] = None) -> List[str]:
    """Everything wrong with ``positions[t][i]`` (empty list = valid): two robots on one vertex,
    two robots swapping along an edge, a move that is not along an edge, wrong start/goal
    multisets."""
    probs: List[str] = []
    for t, row in enumerate(positions):
        if len(set(row)) != len(row):
            probs.append("t=%d: two robots on one vertex" % t)
        if t == 0:
            continue
        prev = positions[t - 1]
        for i, (a, b) in enumerate(zip(prev, row)):
            if a != b and not G.has_edge(a, b):
                probs.append("t=%d: robot %d jumps %r -> %r" % (t, i, a, b))
        moved = {(a, b) for a, b in zip(prev, row) if a != b}
        for a, b in moved:
            if (b, a) in moved:
                probs.append("t=%d: head-on swap on edge %r-%r" % (t, a, b))
    if starts is not None and positions and sorted(map(repr, positions[0])) != sorted(map(repr, starts)):
        probs.append("does not start at the starts")
    if goals is not None and positions and sorted(map(repr, positions[-1])) != sorted(map(repr, goals)):
        probs.append("does not end at the goals")
    return probs


def unit_moves(positions: Sequence[Sequence[V]]) -> int:
    return sum(sum(1 for a, b in zip(positions[t - 1], positions[t]) if a != b) for t in range(1, len(positions)))


def makespan(positions: Sequence[Sequence[V]]) -> int:
    m = 0
    for t in range(1, len(positions)):
        if list(positions[t]) != list(positions[t - 1]):
            m = t
    return m


# ---------------------------------------------------------------------------
# Random graphs (connected), as edge lists over 1..N
# ---------------------------------------------------------------------------


def random_connected_graph(rng: random.Random, kind: Optional[str] = None) -> Tuple[str, List[Tuple[int, int]]]:
    """A connected random graph from networkx (kinds: gnp, watts, barabasi, tree, cycle,
    grid_holes, ladder), relabelled to vertex ids 1..N in a random order."""
    kind = kind or rng.choice(["gnp", "watts", "barabasi", "tree", "cycle", "grid_holes", "ladder"])
    seed = rng.randrange(10 ** 9)
    if kind == "gnp":
        n = rng.randint(5, 40)
        G = nx.gnp_random_graph(n, min(1.0, 2.5 / n + rng.random() * 0.15), seed=seed)
        G = G.subgraph(max(nx.connected_components(G), key=len)).copy()
    elif kind == "watts":
        n = rng.randint(6, 40)
        G = nx.connected_watts_strogatz_graph(n, rng.choice([2, 4]), rng.random() * 0.5, seed=seed)
    elif kind == "barabasi":
        n = rng.randint(5, 40)
        G = nx.barabasi_albert_graph(n, rng.randint(1, 2), seed=seed)
    elif kind == "tree":
        n = rng.randint(4, 40)
        G = nx.Graph()
        G.add_node(0)
        for k in range(1, n):
            G.add_edge(rng.randrange(k), k)
    elif kind == "cycle":
        G = nx.cycle_graph(rng.randint(4, 30))
    elif kind == "ladder":
        G = nx.ladder_graph(rng.randint(2, 15))
    else:
        rows, cols = rng.randint(3, 8), rng.randint(3, 8)
        G = nx.grid_2d_graph(rows, cols)
        for v in rng.sample(list(G.nodes), k=rng.randint(0, rows * cols // 5)):
            H = G.copy()
            H.remove_node(v)
            if H.number_of_nodes() and nx.is_connected(H):
                G = H
    nodes = list(G.nodes)
    rng.shuffle(nodes)
    ids = {v: k + 1 for k, v in enumerate(nodes)}
    edges = [(ids[a], ids[b]) for a, b in G.edges]
    rng.shuffle(edges)
    return kind, edges


def random_endpoints(rng: random.Random, vertices: Sequence[int], n: int,
                     disjoint: bool) -> Tuple[List[int], List[int]]:
    """``n`` distinct starts and ``n`` distinct goals (disjoint sets if asked; otherwise they may
    overlap, including start = goal)."""
    vs = list(vertices)
    if disjoint:
        pool = rng.sample(vs, 2 * n)
        return pool[:n], pool[n:]
    return rng.sample(vs, n), rng.sample(vs, n)


def adjacency(edges: Iterable[Tuple[int, int]]) -> Dict[int, set]:
    adj: Dict[int, set] = {}
    for a, b in edges:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    return adj


def summary(values: Iterable[Any]) -> Dict[Any, int]:
    out: Dict[Any, int] = {}
    for v in values:
        out[v] = out.get(v, 0) + 1
    return out
