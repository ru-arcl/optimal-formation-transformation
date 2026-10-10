"""Regression tests for the worked examples of the two papers (fixtures in ``tests/fixtures/paper``).

CDC'12 = Yu & LaValle, "Distance Optimal Formation Control on Graphs with a Tight Convergence Time
Guarantee"; CDC'13 = Yu & LaValle, "Shortest Path Set Induced Vertex Ordering and its Application
to Distributed Distance Optimal Formation Path Planning and Control on Graphs". The fixtures were
transcribed from the PDFs and verified independently (see ``tests/fixtures/paper/README.md``).

Covered: CDC'12 Fig. 1 graph and Table I (and which of our methods/modes reproduce Table I
exactly), Fig. 2 / Lemma 2, Fig. 5 (n + l - 1 is tight), Fig. 6 / Proposition 9 (distance vs
time optimality), Table III (reported averages, with a tolerance: erratum P10); CDC'13 Fig. 3 (the
goal switch: Algorithm 2 needs 3 steps, the code's lazy switch 4), footnote 2 (square diagonals,
erratum P5), Sec. VI weighted bounds (erratum P4). Facts about the papers are checked with the
independent oracles of ``tests/independent.py``; facts about our code use the public API.
"""
from __future__ import annotations

import itertools
import json
from pathlib import Path as FsPath
from typing import Any, Dict, List, Sequence, Tuple

import networkx as nx
import pytest

import optimal_formation as of
from independent import (
    brute_force_total,
    distance_matrix,
    ell,
    makespan,
    optimal_total,
    schedule_problems,
    to_nx,
    unit_moves,
)
from optimal_formation.graph import Graph, create_example_generic_2d_grid_graph
from optimal_formation.planning import order_injected_paths
from optimal_formation.schedulers import algorithm2, distributed_schedule, ordered_move

PAPER = FsPath(__file__).resolve().parent / "fixtures" / "paper"
CODE_METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")
MODES = ("original", "fixed")


def load(name: str) -> Dict[str, Any]:
    with (PAPER / name).open(encoding="utf-8") as fh:
        return json.load(fh)


def custom_graph(vertices: Sequence[Any], edges: Sequence[Sequence[Any]]) -> Tuple[Graph, Dict[Any, int]]:
    """A non-grid graph as the golden recorder builds one (``HarnessAccess.customGraph``):
    vertex k gets id k + 1 and coordinates (k, 0); each edge is added a->b then b->a."""
    ids = {v: k + 1 for k, v in enumerate(vertices)}
    g = Graph.from_edges([(ids[a], ids[b]) for a, b in edges], coords={k + 1: (k, 0) for k in range(len(vertices))})
    g.rows, g.cols = 1, len(vertices)
    return g, ids


def min_makespan_relaxed(G: nx.Graph, starts: Sequence[Any], goals: Sequence[Any], horizon: int) -> bool:
    """Whether a time-expanded max-flow with vertex capacity 1 (swaps *allowed*, i.e. a
    relaxation of the real problem) routes every robot to a goal within ``horizon`` steps. If it
    cannot, no collision-free schedule of that makespan exists."""
    F = nx.DiGraph()
    for t in range(horizon + 1):
        for v in G.nodes:
            F.add_edge(("in", v, t), ("out", v, t), capacity=1)
            if t < horizon:
                for w in list(G.neighbors(v)) + [v]:
                    F.add_edge(("out", v, t), ("in", w, t + 1), capacity=1)
    for s in starts:
        F.add_edge("src", ("in", s, 0), capacity=1)
    for g in goals:
        F.add_edge(("out", g, horizon), "sink", capacity=1)
    return nx.maximum_flow_value(F, "src", "sink") == len(starts)


# ---------------------------------------------------------------------------
# CDC'12 Fig. 1 and Table I
# ---------------------------------------------------------------------------

FIG1 = load("fig1_graph.json")
TABLE1 = load("table1_schedule.json")
TABLE1_TRAJ = {int(a): [tuple(c) for c in tr] for a, tr in TABLE1["schedule"].items()}


def fig1_q(g: Graph) -> List[List[int]]:
    """The Fig. 1 path set Q, in Table I agent order 1..6, as vertex ids."""
    return [[g.get_id(*xy) for xy in FIG1["unscheduled_paths_Q"][str(a)]] for a in range(1, 7)]


def test_fig1_graph_matches_the_code_and_the_map() -> None:
    g = create_example_generic_2d_grid_graph()
    assert sorted(g.xy(v) for v in g.vertex_ids()) == sorted(tuple(v) for v in FIG1["vertices"])
    edges = {frozenset((g.xy(a), g.xy(b))) for a, b in g.edges()}
    assert edges == {frozenset((tuple(a), tuple(b))) for a, b in FIG1["edges"]}
    assert len(edges) == 54
    m = of.load_map("paper-example")
    assert [list(c) for c in m.hole_cells()] == FIG1["removed_vertices"]
    st = m.stage(0)
    assert [list(c) for c in st.starts] == FIG1["starts"] and [list(c) for c in st.goals] == FIG1["goals"]


def test_table1_is_valid_and_distance_optimal() -> None:
    """Table I: collision-free, 44 unit moves = the optimum (scipy and brute force over 6!),
    makespan 8; every agent follows its Fig. 1 path with waits only; all six agents move at
    t = 0 -> 1, so Table I is not a Schedule 5 output (erratum P6)."""
    g = create_example_generic_2d_grid_graph()
    G = to_nx(g.adjacency())
    agents = sorted(TABLE1_TRAJ)
    pos = [[g.get_id(*TABLE1_TRAJ[a][t]) for a in agents] for t in range(len(TABLE1["time_steps"]))]
    starts = [g.get_id(*xy) for xy in FIG1["starts"]]
    goals = [g.get_id(*xy) for xy in FIG1["goals"]]
    assert schedule_problems(G, pos, starts, goals) == []
    assert unit_moves(pos) == 44 == optimal_total(G, starts, goals) == brute_force_total(G, starts, goals)
    assert makespan(pos) == 8
    for a, q in zip(agents, fig1_q(g)):
        traj = [p[a - 1] for p in pos]
        assert [v for k, v in enumerate(traj) if k == 0 or v != traj[k - 1]] == q
        assert len(q) - 1 == nx.shortest_path_length(G, q[0], q[-1])
    assert all(pos[1][i] != pos[0][i] for i in range(6))
    ell_ = ell(G, starts, goals)
    assert (ell_, 6 + ell_ - 1) == (11, 16)


def table1_mapping(res_positions: Sequence[Sequence[int]], g: Graph) -> List[int]:
    """Table I agent of each robot (0 = trajectory not in Table I), after padding to t = 8."""
    out = []
    for col in zip(*res_positions):
        traj = [g.xy(v) for v in col]
        traj += [traj[-1]] * (9 - len(traj))
        out.append(next((a for a, tr in TABLE1_TRAJ.items() if tr == traj), 0))
    return out


#: (method, tiebreak) -> (makespan, Table I agent per robot); the same in both compat modes.
#: Robots are in Lemma-6 order for the CDC'12 pipeline and in addStartAndEnd order for the CDC'13
#: one. Depends on the reference configuration (reconstructed matcher, -XX:hashCode=2): see
#: original/java/README.md, "CDC'12 Table I under the reference configuration".
TABLE1_MATRIX = {
    ("ordered_move", "hungarian"): (8, [5, 1, 2, 3, 6, 4]),   # exact (the CDC'12 code)
    ("ordered_move", "lexmin"): (9, [0, 0, 0, 0, 0, 0]),
    ("algorithm2", "hungarian"): (8, [5, 1, 2, 3, 6, 4]),     # exact
    ("algorithm2", "lexmin"): (9, [0, 0, 0, 0, 0, 0]),
    ("distributed", "hungarian"): (8, [1, 2, 3, 4, 5, 6]),    # exact, via two lazy goal switches
    ("distributed", "lexmin"): (8, [1, 2, 0, 0, 5, 0]),
    ("schedule5", "hungarian"): (12, [0, 0, 0, 0, 0, 0]),     # Table I is not Schedule 5 (P6)
    ("schedule5", "lexmin"): (14, [0, 0, 0, 0, 0, 0]),
}


@pytest.mark.parametrize("method,tiebreak", sorted(TABLE1_MATRIX))
@pytest.mark.parametrize("compat", MODES)
def test_table1_reproduction_matrix(method: str, tiebreak: str, compat: str) -> None:
    res = of.solve("paper-example", method=method, compat=compat, tiebreak=tiebreak)
    span, mapping = TABLE1_MATRIX[(method, tiebreak)]
    assert res.makespan == span
    assert table1_mapping(res.schedule.positions, res.graph) == mapping
    assert res.total_distance == 44 and res.collision_free


def test_table1_from_the_fig1_paths() -> None:
    """Scheduling the Fig. 1 paths themselves (Table I agent order): CDC'13 Algorithm 2 with ties
    on d_c to the higher index and the code's Schedule 12 both give Table I exactly; Algorithm 2
    with ties to the lower index switches q_6 -> q_4 and does not. ``orderedMove`` needs a
    Lemma-6 order: on Q in this order the original stalls after t = 8 (robot 6 parked on robot
    4's path), the fixed version hands off and finishes."""
    g = create_example_generic_2d_grid_graph()
    q = fig1_q(g)
    assert table1_mapping(algorithm2(q, tie_break="high").positions, g) == [1, 2, 3, 4, 5, 6]
    low = algorithm2(q, tie_break="low")
    assert low.makespan == 8 and low.switches and table1_mapping(low.positions, g) != [1, 2, 3, 4, 5, 6]
    for compat in MODES:
        ds = distributed_schedule(q, compat=compat)
        assert table1_mapping(ds.positions, g) == [1, 2, 3, 4, 5, 6] and ds.swaps == []
        lemma6 = order_injected_paths(g, q, compat=compat)
        om = ordered_move(lemma6.ordered_paths, compat=compat)
        assert om.makespan == 8 and sorted(table1_mapping(om.positions, g)) == [1, 2, 3, 4, 5, 6]
    assert ordered_move(q, compat="original").terminated == "no_progress"
    fixed = ordered_move(q, compat="fixed", graph=g)
    assert fixed.terminated == "done" and fixed.collision_free and fixed.total_distance == 44
    assert [e["handoff"] for e in fixed.events] == [[5, 3]]


def test_table1_legacy_prototype_fails_on_fig1() -> None:
    """The pre-paper greedy prototype walks into the holes of Fig. 1: the original throws in
    ``dumpPathInfo`` at its second ``move()`` (confirmed against the live Java code by
    tests/test_differential.py); the fixed mode refuses graphs with holes."""
    with pytest.raises(of.JavaNullPointerException) as ei:
        of.solve("paper-example", method="legacy_greedy", compat="original")
    assert "FormationControlSystem.java:3184" in str(ei.value)
    assert ei.value.schedule.steps_executed == 1  # type: ignore[attr-defined]
    with pytest.raises(ValueError):
        of.solve("paper-example", method="legacy_greedy", compat="fixed")


# ---------------------------------------------------------------------------
# CDC'12 Fig. 2 / Lemma 2
# ---------------------------------------------------------------------------


def test_fig2_lemma2_opposite_paths() -> None:
    fx = load("cdc12_fig2_lemma2.json")
    g, ids = custom_graph(fx["vertices"], fx["edges"])
    G = to_nx(g.adjacency())
    opposite = sum(len(p) - 1 for p in fx["opposite_paths"])
    swapped = sum(len(p) - 1 for p in fx["swapped_paths"])
    S, T = [ids[v] for v in fx["starts"]], [ids[v] for v in fx["goals"]]
    assert opposite - swapped == 2 and swapped == optimal_total(G, S, T)
    for method in CODE_METHODS:
        res = of.solve(g, S, T, method=method)
        assert res.total_distance == swapped
        used = {(a, b) for p in res.path_set.paths for a, b in zip(p, p[1:])}
        assert not any((b, a) in used for a, b in used)  # no edge in both directions (Lemma 2)


# ---------------------------------------------------------------------------
# CDC'12 Fig. 5: n + l - 1 is tight
# ---------------------------------------------------------------------------

FIG5 = load("cdc12_fig5_two_stars.json")["instances"]


@pytest.mark.parametrize("k", range(len(FIG5)), ids=["n%d_bridge%d" % (i["n"], i["center_path_edges"]) for i in FIG5])
def test_fig5_makespan_is_n_plus_l_minus_1(k: int) -> None:
    inst = FIG5[k]
    g, ids = custom_graph(inst["vertices"], inst["edges"])
    G = to_nx(g.adjacency())
    S, T = [ids[v] for v in inst["starts"]], [ids[v] for v in inst["goals"]]
    n, ell_ = inst["n"], inst["ell"]
    D = distance_matrix(G, S, T)
    assert (D == ell_).all() and ell(G, S, T) == ell_
    assert inst["expected_min_makespan"] == n + ell_ - 1
    # necessary: even the swap-relaxed flow cannot finish in n + l - 2 steps
    assert not min_makespan_relaxed(G, S, T, n + ell_ - 2)
    assert min_makespan_relaxed(G, S, T, n + ell_ - 1)
    for method in CODE_METHODS:
        for compat in MODES:
            res = of.solve(g, S, T, method=method, compat=compat)
            assert res.makespan == n + ell_ - 1 == res.bound, (method, compat)
            assert res.total_distance == n * ell_ and res.collision_free


# ---------------------------------------------------------------------------
# CDC'12 Fig. 6 / Proposition 9: distance optimality vs time optimality
# ---------------------------------------------------------------------------


def test_fig6_distance_vs_time_optimal() -> None:
    fx = load("cdc12_fig6_counterexample.json")
    vs = [tuple(v) for v in fx["vertices_cycle_order"]]
    es = [(tuple(e["e"][0]), tuple(e["e"][1])) for e in fx["edges"]]
    g, ids = custom_graph(vs, es)
    G = to_nx(g.adjacency())
    assert nx.is_isomorphic(G, nx.cycle_graph(14))
    S = [ids[tuple(v)] for v in fx["starts_red"]]
    T = [ids[tuple(v)] for v in fx["goals_blue"]]
    claims = fx["paper_claims"]
    # the unique optimal assignment has total 6 and contains a pair at distance 3
    D = distance_matrix(G, S, T)
    costs = sorted(sum(int(D[i, p[i]]) for i in range(4)) for p in itertools.permutations(range(4)))
    assert costs[0] == claims["solid_total"] == 6 and costs[1] > 6
    # the dashed (time-optimal) paths: total 8, all robots at once, makespan 2 = the minimum
    dashed = [[ids[tuple(v)] for v in p] for p in fx["dashed_paths"]]
    H = max(len(p) for p in dashed)
    pos = [[p[min(t, len(p) - 1)] for p in dashed] for t in range(H)]
    assert schedule_problems(G, pos, S, T) == []
    assert (unit_moves(pos), makespan(pos)) == (claims["dashed_total"], claims["dashed_makespan"]) == (8, 2)
    assert not min_makespan_relaxed(G, S, T, 1)
    # every method of ours is distance optimal and therefore needs 3 steps (Prop. 9)
    for method in CODE_METHODS:
        for compat in MODES:
            res = of.solve(g, S, T, method=method, compat=compat)
            assert res.total_distance == 6 and res.collision_free
            assert sorted(len(p) - 1 for p in res.path_set.paths) == sorted(claims["solid_lengths"])
            if method != "schedule5":
                assert res.makespan == claims["solid_makespan"] == 3, (method, compat)
    assert of.solve(g, S, T, method="schedule5").makespan == 6  # strict Schedule 5: departures staggered


# ---------------------------------------------------------------------------
# CDC'12 Table III (reported averages; not reproducible exactly, erratum P10)
# ---------------------------------------------------------------------------


def test_table3_average_convergence_steps() -> None:
    """``orderedMove`` on the GUI's random 21x21 instances (``createGridSystem2``), 10 seeds per
    n, under the reference configuration: within one step of every reported average, and
    decreasing in n as reported."""
    rep = load("cdc12_reported_tables.json")["table3_avg_convergence_steps"]
    ours = []
    for n, paper in zip(rep["agents"], rep["time_steps"]):
        spans = []
        for seed in range(1, 11):
            g, sets = of.random_grid_instance(21, 21, n, seed=seed, compat="original")
            res = of.solve(g, sets, compat="original")
            assert res.collision_free and res.total_distance == res.optimal_total_distance
            spans.append(res.makespan)
        avg = sum(spans) / len(spans)
        ours.append(avg)
        assert abs(avg - paper) <= 1.0, (n, avg, paper)
    assert ours[0] > ours[-1]


# ---------------------------------------------------------------------------
# CDC'13 Fig. 3: the goal switch
# ---------------------------------------------------------------------------


def test_cdc13_fig3_switch() -> None:
    fx = load("cdc13_fig3_switch.json")
    g, ids = custom_graph(fx["vertices"], fx["edges"])
    G = to_nx(g.adjacency())
    q = [[ids[v] for v in fx["Q"][k]] for k in ("q1", "q2")]
    S, T = [p[0] for p in q], [p[-1] for p in q]
    D = distance_matrix(G, S, T)
    assert D[0, 0] + D[1, 1] == D[0, 1] + D[1, 0] == 6  # Q is distance optimal
    # Algorithm 2 (eager switch when a1 reaches v1): 3 steps, exactly the fixture's schedule
    a2 = algorithm2(q, graph=g)
    after = fx["after_switch_schedule"]
    assert a2.positions == [[ids[after["a1"][t]], ids[after["a2"][t]]] for t in range(4)]
    assert a2.makespan == 3 and len(a2.switches) == 1
    assert not min_makespan_relaxed(G, S, T, 2)  # 3 is optimal
    # the code's Schedule 12 switches lazily (a2 blocked by a1 parked at v1): one step later
    for compat in MODES:
        ds = distributed_schedule(q, compat=compat, graph=g)
        assert ds.makespan == 4 and ds.swaps == [(3, 1, 0)] and ds.collision_free
    # orderedMove on Q as drawn (not a Lemma-6 order): the original stalls, fixed hands off
    assert ordered_move(q, compat="original").terminated == "no_progress"
    om = ordered_move(q, compat="fixed")
    assert om.makespan == 3 and om.collision_free
    # Lemma 6 performs the switch up front: u1->v1->x2->v2 and u2->x1->u1->v1
    l6 = order_injected_paths(g, q)
    names = {i: v for v, i in ids.items()}
    assert [[names[v] for v in p] for p in l6.ordered_paths] == [["u1", "v1", "x2", "v2"], ["u2", "x1", "u1", "v1"]]
    # full pipelines
    expected = {"ordered_move": 3, "algorithm2": 3, "distributed": 4, "schedule5": 4}
    for method, span in expected.items():
        for compat in MODES:
            res = of.solve(g, S, T, method=method, compat=compat)
            assert res.makespan == span and res.total_distance == 6 and res.collision_free, (method, compat)
            assert res.makespan <= res.bound == 6


# ---------------------------------------------------------------------------
# CDC'13 footnote 2: two agents on the diagonals of a square
# ---------------------------------------------------------------------------


def _same_target_detour(G: nx.Graph, s: Sequence[str], g: Sequence[str], radius: int = 2) -> int:
    """Both agents head for ``g[0]`` and only notice each other within ``radius`` (local
    communication); the loser then goes to ``g[1]``. Returns the total distance."""
    pa, pb = nx.shortest_path(G, s[0], g[0]), nx.shortest_path(G, s[1], g[0])
    t = 0
    while nx.shortest_path_length(G, pa[min(t, len(pa) - 1)], pb[min(t, len(pb) - 1)]) > radius:
        t += 1
    return (len(pa) - 1) + t + nx.shortest_path_length(G, pb[min(t, len(pb) - 1)], g[1])


@pytest.mark.parametrize("name", ["unit_square_C4", "square_ring_C8"])
def test_cdc13_footnote2(name: str) -> None:
    inst = load("cdc13_footnote2_square.json")["instances"][name]
    cyc = inst["cycle"]
    edges = [(cyc[i], cyc[(i + 1) % len(cyc)]) for i in range(len(cyc))]
    g, ids = custom_graph(cyc, edges)
    G = nx.cycle_graph(len(cyc))
    G = nx.relabel_nodes(G, dict(enumerate(cyc)))
    opt = optimal_total(G, inst["starts"], inst["goals"])
    # erratum P5: on the literal unit square the agents see each other at t=0 (distance 2) and agree
    # on targets before moving, so nothing is lost; on the side-2 ring distance is lost
    detour = _same_target_detour(G, inst["starts"], inst["goals"])
    assert (detour == opt) if name == "unit_square_C4" else (detour > opt)
    # with the targets agreed before moving (Algorithm 1), every method is distance optimal
    S, T = [ids[v] for v in inst["starts"]], [ids[v] for v in inst["goals"]]
    for method in CODE_METHODS:
        for compat in MODES:
            res = of.solve(g, S, T, method=method, compat=compat)
            assert res.total_distance == opt and res.collision_free
            assert sorted(res.schedule.positions[-1]) == sorted(T)


# ---------------------------------------------------------------------------
# CDC'13 Sec. VI: weighted graphs (Lemma 14, Corollary 15, Theorem 16)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("k", range(4))
def test_cdc13_weighted_bounds(k: int) -> None:
    from optimal_formation.weighted import (
        WeightedGraph,
        check_schedule,
        schedule_unit_capacity,
        schedule_weighted,
        unit_capacity_bound,
        weighted_ell,
    )

    inst = load("cdc13_weighted_bounds.json")["instances"][k]
    S, T = inst["starts"], inst["goals"]

    def graph(cap_is_len: bool) -> WeightedGraph:
        es = []
        for a, b in inst["edges"]:
            d = inst["edge_length"][a + "|" + b]
            es.append((a, b, d, d if cap_is_len else inst["edge_capacity"][a + "|" + b]))
        return WeightedGraph.from_edges(es, inst["vertices"])

    g1 = graph(False)
    assert weighted_ell(g1, S, T) == inst["ell_weighted"]
    assert unit_capacity_bound(g1, S, T) == inst["claimed_bound"]
    s1 = schedule_unit_capacity(g1, S, T)
    assert check_schedule(g1, s1, S, T) == [] and s1.makespan == inst["claimed_bound"]  # Cor. 15 attained
    gd = graph(True)
    sd = schedule_weighted(gd, S, T)
    assert check_schedule(gd, sd, S, T) == []
    assert sd.makespan == inst["n"] + inst["ell_weighted"] - 1 < inst["claimed_bound"]  # erratum P4
