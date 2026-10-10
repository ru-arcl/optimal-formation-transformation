"""Regression tests for the findings of our adversarial review of the port (2026-10).

Each test pins one confirmed finding; the parity findings against the Java code are also covered
by the ``edge_*`` goldens (tests/test_differential.py::test_edge_case_goldens). Issue ids ``Qn``
refer to docs/notes/original-code-issues.md, ``Pn`` to docs/notes/paper-errata.md.
"""
from __future__ import annotations

import io
import random
import re
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from typing import List, Tuple

import pytest

import optimal_formation as of
from optimal_formation import __main__ as cli
from optimal_formation import check
from optimal_formation._java import (
    JavaArrayIndexOutOfBoundsException,
    JavaNullPointerException,
    OriginalCodeHang,
    math_random_generator,
)
from optimal_formation.graph import (
    Graph,
    StartGoalSets,
    create_2d_grid_graph,
    create_generic_2d_grid_graph_with_holes,
)
from optimal_formation.planning import lemma6_update, order_injected_paths, plan, shortest_path_set
from optimal_formation.schedulers import distributed as D
from optimal_formation.schedulers.legacy import legacy_greedy
from optimal_formation.schedulers.ordered_move import ordered_move
from optimal_formation.schedulers.schedule5 import schedule5, schedule5_positions

ROOT = Path(__file__).resolve().parent.parent


def run_cli(*argv: str) -> Tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        rc = cli.main(list(argv))
    return rc, out.getvalue(), err.getvalue()


# ---------------------------------------------------------------------------
# ordered_move: idle rule of the original (a path that repeats a vertex)
# ---------------------------------------------------------------------------


def test_original_idle_counts_steps_without_position_change() -> None:
    """Java's recorder counts a step as idle when no robot changed its vertex
    (CentralRun.java:411-416), even though orderedMove advanced past ``[a, a]``."""
    s = ordered_move([[1, 1]], compat="original", idle_limit=1)
    assert (s.positions, s.terminated, s.log, s.fcs_moves) == ([[1], [1]], "no_progress", [], 1)
    s = ordered_move([[1] * 52], compat="original")  # default idle_limit 50
    assert (len(s.positions), s.terminated, s.log, s.fcs_moves) == (51, "no_progress", [], 50)


def test_fixed_treats_a_repeated_vertex_as_a_wait() -> None:
    s = ordered_move([[1] * 52 + [2]], compat="fixed")
    assert s.terminated == "done" and s.positions[-1] == [2] and len(s.positions) == 53
    with pytest.raises(ValueError, match="repeats a vertex"):
        D.distributed_schedule([[1, 1, 2]], compat="fixed")


def test_head_on_only_original_differs_from_fixed() -> None:
    """The fixed == original claim needs "no collision (meet or head-on)": the original executes
    this swap (a head-on, no meet), fixed cancels it and reports the invalid input."""
    s = ordered_move([[1, 2], [2, 1]], compat="original")
    assert s.terminated == "done" and s.meets() == [] and s.head_ons() == [[1, 0, 1]]
    with pytest.raises(ValueError, match="no robot can move"):
        ordered_move([[1, 2], [2, 1]], compat="fixed")


# ---------------------------------------------------------------------------
# Empty generic graph: Graph.paint throws in render (Q32)
# ---------------------------------------------------------------------------


def _empty_generic() -> Graph:
    g = create_generic_2d_grid_graph_with_holes(1, 1, 1.0, math_random_generator(578), "original")
    assert len(g) == 0 and g.generic
    return g


@pytest.mark.parametrize("which", ["ordered_move", "distributed", "legacy"])
def test_empty_generic_graph_render_crash(which: str) -> None:
    g = _empty_generic()
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"Graph\.java:309") as ei:
        if which == "ordered_move":
            ordered_move([], compat="original", graph=g)
        elif which == "distributed":
            D.distributed_schedule([], compat="original", graph=g)
        else:
            legacy_greedy(g, StartGoalSets(g, "central", "original"), compat="original")
    sched = ei.value.schedule  # type: ignore[attr-defined]
    assert sched.positions == [[]] and sched.terminated == "exception"
    assert sched.log == ([] if which == "legacy" else ["Total number of steps: 0"])


def test_empty_graph_no_crash_when_fixed_non_generic_or_plan_only() -> None:
    g = _empty_generic()
    assert ordered_move([], compat="fixed", graph=g).terminated == "done"
    assert D.distributed_schedule([], compat="fixed", graph=g).terminated == "done"
    assert ordered_move([], compat="original", graph=g, max_steps=0).terminated == "plan_only"
    assert D.distributed_schedule([], compat="original", graph=g, max_steps=0).terminated == "plan_only"
    custom = Graph.from_edges([])
    custom.generic = False  # like HarnessAccess.customGraph
    assert ordered_move([], compat="original", graph=custom).terminated == "done"
    with pytest.raises(JavaArrayIndexOutOfBoundsException):
        of.solve(g, [], [], compat="original")
    assert of.solve(g, [], []).terminated == "done"


# ---------------------------------------------------------------------------
# Exceptions cite the line of the variant's own copy (CS vs DS)
# ---------------------------------------------------------------------------


def _disconnected() -> Graph:
    return Graph.from_edges([(1, 2), (3, 4)])


def test_distributed_exceptions_cite_ds_lines() -> None:
    g = _disconnected()
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"FormationControlSystem\.java:376\b"):
        D.shortest_path_set(g, [1], [4], compat="original")
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"FormationControlSystem\.java:376\b"):
        plan(g, [1], [4], compat="original", variant="distributed")
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"FormationControlSystem\.java:3439\b"):
        plan(g, [1], [4], compat="original")
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"FormationControlSystem\.java:377\b"):
        D.shortest_path_set(create_2d_grid_graph(2, 2), [1], [2, 3], compat="original")
    pss = [[None]]
    for variant, line in (("distributed", 343), ("central", 3406)):
        with pytest.raises(JavaNullPointerException, match=r"FormationControlSystem\.java:%d\b" % line):
            shortest_path_set(g, [1], [4], compat="original", pss=pss, variant=variant)  # type: ignore[arg-type]


@pytest.mark.parametrize("variant,line", [("distributed", 118), ("central", 2811)])
def test_random_pair_hang_cites_variant_line(variant: str, line: int) -> None:
    g = create_2d_grid_graph(2, 2, compat="original")
    sets = StartGoalSets(g, variant, "original")
    rng = math_random_generator(1)
    with pytest.raises(OriginalCodeHang, match=r"FormationControlSystem\.java:%d " % line):
        for _ in range(5):  # 4 vertices: the 5th central / 3rd distributed pair cannot be placed
            sets.add_random(rng)


def test_planning_exceptions_carry_the_partial_result() -> None:
    g = _disconnected()
    with pytest.raises(JavaArrayIndexOutOfBoundsException) as ei:
        plan(g, [1], [4], compat="original")
    ps = ei.value.path_set  # type: ignore[attr-defined]
    assert (ps.sources, ps.targets, ps.pss, ps.matching) == ([1], [4], None, None)
    line = Graph.from_edges([(1, 2)])
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"\.java:3319") as ei:
        order_injected_paths(line, [[1, 2], [2, 1]], compat="original")
    trace = ei.value.path_set.lemma6_trace  # type: ignore[attr-defined]
    assert [it.as_dict() for it in trace] == [{"sag": [], "branch": "bfs", "path": None}]


# ---------------------------------------------------------------------------
# Lemma 6 head id vs a real vertex 0 (Q33)
# ---------------------------------------------------------------------------


def test_vertex_zero_is_not_the_lemma6_head() -> None:
    g = Graph.from_edges([(0, 1)])
    r = of.solve(g, [1], [0])
    assert r.schedule.positions == [[1], [0]] and r.report().goals_reached
    assert of.solve(g, [0], [1]).schedule.positions == [[0], [1]]
    g4 = Graph.from_edges([(0, 1), (1, 2), (2, 3)])
    r = of.solve(g4, [2, 3], [0, 1], method="schedule5")
    assert r.report().ok and sorted(r.schedule.positions[-1]) == [0, 1]
    path = Graph.from_edges([(0, 1), (1, 2), (2, 3), (3, 4)])
    for s, t in (([1, 2], [0, 4]), ([0, 1], [3, 4]), ([0], [4]), ([2, 3], [0, 1])):
        for method in ("ordered_move", "schedule5", "algorithm2"):
            rep = of.solve(path, s, t, method=method).report()
            assert rep.ok and rep.goals_reached, (s, t, method)


def test_zero_based_graphs_equal_their_one_based_relabelling() -> None:
    """Random connected graphs with networkx-style labels 0..N-1 give the same schedule as the
    same graph relabelled 1..N (the head id must not matter)."""
    rng = random.Random(7)
    for _ in range(150):
        n = rng.randint(3, 12)
        edges = [(rng.randrange(k), k) for k in range(1, n)]
        edges += [tuple(rng.sample(range(n), 2)) for _ in range(rng.randint(0, n))]  # type: ignore[misc]
        k = rng.randint(1, n // 2)
        verts = rng.sample(range(n), 2 * k)
        S, T = verts[:k], verts[k:]
        g0 = Graph.from_edges(edges)
        g1 = Graph.from_edges([(a + 1, b + 1) for a, b in edges])
        for method in ("ordered_move", "schedule5", "algorithm2"):
            r0 = of.solve(g0, S, T, method=method)
            r1 = of.solve(g1, [s + 1 for s in S], [t + 1 for t in T], method=method)
            assert r0.report().ok
            assert [[v + 1 for v in row] for row in r0.schedule.positions] == r1.schedule.positions


def test_original_mode_keeps_head_id_zero() -> None:
    """compat="original" keeps id 0 (the Java ids are >= 1, so the original never meets the
    collision); the post-condition check is a fixed-mode guard."""
    g = Graph.from_edges([(0, 1)])
    out, _ = lemma6_update(g, [[1, 0]], [1], [0], compat="original")
    assert out == [[1]]  # the corrupted original behaviour, documented as Q33


# ---------------------------------------------------------------------------
# order="sorted" is canonical for method="distributed" too
# ---------------------------------------------------------------------------


def test_sorted_distributed_is_independent_of_the_listing_order() -> None:
    g = of.create_2d_grid_graph(3, 3, order="sorted")
    a = of.solve(g, [1, 2], [8, 9], method="distributed", order="sorted")
    b = of.solve(g, [2, 1], [9, 8], method="distributed", order="sorted")
    assert a.schedule.positions == b.schedule.positions and a.makespan == 3
    rng = random.Random(3)
    g5 = of.create_2d_grid_graph(5, 5, order="sorted")
    for _ in range(60):
        k = rng.randint(2, 6)
        vs = rng.sample(range(1, 26), 2 * k)
        S, T = vs[:k], vs[k:]
        r1 = of.solve(g5, S, T, method="distributed", order="sorted")
        S2, T2 = S[:], T[:]
        rng.shuffle(S2)
        rng.shuffle(T2)
        r2 = of.solve(g5, S2, T2, method="distributed", order="sorted")
        assert r1.schedule.positions == r2.schedule.positions


# ---------------------------------------------------------------------------
# Single-column grids (Q31)
# ---------------------------------------------------------------------------


def test_single_column_grid() -> None:
    assert create_2d_grid_graph(4, 1, compat="original").adjacency() == {1: [], 2: [], 3: [], 4: []}
    for order in ("java", "sorted"):
        assert create_2d_grid_graph(4, 1, order=order).adjacency() == {1: [2], 2: [1, 3], 3: [2, 4], 4: [3]}
    assert create_2d_grid_graph(1, 4).adjacency() == create_2d_grid_graph(1, 4, compat="original").adjacency()
    r = of.solve(of.create_2d_grid_graph(3, 1), [(0, 0)], [(0, 2)])
    assert r.schedule.positions == [[1], [2], [3]]
    with pytest.raises(JavaArrayIndexOutOfBoundsException):
        of.solve(of.create_2d_grid_graph(3, 1, compat="original"), [(0, 0)], [(0, 2)], compat="original")
    rc, out, err = run_cli("run", "--random", "5x1", "--agents", "2")
    assert rc == 0 and "terminated             done" in out, err
    rc, out, _ = run_cli("run", "--random", "5x1", "--agents", "1", "--compat", "original", "--json")
    assert rc == 3 and "ArrayIndexOutOfBoundsException" in out


def test_maps_unchanged_by_the_single_column_fix() -> None:
    for mid in of.list_maps():
        spec = of.load_map(mid)
        for seed in (1, 2):
            a = spec.build_graph(seed=seed, compat="original")
            b = spec.build_graph(seed=seed, compat="original")
            assert a.adjacency() == b.adjacency()
        assert spec.build_graph(compat="fixed").adjacency() == \
            of.grid_with_holes(spec.rows, spec.cols, spec.hole_cells(compat="fixed"), compat="original").adjacency()


# ---------------------------------------------------------------------------
# Options, stages and other API edges
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("method", ["schedule5", "algorithm2"])
def test_max_steps_rejected_cleanly(method: str) -> None:
    with pytest.raises(ValueError, match="does not take option"):
        of.solve("paper-example", method=method, max_steps=100)
    rc, _, err = run_cli("run", "--map", "paper-example", "--method", method, "--max-steps", "100")
    assert rc == 2 and "max_steps" in err


def test_max_steps_accepted_where_supported() -> None:
    rc, out, _ = run_cli("run", "--map", "paper-example", "--max-steps", "3")
    assert rc == 0 and "step_cap" in out
    rc, out, _ = run_cli("run", "--map", "paper-example", "--method", "distributed", "--max-steps", "3")
    assert rc == 0 and "step_cap" in out


def test_bad_stage_is_invalid_input() -> None:
    spec = of.load_map("uiuc")
    for key in (9, -1, "nope"):
        with pytest.raises(KeyError):
            spec.stage(key)
    for key in ("9", "-1"):
        rc, _, err = run_cli("run", "--map", "uiuc", "--stage", key)
        assert rc == 2 and "no stage" in err


def test_fixed_mode_vertex_lookup_never_aliases() -> None:
    g = of.create_2d_grid_graph(4, 4)
    for start in ((5, 0), (-1, 1)):
        with pytest.raises(ValueError, match="no vertex"):
            of.solve(g, [start], [16])
    # compat="original" keeps the unchecked getId (issue Q9)
    assert of.solve(g, [(5, 0)], [16], compat="original").starts == [6]
    custom = Graph.from_edges([(1, 2), (2, 3)], coords={1: (0, 0), 2: (1, 0), 3: (2, 0)})
    assert of.solve(custom, [(0, 0)], [(2, 0)]).schedule.positions == [[1], [2], [3]]
    assert of.solve(custom, [(0, 0)], [3]).starts == [1]
    holes = of.grid_with_holes(3, 3, [(1, 1)])
    with pytest.raises(ValueError, match="no vertex"):
        of.solve(holes, [(1, 1)], [(2, 2)])


def test_distributed_max_steps_none_and_caps() -> None:
    r = of.solve("paper-example", method="distributed", max_steps=None)
    assert r.terminated == "done"
    assert of.solve("paper-example", method="distributed", max_steps=3).terminated == "step_cap"
    s = D.distributed_schedule([[1, 2], [3]], compat="original", max_steps=0)
    assert s.terminated == "plan_only" and s.positions == [[1, 3]]
    # no progress: agent 0 waits forever behind agent 1 (which requests itself, [2, 2] is a wait)
    s = D.distributed_schedule([[1, 2], [2, 2, 3]], compat="original", idle_limit=3)
    assert s.terminated == "no_progress" and len(s.positions) == 4


def test_distributed_entry_points_validate_endpoints() -> None:
    g = create_2d_grid_graph(3, 3)
    with pytest.raises(ValueError, match="starts must be distinct"):
        D.shortest_path_set(g, [1, 1], [9, 8], compat="fixed")
    with pytest.raises(ValueError, match="goals must be distinct"):
        D.shortest_path_set(g, [1, 2], [9, 9], compat="fixed")
    with pytest.raises(ValueError, match="starts must be distinct"):
        D.distributed_schedule([[1, 2, 5, 8], [1, 2, 3, 6, 9]], compat="fixed")
    with pytest.raises(ValueError, match="not reachable"):
        D.shortest_path_set(_disconnected(), [1], [4], compat="fixed")
    # the original keeps its behaviour (double occupation at t=0 is recorded, not refused)
    s = D.distributed_schedule([[1, 2, 5, 8], [1, 2, 3, 6, 9]], compat="original")
    assert s.meets()[0][:3] == [0, 0, 1]


def test_distributed_rejects_central_rule_sets() -> None:
    g, sets = of.random_grid_instance(4, 4, 10, seed=3)  # CDC'12 rules: 7 starts are also goals
    with pytest.raises(ValueError, match="CDC'13 rules"):
        of.solve(g, sets, method="distributed")
    g, sets = of.random_grid_instance(4, 4, 3, seed=3)
    if not set(sets.starts) & set(sets.goals):
        assert of.solve(g, sets, method="distributed").terminated == "done"
    g, sets = of.random_grid_instance(4, 4, 5, seed=3, variant="distributed")
    assert of.solve(g, sets, method="distributed").terminated == "done"


def test_summary_computes_the_distance_matrix_once(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: List[int] = []
    real = check.distance_matrix

    def counting(*a, **k):  # type: ignore[no-untyped-def]
        calls.append(1)
        return real(*a, **k)

    monkeypatch.setattr(check, "distance_matrix", counting)
    g, sets = of.random_grid_instance(12, 12, 40, seed=1)
    r = of.solve(g, sets)
    calls.clear()
    s = r.summary()
    assert len(calls) == 1
    assert s["optimal_total_distance"] == s["total_distance"] and s["distance_optimal"]
    assert r.report().ok and len(calls) == 1


# ---------------------------------------------------------------------------
# Branches the suite did not reach before (coverage)
# ---------------------------------------------------------------------------


def test_lemma6_fixed_input_validation() -> None:
    g = create_2d_grid_graph(2, 2)  # 1 2 / 3 4
    cases = [
        ([[1, 2]], [1, 3], [2, 4], "need one path per start"),
        ([[1, 2], []], [1, 3], [2, 4], "is empty"),
        ([[1, 4], [3, 4]], [1, 3], [4, 2], "not an edge"),
        ([[1, 2], [2, 4]], [1, 3], [2, 4], "must start at the starts"),
        ([[1, 2], [3, 1]], [1, 3], [2, 4], "must end at the goals"),
        ([[1, 2], [3, 4]], [1, 1], [2, 4], "starts must be distinct"),
    ]
    for paths, S, T, msg in cases:
        with pytest.raises(ValueError, match=msg):
            lemma6_update(g, paths, S, T, compat="fixed")
    # not a shortest path set: no standalone goal reaches a remaining start
    line = Graph.from_edges([(1, 2)])
    with pytest.raises(ValueError, match="not a shortest path set"):
        lemma6_update(line, [[1, 2], [2, 1]], [1, 2], [2, 1], compat="fixed")


def test_lemma6_fixed_rejects_non_shortest_path_sets() -> None:
    """Injected input that is not a shortest path set used to reach the internal post-condition
    (RuntimeError) in fixed mode: a non-simple path, or simple paths whose union has a directed
    cycle (Lemma 6 then shortcuts through the cycle and loses length). Fixed mode now rejects both
    up front with ValueError; original mode keeps the Java result."""
    g = create_2d_grid_graph(3, 3)  # 1 2 3 / 4 5 6 / 7 8 9
    non_simple = [[5, 2, 5, 4]]
    with pytest.raises(ValueError, match=r"path 0 is not a simple path \(vertex 5 appears twice\)"):
        order_injected_paths(g, non_simple, compat="fixed")
    with pytest.raises(ValueError, match="not a simple path"):
        lemma6_update(g, non_simple, [5], [4], compat="fixed")
    assert order_injected_paths(g, non_simple, compat="original").ordered_paths == [[5, 4]]

    cyclic = [[4, 7, 8], [7, 4, 5, 8, 9, 6], [5, 8, 9, 6, 3]]  # 4 -> 7 and 7 -> 4
    with pytest.raises(ValueError, match="directed cycle 4 -> 7 -> 4"):
        order_injected_paths(g, cyclic, compat="fixed")
    ps = order_injected_paths(g, cyclic, compat="original")
    assert sum(len(p) - 1 for p in ps.ordered_paths) == 9  # < 11: the length lost by the original
    # a longer cycle over three paths (each path simple, no pair of opposite edges)
    g4 = create_2d_grid_graph(4, 4)  # 1 2 3 4 / 5 6 7 8 / ...
    with pytest.raises(ValueError, match="directed cycle 1 -> 2 -> 6 -> 5 -> 1"):
        lemma6_update(g4, [[1, 2, 6], [6, 5], [5, 1]], [1, 6, 5], [6, 5, 1], compat="fixed")

    # random injected path sets: fixed mode either succeeds (exactly when the union is acyclic)
    # or raises ValueError, never the internal RuntimeError
    rng = random.Random(7)
    for _ in range(3000):
        r, c = rng.randint(1, 4), rng.randint(1, 4)
        gr = create_2d_grid_graph(r, c)
        starts = rng.sample(sorted(gr.coords), rng.randint(1, min(3, r * c)))
        paths = []
        for s in starts:
            p = [s]
            for _ in range(rng.randint(0, 5)):
                p.append(rng.choice(sorted(gr.neighbors(p[-1]))) if gr.neighbors(p[-1]) else p[-1])
            if len(p) > 1 and p[-1] == p[-2]:
                p.pop()
            paths.append(p)
        if len({p[-1] for p in paths}) != len(paths):
            continue
        try:
            out = order_injected_paths(gr, paths, compat="fixed").ordered_paths
        except ValueError:
            continue
        assert sum(map(len, out)) == sum(map(len, paths))


def test_hole_generator_stall_guard() -> None:
    """The stall guard of createGeneric2DGridGraphWithHoles (issue Q12) runs after many
    consecutive misses and lets a still-solvable draw continue."""

    class StubRandom:
        def __init__(self, misses: int) -> None:
            self.k = 0
            self.misses = misses
            self.tail = math_random_generator(5)

        def random(self) -> float:
            self.k += 1
            return 0.0 if self.k <= self.misses else self.tail.random()

    # first draw removes (0, 0); then 2 * 400 draws keep hitting the hole (0, 0)
    for compat in ("fixed", "original"):
        g = create_generic_2d_grid_graph_with_holes(5, 5, 0.2, StubRandom(800), compat)  # type: ignore[arg-type]
        assert len(g) == 20 and (0, 0) in g.removed_cells()


def test_hole_generator_stall_guard_raises(monkeypatch: pytest.MonkeyPatch) -> None:
    """If no vertex were removable the original would loop forever (Q12): the guard raises."""
    import optimal_formation.graph as G

    class Zero:
        def random(self) -> float:
            return 0.0  # always cell (0, 0): removed by the first draw, a hole afterwards

    monkeypatch.setattr(G, "_any_removable", lambda g, compat: False)
    with pytest.raises(ValueError, match="none is removable"):
        create_generic_2d_grid_graph_with_holes(3, 3, 0.5, Zero(), "fixed")  # type: ignore[arg-type]
    with pytest.raises(OriginalCodeHang, match="Graph.java:385"):
        create_generic_2d_grid_graph_with_holes(3, 3, 0.5, Zero(), "original")  # type: ignore[arg-type]


def test_lemma6_inconsistent_dag_edge(monkeypatch: pytest.MonkeyPatch) -> None:
    """Defensive branch: an edge the DAG does not have (Graph.java:107, Q14) is a ValueError in
    fixed mode; unreachable after the input validation, so the validation is bypassed here."""
    import optimal_formation.planning as P

    monkeypatch.setattr(P, "_validate_lemma6_input", lambda *a: None)
    monkeypatch.setattr(P, "bfs_stopper", lambda dg, head, ss: [head, 3, 9, 1])  # a path over non-edges
    g = create_2d_grid_graph(3, 3)
    with pytest.raises(ValueError, match="inconsistent DAG edge"):
        lemma6_update(g, [[1, 2, 3]], [1], [3], compat="fixed")
    with pytest.raises(JavaNullPointerException, match="Graph.java:107"):
        lemma6_update(g, [[1, 2, 3]], [1], [3], compat="original")


def test_legacy_fixed_step_cap_raises() -> None:
    g, sets = of.random_grid_instance(8, 8, 10, seed=1)
    with pytest.raises(ValueError, match="not finished after 2 steps") as ei:
        legacy_greedy(g, sets, compat="fixed", max_steps=2)
    assert ei.value.schedule.terminated == "step_cap"  # type: ignore[attr-defined]
    s = legacy_greedy(g, StartGoalSets(g, "central", "original"), compat="original", max_steps=2)
    assert s.terminated == "done"


def test_distributed_index_error_after_corruption() -> None:
    ds = D.DistributedSchedule([[1, 2], [3]], compat="original")
    ds.paths[0] = []  # only reachable from an already collided state in the original
    with pytest.raises(D.JavaIndexOutOfBoundsException):
        ds.step()


def test_schedule5_argument_checks() -> None:
    with pytest.raises(ValueError, match="empty"):
        schedule5_positions([[1], []])
    with pytest.raises(ValueError, match="compat"):
        schedule5([[1, 2]], compat="bogus")


def test_cli_remaining_paths() -> None:
    rc, _, err = run_cli("run", "--random", "4x4", "--agents", "3", "--holes", "150")
    assert rc == 2 and "--holes" in err
    rc, _, err = run_cli("run", "--random", "4x4")
    assert rc == 2 and "--agents" in err
    rc, out, _ = run_cli("run", "--map", "siebel-talbot", "--seed", "3")
    assert rc == 0 and out.startswith("map siebel-talbot, stage doTalToSie, seed 3")
    rc, out, _ = run_cli("run", "--random", "6x6", "--agents", "5", "--seed", "4", "--holes", "20")
    assert rc == 0 and out.startswith("random 6x6, 5 agents, seed 4")
    rc, out, _ = run_cli("run", "--random", "5x1", "--agents", "1", "--compat", "original")
    assert rc == 3 and out.startswith("the original code throws java.lang.ArrayIndexOutOfBoundsException")
    assert run_cli()[0] == 2


# ---------------------------------------------------------------------------
# Second review round (phase 5): input validation of the fixed schedulers, untested branches
# ---------------------------------------------------------------------------


def _path_graph(n: int) -> Graph:
    g = create_2d_grid_graph(1, n)  # ids 1..n in a row
    return g


def test_schedule5_fixed_rejects_paths_not_in_lemma6_order() -> None:
    """CDC'13 Fig. 3 with Q as drawn (a valid optimal Q, given as a plain list): the strict
    Schedule 5 runs robot 1 into robot 0 parked at 4. Fixed mode refuses it; Lemma 6 orders it."""
    q = [[3, 4], [1, 2, 3, 4, 5, 6]]
    with pytest.raises(ValueError, match="Lemma-6 order"):
        of.schedule(q, "schedule5")
    with pytest.raises(ValueError, match="Lemma-6 order"):
        schedule5(q)
    s = of.schedule(q, "schedule5", compat="original")  # the paper's schedule on the input as given
    assert s.meets() == [[4, 0, 1, 4]] and s.terminated == "done"
    ps = order_injected_paths(_path_graph(6), q)
    s = of.schedule(ps.ordered_paths, "schedule5")
    assert s.meets() == [] and s.head_ons() == [] and s.terminated == "done"
    assert of.schedule(ps, "schedule5").positions == s.positions


def test_schedule5_fixed_rejects_repeated_endpoints() -> None:
    for q in ([[1, 2], [1, 3]], [[1, 3], [2, 3]]):
        with pytest.raises(ValueError, match="distinct"):
            of.schedule(q, "schedule5")
    assert of.schedule([[1, 2], [1, 3]], "schedule5", compat="original").meets()  # meet at t = 0


def test_ordered_move_fixed_rejects_repeated_endpoints() -> None:
    with pytest.raises(ValueError, match="distinct"):
        ordered_move([[1, 2], [1, 3]], compat="fixed")  # duplicate start
    with pytest.raises(ValueError, match="distinct"):
        ordered_move([[1, 3], [2, 3]], compat="fixed")  # duplicate goal


def test_distributed_fixed_rejects_invalid_path_sets() -> None:
    """Fixed mode validates like ordered_move/algorithm2 instead of ending in a silent
    ``no_progress`` (the original keeps its behaviour)."""
    with pytest.raises(ValueError, match="directed cycle 1 -> 2 -> 1"):
        D.distributed_schedule([[1, 2], [2, 1]], compat="fixed")
    assert D.distributed_schedule([[1, 2], [2, 1]], compat="original").terminated == "no_progress"
    with pytest.raises(ValueError, match="not simple"):
        D.distributed_schedule([[1, 2, 1, 2]], compat="fixed")
    with pytest.raises(ValueError, match="not simple"):
        of.schedule([[1, 2, 5, 4, 1, 2, 3]], "distributed")
    with pytest.raises(ValueError, match="directed cycle"):
        D.distributed_schedule([[1, 2, 3], [3, 2]], compat="fixed")


def test_distributed_fixed_raises_on_the_first_step_without_progress(monkeypatch: pytest.MonkeyPatch) -> None:
    """With the input checks bypassed, a stall raises ``ValueError`` (partial schedule attached)
    at the first idle step instead of running ``idle_limit`` steps."""
    monkeypatch.setattr(D, "_validate_paths", lambda paths: None)
    with pytest.raises(ValueError, match="no agent can move at t=1") as ei:
        D.distributed_schedule([[1, 2], [2, 1]], compat="fixed")
    sched = ei.value.schedule  # type: ignore[attr-defined]
    assert sched.terminated == "no_progress" and sched.positions == [[1, 2], [1, 2]]


def test_distributed_goal_map_follows_goal_switches() -> None:
    """``goal_map`` (goalVertexMap, display only) tracks the goals after a switch."""
    for compat in ("original", "fixed"):
        ds = D.DistributedSchedule([[3], [9, 4], [2, 3, 4, 5]], compat=compat)  # bug_distributed_double_grant
        res = ds.run()
        assert res.swaps
        assert ds.goal_map == {i: p[-1] for i, p in enumerate(res.final_paths)}
        assert ds.goal_map != {i: p[-1] for i, p in enumerate(res.paths)}


def test_apsp_duplicate_target_keeps_the_last_index() -> None:
    """``HashMap.put`` keeps the last column of a repeated target (CS FCS:3424-3426)."""
    from optimal_formation.bfs import compute_all_pairs_shortest_paths as apsp

    g = _path_graph(3)
    assert apsp(g, [1, 1], [1, 1], compat="original") == [[None, [1]], [None, [1]]]
    with pytest.raises(JavaArrayIndexOutOfBoundsException, match=r"\|T\| > \|S\|"):
        apsp(g, [1], [1, 1], compat="original")


def test_legacy_greedy_needs_coordinates() -> None:
    for g, S, T in ((Graph.from_edges([], {1: None}), [1], [1]), (Graph.from_edges([(1, 2), (2, 3)]), [1], [3])):
        for compat in ("original", "fixed"):
            with pytest.raises(ValueError, match="coordinates") as ei:
                of.solve(g, S, T, method="legacy_greedy", compat=compat)
            assert not isinstance(ei.value, TypeError)


def test_hopeless_random_request_fails_at_once() -> None:
    """More pairs than can ever fit: the certain hang (Q11) is reported before the draws spin.
    Feasible requests draw exactly as before (checked against a plain add_random loop)."""
    with pytest.raises(OriginalCodeHang, match=r"800 start/goal pairs requested but at most 4 fit \(0 placed\)"):
        of.random_grid_instance(2, 2, 800, seed=1, variant="distributed", compat="original")
    with pytest.raises(ValueError, match="at most 4 fit"):
        of.random_grid_instance(2, 2, 800, seed=1, variant="distributed")
    # 60 x 80, 60% holes, 800 agents: the distributed pairs run out after ~650 (was 7 s of draws)
    with pytest.raises(OriginalCodeHang, match=r"at most 799 fit \(645 placed\)"):
        of.random_grid_instance(60, 80, 800, holes=True, hole_fraction=0.6, seed=1, variant="distributed",
                                compat="original")
    rng = random.Random(9)
    for k in range(150):
        rows, cols, variant = rng.randint(2, 6), rng.randint(2, 6), rng.choice(["central", "distributed"])
        compat, n = rng.choice(["original", "fixed"]), rng.randint(1, 40)
        try:
            g, sets = of.random_grid_instance(rows, cols, n, seed=k, variant=variant, compat=compat)
            new: object = (sets.starts, sets.goals)
        except ValueError:  # OriginalCodeHang is not a ValueError
            new = "error"
        except OriginalCodeHang:
            new = "error"
        rand = math_random_generator(k)
        ref = StartGoalSets(create_2d_grid_graph(rows, cols, "java", compat), variant, compat)
        try:
            for _ in range(n):
                ref.add_random(rand, rows, cols)
            old: object = (ref.starts, ref.goals)
        except (ValueError, OriginalCodeHang):
            old = "error"
        assert new == old, (k, rows, cols, n, variant, compat)


# ---------------------------------------------------------------------------
# Later review findings: verdict boundaries, rare paths, test infrastructure
# ---------------------------------------------------------------------------


def test_ordered_move_original_stalls_without_collision_on_a_non_lemma6_order() -> None:
    """The identity "fixed == original" holds when the original ends ``done`` without a collision,
    not whenever it has no collision: a finished higher-priority robot on a later robot's path
    blocks it forever in the original (no meet), while the fixed version hands off (Q1)."""
    g = Graph.from_edges([(1, 2), (2, 3), (3, 4)])
    q = [[3], [1, 2, 3, 4]]  # distance-optimal (total 3), but not a Lemma-6 order
    assert of.optimal_total_distance(g, [3, 1], [3, 4]) == sum(len(p) - 1 for p in q)
    orig = ordered_move(q, compat="original")
    assert (orig.terminated, orig.meets(), orig.head_ons()) == ("no_progress", [], [])
    assert orig.positions[:3] == [[3, 1], [3, 2], [3, 2]]
    fixed = ordered_move(q)
    assert fixed.terminated == "done" and fixed.positions == [[3, 1], [4, 2], [4, 3]]
    assert fixed.events == [{"t": 1, "handoff": [1, 0], "vertex": 3}]
    # in a Lemma-6 order the original finishes and the two agree
    ordered = order_injected_paths(g, q).ordered_paths
    assert ordered_move(ordered, compat="original").positions == ordered_move(ordered).positions


def test_within_bound_on_the_empty_instance() -> None:
    """n = 0: Theorem 8 is vacuous; report() and summary() agree (both True)."""
    r = of.solve(create_2d_grid_graph(3, 3), [], [])
    assert r.bound == 0 and r.summary()["within_bound"] is True
    rep = r.report()
    assert rep.within_bound is True and rep.ok


def test_summary_verdicts_on_their_boundaries() -> None:
    g = create_2d_grid_graph(1, 3)
    tight = of.solve(g, [1], [3]).summary()  # makespan == n + l - 1 == 2
    assert (tight["makespan"], tight["n_plus_ell_minus_1"], tight["within_bound"]) == (2, 2, True)
    assert tight["distance_optimal"] is True
    capped = of.solve(g, [1], [3], max_steps=2).summary()  # goals reached, but not "done"
    assert (capped["terminated"], capped["goals_reached"]) == ("step_cap", True)
    assert capped["total_distance"] == capped["optimal_total_distance"] == 2
    assert capped["distance_optimal"] is False


def test_legacy_reports_do_not_check_goals() -> None:
    """legacy_greedy is not a matching: report() and Schedule.check() leave the goals (and the
    optimum) out. On this instance the robots end on the goal set, but not at the ends of their
    initial greedy paths, with more than the optimal total distance."""
    g, sets = of.random_grid_instance(6, 6, 8, seed=1)
    r = of.solve(g, sets, method="legacy_greedy")
    assert r.terminated == "done" and r.total_distance > r.optimal_total_distance
    rep = r.report()
    assert rep.optimal_distance is None and rep.goals_reached and rep.ok
    s = r.schedule
    assert sorted(p[-1] for p in s.paths) != sorted(s.positions[-1])
    assert s.check().goals_reached is True


def test_schedule5_fixed_refuses_a_head_on_only_collision() -> None:
    """The strict schedule of [[1, 2, 3], [3, 2]] has a head-on swap at t = 2 and no meet."""
    assert check.find_meets(schedule5_positions([[1, 2, 3], [3, 2]])) == []
    with pytest.raises(ValueError, match="t=2"):
        schedule5([[1, 2, 3], [3, 2]])


def test_original_render_on_a_generic_graph_with_one_vertex() -> None:
    """Q32 boundary: render throws only on an empty generic graph, not on one with one vertex."""
    from optimal_formation._java import JavaRandom

    g = create_generic_2d_grid_graph_with_holes(1, 2, 0.5, JavaRandom(1), compat="original")
    assert g.generic and len(g) == 1
    v = next(iter(g.vertex_ids()))
    s = ordered_move([[v]], compat="original", graph=g)
    assert s.terminated == "done"
    for method in ("ordered_move", "distributed"):
        assert of.solve(g, [v], [v], method=method, compat="original").terminated == "done"


def test_graph_copy_keeps_edge_counts() -> None:
    g = Graph.from_edges([(1, 2), (2, 3)])
    g.add_directed_edge(1, 2)  # a multi-edge: count 2
    h = g.copy()
    for x in (g, h):
        x.decrement_edge_count(1, 2)
        assert 2 in x.neighbors(1)
        x.decrement_edge_count(1, 2)
        assert 2 not in x.neighbors(1)
        with pytest.raises(JavaNullPointerException):
            x.decrement_edge_count(1, 2)
    assert g.adjacency() == h.adjacency()


def test_java_hashmap_small_initial_capacity() -> None:
    """``new HashMap<>(0)`` / ``(1)``: tableSizeFor gives 1; the first put resizes to 2 (values
    from JDK 17)."""
    from optimal_formation._java import JavaHashMap, _table_size_for

    assert [_table_size_for(c) for c in (0, 1, 2, 3, 16, 17, 2 ** 31 - 1)] == [1, 1, 2, 4, 16, 32, 2 ** 30]
    for cap in (0, 1):
        m = JavaHashMap("int", cap)
        m.put(5, 1)
        assert m.capacity == 2
        m.put(6, 1)
        assert m.capacity == 4 and list(m.keys()) == [5, 6]


def test_java_bridge_build_failure_is_not_a_skip(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """With a javac present, a failing original/java/build.sh raises JavaBuildError, which
    live_or_skip lets through (a test failure); only a missing JDK is a skip."""
    import java_bridge as jb

    failing = tmp_path / "build.sh"
    failing.write_text("echo 'Live.java:1: error: class, interface, enum, or record expected' >&2; exit 1\n")
    fake_javac = tmp_path / "javac"
    fake_javac.write_text("#!/bin/sh\nexit 0\n")
    fake_javac.chmod(0o755)
    monkeypatch.setattr(jb, "BUILD_SH", failing)
    monkeypatch.setattr(jb, "_stale", lambda: True)
    monkeypatch.setattr(jb, "find_java", lambda: str(fake_javac))
    monkeypatch.setattr(jb, "find_javac", lambda java=None: str(fake_javac))
    with pytest.raises(jb.JavaBuildError, match="error: class"):
        jb.ensure_built()
    with pytest.raises(jb.JavaBuildError):
        jb.live_or_skip({"variant": "central"})
    monkeypatch.setattr(jb, "find_javac", lambda java=None: None)
    with pytest.raises(jb.JavaUnavailable):
        jb.ensure_built()
    with pytest.raises(pytest.skip.Exception):
        jb.live_or_skip({"variant": "central"})


# ---------------------------------------------------------------------------
# Documentation: every issue / erratum id cited in the code is defined in docs/notes
# ---------------------------------------------------------------------------


def test_cited_issue_ids_are_documented() -> None:
    issues = (ROOT / "docs" / "notes" / "original-code-issues.md").read_text(encoding="utf-8")
    errata = (ROOT / "docs" / "notes" / "paper-errata.md").read_text(encoding="utf-8")
    assert (ROOT / "docs" / "notes" / "reconstruction.md").is_file()
    assert (ROOT / "README.md").is_file() and (ROOT / "LICENSE").is_file()
    defined_q = set(re.findall(r"^### (Q\d+)\b", issues, re.M))
    defined_p = set(re.findall(r"^### (P\d+)\b", errata, re.M))
    assert {"Q%d" % k for k in range(1, 34)} <= defined_q
    assert {"P%d" % k for k in range(1, 12)} <= defined_p
    cited_q, cited_p = set(), set()
    for p in list((ROOT / "optimal_formation").rglob("*.py")) + list((ROOT / "tests").glob("*.py")) + \
            list((ROOT / "docs").rglob("*.md")):
        text = p.read_text(encoding="utf-8")
        cited_q |= set(re.findall(r"\b(?:issues?|Issue) (Q\d+)", text))
        cited_p |= set(re.findall(r"\b(?:erratum|Erratum|errata) (P\d+)", text))
    assert cited_q <= defined_q, sorted(cited_q - defined_q)
    assert cited_p <= defined_p, sorted(cited_p - defined_p)
