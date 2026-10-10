"""Golden tests for the CDC'13 distributed schedule (``optimal_formation.schedulers.distributed``).

Every distributed record in ``tests/fixtures/golden`` (recorded from the original Java code under
the reference configuration, see that directory's README) is replayed in Python:

* ``compat="original"`` must reproduce the record exactly: graph, accepted pairs and rejected
  attempts, Algorithm 1 plan (S, T, distance matrix and path checksums, matching, matched
  paths), every step, every event (goal switches, ``forwardRequestMap`` and
  ``forwardMovableSet`` in Java iteration order, ``sysInfo`` lines), the run log and the
  code's ``moves`` counter -- including the double-grant collisions (issue Q2).
* ``compat="fixed"`` must be collision-free, and identical to the record whenever the record
  has no collision.

Live differential tests (fresh seeds through ``tests/java_bridge.py``) run when a JDK is
available.
"""
from __future__ import annotations

import hashlib
import json
import random
from collections import deque
from pathlib import Path as FsPath
from typing import Any, Dict, List, Optional, Sequence

import pytest

from optimal_formation import check
from optimal_formation._java import OriginalCodeHang
from optimal_formation.graph import Graph, StartGoalSets, create_2d_grid_graph, random_grid_instance
from optimal_formation.schedulers.distributed import (
    DistributedResult,
    create_grid_system,
    distributed_schedule,
    shortest_path_set,
)

GOLDEN = FsPath(__file__).resolve().parent / "fixtures" / "golden"


def _load_distributed() -> List[Dict[str, Any]]:
    out = []
    for f in sorted(GOLDEN.glob("*.json")):
        if f.name == "INDEX.json":
            continue
        rec = json.loads(f.read_text())
        # the edge_* records (degenerate inputs, exceptions) are compared field by field in
        # tests/test_differential.py::test_edge_case_goldens
        if rec["meta"]["variant"] == "distributed" and not rec["meta"]["name"].startswith("edge_"):
            out.append(rec)
    return out


RECORDS = _load_distributed()
IDS = [r["meta"]["name"] for r in RECORDS]


def sha256(value: Any) -> str:
    return hashlib.sha256(json.dumps(value, separators=(",", ":")).encode()).hexdigest()


# ---------------------------------------------------------------------------
# Replaying a request (mirror of original/java/harness/src/harness/DistributedRun.java)
# ---------------------------------------------------------------------------


class Replay:
    def __init__(self, request: Dict[str, Any], compat: str, order: str = "java") -> None:
        self.request = request
        self.compat = compat
        self.order = order
        self.tiebreak = request.get("tiebreak", "hungarian")
        self.names: Optional[Dict[str, int]] = None
        self.setup = None
        self.schedule_paths: Optional[List[List[int]]] = None
        self.paths: List[List[int]] = []
        self.graph: Graph
        self.sets: StartGoalSets
        self.plan: Optional[Dict[str, Any]] = None
        builder = request.get("builder")
        if builder is not None:
            assert builder["call"] == "createGridSystem"
            self.setup = create_grid_system(builder.get("rows", 21), builder.get("cols", 21), builder.get("n", 30),
                                            grid=builder.get("grid", True), seed=request.get("seed"),
                                            compat=compat, order=order, tiebreak=self.tiebreak)
            self.graph = self.setup.graph
            self.sets = self.setup.sets
            self.paths = self.setup.paths
        else:
            self._generic()
        self.result: DistributedResult = distributed_schedule(
            self.paths, compat=compat, order=order,
            max_steps=request.get("max_steps", 10000), idle_limit=request.get("idle_limit", 50))

    def _build_graph(self, g: Dict[str, Any]) -> Graph:
        if "vertices" in g:  # HarnessAccess.customGraph: rows=1, columns=n, id = 1 + index
            names = g["vertices"]
            self.names = {name: k for k, name in enumerate(names)}
            gr = Graph(1, len(names), self.order)
            gr.generic = False  # HarnessAccess.customGraph leaves Graph.generic false
            for k in range(len(names)):
                gr.add_vertex(k + 1, (k, 0))
            for a, b in g["edges"]:
                gr.add_undirected_edge(self.names[a] + 1, self.names[b] + 1)
            return gr
        assert "holes" not in g
        gr = create_2d_grid_graph(g["rows"], g["cols"], self.order, self.compat)
        for x, y in g.get("removed", []):
            gr.remove_vertex_rc(y, x)
        if g.get("removed"):
            gr.generic = True  # DistributedRun.java:115
        return gr

    def _vertex(self, o: Any) -> int:
        if self.names is not None:
            return self.names[o] + 1
        return self.graph.get_id(o[0], o[1])

    def _generic(self) -> None:
        req = self.request
        self.graph = self._build_graph(req["graph"])
        self.sets = StartGoalSets(self.graph, "distributed", self.compat)
        injected = None
        if req.get("paths") is not None:
            injected = [[self._vertex(v) for v in p] for p in req["paths"]]
            if req.get("pairs") is None:
                for p in injected:
                    self.sets.add_ids(p[0], p[-1])
        for pair in req.get("pairs") or []:
            if self.names is not None:
                self.sets.add_ids(self.names[pair[0]] + 1, self.names[pair[1]] + 1)
            else:
                self.sets.add(*pair)
        assert not req.get("random_pairs")
        if injected is not None:
            assert len(injected) == len(self.sets.goals)
            self.paths = injected
            self.schedule_paths = injected
        else:
            self.setup = shortest_path_set(self.graph, self.sets.starts, self.sets.goals, self.compat, self.tiebreak)
            self.paths = self.setup.paths


def collisions(steps: Sequence[Sequence[int]]) -> List[tuple]:
    """Independent check: meets (two agents on one vertex) and head-on swaps."""
    bad = []
    for t, pos in enumerate(steps):
        seen: Dict[int, int] = {}
        for i, v in enumerate(pos):
            if v in seen:
                bad.append(("meet", t, seen[v], i, v))
            seen[v] = i
        if t > 0:
            prev = steps[t - 1]
            where = {v: i for i, v in enumerate(prev)}
            for i, (a, b) in enumerate(zip(prev, pos)):
                j = where.get(b)
                if a != b and j is not None and j != i and pos[j] == a:
                    bad.append(("head_on", t, i, j))
    return bad


def unit_moves_ok(graph: Graph, steps: Sequence[Sequence[int]]) -> bool:
    for t in range(1, len(steps)):
        for a, b in zip(steps[t - 1], steps[t]):
            if a != b and b not in graph.neighbors(a):
                return False
    return True


def ell(graph: Graph, starts: Sequence[int], goals: Sequence[int]) -> int:
    goal_set = set(goals)
    best = 0
    for s in starts:
        dist = {s: 0}
        q = deque([s])
        while q:
            v = q.popleft()
            for w in graph.neighbors(v):
                if w not in dist:
                    dist[w] = dist[v] + 1
                    q.append(w)
        best = max(best, max(dist[g] for g in goal_set))
    return best


# ---------------------------------------------------------------------------
# compat="original" == golden
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("rec", RECORDS, ids=IDS)
def test_original_reproduces_golden(rec: Dict[str, Any]) -> None:
    rp = Replay(rec["request"], "original")
    leg = rec["legs"][0]
    assert rec["exception"] is None

    # graph
    g = rec["graph"]
    if g["kind"] == "grid":
        assert [list(c) for c in rp.graph.removed_cells()] == g["removed"]
    assert len(rp.graph) == g["num_vertices"]
    if "adjacency" in g:
        assert [[k, list(v)] for k, v in rp.graph.adjacency().items()] == g["adjacency"]

    # instance
    assert [[s, t] for s, t in zip(rp.sets.starts, rp.sets.goals)] == leg["instance"]["pairs"]
    assert rp.sets.rejected == leg["instance"]["rejected_attempts"]

    # plan (Algorithm 1, getShortestPathSet)
    plan = leg["plan"]
    if plan is None:
        assert rp.setup is None
        assert rp.schedule_paths == leg["schedule_paths"]
    else:
        st = rp.setup
        assert st.starts == plan["S"] and st.goals == plan["T"]
        dist = [[-1 if p is None else len(p) - 1 for p in row] for row in st.pss]
        assert sha256(dist) == plan["dist_sha256"]
        assert sha256(st.pss) == plan["pss_sha256"]
        if "dist" in plan:
            assert dist == plan["dist"]
        assert st.matching == plan["matching"]
        if "matched_paths" in plan:
            assert st.paths == plan["matched_paths"]
        else:
            assert sha256(st.paths) == plan["matched_paths_sha256"]
        assert st.total_length == plan["total_length"]

    # execution
    res = rp.result
    assert res.steps == leg["steps"]
    assert res.events == leg["events"]
    assert res.log == leg["log"]
    m = leg["metrics"]
    assert res.terminated == m["terminated"]
    assert res.moves == m["fcs_moves"]
    assert res.makespan == m["makespan"]
    assert res.total_moves == m["total_unit_moves"]
    meets = [b for b in collisions(res.steps) if b[0] == "meet"]
    assert len(meets) == m["meets"]
    assert unit_moves_ok(rp.graph, res.steps)
    # the recorder's own verdicts (Recorder.java:522-524), recomputed with the package checker
    rep = check.check_schedule(rp.graph, res.steps, rp.sets.starts, rp.sets.goals, optimal=False)
    if res.terminated != "done":
        assert m["within_bound"] is None and m["distance_optimal_execution"] is None
    else:
        # n = 0: the recorder applies n + l - 1 literally (0 <= -1), our checker calls it vacuous
        assert m["within_bound"] == (rep.within_bound if rep.n else rep.makespan <= rep.ell - 1)
        assert m["distance_optimal_execution"] == (rep.total_distance == sum(len(p) - 1 for p in rp.paths))


# ---------------------------------------------------------------------------
# compat="fixed": collision-free, identical where the original is valid
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("rec", RECORDS, ids=IDS)
def test_fixed_collision_free_and_identical_where_valid(rec: Dict[str, Any]) -> None:
    rp = Replay(rec["request"], "fixed")
    leg = rec["legs"][0]
    res = rp.result
    assert res.terminated == "done"
    assert collisions(res.steps) == []
    assert unit_moves_ok(rp.graph, res.steps)
    # every agent ends on a distinct goal, total distance preserved (switches keep the total)
    assert sorted(res.steps[-1]) == sorted(rp.sets.goals)
    assert res.total_moves == sum(len(p) - 1 for p in rp.paths)
    if leg["metrics"]["meets"] == 0 and leg["metrics"]["head_on"] == 0:
        assert res.steps == leg["steps"]
        assert res.events == leg["events"]
        assert res.log == leg["log"]
        assert res.moves == leg["metrics"]["fcs_moves"]


def test_double_grant_scenarios_present() -> None:
    """The golden set contains the Q2 double-grant collisions the original must reproduce."""
    with_meets = {r["meta"]["name"] for r in RECORDS if r["legs"][0]["metrics"]["meets"]}
    assert {"bug_distributed_double_grant_2x5", "bug_distributed_random_holes_n150_s4"} <= with_meets


def test_double_grant_minimal_repro() -> None:
    """Issue Q2: 2x5 grid, agent 0 parked at (2,0), agent 1 -> (3,0), agent 2
    (1,0)->(4,0). Original: agents 0 and 1 both enter (3,0) at t=1; fixed: agent 0 waits."""
    g = create_2d_grid_graph(2, 5)
    v = lambda x, y: g.get_id(x, y)  # noqa: E731
    paths = [[v(2, 0)], [v(3, 1), v(3, 0)], [v(1, 0), v(2, 0), v(3, 0), v(4, 0)]]
    orig = distributed_schedule(paths, compat="original")
    assert orig.steps[1][0] == orig.steps[1][1] == v(3, 0)
    assert orig.events[0]["movers"] == [0, 1]
    fixed = distributed_schedule(paths, compat="fixed")
    assert collisions(fixed.steps) == []
    assert fixed.steps[1] == [v(2, 0), v(3, 0), v(1, 0)]
    assert fixed.events[0]["movers"] == [1]
    # t=2: agent 0 asks for (3,0), where agent 1 is parked -> lazy switch, both move
    assert fixed.steps[2] == [v(3, 0), v(4, 0), v(2, 0)]
    assert fixed.swaps == [(1, 2, 0), (2, 0, 1)]


def test_tiebreak_java_vs_sorted() -> None:
    """agentSet tie-break (issue Q6): among agents 3 and 17 the Java HashSet<Integer> order
    picks 17 (bucket 1 before bucket 3); order="sorted" picks the lower index."""
    g = create_2d_grid_graph(3, 25)
    v = lambda x, y: g.get_id(x, y)  # noqa: E731
    paths: List[List[int]] = [[v(x, 0)] for x in (4, 5, 6)] + [[v(1, 0), v(1, 1), v(1, 2)]]
    paths += [[v(x, 0)] for x in range(7, 20)] + [[v(0, 1), v(1, 1), v(2, 1)]]
    assert len(paths) == 18
    java = distributed_schedule(paths, compat="original")
    assert java.events[0]["movers"] == [17]
    srt = distributed_schedule(paths, compat="fixed", order="sorted")
    assert srt.events[0]["movers"] == [3]
    assert collisions(srt.steps) == []


# ---------------------------------------------------------------------------
# Randomized: fixed vs original on many seeds (no JDK needed)
# ---------------------------------------------------------------------------


def _random_instance(rng: random.Random):
    rows, cols = rng.randint(3, 10), rng.randint(3, 10)
    holes = rng.random() < 0.5
    cells = rows * cols - (int(rows * cols * 0.2) if holes else 0)
    n = rng.randint(1, max(1, cells // 2 - 1))
    return rows, cols, n, holes, rng.randint(1, 10 ** 6)


def test_fixed_equals_original_unless_collision_random() -> None:
    rng = random.Random(20131210)
    n_coll = n_hang = 0
    for _ in range(250):
        rows, cols, n, holes, seed = _random_instance(rng)
        if rows != cols:  # original draws x from rows, y from cols (Q7); keep instances identical
            cols = rows
        try:
            st = create_grid_system(rows, cols, n, grid=not holes, seed=seed, compat="original")
        except OriginalCodeHang:  # hang guard of the generator (Q11) on very dense instances
            n_hang += 1
            continue
        orig = distributed_schedule(st.paths, compat="original")
        fixed = distributed_schedule(st.paths, compat="fixed")
        assert fixed.terminated == "done"
        assert collisions(fixed.steps) == []
        assert unit_moves_ok(st.graph, fixed.steps)
        assert sorted(fixed.steps[-1]) == sorted(st.goals)
        assert fixed.total_moves == st.total_length
        if collisions(orig.steps):
            n_coll += 1
        else:
            assert orig.steps == fixed.steps
            assert orig.events == fixed.events
            assert orig.log == fixed.log
    assert n_coll > 0  # dense instances do trigger the original's double grant
    assert n_hang <= 40  # 31 of the 250 instances hit the Q11 guard; most are still compared


def test_sorted_order_collision_free_random() -> None:
    rng = random.Random(7)
    for _ in range(100):
        rows, cols, n, holes, seed = _random_instance(rng)
        try:
            g, sets = random_grid_instance(rows, cols, n, holes=holes, seed=seed, variant="distributed",
                                           compat="fixed", order="sorted")
        except ValueError:
            continue
        st = shortest_path_set(g, sets.starts, sets.goals, "fixed", "lexmin")
        res = distributed_schedule(st.paths, compat="fixed", order="sorted")
        assert res.terminated == "done"
        assert collisions(res.steps) == []
        assert unit_moves_ok(g, res.steps)
        assert sorted(res.steps[-1]) == sorted(st.goals)
        # empirical (not proven for the lazy switch): within n + l - 1
        assert res.makespan <= n + ell(g, sets.starts, sets.goals) - 1


def test_first_tick_is_not_a_step() -> None:
    """DS/FCS:48-52: tick 1 only plans; ``moves`` counts time steps; all-done start logs 0."""
    res = distributed_schedule([[1, 2], [3]], compat="original")
    assert res.log == ["Updating targets for agents to achieve distance optimality.", "Total number of steps: 1"]
    assert res.moves == 1 and len(res.steps) == 2
    done = distributed_schedule([[1], [3]], compat="original")
    assert done.log == ["Total number of steps: 0"] and done.steps == [[1, 3]] and done.events == []


# ---------------------------------------------------------------------------
# Live differential (needs a JDK; skipped otherwise)
# ---------------------------------------------------------------------------


@pytest.mark.java
def test_live_random_seeds_match_java() -> None:
    from java_bridge import live_or_skip

    reqs = []
    for seed, (n, grid) in enumerate([(20, True), (60, False), (100, True), (120, False), (40, False),
                                      (150, True)], start=101):
        reqs.append({"name": "live_ds_%d" % seed, "variant": "distributed", "seed": seed,
                     "builder": {"call": "createGridSystem", "rows": 21, "cols": 21, "n": n, "grid": grid}})
    reqs.append({"name": "live_ds_small", "variant": "distributed", "seed": 5, "tiebreak": "lexmin",
                 "graph": {"rows": 6, "cols": 6},
                 "pairs": [[0, 0, 5, 5], [1, 0, 4, 5], [2, 0, 3, 5], [5, 0, 0, 5]]})
    recs = live_or_skip(reqs)
    for req, rec in zip(reqs, recs):
        rp = Replay(req, "original")
        leg = rec["legs"][0]
        assert rp.result.steps == leg["steps"], req["name"]
        assert rp.result.events == leg["events"], req["name"]
        assert rp.result.log == leg["log"], req["name"]
