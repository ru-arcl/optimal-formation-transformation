"""Golden tests for the centralized port: planning (Algorithm 1 + Lemma 6), ``ordered_move`` and
the legacy ``planPaths`` + ``move()`` pipeline against the recorded runs of the original Java code.

Every central record in ``tests/fixtures/golden/`` (see its README for the format) is replayed from
its ``request`` with the Python package:

* ``compat="original"`` must reproduce the record exactly: the instance (accepted pairs), the
  matcher input orders ``S``/``T``, all-pairs BFS paths (sha256), the matching and matched paths,
  every Lemma-6 iteration (standalone-goal order, branch, extracted path), the ordered paths,
  every step of the schedule, the log lines, the legacy goal-change events, the collision checks
  and metrics, and the exception (class, step, and the source line of its top frame);
* ``compat="fixed"`` must give the same plan, and the same schedule wherever the original run
  has no meet / head-on and terminates; on the bug records it must be collision-free and still
  distance-optimal (total unit moves = the optimal total distance computed by
  :mod:`optimal_formation.check`, independent of the planner). Legacy runs that end in the
  original's NullPointerException or livelock raise ``ValueError`` in fixed mode.

The distributed records are used here only for their *planning* part (the CDC'13 copy of
Algorithm 1, ``plan(variant="distributed")``); their schedules belong to the distributed tests.

The ``java``-marked tests replay fresh requests on the live Java code (tests/java_bridge.py) and
compare with the Python port the same way; they skip without a JDK.
"""
from __future__ import annotations

import hashlib
import json
import re
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import pytest

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT), str(ROOT / "tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from optimal_formation import check, maps  # noqa: E402
from optimal_formation._java import OriginalCodeError, math_random_generator  # noqa: E402
from optimal_formation.graph import (  # noqa: E402
    Graph,
    StartGoalSets,
    create_2d_grid_graph,
    create_example_generic_2d_grid_graph,
    create_generic_2d_grid_graph_with_band_holes,
    create_generic_2d_grid_graph_with_holes,
    random_grid_instance,
)
from optimal_formation.planning import PathSet, order_injected_paths, plan  # noqa: E402
from optimal_formation.schedulers.common import Schedule  # noqa: E402
from optimal_formation.schedulers.legacy import legacy_greedy  # noqa: E402
from optimal_formation.schedulers.ordered_move import ordered_move  # noqa: E402

GOLDEN_DIR = ROOT / "tests" / "fixtures" / "golden"
DEFAULT_MAX_STEPS = 10000  # Recorder.DEFAULT_MAX_STEPS
DEFAULT_IDLE_LIMIT = 50    # Recorder.NO_PROGRESS_LIMIT


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------


def golden_names(variant: Optional[str] = None) -> List[str]:
    """Golden names (of one variant). Records whose original run throws while building the
    scenario (phase ``setup``) are left out: they have no leg to replay and are compared in
    tests/test_differential.py::test_edge_case_goldens."""
    out = []
    for p in sorted(GOLDEN_DIR.glob("*.json")):
        if p.name == "INDEX.json":
            continue
        rec = load_golden(p.stem)
        if (rec.get("exception") or {}).get("phase") == "setup":
            continue
        if variant is None or rec["meta"]["variant"] == variant:
            out.append(p.stem)
    return out


@lru_cache(maxsize=None)
def load_golden(name: str) -> Dict[str, Any]:
    with (GOLDEN_DIR / (name + ".json")).open(encoding="utf-8") as fh:
        return json.load(fh)


def sha(v: Any) -> str:
    """``Json.sha256`` of the recorder: sha256 of the compact JSON text."""
    return hashlib.sha256(json.dumps(v, separators=(",", ":")).encode("utf-8")).hexdigest()


# ---------------------------------------------------------------------------
# Request -> Python inputs (mirrors original/java/harness/src/harness/CentralRun.java and
# DistributedRun.java; the instance itself is always generated as the original does)
# ---------------------------------------------------------------------------


@dataclass
class LegInput:
    name: str
    sets: StartGoalSets
    injected: Optional[List[List[int]]] = None  # request "paths" (vertex ids)


@lru_cache(maxsize=None)
def _stage_index() -> Dict[str, Tuple[str, int]]:
    idx = {}
    for mid, spec in maps.load_all().items():
        if mid.endswith("-video"):
            continue
        for k, st in enumerate(spec.stages):
            idx.setdefault(st.name, (mid, k))
    return idx


def map_stage(method: str) -> maps.Stage:
    mid, k = _stage_index()[method]
    return maps.load_map(mid).stages[k]


def _custom_graph(spec: Dict[str, Any]) -> Tuple[Graph, Dict[str, int]]:
    """``HarnessAccess.customGraph``: vertex k gets id k+1 at (k, 0); rows = 1, cols = n; each
    edge added as a->b then b->a in request order."""
    names = {str(v): k for k, v in enumerate(spec["vertices"])}
    n = len(names)
    coords = {k + 1: (k, 0) for k in range(n)}
    edges = [(names[str(a)] + 1, names[str(b)] + 1) for a, b in spec["edges"]]
    g = Graph.from_edges(edges, coords=coords)
    g.rows, g.cols = 1, n
    g.generic = False  # HarnessAccess.customGraph leaves Graph.generic false (matters for render, Q32)
    return g, names


def build_scenario(req: Dict[str, Any]) -> Tuple[Graph, List[LegInput]]:
    """The graph and, per leg, the start/goal sets (and injected paths) of a request."""
    variant = req.get("variant", "central")
    seed = req.get("seed")
    builder = req.get("builder") or {}
    call = builder.get("call")
    if call in ("createGridSystem2", "createGridSystem"):
        # CS createGridSystem2 (FCS:613-627) / CS createGridSystem (legacy, :259-268, full grid) /
        # DS createGridSystem (DS FCS:67-79)
        holes = not builder.get("grid", True)
        g, sets = random_grid_instance(builder["rows"], builder["cols"], builder["n"], holes=holes, seed=seed,
                                       variant=variant, compat="original")
        return g, [LegInput("main", sets)]
    if call == "createExampleGridSystem":  # CS FCS:271-287
        g = create_example_generic_2d_grid_graph()
        sets = StartGoalSets(g, "central", "original")
        for i in range(6):
            sets.add(0, i, 6, i)
        return g, [LegInput("main", sets)]

    gspec = req["graph"]
    names: Dict[str, int] = {}
    # One Math.random() stream per request (Recorder reseeds once): random holes and random pairs
    # draw from the same generator, in that order.
    rng = math_random_generator(seed) if seed is not None else None
    if "vertices" in gspec:
        g, names = _custom_graph(gspec)
    else:
        rows, cols = gspec["rows"], gspec["cols"]
        holes_spec = gspec.get("holes")
        if holes_spec is None:
            g = create_2d_grid_graph(rows, cols, compat="original")
            for x, y in gspec.get("removed", []):
                g.remove_vertex_rc(y, x)
            if gspec.get("removed"):
                g.generic = True  # CentralRun.java:128
        elif holes_spec == "band":
            g = create_generic_2d_grid_graph_with_band_holes(rows, cols, rng, "original")
        else:
            g = create_generic_2d_grid_graph_with_holes(rows, cols, holes_spec["pct"], rng,
                                                        "original")

    if call == "maps":
        legs = []
        for method in builder["legs"]:
            st = map_stage(method)
            sets = StartGoalSets(g, "central", "original")
            for (sx, sy), (gx, gy) in zip(st.starts, st.goals):
                sets.add(sx, sy, gx, gy)
            legs.append(LegInput(method, sets))
        return g, legs

    def vid(o: Any) -> int:
        return names[str(o)] + 1 if names else g.get_id(o[0], o[1])

    sets = StartGoalSets(g, variant, "original")
    injected = None
    if req.get("paths") is not None:
        injected = [[vid(v) for v in p] for p in req["paths"]]
        if req.get("pairs") is None:
            for p in injected:
                sets.add_ids(p[0], p[-1])
    for pr in req.get("pairs") or []:
        if names:
            sets.add_ids(vid(pr[0]), vid(pr[1]))
        else:
            sets.add(*pr)
    if req.get("random_pairs"):
        if rng is None:
            raise ValueError("random_pairs needs a seed")
        for _ in range(req["random_pairs"]):
            sets.add_random(rng, g.rows, g.cols)
    return g, [LegInput("main", sets, injected)]


# ---------------------------------------------------------------------------
# Running a leg
# ---------------------------------------------------------------------------


@dataclass
class LegResult:
    plan: Optional[PathSet] = None
    lemma6: Optional[PathSet] = None
    schedule: Optional[Schedule] = None
    exception: Optional[BaseException] = None
    phase: Optional[str] = None  # where the exception came from: plan | lemma6 | step


def run_leg(req: Dict[str, Any], g: Graph, leg: LegInput, compat: str) -> LegResult:
    """Replay one leg. Exceptions of the original (``OriginalCodeError``) and fixed-mode
    ``ValueError`` are caught in every phase -- planning (Algorithm 1), Lemma 6 and scheduling --
    and stored with the partial results (``.path_set`` / ``.schedule`` of the exception), as the
    golden recorder stores the partial record of a leg that throws."""
    variant = req.get("variant", "central")
    scheduler = req.get("scheduler", "distributed" if variant == "distributed" else "ordered_move")
    max_steps = req.get("max_steps", DEFAULT_MAX_STEPS)
    idle = req.get("idle_limit", DEFAULT_IDLE_LIMIT)
    res = LegResult()
    if scheduler == "legacy_greedy":
        try:
            res.schedule = legacy_greedy(g, leg.sets, compat=compat, max_steps=max_steps, idle_limit=idle)
        except (OriginalCodeError, ValueError) as e:
            res.exception, res.phase = e, "step"
            res.schedule = getattr(e, "schedule", None)
        return res
    try:
        if leg.injected is not None:
            if variant == "distributed" or not req.get("lemma6", True):
                paths = leg.injected
            else:
                res.lemma6 = order_injected_paths(g, leg.injected, leg.sets, compat)
                paths = res.lemma6.ordered_paths  # type: ignore[assignment]
        else:
            res.plan = plan(g, leg.sets, compat=compat, tiebreak=req.get("tiebreak", "hungarian"), variant=variant)
            res.lemma6 = res.plan if variant == "central" else None
            paths = res.plan.paths
    except (OriginalCodeError, ValueError) as e:
        partial = getattr(e, "path_set", None)
        res.exception = e
        if leg.injected is not None:
            res.lemma6, res.phase = partial, "lemma6"
        else:
            res.plan = partial
            done_matching = partial is not None and partial.matching is not None
            res.phase = "lemma6" if variant == "central" and done_matching else "plan"
            res.lemma6 = partial if res.phase == "lemma6" else None
        return res
    if variant == "central":
        try:
            res.schedule = ordered_move(paths, compat=compat, graph=g, max_steps=max_steps, idle_limit=idle)
        except (OriginalCodeError, ValueError) as e:
            res.exception, res.phase = e, "step"
            res.schedule = getattr(e, "schedule", None)
    return res


# ---------------------------------------------------------------------------
# Comparison with a record
# ---------------------------------------------------------------------------


def _metrics(g: Graph, sched: Schedule, leg: LegInput, schedule_paths: Optional[List[List[int]]]) -> Dict[str, Any]:
    starts, goals = leg.sets.starts, leg.sets.goals
    ell_ = check.ell(g, starts, goals) if starts else 0
    n = sched.n
    m: Dict[str, Any] = {
        "n": n,
        "terminated": sched.terminated,
        "steps_executed": sched.steps_executed,
        "makespan": sched.makespan,
        "fcs_moves": sched.fcs_moves,
        "total_unit_moves": sched.total_distance,
        "total_length": None if schedule_paths is None else sum(len(p) - 1 for p in schedule_paths),
        "ell": ell_,
        "n_plus_ell_minus_1": None if ell_ is None else n + ell_ - 1,
    }
    # The recorder's own verdicts (Recorder.java:522-524), recomputed with the independent checker.
    # Both are null unless the run ended "done". For n = 0 the recorder applies the formula
    # literally (0 <= -1 is false) while our checker treats Theorem 8 as vacuous (True).
    done = sched.terminated == "done"
    rep = check.check_schedule(g, sched.positions, starts, goals, optimal=False)
    if not done or rep.ell is None:
        m["within_bound"] = None
    else:
        m["within_bound"] = rep.within_bound if n else rep.makespan <= n + rep.ell - 1
    m["distance_optimal_execution"] = (None if schedule_paths is None or not done
                                       else rep.total_distance == m["total_length"])
    return m


def compare_exception(diffs: List[str], ge: Optional[Dict[str, Any]], e: Optional[BaseException],
                      phase: Optional[str], sched: Optional[Schedule]) -> None:
    """Compare a recorded exception (``{class, phase, step, at}``) with the Python one: the Java
    class, the phase, the step (number of recorded states) and the source line of the top frame,
    which the Python message must cite as ``<Class>.java:<line>``."""
    if ge is None:
        if e is not None:
            diffs.append("python raised %r" % e)
        return
    if not isinstance(e, OriginalCodeError):
        diffs.append("expected %s, python raised %r" % (ge["class"], e))
        return
    if e.java_name != ge["class"]:
        diffs.append("exception.class: python %s != golden %s" % (e.java_name, ge["class"]))
    if phase != ge["phase"]:
        diffs.append("exception.phase: python %s != golden %s" % (phase, ge["phase"]))
    step = len(sched.positions) if (sched is not None and ge["phase"] == "step") else None
    if step != ge["step"]:
        diffs.append("exception.step: python %s != golden %s" % (step, ge["step"]))
    top = ge["at"][0] if ge["at"] else ""
    where, line = top.rsplit(":", 1) if ":" in top else (top, "")
    cls = where.rsplit(".", 2)[-2] if where.count(".") >= 2 else where
    if not re.search(r"\b%s\.java:%s\b" % (re.escape(cls), line), str(e)):
        diffs.append("exception message %r does not name the top frame %s" % (str(e), top))


def _plan_values(p: PathSet) -> Dict[str, Any]:
    """Python counterparts of the golden ``plan`` keys (lazily: only keys the record has)."""
    return {
        "S": lambda: p.sources,
        "T": lambda: p.targets,
        "pss_sha256": lambda: sha(p.pss),
        "dist_sha256": lambda: sha(p.dist()),
        "dist": lambda: p.dist(),
        "matching": lambda: p.matching,
        "matched_paths": lambda: p.matched_paths,
        "matched_paths_sha256": lambda: sha(p.matched_paths),
        "total_length": lambda: sum(len(x) - 1 for x in p.matched_paths or []),
        "ell_matched": lambda: p.ell_matched,
    }


def _lemma6_values(l6: PathSet) -> Dict[str, Any]:
    its = [it.as_dict() for it in l6.lemma6_trace]
    return {
        "S": lambda: l6.sources,
        "T": lambda: l6.targets,
        "input_paths": lambda: l6.matched_paths,
        "iterations": lambda: its,
        "iterations_sha256": lambda: sha([[i["sag"], i["branch"], i["path"]] for i in its]),
        "ordered_paths": lambda: l6.ordered_paths,
        "ordered_paths_sha256": lambda: sha(l6.ordered_paths),
        "total_length": lambda: sum(len(x) - 1 for x in l6.ordered_paths or []),
    }


def compare_leg(rec: Dict[str, Any], gleg: Dict[str, Any], g: Graph, leg: LegInput, res: LegResult) -> List[str]:
    """Differences between a recorded leg and the Python result (empty = identical).

    Key driven: every key the record has is compared (a leg that threw has a partial ``plan`` /
    ``lemma6`` and no ``steps``); ``exception`` is compared whenever the record has the key."""
    diffs: List[str] = []

    def eq(what: str, a: Any, b: Any) -> None:
        if a != b:
            diffs.append("%s: python %s != golden %s" % (what, str(a)[:200], str(b)[:200]))

    eq("instance.pairs", [list(p) for p in zip(leg.sets.starts, leg.sets.goals)], gleg["instance"]["pairs"])
    eq("instance.rejected_attempts", leg.sets.rejected, gleg["instance"]["rejected_attempts"])
    if "rejected" in gleg["instance"]:
        eq("instance.rejected", leg.sets.rejected_pairs, gleg["instance"]["rejected"])
    if "log_setup" in gleg:  # the original's setup code never writes to sysInfo
        eq("log_setup", [], gleg["log_setup"])

    gp = gleg.get("plan")
    if gp is not None:
        p = res.plan
        if p is None:
            diffs.append("plan missing")
        else:
            vals = _plan_values(p)
            for k, v in gp.items():
                eq("plan." + k, vals[k](), v)
    elif res.plan is not None and rec["meta"]["scheduler"] != "legacy_greedy":
        diffs.append("python planned, golden has no plan")

    gl = gleg.get("lemma6")
    if gl is not None:
        l6 = res.lemma6
        if l6 is None:
            diffs.append("lemma6 missing")
        else:
            vals = _lemma6_values(l6)
            for k, v in gl.items():
                if k in vals:
                    eq("lemma6." + k, vals[k](), v)
            # the recorder's flags: Lemma 6 ran on the matched paths of Algorithm 1 (not on
            # injected paths), and its output was replayed by Lemma6Tracer (CentralRun.java:298, :331)
            if "input_is_matched" in gl:
                eq("lemma6.input_is_matched", leg.injected is None and l6.matched_paths is not None,
                   gl["input_is_matched"])
            if "trace_checked" in gl:
                eq("lemma6.trace_checked", l6.ordered_paths is not None, gl["trace_checked"])

    sched = res.schedule
    if "steps" in gleg:
        if sched is None:
            diffs.append("schedule missing")
            return diffs
        eq("steps", sched.positions, gleg["steps"])
        eq("log", sched.log, gleg["log"])
        if "legacy_plan" in gleg:
            lp = gleg["legacy_plan"]
            eq("legacy_plan.S", leg.sets.start_order(), lp["S"])
            eq("legacy_plan.T", leg.sets.goal_order(), lp["T"])
            eq("legacy_plan.paths", sched.paths, lp["paths"])
            eq("events", sched.events, gleg["events"])
        if "schedule_paths" in gleg:
            eq("schedule_paths", sched.paths, gleg["schedule_paths"])
        gc = gleg["checks"]
        eq("checks.meets", check.find_meets(sched.positions), gc["meets"])
        eq("checks.head_on", check.find_head_ons(sched.positions), gc["head_on"])
        eq("checks.non_unit", check.find_non_unit_moves(g, sched.positions), gc["non_unit"])
        legacy = "legacy_plan" in gleg
        m = _metrics(g, sched, leg, None if legacy else sched.paths)
        gm = gleg["metrics"]
        for k, v in m.items():
            eq("metrics." + k, v, gm[k])
    elif sched is not None and gleg.get("exception") is not None:
        diffs.append("python scheduled, golden stopped before scheduling")
    if "exception" in gleg:
        compare_exception(diffs, gleg["exception"], res.exception, res.phase, sched)
    elif res.exception is not None:
        diffs.append("python raised %r" % res.exception)
    return diffs


def replay(name: str, compat: str) -> Tuple[Dict[str, Any], Graph, List[LegInput], List[LegResult]]:
    rec = load_golden(name)
    req = rec["request"]
    g, legs = build_scenario(req)
    results = []
    for leg in legs[: len(rec["legs"])]:
        r = run_leg(req, g, leg, compat)
        results.append(r)
        if r.exception is not None:
            break
    return rec, g, legs, results


# ---------------------------------------------------------------------------
# Tests: compat="original"
# ---------------------------------------------------------------------------

CENTRAL = golden_names("central")
DISTRIBUTED = golden_names("distributed")


def test_golden_inventory() -> None:
    """Every central record is covered (46 ordered_move + legacy + planning-only records)."""
    assert len(CENTRAL) >= 90
    assert any(load_golden(n)["meta"]["scheduler"] == "legacy_greedy" for n in CENTRAL)


@pytest.mark.parametrize("name", CENTRAL)
def test_original_reproduces_golden(name: str) -> None:
    rec, g, legs, results = replay(name, "original")
    gr = rec["graph"]
    if gr["kind"] == "grid":
        assert [list(c) for c in g.removed_cells()] == gr["removed"]
    if "adjacency" in gr:
        assert [[k, v] for k, v in g.adjacency().items()] == gr["adjacency"]
    assert len(results) == len(rec["legs"])
    diffs = []
    for gleg, leg, res in zip(rec["legs"], legs, results):
        for d in compare_leg(rec, gleg, g, leg, res):
            diffs.append("%s: %s" % (gleg["name"], d))
    assert not diffs, "\n".join(diffs)


class _CountingRandom:
    """Delegates ``random()`` to the request's generator and counts the draws."""

    def __init__(self, rng: Any) -> None:
        self.rng, self.draws = rng, 0

    def random(self) -> float:
        self.draws += 1
        return self.rng.random()


def test_golden_hole_removal_order(monkeypatch: pytest.MonkeyPatch) -> None:
    """``graph.removed_order`` / ``hole_attempts`` / ``removed_order_verified``: the recorder replays
    the random hole generators (Recorder.java:254-292) to recover the removal order; our port must
    remove the same vertices in the same order with the same number of attempts."""
    mod = sys.modules[__name__]
    names = [n for n in golden_names() if "removed_order" in load_golden(n)["graph"]]
    assert len(names) >= 70
    for name in names:
        rec = load_golden(name)
        gr = rec["graph"]
        order: List[List[int]] = []
        counters: List[_CountingRandom] = []
        real_remove = Graph.remove_vertex_rc

        def remove(self: Graph, row: int, col: int, _order: List[List[int]] = order,
                   _real: Any = real_remove) -> Any:
            vid = self.get_id(col, row)
            _order.append([(vid - 1) % self.cols, (vid - 1) // self.cols])
            return _real(self, row, col)

        def wrap(fn: Any, _counters: List[_CountingRandom] = counters) -> Any:
            def inner(rows: int, cols: int, *args: Any) -> Any:
                args = list(args)
                i = next(k for k, a in enumerate(args) if hasattr(a, "random"))
                args[i] = c = _CountingRandom(args[i])
                _counters.append(c)
                with monkeypatch.context() as mp:
                    mp.setattr(Graph, "remove_vertex_rc", remove)
                    return fn(rows, cols, *args)
            return inner

        with monkeypatch.context() as mp:
            for fn in (create_generic_2d_grid_graph_with_holes, create_generic_2d_grid_graph_with_band_holes):
                for m in [mod] + [v for k, v in sys.modules.items() if k.startswith("optimal_formation")]:
                    if getattr(m, fn.__name__, None) is fn:
                        mp.setattr(m, fn.__name__, wrap(fn))
            g, _ = build_scenario(rec["request"])
        assert len(counters) == 1, name
        attempts = counters[0].draws // 2  # one y and one x draw per attempt
        assert order == gr["removed_order"], name
        assert attempts == gr["hole_attempts"], name
        assert gr["removed_order_verified"] is True, name
        assert sorted(map(tuple, order)) == sorted(map(tuple, gr["removed"])), name
        assert sorted(g.removed_cells()) == sorted(map(tuple, gr["removed"])), name


def _index_row(name: str, rec: Dict[str, Any]) -> Dict[str, Any]:
    """One INDEX.json row rebuilt from a record (RecordGoldens.summary, RecordGoldens.java)."""
    meta = rec["meta"]
    legs = []
    for leg in rec["legs"]:
        m = leg.get("metrics")
        row: List[Any] = [leg.get("name")]
        if m is not None:
            row += [m["n"], m["terminated"], m["makespan"], m["n_plus_ell_minus_1"], m["total_length"],
                    m["meets"], m["head_on"]]
        legs.append(row)
    e = rec.get("exception")
    return {"name": name, "variant": meta["variant"], "scheduler": meta["scheduler"], "tiebreak": meta["tiebreak"],
            "legs": legs, "exception": None if e is None else "%s (%s)" % (e["class"], e["phase"])}


def test_golden_index_matches_records() -> None:
    """INDEX.json summarises every golden file; it stays consistent with the records (also after
    a partial re-recording with ``record_goldens.sh --only``, which leaves INDEX.json alone)."""
    idx = json.loads((GOLDEN_DIR / "INDEX.json").read_text(encoding="utf-8"))
    assert idx["leg_columns"] == ["leg", "n", "terminated", "makespan", "n_plus_ell_minus_1", "total_length",
                                  "meets", "head_on"]
    files = sorted(p.stem for p in GOLDEN_DIR.glob("*.json") if p.name != "INDEX.json")
    rows = idx["scenarios"]
    assert sorted(r["name"] for r in rows) == files
    for r in rows:
        assert r == _index_row(r["name"], load_golden(r["name"])), r["name"]


@pytest.mark.parametrize("name", DISTRIBUTED)
def test_original_distributed_planning_copy(name: str) -> None:
    """The CDC'13 copy of Algorithm 1 (DS FCS:67-87, 336-404): S/T in call order, no Lemma 6."""
    rec, g, legs, results = replay(name, "original")
    gleg = rec["legs"][0]
    if gleg.get("plan") is None:
        pytest.skip("injected path set, no planning")
    sub = {k: gleg[k] for k in ("instance", "plan")}
    ge = gleg.get("exception")
    if ge is not None and ge["phase"] != "step":
        sub["exception"] = ge  # planning threw: compare the exception and the partial plan
    diffs = compare_leg(rec, sub, g, legs[0], results[0])
    assert not diffs, "\n".join(diffs)


# ---------------------------------------------------------------------------
# Tests: compat="fixed"
# ---------------------------------------------------------------------------


def _is_clean(gleg: Dict[str, Any]) -> bool:
    m = gleg.get("metrics") or {}
    return gleg.get("exception") is None and m.get("meets", 0) == 0 and m.get("head_on", 0) == 0 and \
        m.get("terminated") in ("done", "plan_only")


@pytest.mark.parametrize("name", [n for n in CENTRAL if not n.startswith("edge_")])
def test_fixed_on_golden(name: str) -> None:
    """(The ``edge_*`` records -- degenerate inputs -- have their fixed-mode expectations in
    tests/test_regressions.py.)"""
    rec, g, legs, results = replay(name, "fixed")
    legacy = rec["meta"]["scheduler"] == "legacy_greedy"
    for gleg, leg, res in zip(rec["legs"], legs, results):
        if legacy:
            if _is_clean(gleg):
                assert res.exception is None, res.exception
                assert res.schedule is not None and res.schedule.positions == gleg["steps"]
                assert res.schedule.events == gleg["events"]
            else:  # NullPointerException / livelock in the original
                assert isinstance(res.exception, ValueError) and not isinstance(res.exception, OriginalCodeError)
            continue
        assert res.exception is None, res.exception
        # the plan never changes
        if gleg.get("plan") is not None:
            assert res.plan is not None and res.plan.matching == gleg["plan"]["matching"]
        if gleg.get("lemma6") is not None and "ordered_paths" in gleg["lemma6"]:
            assert res.lemma6 is not None and res.lemma6.ordered_paths == gleg["lemma6"]["ordered_paths"]
        sched = res.schedule
        assert sched is not None
        if gleg["metrics"]["terminated"] == "plan_only":
            continue
        if _is_clean(gleg):
            assert sched.positions == gleg["steps"], "fixed differs from a collision-free original run"
            assert sched.fcs_moves == gleg["metrics"]["fcs_moves"]
            assert not sched.events
        # collision-free, complete, distance-optimal
        rep = sched.check(starts=leg.sets.starts, goals=leg.sets.goals)
        assert sched.terminated == "done"
        assert rep.collision_free, (rep.meets, rep.head_on)
        assert not rep.non_unit
        assert rep.starts_ok and rep.goals_reached
        assert rep.total_distance == sched.total_path_length
        assert rep.distance_optimal, (rep.total_distance, rep.optimal_distance)
        if gleg["metrics"]["terminated"] == "done":
            assert sched.makespan <= gleg["metrics"]["makespan"] or gleg["metrics"]["meets"] == 0


def test_fixed_repairs_the_4x4_meet() -> None:
    """issue Q1: the original meets at t=3; fixed hands off and is
    one step faster."""
    rec, g, legs, results = replay("bug_central_meet_4x4__lemma6", "fixed")
    s = results[0].schedule
    assert s is not None
    assert rec["legs"][0]["checks"]["meets"] == [[3, 1, 2, 10]]
    assert s.meets() == [] and s.makespan == 4
    assert s.events == [{"t": 3, "handoff": [1, 2], "vertex": 10}]
    assert s.positions == [[2, 5, 13], [6, 5, 9], [7, 6, 10], [8, 10, 11], [8, 10, 12]]


def test_fixed_completes_unordered_q() -> None:
    """CDC'13 Fig. 3 with Q as drawn and *not* Lemma-6 ordered: the original stalls forever
    (robot 0 parks on robot 1's path); fixed hands off and finishes in the optimal 3 steps."""
    rec, g, legs, results = replay("paper_cdc13_fig3__central__q_as_ordered", "fixed")
    assert rec["legs"][0]["metrics"]["terminated"] == "no_progress"
    s = results[0].schedule
    assert s is not None and s.terminated == "done" and s.makespan == 3 and s.collision_free


def test_table1_reproduced() -> None:
    """CDC'12 Table I under the reference configuration (8 steps; robots 0..5 = Table I agents
    5, 1, 2, 3, 6, 4), in both modes."""
    table1 = {  # agent -> (x, y) at t = 0..8, CDC'12 Table I
        1: [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0), (5, 0), (6, 0), (6, 1), (6, 1)],
        2: [(0, 1), (0, 0), (1, 0), (2, 0), (3, 0), (4, 0), (5, 0), (6, 0), (6, 0)],
        3: [(0, 2), (1, 2), (2, 2), (3, 2), (3, 3), (4, 3), (5, 3), (6, 3), (6, 2)],
        4: [(0, 3), (1, 3), (1, 4), (1, 4), (2, 4), (3, 4), (4, 4), (5, 4), (6, 4)],
        5: [(0, 4), (1, 4), (2, 4), (3, 4), (4, 4), (5, 4), (6, 4), (6, 5), (6, 5)],
        6: [(0, 5), (1, 5), (2, 5), (2, 4), (3, 4), (4, 4), (5, 4), (6, 4), (6, 3)],
    }
    for compat in ("original", "fixed"):
        _, g, legs, results = replay("paper_cdc12_fig1__central__hungarian", compat)
        s = results[0].schedule
        assert s is not None and s.makespan == 8
        traj = [[g.xy(v) for v in col] for col in s.trajectories()]
        assert {tuple(t) for t in traj} == {tuple(t) for t in table1.values()}
        assert [traj.index(table1[a]) for a in (5, 1, 2, 3, 6, 4)] == [0, 1, 2, 3, 4, 5]


# ---------------------------------------------------------------------------
# Differential tests against the live Java code (skipped without a JDK)
# ---------------------------------------------------------------------------


def _live_requests() -> List[Dict[str, Any]]:
    reqs: List[Dict[str, Any]] = []
    for seed in (101, 102, 103):
        for n, grid in ((20, True), (60, False), (120, True)):
            reqs.append({"name": "live_central_%d_%s_%d" % (n, grid, seed), "variant": "central", "seed": seed,
                         "builder": {"call": "createGridSystem2", "rows": 15, "cols": 15, "n": n, "grid": grid}})
    for seed in (7, 8):
        reqs.append({"name": "live_map_%d" % seed, "variant": "central", "seed": seed,
                     "graph": {"rows": 28, "cols": 72, "holes": "band"},
                     "builder": {"call": "maps", "legs": ["doTalToSie", "doSieToTal"]}})
        reqs.append({"name": "live_legacy_%d" % seed, "variant": "central", "seed": seed,
                     "scheduler": "legacy_greedy", "max_steps": 600, "idle_limit": 200,
                     "builder": {"call": "createGridSystem", "rows": 9, "cols": 9, "n": 22}})
    reqs.append({"name": "live_lexmin", "variant": "central", "seed": 5, "tiebreak": "lexmin",
                 "builder": {"call": "createGridSystem2", "rows": 12, "cols": 12, "n": 40, "grid": False}})
    reqs.append({"name": "live_random_pairs", "variant": "central", "seed": 11, "random_pairs": 9,
                 "graph": {"rows": 6, "cols": 6, "removed": [[2, 2], [3, 3]]}})
    return reqs


@pytest.mark.java
def test_live_differential() -> None:
    from java_bridge import live_or_skip  # noqa: PLC0415

    reqs = _live_requests()
    records = live_or_skip(reqs)
    diffs = []
    for req, rec in zip(reqs, records):
        g, legs = build_scenario(req)
        for gleg, leg in zip(rec["legs"], legs):
            res = run_leg(req, g, leg, "original")
            for d in compare_leg(rec, gleg, g, leg, res):
                diffs.append("%s/%s: %s" % (req["name"], gleg["name"], d))
            if res.exception is not None:
                break
    assert not diffs, "\n".join(diffs)
