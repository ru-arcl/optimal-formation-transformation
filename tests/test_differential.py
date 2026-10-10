"""Differential tests: the Python port (``compat="original"``) against the live original Java code.

About 120 *fresh* random requests (seeds, sizes and graphs that differ from the golden fixtures)
are run in one JVM through ``tests/java_bridge.py`` (``harness.Live``, the golden recorder) and
replayed in Python; every recorded quantity must match exactly:

* central (CDC'12 code): ``createGridSystem2`` on square and non-square grids (issue Q7: the
  original draws x from ``[0, rows)``; non-square grids exercise the ``getId`` aliasing), with and
  without 20% holes; generic grids with random holes (``pct``) or explicit holes and random or
  explicit pairs; custom non-grid graphs (random trees with chords, cycles, "two stars", dense
  graphs) with explicit pairs (overlapping starts/goals and self-pairs allowed, as in the code);
  injected path sets with and without Lemma 6; the ``lexmin`` matcher; a city map with a seeded
  hole band and a UIUC2 cycle; the legacy ``planPaths`` + ``move()`` prototype (full grids and
  grids with holes, where it throws);
* distributed (CDC'13 code): ``createGridSystem`` and the same generic families with the CDC'13
  start/goal rules (disjoint starts and goals), injected path sets, ``lexmin``.

Compared: the graph (removed cells, Java adjacency order), accepted pairs and rejected attempts,
the plan (S, T, all-pairs paths and distances by sha256, matching, matched paths), every Lemma-6
iteration and the ordered paths, every step, the events (distributed: goal switches, request map
and mover set in Java iteration order, log lines; legacy: goal changes), the logs, collision
checks, metrics, and exceptions (class, step, top frame).

The live test is marked ``java``: opt-in (``python -m pytest -m java``) and skipped without a
JDK. JDK 17 is the reference configuration (docs/DESIGN.md sec. 6); point ``JAVA_HOME`` (or
``JAVA``) at it. Also listed: legacy-prototype seeds whose failure modes (NullPointerException,
livelock, step cap) were first found with the Python port and are confirmed here.
"""
from __future__ import annotations

import json
import random
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import pytest

from optimal_formation import check
from optimal_formation._java import OriginalCodeError
from optimal_formation.planning import plan
from optimal_formation.schedulers.distributed import distributed_schedule
from test_golden_central import build_scenario, compare_exception, compare_leg, run_leg

Request = Dict[str, Any]

SCENARIOS = Path(__file__).resolve().parent.parent / "original" / "java" / "harness" / "scenarios.json"

#: Golden seeds are 1-5 (random families) and 1-3 (maps); everything here uses other seeds/sizes.
SEED_BASE = 7300


# ---------------------------------------------------------------------------
# Request generators (deterministic)
# ---------------------------------------------------------------------------


def _tree_with_chords(rng: random.Random, n: int, chords: int) -> List[Tuple[str, str]]:
    edges = []
    for k in range(1, n):
        edges.append(("v%d" % rng.randrange(k), "v%d" % k))
    have = {frozenset(e) for e in edges}
    for _ in range(chords):
        a, b = rng.sample(range(n), 2)
        e = frozenset(("v%d" % a, "v%d" % b))
        if e not in have:
            have.add(e)
            edges.append(("v%d" % a, "v%d" % b))
    rng.shuffle(edges)
    return edges


def _cycle(n: int) -> List[Tuple[str, str]]:
    return [("v%d" % k, "v%d" % ((k + 1) % n)) for k in range(n)]


def _two_stars(leaves: int, bridge: int) -> List[Tuple[str, str]]:
    """CDC'12 Fig. 5 shape: star centre v0 with leaves, a path of ``bridge`` edges, star centre."""
    edges = []
    names = ["c0"] + ["m%d" % k for k in range(1, bridge)] + ["c1"]
    for a, b in zip(names, names[1:]):
        edges.append((a, b))
    for k in range(leaves):
        edges.append(("c0", "r%d" % k))
        edges.append(("c1", "b%d" % k))
    return edges


def _dense(rng: random.Random, n: int, p: float) -> List[Tuple[str, str]]:
    edges = _tree_with_chords(rng, n, 0)
    have = {frozenset(e) for e in edges}
    for a in range(n):
        for b in range(a + 1, n):
            e = frozenset(("v%d" % a, "v%d" % b))
            if e not in have and rng.random() < p:
                have.add(e)
                edges.append(("v%d" % a, "v%d" % b))
    rng.shuffle(edges)
    return edges


def _vertices(edges: List[Tuple[str, str]], rng: random.Random) -> List[str]:
    vs = sorted({v for e in edges for v in e})
    rng.shuffle(vs)  # id = 1 + index: shuffled ids exercise the HashSet<Integer> orders
    return vs


def _pairs(rng: random.Random, vs: List[str], n: int, disjoint: bool) -> List[List[str]]:
    if disjoint:
        pool = rng.sample(vs, 2 * n)
        starts, goals = pool[:n], pool[n:]
        if n and rng.random() < 0.3:  # a self-pair is accepted by both variants
            goals[0] = starts[0]
    else:
        starts, goals = rng.sample(vs, n), rng.sample(vs, n)  # overlap and self-pairs allowed
    return [[s, g] for s, g in zip(starts, goals)]


def _custom_request(rng: random.Random, name: str, variant: str, kind: str) -> Request:
    if kind == "tree":
        edges = _tree_with_chords(rng, rng.randint(8, 40), rng.randint(0, 12))
    elif kind == "cycle":
        edges = _cycle(rng.randint(5, 30))
    elif kind == "stars":
        edges = _two_stars(rng.randint(2, 6), rng.randint(1, 4))
    else:
        edges = _dense(rng, rng.randint(6, 16), 0.35)
    vs = _vertices(edges, rng)
    cap = len(vs) // 2 if variant == "distributed" else len(vs)
    n = rng.randint(1, max(1, min(cap - 1, 14)))
    req: Request = {"name": name, "variant": variant, "graph": {"vertices": vs, "edges": [list(e) for e in edges]},
                    "pairs": _pairs(rng, vs, n, variant == "distributed")}
    if rng.random() < 0.25:
        req["tiebreak"] = "lexmin"
    return req


def _grid_holes(rng: random.Random, rows: int, cols: int, k: int) -> List[List[int]]:
    """``k`` explicit holes that keep the grid connected."""
    holes: List[Tuple[int, int]] = []
    cells = [(x, y) for y in range(rows) for x in range(cols)]
    rng.shuffle(cells)
    for c in cells:
        if len(holes) == k:
            break
        if _connected(rows, cols, set(holes) | {c}):
            holes.append(c)
    return [list(h) for h in holes]


def _connected(rows: int, cols: int, holes: set) -> bool:
    free = [(x, y) for y in range(rows) for x in range(cols) if (x, y) not in holes]
    seen = {free[0]}
    stack = [free[0]]
    while stack:
        x, y = stack.pop()
        for nb in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if nb in seen or nb in holes or not (0 <= nb[0] < cols and 0 <= nb[1] < rows):
                continue
            seen.add(nb)
            stack.append(nb)
    return len(seen) == len(free)


def _explicit_grid_pairs(rng: random.Random, rows: int, cols: int, holes: List[List[int]], n: int,
                         disjoint: bool) -> List[List[int]]:
    hs = {tuple(h) for h in holes}
    free = [[x, y] for y in range(rows) for x in range(cols) if (x, y) not in hs]
    if disjoint:
        pool = rng.sample(free, 2 * n)
        starts, goals = pool[:n], pool[n:]
    else:
        starts, goals = rng.sample(free, n), rng.sample(free, n)
    return [s + g for s, g in zip(starts, goals)]


def fresh_requests() -> List[Request]:
    rng = random.Random(20261010)
    reqs: List[Request] = []
    seed = SEED_BASE

    def nxt() -> int:
        nonlocal seed
        seed += 1
        return seed

    # central createGridSystem2 / distributed createGridSystem (GUI "Launch simulation")
    shapes = [(5, 5), (6, 6), (8, 8), (9, 9), (12, 12), (14, 14), (6, 9), (9, 6), (7, 12), (10, 4)]
    for variant, call in (("central", "createGridSystem2"), ("distributed", "createGridSystem")):
        for k in range(24):
            rows, cols = shapes[k % len(shapes)]
            grid = k % 3 != 0
            cells = rows * cols - (0 if grid else int(rows * cols * 0.2))
            frac = 0.22 if variant == "distributed" else 0.4
            n = rng.randint(1, max(1, int(cells * frac)))
            r: Request = {"name": "fresh_%s_builder_%d" % (variant, k), "variant": variant, "seed": nxt(),
                          "builder": {"call": call, "rows": rows, "cols": cols, "n": n, "grid": grid}}
            if k % 5 == 4:
                r["tiebreak"] = "lexmin"
            reqs.append(r)

    # generic grids: random holes (Math.random) + random pairs, both variants
    for variant in ("central", "distributed"):
        for k in range(8):
            rows, cols = rng.choice([(6, 6), (8, 8), (10, 10), (7, 9)])
            pct = rng.choice([0.1, 0.2, 0.3])
            cells = rows * cols - int(rows * cols * pct)
            n = rng.randint(1, max(1, cells // (5 if variant == "distributed" else 3)))
            reqs.append({"name": "fresh_%s_pct_%d" % (variant, k), "variant": variant, "seed": nxt(),
                         "graph": {"rows": rows, "cols": cols, "holes": {"pct": pct}}, "random_pairs": n})

    # generic grids: explicit holes + explicit pairs
    for variant in ("central", "distributed"):
        for k in range(4):
            rows, cols = rng.choice([(5, 7), (6, 6), (8, 5)])
            holes = _grid_holes(rng, rows, cols, rng.randint(1, 6))
            n = rng.randint(1, 8)
            reqs.append({"name": "fresh_%s_holes_%d" % (variant, k), "variant": variant,
                         "graph": {"rows": rows, "cols": cols, "removed": holes},
                         "pairs": _explicit_grid_pairs(rng, rows, cols, holes, n, variant == "distributed")})

    # custom non-grid graphs
    kinds = ["tree", "tree", "cycle", "stars", "dense", "tree"]
    for variant in ("central", "distributed"):
        for k in range(12):
            reqs.append(_custom_request(rng, "fresh_%s_custom_%d" % (variant, k), variant, kinds[k % len(kinds)]))

    # injected path sets (a distance-optimal Q in a shuffled order)
    for k in range(8):
        variant = "central" if k < 5 else "distributed"
        base = _custom_request(rng, "fresh_%s_injected_%d" % (variant, k), variant, kinds[k % len(kinds)])
        q = _optimal_q(base, rng)
        if q is None:
            continue
        req = {"name": base["name"], "variant": variant, "graph": base["graph"], "paths": q}
        if variant == "central":
            req["lemma6"] = k != 4  # k == 4: orderedMove on Q as given (may stall: no_progress)
            req["idle_limit"] = 20
        reqs.append(req)

    # legacy planPaths + move() prototype (full grids; and a grid with holes, where it throws)
    for k in range(6):
        rows = rng.randint(4, 9)
        n = rng.randint(2, rows * rows // 3)
        reqs.append({"name": "fresh_legacy_%d" % k, "variant": "central", "scheduler": "legacy_greedy",
                     "seed": nxt(), "max_steps": 400, "idle_limit": 80,
                     "builder": {"call": "createGridSystem", "rows": rows, "cols": rows, "n": n}})
    for k in range(2):
        holes = _grid_holes(rng, 7, 7, 4)
        reqs.append({"name": "fresh_legacy_holes_%d" % k, "variant": "central", "scheduler": "legacy_greedy",
                     "seed": nxt(), "max_steps": 400, "idle_limit": 80,
                     "graph": {"rows": 7, "cols": 7, "removed": holes}, "random_pairs": 8})

    # hard-coded maps: a seeded band of holes (fresh seed) and the small UIUC cycle
    reqs.append({"name": "fresh_map_urbana_maui", "variant": "central", "seed": nxt(),
                 "graph": {"rows": 28, "cols": 59, "holes": "band"},
                 "builder": {"call": "maps", "legs": ["doUrbanaToMaui", "doMauiToUrbana"]}})
    reqs.append({"name": "fresh_map_uiuc2", "variant": "central", "tiebreak": "lexmin",
                 "graph": {"rows": 21, "cols": 21},
                 "builder": {"call": "maps", "legs": ["doUtoI2", "doItoU2", "doUtoC2", "doCtoU2"]}})

    # failure modes of the original, on fresh inputs: legacy NullPointerExceptions, livelock and
    # step cap (seeds found with the Python port, confirmed here against Java); the legacy
    # planner on the Fig. 1 graph (walks into a hole); orderedMove stalling on a Q that is not in
    # Lemma-6 order and the DS lazy switch on the same Q (CDC'13 Fig. 3 shape, longer path)
    for s, rows, n in ((7533, 7, 16), (7574, 8, 21), (7612, 6, 12), (7643, 9, 27), (7535, 9, 27)):
        reqs.append({"name": "fresh_legacy_fail_%d" % s, "variant": "central", "scheduler": "legacy_greedy",
                     "seed": s, "max_steps": 400, "idle_limit": 80,
                     "builder": {"call": "createGridSystem", "rows": rows, "cols": rows, "n": n}})
    reqs.append({"name": "fresh_legacy_fig1", "variant": "central", "scheduler": "legacy_greedy",
                 "max_steps": 400, "idle_limit": 80,
                 "graph": {"rows": 6, "cols": 7, "removed": [[3, 1], [4, 1], [4, 2], [2, 3], [3, 5]]},
                 "pairs": [[0, y, 6, y] for y in range(6)]})
    line = ["u2", "a", "b", "u1", "v1", "c", "d", "v2"]
    q_fig3 = [["u1", "v1"], ["u2", "a", "b", "u1", "v1", "c", "d", "v2"]]
    custom_line = {"vertices": line, "edges": [[x, y] for x, y in zip(line, line[1:])]}
    reqs.append({"name": "fresh_central_q_stall", "variant": "central", "graph": custom_line,
                 "paths": q_fig3, "lemma6": False, "idle_limit": 10})
    reqs.append({"name": "fresh_central_q_lemma6", "variant": "central", "graph": custom_line, "paths": q_fig3})
    reqs.append({"name": "fresh_distributed_q_lazy", "variant": "distributed", "graph": custom_line,
                 "paths": q_fig3})
    reqs.extend(edge_case_requests())
    return reqs


def edge_case_requests() -> List[Request]:
    """The ``edge_*`` scenarios of ``original/java/harness/scenarios.json`` (generated by
    ``make_scenarios.py:edge_cases``; also recorded as goldens): repeated path vertices, empty
    graphs, planning- and Lemma-6-phase exceptions. Re-run live so that the comparison code paths
    for these failure modes are exercised against the JVM too."""
    with SCENARIOS.open(encoding="utf-8") as fh:
        return [r for r in json.load(fh) if r["name"].startswith("edge_")]


def _optimal_q(req: Request, rng: random.Random) -> Optional[List[List[str]]]:
    """A distance-optimal path set for the request's pairs (Python planner, fixed mode), as
    vertex names, in a shuffled order."""
    g, legs = build_scenario(dict(req, variant="central"))
    sets = legs[0].sets
    if len(sets.starts) == 0:
        return None
    ps = plan(g, sets, compat="fixed", lemma6=False)
    names = req["graph"]["vertices"]
    q = [[names[v - 1] for v in p] for p in ps.matched_paths if p is not None]
    rng.shuffle(q)
    return q


# ---------------------------------------------------------------------------
# Python replay and comparison
# ---------------------------------------------------------------------------


def _setup_exception(req: Request, rec: Dict[str, Any]) -> Optional[List[str]]:
    """Build the scenario; if the original throws while *building* it (phase ``setup``, e.g. the
    percent-hole generator's NullPointerException, issue Q12), compare that exception and return
    the differences, else ``None``."""
    try:
        build_scenario(req)
    except OriginalCodeError as e:
        diffs: List[str] = []
        compare_exception(diffs, rec.get("exception"), e, "setup", None)
        return diffs
    if (rec.get("exception") or {}).get("phase") == "setup":
        return ["java threw during setup, python did not: %s" % rec["exception"]["class"]]
    return None


def _compare_distributed(req: Request, rec: Dict[str, Any]) -> List[str]:
    setup = _setup_exception(req, rec)
    if setup is not None:
        return setup
    g, legs = build_scenario(req)
    leg, gleg = legs[0], rec["legs"][0]
    diffs: List[str] = []

    def eq(what: str, a: Any, b: Any) -> None:
        if a != b:
            diffs.append("%s: python %s != java %s" % (what, str(a)[:200], str(b)[:200]))

    gr = rec["graph"]
    if gr["kind"] == "grid" and [list(c) for c in g.removed_cells()] != gr["removed"]:
        diffs.append("graph.removed differs")
    if "adjacency" in gr and [[k, v] for k, v in g.adjacency().items()] != gr["adjacency"]:
        diffs.append("graph.adjacency (Java HashSet order) differs")
    # instance + DS planning copy (plan(variant="distributed")); planning exceptions are caught by
    # run_leg and compared (class, phase, top frame) together with the partial plan
    res = run_leg(req, g, leg, "original")
    ge = gleg.get("exception")
    sub = {k: gleg[k] for k in ("instance", "plan", "log_setup") if k in gleg}
    if res.exception is not None or (ge is not None and ge["phase"] != "step"):
        sub["exception"] = ge
        return diffs + compare_leg(rec, sub, g, leg, res)
    diffs += compare_leg(rec, sub, g, leg, res)
    if leg.injected is not None:
        paths = leg.injected
        eq("schedule_paths", paths, gleg.get("schedule_paths"))
    else:
        assert res.plan is not None
        paths = res.plan.paths
    exc: Optional[OriginalCodeError] = None
    try:
        ds = distributed_schedule(paths, compat="original", max_steps=req.get("max_steps", 10000),
                                  idle_limit=req.get("idle_limit", 50), graph=g)
    except OriginalCodeError as e:
        exc, ds = e, getattr(e, "schedule")
    compare_exception(diffs, ge, exc, "step", ds)
    eq("steps", ds.positions, gleg["steps"])
    eq("events", ds.events, gleg["events"])
    eq("log", ds.log, gleg["log"])
    eq("checks.meets", check.find_meets(ds.positions), gleg["checks"]["meets"])
    eq("checks.head_on", check.find_head_ons(ds.positions), gleg["checks"]["head_on"])
    eq("checks.non_unit", check.find_non_unit_moves(g, ds.positions), gleg["checks"]["non_unit"])
    m = gleg["metrics"]
    eq("metrics.terminated", ds.terminated, m["terminated"])
    eq("metrics.fcs_moves", ds.fcs_moves, m["fcs_moves"])
    eq("metrics.makespan", ds.makespan, m["makespan"])
    eq("metrics.steps_executed", ds.steps_executed, m["steps_executed"])
    eq("metrics.total_unit_moves", ds.total_distance, m["total_unit_moves"])
    return diffs


def _compare_central(req: Request, rec: Dict[str, Any]) -> List[str]:
    setup = _setup_exception(req, rec)
    if setup is not None:
        return setup
    g, legs = build_scenario(req)
    diffs: List[str] = []
    gr = rec["graph"]
    if gr["kind"] == "grid" and [list(c) for c in g.removed_cells()] != gr["removed"]:
        diffs.append("graph.removed differs")
    if "adjacency" in gr and [[k, v] for k, v in g.adjacency().items()] != gr["adjacency"]:
        diffs.append("graph.adjacency (Java HashSet order) differs")
    for gleg, leg in zip(rec["legs"], legs):
        res = run_leg(req, g, leg, "original")
        diffs += ["%s: %s" % (gleg["name"], d) for d in compare_leg(rec, gleg, g, leg, res)]
        if res.exception is not None:
            break
    return diffs


def test_edge_case_goldens() -> None:
    """The recorded ``edge_*`` goldens (no JDK needed) through the same comparison as the live
    test: stutter paths, empty generic graphs (render crash), planning / Lemma-6 exceptions."""
    from test_golden_central import load_golden

    reqs = edge_case_requests()
    assert len(reqs) >= 16
    failures = []
    for req in reqs:
        rec = load_golden(req["name"])
        assert rec["request"] == req
        cmp = _compare_distributed if req["variant"] == "distributed" else _compare_central
        diffs = cmp(req, rec)
        if diffs:
            failures.append("%s: %s" % (req["name"], diffs[:5]))
    assert not failures, "\n".join(failures)


@pytest.fixture(scope="module")
def live_records() -> List[Tuple[Request, Dict[str, Any]]]:
    from java_bridge import live_or_skip

    reqs = fresh_requests()
    records = live_or_skip(reqs)
    assert len(records) == len(reqs)
    return list(zip(reqs, records))


def test_enough_fresh_instances() -> None:
    reqs = fresh_requests()
    assert len(reqs) >= 100
    assert len({r["name"] for r in reqs}) == len(reqs)
    kinds = {(r["variant"], r.get("scheduler", "default"), "builder" in r,
              "vertices" in r.get("graph", {}), "paths" in r) for r in reqs}
    assert len(kinds) >= 8


@pytest.mark.java
def test_live_matches_original(live_records: List[Tuple[Request, Dict[str, Any]]]) -> None:
    failures = []
    stats = {"meets": 0, "exceptions": 0, "no_progress": 0}
    for req, rec in live_records:
        cmp = _compare_distributed if req["variant"] == "distributed" else _compare_central
        diffs = cmp(req, rec)
        if diffs:
            failures.append("%s:\n  %s" % (req["name"], "\n  ".join(diffs[:8])))
        for gleg in rec["legs"]:
            m = gleg.get("metrics") or {}
            stats["meets"] += bool(m.get("meets"))
            stats["no_progress"] += m.get("terminated") == "no_progress"
        stats["exceptions"] += rec.get("exception") is not None
    assert not failures, "%d of %d requests differ:\n%s" % (len(failures), len(live_records), "\n".join(failures))
    # the fresh set exercises the original's failure modes too
    assert stats["exceptions"] >= 1 and stats["no_progress"] >= 1, stats
