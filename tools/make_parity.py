"""Generate the JS parity fixtures ``tests/fixtures/parity/*.json`` from the Python package.

The browser engine (``docs/js/engine/``) must reproduce these outputs exactly (``npm test``, i.e.
``node --test tests/js/``). Each fixture file holds a list of *cases* (an instance in the engine's
input format, see ``docs/js/engine/README.md``, and the runs to make on it: method x compat x order
[x options]) and a deduplicated table of *outputs* produced by the Python package for those runs.

Files: ``maps.json`` (every stage of the built-in maps without random holes, option variants),
``maps-band-s{1,2,3}.json`` (every stage of the random-band city maps, hole seed 1, 2, 3),
``random.json`` (seeded random grid instances, CDC'12 or CDC'13 start/goal rules by method),
``edge.json`` (tiny and degenerate inputs, explicit paths, the bug reproductions of the goldens),
``java.json`` (``JavaHashSet``/``JavaHashMap`` operation sequences and ``JavaRandom`` streams).

How an instance maps to the Python API (the engine's semantics):

* ``{"map": id, "stage": k, "seed": s}`` -> ``solve(id, stage=k, seed=s, ...)``; with
  ``"starts"``/``"goals"`` -> ``solve(id, starts, goals, seed=s, ...)``.
* ``{"rows", "cols", "holes"?, "starts", "goals"}`` -> ``solve(graph, starts, goals, ...)`` where the
  graph is ``create_2d_grid_graph`` (no ``holes``), ``grid_with_holes`` (a list of ``[x, y]``),
  ``create_generic_2d_grid_graph_with_band_holes`` (``{"kind": "random_band", "seed"}``),
  ``create_generic_2d_grid_graph_with_holes`` (``{"kind": "random_percent", "fraction", "seed"}``)
  or ``create_generic_2d_grid_graph`` (``{"kind": "generic"}``).
* ``{"rows", "cols", "random": {"n", "holes", "seed"}}`` -> ``random_grid_instance(rows, cols, n,
  holes=holes > 0, hole_fraction=holes, seed=seed, variant=...)`` + ``solve`` (as the CLI's
  ``run --random``).
* ``{"rows", "cols", "holes"?, "paths": [[[x, y], ...], ...], "lemma6"?}`` -> ``schedule(paths, ...)``
  (after ``order_injected_paths`` when ``lemma6``).

Run options: ``tiebreak`` (matcher), ``maxSteps``/``idleLimit`` (``ordered_move``, ``distributed``),
``tieBreak`` (``algorithm2``).

Output encoding (to keep the files small): vertex-id sequences of paths and trajectories are
strings ``"<first id>:<moves>"``; a move is ``.`` (stay), ``r``/``l`` (id +1/-1), ``d``/``u``
(id +cols/-cols) or ``(<id>)`` (any other jump), and a run of k >= 2 equal single-letter moves is
written ``<k><letter>``. ``positions`` is stored per agent (the trajectory), ``T`` = number of
states (``len(positions)``). ``starts``, ``goals``,
``holes`` and ``paths`` longer than a few ids are stored once per file in ``blobs`` and referenced by
index (an integer in place of the list). ``digest`` is the first
16 hex digits of the SHA-1 of ``json.dumps([events, log, moves], separators=(",", ":"))``.

Usage::

    python tools/make_parity.py           # rewrite tests/fixtures/parity/*.json
    python tools/make_parity.py --check   # exit 1 if a fixture is not current
"""
from __future__ import annotations

import argparse
import hashlib
import json
import random
import sys
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import optimal_formation as of  # noqa: E402
from optimal_formation import check as _check  # noqa: E402
from optimal_formation import graph as _graph  # noqa: E402
from optimal_formation._java import JavaHashMap, JavaHashSet, JavaRandom, OriginalCodeError  # noqa: E402
from optimal_formation.planning import order_injected_paths  # noqa: E402

FORMAT = "optimal-formation-parity/1"
OUT_DIR = ROOT / "tests" / "fixtures" / "parity"
GROUPS = ("maps", "maps-band-s1", "maps-band-s2", "maps-band-s3", "random", "edge", "java")
BLOB_MIN = 24  # starts/goals/holes/paths whose JSON is longer than this go to the shared "blobs" table
METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")
MODES = (("original", "java"), ("fixed", "java"), ("fixed", "sorted"))
FULL_EVENTS_MAX = 1500  # store the events themselves when their JSON is at most this long

Case = Dict[str, Any]

# ---------------------------------------------------------------------------
# Encoding
# ---------------------------------------------------------------------------


def encode_seq(seq: Sequence[int], cols: int) -> str:
    """``"<first>:<moves>"`` (see module docstring)."""
    if not seq:
        return ""
    toks: List[str] = []
    for a, b in zip(seq, seq[1:]):
        d = b - a
        if d == 0:
            toks.append(".")
        elif d == 1:
            toks.append("r")
        elif d == -1:
            toks.append("l")
        elif d == cols:
            toks.append("d")
        elif d == -cols:
            toks.append("u")
        else:
            toks.append("(%d)" % b)
    out = []
    i = 0
    while i < len(toks):
        t = toks[i]
        j = i
        if len(t) == 1:
            while j + 1 < len(toks) and toks[j + 1] == t:
                j += 1
        k = j - i + 1
        out.append(("%d%s" % (k, t)) if k >= 2 else t)
        i = j + 1
    return "%d:%s" % (seq[0], "".join(out))


def decode_seq(text: str, cols: int) -> List[int]:
    """Inverse of :func:`encode_seq` (used by the self-test)."""
    if text == "":
        return []
    first, _, moves = text.partition(":")
    seq = [int(first)]
    i = 0
    while i < len(moves):
        k = 0
        while moves[i].isdigit():
            k = 10 * k + int(moves[i])
            i += 1
        k = k or 1
        c = moves[i]
        if c == "(":
            j = moves.index(")", i)
            seq.append(int(moves[i + 1:j]))
            i = j + 1
            continue
        d = {".": 0, "r": 1, "l": -1, "d": cols, "u": -cols}[c]
        for _ in range(k):
            seq.append(seq[-1] + d)
        i += 1
    return seq


def encode_positions(positions: Sequence[Sequence[int]], cols: int) -> List[str]:
    if not positions:
        return []
    n = len(positions[0])
    return [encode_seq([row[i] for row in positions], cols) for i in range(n)]


def digest(events: Any, log: Any, moves: Any) -> str:
    text = json.dumps([events, log, moves], separators=(",", ":"))
    return hashlib.sha1(text.encode("utf-8")).hexdigest()[:16]


# ---------------------------------------------------------------------------
# Running one instance with the Python package (the engine's semantics)
# ---------------------------------------------------------------------------


def _graph_of(rows: int, cols: int, holes: Any, compat: str, order: str) -> _graph.Graph:
    if holes is None:
        return _graph.create_2d_grid_graph(rows, cols, order, compat)
    if isinstance(holes, list):
        return _graph.grid_with_holes(rows, cols, [tuple(c) for c in holes], order, compat)
    kind = holes["kind"]
    if kind == "random_band":
        return _graph.create_generic_2d_grid_graph_with_band_holes(rows, cols, JavaRandom(holes["seed"]), compat, order)
    if kind == "random_percent":
        return _graph.create_generic_2d_grid_graph_with_holes(rows, cols, holes["fraction"], JavaRandom(holes["seed"]),
                                                              compat, order)
    if kind == "generic":
        return _graph.create_generic_2d_grid_graph(rows, cols, order, compat)
    raise ValueError("unknown hole kind %r" % kind)


def _sched_options(method: str, opts: Dict[str, Any]) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    if method in ("ordered_move", "distributed"):
        if "maxSteps" in opts:
            out["max_steps"] = opts["maxSteps"]
        if "idleLimit" in opts:
            out["idle_limit"] = opts["idleLimit"]
    if method == "algorithm2" and "tieBreak" in opts:
        out["tie_break"] = opts["tieBreak"]
    return out


def _error(e: BaseException) -> Dict[str, Any]:
    name = e.java_name if isinstance(e, OriginalCodeError) else "ValueError"
    sched = getattr(e, "schedule", None)
    return {"error": {"name": name, "message": str(e)},
            "positions": None if sched is None else [list(r) for r in sched.positions]}


def _outcome(g: _graph.Graph, sched: Any, starts: List[int], goals: List[int], rejected: int) -> Dict[str, Any]:
    n = len(starts)
    if starts:
        dist = _check.distance_matrix(g, starts, goals)
        ell = _check.ell(g, starts, goals, dist) or 0
        try:
            opt: Optional[int] = _check.optimal_total_distance(g, starts, goals, dist=dist)
        except ValueError:
            opt = None
    else:
        ell, opt = 0, 0
    return {
        "n": n, "starts": list(starts), "goals": list(goals), "rejected": rejected,
        "holes": [g.get_id(x, y) for x, y in g.removed_cells()],
        "paths": [list(p) for p in sched.paths],
        "positions": [list(r) for r in sched.positions],
        "makespan": sched.makespan, "totalDistance": sched.total_distance,
        "optimalTotalDistance": opt, "ell": ell, "bound": n + ell - 1 if n else 0,
        "meets": sched.meets(), "headOns": sched.head_ons(), "terminated": sched.terminated,
        "moves": sched.fcs_moves, "events": sched.events, "log": sched.log,
    }


def py_run(inst: Dict[str, Any], method: str, compat: str, order: str, opts: Dict[str, Any]) -> Dict[str, Any]:
    """Raw output of one run (ids, not encoded)."""
    tiebreak = opts.get("tiebreak", "hungarian")
    so = _sched_options(method, opts)
    variant = "distributed" if method == "distributed" else "central"
    try:
        if "paths" in inst:
            g = _graph_of(inst["rows"], inst["cols"], inst.get("holes"), compat, order)
            paths = [[g.get_id(v[0], v[1]) if isinstance(v, list) else v for v in p] for p in inst["paths"]]
            starts, goals = [p[0] for p in paths], [p[-1] for p in paths]
            if inst.get("lemma6"):
                ps = order_injected_paths(g, paths, compat=compat)
                sched = of.schedule(ps, method, compat=compat, order=order, **so)
            else:
                sched = of.schedule(paths, method, compat=compat, order=order, graph=g, **so)
            return _outcome(g, sched, starts, goals, 0)
        common = dict(method=method, compat=compat, order=order, tiebreak=tiebreak, **so)
        if "map" in inst:
            if "starts" in inst:
                res = of.solve(inst["map"], inst["starts"], inst["goals"], seed=inst.get("seed"), **common)
            else:
                res = of.solve(inst["map"], stage=inst.get("stage", 0), seed=inst.get("seed"), **common)
        elif "random" in inst:
            r = inst["random"]
            frac = r.get("holes", 0)
            g, sets = of.random_grid_instance(inst["rows"], inst["cols"], r["n"], holes=frac > 0,
                                              seed=r.get("seed", 1), variant=variant, compat=compat, order=order,
                                              hole_fraction=frac)
            res = of.solve(g, sets, **common)
        else:
            g = _graph_of(inst["rows"], inst["cols"], inst.get("holes"), compat, order)
            res = of.solve(g, inst.get("starts", []), inst.get("goals", []), **common)
    except (OriginalCodeError, ValueError) as e:
        return _error(e)
    return _outcome(res.graph, res.schedule, res.starts, res.goals, res.sets.rejected)


def encode_output(raw: Dict[str, Any], cols: int) -> Dict[str, Any]:
    if "error" in raw:
        pos = raw["positions"]
        return {"error": raw["error"], "T": None if pos is None else len(pos),
                "positions": None if pos is None else encode_positions(pos, cols)}
    out = {k: raw[k] for k in ("n", "starts", "goals", "rejected", "holes")}
    out["paths"] = [encode_seq(p, cols) for p in raw["paths"]]
    out["T"] = len(raw["positions"])
    out["positions"] = encode_positions(raw["positions"], cols)
    for k in ("makespan", "totalDistance", "optimalTotalDistance", "ell", "bound", "meets", "headOns", "terminated",
              "moves"):
        out[k] = raw[k]
    out["digest"] = digest(raw["events"], raw["log"], raw["moves"])
    ev = json.dumps(raw["events"], separators=(",", ":"))
    if len(ev) <= FULL_EVENTS_MAX:
        out["events"] = raw["events"]
    return out


# ---------------------------------------------------------------------------
# The case matrix
# ---------------------------------------------------------------------------


def _case(cid: str, cols: int, inst: Dict[str, Any], opts: Optional[Dict[str, Any]] = None,
          methods: Sequence[str] = METHODS, modes: Sequence[Tuple[str, str]] = MODES, quick: bool = False) -> Case:
    return {"id": cid, "cols": cols, "instance": inst, "opts": dict(opts or {}),
            "runs": [[m, c, o] for m in methods for c, o in modes], "quick": quick}


def map_cases(band_seed: Optional[int] = None) -> List[Case]:
    """Built-in maps: ``band_seed=None`` -> the maps without random holes (plus option variants);
    otherwise the random-band maps with that seed."""
    out: List[Case] = []
    for mid in of.list_maps():
        m = of.load_map(mid)
        if not m.stages:
            if band_seed is not None:
                continue
            # graph-only maps: a few explicit pairs
            free = m.vertices()
            k = min(6, len(free) // 2)
            starts = [list(c) for c in free[:k]]
            goals = [list(c) for c in free[-k:]][::-1]
            out.append(_case("%s/pairs" % mid, m.cols, {"map": mid, "starts": starts, "goals": goals}, quick=True))
            continue
        if (m.holes.kind == "random_band") != (band_seed is not None):
            continue
        seeds: List[Optional[int]] = [band_seed] if band_seed is not None else [None]
        for k, st in enumerate(m.stages):
            for s in seeds:
                inst: Dict[str, Any] = {"map": mid, "stage": k}
                cid = "%s/%s" % (mid, st.name)
                if s is not None:
                    inst["seed"] = s
                    cid += "/s%d" % s
                out.append(_case(cid, m.cols, inst, quick=st.n <= 40))
    if band_seed is not None:
        return out
    # option variants on the paper example (CDC'12 Fig. 1 / Table I)
    out.append(_case("paper-example/lexmin", 7, {"map": "paper-example"}, {"tiebreak": "lexmin"}, quick=True))
    out.append(_case("paper-example/table1", 7, {"map": "paper-example"}, {"tieBreak": "high"},
                     methods=("algorithm2",), quick=True))
    out.append(_case("paper-example/by-name", 7, {"map": "paper-example", "stage": "createExampleGridSystem"},
                     methods=("ordered_move",), quick=True))
    out.append(_case("uiuc/max-steps-3", 21, {"map": "uiuc", "stage": 2}, {"maxSteps": 3},
                     methods=("ordered_move", "distributed"), quick=True))
    out.append(_case("uiuc/plan-only", 21, {"map": "uiuc", "stage": 0}, {"maxSteps": 0},
                     methods=("ordered_move", "distributed"), quick=True))
    return out


def random_cases() -> List[Case]:
    rnd = random.Random(20121210)
    out: List[Case] = []
    fixed_specs = [
        (3, 3, 2, 0.0), (3, 3, 5, 0.0), (4, 4, 6, 0.2), (5, 5, 3, 0.0), (5, 5, 8, 0.2), (5, 5, 12, 0.0),
        (6, 9, 10, 0.1), (8, 8, 10, 0.0), (8, 8, 20, 0.2), (8, 8, 30, 0.35), (10, 10, 30, 0.2),
        (10, 10, 45, 0.0), (1, 8, 3, 0.0), (8, 1, 3, 0.0), (2, 9, 5, 0.0), (7, 3, 6, 0.1),
        (21, 21, 10, 0.2), (21, 21, 30, 0.0), (21, 21, 75, 0.2), (21, 21, 150, 0.0), (21, 21, 150, 0.2),
        (12, 30, 40, 0.1), (15, 40, 100, 0.2), (20, 20, 100, 0.0), (28, 72, 155, 0.05),
        (3, 3, 10, 0.0), (4, 4, 14, 0.3), (2, 2, 3, 0.0),
    ]
    for k, (r, c, n, h) in enumerate(fixed_specs):
        seeds = [1, 2] if r * c <= 120 else [rnd.randint(1, 10 ** 6)]
        for s in seeds:
            inst = {"rows": r, "cols": c, "random": {"n": n, "holes": h, "seed": s}}
            out.append(_case("random/%dx%d/n%d/h%g/s%d" % (r, c, n, h, s), c, inst, quick=r * c <= 64))
    for k in range(24):
        r, c = rnd.randint(2, 14), rnd.randint(2, 14)
        n = rnd.randint(1, max(1, r * c // 3))
        h = rnd.choice([0.0, 0.0, 0.1, 0.2, 0.3])
        s = rnd.randint(1, 10 ** 9)
        inst = {"rows": r, "cols": c, "random": {"n": n, "holes": h, "seed": s}}
        out.append(_case("random/mix%02d/%dx%d/n%d/h%g" % (k, r, c, n, h), c, inst, quick=r * c <= 64))
    # the golden recorder's bug reproduction (double grant on a random 21x21 with holes)
    out.append(_case("golden/bug_distributed_random_holes_n150_s4", 21,
                     {"rows": 21, "cols": 21, "random": {"n": 150, "holes": 0.2, "seed": 4}}))
    out.append(_case("golden/edge_plan_one_column", 1,
                     {"rows": 5, "cols": 1, "random": {"n": 1, "holes": 0.2, "seed": 641251402}},
                     {"tiebreak": "lexmin"}, quick=True))
    out.append(_case("golden/edge_plan_one_column_distributed", 1,
                     {"rows": 4, "cols": 1, "random": {"n": 1, "holes": 0, "seed": 5}}, quick=True))
    return out


def _golden_paths(name: str) -> Dict[str, Any]:
    d = json.loads((ROOT / "tests" / "fixtures" / "golden" / (name + ".json")).read_text(encoding="utf-8"))
    req = d["request"]
    inst: Dict[str, Any] = {"rows": req["graph"]["rows"], "cols": req["graph"]["cols"],
                            "paths": [[list(v) for v in p] for p in req["paths"]]}
    if req.get("lemma6"):
        inst["lemma6"] = True
    return inst


def edge_cases() -> List[Case]:
    E = []
    add = E.append
    q = dict(quick=True)
    add(_case("empty/3x3", 3, {"rows": 3, "cols": 3, "starts": [], "goals": []}, **q))
    add(_case("empty/all-holes-1x1", 1, {"rows": 1, "cols": 1, "holes": [[0, 0]], "starts": [], "goals": []}, **q))
    add(_case("empty/all-holes-2x2", 2, {"rows": 2, "cols": 2, "holes": [[0, 0], [1, 0], [0, 1], [1, 1]],
                                         "starts": [], "goals": []}, **q))
    add(_case("empty/random-holes-100-1x1", 1, {"rows": 1, "cols": 1, "random": {"n": 0, "holes": 1.0, "seed": 578}}, **q))
    add(_case("empty/random-holes-100-2x2", 2, {"rows": 2, "cols": 2, "random": {"n": 0, "holes": 1.0, "seed": 1}}, **q))
    add(_case("empty/random-holes-100-2x2-pairs", 2, {"rows": 2, "cols": 2, "random": {"n": 1, "holes": 1.0, "seed": 1}}, **q))
    add(_case("single/self-pair-1x1", 1, {"rows": 1, "cols": 1, "starts": [[0, 0]], "goals": [[0, 0]]}, **q))
    add(_case("single/1x2", 2, {"rows": 1, "cols": 2, "starts": [[0, 0]], "goals": [[1, 0]]}, **q))
    add(_case("swap/1x2", 2, {"rows": 1, "cols": 2, "starts": [[0, 0], [1, 0]], "goals": [[1, 0], [0, 0]]}, **q))
    add(_case("swap/1x3-ends", 3, {"rows": 1, "cols": 3, "starts": [[0, 0], [2, 0]], "goals": [[2, 0], [0, 0]]}, **q))
    add(_case("line/1x6-shift", 6, {"rows": 1, "cols": 6, "starts": [[0, 0], [1, 0], [2, 0]],
                                    "goals": [[3, 0], [4, 0], [5, 0]]}, **q))
    add(_case("overlap/4x4-chain", 4, {"rows": 4, "cols": 4, "starts": [[0, 0], [1, 0], [2, 0]],
                                       "goals": [[1, 0], [2, 0], [3, 0]]}, **q))
    add(_case("overlap/4x4-rotate", 4, {"rows": 4, "cols": 4, "starts": [[0, 0], [1, 0], [1, 1], [0, 1]],
                                        "goals": [[1, 0], [1, 1], [0, 1], [0, 0]]}, **q))
    add(_case("one-column/3x1", 1, {"rows": 3, "cols": 1, "starts": [[0, 0]], "goals": [[0, 2]]}, **q))
    add(_case("one-column/5x1-two", 1, {"rows": 5, "cols": 1, "starts": [[0, 0], [0, 1]], "goals": [[0, 3], [0, 4]]}, **q))
    add(_case("one-row/1x5", 5, {"rows": 1, "cols": 5, "starts": [[0, 0], [1, 0]], "goals": [[3, 0], [4, 0]]}, **q))
    add(_case("disconnected/wall", 3, {"rows": 3, "cols": 3, "holes": [[1, 0], [1, 1], [1, 2]],
                                       "starts": [[0, 0]], "goals": [[2, 2]]}, **q))
    add(_case("invalid/duplicate-start", 3, {"rows": 3, "cols": 3, "starts": [[0, 0], [0, 0]],
                                             "goals": [[1, 1], [2, 2]]}, **q))
    add(_case("invalid/duplicate-goal", 3, {"rows": 3, "cols": 3, "starts": [[0, 0], [1, 0]],
                                            "goals": [[2, 2], [2, 2]]}, **q))
    add(_case("invalid/out-of-range", 3, {"rows": 3, "cols": 3, "starts": [[5, 0]], "goals": [[0, 2]]}, **q))
    add(_case("invalid/negative", 3, {"rows": 3, "cols": 3, "starts": [[0, 1]], "goals": [[-1, 2]]}, **q))
    add(_case("invalid/start-on-hole", 3, {"rows": 3, "cols": 3, "holes": [[1, 1]], "starts": [[1, 1]],
                                           "goals": [[2, 2]]}, **q))
    add(_case("invalid/unequal", 3, {"rows": 3, "cols": 3, "starts": [[0, 0], [1, 0]], "goals": [[2, 2]]}, **q))
    add(_case("ids/4x4", 4, {"rows": 4, "cols": 4, "starts": [1, 2, 6], "goals": [16, 15, 11]}, **q))
    add(_case("holes/generic-12x16", 16, {"rows": 12, "cols": 16, "holes": {"kind": "generic"},
                                          "starts": [[0, 0], [1, 0], [2, 0], [0, 1]],
                                          "goals": [[15, 11], [14, 11], [13, 11], [15, 10]]}, **q))
    add(_case("holes/band-28x60", 60, {"rows": 28, "cols": 60, "holes": {"kind": "random_band", "seed": 7},
                                       "starts": [[c, 2] for c in range(0, 60, 6)],
                                       "goals": [[c, 25] for c in range(3, 60, 6)]}))
    add(_case("holes/percent-6x6", 6, {"rows": 6, "cols": 6, "holes": {"kind": "random_percent", "fraction": 0.3,
                                                                          "seed": 11},
                                       "starts": [[0, 0], [5, 0]], "goals": [[0, 5], [5, 5]]}, **q))
    add(_case("holes/percent-1x1-all", 1, {"rows": 1, "cols": 1, "holes": {"kind": "random_percent", "fraction": 1.0,
                                                                              "seed": 3},
                                           "starts": [], "goals": []}, **q))
    add(_case("corridor/bottleneck", 7, {"rows": 3, "cols": 7, "holes": [[3, 0], [3, 2]],
                                         "starts": [[0, 0], [0, 1], [0, 2], [1, 1]],
                                         "goals": [[6, 0], [6, 1], [6, 2], [5, 1]]}, **q))
    add(_case("stutter/ordered-meet", 4, {"rows": 4, "cols": 4, "starts": [[1, 0], [0, 1], [0, 3]],
                                          "goals": [[3, 1], [3, 2], [1, 2]]}, **q))
    # golden bug reproductions and degenerate inputs given as paths
    for name in ("bug_central_meet_4x4__lemma6", "bug_central_meet_4x4__ordered", "bug_distributed_double_grant_2x5",
                 "bug_distributed_tiebreak_1_vs_17", "bug_distributed_tiebreak_3_vs_17", "edge_stutter_52"):
        inst = _golden_paths(name)
        add(_case("golden/" + name, inst["cols"], inst, **q))
    add(_case("golden/edge_stutter_idle1", 2, _golden_paths("edge_stutter_idle1"), {"idleLimit": 1}, **q))
    add(_case("golden/edge_stutter_distributed", 3, _golden_paths("edge_stutter_distributed"), {"idleLimit": 1}, **q))
    add(_case("golden/edge_lemma6_swap", 2, {"rows": 1, "cols": 2, "paths": [[[0, 0], [1, 0]], [[1, 0], [0, 0]]],
                                             "lemma6": True}, **q))
    add(_case("paths/swap-no-lemma6", 2, {"rows": 1, "cols": 2, "paths": [[[0, 0], [1, 0]], [[1, 0], [0, 0]]]}, **q))
    add(_case("paths/empty-path-set", 3, {"rows": 3, "cols": 3, "paths": []}, **q))
    add(_case("paths/not-optimal", 3, {"rows": 3, "cols": 3,
                                       "paths": [[[0, 0], [1, 0], [2, 0], [2, 1]], [[2, 1], [1, 1], [0, 1], [0, 0]]]}, **q))
    add(_case("paths/ids", 3, {"rows": 3, "cols": 3, "paths": [[1, 2, 3], [4, 5, 6]]}, **q))
    add(_case("paths/holes-lemma6", 4, {"rows": 4, "cols": 4, "holes": [[1, 1]],
                                        "paths": [[[0, 0], [1, 0], [2, 0]], [[0, 1], [0, 2], [1, 2]]], "lemma6": True},
              **q))
    # Lemma 6 on input that is not a shortest path set: a non-simple path, and simple paths whose
    # union has a directed cycle (fixed: ValueError; original: the Java result)
    add(_case("paths/lemma6-non-simple", 3, {"rows": 3, "cols": 3, "paths": [[5, 2, 5, 4]], "lemma6": True}, **q))
    add(_case("paths/lemma6-cyclic-union", 3, {"rows": 3, "cols": 3, "paths": [[4, 7, 8], [7, 4, 5, 8, 9, 6],
                                                                             [5, 8, 9, 6, 3]], "lemma6": True},
              **q))
    # a path step that is not an edge (fixed: ValueError for every method; original: teleports)
    add(_case("paths/lemma6-non-edge", 4, {"rows": 1, "cols": 4, "paths": [[1, 3], [2, 4]], "lemma6": True}, **q))
    # the strict Schedule 5 has a head-on swap but no meet (fixed schedule5: ValueError at t=2)
    add(_case("paths/schedule5-head-on-only", 3, {"rows": 1, "cols": 3, "paths": [[1, 2, 3], [3, 2]]}, **q))
    # Algorithm 2's switch partner on a distance tie: the lower index (q1 before q2)
    add(_case("paths/algorithm2-partner-tie", 3, {"rows": 3, "cols": 3, "paths": [[5], [4, 5, 6], [2, 5, 8]]}, **q))
    # a generic graph with exactly one vertex: the original's render must not throw (Q32 boundary)
    add(_case("single/generic-one-vertex", 1, {"rows": 1, "cols": 1,
                                               "holes": {"kind": "random_percent", "fraction": 0.0, "seed": 1},
                                               "starts": [[0, 0]], "goals": [[0, 0]]}, **q))
    return E


# ---------------------------------------------------------------------------
# Java collection / random cases
# ---------------------------------------------------------------------------


def _hash_ops(rnd: random.Random, kind: str, keys: Callable[[], int], n_ops: int, p_remove: float,
              p_clear: float, snap_every: int, values: bool) -> Dict[str, Any]:
    """A random op sequence; ops are [0, k] add/put (with [0, k, v] for maps), [1, k] remove, [2] clear."""
    m: Any = JavaHashMap(kind) if values else JavaHashSet(key_kind=kind)
    ops: List[List[int]] = []
    snaps: List[List[Any]] = []
    present: List[int] = []
    for i in range(n_ops):
        x = rnd.random()
        if x < p_clear:
            ops.append([2])
            m.clear()
            present = []
        elif x < p_clear + p_remove and present:
            k = rnd.choice(present) if rnd.random() < 0.8 else keys()
            ops.append([1, k])
            m.remove(k)
            if k in present:
                present.remove(k)
        else:
            k = keys()
            if values:
                v = rnd.randint(0, 99)
                ops.append([0, k, v])
                m.put(k, v)
            else:
                ops.append([0, k])
                m.add(k)
            if k not in present:
                present.append(k)
        if (i + 1) % snap_every == 0:
            snaps.append([i, m.items() if values else m.to_list()])
    final = [list(t) for t in m.items()] if values else m.to_list()
    return {"kind": kind, "map": values, "ops": ops, "snaps": [[i, [list(t) for t in s] if values else s] for i, s in snaps],
            "final": final, "capacity": m.capacity, "size": len(m)}


def java_cases() -> Dict[str, Any]:
    rnd = random.Random(1210)
    seqs = []

    def rng_keys(lo: int, hi: int) -> Callable[[], int]:
        return lambda: rnd.randint(lo, hi)

    def coll(mod: int, spread: int) -> Callable[[], int]:
        off = rnd.randint(0, mod - 1)
        return lambda: off + mod * rnd.randint(0, spread)

    specs = [
        ("int", rng_keys(0, 40), 120, 0.3, 0.0, 10, False),
        ("int", rng_keys(-500, 500), 300, 0.25, 0.01, 25, False),
        ("int", rng_keys(0, 5000), 600, 0.2, 0.0, 50, False),
        ("int", coll(64, 40), 300, 0.2, 0.0, 15, False),
        ("int", coll(128, 30), 400, 0.3, 0.0, 20, False),
        ("int", coll(256, 12), 500, 0.35, 0.0, 25, False),
        ("int", coll(16, 200), 400, 0.25, 0.0, 20, False),
        ("int", rng_keys(-(2 ** 31), 2 ** 31 - 1), 300, 0.2, 0.0, 30, False),
        ("int", rng_keys(65530, 65600), 200, 0.3, 0.0, 20, False),
        ("identity", rng_keys(1, 3000), 300, 0.2, 0.0, 15, False),
        ("identity", rng_keys(1, 400), 500, 0.35, 0.005, 25, False),
        ("identity", rng_keys(1, 60), 200, 0.45, 0.0, 10, False),
        ("int", rng_keys(0, 200), 300, 0.3, 0.02, 25, True),
        ("int", coll(64, 50), 300, 0.25, 0.0, 25, True),
    ]
    for k, (kind, keys, n_ops, pr, pc, se, values) in enumerate(specs):
        d = _hash_ops(rnd, kind, keys, n_ops, pr, pc, se, values)
        d["id"] = "hash%02d" % k
        seqs.append(d)
    # bulk: identity sets filled in order (the standalone-goal / start-set pattern), int sets 0..n
    bulk = []
    for n in (0, 1, 7, 8, 9, 13, 64, 65, 100, 155, 400):
        s = JavaHashSet(key_kind="identity")
        keys = rnd.sample(range(1, 3000), n)
        for x in keys:
            s.add(x)
        bulk.append({"kind": "identity", "keys": keys, "order": s.to_list(), "capacity": s.capacity})
    for n in (5, 13, 50, 300):
        keys = rnd.sample(range(0, 10000), n)
        s = JavaHashSet()
        for x in keys:
            s.add(x)
        bulk.append({"kind": "int", "keys": keys, "order": s.to_list(), "capacity": s.capacity})
    for n in (3, 20, 100):
        keys = rnd.sample(range(0, 2000), n)
        s = JavaHashSet(keys)
        bulk.append({"kind": "int", "collection": True, "keys": keys, "order": s.to_list(), "capacity": s.capacity})

    randoms = []
    for seed in (0, 1, 2, 42, -7, 2 ** 40 + 5, 123456789, -(2 ** 62)):
        r = JavaRandom(seed)
        rec: Dict[str, Any] = {"seed": str(seed)}
        rec["nextDouble"] = [r.next_double() for _ in range(12)]
        rec["nextInt"] = [r.next_int() for _ in range(6)]
        bounds = [1, 2, 3, 7, 16, 21, 100, 1 << 20, 1000000007, 2 ** 30, 2 ** 31 - 1]
        rec["bounds"] = bounds
        rec["nextIntBound"] = [r.next_int(b) for b in bounds]
        rec["nextLong"] = [str(r.next_long()) for _ in range(4)]
        rec["nextBoolean"] = [r.next_boolean() for _ in range(5)]
        rec["nextFloat"] = [r.next_float() for _ in range(4)]
        rec["mathRandomTimes21"] = [int(r.random() * 21) for _ in range(10)]
        randoms.append(rec)

    adjacency = []
    for rows, cols, holes in ((1, 1, []), (2, 3, []), (3, 1, []), (4, 5, [(1, 1), (2, 2)]), (6, 7, [(3, 1), (4, 1), (4, 2), (2, 3), (3, 5)])):
        for compat in ("original", "fixed"):
            g = _graph.grid_with_holes(rows, cols, holes, "java", compat)
            adjacency.append({"rows": rows, "cols": cols, "holes": [list(h) for h in holes], "compat": compat,
                              "adj": [[k, list(v)] for k, v in g.adjacency().items()]})
    for rows, cols in ((21, 21), (28, 72), (30, 61)):
        g = _graph.create_2d_grid_graph(rows, cols, "java")
        text = json.dumps([[k, list(v)] for k, v in g.adjacency().items()], separators=(",", ":"))
        adjacency.append({"rows": rows, "cols": cols, "holes": [], "compat": "fixed",
                          "sha1": hashlib.sha1(text.encode()).hexdigest()})
    return {"hash": seqs, "bulk": bulk, "random": randoms, "adjacency": adjacency}


# ---------------------------------------------------------------------------
# Files
# ---------------------------------------------------------------------------


def cases(group: str) -> List[Case]:
    if group.startswith("maps-band-s"):
        return map_cases(int(group[len("maps-band-s"):]))
    return {"maps": map_cases, "random": random_cases, "edge": edge_cases}[group]()


def run_case(case: Case) -> List[Tuple[List[Any], Dict[str, Any]]]:
    out = []
    for m, c, o in case["runs"]:
        raw = py_run(case["instance"], m, c, o, case["opts"])
        out.append(([m, c, o], encode_output(raw, case["cols"])))
    return out


def build_group(group: str, only: Optional[Callable[[Case], bool]] = None) -> Dict[str, Any]:
    """The fixture content of ``group`` (``only``: restrict to some cases, for quick checks)."""
    if group == "java":
        return {"format": FORMAT, "group": group, **java_cases()}
    outputs: List[Dict[str, Any]] = []
    index: Dict[str, int] = {}
    blobs: List[Any] = []
    blob_index: Dict[str, int] = {}
    recs = []

    def share(enc: Dict[str, Any]) -> Dict[str, Any]:
        out = dict(enc)
        for k in ("starts", "goals", "holes", "paths"):
            if k in out:
                text = _dumps(out[k])
                if len(text) > BLOB_MIN:
                    b = blob_index.get(text)
                    if b is None:
                        b = blob_index[text] = len(blobs)
                        blobs.append(out[k])
                    out[k] = b
        return out

    for case in cases(group):
        if only is not None and not only(case):
            continue
        runs = []
        for spec, enc in run_case(case):
            enc = share(enc)
            key = json.dumps(enc, sort_keys=True, separators=(",", ":"))
            k = index.get(key)
            if k is None:
                k = index[key] = len(outputs)
                outputs.append(enc)
            runs.append(spec + [k])
        rec = {"id": case["id"], "cols": case["cols"], "instance": case["instance"]}
        if case["opts"]:
            rec["opts"] = case["opts"]
        if case["quick"]:
            rec["quick"] = True
        rec["runs"] = runs
        recs.append(rec)
    return {"format": FORMAT, "group": group, "cases": recs, "outputs": outputs, "blobs": blobs}


def _dumps(x: Any) -> str:
    return json.dumps(x, separators=(",", ":"), ensure_ascii=True)


def render(content: Dict[str, Any]) -> str:
    """One line per case / output / sequence, so that diffs stay readable."""
    head = {k: v for k, v in content.items() if not isinstance(v, list)}
    lines = ["{" + _dumps(head)[1:-1]]
    for k, v in content.items():
        if not isinstance(v, list):
            continue
        lines.append(',"%s":[' % k)
        lines.append(",\n".join(_dumps(item) for item in v))
        lines.append("]")
    return "\n".join(lines) + "}\n"


def path_of(group: str) -> Path:
    return OUT_DIR / ("%s.json" % group)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--check", action="store_true", help="only check that the fixtures are current")
    ap.add_argument("groups", nargs="*", default=list(GROUPS), help="subset of %s" % (GROUPS,))
    args = ap.parse_args(argv)
    bad = 0
    for g in args.groups:
        text = render(build_group(g))
        p = path_of(g)
        if args.check:
            if not p.is_file() or p.read_text(encoding="utf-8") != text:
                sys.stderr.write("%s is not current; run python tools/make_parity.py\n" % p.relative_to(ROOT))
                bad = 1
            continue
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding="utf-8")
        sys.stdout.write("wrote %s (%d bytes)\n" % (p.relative_to(ROOT), len(text.encode("utf-8"))))
    return bad


if __name__ == "__main__":
    sys.exit(main())
