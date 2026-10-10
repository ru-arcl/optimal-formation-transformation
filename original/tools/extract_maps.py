#!/usr/bin/env python3
"""Extract the hard-coded scenarios of the original Java code into ``optimal_formation/data/maps``.

The original demos hard-code every scenario as a sequence of ``addStartAndEnd(sx, sy, ex, ey)``
calls inside ``FormationControlSystem`` methods (``doUtoI``, ``doCAtoCH``, ...) and build their
graphs with ``Graph.create2DGridGraph`` / ``createExampleGeneric2DGridGraph`` /
``createGeneric2DGridGraph`` / ``createGeneric2DGridGraphWithHoles``. This script parses those
literals out of the verbatim sources and replays the Java semantics exactly:

* ``Graph.getId(x, y) = y*cols + x + 1`` with no bounds check (Graph.java:239-241);
* ``Graph.removeVertex(row, col)`` takes ``(y, x)`` (Graph.java:42-43);
* ``addStartAndEnd`` silently rejects a pair whose start or goal is missing from the graph, or
  whose start (goal) is already a start (goal) (FormationControlSystem.java:2818-2849).

Every hard-coded call is accepted (checked here; the script fails otherwise), so each stage's
``starts[i]``/``goals[i]`` is simply the i-th call. Agents are unlabeled in the algorithm; the
pairing only records source order.

Usage (from the repository root)::

    python3 original/tools/extract_maps.py                  # reads original/java/src/projects/formation
    python3 original/tools/extract_maps.py --source DIR     # DIR contains system/FormationControlSystem.java
    python3 original/tools/extract_maps.py --check          # compare with the committed JSON, write nothing

The video-derived map ``cambridge-champaign-video.json`` is produced by
``original/tools/extract_video_holes.py`` and is not touched here (its stages are checked against
``cambridge-champaign.json`` by the tests).
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
DEFAULT_SOURCE = REPO / "original" / "java" / "src" / "projects" / "formation"
DEFAULT_OUT = REPO / "optimal_formation" / "data" / "maps"

# Paths written into the JSON (relative to the repository root).
FCS_REL = "original/java/src/projects/formation/system/FormationControlSystem.java"
GRAPH_REL = "original/java/src/projects/formation/system/Graph.java"
UI_REL = "original/java/src/projects/formation/ui"

SCHEMA_VERSION = 1
COORDINATES = ("x = column (0..cols-1, rightward), y = row (0..rows-1, downward), origin = top-left "
               "vertex as drawn; vertex id = y*cols + x + 1 (Graph.java:239-241). "
               "addStartAndEnd(sx, sy, ex, ey) takes (x, y); Graph.removeVertex(row, col) takes (y, x).")

Cell = Tuple[int, int]


# --------------------------------------------------------------------------- Java source parsing
class JavaSource:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.lines = path.read_text(encoding="utf-8", errors="replace").split("\n")

    def method_span(self, name: str, signature: Optional[str] = None) -> Tuple[int, int]:
        """1-based inclusive line span of method ``name`` (first match, or the one whose header
        contains ``signature``)."""
        pat = re.compile(r"^\s*(public|private|protected)\s+(static\s+)?[\w<>\[\]]+\s+" + re.escape(name) + r"\s*\(")
        for i, line in enumerate(self.lines):
            if pat.search(line) and (signature is None or signature in line):
                depth, started = 0, False
                for j in range(i, len(self.lines)):
                    code = self.lines[j].split("//", 1)[0]
                    depth += code.count("{") - code.count("}")
                    started = started or "{" in code
                    if started and depth == 0:
                        return i + 1, j + 1
        raise KeyError(f"method {name} not found in {self.path}")

    def body(self, span: Tuple[int, int]) -> List[Tuple[int, str]]:
        return [(k + 1, self.lines[k]) for k in range(span[0] - 1, span[1])]


CALL = re.compile(r"^\s*addStartAndEnd\(\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*\)\s*;\s*(//.*)?$")
REMOVE = re.compile(r"^\s*g\.removeVertex\(([^,]+),([^)]+)\)\s*;\s*$")


def add_calls(src: JavaSource, span: Tuple[int, int]) -> List[Tuple[int, Tuple[int, int, int, int]]]:
    """Every live ``addStartAndEnd(int literal x4);`` line in the span. Any other live occurrence
    of ``addStartAndEnd`` is an error (so nothing is silently skipped)."""
    out = []
    for ln, line in src.body(span):
        code = line.split("//", 1)[0]
        if "addStartAndEnd" not in code:
            continue
        m = CALL.match(line)
        if not m:
            raise ValueError(f"{src.path}:{ln}: unparsed addStartAndEnd call: {line.strip()}")
        out.append((ln, tuple(int(v) for v in m.groups()[:4])))
    return out


def remove_calls(src: JavaSource, span: Tuple[int, int], rows: int, cols: int) -> List[Tuple[int, int]]:
    """``(row, col)`` arguments of live ``g.removeVertex(row, col)`` lines, evaluated with Java int
    arithmetic (only + - * / on non-negative ints occur)."""
    out = []
    for ln, line in src.body(span):
        code = line.split("//", 1)[0]
        if "removeVertex" not in code:
            continue
        m = REMOVE.match(code)
        if not m:
            raise ValueError(f"{src.path}:{ln}: unparsed removeVertex call: {line.strip()}")
        vals = []
        for expr in m.groups():
            py = expr.replace("/", "//")
            if not re.fullmatch(r"[\s\w+\-*/]+", py):
                raise ValueError(expr)
            vals.append(int(eval(py, {"__builtins__": {}}, {"rows": rows, "cols": cols})))  # noqa: S307
        out.append((vals[0], vals[1]))
    return out


# --------------------------------------------------------------------------- Java semantics
def id_to_xy(vid: int, cols: int) -> Cell:
    return ((vid - 1) % cols, (vid - 1) // cols)


def emulate_removals(rows: int, cols: int, rc: Sequence[Tuple[int, int]]) -> List[Cell]:
    """Graph.removeVertex(row, col) -> id = getId(col, row) (Graph.java:42-50); removing a missing
    id is a no-op on idVertexMap. Returns removed cells in call order, duplicates dropped."""
    out: List[Cell] = []
    for r, c in rc:
        cell = id_to_xy(r * cols + c + 1, cols)
        if not (0 <= cell[1] < rows):
            raise ValueError(f"removeVertex({r},{c}) outside a {rows}x{cols} grid")
        if cell not in out:
            out.append(cell)
    return out


def emulate_add(rows: int, cols: int, holes: Sequence[Cell],
                calls: Sequence[Tuple[int, Tuple[int, int, int, int]]]) -> Tuple[List[Cell], List[Cell]]:
    """Replay addStartAndEnd (FormationControlSystem.java:2818-2849) and require every call to be
    accepted without coordinate aliasing."""
    ids = {y * cols + x + 1 for y in range(rows) for x in range(cols)} - {y * cols + x + 1 for x, y in holes}
    s_ids, g_ids, starts, goals = set(), set(), [], []
    for ln, (sx, sy, ex, ey) in calls:
        if not (0 <= sx < cols and 0 <= ex < cols and 0 <= sy < rows and 0 <= ey < rows):
            raise ValueError(f"line {ln}: coordinate outside the grid (would alias through getId)")
        si, gi = sy * cols + sx + 1, ey * cols + ex + 1
        if si not in ids or gi not in ids:
            raise ValueError(f"line {ln}: start/goal on a missing vertex (silently rejected by Java)")
        if si in s_ids or gi in g_ids:
            raise ValueError(f"line {ln}: duplicate start/goal (silently rejected by Java)")
        s_ids.add(si)
        g_ids.add(gi)
        starts.append((sx, sy))
        goals.append((ex, ey))
    return starts, goals


# --------------------------------------------------------------------------- scenario table
UIUC_GUI = {"variant": "centralized", "exposed": True, "button": "Launch 'UIUC' simulation",
            "path": "ui/DemoApplet.java:97,191-199 -> ui/SimuWindow.java:34-39 (UIUC=1) -> doUIUC"}
UIUC2_GUI = {"variant": "centralized", "exposed": True, "button": "Launch 'UIUC' simulation 2",
             "path": "ui/DemoApplet.java:104,201-209 -> ui/SimuWindow.java:40-45 (UIUC=2) -> doUIUC2"}


def city_gui(button: Optional[str], uiuc: int, lines: str, applet: Optional[str]) -> Dict:
    if button is None:
        return {"variant": "centralized", "exposed": False, "button": None,
                "path": f"ui/SimuWindow.java:{lines} (UIUC={uiuc}); no DemoApplet button passes UIUC={uiuc} "
                        "(buttons pass 0-8, ui/DemoApplet.java:183-269)"}
    return {"variant": "centralized", "exposed": True, "button": button,
            "path": f"ui/DemoApplet.java:{applet} -> ui/SimuWindow.java:{lines} (UIUC={uiuc})"}


# (id, title, rows, cols, stages [(method, label)], gui, cycle_driver, quirks, notes)
CITY = [
    ("cambridge-champaign", "CAMBRIDGE <-> CHAMPAIGN (the demo video)", 28, 72,
     [("doCAtoCH", "CAMBRIDGE -> CHAMPAIGN"), ("doCHtoCA", "CHAMPAIGN -> CAMBRIDGE")],
     city_gui("CHAMPAIGN - CAMBRIDGE", 3, "47-57", "111,211-219"), 4,
     ["The button is labelled 'CHAMPAIGN - CAMBRIDGE' but the first stage starts at CAMBRIDGE "
      "(every other button names the starting word first)."],
     "This is the scenario of the demo video (video.mp4); see cambridge-champaign-video.json for "
     "the hole realization read off the video."),
    ("siebel-talbot", "SIEBEL <-> TALBOT", 28, 72,
     [("doTalToSie", "SIEBEL -> TALBOT"), ("doSieToTal", "TALBOT -> SIEBEL")],
     city_gui("SIEBEL - TALBOT", 4, "58-68", "118,221-229"), 5,
     ["Method names are inverted relative to their data: doTalToSie moves SIEBEL (bottom, rows 18-24) "
      "to TALBOT (top, rows 3-9); doSieToTal moves TALBOT to SIEBEL."],
     "UIUC buildings (Siebel Center, Talbot Laboratory)."),
    ("urbana-maui", "URBANA <-> CDC-MAUI", 28, 59,
     [("doUrbanaToMaui", "URBANA -> CDC-MAUI"), ("doMauiToUrbana", "CDC-MAUI -> URBANA")],
     city_gui("URBANA - CDC-MAUI", 5, "69-79", "125,231-239"), 6,
     ["Hole band x range is hard-coded to [0,72) although cols = 59: in the original, x >= 59 aliases "
      "through Graph.getId into row y+1 (holes may appear in row 17, columns 0-12)."],
     "CDC 2012 was held in Maui."),
    ("champaign-pittsburgh", "CHAMPAIGN <-> PITTSBURGH", 28, 68,
     [("doCP", "CHAMPAIGN -> PITTSBURGH"), ("doPC", "PITTSBURGH -> CHAMPAIGN")],
     city_gui("CHAMPAIGN - PITTSBURGH", 6, "80-90", "132,241-249"), 7,
     ["Hole band x range [0,72) on 68 columns: x >= 68 aliases into row y+1 (row 17, columns 0-3)."],
     ""),
    ("evanston-cambridge", "EVANSTON <-> CAMBRIDGE", 30, 61,
     [("doCE", "EVANSTON -> CAMBRIDGE"), ("doEC", "CAMBRIDGE -> EVANSTON")],
     city_gui("EVANSTON - CAMBRIDGE", 7, "91-101", "139,251-259"), 8,
     ["Hole band x range [0,72) on 61 columns: x >= 61 aliases into row y+1 (row 17, columns 0-10).",
      "Letter order of the method names is not a reliable direction: doCE goes EVANSTON -> CAMBRIDGE "
      "while doCP goes CHAMPAIGN -> PITTSBURGH."],
     ""),
    ("minnesota-cambridge", "MINNESOTA <-> CAMBRIDGE", 28, 67,
     [("doMNToCA", "MINNESOTA -> CAMBRIDGE"), ("doCAToMN", "CAMBRIDGE -> MINNESOTA")],
     city_gui("MINNESOTA - CAMBRIDGE", 8, "102-112", "146,261-269"), 9,
     ["Hole band x range [0,72) on 67 columns: x >= 67 aliases into row y+1 (row 17, columns 0-4)."],
     ""),
    ("buffalo-boston", "BUFFALO <-> BOSTON", 30, 50,
     [("doBufToBos", "BUFFALO -> BOSTON"), ("doBosToBuf", "BOSTON -> BUFFALO")],
     city_gui(None, 9, "113-123", None), 10,
     ["Not reachable from the GUI: the SimuWindow UIUC=9 branch exists but no button passes 9.",
      "Hole band x range [0,72) on 50 columns: x >= 50 aliases into row y+1 (row 17, columns 0-21)."],
     ""),
]

UIUC = [
    ("uiuc", "UIUC letters, 4-stage cycle (27 agents)", "doUIUC", UIUC_GUI, 2,
     [("doUtoI", "U -> I"), ("doItoU", "I -> U"), ("doUtoC", "U -> C"), ("doCtoU", "C -> U")],
     ["doUtoC/doCtoU: 19 of 27 agents have start = goal (the centralized addStartAndEnd allows "
      "self-pairs and start/goal overlap, unlike the paper's disjointness assumption).",
      "doUtoI/doItoU share one vertex, (10,16), between the start and goal sets."],
     "Large letters filling the 21x21 grid. Cycle U -> I -> U -> C -> U via runSimulation "
     "drawBoxes == 2 (FormationControlSystem.java:59-86)."),
    ("uiuc2", "UIUC letters (small), 4-stage cycle (8 agents)", "doUIUC2", UIUC2_GUI, 3,
     [("doUtoI2", "U (top-left) -> I (top-right)"), ("doItoU2", "I (top-right) -> U (bottom-right)"),
      ("doUtoC2", "U (bottom-right) -> C (bottom-left)"), ("doCtoU2", "C (bottom-left) -> U (top-left)")],
     [],
     "Eight-agent letters moving around the four quadrants of a 21x21 grid. Cycle via runSimulation "
     "drawBoxes == 3 (FormationControlSystem.java:87-113)."),
]


# --------------------------------------------------------------------------- builders
def src_ref(file: str, method: str, span: Tuple[int, int]) -> Dict:
    return {"file": file, "method": method, "lines": [span[0], span[1]]}


def stage_record(fcs: JavaSource, method: str, label: str, rows: int, cols: int,
                 holes: Sequence[Cell]) -> Dict:
    span = fcs.method_span(method)
    starts, goals = emulate_add(rows, cols, holes, add_calls(fcs, span))
    return {"name": method, "label": label, "source": src_ref(FCS_REL, method, span),
            "n": len(starts), "starts": [list(c) for c in starts], "goals": [list(c) for c in goals]}


def band_holes_spec(graph: JavaSource, rows: int, cols: int) -> Dict:
    span = graph.method_span("createGeneric2DGridGraphWithHoles", "(int rows, int cols, DrawingContext dc)")
    body = "\n".join(t for _, t in graph.body(span))
    # The generator's constants, read from the source rather than assumed.
    attempts = int(re.search(r"int obs = (\d+);", body).group(1))
    m_y = re.search(r"yToRemove =\s*(\d+) \+ \(int\)\(Math\.random\(\)\*(\d+)\)", body)
    m_x = re.search(r"xToRemove =\s*\(int\)\(Math\.random\(\)\*(\d+)\)", body)
    y_min, y_count, x_count = int(m_y.group(1)), int(m_y.group(2)), int(m_x.group(1))
    return {
        "kind": "random_band",
        "params": {"attempts": attempts, "y_min": y_min, "y_count": y_count, "x_count": x_count,
                   "rng_order": "y then x per attempt (Math.random)"},
        "source": src_ref(GRAPH_REL, "createGeneric2DGridGraphWithHoles(rows, cols, dc)", span),
        "notes": (f"{attempts} attempts; each draws y = {y_min} + (int)(Math.random()*{y_count}), then "
                  f"x = (int)(Math.random()*{x_count}); the vertex getId(x, y) is removed if it still exists "
                  "and its removal keeps the graph connected (isConnectedWithoutVertex, Graph.java:318-333). "
                  "Random on every launch (Math.random is not seeded). "
                  + ("x_count exceeds cols, so x >= cols aliases into row y+1 (getId has no bounds check)."
                     if x_count > cols else "x_count == cols: no aliasing.")),
    }


def city_map(fcs: JavaSource, graph: JavaSource, entry) -> Dict:
    mid, title, rows, cols, stages, gui, drawboxes, quirks, notes = entry
    holes = band_holes_spec(graph, rows, cols)
    st = [stage_record(fcs, m, label, rows, cols, []) for m, label in stages]
    first_line = gui["path"].split("ui/SimuWindow.java:")[1].split(" ")[0]
    return {
        "schema_version": SCHEMA_VERSION, "id": mid, "title": title,
        "source": {"file": f"{UI_REL}/SimuWindow.java", "method": "SimuWindow(int, double, boolean, int)",
                   "lines": [int(v) for v in first_line.split("-")],
                   "graph_builder": f"Graph.createGeneric2DGridGraphWithHoles({rows}, {cols}, dc)",
                   "cycle": f"FormationControlSystem.runSimulation, drawBoxes == {drawboxes}"},
        "rows": rows, "cols": cols, "coordinates": COORDINATES,
        "holes": holes, "cycle": True, "stages": st, "gui": gui, "quirks": quirks, "notes": notes,
    }


def uiuc_map(fcs: JavaSource, entry) -> Dict:
    mid, title, setup, gui, drawboxes, stages, quirks, notes = entry
    span = fcs.method_span(setup)
    st = [stage_record(fcs, m, label, 21, 21, []) for m, label in stages]
    return {
        "schema_version": SCHEMA_VERSION, "id": mid, "title": title,
        "source": dict(src_ref(FCS_REL, setup, span), graph_builder="Graph.create2DGridGraph(21, 21, dc)",
                       cycle=f"FormationControlSystem.runSimulation, drawBoxes == {drawboxes}"),
        "rows": 21, "cols": 21, "coordinates": COORDINATES,
        "holes": {"kind": "none"}, "cycle": True, "stages": st, "gui": gui, "quirks": quirks, "notes": notes,
    }


def fixed_holes(graph: JavaSource, method: str, rows: int, cols: int, signature: Optional[str] = None) -> Dict:
    span = graph.method_span(method, signature)
    cells = emulate_removals(rows, cols, remove_calls(graph, span, rows, cols))
    return {"kind": "fixed", "cells": [list(c) for c in cells],
            "source": src_ref(GRAPH_REL, method, span)}


def other_maps(fcs: JavaSource, graph: JavaSource) -> List[Dict]:
    out = []
    # Paper example: CDC'12 Fig. 1 / CDC'13 Fig. 1 and Table I.
    span = fcs.method_span("createExampleGridSystem")
    holes = fixed_holes(graph, "createExampleGeneric2DGridGraph", 6, 7)
    starts, goals = emulate_add(6, 7, [tuple(c) for c in holes["cells"]], add_calls(fcs, span))
    out.append({
        "schema_version": SCHEMA_VERSION, "id": "paper-example",
        "title": "Paper example, 6x7 grid with 5 holes (CDC'12 Fig. 1, CDC'13 Fig. 1)",
        "source": dict(src_ref(FCS_REL, "createExampleGridSystem", span),
                       graph_builder="Graph.createExampleGeneric2DGridGraph(dc)"),
        "rows": 6, "cols": 7, "coordinates": COORDINATES, "holes": holes, "cycle": False,
        "stages": [{"name": "createExampleGridSystem", "label": "left column -> right column",
                    "source": src_ref(FCS_REL, "createExampleGridSystem", span), "n": len(starts),
                    "starts": [list(c) for c in starts], "goals": [list(c) for c in goals]}],
        "gui": {"variant": "centralized", "exposed": False, "button": None,
                "path": "only from commented-out calls (ui/SimuWindow.java:135; "
                        "distributed/schedule/ui/SimuWindow.java:28)"},
        "quirks": ["Graph.removeVertex takes (row, col): the source calls removeVertex(1,3), (1,4), (2,4), "
                   "(3,2), (5,3), i.e. cells (x,y) = (3,1), (4,1), (4,2), (2,3), (3,5)."],
        "notes": "Matches both paper figures edge by edge (54 edges). Table I of both papers is a valid "
                 "schedule on this graph with total distance 44.",
    })
    # addTestStartEnd: 40 fixed pairs, never called.
    span = fcs.method_span("addTestStartEnd")
    st = stage_record(fcs, "addTestStartEnd", "scattered pairs (no shape)", 21, 21, [])
    out.append({
        "schema_version": SCHEMA_VERSION, "id": "test-start-end",
        "title": "addTestStartEnd: 40 fixed pairs on a 21x21 grid",
        "source": dict(src_ref(FCS_REL, "addTestStartEnd", span),
                       graph_builder="none (the method only adds pairs; 21x21 assumed, max coordinate 20)"),
        "rows": 21, "cols": 21, "coordinates": COORDINATES, "holes": {"kind": "none"}, "cycle": False,
        "stages": [st],
        "gui": {"variant": "centralized", "exposed": False, "button": None, "path": "never called"},
        "quirks": ["Starts and goals are each listed in increasing vertex-id order, the order "
                   "dumpStartAndGoals/dumpVertexList print (FormationControlSystem.java:2774-2794): "
                   "probably a captured random instance (inference); the pairing is an artifact."],
        "notes": "The grid size is not stated in the code; 21x21 is the GUI default and fits every coordinate.",
    })
    # createGenericGridSystem: fixed 23-hole pattern, example size 21x21, no agents.
    span = fcs.method_span("createGenericGridSystem")
    holes = fixed_holes(graph, "createGeneric2DGridGraph", 21, 21)
    holes["params"] = {"builder": "createGeneric2DGridGraph", "parametric": True}
    out.append({
        "schema_version": SCHEMA_VERSION, "id": "generic-grid-21x21",
        "title": "createGeneric2DGridGraph pattern on 21x21 (graph only)",
        "source": dict(src_ref(FCS_REL, "createGenericGridSystem", span),
                       graph_builder="Graph.createGeneric2DGridGraph(rows, cols, dc)"),
        "rows": 21, "cols": 21, "coordinates": COORDINATES, "holes": holes, "cycle": False, "stages": [],
        "gui": {"variant": "centralized", "exposed": False, "button": None,
                "path": "never called (also used by the never-called createGridSystemRe(grid=false))"},
        "quirks": ["The hole pattern is a function of (rows, cols): a 7-cell blob at the center plus four "
                   "2x2 blocks near the quarter points; optimal_formation.maps.generic_holes(rows, cols) "
                   "reproduces it for any size. createGenericGridSystem adds no agents (all commented out)."],
        "notes": "Rendered at 21x21 as an example size.",
    })
    # createExampleGeneric2DGridGraph2: unused 5x6 variant.
    holes = fixed_holes(graph, "createExampleGeneric2DGridGraph2", 5, 6)
    out.append({
        "schema_version": SCHEMA_VERSION, "id": "example-graph2",
        "title": "Unused 5x6 variant of the paper example graph (graph only)",
        "source": {"file": GRAPH_REL, "method": "createExampleGeneric2DGridGraph2",
                   "lines": holes["source"]["lines"],
                   "graph_builder": "Graph.createExampleGeneric2DGridGraph2(dc)"},
        "rows": 5, "cols": 6, "coordinates": COORDINATES, "holes": holes, "cycle": False, "stages": [],
        "gui": {"variant": "centralized", "exposed": False, "button": None, "path": "never called"},
        "quirks": ["A fifth removal, removeVertex(5, 2), is commented out (it would be outside the 5-row grid)."],
        "notes": "No start/goal data exists for this graph.",
    })
    return out


# --------------------------------------------------------------------------- output
def dumps(obj) -> str:
    """JSON with 2-space indent, but every [x, y] pair (and short scalar list) on one line."""
    text = json.dumps(obj, indent=2, ensure_ascii=False)
    text = re.sub(r"\[\s*(-?\d+),\s*(-?\d+)\s*\]", r"[\1, \2]", text)
    # put runs of pairs on one line, wrapping roughly every 8 pairs
    def pack(m: "re.Match[str]") -> str:
        indent = m.group(1)
        pairs = re.findall(r"\[-?\d+, -?\d+\]", m.group(0))
        rows = [", ".join(pairs[i:i + 8]) for i in range(0, len(pairs), 8)]
        return "[\n" + ",\n".join(indent + "  " + r for r in rows) + "\n" + indent + "]"
    text = re.sub(r"\[\n( *)  \[-?\d+, -?\d+\](?:,\n\1  \[-?\d+, -?\d+\])*\n\1\]", pack, text)
    return text + "\n"


def build_all(source: Path) -> List[Dict]:
    fcs = JavaSource(source / "system" / "FormationControlSystem.java")
    graph = JavaSource(source / "system" / "Graph.java")
    maps = other_maps(fcs, graph)[:1]
    maps += [uiuc_map(fcs, e) for e in UIUC]
    maps += [city_map(fcs, graph, e) for e in CITY]
    maps += other_maps(fcs, graph)[1:]
    return maps


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--source", type=Path, default=DEFAULT_SOURCE,
                    help="directory of the original 'projects/formation' package (contains system/)")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--check", action="store_true", help="compare with existing files, write nothing")
    args = ap.parse_args(argv)
    if not (args.source / "system" / "FormationControlSystem.java").exists():
        ap.error(f"{args.source}/system/FormationControlSystem.java not found (use --source)")
    maps = build_all(args.source)
    bad = 0
    for m in maps:
        path = args.out / f"{m['id']}.json"
        text = dumps(m)
        if args.check:
            same = path.exists() and json.loads(path.read_text(encoding="utf-8")) == m
            print(("ok      " if same else "DIFFERS ") + path.name)
            bad += not same
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")
            print(f"wrote {path.name}: {m['rows']}x{m['cols']}, holes={m['holes']['kind']}, "
                  f"stages={[s['n'] for s in m['stages']]}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
