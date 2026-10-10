#!/usr/bin/env python3
"""Generate harness/scenarios.json: the golden-recorder scenario matrix.

Each scenario is a request for the Java recorder (harness.Recorder; format documented in
original/java/README.md). One golden file tests/fixtures/golden/<name>.json is recorded per
scenario by record_goldens.sh.

Matrix (the recorder's scenario design):
  1. paper fixtures: CDC'12 Fig. 1 (both variants x {hungarian, lexmin}), CDC'13 Fig. 3,
     CDC'12 Fig. 5 (6 star instances), CDC'12 Fig. 6, CDC'13 footnote 2 (C4 and C8);
  2. bug reproductions: central 4x4 meet, distributed 2x5 double grant, distributed agentSet
     tie-breaks, seeded distributed collision (21x21 holes n=150 seed 4);
  3. hard-coded maps: UIUC and UIUC2 4-leg cycles, every city pair (both legs on one graph) with
     band-hole seeds 1-3, incl. BUFFALO/BOSTON (no GUI button);
  4. random GUI-equivalent instances (central createGridSystem2, distributed createGridSystem);
  5. legacy planPaths + move() on small seeded instances;
  6. Table II sizes, planning only, checksums;
  7. edge cases: degenerate inputs (repeated path vertices, empty graphs, planning-phase and
     Lemma-6-phase exceptions) on which the Python port once diverged.

Run:  python3 original/java/harness/make_scenarios.py   (writes next to this file)
Python >= 3.9, stdlib only.
"""
from __future__ import annotations

import json
import os
from typing import Any, Dict, List

HERE = os.path.dirname(os.path.abspath(__file__))

Scenario = Dict[str, Any]


def fig1_graph() -> Dict[str, Any]:
    # Graph.createExampleGeneric2DGridGraph (system/Graph.java:217-226): 6 rows x 7 cols,
    # removeVertex(row, col) for (1,3) (1,4) (2,4) (3,2) (5,3) -> cells (x,y) below, same order.
    return {"rows": 6, "cols": 7, "removed": [[3, 1], [4, 1], [4, 2], [2, 3], [3, 5]]}


def paper() -> List[Scenario]:
    out: List[Scenario] = []
    for tb in ("hungarian", "lexmin"):
        out.append({"name": f"paper_cdc12_fig1__central__{tb}", "variant": "central", "tiebreak": tb,
                    "builder": {"call": "createExampleGridSystem"}})
        # The distributed package has no example method; same graph and the same 6
        # addStartAndEnd calls (system/FormationControlSystem.java:274-279), then createGridSystem's
        # planning lines (distributed/schedule/system/FormationControlSystem.java:76-86).
        out.append({"name": f"paper_cdc12_fig1__distributed__{tb}", "variant": "distributed", "tiebreak": tb,
                    "graph": fig1_graph(), "pairs": [[0, i, 6, i] for i in range(6)]})

    # CDC'13 Fig. 3: path graph u2 - x1 - u1 - v1 - x2 - v2, Q as drawn.
    g3 = {"vertices": ["u2", "x1", "u1", "v1", "x2", "v2"],
          "edges": [["u2", "x1"], ["x1", "u1"], ["u1", "v1"], ["v1", "x2"], ["x2", "v2"]]}
    q3 = [["u1", "v1"], ["u2", "x1", "u1", "v1", "x2", "v2"]]
    out.append({"name": "paper_cdc13_fig3__central__q_lemma6", "variant": "central", "graph": g3, "paths": q3,
                "lemma6": True})
    out.append({"name": "paper_cdc13_fig3__central__q_as_ordered", "variant": "central", "graph": g3,
                "paths": q3, "lemma6": False, "max_steps": 100})
    out.append({"name": "paper_cdc13_fig3__central__pipeline", "variant": "central", "graph": g3,
                "pairs": [["u1", "v1"], ["u2", "v2"]]})
    out.append({"name": "paper_cdc13_fig3__distributed__q", "variant": "distributed", "graph": g3, "paths": q3})
    out.append({"name": "paper_cdc13_fig3__distributed__pipeline", "variant": "distributed", "graph": g3,
                "pairs": [["u1", "v1"], ["u2", "v2"]]})

    # CDC'12 Fig. 5: two stars (n leaves each) whose centers u, w are joined by a path.
    for k, (n, cpe) in enumerate([(4, 3), (3, 1), (3, 2), (2, 1), (1, 1), (5, 2)]):
        mids = [f"m{j}" for j in range(1, cpe)]
        chain = ["u"] + mids + ["w"]
        verts = [f"r{i}" for i in range(1, n + 1)] + chain + [f"b{i}" for i in range(1, n + 1)]
        edges = [[f"r{i}", "u"] for i in range(1, n + 1)]
        edges += [[chain[j], chain[j + 1]] for j in range(len(chain) - 1)]
        edges += [["w", f"b{i}"] for i in range(1, n + 1)]
        pairs = [[f"r{i}", f"b{i}"] for i in range(1, n + 1)]
        for var in ("central", "distributed"):
            out.append({"name": f"paper_cdc12_fig5_n{n}_c{cpe}__{var}", "variant": var,
                        "graph": {"vertices": verts, "edges": edges}, "pairs": pairs})

    # CDC'12 Fig. 6: 14-cycle (drawing coordinates as vertex names), Prop. 9.
    cyc = [[0, 0], [1, 0], [2, 0], [3, 0], [4, 0], [4, 1], [4, 2], [4, 3], [3, 3], [2, 3], [1, 3], [0, 3],
           [0, 2], [0, 1]]
    names = [f"{x},{y}" for x, y in cyc]
    edges6 = [[names[i], names[(i + 1) % len(names)]] for i in range(len(names))]
    reds = ["0,0", "3,0", "4,2", "2,3"]
    blues = ["2,0", "4,1", "3,3", "0,3"]
    for var in ("central", "distributed"):
        out.append({"name": f"paper_cdc12_fig6__{var}", "variant": var,
                    "graph": {"vertices": names, "edges": edges6},
                    "pairs": [[s, g] for s, g in zip(reds, blues)]})

    # CDC'13 footnote 2: two agents on a diagonal of a square, targets on the other diagonal.
    c4 = {"vertices": ["a", "b", "c", "d"], "edges": [["a", "b"], ["b", "c"], ["c", "d"], ["d", "a"]]}
    ring = ["c0", "e01", "c1", "e12", "c2", "e23", "c3", "e30"]
    c8 = {"vertices": ring, "edges": [[ring[i], ring[(i + 1) % 8]] for i in range(8)]}
    for var in ("central", "distributed"):
        out.append({"name": f"paper_cdc13_footnote2_c4__{var}", "variant": var, "graph": c4,
                    "pairs": [["a", "b"], ["c", "d"]]})
        out.append({"name": f"paper_cdc13_footnote2_c8__{var}", "variant": var, "graph": c8,
                    "pairs": [["c0", "c1"], ["c2", "c3"]]})
    return out


def xy(vid: int, cols: int) -> List[int]:
    return [(vid - 1) % cols, (vid - 1) // cols]


def bugs() -> List[Scenario]:
    out: List[Scenario] = []
    # Central orderedMove meet (FormationControlSystem.java:2954-2979), minimal 4x4 instance:
    # Lemma-6-ordered paths as output by getUpdatedShortestPathSet, injected as the schedule.
    q = [[[1, 0], [1, 1], [2, 1], [3, 1]],
         [[0, 1], [1, 1], [1, 2], [2, 2], [3, 2]],
         [[0, 3], [0, 2], [1, 2]]]
    out.append({"name": "bug_central_meet_4x4__ordered", "variant": "central",
                "graph": {"rows": 4, "cols": 4}, "paths": q, "lemma6": False})
    out.append({"name": "bug_central_meet_4x4__lemma6", "variant": "central",
                "graph": {"rows": 4, "cols": 4}, "paths": q, "lemma6": True})
    out.append({"name": "bug_central_meet_4x4__pipeline", "variant": "central",
                "graph": {"rows": 4, "cols": 4},
                "pairs": [[p[0][0], p[0][1], p[-1][0], p[-1][1]] for p in q]})
    # Distributed double grant (distributed/schedule/system/FormationControlSystem.java:261-301).
    out.append({"name": "bug_distributed_double_grant_2x5", "variant": "distributed",
                "graph": {"rows": 2, "cols": 5},
                "paths": [[[2, 0]], [[3, 1], [3, 0]], [[1, 0], [2, 0], [3, 0], [4, 0]]]})
    # agentSet tie-break (HashSet<Integer> order, FormationControlSystem.java:291-301): agents a and
    # 17 compete for vertex 27 of a 3x25 grid; all other agents are parked on row 0.
    cols = 25
    for a in (3, 1):
        parked = iter([v for v in range(5, 26)])
        paths = []
        for k in range(18):
            if k == a:
                paths.append([xy(v, cols) for v in (2, 27, 52)])
            elif k == 17:
                paths.append([xy(v, cols) for v in (26, 27, 28)])
            else:
                paths.append([xy(next(parked), cols)])
        out.append({"name": f"bug_distributed_tiebreak_{a}_vs_17", "variant": "distributed",
                    "graph": {"rows": 3, "cols": cols}, "paths": paths})
    # Seeded distributed collision (found while building the recorder): 21x21 with holes, n=150, seed 4.
    out.append({"name": "bug_distributed_random_holes_n150_s4", "variant": "distributed", "seed": 4,
                "builder": {"call": "createGridSystem", "rows": 21, "cols": 21, "n": 150, "grid": False}})
    return out


# (first leg, second leg, rows, cols) as launched by ui/SimuWindow.java:47-123.
CITY_PAIRS = [
    ("CAtoCH", "doCAtoCH", "doCHtoCA", 28, 72),
    ("TalToSie", "doTalToSie", "doSieToTal", 28, 72),
    ("UrbanaToMaui", "doUrbanaToMaui", "doMauiToUrbana", 28, 59),
    ("CP", "doCP", "doPC", 28, 68),
    ("CE", "doCE", "doEC", 30, 61),
    ("MNToCA", "doMNToCA", "doCAToMN", 28, 67),
    ("BufToBos", "doBufToBos", "doBosToBuf", 30, 50),
]


def maps() -> List[Scenario]:
    out: List[Scenario] = []
    # doUIUC / doUIUC2 (FormationControlSystem.java:336-351): 21x21 grid, stage cycle 1..4.
    out.append({"name": "map_uiuc_cycle", "variant": "central", "graph": {"rows": 21, "cols": 21},
                "builder": {"call": "maps", "legs": ["doUtoI", "doItoU", "doUtoC", "doCtoU"]}})
    out.append({"name": "map_uiuc2_cycle", "variant": "central", "graph": {"rows": 21, "cols": 21},
                "builder": {"call": "maps", "legs": ["doUtoI2", "doItoU2", "doUtoC2", "doCtoU2"]}})
    for tag, first, second, rows, cols in CITY_PAIRS:
        for seed in (1, 2, 3):
            out.append({"name": f"map_{tag}__s{seed}", "variant": "central", "seed": seed,
                        "graph": {"rows": rows, "cols": cols, "holes": "band"},
                        "builder": {"call": "maps", "legs": [first, second]}})
    return out


def random_instances() -> List[Scenario]:
    out: List[Scenario] = []
    for n in (10, 30, 75, 150):
        for grid in (True, False):
            for seed in range(1, 6):
                out.append({"name": f"random_central_n{n}_{'grid' if grid else 'holes'}_s{seed}",
                            "variant": "central", "seed": seed,
                            "builder": {"call": "createGridSystem2", "rows": 21, "cols": 21, "n": n, "grid": grid}})
    for n in (10, 30, 75):
        for grid in (True, False):
            for seed in range(1, 6):
                out.append({"name": f"random_distributed_n{n}_{'grid' if grid else 'holes'}_s{seed}",
                            "variant": "distributed", "seed": seed,
                            "builder": {"call": "createGridSystem", "rows": 21, "cols": 21, "n": n, "grid": grid}})
    return out


def legacy() -> List[Scenario]:
    out: List[Scenario] = []
    # createGridSystem(rows, cols, n) + planPaths + runGenericSimulation/move()
    # (FormationControlSystem.java:259-269, 2796-2809, 2851-3266); distributed/ui/SimuWindow.java:26.
    for rows, cols, n, seeds in ((8, 8, 20, (1, 2, 3)), (21, 21, 10, (1, 2)), (10, 10, 30, (1,))):
        for seed in seeds:
            out.append({"name": f"legacy_{rows}x{cols}_n{n}_s{seed}", "variant": "central",
                        "scheduler": "legacy_greedy", "seed": seed, "max_steps": 1500,
                        "builder": {"call": "createGridSystem", "rows": rows, "cols": cols, "n": n}})
    # Found by a seed search under the reference configuration: a deadlock (nobody moves again;
    # the GUI would spin forever) and the NullPointerException in pickAnotherGoal (:3233-3242).
    out.append({"name": "legacy_8x8_n20_s90__deadlock", "variant": "central", "scheduler": "legacy_greedy",
                "seed": 90, "max_steps": 1500, "idle_limit": 300,
                "builder": {"call": "createGridSystem", "rows": 8, "cols": 8, "n": 20}})
    out.append({"name": "legacy_21x21_n75_s2__npe", "variant": "central", "scheduler": "legacy_greedy",
                "seed": 2, "max_steps": 1500, "idle_limit": 300,
                "builder": {"call": "createGridSystem", "rows": 21, "cols": 21, "n": 75}})
    return out


def table2() -> List[Scenario]:
    out: List[Scenario] = []
    # ui/SimuWindow.java:142-185 runTests: createGridSystem2(size, size, n, false) (20% holes),
    # planning only (Algorithm 1 + Lemma 6), as timed for CDC'12 Table II.
    for size, ns in ((20, (10, 25, 50, 100)), (40, (10, 25, 50, 100, 250, 500))):
        for n in ns:
            out.append({"name": f"table2_{size}x{size}_n{n}_s1", "variant": "central", "seed": 1,
                        "max_steps": 0, "detail": "checksum",
                        "builder": {"call": "createGridSystem2", "rows": size, "cols": size, "n": n,
                                    "grid": False}})
    return out


def edge_cases() -> List[Scenario]:
    """Degenerate inputs on which the Python port once diverged from the original (see
    docs/notes/original-code-issues.md Q31-Q32 and the test-harness notes there):

    * a path that repeats a vertex (``[a, a]``): the recorder counts a step as idle when no robot
      changes its vertex (CentralRun.java:411-416), although ``orderedMove`` advances;
    * empty *generic* graphs: ``Graph.paint`` (Graph.java:309) throws in ``render`` at step 1 in
      all three run loops; an empty custom graph (``generic`` false) and ``max_steps=0`` do not;
    * exceptions in the planning phase (single-column grids have no edges, Q31; disconnected
      custom graphs, both variants) and in the Lemma-6 phase (input that is not a shortest path
      set), with their partial plan / Lemma-6 trace;
    * an exception while building the scenario (the percent-hole generator removing every
      vertex, Q12).
    """
    one_edge = {"vertices": ["a", "b"], "edges": [["a", "b"]]}
    empty = {"rows": 1, "cols": 1, "holes": {"pct": 1.0}}
    disc = {"vertices": ["a", "b", "c", "d", "e", "f"],
            "edges": [["a", "b"], ["b", "c"], ["d", "e"], ["e", "f"]]}
    return [
        {"name": "edge_stutter_idle1", "variant": "central", "graph": {"rows": 1, "cols": 2},
         "paths": [[[0, 0], [0, 0]]], "lemma6": False, "idle_limit": 1},
        {"name": "edge_stutter_52", "variant": "central", "graph": {"rows": 1, "cols": 2},
         "paths": [[[0, 0]] * 52 + [[1, 0]]], "lemma6": False},
        {"name": "edge_stutter_distributed", "variant": "distributed", "graph": {"rows": 1, "cols": 3},
         "paths": [[[0, 0], [0, 0], [1, 0]]], "idle_limit": 1},
        {"name": "edge_empty_central", "variant": "central", "seed": 578, "graph": empty, "random_pairs": 0},
        {"name": "edge_empty_distributed", "variant": "distributed", "seed": 578, "graph": empty,
         "random_pairs": 0},
        {"name": "edge_empty_legacy", "variant": "central", "scheduler": "legacy_greedy", "seed": 578,
         "graph": empty, "random_pairs": 0},
        {"name": "edge_empty_removed", "variant": "central",
         "graph": {"rows": 1, "cols": 1, "removed": [[0, 0]]}},
        {"name": "edge_empty_removed_distributed", "variant": "distributed",
         "graph": {"rows": 1, "cols": 1, "removed": [[0, 0]]}},
        {"name": "edge_empty_custom", "variant": "central", "graph": {"vertices": [], "edges": []}},
        {"name": "edge_empty_plan_only", "variant": "central", "seed": 578, "max_steps": 0, "graph": empty,
         "random_pairs": 0},
        {"name": "edge_plan_one_column", "variant": "central", "seed": 641251402, "tiebreak": "lexmin",
         "builder": {"call": "createGridSystem2", "rows": 5, "cols": 1, "n": 1, "grid": False}},
        {"name": "edge_plan_one_column_distributed", "variant": "distributed", "seed": 5,
         "builder": {"call": "createGridSystem", "rows": 4, "cols": 1, "n": 1, "grid": True}},
        {"name": "edge_plan_one_column_pairs", "variant": "central", "graph": {"rows": 3, "cols": 1},
         "pairs": [[0, 0, 0, 2]]},
        {"name": "edge_plan_disconnected", "variant": "central", "graph": disc,
         "pairs": [["a", "b"], ["d", "a"]]},
        {"name": "edge_plan_disconnected_distributed", "variant": "distributed", "graph": disc,
         "pairs": [["a", "f"]]},
        {"name": "edge_lemma6_swap", "variant": "central", "graph": one_edge, "paths": [["a", "b"], ["b", "a"]]},
        # Q12: removing every vertex of a 2x2 grid; the last one has no adjacency set (setup NPE)
        {"name": "edge_setup_holes_all", "variant": "central", "seed": 1,
         "graph": {"rows": 2, "cols": 2, "holes": {"pct": 1.0}}},
        {"name": "edge_setup_holes_all_distributed", "variant": "distributed", "seed": 1,
         "graph": {"rows": 2, "cols": 2, "holes": {"pct": 1.0}}},
    ]


def main() -> None:
    scenarios = paper() + bugs() + maps() + random_instances() + legacy() + table2() + edge_cases()
    names = [s["name"] for s in scenarios]
    assert len(names) == len(set(names)), "duplicate scenario names"
    path = os.path.join(HERE, "scenarios.json")
    with open(path, "w", encoding="ascii") as f:
        f.write("[\n")
        f.write(",\n".join(json.dumps(s, separators=(",", ":")) for s in scenarios))
        f.write("\n]\n")
    print(f"wrote {len(scenarios)} scenarios to {os.path.relpath(path)}")


if __name__ == "__main__":
    main()
