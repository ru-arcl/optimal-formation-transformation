# Design

This document is the contract the implementation is built against. Update it whenever a decision
settles. Sources: our CDC 2012 paper ("Distance Optimal Formation Control on Graphs with a Tight
Convergence Time Guarantee"), our CDC 2013 paper ("Shortest Path Set Induced Vertex Ordering and its
Application to Distributed Distance Optimal Formation Path Planning and Control on Graphs"), and the
original Java code (`original/java/`).

## 1. Problem

Graph `G = (V, E)`, connected, undirected, unit edge length and capacity. `n` indistinguishable agents
start on distinct vertices `S` and must end on distinct goal vertices `T` (`|S| = |T| = n`; `S` and `T`
may overlap, as in the original code). Each step every agent stays or crosses one edge. Forbidden:
two agents on one vertex (meet), two agents swapping along one edge (head-on).
Objectives: minimum total distance (always achieved), and makespan bounded by `n + l - 1`,
`l = max_{s in S, t in T} dist(s, t)`.

## 2. Pipeline

1. **Algorithm 1, lines 1-3** — BFS from every start; one shortest path to every goal.
2. **Algorithm 1, line 4** — min-cost perfect assignment (Hungarian) on path lengths -> path set `Q`.
3. **Lemma 6 update** (CDC'12; `getUpdatedShortestPathSet`) — re-pair heads/tails inside the DAG
   induced by `Q` so that `q_1, ..., q_n` is an order in which each `q_i` is a shortest DAG path from a
   remaining start to a standalone goal. Total length is preserved. Its input must be a shortest
   path set; `compat="fixed"` checks the conditions under which the update is correct (one path per
   start/goal pair over graph edges, every path simple, the union of the paths acyclic -- true for
   every minimum-total path set) and raises `ValueError` otherwise, also for injected path sets
   (`order_injected_paths`). Q14.
4. **Scheduling** — one of the schedulers in section 4.

## 3. Modes: `compat` and `order`

Every public entry point takes `compat` and (where relevant) `order`.

- `compat="original"` reproduces the original Java *exactly* under the **reference configuration**
  (section 6), bugs and crashes included (the same exception type at the same point, surfaced as
  `OriginalCodeError` subclasses with the Java exception name). Tested against golden fixtures and
  against the live Java code.
  This includes failures outside the algorithms proper, e.g. the GUI's `render` throwing on an
  empty generic graph (Q32): the run loops emulate the `render` call at the end of every tick.
- `compat="fixed"` (**default**) fixes the bugs listed in `docs/notes/original-code-issues.md`
  (issue ids `Q1`..`Q33`; paper errata `P1`..`P12` are in `docs/notes/paper-errata.md`; the lost
  libraries and the reference configuration are described in `docs/notes/reconstruction.md`),
  except those its table marks as kept or emulated (e.g. the lazy goal switch Q3). Where
  the original is correct, the fixed mode returns *identical* output (same paths, same order, same
  schedule). This is tested: on random instances, whenever the original run is valid (it ends `done`,
  with no collision and no exception), `fixed == original`. Every builder that can hit an original bug takes `compat`
  (e.g. `create_2d_grid_graph(rows, 1)` has no edges in the original, Q31).
- `order="java"` (default) reproduces Java collection iteration orders (see 3.1), which decide every
  tie-break (BFS parents, matcher input order, standalone-goal order, scheduling priority).
  `order="sorted"` replaces every such order with ascending vertex id (canonical, easy to reason
  about): the result depends only on the start and goal *sets*, not on the order in which the
  pairs were listed -- for `method="distributed"` too, whose S/T arrays (call order in the
  original) are sorted. `compat="original"` requires `order="java"`.

### 3.1 Java order emulation (`optimal_formation/_java.py`)
- `JavaHashSet` / `JavaHashMap`: exact JDK 8+ `java.util.HashMap` iteration order, including
  resize splitting, treeified bins (`TREEIFY_THRESHOLD=8`, `MIN_TREEIFY_CAPACITY=64`,
  `UNTREEIFY_THRESHOLD=6`), red-black balancing, `moveRootToFront`, `tieBreakOrder`, removal.
  Keys carry a Java hash: `Integer` -> value; `Long` -> `(int)(v ^ (v >>> 32))`, equal hashes
  ordered by `compareTo` in tree bins; identity objects -> constant `1` (the reference
  configuration `-XX:hashCode=2`), compared by `tieBreakOrder` (always "left").
- `JavaRandom`: `java.util.Random` LCG; `math_random()` matches `Math.random()` after seeding the
  hidden generator, so seeded random instances (holes, start/goal pairs) are identical to Java's.
- Validated by unit tests against orders recorded from the live JVM (fixtures) and, when a JDK is
  available, live. Probes: `original/java/probe/` (`OrderProbe`: HashSet/HashMap/Random;
  `GraphProbe`: original `Graph`/`BFS`/start-goal generation; `MatcherProbe`: matcher stub);
  fixtures: `tests/fixtures/java_orders/` (`hash_orders_long_tree.json` covers tree bins of
  equal-hash `Long` keys, which the main corpus never builds).
- Identity keys may also carry a custom Java `hashCode()` (`hash_code=` callable) while
  `System.identityHashCode` stays 1, so a coordinate-based `Point.hashCode` (e.g. `65536*x + y`)
  would be emulable too (treeified bins included). The shipped stubs have no such mode: the
  reference configuration uses identity `equals`/`hashCode` (section 6).
- `OriginalCodeError` and its subclasses (`JavaNullPointerException`,
  `JavaArrayIndexOutOfBoundsException`, `JavaIllegalArgumentException`, and `OriginalCodeHang` for
  loops the original never leaves) are defined in `_java.py`.

## 4. Schedulers

| name | source | compat="original" | compat="fixed" | guarantees (fixed) |
|---|---|---|---|---|
| `ordered_move` | CDC'12 code `orderedMove`, the Sec. V-C heuristic used for Table I/III and the demos | meet collisions when a robot steps onto a lower-priority robot that then stays | (1) hand-off: a finished robot sitting on an unfinished robot's remaining path takes over the rest of that path (the other robot now ends there); (2) a robot never enters a vertex held by a robot that does not leave it this step (fixpoint), and swaps are cancelled. Identical to the original whenever the original run ends `done` without a collision (meet or head-on; a head-on is impossible on a total-length-optimal path set). This is always the case for a Lemma-6 order without a meet; on other orders the original may stall (`no_progress`) where the fixed version hands off and finishes | collision-free, distance-optimal, deadlock-free for any order of a total-length-optimal path set (proof in `schedulers/ordered_move.py`) |
| `schedule5` | CDC'12 Schedule 5 (paper; not in the original code) | n/a (paper reference); schedules any input as given | robot `i` departs at `t = i - 1`; `ValueError` unless the starts and goals are distinct and the paths are in a Lemma-6 order (the strict schedule would collide otherwise) | collision-free, optimal distance, makespan <= n+l-1 |
| `algorithm2` | CDC'13 Algorithm 2 (paper; not in the original code), eager `switch` | n/a | as paper, ambiguities resolved as documented | collision-free, makespan <= n+l-1 (CDC'13 Theorem 11 for the paper's algorithm; our resolution of its ambiguities, erratum P7, is tested against the bound, not proven) |
| `distributed` | CDC'13 Schedule 12 as implemented (`distributedSchedule`), lazy goal switch | double grant of one vertex after a switch | memoized per-vertex grant; `ValueError` on invalid input (see below) | collision-free (tested) |
| `legacy_greedy` | original `planPaths` + `move()` (pre-paper prototype, `distributed/ui`) | as original (not distance optimal; may livelock/NPE) | bounded, raises on livelock | none claimed |

`distance_values(Q)` implements the CDC'13 vertex ordering `d_c` (Theorem 8), shifted to be
non-negative (the paper's eq. (3) can go negative).

Settled details (full text in the module docstrings):
- `algorithm2` (erratum P7): parked robots are not candidates and keep their vertex before any
  candidate is processed; the line-10 switch fires *on arrival* at the tail, evaluated for every
  parked robot at the start of each step (this also covers robots that start on their goal on
  another path); the partner is the path whose robot is closest to the vertex (ties: lower
  index); `d_c` ties: `tie_break="low"` (default) or `"high"` (reproduces Table I).
- `distributed` fixed mode changes only the free-vertex grant (memoized per vertex and step);
  setup fixes (x/y ranges, hang guard) come from `graph.py`. Its entry points validate their input
  in fixed mode (distinct starts, distinct goals, simple paths, an acyclic union of the path
  edges), and a step in which no agent moves raises `ValueError` with the partial schedule
  attached (it cannot happen on a distance-optimal path set), as in `ordered_move`.
- Run loops (`ordered_move`, `distributed`, `legacy_greedy`): `max_steps=None` = no cap,
  `max_steps=0` = plan only; in `compat="original"` a step is idle when no robot changed its vertex
  (the golden recorder's rule), and `idle_limit` idle steps end the run as `no_progress`.
- `weighted.py` (CDC'13 Sec. VI): `c = d` -> subdivision + Algorithm 2 (bound `n + l - 1`);
  otherwise an asynchronous Algorithm 2 with vertex reservations and capacity-1 edges (bound
  `l + (n-1) d_max`, Cor. 15); "necessary" holds only in the worst case (erratum P4).

## 5. Package layout

```
optimal_formation/
  __init__.py      public API
  _java.py         JavaHashMap/JavaHashSet/JavaRandom emulation, OriginalCodeError family
  graph.py         Graph, grid builders (x = column, y = row, origin top-left, id = y*cols+x+1),
                   hole generators (faithful + fixed), instance generators
  bfs.py           BFS shortest paths with the original's tie-breaks
  matching.py      Hungarian (port of the reconstructed BipartiteMatcher; documented tie-breaks)
  planning.py      Algorithm 1 + Lemma 6 (`plan`, `order_injected_paths`), PathSet
  schedulers/      ordered_move.py, schedule5.py, algorithm2.py, distributed.py, legacy.py;
                   common.py: the shared `Schedule` result (positions[t][i], metrics, checks)
  ordering.py      distance_values (CDC'13 Theorem 8)
  weighted.py      CDC'13 Sec. VI: integer edge lengths/capacities (subdivision, d_max scheduling)
  maps.py          built-in scenarios (paper Fig. 1, UIUC letters, city words) + provenance
  data/maps/*.json scenario data extracted from the original code (package data)
  check.py         validators: collisions, path validity, optimal total distance
  viewer.py        matplotlib live viewer (extra `viewer`; section 5.2)
  __main__.py      CLI
original/java/     original Java sources (verbatim), reconstructed stubs, golden recorder (5.4)
original/tools/    extract_maps.py (map data from the Java literals), extract_video_holes.py
                   (the video's hole band); docs/notes/maps-provenance.md
tests/             pytest (section 7); fixtures/ golden, paper, java_orders, parity
tests/js/          node --test: browser engine vs the parity fixtures, engine API
tools/             build_demo_data.py, make_parity.py, check_demo.mjs (5.3)
docs/              DESIGN.md; notes/ (original-code-issues.md, paper-errata.md, reconstruction.md,
                   maps-provenance.md); static demo: index.html, css/, js/ (app.js, render.js,
                   maps-data.js, engine/); media/ (README images + the scripts that make them)
```

Runtime dependencies: none (Python >= 3.9 stdlib). Extras: `viewer` (matplotlib), `test`
(pytest, scipy, networkx).

### 5.1 Public API (`optimal_formation/__init__.py`)

- Graphs and instances: `Graph`, `create_2d_grid_graph`, `grid_with_holes`,
  `random_grid_instance` (the GUI's seeded instances), `StartGoalSets` (`addStartAndEnd` rules);
  built-in scenarios: `list_maps()`, `load_map(id)` -> `MapSpec`.
- `plan(graph, starts, goals=None, *, compat, tiebreak, lemma6, variant)` -> `PathSet`
  (Algorithm 1 + Lemma 6; `variant="distributed"` = the CDC'13 copy, no Lemma 6).
- `schedule(path_set, method="ordered_move", *, compat, order, **options)` -> `Schedule`, for
  `PATH_SET_METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")`
  (`schedule5` orders a `PathSet` without Lemma 6 first; a plain path list must already be in a
  Lemma-6 order in fixed mode, e.g. via `planning.order_injected_paths`; the paper-only
  schedulers compute the same schedule in both modes, and fixed mode validates the input).
- `solve(graph_or_map, starts=None, goals=None, *, method, compat="fixed", order=None, stage,
  seed, tiebreak, **options)` -> `Result` (graph, accepted starts/goals, `path_set`, `schedule`,
  `n`, `ell`, `bound` = n+l-1, `total_distance`, `optimal_total_distance`, `makespan`, `meets`,
  `head_ons`, `report()`, `summary()`, `to_dict()`). `METHODS` adds `"legacy_greedy"`.
  `method="distributed"` plans with the CDC'13 copy and the CDC'13 start/goal rules; a given
  `StartGoalSets` built under the CDC'12 rules is refused (`ValueError`) when a pair violates the
  CDC'13 rules. In fixed mode an invalid explicit start/goal pair raises `ValueError`, and an
  `(x, y)` vertex is looked up among the graph's coordinates (never aliased through `getId`,
  works on custom graphs with coordinates); map data is added as the original does (a rejected
  pair is skipped and counted in `result.sets.rejected`). Scheduler options a method does not
  take (e.g. `max_steps` for `schedule5`/`algorithm2`) raise `ValueError`. A map stage is an
  index `0..k-1` or a method name; anything else raises `KeyError`.
- `distance_values` (CDC'13 `d_c`); validators from `check.py`: `check_schedule`,
  `ScheduleReport`, `validate_paths`, `optimal_total_distance`, `find_meets`, `find_head_ons`.
  `check_schedule` requires an initial state (`[[]]` for zero robots), the same robot count
  in every state, and vertices belonging to the graph. Structural failures are listed in
  `ScheduleReport.invalid_states`; `ok` is false and distance/bound verdicts are unknown.
  The weighted checker reports the same structural failures and invalid interior edge points.
  Both weighted bound helpers return 0 for zero robots, as does `Result.bound`.
- `OriginalCodeError` and its subclasses (`JavaNullPointerException`,
  `JavaArrayIndexOutOfBoundsException`, `JavaIllegalArgumentException`, `OriginalCodeHang`).

CLI (`python -m optimal_formation`, script `optimal-formation`): `maps`; `run --map ID [--stage
K] [--seed S]` or `run --random ROWSxCOLS --agents N [--holes PCT] [--seed S]`, with `--method`,
`--compat`, `--order`, `--tiebreak`, `--max-steps`, `--json` (`--positions`); `viewer [...]` runs
`optimal_formation.viewer` (a clear error without matplotlib). Exit status 2 = invalid input, 3 =
the original code throws (`--compat original`).

### 5.2 Live viewer (`optimal_formation/viewer.py`)

A goal formation (the map's goal shape, a word, or a block/diamond/disk) follows the mouse,
snapped to the nearest placement on free vertices; after a short rest or on a click the robots
replan with `solve` from their current vertices (a step in progress finishes first) and the new
schedule is animated. Keys switch method and `compat` and control playback; the status line shows
n, total vs optimal distance, makespan, `n + l - 1` and collisions. `Session` holds the logic
without matplotlib; `ViewerApp` maps figure events onto it. `--headless`/`--save` (Agg) render a
`.png` frame or a `.gif`, including a scripted mid-motion replan (`--cursor`, `--then`, `--at`).

### 5.3 Browser demo (`docs/`, served by GitHub Pages from `main:/docs`)

- `docs/js/engine/`: a dependency-free JavaScript port of the package (graph, BFS, matcher,
  planning with Lemma 6, ordering, checks, the four path-set schedulers, `OF.solve`) that
  reproduces the Python results exactly for both `compat` and both `order` values (same paths,
  robot order, positions, metrics, events/log digest, error names and messages). Not ported:
  `legacy_greedy`, `weighted.py`, custom non-grid graphs. Classic scripts (no modules, no fetch),
  so the page also works from `file://`. Interface: `docs/js/engine/README.md`.
- `docs/js/maps-data.js` is generated from `data/maps/*.json` by `tools/build_demo_data.py`
  (`--check` verifies it).
- `docs/index.html` + `js/app.js` (controls, playback, URL-hash state, test hooks
  `window.__demo`) + `js/render.js` (canvas) + `css/style.css`. Instance failures come back as
  `result.error` (`ValueError` in fixed mode, the Java exception in original mode), never thrown.
- Parity: `tools/make_parity.py` runs the Python package on a case matrix (every map stage, band
  maps with seeds 1-3, seeded random grids, degenerate and invalid inputs, injected path sets,
  the golden bug reproductions) x 4 methods x (`original`/`java`, `fixed`/`java`,
  `fixed`/`sorted`) and writes `tests/fixtures/parity/*.json` (`--check` verifies). Regenerate it
  after any change to the package that can change an output.
- `tools/check_demo.mjs` (Node >= 22 + Chrome, not part of `npm test`): loads the page headless at
  desktop and phone width in light and dark mode, fails on console errors, failed requests or
  horizontal scroll, drives `window.__demo` (`--sweep`: every map x method x mode), `--shots DIR`
  writes screenshots.

### 5.4 Original code and golden recorder (`original/java/`)

`src/projects/formation/` holds the original sources byte-identical; `stubs/` reconstructs the
lost libraries (`BipartiteMatcher`, `Point`, drawing/applet plumbing). `build.sh` compiles
sources, stubs and `harness/src/` into `classes/` (git-ignored). The recorder (`harness.Recorder`)
subclasses the two `FormationControlSystem`s, overriding only public methods that call `super`
unchanged, drives them like the GUI threads and writes golden records;
`record_goldens.sh [--check]` regenerates `tests/fixtures/golden/` from
`harness/scenarios.json` (generated by `harness/make_scenarios.py`). `harness.Live` serves one
request per run for the live differential tests (`tests/java_bridge.py`). `probe/` holds the
JVM probes behind `tests/fixtures/java_orders/` (`OrderProbe`, `GraphProbe`, `MatcherProbe`).
Details: `original/java/README.md`, record format: `tests/fixtures/golden/README.md`.

## 6. Reference configuration for "original"

The original depended on lost libraries; the reference configuration pins every free choice:
- JDK 17 (Temurin 17.0.20.1). `HashSet<Integer>` order differs from the Java 6 the paper used.
- `-XX:+UnlockExperimentalVMOptions -XX:hashCode=2`: identity hash = 1 for every object, so
  identity-keyed sets iterate deterministically while `equals`/`hashCode` keep `Object` semantics.
- Stub `geometry.drawable.Point` does not override `equals`/`hashCode`.
- Stub `common.util.BipartiteMatcher`: our O(n^3) Hungarian (max weight `10000 - len`), rows in
  index order, lowest column wins slack ties, earliest row keeps predecessor ties.
- `Math.random()` reseeded via reflection before each instance (`--seed`).

What was lost, what the stubs reconstruct, and why no golden can be "2012-exact" (Java 6 hash
orders, the unknown matcher tie-breaks, unseeded randomness): `docs/notes/reconstruction.md`.

## 7. Testing

```sh
python -m pytest -q        # Python suite without JVM and slow sweeps
npm test                   # node --test tests/js/: browser engine vs the parity fixtures
```

Two pytest markers are opt-in (`tests/conftest.py`): `java` (live differential tests against the
original code; `-m java`, needs a JDK via `JAVA`/`JAVA_HOME`/`PATH`, JDK 17 is the reference) and
`slow` (larger random sweeps, full parity regeneration; `-m slow`). `--run-java` / `--run-slow` or
`OPTIMAL_FORMATION_RUN_JAVA=1` / `OPTIMAL_FORMATION_RUN_SLOW=1` add them to a normal run.

- **Paper** (`test_paper.py`, fixtures `tests/fixtures/paper/`): Fig. 1 + Table I (validity, total
  44, makespan 8, and the matrix of which methods/modes reproduce Table I), Fig. 2 / Lemma 2,
  Fig. 5 (makespan = n+l-1 for every method; necessity by a time-expanded flow relaxation),
  Fig. 6 (Prop. 9), Table III (within one step, erratum P10), CDC'13 Fig. 3 (Algorithm 2: 3 steps,
  the code's lazy switch: 4), footnote 2 (P5), Sec. VI bounds (P4). `test_ordering.py`,
  `test_algorithm2.py`, `test_weighted.py` cover `d_c`, Algorithm 2 and Sec. VI.
- **Golden** (`test_golden_central.py`, `test_golden_distributed.py`): `compat="original"`
  equals recorded Java outputs (paths, orders, every step). The comparison is key driven, so a
  leg that throws (planning, Lemma 6 or a step) is compared with its partial record and the
  exception's class, phase, step and top-frame file:line. The `edge_*` goldens (degenerate inputs)
  are checked by `test_differential.py::test_edge_case_goldens` without a JDK.
- **Java emulation** (`test_java_emulation.py`, `test_graph_bfs_matching.py`): `_java.py` orders
  and `JavaRandom`, graph/BFS/matcher behaviour against the probe fixtures (and live with a JDK).
- **Oracle** (`test_oracle.py`, `test_planning.py`, helpers `tests/independent.py`;
  `test_check.py` keeps the validators independent): grids with holes and random networkx graphs -- shortest paths, total =
  scipy assignment (brute force on tiny instances), an independent Lemma-6 property check,
  independent collision checker, makespan <= n+l-1 (proven for `schedule5`; for `algorithm2`
  CDC'13 Theorem 11, with our P7 resolution tested against it; regression-checked for the others).
- **Differential** (`test_differential.py`, `java`): ~140 fresh requests (builders, random and
  explicit holes, custom non-grid graphs, injected Q, lexmin, maps, legacy) run live in one JVM
  and compared field by field.
- **Fixed vs original** (`test_fixed_vs_original.py`): >= 300 instances per scheduler with an
  original implementation; identical where the original is valid, valid (or, for
  `legacy_greedy`, a `ValueError`) where it is not.
- **API/CLI and maps** (`test_api.py`, `test_maps.py`): public surface, CLI,
  map data integrity, no local absolute paths (in the files that would be published:
  `git ls-files --cached --others --exclude-standard`), Python 3.9 syntax.
- **Viewer** (`test_viewer.py`; the drawing tests need matplotlib and are skipped without it, the
  `Session` state-machine tests run with the `test` extra alone): synthetic mouse/key/timer events;
  every plan collision-free, distance-optimal, starting at the robots and ending on the ghost.
- **Regressions** (`test_regressions.py`): one test per confirmed finding of our adversarial
  review, plus a check that every issue/erratum id cited in the code is defined in `docs/notes/`.
- **JS parity** (`test_parity_fixtures.py`; `tests/js/`): pytest checks that the parity fixtures
  and `docs/js/maps-data.js` are current (quick cases by default, byte-identical regeneration
  under `slow`); `npm test` (`parity.test.js`, `java.test.js`, `api.test.js`) replays every
  fixture run with the engine and requires identical output. The demo page itself is checked by
  `node tools/check_demo.mjs` (section 5.3).
