# Built-in maps: provenance

The scenarios in `optimal_formation/data/maps/*.json` are every start/goal set and every
deterministic graph that the original demos hard-code. `optimal_formation.maps` loads them:
`list_maps()`, `load_map(id)`, `MapSpec.hole_cells(seed, compat)`, `MapSpec.instance(stage)`.

Regenerating them:

| file(s) | produced by | input |
|---|---|---|
| every map except the video map | `python3 original/tools/extract_maps.py` (`--check` compares and writes nothing) | `original/java/src/projects/formation/system/{FormationControlSystem,Graph}.java` (verbatim) |
| `cambridge-champaign-video.json` | `python3 original/tools/extract_video_holes.py --video video.mp4 [--overlay out.png]` | our 2012 demo video (sha256 `4ca38aa0…a7d`, recorded in the JSON) and `cambridge-champaign.json` |

The extractor parses the `addStartAndEnd(sx, sy, ex, ey)` literals and the `removeVertex(row, col)`
calls, then replays the Java semantics: `getId` has no bounds check, `removeVertex` takes `(y, x)`,
and `addStartAndEnd` silently rejects missing or duplicate vertices. It fails if a call would be
rejected or would alias; none does. Line numbers in the JSON refer to the verbatim sources.

## Coordinates and pairing

- `x` is the column and `y` is the row. The origin is the top-left vertex as drawn (Java2D, no y-flip). The vertex id is `y*cols + x + 1`.
- `starts[i]` and `goals[i]` come from the i-th `addStartAndEnd` call of the stage method. The algorithm treats agents as unlabeled (Hungarian assignment), so this pairing reflects only the order of the source lines.
  - The Java `HashSet<Vertex>` iteration order, which feeds the matcher, is a separate matter that the planner handles (DESIGN.md sec. 3.1).

## Maps

`FCS` = `FormationControlSystem.java`. Lines are those of the verbatim copy.

| id | grid | holes | stages: method, FCS lines, what the data depicts, n | GUI entry |
|---|---|---|---|---|
| `paper-example` | 6×7 | fixed: (3,1) (4,1) (4,2) (2,3) (3,5), from `Graph.createExampleGeneric2DGridGraph` (Graph.java:217-226) | `createExampleGridSystem` 271-287: column x=0 → column x=6, n=6 | none (only commented-out calls) |
| `uiuc` | 21×21 | none | `doUtoI` 395-435 U→I; `doItoU` 437-477 I→U; `doUtoC` 479-519 U→C; `doCtoU` 353-393 C→U; n=27 each | "Launch 'UIUC' simulation" → `doUIUC` (FCS:336-343), cycle `drawBoxes==2` |
| `uiuc2` | 21×21 | none | `doUtoI2` 544-565; `doItoU2` 567-588; `doUtoC2` 590-611; `doCtoU2` 521-542; n=8 each (small letters moving around the quadrants) | "Launch 'UIUC' simulation 2" → `doUIUC2` (FCS:345-351), cycle `drawBoxes==3` |
| `cambridge-champaign` | 28×72 | random band | `doCAtoCH` 949-1118 CAMBRIDGE→CHAMPAIGN; `doCHtoCA` 779-947 back; n=155 | "CHAMPAIGN - CAMBRIDGE" (ui/SimuWindow.java:47-57, UIUC=3) |
| `cambridge-champaign-video` | 28×72 | fixed: 45 cells read off the demo video | same stages as above | same; this is the run recorded in `video.mp4` |
| `siebel-talbot` | 28×72 | random band | `doTalToSie` 1524-1631 **SIEBEL→TALBOT**; `doSieToTal` 1416-1522 TALBOT→SIEBEL; n=93 | "SIEBEL - TALBOT" (UIUC=4) |
| `urbana-maui` | 28×59 | random band | `doUrbanaToMaui` 2179-2306 URBANA→CDC-MAUI; `doMauiToUrbana` 2308-2435 back; n=114 | "URBANA - CDC-MAUI" (UIUC=5) |
| `champaign-pittsburgh` | 28×68 | random band | `doCP` 2606-2772 CHAMPAIGN→PITTSBURGH; `doPC` 2438-2604 back; n=153 | "CHAMPAIGN - PITTSBURGH" (UIUC=6) |
| `evanston-cambridge` | 30×61 | random band | `doCE` 1267-1412 EVANSTON→CAMBRIDGE; `doEC` 1120-1265 back; n=132 | "EVANSTON - CAMBRIDGE" (UIUC=7) |
| `minnesota-cambridge` | 28×67 | random band | `doMNToCA` 2018-2177 MINNESOTA→CAMBRIDGE; `doCAToMN` 1857-2016 back; n=146 | "MINNESOTA - CAMBRIDGE" (UIUC=8) |
| `buffalo-boston` | 30×50 | random band | `doBufToBos` 1633-1743 BUFFALO→BOSTON; `doBosToBuf` 1745-1855 back; n=97 | **none**: the UIUC=9 branch exists, but no button passes 9 |
| `test-start-end` | 21×21 (assumed) | none | `addTestStartEnd` 736-777: 40 scattered pairs | never called |
| `generic-grid-21x21` | 21×21 (example size) | fixed: 23 cells from `Graph.createGeneric2DGridGraph` (Graph.java:182-215) | no agents (`createGenericGridSystem` FCS:289-296 adds none) | never called |
| `example-graph2` | 5×6 | fixed: (2,1) (3,1) (3,2) (1,3), from `Graph.createExampleGeneric2DGridGraph2` (Graph.java:228-237) | no agents | never called |

For every multi-stage map the GUI loops the stages on one graph (`runSimulation`, FCS:48-257): the
goal set of stage k equals the start set of stage k+1, and the last stage returns to the first.
The tests check this chaining. The city maps' GUI paths are
`ui/DemoApplet.java` (button listener) → `ui/SimuWindow.java` branch, and each JSON records the exact lines.

Not included as maps, because they contain no fixed data:
- the random GUI instances (`createGridSystem2`, the distributed `createGridSystem`, `createGridSystemRe`), which come from `optimal_formation.graph`'s instance generators;
- `createGridSystemSpecial`, which reads a missing file `C:\Temp\paths_60_200_1_4`.

## Quirks preserved in the data

1. **Method names inverted relative to the data.**
   - `doTalToSie` moves SIEBEL (bottom, rows 18-24) to TALBOT (top, rows 3-9); `doSieToTal` does the reverse.
   - The order of the letters in a name is not a reliable direction: `doCE` goes EVANSTON→CAMBRIDGE, but `doCP` goes CHAMPAIGN→PITTSBURGH.
   - Each stage carries a `label` that states what the data actually depicts.
2. **Button label order.** "CHAMPAIGN - CAMBRIDGE" starts at CAMBRIDGE. Every other button names the starting word first.
3. **Start/goal overlap and self-pairs.** The centralized `addStartAndEnd` allows both; the paper assumes disjoint sets (erratum P8).
   - In `doUtoC`/`doCtoU`, 19 of 27 agents have start = goal.
   - `doUtoI`/`doItoU` share the vertex (10,16).
4. **`removeVertex(row, col)` takes (y, x).** The paper example's source calls `removeVertex(1,3)`, which removes cell (x,y) = (3,1).
5. **Random band holes** (`Graph.createGeneric2DGridGraphWithHoles(rows, cols, dc)`, Graph.java:407-432). The generator makes 60 attempts; each draws `y = 12 + (int)(Math.random()*5)` and then `x = (int)(Math.random()*72)`, and keeps the hole only if the graph stays connected.
   - **x is hard-coded to [0,72)** even on 50-68 column grids. Through the unchecked `getId`, an x ≥ cols aliases into row y+1, so holes can appear in row 17 (issue Q8/Q9).
   - No start or goal of any map lies on a cell the band can reach. The tests check this, including the aliased cells.
   - The generator is random on every launch.
6. **`addTestStartEnd` looks like a captured random instance.** Its starts and goals are each in increasing vertex-id order, which is the print order of `dumpStartAndGoals`. This is an inference.

## Deterministic holes for `random_band` maps

`MapSpec.hole_cells(seed=None, compat="fixed")` and `maps.band_holes(rows, cols, seed, compat=...)`
replay the generator with `Math.random()` taken as `java.util.Random(seed)`. This is what the
reference configuration does when it re-seeds the generator behind `Math.random` (DESIGN.md sec. 6).
The default seed is `maps.DEFAULT_BAND_SEED = 1`.

- `compat="original"` is exact, aliasing included. It equals the Java output (`removed vertex ids`) for seeds 1-5 on all six band grid sizes, i.e. 30 of 30 cases recorded from the live JVM. Three of those cases are embedded in `tests/test_maps.py`.
- `compat="fixed"` draws x from [0, cols), so nothing aliases. The random stream is the same, so on the 72-column maps it equals `original`.

## The demo video (`cambridge-champaign-video.json`)

**Source.** `video.mp4`, our demo video from 2012 (the date is from our records; the file itself carries none): 1280×720, 30000/1001 fps, 300 frames. It shows the GUI button "CHAMPAIGN - CAMBRIDGE": first CAMBRIDGE→CHAMPAIGN, then back, on one random-band graph.

**Availability.** The video file is not distributed with this repository, and we know of no public copy (the CDC'12 paper points to a project page for supplementary material, `http://msl.cs.uiuc.edu/~jyu18/pe/formation.html` in its footnote 1; we have not checked whether it still serves the video). Everything we read off the video is in `optimal_formation/data/maps/cambridge-champaign-video.json`: the holes, every per-step occupancy state of both legs, the frame where each state first appears, and the file's sha256. The meets can be checked from the JSON alone; only rerunning `extract_video_holes.py` needs the file:

```sh
python3 -c "import json; v=json.load(open('optimal_formation/data/maps/cambridge-champaign-video.json'))['video']; print([[(t, len(s)) for t, s in enumerate(leg['states']) if len(s) < 155] for leg in v['legs']])"
```

```text
[[(18, 154)], [(21, 154)]]
```

**Grid.** Line profiles of frame 1 give 72 vertical and 28 horizontal lines.
- The fit is `x_px = 128.949 + 14.3178·x` and `y_px = 233.541 + 14.3173·y`, with a residual of at most 0.45 px.

**Holes.** The GUI draws one segment per graph edge.
- Each of the 3,932 potential edges gets a score: the background brightness next to the segment minus the brightness along its interior. The score is the median over all 300 frames.
- The highest missing-edge score and the lowest drawn-edge score are 42 grey levels apart, so the threshold (25) is unambiguous.
- A vertex is a hole iff none of its edges is drawn.
- Results:
  - Every potential edge is drawn iff both of its endpoints exist (0 exceptions).
  - **45 holes**, all in rows 12-16, and the graph is connected.
  - No hole lies on a start or goal.
  - 299 of 300 frames give the same set on their own. Frame 104 has one compression artifact next to (45,12).
- The extracted grid was drawn over frame 1 (`--overlay`) and inspected: every red circle sits on a blank patch, and every kept vertex sits on a line crossing.

**Per-step positions.** A vertex is occupied iff the 7×7 patch at its centre is dark: agents have a mean of about 57 and empty vertices more than 200, with no ambiguous patches.
- Each distinct consecutive occupancy set is one `orderedMove` step.
- **Makespans: 28 (CAMBRIDGE→CHAMPAIGN, frames 1-140) and 27 (back, frames 140-278)**, as we measured by frame differencing (docs/notes/original-code-issues.md Q20/Q1).
- Each leg's first and last states equal the code's start and goal sets exactly.
- Every step between full states is reachable by unit moves (bipartite matching).
- Each leg contains **one meet**: a step where 154 vertices are occupied by 155 agents, i.e. two agents share a vertex. This is the original `orderedMove` meet bug (issue Q1).
  - Leg 1, step 18: the shared vertex is one of (46,7), (45,8), (46,8), (46,9).
  - Leg 2, step 21: one of (55,19), (56,19), (57,19).
- The JSON keeps every state (`video.legs[k].states`, unlabeled) and the frame where each first appears. Agent identities cannot be read from the video.

**Findings.**
- **The hole count does not fit the committed generator.** With 60 attempts, seeds 1-2000 give 48-60 holes (median 55) and never 45 or fewer. With about 48-50 attempts, 45 is typical. The video was therefore probably recorded with an earlier or later variant of the generator that made fewer attempts. This is an inference; rows 12-16 and x in [0,72) do match the code.
- **The run is not reproduced exactly.** Running the original code on these holes (JDK 17, doCAtoCH then doCHtoCA on one graph):

  | configuration | makespans | meets | matches the video's per-step states? |
  |---|---|---|---|
  | reference configuration (`-XX:hashCode=2`, identity `Point`, `hungarian` stub) | 27 and 26 | one per leg | no |
  | coordinate-hashed `Point` (`hashCode = f(x, y)`)\* | 28 and 27 | one in leg 1, none in leg 2 | no: the occupancy sets already differ in 104 cells after step 1 |

  \* From an earlier scratch build of our `Point` stub whose `hashCode` depended on the
  coordinates (a `-Dformation.point.hash=coord` switch). The switch is not part of the reference
  configuration and was removed (`original/java/stubs/geometry/drawable/Point.java`), so this row
  cannot be reproduced with the shipped stubs; we keep it as a record of what we tried.

  So the recorded run's tie-breaks (JDK 6 hash orders, the lost `BipartiteMatcher`) are not recovered. `expected.makespans` and `expected.meets` are observations to compare against, not golden outputs.
