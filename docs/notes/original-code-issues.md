# Bugs and quirks of the original code

This is the list that `compat="fixed"` is defined against (docs/DESIGN.md sec. 3). For every
issue we give where it is in the original sources, what goes wrong, how to reproduce it with the
Python port in `compat="original"` (and, where it can run headless, with the original Java code
itself), what the effect is, and what `compat="fixed"` does instead.

We found Q1-Q30 while analysing the code before the port, and Q31-Q33 later, during adversarial
testing of the port. Severity: **A** affects the correctness of a claim of the papers, **B**
robustness or semantics, **C** cosmetic or dead code.

Paths are relative to the repository root. `CS` = the CDC'12 centralized package
`original/java/src/projects/formation/system/`, `DS` = the CDC'13 package
`original/java/src/projects/formation/distributed/schedule/system/`; `FCS` =
`FormationControlSystem.java`. Every `file:line` below names the verbatim original source.

**Running the reproductions.** The Python commands run from the repository root with no
dependencies. The Java commands drive the unmodified original classes through our golden
recorder under the reference configuration (docs/notes/reconstruction.md); they need a JDK (JDK
17 is the reference) on `JAVA`, `JAVA_HOME` or `PATH` and compile `original/java` on first use.
`python3 tests/java_bridge.py --brief X` runs request `X` (a JSON file, a golden record, or `-`
for standard input) and prints one line per leg; without `--brief` it prints the full record
(format: `tests/fixtures/golden/README.md`). Every command below was run and its output pasted
underneath (the `text` blocks).

| id | sev | summary | fixed mode |
|---|---|---|---|
| [Q1](#q1) | A | `orderedMove` lets a robot step onto a robot that stays (meet) | hand-off + fixpoint, collision-free |
| [Q2](#q2) | A | distributed schedule grants one free vertex twice | per-vertex grant memo |
| [Q3](#q3) | A | lazy goal switch instead of Algorithm 2's eager switch | kept; eager version is `algorithm2` |
| [Q4](#q4) | A | Schedule 5 is not implemented | implemented as `schedule5` |
| [Q5](#q5) | A | results depend on `HashSet<Vertex>` (identity) order | emulated; `order="sorted"` canonical |
| [Q6](#q6) | A | `HashSet<Integer>` order differs between Java 6/7 and 8+ | JDK 8+ emulated; `order="sorted"` |
| [Q7](#q7) | B | random pairs draw x from `[0, rows)`, y from `[0, cols)` | correct ranges |
| [Q8](#q8) | B | city-map hole band draws x from a hard-coded `[0, 72)` | `[0, cols)` |
| [Q9](#q9) | B | `getId` has no bounds check (aliasing) | out-of-range coordinates rejected |
| [Q10](#q10) | B | `addStartAndEnd` rejects silently; CS allows start/goal overlap | `ValueError` with the reason |
| [Q11](#q11) | B | random pair generation retries forever when no pair fits | `ValueError` |
| [Q12](#q12) | B | percent-hole generator: NPE (or endless loop) when removing every vertex | removes them; guarded |
| [Q13](#q13) | B | Algorithm 1 assumes `\|S\| = \|T\|` and reachability (AIOOBE / NPE) | `ValueError` |
| [Q14](#q14) | B | latent exceptions in Lemma 6 and in `Graph` | `ValueError` / safe answer |
| [Q15](#q15) | B | `sysInfo` is `null` headless; NPEs swallowed by the GUI | log collected in `Schedule.log` |
| [Q16](#q16) | B | zero-length standalone-goal paths: the last one wins | kept (harmless) |
| [Q17](#q17) | B | a later request overwrites an earlier one for the same occupant | kept (deterministic) |
| [Q18](#q18) | B | cleared (not recreated) forward-phase sets keep their capacity | emulated (log order only) |
| [Q19](#q19) | B | `moves` counts different things in the two variants | both counters reproduced |
| [Q20](#q20) | B | demo modes sleep inside `runSimulation` and reset `moves` | not ported (GUI) |
| [Q21](#q21) | B | legacy `planPaths` + `move()`: not optimal, livelock, NPE | refuses holes; `ValueError` |
| [Q22](#q22) | B | `createGridSystemSpecial` needs a missing file | not ported |
| [Q23](#q23) | C | `distributed/ui` runs the centralized legacy heuristic | named `legacy_greedy` |
| [Q24](#q24) | C | BFS never marks its root visited | emulated (harmless) |
| [Q25](#q25) | C | `edgeCountMap` keeps stale entries | emulated (harmless) |
| [Q26](#q26) | C | `Path.length` has three meanings | `len(path) - 1` everywhere |
| [Q27](#q27) | C | `getShortestPathSet2` is dead and wrong with holes | not ported |
| [Q28](#q28) | C | map method names inverted relative to their data | maps carry true labels |
| [Q29](#q29) | C | drawing drifted from CDC'12 Fig. 7 | not ported (GUI) |
| [Q30](#q30) | C | Swing calls off the event thread, leaked graphics | not ported (GUI) |
| [Q31](#q31) | B | `create2DGridGraph(rows, 1)` has no edges | path graph |
| [Q32](#q32) | B | `render` throws on an empty generic graph | no crash |
| [Q33](#q33) | B | Lemma-6 head id 0 is a valid vertex id outside grids | free head id |

---

### Q1
**`orderedMove` meet collisions** (A)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2954-2979` (`orderedMove`).
- **What:** robots are processed in priority order (the Lemma-6 order). `occupiedVertices`
  receives only the *post-move* positions of robots already processed, so robot `i` may enter
  the current vertex of a lower-priority robot `k > i` that then does not move (typically `k` is
  parked at its goal, which lies on `q_i`). The two robots end the step on one vertex. This
  contradicts the CDC'12 Sec. V-C description of the heuristic ("schedule a later path earlier
  when no conflict arises"). Head-on swaps are not checked either; they cannot occur on a
  distance-optimal path set (the union of its edges is acyclic), so only meets are observed.
- **Reproduce:** the minimal 4x4 instance (robot 1 steps onto robot 2, parked at vertex 10, at
  t = 3; 0-based robot ids as in `meets()`, drawn as robots 2 and 3 in panel (e) of
  `docs/media/concepts.png`), and the demo-video map:

```sh
python3 -c "from optimal_formation.schedulers.ordered_move import ordered_move as om; q=[[2,6,7,8],[5,6,10,11,12],[13,9,10]]; print(om(q, compat='original').meets(), om(q).meets())"
```

```text
[[3, 1, 2, 10]] []
```

```sh
python3 -m optimal_formation run --map cambridge-champaign-video --compat original | tail -2
```

```text
collisions             1 (meets 1, head-ons 0)
terminated             done
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/bug_central_meet_4x4__lemma6.json
```

```text
main: terminated=done states=6 makespan=5 fcs_moves=5 meets=[[3, 1, 2, 10]] head_on=[]
```

- **Effect:** the schedules behind the demos and the demo video contain collisions: 29 of the 50
  recorded map legs (`tests/fixtures/golden/map_*.json`) and one step in each leg of the video run
  (docs/notes/maps-provenance.md).
  Table III-style random 21x21 runs can collide too: none of the 40 recorded instances did, but a
  few percent of dense instances do.
- **Fixed:** two repairs (proofs in `optimal_formation/schedulers/ordered_move.py`): a finished robot
  sitting on an unfinished robot's remaining path takes over the rest of that path (hand-off),
  and a robot never enters a vertex held by a robot that stays (fixpoint; swaps are cancelled).
  Identical to the original whenever the original run ends `done` without a collision (always
  the case for a Lemma-6 order without a meet); collision-free, distance-optimal and
  deadlock-free on any order of a distance-optimal path set. On an order that is not a Lemma-6
  order the original can also stall without a collision: a finished higher-priority robot on
  the remaining path of a later robot blocks it forever (`terminated` is `no_progress`), while
  the fixed version hands off and finishes:

```sh
python3 -c "import optimal_formation as of; from optimal_formation.schedulers.ordered_move import ordered_move as om; q=[[3],[1,2,3,4]]; a=om(q, compat='original'); b=om(q); print(a.terminated, a.meets(), b.terminated, b.events)"
```

```text
no_progress [] done [{'t': 1, 'handoff': [1, 0], 'vertex': 3}]
```

### Q2
**Double grant in the distributed schedule** (A)

- **Where:** `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:286-301` (`doForwardTwoStepCheck`) together with `:261-273` (goal switch in `doForwardOneStepCheck`).
- **What:** a free vertex is granted to the first contender in `HashSet<Integer>` order, but the
  grant is not remembered. A goal switch later in the same forward phase can create a new
  contender for that vertex, and the second check grants it again: two agents move into one
  vertex.
- **Reproduce:** 2x5 grid; agent 0 parked at (2,0), agent 1 heading to (3,0), agent 2 passing
  through (2,0):

```sh
python3 -c "from optimal_formation.schedulers.distributed import distributed_schedule as ds; p=[[3],[9,4],[2,3,4,5]]; print(ds(p, compat='original').meets(), ds(p).meets())"
```

```text
[[1, 0, 1, 4]] []
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/bug_distributed_double_grant_2x5.json
```

```text
main: terminated=done states=3 makespan=2 fcs_moves=2 meets=[[1, 0, 1, 4]] head_on=[]
```

- **Effect:** vertex collisions, more often the denser the instance. On the CDC'13 GUI's own
  random instances (`createGridSystem(21, 21, n, grid)`: a 21x21 grid, with and without 20%
  holes, seeds 1-200 each, 400 runs per `n`), 1 run in 400 collides with the GUI's default of
  30 agents, 14 in 400 (3.5%) with 75 agents and 69 in 400 (17%) with 150 agents:

```sh
python3 -c "
import optimal_formation as of
run = lambda n, h, s: of.solve(*of.random_grid_instance(21, 21, n, holes=h, seed=s, variant='distributed', compat='original'), method='distributed', compat='original')
print([sum(not run(n, h, s).collision_free for h in (False, True) for s in range(1, 201)) for n in (30, 75, 150)])
"
```

```text
[1, 14, 69]
```
- **Fixed:** the grant is memoized per vertex and step; on every run where the original grants
  no vertex twice the output is identical (steps, events, log lines).

### Q3
**Lazy goal switch** (A)

- **Where:** `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:248-284` (`doForwardOneStepCheck`).
- **What:** an agent swaps goals with a parked agent only when that agent blocks it (Schedule 12
  as implemented). CDC'13 Algorithm 2, line 10, switches eagerly: as soon as an agent reaches
  its own goal (the tail of its path) and that goal lies ahead on another agent's path, the two
  switch. The lazy switch can cost extra steps.
- **Reproduce:** CDC'13 Fig. 3 with Q as drawn (path graph u2-x1-u1-v1-x2-v2 = ids 1..6): the
  code needs 4 steps, Algorithm 2 needs 3.

```sh
python3 -c "import optimal_formation as of; q=[[3,4],[1,2,3,4,5,6]]; print(of.schedule(q,'distributed',compat='original').makespan, of.schedule(q,'algorithm2').makespan)"
```

```text
4 3
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/paper_cdc13_fig3__distributed__q.json
```

```text
main: terminated=done states=5 makespan=4 fcs_moves=4 meets=[] head_on=[]
```

- **Effect:** the implemented schedule is slower than the paper's algorithm on some instances;
  we observed no violation of `n + l - 1` (not proven for the lazy switch).
- **Fixed:** kept: it is the scheduler as implemented (`method="distributed"`), and the
  difference is not a collision. The paper's eager version is `method="algorithm2"`.

### Q4
**Schedule 5 is not implemented** (A)

- **Where:** absent from both packages; the GUI runs `orderedMove` (`original/java/src/projects/formation/system/FormationControlSystem.java:48-58`).
- **What:** CDC'12 Algorithm 1 lines 6-8 (robot `i` departs at `t = i - 1`, Schedule 5) is the
  scheduler the `n + l - 1` proof is about; the code instead runs the Sec. V-C heuristic
  (`orderedMove`, Q1). The demo video has 28 and 27 steps per leg, which only `orderedMove`
  produces (Schedule 5 would need at least 155).
- **Reproduce:** Schedule 5 and `orderedMove` on CDC'12 Fig. 1:

```sh
python3 -c "import optimal_formation as of; print(of.solve('paper-example').makespan, of.solve('paper-example', method='schedule5').makespan)"
```

```text
8 12
```

- **Effect:** the guarantee the paper proves is for a schedule the code never ran (see also
  erratum P6).
- **Fixed:** `method="schedule5"` implements it (both modes give the paper's schedule).

### Q5
**`HashSet<Vertex>` order decides tie-breaks** (A)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:33-34` (`startLocationSet`, `endLocationSet`), `:281-285` (their `toArray()` is the matcher input order), `:3284-3303` (`standAloneGoals`, which decides the Lemma-6 order and so the robot priorities), `:3319-3323`.
- **What:** `Vertex` extends the lost `geometry.drawable.Point`; whether it overrode
  `equals`/`hashCode` is unknown. With identity hashing the iteration order of these sets depends
  on the JVM (identity-hash algorithm, flags, earlier allocations in the same JVM), and through
  it the matching among equal-cost assignments, the standalone-goal order and the final robot
  priorities. The standalone goals iterate in `HashSet` order, not in `T` order.
- **Reproduce:** under the reference configuration (`-XX:hashCode=2`, every identity hash 1) the
  matcher input order is a deterministic function of the insertion sequence that differs from
  the call order once the single bucket is treeified:

```sh
python3 -c "import optimal_formation as of; g,s=of.random_grid_instance(21,21,30,seed=1,compat='original'); print(s.starts[:6], s.start_order()[:6])"
```

```text
[184, 21, 419, 217, 77, 351] [97, 217, 184, 21, 419, 77]
```

```sh
python3 tests/java_bridge.py tests/fixtures/golden/random_central_n30_grid_s1.json | python3 -c "import json,sys; print(json.load(sys.stdin)['legs'][0]['plan']['S'][:6])"
```

```text
[97, 217, 184, 21, 419, 77]
```

- **Effect:** different, equally optimal plans and priorities, hence different schedules and
  makespans (CDC'12 Table I is reproduced only under some configurations; erratum P6 and
  docs/notes/reconstruction.md).
- **Fixed:** `order="java"` (default) emulates the reference configuration exactly, so fixed and
  original agree; `order="sorted"` replaces every such order with ascending vertex ids.

### Q6
**`HashSet<Integer>` order differs between JDKs** (A)

- **Where:** `original/java/src/projects/formation/system/Graph.java:152` (adjacency sets: every BFS tie-break), `original/java/src/projects/formation/system/FormationControlSystem.java:3346-3351` (Lemma-6 head edges), `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:291-301` (`agentSet`, which agent gets a contested free vertex).
- **What:** iteration order is deterministic for a given JDK but differs between Java 6/7 (the
  version the papers used) and Java 8+ (different supplemental hash, head vs tail insertion,
  treeified bins). On a full 21x21 grid about 72% of the BFS source-target paths differ
  (140,203 of 194,040 ordered pairs; command in docs/notes/reconstruction.md sec. 4).
- **Reproduce:** the distributed tie-break between agents 3 and 17, and between 1 and 17, on JDK
  8+ (Java 6/7 would give 17 in both cases):

```sh
python3 -c "from optimal_formation.schedulers.distributed import _first_in_java_int_set as f; print(f([3,17]), f([1,17]))"
```

```text
17 1
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/bug_distributed_tiebreak_1_vs_17.json
```

```text
main: terminated=done states=4 makespan=3 fcs_moves=3 meets=[] head_on=[]
```

- **Effect:** no recorded run of today's JVM reproduces the 2012 tie-breaks; table values that
  depend on them (Table III) can only be matched approximately (erratum P10).
- **Fixed:** the JDK 8+ order is emulated (`optimal_formation/_java.py`) in both modes;
  `order="sorted"` gives canonical tie-breaks.

### Q7
**x and y ranges swapped in `addRandomStartEnd`** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2811-2816`, `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:118-123`.
- **What:** x (column) is drawn from `[0, rows)` and y (row) from `[0, columns)`. Harmless on the
  square grids the GUI uses; on a non-square grid some columns are never drawn and some draws
  fall outside the grid (rejected, or aliased by Q9).
- **Reproduce:** 3x8 grid: every start has x < 3 in the original (vertex ids shown as (x, y)):

```sh
python3 -c "import optimal_formation as of; [print(c, sorted({g.xy(v) for v in s.starts})) for c in ('original','fixed') for g,s in [of.random_grid_instance(3,8,6,seed=1,compat=c)]]"
```

```text
original [(0, 0), (0, 1), (1, 1), (1, 2), (2, 0), (2, 2)]
fixed [(2, 1), (5, 0), (5, 1), (5, 2), (7, 0), (7, 2)]
```

```sh
echo '{"variant":"central","seed":1,"max_steps":0,"builder":{"call":"createGridSystem2","rows":3,"cols":8,"n":6,"grid":true}}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; print(sorted({((s-1)%8,(s-1)//8) for s,t in json.load(sys.stdin)['legs'][0]['instance']['pairs']}))"
```

```text
[(0, 0), (0, 1), (1, 1), (1, 2), (2, 0), (2, 2)]
```

- **Effect:** biased instances on non-square grids.
- **Fixed:** x from `[0, cols)`, y from `[0, rows)` (identical on square grids, the GUI case).

### Q8
**City-map hole band: hard-coded width 72** (B)

- **Where:** `original/java/src/projects/formation/system/Graph.java:407-432` (`createGeneric2DGridGraphWithHoles(rows, cols)`).
- **What:** 60 attempts, `y` in `[12, 16]`, `x` in `[0, 72)` regardless of the map width; on the
  50-68 column maps an `x >= cols` wraps through the unchecked `getId` (Q9) into row `y + 1`.
  The band is random on every launch.
- **Reproduce:** BUFFALO/BOSTON (50 columns): the original also removes cells in row 17:

```sh
python3 -c "import optimal_formation as of; m=of.load_map('buffalo-boston'); print(sorted({y for x,y in m.hole_cells(seed=1, compat='original')}), sorted({y for x,y in m.hole_cells(seed=1)}))"
```

```text
[12, 13, 14, 15, 16, 17] [12, 13, 14, 15, 16]
```

```sh
python3 tests/java_bridge.py tests/fixtures/golden/map_BufToBos__s1.json | python3 -c "import json,sys; print(sorted({y for x,y in json.load(sys.stdin)['graph']['removed']}))"
```

```text
[12, 13, 14, 15, 16, 17]
```

- **Effect:** holes outside the intended band on narrow maps.
- **Fixed:** `x` from `[0, cols)` (identical on the 72-column maps).

### Q9
**`getId` without bounds check** (B)

- **Where:** `original/java/src/projects/formation/system/Graph.java:239-241` (same in the DS copy).
- **What:** `getId(x, y) = y * columns + x + 1`; an out-of-range coordinate silently names
  another cell.
- **Reproduce:** on a 4x4 grid the start (5, 0) is accepted as vertex 6 = (1, 1):

```sh
python3 -c "from optimal_formation.graph import StartGoalSets, create_2d_grid_graph as G; s=StartGoalSets(G(4,4),'central','original'); print(s.add(5,0,3,3), s.starts)"
```

```text
True [6]
```

```sh
echo '{"variant":"central","max_steps":0,"graph":{"rows":4,"cols":4},"pairs":[[5,0,3,3]]}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; print(json.load(sys.stdin)['legs'][0]['instance'])"
```

```text
{'pairs': [[6, 16]], 'rejected_attempts': 0, 'rejected': []}
```

- **Effect:** wrong vertices for out-of-range input (and Q7/Q8 aliasing).
- **Fixed:** `StartGoalSets.add` rejects out-of-range coordinates; `solve` looks `(x, y)` up among
  the vertex coordinates and raises `ValueError` if there is no vertex there.

### Q10
**Silent rejection in `addStartAndEnd`; the CS copy allows start/goal overlap** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2818-2849` (the check at `:2834-2838` repeats `:2826-2832`; the disjointness tests are commented out at `:2828-2829`), `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:125-152` (`:141-144` repeats `:135-136`).
- **What:** a pair whose start is already a start, whose goal is already a goal, or that is off
  the graph is dropped with only a `false` return value. The centralized copy lets a vertex be
  both a start and a goal (the CDC'12 paper assumes disjoint sets, erratum P8); the distributed
  copy forbids that. Both accept self-pairs `s = g`.
- **Reproduce:** the second pair reuses start (0,0) and is dropped; the third reverses the first
  and is accepted by CS only:

```sh
python3 -c "from optimal_formation.graph import StartGoalSets, create_2d_grid_graph as G; [print(v, [s.add(0,0,1,1), s.add(0,0,2,2), s.add(1,1,0,0)], s.rejected) for v in ('central','distributed') for s in [StartGoalSets(G(4,4),v,'original')]]"
```

```text
central [True, False, True] 1
distributed [True, False, False] 2
```

```sh
echo '{"variant":"central","max_steps":0,"graph":{"rows":4,"cols":4},"pairs":[[0,0,1,1],[0,0,2,2],[1,1,0,0]]}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; i=json.load(sys.stdin)['legs'][0]['instance']; print(i['pairs'], i['rejected_attempts'])"
```

```text
[[1, 6], [6, 1]] 1
```

- **Effect:** fewer agents than requested without notice; map data that contains a rejected
  pair runs with one agent less (the UIUC cycle under the distributed rules).
- **Fixed:** explicit input to `solve` raises `ValueError` naming the rule; map data is added
  as the original does and the rejections are counted (`Result.sets.rejected`). The CS overlap
  rule is kept (docs/DESIGN.md sec. 1); `method="distributed"` enforces the CDC'13 rule and
  refuses a `StartGoalSets` built under the CDC'12 rule when a pair violates it.

### Q11
**Unbounded retry in `addRandomStartEnd`** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2811-2816`, `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:118-123`.
- **What:** `while (!addStartAndEnd(random...)) {}`: when no admissible pair is left (more agents
  than free vertices; distributed: at least half of them, since starts and goals are disjoint)
  the GUI hangs forever.
- **Reproduce:** five agents on a 2x2 grid (the Java code hangs; we do not run it):

```sh
python3 -c "import optimal_formation as of; of.random_grid_instance(2,2,5,seed=1,compat='original')" 2>&1 | tail -1
```

```text
optimal_formation._java.OriginalCodeHang: addRandomStartEnd: 5 start/goal pairs requested but at most 4 fit (0 placed) (FormationControlSystem.java:2811 loops forever)
```

- **Effect:** a frozen GUI.
- **Fixed:** `ValueError` instead of the hang; `compat="original"` raises `OriginalCodeHang`
  instead of looping. `random_grid_instance` raises as soon as the pairs still to be placed
  outnumber the drawable vertices that could still take them (each pair needs an unused start
  and an unused goal; in the distributed variant one or two vertices that are neither), so a
  hopeless request fails at once instead of spinning through ever rarer accepted draws (the
  original would still place a few more pairs before it hangs; the count in the message is
  where we stop). `add_random` itself checks periodically whether any admissible pair is left.
  Neither check changes the draw sequence or the pairs of a run that succeeds.

### Q12
**Percent-hole generator when every vertex is to be removed** (B)

- **Where:** `original/java/src/projects/formation/system/Graph.java:381-397` (`createGeneric2DGridGraphWithHoles(rows, cols, pct)`) and `:318-333` (`isConnectedWithoutVertex`).
- **What:** the loop draws cells until `(int)(rows*cols*pct)` vertices are removed, skipping cut
  vertices. When the last vertex is drawn its adjacency set has already been deleted (empty sets
  are deleted by `removeVertex`), and `isConnectedWithoutVertex` throws a
  `NullPointerException` (`:323`); if a stuck state without removable vertices could arise, the
  loop would never end.
- **Reproduce:** a 2x2 grid with 100% holes:

```sh
python3 -c "
from optimal_formation.graph import create_generic_2d_grid_graph_with_holes as holes
from optimal_formation._java import OriginalCodeError, math_random_generator as rng
print('fixed:', len(holes(2, 2, 1.0, rng(1), 'fixed')), 'vertices left')
try:
    holes(2, 2, 1.0, rng(1), 'original')
except OriginalCodeError as e:
    print('original:', type(e).__name__, e)
"
```

```text
fixed: 0 vertices left
original: JavaNullPointerException isConnectedWithoutVertex(2): no neighbour set (Graph.java:323)
```

```sh
echo '{"variant":"central","seed":1,"graph":{"rows":2,"cols":2,"holes":{"pct":1.0}}}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; e=json.load(sys.stdin)['exception']; print(e['class'], e['phase'], e['at'])"
```

```text
java.lang.NullPointerException setup ['projects.formation.system.Graph.isConnectedWithoutVertex:323', 'projects.formation.system.Graph.createGeneric2DGridGraphWithHoles:390']
```

- **Recorded:** goldens `edge_setup_holes_all` and `edge_setup_holes_all_distributed`.
- **Effect:** a crash for degenerate hole fractions (the GUI uses 20%).
- **Fixed:** the last vertex is removed as well (empty graph); a guard raises `ValueError` if no
  vertex is removable (never observed; it does not change the draw sequence).

### Q13
**Algorithm 1 assumes `|S| = |T|` and that every goal is reachable** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:3399-3444` (`getShortestPathSet`, `computeAllPairsShortestPaths`; the distributed copy at `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:336-381`).
- **What:** `pss` is allocated `|S| x |S|`, and `ps[j]` is read for every `j < |T|`. An
  unreachable goal (fewer BFS paths than targets) or `|T| > |S|` throws
  `ArrayIndexOutOfBoundsException` (CS `:3439`/`:3440`, DS `:376`/`:377`); a missing entry makes
  `setWeight` throw a `NullPointerException` (CS `:3406`, DS `:343`).
- **Reproduce:** a disconnected graph (edges a-b-c and d-e-f), in both packages:

```sh
python3 -c "
import optimal_formation as of
g = of.Graph.from_edges([(1, 2), (2, 3), (4, 5), (5, 6)])
for v in ('central', 'distributed'):
    try:
        of.plan(g, [1], [6], compat='original', variant=v)
    except of.OriginalCodeError as e:
        print(v, type(e).__name__, e)
"
```

```text
central JavaArrayIndexOutOfBoundsException computeAllPairsShortestPaths: 0 of 1 targets reachable from 1 (FormationControlSystem.java:3439)
distributed JavaArrayIndexOutOfBoundsException computeAllPairsShortestPaths: 0 of 1 targets reachable from 1 (FormationControlSystem.java:376)
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_plan_disconnected.json; python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_plan_disconnected_distributed.json
```

```text
main: exception=java.lang.ArrayIndexOutOfBoundsException phase=plan step=None at=projects.formation.system.FormationControlSystem.computeAllPairsShortestPaths:3439
main: exception=java.lang.ArrayIndexOutOfBoundsException phase=plan step=None at=projects.formation.distributed.schedule.system.FormationControlSystem.computeAllPairsShortestPaths:376
```

- **Effect:** crashes on infeasible input instead of an error message.
- **Fixed:** `ValueError` ("goal ... is not reachable from start ...", "need as many goals as
  starts", "... must be distinct").

### Q14
**Latent exceptions in Lemma 6 and `Graph`** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:3319` (`lengthPathMap.values().toArray(new Path[0])[0]` in `getUpdatedShortestPathSet`), `original/java/src/projects/formation/system/Graph.java:107` (`decrementEdgeCount` unboxes a missing count), `original/java/src/projects/formation/system/Graph.java:320-323` (`isConnectedWithoutVertex` on a vertex without adjacency set, see Q12).
- **What:** if no remaining start is reachable from any standalone goal (input that is not a
  shortest path set), Lemma 6 indexes an empty array; decrementing an edge the DAG does not have
  throws a `NullPointerException`. Neither happens on Algorithm 1 output (over 15,000 instances).
  Other input that is not a shortest path set does not crash but gives a silently wrong answer: a
  non-simple path, or simple paths whose union has a directed cycle (e.g. one path uses `4 -> 7`,
  another `7 -> 4`), let the BFS shortcut through the cycle, so the ordered paths are shorter
  than the input and no longer realize it. A shortest path set never has such a cycle (it could
  be cancelled, lowering the total length), so Algorithm 1 output is not affected.
- **Reproduce:** Lemma 6 on two opposite paths over one edge, and an unknown edge:

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.planning import order_injected_paths
g = of.Graph.from_edges([(1, 2)])
for f in (lambda: order_injected_paths(g, [[1, 2], [2, 1]], compat='original'), lambda: g.decrement_edge_count(2, 3)):
    try:
        f()
    except of.OriginalCodeError as e:
        print(type(e).__name__, e)
try:
    order_injected_paths(g, [[1, 2], [2, 1]])
except ValueError as e:
    print('fixed: ValueError', e)
"
```

```text
JavaArrayIndexOutOfBoundsException Lemma 6: no remaining start is reachable from a standalone goal (the input is not a shortest path set) (FormationControlSystem.java:3319)
JavaNullPointerException decrementEdgeCount: no edge 2 -> 3 (Graph.java:107)
fixed: ValueError the paths are not a shortest path set: their union contains the directed cycle 1 -> 2 -> 1 (Lemma 6 needs an acyclic union)
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_lemma6_swap.json
```

```text
main: exception=java.lang.ArrayIndexOutOfBoundsException phase=lemma6 step=None at=projects.formation.system.FormationControlSystem.getUpdatedShortestPathSet:3319
```

- **Effect:** crashes or wrong (shortened) paths, only on invalid input.
- **Fixed:** the Lemma-6 input is validated up front (one path per start/goal pair over graph
  edges, every path simple, an acyclic union) and rejected with `ValueError` and the reason
  (`path 0 is not a simple path (vertex 5 appears twice); ...`, `... directed cycle 4 -> 7 -> 4
  ...`); on valid input the update cannot fail, and its post-condition check stays as an internal
  guard. `is_connected_without_vertex` answers `True` for an
  isolated vertex (removing it cannot disconnect anything).

### Q15
**`GlobalConstants.sysInfo` is `null` headless** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:55`; `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:50, 61, 217, 223, 263`; the GUIs swallow the resulting exceptions (`original/java/src/projects/formation/ui/SimuWindow.java:242`, `original/java/src/projects/formation/distributed/schedule/ui/SimuWindow.java:85`).
- **What:** the information pane is a static `JTextArea` created by the GUI; without it every
  log call throws a `NullPointerException`. In the distributed GUI tick 1 would then never set
  `initialPathPlanned`.
- **Reproduce:** not reproducible through our recorder, which installs a text area that
  captures the lines (`original/java/harness/src/harness/Recorder.java`, `LogArea`). The port
  returns the lines in `Schedule.log`:

```sh
python3 -c "import optimal_formation as of; print(of.solve('paper-example').schedule.log, of.solve('paper-example', method='distributed').schedule.log)"
```

```text
['Total number of steps: 8'] ['Updating targets for agents to achieve distance optimality.', 'Total number of steps: 8']
```

- **Effect:** the original only runs inside its GUI.
- **Fixed:** not applicable (both modes collect the log lines).

### Q16
**Zero-length standalone-goal paths: the last one wins** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:3296-3303`.
- **What:** when several standalone goals are still valid sources (a robot already at its goal),
  each is put into a `TreeMap` under key 0, so the last one in `HashSet` order is taken.
- **Reproduce:** three robots already at their goals on a 1x5 path; the Lemma-6 iterations take
  the last standalone goal each time:

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.graph import StartGoalSets
g = of.create_2d_grid_graph(1, 5)
s = StartGoalSets(g, 'central', 'original')
for v in (1, 3, 5):
    s.add_ids(v, v)
print([it.as_dict() for it in of.plan(g, s, compat='original').lemma6_trace])
"
```

```text
[{'sag': [1, 3, 5], 'branch': 'zero', 'path': [5]}, {'sag': [1, 3], 'branch': 'zero', 'path': [3]}, {'sag': [1], 'branch': 'zero', 'path': [1]}]
```

```sh
echo '{"variant":"central","graph":{"rows":1,"cols":5},"pairs":[[0,0,0,0],[2,0,2,0],[4,0,4,0]]}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; print(json.load(sys.stdin)['legs'][0]['lemma6']['iterations'])"
```

```text
[{'sag': [1, 3, 5], 'branch': 'zero', 'path': [5]}, {'sag': [1, 3], 'branch': 'zero', 'path': [3]}, {'sag': [1], 'branch': 'zero', 'path': [1]}]
```

- **Effect:** none on motion (it only permutes robots that never move).
- **Fixed:** kept, so fixed and original agree.

### Q17
**`forwardRequestMap.put` overwrites** (B)

- **Where:** `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:258`.
- **What:** when two agents want the vertex of the same occupant, the later request (in
  forward-phase order) replaces the earlier one, so only the last requester follows the occupant.
  CDC'13 Sec. V says a random requester is chosen.
- **Reproduce:** 3x3 grid; agent 0 leaves vertex 5, agents 1 and 2 both want it; agent 2 (the
  later requester) follows:

```sh
python3 -c "from optimal_formation.schedulers.distributed import distributed_schedule as ds; r=ds([[5,6],[4,5,2],[8,5,2,1]], compat='original'); print(r.events[0]['requests'], r.positions[:2])"
```

```text
[[0, 2]] [[5, 4, 8], [6, 4, 5]]
```

```sh
echo '{"variant":"distributed","graph":{"rows":3,"cols":3},"paths":[[[1,1],[2,1]],[[0,1],[1,1],[1,0]],[[1,2],[1,1],[1,0],[0,0]]]}' | python3 tests/java_bridge.py - | python3 -c "import json,sys; l=json.load(sys.stdin)['legs'][0]; print(l['events'][0]['requests'], l['steps'][:2])"
```

```text
[[0, 2]] [[5, 4, 8], [6, 4, 5]]
```

- **Effect:** a deterministic instead of a random choice; correctness is unaffected.
- **Fixed:** kept.

### Q18
**Forward-phase collections are cleared, not recreated** (B)

- **Where:** `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:203-209`.
- **What:** `forwardMovableSet` and `forwardRequestMap` are fields that are `clear()`ed every
  step; `HashMap.clear()` keeps the table, so their iteration order (the order of the backward
  phase and of its log lines) depends on the largest earlier size.
- **Reproduce:** the same two elements iterate differently in a set that once held 40 elements:

```sh
python3 -c "
from optimal_formation._java import JavaHashSet
a, b = JavaHashSet(), JavaHashSet()
for k in range(40):
    a.add(k)
a.clear()
for s in (a, b):
    s.add(17); s.add(1)
print(a.to_list(), b.to_list())
"
```

```text
[1, 17] [17, 1]
```

- **Effect:** only the order of log lines and of the recorded movers; positions are unaffected.
- **Fixed:** emulated in `order="java"` (both modes), so the goldens' event order is reproduced.

### Q19
**`moves` means different things in the two packages** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2972-2975` vs `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:55`.
- **What:** the centralized counter is incremented once per round in which some robot moved; the
  distributed one on every tick after the first, whether or not anybody moved.
- **Reproduce:** a distributed run in which nobody can move counts three moves with makespan 0:

```sh
python3 -c "from optimal_formation.schedulers.distributed import distributed_schedule as ds; r=ds([[1,2],[2,2,3]], compat='original', idle_limit=3); print(r.fcs_moves, r.makespan, r.terminated)"
```

```text
3 0 no_progress
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_stutter_distributed.json
```

```text
main: terminated=no_progress states=2 makespan=0 fcs_moves=1 meets=[] head_on=[]
```

- **Effect:** "Total number of steps" in the two GUIs are not comparable.
- **Fixed:** `Schedule.fcs_moves` reproduces each code's counter; `makespan` (last step with
  motion) is computed independently for every scheduler.

### Q20
**Demo modes sleep inside `runSimulation` and reset `moves`** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:59-254` (sleeps at `:66, 94, 120, 140, ...`), `:725-734` (`reset` keeps `drawBoxes`/`stage`).
- **What:** the letter/city demos (`drawBoxes >= 2`) sleep 200 or 1000 ms inside the simulation
  step and call the next `do*` method, which resets `moves`, so no step count is ever reported
  for a demo. Every leg of a cycle reuses the same graph (and holes).
- **Reproduce:** GUI only. The port runs one stage per `solve` call; the stages of a map chain
  (the goals of stage k are the starts of stage k+1, tested in `tests/test_maps.py`).
- **Effect:** no step counts for the demos in the GUI.
- **Fixed:** not ported (GUI timing).

### Q21
**The legacy greedy prototype (`planPaths` + `move()`)** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:2851-3266` (NPE in `pickAnotherGoal`, `:3233-3242`, surfacing in `planLeastTurnPath`, `:2908`; `HashSet<Path>` at `:3033, 3058, 3091, 3101, 3158`).
- **What:** an earlier heuristic left in the code (reached from the `distributed/ui` window, Q23):
  goals are not a matching (duplicates possible), paths are 2-4x longer than optimal, robots can
  livelock, `pickAnotherGoal` throws a `NullPointerException` when no unused goal is left, and
  the order depends on identity hashes of `Path` objects.
- **Reproduce:** the NPE at step 182, a livelock, and the distance overhead (64 unit moves where
  22 suffice):

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.schedulers.legacy import legacy_greedy
g, s = of.random_grid_instance(21, 21, 75, seed=2, compat='original')
try:
    legacy_greedy(g, s, compat='original', max_steps=1500, idle_limit=300)
except of.OriginalCodeError as e:
    print(type(e).__name__, e, len(e.schedule.positions))
g, s = of.random_grid_instance(8, 8, 20, seed=90, compat='original')
print(legacy_greedy(g, s, compat='original', max_steps=1500, idle_limit=300).terminated)
g, s = of.random_grid_instance(8, 8, 20, seed=1, compat='original')
print(legacy_greedy(g, s, compat='original').total_distance, of.optimal_total_distance(g, s.starts, s.goals))
"
```

```text
JavaNullPointerException planLeastTurnPath: no goal vertex (FormationControlSystem.java:2908) 182
no_progress
64 22
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/legacy_21x21_n75_s2__npe.json; python3 tests/java_bridge.py --brief tests/fixtures/golden/legacy_8x8_n20_s90__deadlock.json
```

```text
main: terminated=exception states=182 makespan=61 fcs_moves=0 meets=[] head_on=[] exception=java.lang.NullPointerException phase=step step=182 at=projects.formation.system.FormationControlSystem.planLeastTurnPath:2908
main: terminated=no_progress states=493 makespan=192 fcs_moves=0 meets=[] head_on=[]
```

- **Effect:** not distance optimal, may not terminate; not the algorithm of either paper.
- **Fixed:** `method="legacy_greedy"` is available for comparison only. Fixed mode refuses graphs
  with holes (the planner walks straight through them) and raises `ValueError` instead of the
  NPE, on a livelock and at the step cap.

### Q22
**`createGridSystemSpecial` needs a missing file** (B)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:660-705`.
- **What:** reads `C:\Temp\paths_60_200_1_4`, which is not part of the code, and builds paths
  from fresh `Vertex` objects (id 0), so with identity equality its collision checks are void.
- **Reproduce:** not runnable (the file is missing).
- **Fixed:** not ported.

### Q23
**`distributed/ui` is mislabelled** (C)

- **Where:** `original/java/src/projects/formation/distributed/ui/SimuWindow.java` (the stale prototype window), which drives the centralized package's `planPaths`/`move()`.
- **What:** despite its package name it runs the legacy centralized heuristic (Q21), not the
  distributed schedule (that is `distributed/schedule/ui`).
- **Fixed:** the port names the heuristic `legacy_greedy`.

### Q24
**BFS never marks its root visited** (C)

- **Where:** `original/java/src/projects/formation/system/BFS.java:16-27, 87-91`.
- **What:** the root is enqueued once more when it is first seen as a neighbour. Harmless: the
  worker ignores already-parented vertices.
- **Fixed:** emulated in both modes (it does not change any result).

### Q25
**`edgeCountMap` keeps stale entries** (C)

- **Where:** `original/java/src/projects/formation/system/Graph.java:64-122`.
- **What:** entries for the Lemma-6 head's edges are never removed and accumulate. Harmless.
- **Fixed:** emulated (`Graph.edge_count`); no effect on results.

### Q26
**`Path.length` has three meanings** (C)

- **Where:** `original/java/src/projects/formation/system/Path.java:17`.
- **What:** edge count in the BFS paths, `size() - 1` elsewhere, and never set (0) in
  `planLeastTurnPath`.
- **Fixed:** the port uses `len(path) - 1` everywhere.

### Q27
**Dead code: `getShortestPathSet2` / `computeAllPairsShortestPathLengths`** (C)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:3478-3506`.
- **What:** never called; uses Manhattan distances, which are wrong on graphs with holes (and
  dereferences missing vertices).
- **Fixed:** not ported.

### Q28
**Map method names inverted relative to their data** (C)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:1416-1631` (`doSieToTal`, `doTalToSie`), `:1120-1412`; BUFFALO/BOSTON (`UIUC = 9`) has no GUI button (`original/java/src/projects/formation/ui/SimuWindow.java`).
- **What:** e.g. `doTalToSie` moves the robots from SIEBEL to TALBOT.
- **Reproduce:**

```sh
python3 -c "import optimal_formation as of; st=of.load_map('siebel-talbot').stage('doTalToSie'); print(st.name, '->', st.label)"
```

```text
doTalToSie -> SIEBEL -> TALBOT
```

- **Fixed:** every map stage carries a label with the true direction
  (docs/notes/maps-provenance.md); the method names are kept as stage names.

### Q29
**Drawing drifted from CDC'12 Fig. 7** (C)

- **Where:** `original/java/src/projects/formation/system/Vertex.java:54-55`, `original/java/src/projects/formation/system/Path.java:41-42`.
- **What:** the figure shows boxes and discs of colour (52,54,151); the code draws ovals and
  fills 0x2F2F60, so the drawing code changed after the figure was made (the figure's 75 agents
  are confirmed, erratum P11).
- **Fixed:** not ported (GUI).

### Q30
**GUI threading** (C)

- **Where:** the GUI threads in `original/java/src/projects/formation/ui/SimuWindow.java` and `original/java/src/projects/formation/distributed/schedule/ui/SimuWindow.java`.
- **What:** `JTextArea.append` is called off the event dispatch thread, `getDrawGraphics()` is
  never disposed, and every exception of the simulation thread is swallowed.
- **Fixed:** not ported (GUI).

### Q31
**`create2DGridGraph(rows, 1)` has no edges** (B)

- **Where:** `original/java/src/projects/formation/system/Graph.java:149-172` (same in the DS copy).
- **What:** the builder adds the neighbours `id-1, id+1, id-cols, id+cols` and then removes the
  ones off the grid: top row, left column, bottom row, right column. With one column,
  `id-1 = id-cols` and `id+1 = id+cols`, and every vertex is in both the left and the right
  column, so the left/right removals also delete the vertical neighbours. A 1xN grid is fine.
- **Reproduce:** the 4x1 adjacency, and a 3x1 instance (`run --random 5x1` in the CLI fails the
  same way in original mode):

```sh
python3 -c "import optimal_formation as of; print(of.create_2d_grid_graph(4,1,compat='original').adjacency(), of.create_2d_grid_graph(4,1).adjacency())"
```

```text
{1: [], 2: [], 3: [], 4: []} {1: [2], 2: [1, 3], 3: [2, 4], 4: [3]}
```

```sh
python3 -m optimal_formation run --random 5x1 --agents 1 --compat original; python3 -m optimal_formation run --random 5x1 --agents 2 | tail -1
```

```text
the original code throws java.lang.ArrayIndexOutOfBoundsException: computeAllPairsShortestPaths: 0 of 1 targets reachable from 4 (FormationControlSystem.java:3439)
terminated             done
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_plan_one_column_pairs.json; python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_plan_one_column_distributed.json
```

```text
main: exception=java.lang.ArrayIndexOutOfBoundsException phase=plan step=None at=projects.formation.system.FormationControlSystem.computeAllPairsShortestPaths:3439
main: exception=java.lang.ArrayIndexOutOfBoundsException phase=plan step=None at=projects.formation.distributed.schedule.system.FormationControlSystem.computeAllPairsShortestPaths:376
```

- **Effect:** every instance on a single-column grid crashes in planning (Q13).
- **Fixed:** `create_2d_grid_graph(..., compat="fixed")` (the default) skips the left/right
  removals when `cols == 1` and builds the path graph; identical for every `cols >= 2`.

### Q32
**`render` throws on an empty generic graph** (B)

- **Where:** `original/java/src/projects/formation/system/Graph.java:289-311` (`paint`; the DS copy is identical), called from `render` at the end of every GUI tick (`original/java/src/projects/formation/system/FormationControlSystem.java:256, 2807, 3515`; `original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java:64, 419`).
- **What:** for a *generic* graph (any graph with holes) `paint` starts a drawing BFS at
  `idVertexMap.values().toArray(new Vertex[0])[0]`, which throws
  `ArrayIndexOutOfBoundsException` when no vertex is left (100% random holes, or every cell
  removed). The run ends at step 1, after the "Total number of steps: 0" line.
- **Reproduce:** a 1x1 grid with 100% holes, in all three run loops:

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.graph import create_generic_2d_grid_graph_with_holes as h
from optimal_formation._java import math_random_generator as r
g = h(1, 1, 1.0, r(578), 'original')
for m in ('ordered_move', 'distributed', 'legacy_greedy'):
    try:
        of.solve(g, [], [], method=m, compat='original')
    except of.OriginalCodeError as e:
        print(m, type(e).__name__, e.schedule.positions, e.schedule.log)
print('fixed:', of.solve(g, [], []).terminated)
"
```

```text
ordered_move JavaArrayIndexOutOfBoundsException [[]] ['Total number of steps: 0']
distributed JavaArrayIndexOutOfBoundsException [[]] ['Total number of steps: 0']
legacy_greedy JavaArrayIndexOutOfBoundsException [[]] []
fixed: done
```

```sh
for n in edge_empty_central edge_empty_distributed edge_empty_legacy; do python3 tests/java_bridge.py --brief tests/fixtures/golden/$n.json; done
```

```text
main: terminated=exception states=1 makespan=0 fcs_moves=0 meets=[] head_on=[] exception=java.lang.ArrayIndexOutOfBoundsException phase=step step=1 at=projects.formation.system.Graph.paint:309
main: terminated=exception states=1 makespan=0 fcs_moves=0 meets=[] head_on=[] exception=java.lang.ArrayIndexOutOfBoundsException phase=step step=1 at=projects.formation.distributed.schedule.system.Graph.paint:309
main: terminated=exception states=1 makespan=0 fcs_moves=0 meets=[] head_on=[] exception=java.lang.ArrayIndexOutOfBoundsException phase=step step=1 at=projects.formation.system.Graph.paint:309
```

- **Effect:** a crash of the drawing code on a degenerate graph.
- **Fixed:** no rendering; the run ends normally (`"done"`). `compat="original"` emulates the
  `render` call after every tick (`optimal_formation.schedulers.common.original_render`).

### Q33
**The Lemma-6 head has vertex id 0** (B, latent)

- **Where:** `original/java/src/projects/formation/system/FormationControlSystem.java:3271` (`new Vertex(new Point2D.Double(-1, -1), -1, dc)`: the second argument is the radius, the id stays 0), used by `addHead` and removed again with `removeVertex(head)` (`:3304-3309, 3346-3374`).
- **What:** the super source of the Lemma-6 BFS gets id 0. Grid ids are `y*cols + x + 1 >= 1`, so
  the original never meets a real vertex 0, but on a graph that has one (e.g. 0-based networkx
  labels in our custom-graph API) the head merges with it and `removeVertex(head)` deletes the
  real vertex from the DAG: silently wrong schedules (robots that never reach their goals) or
  spurious "not a shortest path set" errors.
- **Reproduce:** the original logic on the one-edge graph 0-1 (start 1, goal 0) loses the goal;
  the fixed mode moves the robot:

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.planning import lemma6_update
g = of.Graph.from_edges([(0, 1)])
print(lemma6_update(g, [[1, 0]], [1], [0], compat='original')[0], of.solve(g, [1], [0]).schedule.positions)
"
```

```text
[[1]] [[1], [0]]
```

- **Effect:** none in the original (no vertex 0); a hazard for any port that accepts arbitrary ids.
- **Fixed:** when the graph or the path set contains vertex 0, the head gets an id below every
  vertex id; Lemma 6 also checks its post-condition (the ordered paths connect the starts to the
  goals with the input's total length).

---

## Notes on the golden recorder (not bugs of the original)

These are properties of our recorder (`original/java/harness/`) that the port has to mirror to
compare field by field; the parity tests found divergences here, so we record them.

- **Idle steps.** The GUI loops forever when nobody can move; the recorder stops after
  `idle_limit` consecutive steps in which *no robot changed its vertex*
  (`original/java/harness/src/harness/CentralRun.java:411-416`, `DistributedRun.java` likewise).
  A path that repeats a vertex (`[a, a]`) makes `orderedMove` advance without motion; such a
  step is idle. The port's `compat="original"` uses the same rule (golden `edge_stutter_*`):

```sh
python3 -c "from optimal_formation.schedulers.ordered_move import ordered_move as om; s=om([[1,1]], compat='original', idle_limit=1); print(s.positions, s.terminated, s.fcs_moves)"
```

```text
[[1], [1]] no_progress 1
```

```sh
python3 tests/java_bridge.py --brief tests/fixtures/golden/edge_stutter_idle1.json
```

```text
main: terminated=no_progress states=2 makespan=0 fcs_moves=1 meets=[] head_on=[]
```

- **`Graph.generic`.** Grids with explicit `removed` cells are marked generic (as the maps and
  the GUI generators do), custom graphs built by `HarnessAccess.customGraph` are not; this only
  matters for Q32 (golden `edge_empty_custom`: no crash).
- **Partial records.** When the original throws during planning or Lemma 6, the record keeps the
  arrays reached so far (`plan: {S, T}`; Lemma-6 iterations with `path: null` for the failing
  one). The port attaches the same partial result to its exception (`.path_set`, `.schedule`),
  and the tests compare it (goldens `edge_plan_*`, `edge_lemma6_swap`).
