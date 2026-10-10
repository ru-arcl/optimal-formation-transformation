# Errata and discrepancies in the papers

Errors, ambiguities and code-versus-paper discrepancies we found in

- **CDC'12**: J. Yu and S. M. LaValle, *Distance Optimal Formation Control on Graphs with a Tight
  Convergence Time Guarantee*, IEEE CDC 2012, pp. 4023-4028;
- **CDC'13**: J. Yu and S. M. LaValle, *Shortest Path Set Induced Vertex Ordering and its
  Application to Distributed Distance Optimal Formation Path Planning and Control on Graphs*,
  IEEE CDC 2013, pp. 2775-2780.

Page references give the page of the paper and, in parentheses, the proceedings page. We found
P1-P11 while transcribing the papers' figures and tables (`tests/fixtures/paper/`) and checking
every claim against independent computations and the original code, and P12 while implementing
Sec. VI. Bugs of the code are in docs/notes/original-code-issues.md (`Qn`).

Everything we could check and found **correct**: the CDC'12 Fig. 1 graph and Table I (a valid,
collision-free schedule of total distance 44, the optimum, makespan 8; identical in both papers);
Fig. 2 / Lemma 2; Fig. 5 (`n + l - 1` is attained exactly); Fig. 6 / Prop. 9 (distance 6 vs 8,
makespan 3 vs 2); the CDC'13 Fig. 3 switch; the Table II and III cells against the text ("24 s",
"about 100 steps", "only 10 steps"); Theorem 8 up to the shift of P2. The tests are in
`tests/test_paper.py`, `tests/test_ordering.py`, `tests/test_algorithm2.py` and
`tests/test_weighted.py`.

Commands run from the repository root (Python >= 3.9, no dependencies; the `pytest` lines need
the `test` extra). Each was run and its output pasted underneath.

| id | where | summary |
|---|---|---|
| [P1](#p1) | CDC'13 p.3 (2777) | broken equation reference "(??)" |
| [P2](#p2) | CDC'13 Lemma 7 eq. (3), Thm 8 | `d_c` can be negative; a shift is needed |
| [P3](#p3) | CDC'13 Cor. 13 vs Sec. V | `O(n + l - 1)` vs "again `n + l - 1`" |
| [P4](#p4) | CDC'13 Lemma 14, Thm 16 | "necessary" holds only in the worst case |
| [P5](#p5) | CDC'13 footnote 2 | the unit-square example loses time, not distance |
| [P6](#p6) | CDC'12 p.2 (4024), Table I | Table I is not a Schedule 5 output |
| [P7](#p7) | CDC'13 Algorithm 2 | ambiguous lines 5-7 and 10; a literal reading deadlocks |
| [P8](#p8) | CDC'12 p.1 (4023) | disjoint start/goal sets assumed; the code and data overlap |
| [P9](#p9) | CDC'12 Sec. V-B | "2D grids", but the timing code uses 20% holes |
| [P10](#p10) | CDC'12 Table III | not reproducible exactly |
| [P11](#p11) | CDC'12 Fig. 7 | drawn by an older version of the drawing code |
| [P12](#p12) | CDC'13 Cor. 15 | the "pretend all edges have length `d_max`" argument does not give the bound |

---

### P1
**Broken reference** -- CDC'13 p.3 (2777), last paragraph of the right column.

- "Assuming such a `d_c`, which can be obtained easily using (??)." The equation reference is
  unresolved (LaTeX `??`) and the sentence is a fragment. The intended reference is presumably
  eq. (3) of Lemma 7.
- Evidence: the published PDF, p.3.

### P2
**`d_c` can be negative** -- CDC'13 Lemma 7, eq. (3), and Theorem 8, p.3 (2777).

- Theorem 8 states `d_c : V(Q_c) -> Z+`, but the merge rule of eq. (3) can produce negative
  values. On Fig. 1, merging `q_4` into `d_5` at `u* = (1, 4)` gives
  `d_c((0, 3)) = d_5(u*) + d_4((0, 3)) - d_4(u*) = 1 + 0 - 2 = -1`. The introduction says the
  ordering is unique "up to an additive constant", so a shift repairs it.
- Reproduce (`lemma7_merge` is eq. (3) without a shift; `distance_values` shifts every cluster to
  minimum 0):

```sh
python3 -c "
import json
from optimal_formation.ordering import distance_values, lemma7_merge
q = json.load(open('tests/fixtures/paper/fig1_graph.json'))['unscheduled_paths_Q']
Q = [[tuple(c) for c in q[str(a)]] for a in range(1, 7)]
print(lemma7_merge(Q, [4, 3])[(0, 3)], min(distance_values(Q).values()))
"
```

```text
-1 0
```

- In the code: `optimal_formation.ordering.distance_values` (shift per cluster by default).

### P3
**`O(n + l - 1)` vs `n + l - 1`** -- CDC'13 Corollary 13, p.5 (2779), vs Sec. V, p.4 (2778).

- The Sec. V text promises Schedule 12 works "again with a convergence time of `n + l - 1`",
  while Corollary 13 only states `O(n + l - 1)`. The two statements differ in strength.
- The implemented Schedule 12 (lazy switch, Q3) is indeed slower than Algorithm 2 on CDC'13
  Fig. 3 (4 vs 3 steps), still within `n + l - 1 = 6`:

```sh
python3 -c "import optimal_formation as of; q=[[3,4],[1,2,3,4,5,6]]; print(of.schedule(q,'distributed').makespan, of.schedule(q,'algorithm2').makespan)"
```

```text
4 3
```

- We observed no violation of `n + l - 1` by the implemented schedule in our random tests, but
  have no proof for the lazy switch.

### P4
**"Necessary" only in the worst case** -- CDC'13 Lemma 14 and Theorem 16, p.5 (2779).

- "`l + (n - 1) d_max` time steps is necessary" can only hold as a worst case over instances:
  read for every instance it is false (e.g. whenever no two shortest paths share an edge).
  Theorem 16 calls the bound sufficient *and necessary* for every `1 <= c(e) <= d(e)`, but for
  `c(e) = d(e)` the paper's own subdivision argument gives `n + l - 1`, which is strictly
  smaller on the paper's own worst-case construction.
- Reproduce on the Lemma-14 two-star instances (`tests/fixtures/paper/cdc13_weighted_bounds.json`):
  with unit capacity the schedule needs exactly the claimed bound (also the minimum, by an
  integer program we solved for these instances); with `c = d` it is faster:

```sh
python3 -c "
import json
from optimal_formation.weighted import WeightedGraph, schedule_weighted
for inst in json.load(open('tests/fixtures/paper/cdc13_weighted_bounds.json'))['instances']:
    spans = []
    for cap_is_len in (False, True):
        es = [(a, b, inst['edge_length'][a + '|' + b],
               inst['edge_length'][a + '|' + b] if cap_is_len else inst['edge_capacity'][a + '|' + b])
              for a, b in inst['edges']]
        spans.append(schedule_weighted(WeightedGraph.from_edges(es, inst['vertices']), inst['starts'], inst['goals']).makespan)
    print('claimed bound', inst['claimed_bound'], '| c = 1:', spans[0], '| c = d:', spans[1])
"
```

```text
claimed bound 8 | c = 1: 8 | c = d: 7
claimed bound 10 | c = 1: 10 | c = d: 8
claimed bound 15 | c = 1: 15 | c = d: 13
claimed bound 12 | c = 1: 12 | c = d: 10
```

- Reading: the bound is tight for the class (through its `c = 1` members), not necessary for
  every capacity map.

### P5
**Footnote 2's square** -- CDC'13 p.1 (2775), footnote 2.

- "Two agents occupy the diagonals of a square with two targets located on the other diagonal
  ... Distance optimality is only possible if the two agents choose different targets before
  starting moving." On the literal unit square (a 4-cycle) the agents see each other at t = 0
  (distance 2), so a distance-2 local protocol agrees on the targets before anyone moves: nothing
  is lost. The claim needs agents that cannot see each other at the start, e.g. a square of side
  2 (an 8-cycle), where the detour does cost distance. This is our reading of an informal
  remark rather than a hard error.
- Reproduce (`tests/test_paper.py::test_cdc13_footnote2`, needs networkx: detour equals the
  optimum on C4, exceeds it on C8; with targets agreed first every method is optimal):

```sh
python3 -m pytest -q -p no:cacheprovider tests/test_paper.py -k footnote2 2>&1 | tail -1 | sed 's/,.*//'
```

```text
2 passed
```

### P6
**Table I is not a Schedule 5 output** -- CDC'12 p.2 (4024) ("the paths are ordered to produce
the schedule in Table I") vs Schedule 5, p.3 (4025).

- Schedule 5 starts one robot per time step, but in Table I all six agents move between `t = 0`
  and `t = 1`. Table I is the compressed heuristic of CDC'12 Sec. V-C (`orderedMove` in the code,
  Q1/Q4), and it equals CDC'13 Algorithm 2 with `d_c` ties going to the higher index. Schedule 5
  takes 12 steps on Fig. 1, Table I 8.
- Reproduce: robots moving in the first step, and the makespans, for Table I, `ordered_move`,
  Schedule 5 and Algorithm 2 (high-index ties):

```sh
python3 -c "
import json, optimal_formation as of
t1 = json.load(open('tests/fixtures/paper/table1_schedule.json'))['schedule']
print('Table I     ', sum(t1[a][1] != t1[a][0] for a in t1), len(t1['1']) - 1)
for m, opts in (('ordered_move', {}), ('schedule5', {}), ('algorithm2', {'tie_break': 'high'})):
    s = of.solve('paper-example', method=m, **opts).schedule
    print(m.ljust(12), sum(a != b for a, b in zip(s.positions[0], s.positions[1])), s.makespan)
"
```

```text
Table I      6 8
ordered_move 6 8
schedule5    1 12
algorithm2   6 8
```

- Which configuration reproduces Table I *exactly* depends on tie-breaks the original left to
  lost libraries (docs/notes/reconstruction.md; `tests/test_paper.py::test_table1_reproduction_matrix`).

### P7
**Algorithm 2 is ambiguous** -- CDC'13 Algorithm 2, p.4 (2778).

1. Lines 5-7: it is not said whether agents parked at their tails stay "candidates", i.e.
   whether their vertex is reserved before other agents check line 7. If not, an agent can be
   admitted onto a parked agent's vertex (a meet).
2. Line 10 tests `v_i == tail(q_i)` after line 9 may have advanced `v_i`: the switch can be read
   as firing on arrival or one step earlier. Read literally, line 10 only runs after a move, so an
   agent that *starts* on its tail (a zero-length path) never switches; if that tail lies on
   another path, that path is blocked forever.
3. The switch partner, when several paths still have to pass the vertex, and ties in `d_c` are
   not specified.

- Our resolution (`optimal_formation/schedulers/algorithm2.py`, DESIGN.md sec. 4): parked agents
  keep their vertex and are assigned before any candidate; the switch fires on arrival and is
  evaluated for every parked agent at the start of each step; the partner is the closest agent
  that has yet to reach the vertex (ties: lower index); `d_c` ties go to the lower index
  (`tie_break="low"`) or the higher (`"high"`, which reproduces Table I).
- Reproduce the zero-length case (path graph 1-2-3, agent 0 starts on its goal 2, which lies on
  agent 1's path): with the resolution the agents switch at `t = 1` and finish in one step:

```sh
python3 -c "from optimal_formation.schedulers.algorithm2 import algorithm2; r = algorithm2([[2], [1, 2, 3]]); print(r.switches, r.positions)"
```

```text
[(1, 0, 1, 2)] [[2, 1], [3, 2]]
```

### P8
**Disjoint start and goal sets** -- CDC'12 p.1 (4023) ("this paper works with disjoint initial
and goal vertex sets").

- The centralized code does not enforce it (the checks are commented out,
  `original/java/src/projects/formation/system/FormationControlSystem.java:2828-2829`; Q10), and
  Table III, Table II and the demo maps were produced under the code's rule. The UIUC U<->C
  stages have 20 vertices that are both a start and a goal, 19 of them as self-pairs. Table II's
  "N/A" cells (`2n > |V|`) follow the paper's convention, not a limit of the code.

```sh
python3 -c "
import optimal_formation as of
for st in of.load_map('uiuc').stages:
    print(st.name, len(set(st.starts) & set(st.goals)), sum(a == b for a, b in zip(st.starts, st.goals)))
"
```

```text
doUtoI 1 0
doItoU 1 0
doUtoC 20 19
doCtoU 20 19
```

- The problem statement of this package follows the code (docs/DESIGN.md sec. 1); the CDC'13
  code enforces disjointness (`method="distributed"`).

### P9
**"2D grids" in the timing experiments** -- CDC'12 Sec. V-B, p.5 (4027) ("we used 2D grids as
the underlying graph").

- The timing code `runTests` builds every instance with 20% random holes
  (`createGridSystem2(..., false)`, `original/java/src/projects/formation/ui/SimuWindow.java:142-185`).
  Mitigated by the paper's remark that grids with holes showed "no performance differences".

```sh
grep -n "createGridSystem2" original/java/src/projects/formation/ui/SimuWindow.java
```

```text
134:			p.dcs.createGridSystem2(21, 21, numAgents, grid);
175:					p.dcs.createGridSystem2(ts[i][0], ts[i][1], ts[i][2], false);
```

### P10
**Table III is not reproducible exactly** -- CDC'12 Table III, p.5 (4027).

- The averages (10 random 21x21 instances per `n`, `orderedMove`) depend on the random instances
  (`Math.random()` was not seeded), on the matcher's tie-breaks (the matcher is lost) and on the
  Java 6 `HashSet` orders (Q5, Q6); none of these can be recovered. Under our reference
  configuration with seeds 1-10 every average is within 0.6 steps of the reported one.

```sh
python3 -c "
import json, optimal_formation as of
rep = json.load(open('tests/fixtures/paper/cdc12_reported_tables.json'))['table3_avg_convergence_steps']
for n, paper in zip(rep['agents'], rep['time_steps']):
    spans = [of.solve(*of.random_grid_instance(21, 21, n, seed=s, compat='original'), compat='original').makespan
             for s in range(1, 11)]
    print(n, paper, sum(spans) / 10)
"
```

```text
10 15.2 14.7
20 13.1 13.4
50 10.9 11.4
75 9.6 9.0
100 8.6 8.7
150 7.2 7.5
200 5.9 6.4
```

- The tests accept one step of tolerance (`tests/test_paper.py::test_table3_average_convergence_steps`).

### P11
**Fig. 7 was drawn by an older version of the drawing code** -- CDC'12 Fig. 7, p.5 (4027).

- The figure shows boxes and agent discs of colour (52, 54, 151); the code draws ovals and fills
  0x2F2F60 (`original/java/src/projects/formation/system/Vertex.java:54-55`,
  `original/java/src/projects/formation/system/Path.java:41-42`; Q29). The caption and the
  text's 75 agents are right: counting the connected components of the disc colours in the
  figure's embedded image gives exactly 75 discs.
- Evidence: image analysis of the published figure (not reproducible from this repository).

### P12
**Corollary 15's argument** -- CDC'13 Sec. VI, p.5 (2779): "If we pretend that all edges have the
same length `d_max`, Algorithm 2 can be easily extended to schedule a shortest path set Q.
Clearly, this provides an overestimate ... Since no agent is delayed more than `(n - 1) d_max`
time steps, the following corollary ... is immediate."

- Taken literally, the construction does not give the bound `l + (n - 1) d_max`: with every edge
  stretched to `d_max`, a single agent (`n = 1`, no delay at all) on a path of ten edges of
  length 1 followed by one edge of length 10 needs `11 * 10 = 110` steps, while
  `l + (n - 1) d_max = 20`. The delay argument bounds the waiting, but the stretched travel time
  itself exceeds `l`. The bound is plausible (we found no counterexample) but needs a different
  argument; the paper gives no proof.
- Our unit-capacity scheduler (`optimal_formation.weighted.schedule_unit_capacity`: Algorithm 2
  with real edge lengths, vertex reservations and capacity-1 edges, agents never stop inside an
  edge) meets the bound on this instance and on 26,000 random weighted instances:

```sh
python3 -c "
from optimal_formation.weighted import WeightedGraph, schedule_unit_capacity, unit_capacity_bound
g = WeightedGraph.from_edges([(k, k + 1, 1, 1) for k in range(10)] + [(10, 11, 10, 1)], list(range(12)))
print('d_max', g.d_max, '| bound', unit_capacity_bound(g, [0], [11]), '| ours', schedule_unit_capacity(g, [0], [11]).makespan,
      '| literal d_max construction', 11 * g.d_max)
"
```

```text
d_max 10 | bound 20 | ours 20 | literal d_max construction 110
```
