# What was lost, how we reconstructed it, and the reference configuration

The refreshed implementation includes the Java source code behind our CDC 2012 and CDC 2013
papers (`original/java/src/`, copied verbatim). It was written for Java 1.6 in 2011-2013 against
our own utility libraries, which are unavailable. To define what `compat="original"` means for
the Python package, we reconstructed the supporting libraries and pinned every free choice in
a *reference configuration*. This note records what is missing, what we put in its place, and why
no run today can be "2012-exact". The details of the stubs and of the golden recorder are in
`original/java/README.md`; the bugs of the code are in `docs/notes/original-code-issues.md`
(`Qn`), the paper errata in `docs/notes/paper-errata.md` (`Pn`).

## 1. What was lost

| lost item | used by | what we did |
|---|---|---|
| `common.util.BipartiteMatcher` | Algorithm 1 line 4: `setWeight(i, j, 10000 - len)` for every start `i` and goal `j`, then `getMatching()` (`original/java/src/projects/formation/system/FormationControlSystem.java:3403-3412`; distributed copy `:340-349`) | reconstructed (`original/java/stubs/common/util/BipartiteMatcher.java`): an O(n^3) Hungarian method on `-weight`, with documented tie-break rules (sec. 2) |
| `geometry.drawable.Point` (superclass of `Vertex`) | coordinates; and, through `equals`/`hashCode`, the iteration order of every `HashSet<Vertex>` | reconstructed **without** `equals`/`hashCode` overrides (identity semantics, as `java.lang.Object`); whether the original overrode them is unknowable (Q5) |
| `geometry.drawable.{AbstractDrawable, DrawingContext, PointAgent}`, `geometry.Geometry`, `projects.ui.BasePanel`, `common.ui.awt.applet.container.AwtApplet` | drawing and applet plumbing | minimal stubs; never on the computational path |
| `common.util.IDGenerator` | object ids that are only printed | a counter from 0 |
| the input file of `createGridSystemSpecial` (`C:\Temp\paths_60_200_1_4`) | one unreachable demo (Q22) | not reconstructed |
| the random seeds | `Math.random()` was never seeded: random holes, random start/goal pairs and the city-map hole band differ on every launch | the recorder reseeds `Math.random()` by reflection; seeds are part of every request |
| the hole pattern of the demo video | the CAMBRIDGE <-> CHAMPAIGN run in the video | read off the video frames (`original/tools/extract_video_holes.py`; map `cambridge-champaign-video`, docs/notes/maps-provenance.md) |
| the JVM of 2012 (Java 1.6) | every `HashMap`/`HashSet` iteration order, identity hashes | not available; JDK 17 is the reference (sec. 3, 4) |
| the GUI's information pane in headless runs | every log call (Q15) | the recorder installs a capturing text area; the port returns the lines as `Schedule.log` |

Everything in `original/java/stubs/` is inferred from the call sites only, and every stub says so
in its header.

## 2. The matcher's tie-breaks

Most instances have several optimal assignments, so the matcher's tie-breaking decides which
paths are planned, and through them the schedule and its makespan. Our reconstruction (mode
`hungarian`, the reference) adds the rows (starts) one at a time in index order; in each Dijkstra
round it scans the unused columns (goals) in ascending order, replaces a column's slack and
predecessor only on a strictly smaller reduced cost (an earlier row keeps a tie), and picks the
column with the strictly smallest slack (the lowest index wins a tie). The result depends on the
order in which the caller lists starts and goals, which the centralized code takes from
`HashSet<Vertex>` iteration (Q5) and the distributed code from `addStartAndEnd` call order. A
second mode, `lexmin` (the lexicographically smallest optimal matching), is defined by the cost
matrix alone and is offered as `tiebreak="lexmin"`. Neither mode is known to coincide with the
lost original; the Python port implements both exactly (`optimal_formation/matching.py`).

## 3. The reference configuration

`compat="original"` means "what the original code does under":

1. **JDK 17** (Temurin 17.0.20.1);
2. **`-XX:+UnlockExperimentalVMOptions -XX:hashCode=2`**: every identity hash is 1. All
   `HashSet<Vertex>` and `HashSet<Path>` objects then iterate in an order that depends only on
   their insertion sequence (one bucket, treeified once large), instead of on object addresses or
   a JVM-internal random generator;
3. the stub **`Point` without `equals`/`hashCode`** (so the hash is that identity hash);
4. the stub **`BipartiteMatcher` in mode `hungarian`**;
5. **`Math.random()` reseeded** before each scenario through
   `java.lang.Math$RandomNumberGeneratorHolder.randomNumberGenerator` (needs
   `--add-opens java.base/java.lang=ALL-UNNAMED`; plus `java.base/java.util` for the recorder);
   equivalent to `new java.util.Random(seed)`.

The full command line of a run is

```
java -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 -Djava.awt.headless=true \
     --add-opens java.base/java.lang=ALL-UNNAMED --add-opens java.base/java.util=ALL-UNNAMED \
     -cp original/java/classes harness.Live < request.json
```

(`tests/java_bridge.py` builds the classes and wraps this.) The Python port emulates every piece
of it: `JavaHashMap`/`JavaHashSet` reproduce the JDK 8+ `HashMap` (resize splitting, treeified
bins, removal), identity keys hash to 1, `JavaRandom` is `java.util.Random`, and `matching.py` is
the reconstructed matcher (`optimal_formation/_java.py`, DESIGN.md sec. 3.1). Under this
configuration the port reproduces all 163 recorded runs (`tests/fixtures/golden/`) field by
field, and fresh random requests against the live Java code (`python -m pytest -m java`).

The goldens are reproducible: re-recording them (any number of parallel JVMs) gives
byte-identical files:

```sh
original/java/record_goldens.sh --check > /dev/null 2>&1 && echo "all goldens identical"
```

```text
all goldens identical
```

When we recorded the first 145 goldens under JDK 11 as well, all were identical except the *text* of one
`NullPointerException` (JDK 14+ adds "helpful" messages), so the tests compare exception class,
phase, step and the top stack frame, never the message.

## 4. Why no golden can be "2012-exact"

The reference configuration makes the original deterministic, but it does not make it equal to
the runs behind the papers' tables and figures:

1. **Java 6 `HashMap` orders.** The papers' code ran on Java 1.6 (CDC'12 footnote 2). Java 6/7
   `HashMap` applies a different supplemental hash (`h ^= (h >>> 20) ^ (h >>> 12);
   h ^ (h >>> 7) ^ (h >>> 4)`), inserts new entries at the *head* of a bucket and never
   treeifies; Java 8+ uses `h ^ (h >>> 16)`, appends at the tail, and treeifies large bins. So
   even `HashSet<Integer>` -- the adjacency sets that decide every BFS tie-break (Q6) -- iterates
   differently. Our model of the Java 6 order (from the JDK 6 sources; we had no Java 6 binary to
   confirm it) differs from JDK 17 on most grid vertices (359 of 441 on a full 21x21 grid), and
   about 72% of all BFS source-target paths change (140,203 of the 194,040 ordered pairs with
   `s != t`; counted below). The neighbour order of three vertices of a 21-column grid:

```sh
python3 -c "
from optimal_formation._java import JavaHashSet
def h6(h):
    h ^= (h >> 20) ^ (h >> 12)
    return h ^ (h >> 7) ^ (h >> 4)
for v in (23, 200, 230):
    nb = [v - 1, v + 1, v - 21, v + 21]   # insertion order of Graph.create2DGridGraph
    s = JavaHashSet()
    for e in nb:
        s.add(e)
    java6 = [e for _, e in sorted(((h6(e) & 15, -k), e) for k, e in enumerate(nb))]
    print(v, 'JDK 8+:', s.to_list(), 'Java 6:', java6)
"
```

```text
23 JDK 8+: [2, 22, 24, 44] Java 6: [2, 22, 24, 44]
200 JDK 8+: [179, 199, 201, 221] Java 6: [221, 201, 179, 199]
230 JDK 8+: [209, 229, 231, 251] Java 6: [251, 231, 229, 209]
```

   The count: the same model applied to every vertex of the full 21x21 grid (off-grid
   neighbours dropped), then every BFS path of the port compared with the JDK 8+ order:

```sh
python3 -c "
import optimal_formation as of
from optimal_formation.bfs import compute_shortest_paths
def h6(h):
    h ^= (h >> 20) ^ (h >> 12)
    return h ^ (h >> 7) ^ (h >> 4)
g8 = of.create_2d_grid_graph(21, 21)
V = g8.vertex_ids()
j6 = {}
for v in V:
    nb = [e for e in (v - 1, v + 1, v - 21, v + 21) if e in g8.neighbors(v)]
    j6[v] = [e for _, e in sorted(((h6(e) & 15, -k), e) for k, e in enumerate(nb))]
g6 = g8.copy(); g6.neighbors = lambda v: j6[v]
diff = tot = 0
for s in V:
    a = {p[-1]: p for p in compute_shortest_paths(g8, s, V)}
    b = {p[-1]: p for p in compute_shortest_paths(g6, s, V)}
    tot += len(V) - 1; diff += sum(a[t] != b[t] for t in V if t != s)
print(sum(j6[v] != list(g8.neighbors(v)) for v in V), 'of', len(V), 'vertices;', diff, 'of', tot, 'paths (%.1f%%)' % (100.0 * diff / tot))
"
```

```text
359 of 441 vertices; 140203 of 194040 paths (72.3%)
```

   The distributed tie-break between two agents competing for one vertex changes as well: by
   the same model Java 6 picks agent 17 over both 3 and 1, JDK 17 picks 17 over 3 but 1 over 17
   (goldens `bug_distributed_tiebreak_*`).
2. **Identity hashes.** In 2012 the iteration order of every `HashSet<Vertex>` came from identity
   hashes, which depend on the JVM's (unspecified, version-dependent) hash algorithm and on every
   earlier hash request in the same JVM. Even the same build in one JVM gives different path sets
   when a scenario is repeated. `-XX:hashCode=2` replaces this with a fixed order we can emulate,
   not with the 2012 order.
3. **`Point.equals`/`hashCode`.** If the lost `Point` compared coordinates, the `HashSet<Vertex>`
   orders (and with them the matcher input and robot priorities) were different again. Our
   emulation could follow such a hash too (`JavaHashSet` with a custom `hash_code`, treeified bins
   included), but which `Point` the papers' runs used is unknown.
4. **The matcher.** Its tie-breaks are unknown (sec. 2). CDC'12 Table I shows how much this
   matters: under the reference configuration it is reproduced exactly with `hungarian` and not
   with `lexmin` -- the opposite holds for some other combinations of hash and matcher we tried:

```sh
python3 -c "
import optimal_formation as of
for tb in ('hungarian', 'lexmin'):
    print(tb, [of.solve('paper-example', method=m, tiebreak=tb).makespan for m in ('ordered_move', 'distributed')])
"
```

```text
hungarian [8, 8]
lexmin [9, 8]
```

   (Table I has makespan 8; `tests/test_paper.py::test_table1_reproduction_matrix` checks which
   method/tie-break combinations give the table's trajectories, erratum P6.)
5. **Unseeded randomness.** The random instances behind CDC'12 Tables II and III and the random
   hole bands of the demos were never recorded. Table III can therefore only be compared on
   average (erratum P10); our seeds 1-10 land within 0.6 steps of every reported average.

So the goldens are exact records of *this* configuration, chosen to be deterministic and
emulable, and the paper's numbers are compared with tolerances where they depend on the items
above.

## 5. Checks that keep the reconstruction honest

- `original/java/probe/` records Java's own `HashSet`/`HashMap`/`Random` orders, the original
  graph builders and the matcher stub; `tests/test_java_emulation.py` and
  `tests/test_graph_bfs_matching.py` compare the Python emulation with those recordings (and
  live, with a JDK).
- The recorder runs a line-by-line copy of `getUpdatedShortestPathSet` next to the original and
  fails if their outputs differ, so the recorded Lemma-6 traces cannot drift
  (`original/java/harness/src/projects/formation/system/Lemma6Tracer.java`).
- Independent oracles (`tests/independent.py`, networkx and scipy) check every path set for
  shortest paths and an optimal total, without using the port's planner.
