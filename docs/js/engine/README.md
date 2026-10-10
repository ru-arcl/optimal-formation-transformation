# Browser engine (`docs/js/engine/`)

A dependency-free JavaScript port of the parts of the Python package `optimal_formation` that the
static demo needs. It reproduces the Python results **exactly** (same paths, same robot order, same
schedule step by step, same metrics, same errors), for both `compat="original"` and
`compat="fixed"` and both `order="java"` and `order="sorted"`. Legacy greedy, `weighted.py` and
custom (non-grid) graphs are not ported.

## Files

Classic scripts (no ES modules, no `fetch`, no build step), so `docs/index.html` works from
`file://`. Each file wraps itself as
`(function (root) { ... root.OF = root.OF || {}; ... })(typeof window !== 'undefined' ? window : globalThis)`
and also sets `module.exports` under node. Load them in this order:

| file | port of | namespace |
|---|---|---|
| `../maps-data.js` | `optimal_formation/data/maps/*.json` (generated) | `OF_MAPS` |
| `_java.js` | `_java.py`: `JavaHashMap`/`JavaHashSet` (JDK 17 order incl. treeified bins), `JavaRandom` (`Math.random()`), the `OriginalCodeError` family, `ValueError` | `OF.java` |
| `graph.js` | `graph.py`: `Graph`, grid builders, random/band/generic holes, `StartGoalSets` (`addStartAndEnd` rules), `randomGridInstance` | `OF.graph` |
| `bfs.js` | `bfs.py` (BFS with the original tie-breaks) | `OF.bfs` |
| `matching.js` | `matching.py` (Hungarian stub, `hungarian`/`lexmin`) | `OF.matching` |
| `planning.js` | `planning.py` (Algorithm 1 + Lemma 6, head-id fix Q33) | `OF.planning` |
| `ordering.js` | `ordering.py` (`distanceValues`, CDC'13 `d_c`) | `OF.ordering` |
| `check.js` | `check.py` (meets, head-ons, `l`, optimal total distance) | `OF.check` |
| `schedulers/common.js` | `schedulers/common.py` (`Schedule`, the original's `render` crash) | `OF.schedulers` |
| `schedulers/ordered_move.js` | `orderedMove` (original incl. the meet bug Q1, fixed) | `OF.schedulers.orderedMove` |
| `schedulers/schedule5.js` | CDC'12 Schedule 5 | `OF.schedulers.schedule5` |
| `schedulers/algorithm2.js` | CDC'13 Algorithm 2 | `OF.schedulers.algorithm2` |
| `schedulers/distributed.js` | `distributedSchedule` (original incl. the double grant Q2, fixed) | `OF.schedulers.distributedSchedule` |
| `api.js` | `optimal_formation.solve` / `schedule` | `OF.solve`, `OF.schedulePaths`, ... |

Java `int` semantics are used where Java uses them (hash spreading `h ^ (h >>> 16)`, table
indices, `nextInt` overflow checks); the 48-bit LCG of `java.util.Random` is computed exactly on two
24-bit halves.

## API

```js
const r = OF.solve(instance, { method, compat, order, tiebreak, maxSteps, idleLimit, tieBreak });
```

- `method`: `ordered_move` (default) | `schedule5` | `algorithm2` | `distributed`;
  `compat`: `fixed` (default) | `original`; `order`: `java` (default) | `sorted`;
  `tiebreak`: matcher `hungarian` (default) | `lexmin`; `maxSteps` (default 10000, `0` = plan only)
  and `idleLimit` (default 50) for `ordered_move`/`distributed`; `tieBreak` (`low`|`high`) for
  `algorithm2`.
- `instance`, one of
  - `{map: id, stage: index | method name, seed}` (built-in map; `seed` = random hole band, default
    1), optionally with `starts`/`goals` instead of the stage data;
  - `{rows, cols, holes, starts, goals}` with `starts`/`goals` as `[x, y]` (or vertex ids) and
    `holes` absent (full grid), a list of `[x, y]` cells, `{kind: "random_band", seed}`,
    `{kind: "random_percent", fraction, seed}` or `{kind: "generic"}`;
  - `{rows, cols, random: {n, holes: fraction, seed}}` (the GUI's seeded random instance; CDC'13
    start/goal rules for `distributed`, CDC'12 rules otherwise);
  - `{rows, cols, holes, paths: [[[x, y], ...], ...], lemma6}` (schedule given paths, optionally
    ordered by Lemma 6 first; `OF.schedulePaths`).
- Result: `{n, starts, goals, rejected, holes ([x, y] cells), paths (the scheduler's input, vertex
  ids, robot order), positions (positions[t][i] = vertex id), makespan, totalDistance,
  optimalTotalDistance, ell, bound (n + ell - 1), meets ([t, i, j, id]), headOns ([t, i, j]),
  collisionFree, nonUnit ([t, i, from, to]: steps along a non-edge, possible only on injected
  paths in `compat="original"`), terminated, moves (the original's step counter), events, log, error, graph,
  pathSet, schedule, mapId, stage}`. Vertex ids are `y * cols + x + 1`
  (`OF.idToXY(id, cols)`, `OF.xyToId(x, y, cols)`).
- Instance-dependent failures are returned, not thrown: `error = {name, message, original}` with
  `name` the Java exception (`compat="original"`, e.g. `java.lang.ArrayIndexOutOfBoundsException`,
  `<infinite loop>`) or `ValueError` (`compat="fixed"`), and `positions` = the partial schedule
  when the failure happened while scheduling (else `null`). API misuse (unknown map or method)
  throws.
- Helpers: `OF.listMaps()`, `OF.getMap(id)`, `OF.getStage(map, key)`, `OF.buildGraph(rows, cols,
  holes, compat, order)`, `OF.METHODS`.

## Parity guarantee and how it is checked

`tools/make_parity.py` runs the Python package on a matrix of instances (every stage of every
built-in map, the random-band maps with seeds 1-3, seeded random grids of many sizes / agent counts
/ hole fractions, tiny and degenerate inputs, the bug reproductions of the goldens) x the four
methods x (`original`/`java`, `fixed`/`java`, `fixed`/`sorted`) and writes every output to
`tests/fixtures/parity/*.json`, together with `JavaHashSet`/`JavaHashMap` operation sequences,
`JavaRandom` streams and grid adjacency orders (`java.json`). `npm test` (= `node --test tests/js/`)
replays all of them with the engine and requires identical paths, positions, metrics, collisions,
termination, error names/messages and an identical digest of the events and log lines.
`tests/test_parity_fixtures.py` checks that the fixtures (and `docs/js/maps-data.js`) are current.

Regenerate after changing the Python package or the maps:

```sh
python tools/build_demo_data.py      # docs/js/maps-data.js
python tools/make_parity.py          # tests/fixtures/parity/*.json (a few minutes)
npm test                             # or: node --test tests/js/
```
