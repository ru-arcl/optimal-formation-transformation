# Golden fixtures: recorded runs of the original Java code

Every `<name>.json` here is the record of one scenario of `original/java/harness/scenarios.json`,
run against the unmodified original sources under the reference configuration
(docs/DESIGN.md section 6: JDK 17, `-XX:hashCode=2`, reconstructed stubs, `hungarian` matcher,
`Math.random()` reseeded per scenario). Regenerate or verify with
`original/java/record_goldens.sh [--check]`; never edit by hand. `INDEX.json` has one summary
line per file (`leg_columns` names the columns).

A record's `request` can be replayed live: `tests/java_bridge.py:run_live(record["request"])`
returns the same record (including `meta` when run on the same JVM with the same flags).

## Conventions

- **Vertex ids** everywhere. Grid: `id = y*cols + x + 1`, x = column, y = row, origin top-left
  (`Graph.getId`, Graph.java:239-241). Custom graph: `id = 1 + index` in `graph.vertices`.
- **Robot index**: central `ordered_move` = position in the Lemma-6 output (the priority order of
  `orderedMove`); distributed = `addStartAndEnd` call order (agent index; goal switches move path
  objects between indices, the index stays with the agent); legacy = `startLocationSet` order.
- `steps[t][i]` = vertex of robot i after t time steps (`steps[0]` = start). Distributed: the
  GUI's first tick only plans and is not a step.
- Checksums: `sha256` of the compact JSON text (Python `json.dumps(v, separators=(",", ":"))`).

## Record layout

```
format            "optimal-formation-golden/1"
meta              name, variant, scheduler, tiebreak, seed, java_version, java_vendor,
                  java_vm_version, jvm_flags, identity_hash_constant, reference_jvm, harness_version
request           the request (see original/java/README.md)
graph             kind "grid": rows, cols, removed [[x,y]] (sorted by id); for random holes also
                    removed_order, hole_attempts, removed_order_verified (generator replay)
                  kind "custom": vertices, edges, id_rule
                  num_vertices; adjacency [[id, [neighbours in Java HashSet order]]] (<= 100 vertices)
legs[]            one per scenario leg (map cycles have several, all on one graph)
  name            "main" or the do* method
  instance        pairs [[start id, goal id]] accepted by addStartAndEnd, in call order;
                  rejected_attempts; rejected [[sx,sy,gx,gy]] (raw, may be out of range)
  log_setup       sysInfo lines during setup
  plan            Algorithm 1 (null for injected paths / legacy):
                    S, T        source/target arrays in the order fed to the matcher
                    dist_sha256, pss_sha256   all-pairs BFS lengths / paths (dist itself if n <= 12)
                    matching    m[i] = index into T matched to S[i]
                    matched_paths (or matched_paths_sha256), total_length, ell_matched
  lemma6          central only (getUpdatedShortestPathSet, CDC'12 Lemma 6):
                    S, T        arrays passed to it; input_is_matched (else input_paths)
                    iterations  [{sag: standalone goals in HashSet order, branch: "zero"|"bfs",
                                  path: extracted q_i start..goal}] (or iterations_sha256 over
                                  [[sag, branch, path], ...])
                    ordered_paths (or ordered_paths_sha256), total_length, trace_checked
  schedule_paths  the paths the scheduler started from, when they are not plan.matched_paths
                  (distributed) or lemma6.ordered_paths (central), i.e. injected Q
  legacy_plan     legacy only: S, T (set order), paths (planPaths output)
  steps           [[vertex per robot] per t]
  events          distributed: per step {t, swaps [[i, p]] (goal switch, 0-based agents),
                    requests [[occupant p, requester i]] (forwardRequestMap order),
                    movers (forwardMovableSet order = backward-phase order), log}
                  legacy: steps with goal changes {t, goal_changes [[robot, old, new]], log}
  log             sysInfo lines during execution (e.g. "Total number of steps: 8")
  checks          meets [[t, i, j, v]], head_on [[t, i, j]], non_unit [[t, i, from, to]]
  metrics         n, terminated (done | step_cap | no_progress | exception | plan_only),
                  steps_executed, makespan (last step with motion), fcs_moves (the code's own
                  counter), total_unit_moves, total_length (of the scheduled paths), ell
                  (max BFS distance over S x T), n_plus_ell_minus_1, ell_matched, within_bound,
                  distance_optimal_execution, meets, head_on, non_unit
  exception       null or {class, message, phase (setup|plan|lemma6|step), step, at [frames]}
exception         the first exception of any leg (null if none); when the original throws, the
                  record stops there - that is part of the golden
```

Exception `message` texts depend on the JDK (JDK 14+ "helpful NullPointerException" messages);
compare class, phase, step and `at`.

## Scenario families

| prefix | what |
|---|---|
| `paper_cdc12_fig1__*` | Fig. 1 / Table I, both variants x {hungarian, lexmin} |
| `paper_cdc13_fig3__*` | CDC'13 Fig. 3: Q as drawn (central through Lemma 6, central as-is = never finishes, distributed), and the full pipeline |
| `paper_cdc12_fig5_*`, `paper_cdc12_fig6__*`, `paper_cdc13_footnote2_*` | tightness of n+l-1, Prop. 9, footnote 2 |
| `bug_*` | central `orderedMove` meet (4x4), distributed double grant (2x5), `agentSet` tie-breaks (17 beats 3, 1 beats 17), seeded distributed collision |
| `map_*` | UIUC / UIUC2 letter cycles; city-name pairs (both legs on one graph) with band-hole seeds 1-3 |
| `random_central_*`, `random_distributed_*` | the GUI "Launch simulation" setups (`createGridSystem2`, `createGridSystem`) on 21x21, grid or 20% holes, seeds 1-5 |
| `legacy_*` | the pre-paper `planPaths` + `move()` prototype, incl. a deadlock and a NullPointerException |
| `table2_*` | CDC'12 Table II sizes (20x20, 40x40, 20% holes), planning only, checksums |
| `edge_*` | degenerate inputs on which the port once diverged: a path repeating a vertex, empty generic graphs (`Graph.paint` throws in `render`), planning- and Lemma-6-phase exceptions (single-column grids, disconnected graphs, a non-shortest Q), a setup exception (100% random holes); compared in `tests/test_differential.py::test_edge_case_goldens` |
