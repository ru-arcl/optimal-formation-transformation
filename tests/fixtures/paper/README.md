# Paper fixtures

Worked examples transcribed from the two papers and verified independently (networkx / scipy /
an ILP, without the original code) before the port was written. `YuLav12CDC` = J. Yu and
S. M. LaValle, *Distance Optimal Formation Control on Graphs with a Tight Convergence Time
Guarantee*, CDC 2012; `YuLav13CDC` = *Shortest Path Set Induced Vertex Ordering and its
Application to Distributed Distance Optimal Formation Path Planning and Control on Graphs*,
CDC 2013. Every file has a `source` field: paper, page (proceedings page in parentheses) and
figure/table. Coordinates are `(x, y)` with `x` = column, `y` = row, origin top-left; named
vertices are graph labels, not coordinates.

| file | source | content |
|---|---|---|
| `fig1_graph.json` | CDC'12 Fig. 1 = CDC'13 Fig. 1 | the 6x7 grid minus 5 vertices (37 vertices, 54 edges), starts, goals, the coloured path set Q |
| `table1_schedule.json` | CDC'12 Table I = CDC'13 Table I | the 8-step schedule of the six agents |
| `cdc12_fig2_lemma2.json` | CDC'12 Fig. 2 / Lemma 2 | minimal "opposite paths" instance |
| `cdc12_fig5_two_stars.json` | CDC'12 Fig. 5 | six two-star instances on which `n + l - 1` steps are necessary |
| `cdc12_fig6_counterexample.json` | CDC'12 Fig. 6 / Prop. 9 | 14-cycle: distance-optimal paths (total 6, 3 steps) vs time-optimal (total 8, 2 steps) |
| `cdc12_reported_tables.json` | CDC'12 Tables II and III | reported running times and average convergence steps (claims, not exact targets) |
| `cdc13_fig3_switch.json` | CDC'13 Fig. 3 | the goal switch on a 6-vertex path, with the after-switch schedule |
| `cdc13_footnote2_square.json` | CDC'13 footnote 2 | two agents on the diagonals of a square (C4 and the side-2 ring C8) |
| `cdc13_weighted_bounds.json` | CDC'13 Lemma 14, Cor. 15, Thm. 16 | weighted two-star instances with the claimed bounds |

Used by `tests/test_paper.py` (all of them), `tests/test_algorithm2.py`, `tests/test_ordering.py`
and `tests/test_weighted.py`. Paper errata found with them are listed in the docstrings of those
tests (P2, P4, P5, P6, P7, P10).
