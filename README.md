# Distance Optimal Multi-Agent Formation Transformation

Collision-free, distance-optimal paths for many indistinguishable robots on a graph, with
schedulers that finish within `n + ℓ − 1` steps (Schedule 5, Algorithm 2): our CDC 2012 and
CDC 2013 work, refreshed and tested.

<p align="center">
  <a href="https://ru-arcl.github.io/optimal-formation-transformation/"><img src="docs/media/demo.gif" width="718" alt="155 robots move from the word CAMBRIDGE to CHAMPAIGN and back on a grid with holes, collision-free, at minimum total distance"></a>
</p>
<p align="center"><a href="https://ru-arcl.github.io/optimal-formation-transformation/"><b>Try it in your browser</b></a>: every demo map, all four schedulers, and a switch between our original code and the fixed one.</p>

## The idea

`n` indistinguishable robots sit on vertices of a connected graph and must reach a set of goal
vertices (a formation). In each step a robot moves to a neighbouring vertex or waits; two robots
may never share a vertex or swap along an edge. In our CDC 2012 paper we showed that, since any
robot may take any goal, a minimum-cost assignment of starts to goals (Algorithm 1: BFS distances
plus a Hungarian matching) yields a path set `Q` of minimum total distance. Oriented from start to
goal, the edges of `Q` form a DAG (no edge is used in both directions, no cycle), and Lemma 6
re-splices the paths inside this DAG, without changing the total distance, so that they can be
released one robot per step (Schedule 5). That schedule finishes within `n + ℓ − 1` steps, where
`ℓ` is the largest start-goal distance, and the bound is tight; distance and time optimality
cannot both be had in general.

In our CDC 2013 paper we showed that `Q` induces an ordering of the vertices: a value `d_c` that
grows by exactly one along every path of `Q`. Scheduling by this ordering (Algorithm 2: the robot
whose next vertex has the largest `d_c` goes first; two robots swap goals when one's goal lies on
the other's path ahead) keeps the `n + ℓ − 1` guarantee, gives a distributed scheduler
(Schedule 12), and extends to integer edge lengths and capacities (Sec. VI).

<p align="center"><img src="docs/media/concepts.png" width="825" alt="The paper example: instance, path set as a DAG, vertex ordering, schedule, and bug Q1"></p>

Every element above is computed by this package (`docs/media/make_concepts.py`): (a)-(d) on the
paper example, (e) on the minimal 4×4 instance of bug Q1. **(a)** 6 robots on a 6×7 grid with 5
holes. **(b)** The distance-optimal path set `Q` (total distance 44) as a DAG; arc width counts
the paths using it. **(c)** The CDC'13 ordering `d_c`. **(d)** The `ordered_move` schedule:
makespan 8, against the bound `n + ℓ − 1 = 16`. **(e)** Bug Q1 of our original scheduler (two
robots on one vertex) and the fixed hand-off.

## What's here

| path | contents |
|---|---|
| `optimal_formation/` | Python package (no dependencies): planning, the four schedulers, `d_c`, validators, built-in maps, CLI, matplotlib viewer |
| `docs/` | the browser demo (`index.html`, a JavaScript engine with exact Python parity), [`DESIGN.md`](docs/DESIGN.md), media and their build scripts |
| `original/java/` | our 2011-13 Java code (verbatim), build helpers, and the golden recorder ([README](original/java/README.md)) |
| `tests/` | pytest suite (paper figures and tables, goldens from the Java code, live Java differential tests) and the JS parity tests |
| `docs/notes/` | [bugs in our original code](docs/notes/original-code-issues.md) (Q1-Q33), [paper errata](docs/notes/paper-errata.md) (P1-P12), [reconstruction](docs/notes/reconstruction.md), [maps](docs/notes/maps-provenance.md) |

## Quick start

Python >= 3.9.

```sh
git clone https://github.com/ru-arcl/optimal-formation-transformation
cd optimal-formation-transformation
pip install .                      # or ".[viewer]" (matplotlib), ".[test]" (pytest, scipy, networkx)
```

```python
import optimal_formation as of

res = of.solve("paper-example")    # CDC'12 Fig. 1; method="ordered_move", compat="fixed"
print(res.n, res.total_distance, res.optimal_total_distance, res.makespan, res.bound)

g = of.create_2d_grid_graph(4, 4)  # vertex id = 4*y + x + 1
Q = of.plan(g, [1, 2], [16, 15])   # Algorithm 1 + Lemma 6
d = of.distance_values(Q.paths)    # the CDC'13 vertex ordering d_c
print(Q.paths, [d[v] for v in Q.paths[1]])
s = of.schedule(Q, "algorithm2")   # or "ordered_move", "schedule5", "distributed"
print(s.makespan, s.positions)     # positions[t][i]: vertex of robot i at step t
```

```text
6 44 44 8 16
[[2, 3, 7, 11, 15], [1, 2, 3, 4, 8, 12, 16]] [0, 1, 2, 3, 4, 5, 6]
6 [[2, 1], [3, 2], [7, 3], [11, 4], [15, 8], [15, 12], [15, 16]]
```

Command line (`python -m optimal_formation` or `optimal-formation`):

```sh
optimal-formation maps                        # built-in maps and their stages
optimal-formation run --map paper-example
optimal-formation run --random 21x21 --agents 75 --holes 20 --seed 3 --method distributed --json
optimal-formation viewer --map uiuc           # needs ".[viewer]"; the goal formation follows the mouse
optimal-formation viewer --map uiuc --headless --save uiuc.png   # no display needed
```

`run --map paper-example` prints:

```text
map paper-example, stage createExampleGridSystem (6x7 grid, 5 holes)
method ordered_move, compat fixed, order java
n                      6
total distance         44 (optimal 44)
makespan               8
n + l - 1              16 (l = 11)
collisions             0 (meets 0, head-ons 0)
terminated             done
```

The browser demo needs no server: open `docs/index.html` directly.

Tests (from the repository root, after `pip install ".[test,viewer]"`):

```sh
python -m pytest -q                       # 800 passed, 23 skipped (9 java and 9 slow tests are opt-in; 5 cases do not apply)
JAVA_HOME=/path/to/jdk-17 python -m pytest -q -m java   # live differential tests against our Java code
npm test                                  # JS engine parity (Node.js 22)
```

## Citation

```bibtex
@inproceedings{YuLaValle2012CDC,
  author    = {Jingjin Yu and Steven M. LaValle},
  title     = {Distance Optimal Formation Control on Graphs with a Tight Convergence Time Guarantee},
  booktitle = {Proceedings of the 51st IEEE Conference on Decision and Control (CDC)},
  address   = {Maui, Hawaii, USA},
  pages     = {4023--4028},
  year      = {2012},
  doi       = {10.1109/CDC.2012.6426233}
}

@inproceedings{YuLaValle2013CDC,
  author    = {Jingjin Yu and Steven M. LaValle},
  title     = {Shortest Path Set Induced Vertex Ordering and its Application to Distributed
               Distance Optimal Formation Path Planning and Control on Graphs},
  booktitle = {Proceedings of the 52nd IEEE Conference on Decision and Control (CDC)},
  address   = {Florence, Italy},
  pages     = {2775--2780},
  year      = {2013},
  doi       = {10.1109/CDC.2013.6760303}
}
```

## License

BSD 3-Clause, Copyright (c) 2012-2026, Algorithmic Robotics and Control Lab (ARC Lab), Rutgers
University. See [`LICENSE`](LICENSE).
