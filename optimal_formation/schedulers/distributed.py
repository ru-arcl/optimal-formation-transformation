"""CDC'13 Schedule 12 as implemented in the original code (``distributedSchedule``).

Port of ``original/java/src/projects/formation/distributed/schedule/system/FormationControlSystem.java``
(below "DS/FCS"), the code behind the CDC'13 "Distributed Scheduling" demo applet:

* :func:`create_grid_system` -- the GUI set-up ``createGridSystem`` (DS/FCS:67-87): grid with
  optional 20% random holes, ``n`` random start/goal pairs with disjoint start and goal sets
  (DS/FCS:118-152), and Algorithm 1 without the Lemma-6 update (:func:`shortest_path_set`,
  ``getShortestPathSet``, DS/FCS:336-353).
* :class:`DistributedSchedule` -- the run-time state and one GUI tick ``runSimulation``
  (DS/FCS:46-65): tick 1 only rebuilds the goal display map (no motion, ``moves`` unchanged);
  every later tick is ``moves++`` and one time step of ``distributedSchedule`` (DS/FCS:186-302):

  - *forward phase* (``doFowardCommunication`` / ``doSingleForwardCheck`` /
    ``doForwardOneStepCheck`` / ``doForwardTwoStepCheck``, DS/FCS:206-213, 233-302): every agent
    not at its goal, in index order, checks its next vertex. Occupied -> it registers a request
    with the occupant (``forwardRequestMap.put(occupant, requester)``: a later requester
    *overwrites* an earlier one, issue Q17), and if the occupant is parked at its goal the two
    swap goals (the *lazy* switch of Schedule 12, issue Q3: the requester's goal becomes the
    occupant's vertex, the occupant takes over the requester's remaining route); then the
    occupant is checked (recursively). Free -> among all agents whose next vertex is that
    vertex the first in ``HashSet<Integer>`` iteration order is granted it (issue Q6:
    e.g. 17 beats 3, 1 beats 17 on JDK 8+).
  - *backward phase* (``doBackwardCommunication``, DS/FCS:215-231): every granted agent moves,
    and the chain of requesters behind it follows.

``compat="original"`` reproduces the code exactly under the reference configuration
(docs/DESIGN.md sec. 6), including

* the **double grant** (issue Q2): the free-vertex grant is not
  memoized per vertex, so a goal switch later in the same forward phase can create a new
  contender for an already granted vertex and a second agent is granted it -> two agents
  enter one vertex (vertex collision);
* the ``HashSet<Integer>`` orders: ``agentSet.toArray()[0]`` (a fresh set per call) and the
  iteration order of ``forwardMovableSet`` and ``forwardRequestMap``, which are fields that are
  ``clear()``-ed (not re-created) every step, so their table capacity persists across steps
  (issue Q18). This only changes the order of the log lines and of the recorded
  ``movers``/``requests``, never positions;
* the ``sysInfo`` log lines (DS/FCS:50, 61, 217, 223, 263), collected in :attr:`log` (the
  original appends to a Swing text area that is ``null`` headless, issue Q15).

``compat="fixed"`` (default) remembers, per time step, which agent was granted each free vertex
and never grants it again (issue Q2). This is the only change: whenever the
original grants a second agent it causes a collision, so on every run where the original is
collision-free the fixed mode returns exactly the same steps, events and log lines (tested).
Without double grants the schedule is collision-free (issue Q2): positions do
not change during the forward phase, a requester only follows an occupant that leaves, and
request chains are acyclic.

``order="sorted"`` replaces the Java orders by ascending agent index (``agentSet`` winner = the
lowest index; movers and requests iterated in ascending order).

Agents are indexed by their ``addStartAndEnd`` call order; after a goal switch the agent keeps
its index and the paths move between indices (DS/FCS:264-268).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .._java import JavaHashMap, JavaHashSet, JavaRandom, OriginalCodeError
from ..bfs import compute_all_pairs_shortest_paths
from ..graph import Graph, StartGoalSets, _check_modes, random_grid_instance
from ..matching import min_cost_matching
from ..planning import _directed_cycle
from .common import Schedule, original_render

__all__ = [
    "JavaIndexOutOfBoundsException",
    "DistributedEvent",
    "DistributedResult",
    "DistributedSchedule",
    "DistributedSetup",
    "distributed_schedule",
    "shortest_path_set",
    "create_grid_system",
    "DEFAULT_MAX_STEPS",
    "NO_PROGRESS_LIMIT",
]

#: Step cap and idle limit of the golden recorder (original/java/harness/src/harness/Recorder.java:42-44).
DEFAULT_MAX_STEPS = 10000
NO_PROGRESS_LIMIT = 50

Path = List[int]


class JavaIndexOutOfBoundsException(OriginalCodeError):
    """``java.lang.IndexOutOfBoundsException`` (``ArrayList.get/remove`` on a too short path).

    The original can only get there after a collision has already corrupted its state."""

    java_name = "java.lang.IndexOutOfBoundsException"


# ---------------------------------------------------------------------------
# Results
# ---------------------------------------------------------------------------


@dataclass
class DistributedEvent:
    """What happened in one time step (golden ``events[]`` entry, see :meth:`to_json`).

    ``swaps``: goal switches ``(requester i, parked occupant p)`` in the order they happened;
    ``requests``: ``forwardRequestMap`` entries ``(occupant, requester)`` in map iteration
    order; ``movers``: ``forwardMovableSet`` in iteration order (= backward-phase order);
    ``log``: the ``sysInfo`` lines of the step.
    """

    t: int
    swaps: List[Tuple[int, int]] = field(default_factory=list)
    requests: List[Tuple[int, int]] = field(default_factory=list)
    movers: List[int] = field(default_factory=list)
    log: List[str] = field(default_factory=list)

    def to_json(self) -> dict:
        return {
            "t": self.t,
            "swaps": [list(s) for s in self.swaps],
            "requests": [list(r) for r in self.requests],
            "movers": list(self.movers),
            "log": list(self.log),
        }


@dataclass(repr=False)
class DistributedResult(Schedule):
    """A complete run (the golden recorder's loop, ``DistributedRun.execute``), as a
    :class:`~optimal_formation.schedulers.common.Schedule`.

    ``positions[t][i]`` (alias :attr:`steps`) = vertex of agent ``i`` after ``t`` time steps
    (``positions[0]`` = start; ``-1`` for an emptied path, which only a corrupted original state
    produces); ``paths`` = the paths the run started from; ``events`` = one dict per time step
    (:meth:`DistributedEvent.to_json`, the golden format); ``log`` = the run-level ``sysInfo``
    lines (tick 1 and the final "Total number of steps"); ``fcs_moves`` (alias :attr:`moves`) =
    the code's own counter; ``final_paths`` = the remaining paths at the end (the goal of agent
    ``i`` is ``final_paths[i][-1]``).
    """

    final_paths: List[Path] = field(default_factory=list)

    @property
    def steps(self) -> List[List[int]]:
        return self.positions

    @property
    def moves(self) -> int:
        return self.fcs_moves if self.fcs_moves is not None else 0

    @property
    def total_moves(self) -> int:
        """Number of unit moves performed by all agents."""
        return self.total_distance

    @property
    def swaps(self) -> List[Tuple[int, int, int]]:
        """All goal switches as ``(t, i, p)``."""
        return [(e["t"], i, p) for e in self.events for i, p in e["swaps"]]


# ---------------------------------------------------------------------------
# The scheduler
# ---------------------------------------------------------------------------


class DistributedSchedule:
    """Run-time state of the DS ``FormationControlSystem`` (DS/FCS:22-36, 203-205).

    ``paths[i][0]`` is agent ``i``'s current vertex and ``paths[i][-1]`` its goal; a path of
    length 1 means "at goal". :meth:`run_simulation` is one GUI tick, :meth:`step` one call of
    ``distributedSchedule``, :meth:`run` the whole run.
    """

    def __init__(self, paths: Sequence[Sequence[int]], compat: str = "fixed", order: str = "java") -> None:
        _check_modes(compat, order)
        self.compat = compat
        self.order = order
        self.paths: List[Path] = [list(p) for p in paths]
        if any(not p for p in self.paths):
            raise ValueError("every path needs at least one vertex")
        if compat == "fixed":
            _validate_paths(self.paths)
        self.n = len(self.paths)
        self.moves = 0  # DS/FCS:25
        self.just_done = False  # DS/FCS:26
        self.initial_path_planned = False  # DS/FCS:27
        #: goalVertexMap (DS/FCS:36), display only: agent -> current goal
        self.goal_map: Dict[int, int] = {i: p[-1] for i, p in enumerate(self.paths)}
        #: sysInfo lines not yet collected by :meth:`drain_log`
        self.log: List[str] = []
        # forward-phase fields (DS/FCS:203-205): cleared, never re-created
        if order == "java":
            self._requests: object = JavaHashMap("int")
            self._movable: object = JavaHashSet()
        else:
            self._requests = {}
            self._movable = set()
        self._checked: set = set()
        self._granted: Dict[int, int] = {}  # compat="fixed": free vertex -> granted agent
        self._swaps: List[Tuple[int, int]] = []
        self._occupied: set = set()
        self._occupant: Dict[int, int] = {}

    # -------------------------------------------------------------- helpers
    def positions(self) -> List[int]:
        """Current vertex of every agent (``-1`` for an emptied path)."""
        return [p[0] if p else -1 for p in self.paths]

    def is_all_done(self) -> bool:
        """``isAllDone`` (DS/FCS:304-311): every path has length <= 1."""
        return all(len(p) <= 1 for p in self.paths)

    def drain_log(self) -> List[str]:
        out, self.log = self.log, []
        return out

    def _append(self, text: str) -> None:
        """``GlobalConstants.sysInfo.append(text)``, split into lines (empty lines dropped,
        as the golden recorder's ``LogArea`` does)."""
        self.log.extend(line for line in text.split("\n") if line)

    def requests(self) -> List[Tuple[int, int]]:
        """``forwardRequestMap`` entries ``(occupant, requester)`` in iteration order."""
        if self.order == "java":
            return list(self._requests.items())  # type: ignore[attr-defined]
        return sorted(self._requests.items())  # type: ignore[attr-defined]

    def movers(self) -> List[int]:
        """``forwardMovableSet`` in iteration order."""
        if self.order == "java":
            return self._movable.to_list()  # type: ignore[attr-defined]
        return sorted(self._movable)  # type: ignore[arg-type]

    # ----------------------------------------------------------- GUI tick
    def run_simulation(self) -> bool:
        """``runSimulation`` (DS/FCS:46-65); returns whether a time step was executed.

        Tick 1 only calls ``updateStartAndGoals`` (display bookkeeping) and logs; later ticks
        increment ``moves`` and run :meth:`step`. Once everything is done the total is logged
        once (``justDone``).
        """
        if not self.is_all_done():
            if not self.initial_path_planned:
                self.goal_map = {i: p[-1] for i, p in enumerate(self.paths)}  # updateStartAndGoals
                self._append("Updating targets for agents to achieve distance optimality.\n")
                self.initial_path_planned = True
                return False
            self.moves += 1
            self.step()
            return True
        if not self.just_done:
            self.just_done = True
            self._append("Total number of steps: " + str(self.moves) + "\n\n")
        return False

    # ----------------------------------------------------------- one step
    def step(self) -> None:
        """``distributedSchedule`` (DS/FCS:186-201): forward then backward communication."""
        try:
            self._occupied = {p[0] for p in self.paths}  # occupiedVertices (DS/FCS:191-194)
            # Positions do not change during the forward phase (a switch keeps both agents'
            # current vertices), so the "smallest p with paths[p][0] == next" scan
            # (DS/FCS:254-255) can be precomputed.
            self._occupant = {}
            for p, path in enumerate(self.paths):
                self._occupant.setdefault(path[0], p)
            self._swaps = []
            self._forward()
            self._backward()
        except IndexError as e:  # only reachable from an already corrupted (collided) state
            raise JavaIndexOutOfBoundsException("distributedSchedule: %s" % e) from None

    def last_swaps(self) -> List[Tuple[int, int]]:
        return list(self._swaps)

    def _forward(self) -> None:
        """``doFowardCommunication`` (DS/FCS:206-213)."""
        self._requests.clear()  # type: ignore[attr-defined]
        self._movable.clear()  # type: ignore[attr-defined]
        self._checked.clear()
        self._granted.clear()
        for i in range(self.n):
            self._single_forward_check(i)

    def _single_forward_check(self, i: int) -> None:
        """``doSingleForwardCheck`` (DS/FCS:233-246) with ``doForwardOneStepCheck``
        (DS/FCS:248-284) inlined. The original recursion ``doSingleForwardCheck(p)`` is the
        last action of the one-step check, so it is written as a loop here."""
        paths = self.paths
        while True:
            if len(paths[i]) <= 1 or i in self._checked:
                return
            self._checked.add(i)
            nxt = paths[i][1]
            if nxt not in self._occupied:
                self._two_step_check(i)
                return
            p = self._occupant.get(nxt)
            if p is None:  # cannot happen: occupied == current positions
                return
            self._requests[p] = i  # forwardRequestMap.put(p, i): last writer wins (Q17)
            if len(paths[p]) == 1:  # occupant at its goal: switch goals (DS/FCS:261-273)
                self._append("Goals for agents " + str(i + 1) + " and " + str(p + 1) + " will be switched.\n")
                self._swaps.append((i, p))
                paths[i], paths[p] = paths[p], paths[i]
                paths[i].insert(0, paths[p][0])
                paths[p].pop(0)
                self.goal_map[i] = paths[i][-1]
                self.goal_map[p] = paths[p][-1]
            i = p  # doSingleForwardCheck(p)

    def _two_step_check(self, i: int) -> None:
        """``doForwardTwoStepCheck`` (DS/FCS:286-302): grant the free next vertex to the first
        contender in ``HashSet<Integer>`` order. ``compat="fixed"``: at most once per vertex
        and step (the original's missing memo is the double-grant bug, issue Q2)."""
        nxt = self.paths[i][1]
        if self.compat == "fixed" and nxt in self._granted:
            return
        contenders = [p for p, path in enumerate(self.paths) if len(path) > 1 and path[1] == nxt]
        if self.order == "java":
            winner = _first_in_java_int_set(contenders)
        else:
            winner = contenders[0]
        if self.compat == "fixed":
            self._granted[nxt] = winner
        self._movable.add(winner)  # type: ignore[attr-defined]

    def _backward(self) -> None:
        """``doBackwardCommunication`` (DS/FCS:215-231)."""
        paths = self.paths
        for i in self.movers():
            self._append("Agent " + str(i + 1) + " will move.\n")
            paths[i].pop(0)
            cur = i
            while True:
                nxt = self._requests.get(cur)  # type: ignore[attr-defined]
                if nxt is None:
                    break
                cur = nxt
                if len(paths[cur]) > 1:
                    self._append("Agent " + str(cur + 1) + " will move.\n")
                    paths[cur].pop(0)
                else:
                    break

    # ----------------------------------------------------------- full run
    def run(self, max_steps: Optional[int] = DEFAULT_MAX_STEPS, idle_limit: int = NO_PROGRESS_LIMIT,
            graph: Optional[Graph] = None) -> DistributedResult:
        """Drive :meth:`run_simulation` like the GUI loop / golden recorder
        (``DistributedRun.execute``): one planning tick, then one tick per time step until
        done, ``max_steps`` steps (``None`` = no cap, ``0`` = plan only), or ``idle_limit``
        consecutive steps in which no agent changed its vertex.

        ``compat="fixed"`` raises ``ValueError`` (the partial result attached as ``.schedule``)
        at the first step in which no agent moves: that cannot happen on a distance-optimal path
        set, so it proves invalid input (``idle_limit`` applies to ``"original"`` only).

        ``compat="original"`` also reproduces the ``render`` call at the end of every tick
        (DS/FCS:64), which throws ``ArrayIndexOutOfBoundsException`` on an empty generic
        graph (:func:`~optimal_formation.schedulers.common.original_render`); the partial
        result is attached to the exception as ``.schedule``."""
        steps = [self.positions()]
        events: List[dict] = []
        start_paths = [list(p) for p in self.paths]
        run_log: List[str] = []
        t = 0
        idle = 0
        terminated = "done"

        def result() -> DistributedResult:
            return DistributedResult(positions=steps, paths=start_paths, scheduler="distributed",
                                     compat=self.compat, terminated=terminated, fcs_moves=self.moves,
                                     events=events, log=run_log, final_paths=[list(p) for p in self.paths],
                                     graph=graph)

        def tick() -> None:
            self.run_simulation()
            if self.compat == "original":
                try:
                    original_render(graph, "distributed")
                except OriginalCodeError as e:
                    run_log.extend(self.drain_log())
                    res = result()
                    res.terminated = "exception"
                    e.schedule = res  # type: ignore[attr-defined]
                    raise

        if max_steps != 0:
            tick()
            run_log.extend(self.drain_log())
        while True:
            if max_steps == 0:
                terminated = "plan_only"
                break
            if self.just_done:
                terminated = "done"
                break
            if max_steps is not None and t >= max_steps:
                terminated = "step_cap"
                break
            tick()
            if self.just_done:
                run_log.extend(self.drain_log())
                terminated = "done"
                break
            t += 1
            pos = self.positions()
            idle = idle + 1 if pos == steps[-1] else 0
            steps.append(pos)
            events.append(DistributedEvent(t, self.last_swaps(), self.requests(), self.movers(),
                                           self.drain_log()).to_json())
            if self.compat == "fixed" and idle:
                # On valid input (see _validate_paths) some agent moves in every step: a request
                # chain follows the acyclic path union and ends at a free vertex, which is granted.
                terminated = "no_progress"
                run_log.extend(self.drain_log())
                err = ValueError("distributed: no agent can move at t=%d although not all are at their "
                                 "goals; the paths are not a distance-optimal path set" % t)
                err.schedule = result()  # type: ignore[attr-defined]
                raise err
            if idle >= idle_limit:
                terminated = "no_progress"
                break
        run_log.extend(self.drain_log())
        return result()


def _validate_paths(paths: Sequence[Sequence[int]]) -> None:
    """``compat="fixed"`` input check of :class:`DistributedSchedule`: distinct starts, distinct
    goals, simple paths and an acyclic union of the path edges (both hold for every
    distance-optimal path set: a cycle could be cancelled to shorten the total). Together with
    the no-progress check of :meth:`DistributedSchedule.run` this turns invalid input into a
    ``ValueError`` instead of a silent ``no_progress`` run."""
    _validate_distinct([p[0] for p in paths], [p[-1] for p in paths])
    for k, p in enumerate(paths):
        if any(a == b for a, b in zip(p, p[1:])):
            # the forward check would make the agent request its own vertex forever
            raise ValueError("path %d repeats a vertex consecutively (a wait); Schedule 12 needs "
                             "simple paths" % k)
        if len(set(p)) != len(p):
            raise ValueError("path %d is not simple (it visits a vertex twice); Schedule 12 needs simple paths" % k)
    cycle = _directed_cycle(paths)
    if cycle is not None:
        raise ValueError("the paths' edges contain the directed cycle %s; Schedule 12 needs a "
                         "distance-optimal path set" % " -> ".join(str(v) for v in cycle))


def _validate_distinct(starts: Sequence[int], goals: Sequence[int]) -> None:
    """``compat="fixed"``: starts pairwise distinct and goals pairwise distinct (the CDC'13
    problem statement; the original's ``addStartAndEnd`` rejects duplicates silently, DS/FCS:125-152,
    so its later stages never see them)."""
    for name, vs in (("start", starts), ("goal", goals)):
        seen = set()
        for v in vs:
            if v in seen:
                raise ValueError("%ss must be distinct vertices; %r appears twice" % (name, v))
            seen.add(v)


def _first_in_java_int_set(elems: Sequence[int]) -> int:
    """``new HashSet<Integer>()``, ``add`` each of ``elems`` in order, ``toArray()[0]``
    (DS/FCS:291-301)."""
    s: JavaHashSet[int] = JavaHashSet()
    for e in elems:
        s.add(e)
    return s.to_list()[0]


def distributed_schedule(
    paths: Sequence[Sequence[int]],
    compat: str = "fixed",
    order: str = "java",
    max_steps: Optional[int] = DEFAULT_MAX_STEPS,
    idle_limit: int = NO_PROGRESS_LIMIT,
    graph: Optional[Graph] = None,
) -> DistributedResult:
    """Schedule an unscheduled path set with the original's Schedule 12 (see module doc).

    ``paths[i]`` is agent ``i``'s path (start ... goal); ``graph`` is attached to the result
    (for the coordinate helpers and checks) and, with ``compat="original"``, used for the
    ``render`` emulation. ``max_steps=None`` means no step cap. ``compat="fixed"`` requires
    distinct starts, distinct goals, simple paths and an acyclic union of the path edges, and
    raises ``ValueError`` at the first step without progress (both only happen on input that is
    not a distance-optimal path set). Returns a :class:`DistributedResult`.
    """
    return DistributedSchedule(paths, compat, order).run(max_steps, idle_limit, graph)


# ---------------------------------------------------------------------------
# Set-up: Algorithm 1 without Lemma 6, and the GUI's random instance
# ---------------------------------------------------------------------------


@dataclass
class DistributedSetup:
    """Result of :func:`create_grid_system` / :func:`shortest_path_set`.

    ``starts``/``goals`` in ``addStartAndEnd`` call order (``startVertexVector`` /
    ``goalVertexVector``); ``pss[i][j]`` the BFS path from ``starts[i]`` to ``goals[j]``;
    ``matching[i]`` the goal index of agent ``i``; ``paths[i] = pss[i][matching[i]]``.
    """

    graph: Graph
    starts: List[int]
    goals: List[int]
    pss: List[List[Optional[Path]]]
    matching: List[int]
    paths: List[Path]
    sets: Optional[StartGoalSets] = None

    @property
    def total_length(self) -> int:
        return sum(len(p) - 1 for p in self.paths)


def shortest_path_set(
    graph: Graph,
    starts: Sequence[int],
    goals: Sequence[int],
    compat: str = "fixed",
    tiebreak: str = "hungarian",
) -> DistributedSetup:
    """``getShortestPathSet(startVertices, goals)`` (DS/FCS:336-353): BFS from every start
    (``computeAllPairsShortestPaths``, :355-381), max-weight matching on ``10000 - length``
    (the reconstructed ``BipartiteMatcher``; ``tiebreak`` = ``"hungarian"`` | ``"lexmin"``),
    ``paths[i] = pss[i][matching[i]]`` (CDC'13 Algorithm 1; no Lemma-6 update in DS).

    ``compat="original"``: an unreachable goal raises ``JavaArrayIndexOutOfBoundsException``
    as in Java (DS/FCS:376); ``"fixed"`` raises ``ValueError`` for an unreachable goal, unequal
    numbers of starts and goals, or a repeated start or goal.
    """
    n = len(starts)
    if compat == "fixed":
        if len(goals) != n:
            raise ValueError("need as many goals as starts")
        _validate_distinct(starts, goals)
    pss = compute_all_pairs_shortest_paths(graph, starts, goals, compat, variant="distributed")
    if compat == "fixed":
        for i, row in enumerate(pss):
            for j, p in enumerate(row):
                if p is None:
                    raise ValueError("goal %d is not reachable from start %d" % (goals[j], starts[i]))
    lengths = [[len(pss[i][j]) - 1 for j in range(n)] for i in range(n)]  # type: ignore[arg-type]
    matching = min_cost_matching(lengths, tiebreak)
    paths = [list(pss[i][matching[i]]) for i in range(n)]  # type: ignore[arg-type]
    return DistributedSetup(graph, list(starts), list(goals), pss, matching, paths)


def create_grid_system(
    rows: int,
    cols: int,
    n: int,
    grid: bool = True,
    seed: Optional[int] = None,
    rng: Optional[JavaRandom] = None,
    compat: str = "fixed",
    order: str = "java",
    tiebreak: str = "hungarian",
) -> DistributedSetup:
    """``createGridSystem(rows, cols, n, grid)`` (DS/FCS:67-87), the CDC'13 demo's
    "Launch simulation" button (``distributed/schedule/ui/SimuWindow.java:27``, always 21x21).

    ``grid=False`` removes 20% random vertices (``Graph.createGeneric2DGridGraphWithHoles``,
    Graph.java:381-397). Then ``n`` random start/goal pairs with disjoint start and goal sets
    (self-pairs allowed, issue Q10), drawn from ``Math.random()``; ``seed`` emulates the golden
    recorder's re-seeding. The original loops forever when no admissible pair is left (Q11);
    see :func:`~optimal_formation.graph.random_grid_instance` for the ``compat`` behaviour.
    """
    g, sets = random_grid_instance(rows, cols, n, holes=not grid, seed=seed, rng=rng,
                                   variant="distributed", compat=compat, order=order)
    setup = shortest_path_set(g, sets.starts, sets.goals, compat, tiebreak)
    setup.sets = sets
    return setup
