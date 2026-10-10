"""``orderedMove``: the scheduler the CDC'12 GUI, Tables I/III and the demo video actually used.

Port of ``FormationControlSystem.orderedMove`` (CS FormationControlSystem.java:2954-2979), driven
the way the GUI thread drives it (``runSimulation``, :48-58: one ``orderedMove()`` per frame while
``!isAllDone()``, then ``"Total number of steps: " + moves`` is appended to the information pane).
It is the "compression heuristic" of CDC'12 Sec. V-C ("schedule a later path earlier when no
conflict arises"): all robots start at ``t = 0`` and, in every round, robots are processed in
priority order (the Lemma-6 order ``q_1, ..., q_n``); robot ``i`` advances one edge unless its next
vertex is already taken by the *post-move* position of a robot processed before it.

``compat="original"`` -- exact, including issue **Q1**: the occupied set only holds the post-move
positions of higher-priority robots, so robot ``i`` may step onto the current vertex of a
lower-priority robot ``k > i`` that then stays (typically ``k`` parked at its goal, which lies on
``q_i``): the two *meet*. The ``moves`` counter (``fcs_moves``) is incremented once per round in
which some robot moved (issue Q19).

``compat="fixed"`` -- the same rule plus two repairs, applied only when the original would
collide or stall, so the result is *identical* to the original whenever the original run ends
``"done"`` without a collision (neither a meet nor a head-on swap). With Lemma-6-ordered input the
original always ends ``"done"``, so there the identity holds whenever the original has no collision.
On other orders the original can also stall without any collision (``"no_progress"``, see below);
the fixed version then finishes, so it differs. The two repairs:

1. **Hand-off** (before each round). If a robot ``k`` that has finished sits on a vertex ``v`` of
   the remaining path of an unfinished robot ``i`` (the first such vertex), the two exchange
   roles: ``i`` now ends at ``v`` (the prefix of its path up to ``v``) and ``k`` continues from
   ``v`` along the rest of ``i``'s path. Robots are indistinguishable, the multiset of remaining
   paths and their total length are unchanged, so the schedule stays distance-optimal. Repeated
   until no finished robot lies on a remaining path (invariant **I1**). Recorded as an event
   ``{"t", "handoff": [i, k], "vertex": v}``.
2. **Fixpoint** (during the round). The original's tentative moves are computed; then, until
   nothing changes, a move into a vertex held by a robot that does not leave it in this round is
   cancelled (and both moves of a head-on swap are cancelled). So a robot never enters a vertex
   held by a robot that stays.

Why this is identical to the original when the original ends ``"done"`` without a collision: with
Lemma-6-ordered input the original always terminates (the first unfinished robot always moves: its
next vertex is not a goal of a finished higher-priority robot, those goals were *standalone*). A
hand-off fires only when a finished robot ``k`` (which never moves again in the original) sits on
the remaining path of ``i``. If ``k`` comes after ``i`` in priority, the original later moves ``i``
onto ``k``: a meet. If ``k`` comes before ``i``, ``k``'s vertex is in the occupied set of every
round, so the original never moves ``i`` onto it: ``i`` waits forever and the original stalls
(``"no_progress"``, no collision), while the fixed version hands off and finishes. This second case
cannot arise in a Lemma-6 order (the goal of a higher-priority robot is standalone, on no later
path); it does arise on other orders, e.g. ``[[3], [1, 2, 3, 4]]`` on the path graph 1-2-3-4 (a
distance-optimal path set; the original stalls with robot 1 at vertex 2, the fixed version hands
off at vertex 3) and CDC'12 Fig. 1's paths in Table I order (tests/test_paper.py). A fixpoint
cancellation of
the first kind fires only when ``i`` enters the vertex of a staying robot ``k``; ``k`` cannot have
higher priority (its post-move position would have been in the occupied set), so the original ends
this round with ``i`` and ``k`` on one vertex: a meet. A cancellation of the second kind fires only
when ``i`` and ``h`` would swap vertices, which the original executes: a head-on collision. By
induction over the rounds the two runs coincide until the original's first meet, head-on or stall. The
restriction to "no head-on" matters only for input outside the guarantee below: on any order of a
total-length-optimal path set a swap would need the 2-cycle ``u -> v -> u`` in the union of the
path edges, which is acyclic (next paragraph). Example: ``[[1, 2], [2, 1]]`` -- the original
swaps the two robots (a head-on, no meet) and reports ``"done"``; ``"fixed"`` cancels the swap and
raises ``ValueError``.

Why the fixed version is collision-free: movers go to pairwise distinct vertices (each checks the
post-move positions of all earlier movers), never to a vertex held by a stayer (fixpoint), and
head-on swaps are cancelled.

Why it is deadlock-free and distance-optimal (for any order of a total-length-optimal path set,
e.g. the output of Algorithm 1 or Lemma 6): the union of the paths' edges is acyclic (a directed
cycle could be cancelled from the S -> T flow, giving a cheaper assignment). Suppose a round in
which nobody moves while some robot is unfinished. Every unfinished robot's next vertex is then
held by some robot (a blocked robot's next vertex is a tentative target of an earlier robot whose
move was cancelled because that vertex is held, or is held directly). By I1 the holder is not
finished, so following "next vertex" pointers among unfinished robots yields a directed cycle of
path edges -- impossible. Hence every round moves at least one robot along its path, each move
consumes one unit of remaining length, and the run ends after at most ``sum |q_i|`` rounds with
exactly ``sum |q_i|`` unit moves. A round without motion therefore proves the input invalid; the
fixed mode raises ``ValueError`` (with the partial schedule attached as ``.schedule``).
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

from .._java import OriginalCodeError
from .common import Schedule, original_render

__all__ = ["ordered_move", "ordered_move_round"]


def _round_original(cur: List[List[int]]) -> bool:
    """One ``orderedMove()`` call (CS FCS:2954-2979) on the remaining paths ``cur`` (element 0 =
    current vertex; consumed by ``remove(0)``). Returns whether some robot moved."""
    moved = False
    occupied = set()  # HashSet<Vertex>, only membership is used
    for p in cur:
        if len(p) == 1:
            occupied.add(p[0])
            continue
        if p[1] not in occupied:
            del p[0]
            moved = True
        occupied.add(p[0])
    return moved


def _handoffs(cur: List[List[int]], t: int, events: List[Dict[str, Any]]) -> None:
    """Fixed mode, step 1: re-establish invariant I1 by hand-offs (see module docstring)."""
    finished_at = {p[0]: k for k, p in enumerate(cur) if len(p) == 1}
    if not finished_at:
        return
    work = [i for i, p in enumerate(cur) if len(p) > 1]
    while work:
        i = work.pop(0)
        p = cur[i]
        for idx in range(1, len(p)):
            k = finished_at.get(p[idx])
            if k is None:
                continue
            v = p[idx]
            cur[k] = p[idx:]       # k continues along the rest of i's path
            cur[i] = p[:idx + 1]   # i now ends at v
            del finished_at[v]
            events.append({"t": t, "handoff": [i, k], "vertex": v})
            if len(cur[k]) > 1:
                work.append(k)
            break


def _round_fixed(cur: List[List[int]]) -> bool:
    """Fixed mode, step 2: the original rule, then cancel moves into vertices of robots that stay
    (and head-on swaps) until a fixpoint. Mutates ``cur``; returns whether some robot moved."""
    n = len(cur)
    target: List[Optional[int]] = [None] * n
    occupied = set()
    for i, p in enumerate(cur):
        if len(p) > 1 and p[1] not in occupied:
            target[i] = p[1]
            occupied.add(p[1])
        else:
            occupied.add(p[0])
    holder = {p[0]: i for i, p in enumerate(cur)}
    changed = True
    while changed:
        changed = False
        for i in range(n):
            v = target[i]
            if v is None:
                continue
            h = holder.get(v)
            if h is None or h == i:  # h == i: a repeated vertex (a wait), not a conflict
                continue
            if target[h] is None:
                target[i] = None
                changed = True
            elif target[h] == cur[i][0]:  # head-on swap
                target[i] = target[h] = None
                changed = True
    moved = False
    for i in range(n):
        if target[i] is not None:
            del cur[i][0]
            moved = True
    return moved


def ordered_move_round(cur: List[List[int]], compat: str = "fixed", t: int = 0,
                       events: Optional[List[Dict[str, Any]]] = None) -> bool:
    """One round (one ``orderedMove()`` call) on the remaining paths ``cur`` (mutated in place;
    ``cur[i][0]`` is robot ``i``'s current vertex). Returns whether some robot moved."""
    if compat == "original":
        return _round_original(cur)
    if compat != "fixed":
        raise ValueError("compat must be 'original' or 'fixed'")
    _handoffs(cur, t, events if events is not None else [])
    return _round_fixed(cur)


def ordered_move(
    paths: Sequence[Sequence[int]],
    *,
    compat: str = "fixed",
    graph: Any = None,
    max_steps: Optional[int] = 10000,
    idle_limit: int = 50,
) -> Schedule:
    """Run ``orderedMove`` until every robot is at its goal.

    Parameters
    ----------
    paths:
        Vertex-id paths in priority order (normally ``plan(...).ordered_paths``, the Lemma-6 order).
    compat:
        ``"original"`` (exact, Q1 meets included) or ``"fixed"`` (see module docstring).
    graph:
        Attached to the result for coordinate helpers / checks.
    max_steps:
        Stop after this many rounds (``terminated="step_cap"``); ``None`` = no cap.
        ``max_steps=0`` plans only.
    idle_limit:
        ``compat="original"``: stop after this many consecutive steps in which no robot changed
        its vertex (``terminated="no_progress"``, the golden recorder's rule, CentralRun.java:411-416;
        the GUI would spin forever, e.g. on input that is not in a Lemma-6 order).
        ``compat="fixed"`` raises ``ValueError`` at the first round in which no robot advances
        along its path (proof of invalid input, see module docstring). A path may repeat a
        vertex (``[a, a]``, a wait); advancing past it is progress in ``"fixed"`` mode.

    ``compat="original"`` also reproduces the ``render`` crash on an empty generic graph
    (``JavaArrayIndexOutOfBoundsException`` at step 1, the partial schedule attached as
    ``.schedule``; docs/notes/original-code-issues.md Q32).

    The loop mirrors the GUI thread / golden recorder: before each round ``isAllDone()``
    (CS FCS:3001-3008) is checked; when it holds, ``"Total number of steps: <moves>"`` is logged
    (CS FCS:55) and the run ends.
    """
    if compat not in ("original", "fixed"):
        raise ValueError("compat must be 'original' or 'fixed'")
    for k, p in enumerate(paths):
        if len(p) == 0:
            raise ValueError("path %d is empty" % k)
    if compat == "fixed":
        if len({p[0] for p in paths}) != len(paths) or len({p[-1] for p in paths}) != len(paths):
            raise ValueError("ordered_move: starts and goals must be distinct vertices")
    cur = [list(p) for p in paths]
    positions = [[p[0] for p in cur]]
    events: List[Dict[str, Any]] = []
    moves = 0
    idle = 0
    sched = Schedule(positions=positions, paths=[list(p) for p in paths], graph=graph,
                     scheduler="ordered_move", compat=compat, events=events)
    t = 0
    while True:
        if max_steps is not None and t >= max_steps:
            sched.terminated = "step_cap" if max_steps > 0 else "plan_only"
            break
        if all(len(p) <= 1 for p in cur):  # isAllDone
            sched.terminated = "done"
            sched.log.append("Total number of steps: %d" % moves)
            sched.fcs_moves = moves
            if compat == "original":
                _render(sched, graph)
            break
        moved = ordered_move_round(cur, compat, t + 1, events)
        if moved:
            moves += 1
        sched.fcs_moves = moves
        if compat == "original":
            _render(sched, graph)
        t += 1
        positions.append([p[0] for p in cur])
        if compat == "fixed":
            if moved:
                continue
            sched.terminated = "no_progress"
            err = ValueError("ordered_move: no robot can move at t=%d although not all are at their goals; "
                             "the paths are not a distance-optimal path set" % t)
            err.schedule = sched  # type: ignore[attr-defined]
            raise err
        # Original: like the golden recorder (CentralRun.java:411-416), a step is idle when no
        # robot changed its vertex -- also when ``orderedMove`` only advanced past a repeated
        # vertex of a path such as [a, a] (which counts as a move for ``moves``).
        idle = idle + 1 if positions[-1] == positions[-2] else 0
        if idle >= idle_limit:
            sched.terminated = "no_progress"
            break
    sched.fcs_moves = moves
    return sched


def _render(sched: Schedule, graph: Any) -> None:
    """``render(g2d)`` at the end of ``runSimulation`` (CS FCS:256); see
    :func:`~optimal_formation.schedulers.common.original_render`."""
    try:
        original_render(graph, "central")
    except OriginalCodeError as e:
        sched.terminated = "exception"
        e.schedule = sched  # type: ignore[attr-defined]
        raise
