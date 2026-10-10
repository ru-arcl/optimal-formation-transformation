"""The pre-paper greedy prototype: ``planPaths`` + ``move()`` (``legacy_greedy``).

Port of CS FormationControlSystem.java:2851-3266 ("CS FCS"), reached in the original only through
``createGridSystem`` (:259-269) and ``runGenericSimulation`` (:2796-2809), i.e. from the stale
``distributed/ui`` window (issue Q23). It is **not** the CDC'12 algorithm and makes no claim:

* ``planPaths`` (:2851-2864) gives every start its Manhattan-closest goal *independently* (not a
  matching; duplicate goals are normal) and an L-shaped path, x first (``planLeastTurnPath``,
  :2899-2948, grid geometry only);
* every ``move()`` (:2982-2999) runs ``moveWhatWeCan`` (:3010-3034), ``resolveHeadOnConflicts``
  (:3037-3059), ``resolveGoalStaleConflicts`` (:3061-3092), ``removeCompletedPath`` (:3094-3102)
  and ``resolveCircularBlocking`` (:3105-3159), which re-target robots with ``switchTargets``
  (:3196-3212), ``updateTargets`` (:3214-3231, 3244-3248), ``updateUsingFirstPath``
  (:3250-3254), ``updatePaths`` (:3256-3266) and ``pickAnotherGoal`` (:3233-3242).

Order emulation. The intermediate arrays are ``HashSet<Path>.toArray()`` (``getPathSetFromArray``,
:3161-3167) and the goal sets ``HashSet<Vertex>``; neither class overrides ``hashCode``, so under
the reference configuration (``-XX:hashCode=2``, every identity hash 1) their order is a function
of the insertion/removal history alone and is emulated exactly with
:class:`~optimal_formation._java.JavaHashSet` (``key_kind="identity"``; issue Q21 noted that this
was the one part no stub switch could make deterministic). ``Vertex.belongTo`` is graph state that
is never cleared, so stale owners of vacated vertices persist across rounds as in the original.

``compat="original"`` reproduces the original exactly, including its ``NullPointerException`` s
(e.g. ``pickAnotherGoal`` with an empty goal set, :3233-3242 -> ``planLeastTurnPath`` :2908) and
its livelocks (returned as ``terminated="no_progress"`` after ``idle_limit`` rounds without motion,
or ``"step_cap"``). ``compat="fixed"`` runs the same algorithm but raises ``ValueError`` instead of
the Java exceptions, refuses graphs with holes (the L-shaped planner would step into holes), and
raises ``ValueError`` on a livelock (``idle_limit`` rounds without motion) or when ``max_steps`` is
exceeded. ``order="sorted"`` (graph order) replaces the identity-hash orders by robot index /
ascending vertex id.
"""
from __future__ import annotations

from typing import Any, Dict, Iterable, List, Optional, Sequence

from .._java import JavaHashSet, JavaNullPointerException, OriginalCodeError
from ..graph import Graph, StartGoalSets
from .common import Schedule, original_render

__all__ = ["legacy_greedy", "LegacyRun", "LegacyPath"]


class LegacyPath:
    """``Path`` (CS Path.java): ``vertexList`` (index 0 = current vertex, ``None`` = Java
    ``null``), ``unUsedTargetVertexSet`` and ``blockedBy``. Identity semantics, like Java."""

    __slots__ = ("vl", "unused", "blocked_by", "index", "__weakref__")

    def __init__(self, index: int) -> None:
        self.vl: List[Optional[int]] = []
        self.unused: Any = None
        self.blocked_by: Optional["LegacyPath"] = None
        self.index = index  # position in the original paths[] array (robot index)

    def __repr__(self) -> str:
        return "LegacyPath(%d, %r)" % (self.index, self.vl)


class _SortedSet:
    """``order="sorted"`` stand-in for the identity hash sets: iteration by ``key``."""

    __slots__ = ("_s", "_key")

    def __init__(self, key: Any) -> None:
        self._s: set = set()
        self._key = key

    def add(self, x: Any) -> bool:
        if x in self._s:
            return False
        self._s.add(x)
        return True

    def remove(self, x: Any) -> bool:
        if x in self._s:
            self._s.discard(x)
            return True
        return False

    def __contains__(self, x: Any) -> bool:
        return x in self._s

    def __len__(self) -> int:
        return len(self._s)

    def to_list(self) -> List[Any]:
        return sorted(self._s, key=self._key)


def _vertex_key(v: Optional[int]) -> int:
    return -1 if v is None else v


def _path_key(p: LegacyPath) -> int:
    return p.index


class LegacyRun:
    """State of one legacy run (the ``FormationControlSystem`` fields it uses)."""

    def __init__(self, graph: Graph, sets: StartGoalSets, compat: str = "fixed") -> None:
        if compat not in ("original", "fixed"):
            raise ValueError("compat must be 'original' or 'fixed'")
        self.graph = graph
        self.sets = sets
        self.compat = compat
        self.order = graph.order
        self.belong: Dict[Optional[int], Optional[LegacyPath]] = {}  # Vertex.belongTo
        self.paths: List[LegacyPath] = []
        self.log: List[str] = []  # stdout lines of interest (see _say)
        if any(xy is None for xy in graph.coords.values()):
            # Java vertices always have coordinates; the planner is purely coordinate-based
            raise ValueError("legacy_greedy needs vertex coordinates (x, y) for every vertex")
        if compat == "fixed":
            full = graph.rows * graph.cols
            if graph.rows <= 0 or graph.cols <= 0 or len(graph) != full or any(
                    graph.get_id(x, y) not in graph.coords for y in range(graph.rows) for x in range(graph.cols)):
                raise ValueError("the legacy greedy planner needs a full rectangular grid "
                                 "(planLeastTurnPath walks straight through holes)")

    # ------------------------------------------------------------------ helpers
    def _vset(self) -> Any:
        if self.order == "sorted":
            return _SortedSet(_vertex_key)
        return JavaHashSet(key_kind="identity")

    def _pset(self, paths: Iterable[LegacyPath]) -> Any:
        """``getPathSetFromArray`` (CS FCS:3161-3167)."""
        s: Any = _SortedSet(_path_key) if self.order == "sorted" else JavaHashSet(key_kind="identity")
        for p in paths:
            s.add(p)
        return s

    def _npe(self, msg: str) -> Exception:
        if self.compat == "original":
            return JavaNullPointerException(msg)
        return ValueError("legacy greedy: " + msg.split(" (")[0])

    def _xy(self, v: Optional[int], where: str) -> Any:
        if v is None:
            raise self._npe("null vertex in %s" % where)
        return self.graph.coords[v]

    def _vertex_at(self, x: int, y: int) -> Optional[int]:
        """``graph.idVertexMap.get(graph.getId(x, y))``."""
        vid = self.graph.get_id(x, y)
        return vid if vid in self.graph.coords else None

    @staticmethod
    def _say(lines: List[str], s: str) -> None:
        lines.append(s)

    # ------------------------------------------------------------------ planning
    def pick_a_closest_goal(self, start: Optional[int], ends: Sequence[Optional[int]], including_self: bool,
                            where: str = "pickAClosestGoal") -> Optional[int]:
        """``pickAClosestGoal`` (CS FCS:2866-2892): minimum Manhattan distance; ties to the larger
        ``score = |dx|*dx + |dy|*dy``; equal scores to the first in array order."""
        high_score = 0
        shortest = 10000000
        best: Optional[int] = None
        for e in ends:
            ex, ey = self._xy(e, where + " (FormationControlSystem.java:2872)")
            sx, sy = self._xy(start, where + " (FormationControlSystem.java:2872)")
            dx, dy = ex - sx, ey - sy
            distance = abs(dx) + abs(dy)
            score = abs(dx) * dx + abs(dy) * dy
            if not including_self and distance == 0:
                continue
            if distance < shortest:
                best = e
                shortest = distance
                high_score = score
            elif distance == shortest and score > high_score:
                best = e
                high_score = score
        return best

    def plan_least_turn_path(self, path: Optional[LegacyPath], start: Optional[int], end: Optional[int],
                             index: int = -1) -> LegacyPath:
        """``planLeastTurnPath(inputPath, s, t, xFirst=true)`` (CS FCS:2899-2918): reuse (clear)
        ``inputPath`` or make a new path; walk x first, then y, looking every vertex up by id
        (``null`` for holes, no bounds check)."""
        p = LegacyPath(index) if path is None else path
        p.vl.clear()
        p.vl.append(start)
        if start is None:
            raise self._npe("planLeastTurnPath: start vertex is null (FormationControlSystem.java:2906)")
        x, y = self.graph.coords[start]
        if end is None:
            raise self._npe("planLeastTurnPath: no goal vertex (FormationControlSystem.java:2908)")
        ex, ey = self.graph.coords[end]
        x_dist, y_dist = ex - x, ey - y
        while x_dist != 0:  # addXNodes (:2920-2933)
            if x_dist > 0:
                x += 1
                x_dist -= 1
            else:
                x -= 1
                x_dist += 1
            p.vl.append(self._vertex_at(x, y))
        while y_dist != 0:  # addYNodes (:2935-2948)
            if y_dist > 0:
                y += 1
                y_dist -= 1
            else:
                y -= 1
                y_dist += 1
            p.vl.append(self._vertex_at(x, y))
        return p

    def plan_paths(self) -> List[LegacyPath]:
        """``planPaths`` (CS FCS:2851-2864)."""
        starts = self.sets.start_order()
        ends = self.sets.goal_order()
        self.paths = []
        for i, s in enumerate(starts):
            goal = self.pick_a_closest_goal(s, ends, True)
            p = self.plan_least_turn_path(None, s, goal, i)
            p.unused = self._vset()
            for e in ends:  # setUnUsedTargetVertexSet: addAll(endLocationSet)
                p.unused.add(e)
            p.unused.remove(goal)
            self.paths.append(p)
        return self.paths

    # ------------------------------------------------------------------ move()
    def is_all_done(self) -> bool:
        """``isAllDone`` (CS FCS:3001-3008)."""
        return all(len(p.vl) <= 1 for p in self.paths)

    def move(self, lines: List[str]) -> None:
        """``move()`` (CS FCS:2982-2999); ``lines`` receives the log lines kept by the golden
        recorder ("Switched targets ...", "Updated targets ...", "I am circularlly blocked!!!")."""
        self._dump_path_info()
        paths = self._move_what_we_can(self.paths)
        paths = self._resolve_head_on(paths, lines)
        paths = self._resolve_goal_stale(paths, lines)
        paths = self._remove_completed(paths)
        self._resolve_circular(paths, lines)

    def _dump_path_info(self) -> None:
        """``dumpPathInfo()`` (CS FCS:3178-3195), the first statement of ``move()`` (:2983). It only
        prints, but it dereferences every robot's current vertex and, if the path continues, its
        next vertex: on a graph with holes (where ``planLeastTurnPath`` puts ``null`` vertices into
        a path) this is where the original throws as soon as a robot's next vertex is a hole."""
        for p in self.paths:
            if p.vl[0] is None:
                raise self._npe("dumpPathInfo: robot on a null vertex (FormationControlSystem.java:3181)")
            if len(p.vl) > 1 and p.vl[1] is None:
                raise self._npe("dumpPathInfo: next vertex is null (FormationControlSystem.java:3184)")

    def _move_what_we_can(self, paths: List[LegacyPath]) -> List[LegacyPath]:
        ps = self._pset(paths)
        cur = {p.vl[0] for p in self.paths}  # HashSet<Vertex>, membership only
        for p in paths:
            if len(p.vl) <= 1:
                continue
            nxt = p.vl[1]
            if nxt not in cur:
                cur.add(nxt)
                del p.vl[0]
                p.blocked_by = None
                ps.remove(p)
        return ps.to_list()

    def _resolve_head_on(self, paths: List[LegacyPath], lines: List[str]) -> List[LegacyPath]:
        ps = self._pset(paths)
        for i in range(len(paths) - 1):
            pi = paths[i]
            if len(pi.vl) <= 1:
                continue
            ci, ni = pi.vl[0], pi.vl[1]
            for j in range(i + 1, len(paths)):
                pj = paths[j]
                if len(pj.vl) <= 1:
                    continue
                cj, nj = pj.vl[0], pj.vl[1]
                if ci == nj and cj == ni:
                    self._switch_targets(pi, pj)
                    ps.remove(pi)
                    ps.remove(pj)
                    pi.blocked_by = pj.blocked_by = None
                    self._say(lines, "Switched targets between %d and %d" % (i, j))
                    break
        return ps.to_list()

    def _resolve_goal_stale(self, paths: List[LegacyPath], lines: List[str]) -> List[LegacyPath]:
        ps = self._pset(paths)
        for i in range(len(paths)):
            pi = paths[i]
            if pi not in ps:
                continue
            if len(pi.vl) <= 1:
                continue
            ni = pi.vl[1]
            for j in range(len(paths)):
                pj = paths[j]
                if pj not in ps or j == i or len(pj.vl) > 1:
                    continue
                if ni == pj.vl[0]:
                    if pi.vl[-1] == pj.vl[-1]:
                        self._update_targets(pi, pj)
                        self._say(lines, "Updated targets for %d and %d" % (i, j))
                    else:
                        self._switch_targets(pi, pj)
                        self._say(lines, "Switched targets between %d and %d" % (i, j))
                    ps.remove(pi)
                    ps.remove(pj)
                    pi.blocked_by = pj.blocked_by = None
                    break
        return ps.to_list()

    def _remove_completed(self, paths: List[LegacyPath]) -> List[LegacyPath]:
        ps = self._pset(paths)
        for p in paths:
            if len(p.vl) == 1:
                ps.remove(p)
        return ps.to_list()

    def _resolve_circular(self, paths: List[LegacyPath], lines: List[str]) -> None:
        self._pset(paths)  # built and discarded by the original (:3106)
        for p in self.paths:
            v = p.vl[0]
            if v is None:
                raise self._npe("resolveCircularBlocking: robot on a null vertex (FormationControlSystem.java:3112)")
            self.belong[v] = None if len(p.vl) <= 1 else p
        for p in paths:
            if p.blocked_by is p:
                self._say(lines, "I am circularlly blocked!!!")
                self._pick_another_goal(p)
                p.blocked_by = None
            else:
                nxt = p.vl[1]
                if nxt is None:
                    raise self._npe("resolveCircularBlocking: next vertex is null (FormationControlSystem.java:3147)")
                owner = self.belong.get(nxt)
                if owner is not None:
                    p.blocked_by = owner
                    if owner.blocked_by is not None:
                        p.blocked_by = owner.blocked_by
                    # "I am blocked by <Path id>": Path ids are a JVM-global counter; not logged

    # ------------------------------------------------------------------ re-targeting
    def _switch_targets(self, p1: LegacyPath, p2: LegacyPath) -> None:
        """``switchTargets`` (CS FCS:3196-3212): swap goals, replan both from where they are, and
        swap (and mutate) the unused-goal sets."""
        p1_start, p1_new = p1.vl[0], p2.vl[-1]
        p2_start, p2_new = p2.vl[0], p1.vl[-1]
        v1 = p2.unused
        v1.remove(p1_new)
        v2 = p1.unused
        v2.remove(p2_new)
        self.plan_least_turn_path(p1, p1_start, p1_new)
        p1.unused = v1
        self.plan_least_turn_path(p2, p2_start, p2_new)
        p2.unused = v2

    def _update_targets(self, p1: LegacyPath, p2: LegacyPath) -> None:
        """``updateTargets(p1, p2)`` (CS FCS:3214-3231)."""
        vset = self._vset()
        for t in p1.unused.to_list():
            if t in p2.unused:
                vset.add(t)
        if len(vset) > 0:
            goal = self.pick_a_closest_goal(p1.vl[-1], vset.to_list(), False)  # :3244-3248
            self._update_paths(p1, p2, goal)
        elif len(p1.unused) > 0:
            self._update_using_first_path(p1, p2)
        else:
            self._update_using_first_path(p2, p1)

    def _update_using_first_path(self, p1: LegacyPath, p2: LegacyPath) -> None:
        """``updateUsingFirstPath`` (CS FCS:3250-3254)."""
        goal = self.pick_a_closest_goal(p1.vl[-1], p1.unused.to_list(), False)
        self._update_paths(p1, p2, goal)

    def _update_paths(self, p1: LegacyPath, p2: LegacyPath, goal: Optional[int]) -> None:
        """``updatePaths`` (CS FCS:3256-3266): the strictly closer robot takes ``goal`` (ties: p2)."""
        if goal is None:
            raise self._npe("updatePaths: no goal left (FormationControlSystem.java:2895)")
        gx, gy = self.graph.coords[goal]
        x1, y1 = self._xy(p1.vl[0], "updatePaths (FormationControlSystem.java:2895)")
        x2, y2 = self._xy(p2.vl[0], "updatePaths (FormationControlSystem.java:2895)")
        d1 = abs(gx - x1) + abs(gy - y1)
        d2 = abs(gx - x2) + abs(gy - y2)
        if d1 < d2:
            self.plan_least_turn_path(p1, p1.vl[0], goal)
            p1.unused.remove(goal)
        else:
            self.plan_least_turn_path(p2, p2.vl[0], goal)
            p2.unused.remove(goal)

    def _pick_another_goal(self, p: LegacyPath) -> None:
        """``pickAnotherGoal`` (CS FCS:3233-3242). With an empty goal set the original throws a
        ``NullPointerException`` in ``planLeastTurnPath`` (issue Q21)."""
        p.unused.remove(p.vl[-1])
        ends = p.unused.to_list()
        goal = self.pick_a_closest_goal(p.vl[0], ends, True)
        if goal is None and self.compat == "fixed":
            raise ValueError("legacy greedy: robot at %r is circularly blocked and has no unused goal left "
                             "(the original throws a NullPointerException here)" % (p.vl[0],))
        self.plan_least_turn_path(p, p.vl[0], goal)
        p.unused.remove(goal)

    # ------------------------------------------------------------------ state
    def positions(self) -> List[int]:
        return [-1 if (not p.vl or p.vl[0] is None) else p.vl[0] for p in self.paths]

    def goals(self) -> List[int]:
        return [-1 if (not p.vl or p.vl[-1] is None) else p.vl[-1] for p in self.paths]


def legacy_greedy(
    graph: Graph,
    sets: StartGoalSets,
    *,
    compat: str = "fixed",
    max_steps: Optional[int] = 10000,
    idle_limit: int = 50,
) -> Schedule:
    """``createGridSystem``'s ``planPaths()`` followed by ``runGenericSimulation`` ->
    ``move()`` per frame until ``isAllDone()``.

    Returns a :class:`Schedule` with ``paths`` = the initial greedy plan and ``events`` = the
    steps in which some robot's goal changed or a re-targeting line was logged:
    ``{"t", "goal_changes": [[robot, old goal, new goal], ...], "log": [...]}`` (the golden
    recorder's format; indices in the log lines index the internal ``HashSet<Path>`` arrays).

    ``compat="original"``: Java exceptions propagate as
    :class:`~optimal_formation._java.OriginalCodeError` with the partial schedule attached as
    ``.schedule``; a livelock ends with ``terminated="no_progress"`` after ``idle_limit`` rounds
    without motion (or ``"step_cap"``). ``compat="fixed"``: ``ValueError`` instead, also on a
    livelock or when ``max_steps`` is exceeded.
    """
    run = LegacyRun(graph, sets, compat)
    run.plan_paths()
    positions = [run.positions()]
    initial = [[-1 if v is None else v for v in p.vl] for p in run.paths]  # -1 = Java null (a hole)
    sched = Schedule(positions=positions, paths=initial, graph=graph,
                     scheduler="legacy_greedy", compat=compat, fcs_moves=0)
    t = 0
    idle = 0
    while True:
        before = run.goals()
        if max_steps is not None and t >= max_steps:
            sched.terminated = "step_cap" if max_steps > 0 else "plan_only"
            if compat == "fixed" and max_steps > 0:
                err = ValueError("legacy greedy: not finished after %d steps" % max_steps)
                err.schedule = sched  # type: ignore[attr-defined]
                raise err
            break
        lines: List[str] = []
        try:
            done = run.is_all_done()
            if not done:
                run.move(lines)
            if compat == "original":  # render(g2d) ends every runGenericSimulation (CS FCS:2807)
                original_render(graph, "legacy")
        except (OriginalCodeError, ValueError) as e:
            sched.terminated = "exception"
            e.schedule = sched  # type: ignore[attr-defined]
            raise
        if done:
            sched.terminated = "done"
            break
        t += 1
        after = run.goals()
        changes = [[i, a, b] for i, (a, b) in enumerate(zip(before, after)) if a != b]
        if changes or lines:
            sched.events.append({"t": t, "goal_changes": changes, "log": lines})
        pos = run.positions()
        idle = idle + 1 if pos == positions[-1] else 0
        positions.append(pos)
        if idle >= idle_limit:
            sched.terminated = "no_progress"
            if compat == "fixed":
                err = ValueError("legacy greedy: livelock, no robot moved in %d consecutive steps" % idle_limit)
                err.schedule = sched  # type: ignore[attr-defined]
                raise err
            break
    return sched
