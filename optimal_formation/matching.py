"""Maximum-weight perfect bipartite matching: port of the reconstructed ``BipartiteMatcher``.

The original code used a lost library class ``common.util.BipartiteMatcher``
(call sites: ``FormationControlSystem.java:3403-3412`` (centralized) and
``distributed/schedule/system/FormationControlSystem.java:340-349``). They do::

    BipartiteMatcher bm = new BipartiteMatcher(n);
    bm.setWeight(i, j, 10000 - pss[i][j].length);   // int -> double
    int[] matching = bm.getMatching();               // matching[i] = target of source i

so a *maximum*-weight perfect matching (= minimum total path length) is needed.
The reference configuration (docs/DESIGN.md sec. 6) replaces it with our
reconstruction ``original/java/stubs/common/util/BipartiteMatcher.java``; this
module is a line-by-line port of that stub, with the same ``double``
arithmetic (Python ``float`` is IEEE-754 binary64 like Java ``double``; every
operation is done in the same order) and the same tie-breaks:

``mode="hungarian"`` (default; stub ``solve()``, BipartiteMatcher.java:112-168)
    O(n^3) Hungarian algorithm (potentials + shortest augmenting path,
    e-maxx / Jonker-Volgenant row-by-row form) on ``cost = -weight``. Rows are
    inserted in index order; the column with the smallest slack is chosen,
    ties to the *lowest* column (strict ``<``); a column's predecessor row is
    replaced only on a strictly smaller slack (earliest row wins ties).
``mode="lexmin"`` (stub ``getMatchingLexMin()``, BipartiteMatcher.java:177-251)
    The lexicographically smallest optimal assignment vector, computed from the
    optimal duals (tight edges, ``eps = 1e-9 * max(1, max|w|)``) by alternating
    path rotations; independent of the solver.

Performance note: this is pure Python, O(n^3); a 200x200 problem takes on the
order of a second. When only the optimal *cost* matters (not which of several
optimal assignments is returned), ``scipy.optimize.linear_sum_assignment`` is a
much faster substitute; tests use it as an oracle for the total length. Because
path lengths are small integers, all intermediate values are integers far below
2**53, so the double arithmetic here is exact and platform independent.
"""
from __future__ import annotations

from typing import List, Sequence, Tuple

__all__ = ["BipartiteMatcher", "max_weight_matching", "min_cost_matching", "MODES"]

MODES = ("hungarian", "lexmin")
_INF = float("inf")


class BipartiteMatcher:
    """Same API as the Java stub: ``BipartiteMatcher(n)``, ``set_weight(i, j, w)``,
    ``get_matching(mode)``."""

    def __init__(self, n: int) -> None:
        self.reset(n)

    def reset(self, n: int) -> None:
        if n < 0:
            raise ValueError("n must be >= 0")
        self.n = n
        self.weights: List[List[float]] = [[0.0] * n for _ in range(n)]

    def set_weight(self, i: int, j: int, w: float) -> None:
        w = float(w)  # Java: setWeight(int, int, double) widens the int weight
        if w != w or w in (_INF, -_INF):
            raise ValueError("weight must be finite: %r" % w)
        self.weights[i][j] = w

    def get_weight(self, i: int, j: int) -> float:
        return self.weights[i][j]

    def get_matching(self, mode: str = "hungarian") -> List[int]:
        """``getMatching()``: ``m[i]`` = column matched to row ``i``."""
        if mode == "lexmin":
            return self._lexmin()
        if mode != "hungarian":
            raise ValueError("unknown tie-break mode %r (expected one of %s)" % (mode, MODES))
        return self._solve()[0]

    def get_matching_weight(self, m: Sequence[int]) -> float:
        s = 0.0
        for i in range(self.n):
            s += self.weights[i][m[i]]
        return s

    # ------------------------------------------------------------------
    def _solve(self) -> Tuple[List[int], List[float], List[float]]:
        """Stub ``solve()`` (BipartiteMatcher.java:112-168), 1-indexed arrays."""
        n = self.n
        # cost(i, j) = -weights[i][j]; row 0 / column 0 are dummies
        cost = [[0.0] * (n + 1)] + [[0.0] + [-w for w in row] for row in self.weights]
        u = [0.0] * (n + 1)
        v = [0.0] * (n + 1)
        p = [0] * (n + 1)  # p[j] = row matched to column j, 0 = free
        way = [0] * (n + 1)
        cols = range(1, n + 1)
        for i in range(1, n + 1):
            p[0] = i
            j0 = 0
            minv = [_INF] * (n + 1)
            used = [False] * (n + 1)
            while True:  # do { ... } while (p[j0] != 0)
                used[j0] = True
                i0 = p[j0]
                crow = cost[i0]
                ui0 = u[i0]
                delta = _INF
                j1 = -1
                for j in cols:
                    if not used[j]:
                        cur = crow[j] - ui0 - v[j]
                        if cur < minv[j]:  # strict: earliest row keeps ties
                            minv[j] = cur
                            way[j] = j0
                        if minv[j] < delta:  # strict: lowest column index wins ties
                            delta = minv[j]
                            j1 = j
                for j in range(n + 1):
                    if used[j]:
                        u[p[j]] += delta
                        v[j] -= delta
                    else:
                        minv[j] -= delta
                j0 = j1
                if p[j0] == 0:
                    break
            while True:  # do { ... } while (j0 != 0)
                j1 = way[j0]
                p[j0] = p[j1]
                j0 = j1
                if j0 == 0:
                    break
        match = [0] * n
        for j in range(1, n + 1):
            if p[j] != 0:
                match[p[j] - 1] = j - 1
        return match, u[1:], v[1:]

    def _lexmin(self) -> List[int]:
        """Stub ``getMatchingLexMin()`` (BipartiteMatcher.java:177-251)."""
        match, u, v = self._solve()
        n = self.n
        if n == 0:
            return match
        max_abs = 1.0
        for row in self.weights:
            for w in row:
                max_abs = max(max_abs, abs(w))
        eps = 1e-9 * max_abs
        w = self.weights
        tight = [[abs(-w[i][j] - u[i] - v[j]) <= eps for j in range(n)] for i in range(n)]

        row_to_col = list(match)
        col_to_row = [0] * n
        for i in range(n):
            col_to_row[row_to_col[i]] = i
        row_fixed = [False] * n
        col_fixed = [False] * n

        for i in range(n):
            for j in range(n):
                if not tight[i][j] or col_fixed[j]:
                    continue
                if row_to_col[i] == j:
                    break  # current choice is already the smallest feasible
                # Give column j to row i: the row r0 holding j must reach column
                # target = row_to_col[i] via an alternating path over unfixed rows.
                target = row_to_col[i]
                r0 = col_to_row[j]
                parent_row = [0] * n
                seen_row = [False] * n
                seen_row[r0] = True
                parent_row[r0] = -1
                end_row = -1
                queue = [r0]
                qh = 0
                while qh < len(queue) and end_row < 0:  # rows FIFO, columns ascending
                    x = queue[qh]
                    qh += 1
                    for c in range(n):
                        if not tight[x][c] or col_fixed[c] or c == j:
                            continue
                        if c == row_to_col[x]:
                            continue
                        if c == target:
                            end_row = x
                            break
                        y = col_to_row[c]
                        if y == i or row_fixed[y] or seen_row[y]:
                            continue
                        seen_row[y] = True
                        parent_row[y] = x
                        queue.append(y)
                if end_row < 0:
                    continue
                # rotate: end_row takes target; each parent takes its child's column
                x = end_row
                new_col = target
                while x != -1:
                    old = row_to_col[x]
                    row_to_col[x] = new_col
                    col_to_row[new_col] = x
                    new_col = old
                    x = parent_row[x]
                row_to_col[i] = j
                col_to_row[j] = i
                break
            row_fixed[i] = True
            col_fixed[row_to_col[i]] = True
        return row_to_col


def max_weight_matching(weights: Sequence[Sequence[float]], mode: str = "hungarian") -> List[int]:
    """Maximum-weight perfect matching of a square weight matrix (stub semantics)."""
    n = len(weights)
    bm = BipartiteMatcher(n)
    for i in range(n):
        if len(weights[i]) != n:
            raise ValueError("weight matrix must be square")
        for j in range(n):
            bm.set_weight(i, j, weights[i][j])
    return bm.get_matching(mode)


def min_cost_matching(lengths: Sequence[Sequence[int]], mode: str = "hungarian") -> List[int]:
    """The original call pattern: weights ``10000 - length`` (FormationControlSystem.java:3403-3410).

    Note: ``10000 - length`` is computed in Java ``int`` and then widened, so
    lengths >= 10000 give non-positive weights; the stub accepts them.
    """
    return max_weight_matching([[10000 - int(x) for x in row] for row in lengths], mode)
