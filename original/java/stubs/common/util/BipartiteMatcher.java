package common.util;

/**
 * RECONSTRUCTION (not the original) of the lost {@code common.util.BipartiteMatcher}.
 *
 * <p>The original library is not available. This API is inferred only from the
 * call sites in the reference code:
 * <ul>
 *   <li>src/projects/formation/system/FormationControlSystem.java:3403-3412 and 3482-3489</li>
 *   <li>src/projects/formation/distributed/schedule/system/FormationControlSystem.java:340-349</li>
 * </ul>
 * Those call sites do {@code new BipartiteMatcher(n)}, then
 * {@code setWeight(i, j, 10000 - pathLength)} for every (source i, target j), then
 * {@code int[] matching = getMatching()} and use {@code matching[i]} as the target
 * index assigned to source i. Since a shorter path receives a LARGER weight, the
 * matcher must compute a MAXIMUM-weight perfect matching (equivalently a
 * minimum-total-length assignment). The {@code 10000 -} offset suggests the
 * original required non-negative weights; this reconstruction accepts any finite
 * weights.
 *
 * <p>Algorithm: O(n^3) Hungarian algorithm (Kuhn-Munkres), in the standard
 * "potentials + successive shortest augmenting path" form (the e-maxx /
 * Jonker-Volgenant-style row-by-row variant), run on cost[i][j] = -weight[i][j].
 *
 * <p>TIE-BREAKING (when several assignments have the same optimal weight). Two
 * modes, selected by the system property {@code bipartite.tiebreak}:
 * <dl>
 *  <dt>{@code hungarian} (default)</dt>
 *  <dd>Whatever the following deterministic procedure returns. Rows are inserted
 *  one at a time in increasing row index 0..n-1. For each inserted row a
 *  Dijkstra-like search over columns is run; at each step the column with the
 *  smallest slack is selected, ties going to the LOWEST column index (strict
 *  {@code <} in a 0..n-1 scan); a column's predecessor row is only replaced on a
 *  strictly smaller slack (so the earliest-visited row wins ties). The augmenting
 *  path found this way is flipped. The result depends only on the weight matrix
 *  (and thus on the ORDER of sources/targets handed in by the caller).</dd>
 *  <dt>{@code lexmin}</dt>
 *  <dd>A canonical answer: among ALL maximum-weight perfect matchings, return
 *  the lexicographically smallest vector (matching[0], matching[1], ...). Computed
 *  by first running the default mode, then using the optimal dual potentials:
 *  an assignment is optimal iff it uses only tight (zero reduced cost) edges, so
 *  for row i = 0..n-1 we try columns in increasing order among tight edges and
 *  keep the first one for which an alternating-path rotation (over not-yet-fixed
 *  rows) yields a perfect tight matching. This is implementation independent and
 *  therefore easy to replicate in another language.</dd>
 * </dl>
 * Neither mode is guaranteed to coincide with the lost original on ties.
 *
 * <p>The REFERENCE CONFIGURATION (docs/DESIGN.md section 6) uses {@code hungarian}. Its exact
 * tie-break rules, restated as a normative spec for ports:
 * <ol>
 *  <li>minimise cost[i][j] = -weight[i][j] (the call sites pass 10000 - pathLength);</li>
 *  <li>rows are added one at a time in index order 0..n-1 (1-based internally, column 0 is the
 *      virtual start column);</li>
 *  <li>in each Dijkstra round, for every unused column j in ascending order: if the reduced cost
 *      through the current row is STRICTLY smaller than minv[j], update minv[j] and way[j];
 *      then j becomes the round's pick if minv[j] is STRICTLY smaller than the best so far
 *      (so the lowest column index wins ties, and an earlier row keeps a tied predecessor);</li>
 *  <li>potentials are updated by the picked delta; the round ends when a free column is picked;
 *      the augmenting path is then flipped along way[].</li>
 * </ol>
 * Verified against brute force (n &lt;= 7) and scipy's linear_sum_assignment (optimal weight)
 * during our analysis of the call sites; see original/java/README.md.
 */
public class BipartiteMatcher {

	public static final String TIEBREAK_PROPERTY = "bipartite.tiebreak";

	private int n;
	private double[][] weights;

	public BipartiteMatcher(int n) {
		reset(n);
	}

	public void reset(int n) {
		if (n < 0) throw new IllegalArgumentException("n must be >= 0");
		this.n = n;
		this.weights = new double[n][n];
	}

	public int getN() {
		return n;
	}

	public void setWeight(int i, int j, double w) {
		if (Double.isNaN(w) || Double.isInfinite(w)) {
			throw new IllegalArgumentException("weight must be finite: " + w);
		}
		weights[i][j] = w;
	}

	public double getWeight(int i, int j) {
		return weights[i][j];
	}

	/**
	 * @return array m with m[i] = column (target index) matched to row (source) i,
	 *         forming a maximum total weight perfect matching.
	 */
	public int[] getMatching() {
		String mode = System.getProperty(TIEBREAK_PROPERTY, "hungarian");
		if ("lexmin".equalsIgnoreCase(mode)) {
			return getMatchingLexMin();
		}
		if (!"hungarian".equalsIgnoreCase(mode)) {
			throw new IllegalArgumentException("unknown " + TIEBREAK_PROPERTY + "=" + mode);
		}
		return solve().match;
	}

	/** Total weight of a given matching (convenience for tests). */
	public double getMatchingWeight(int[] m) {
		double s = 0;
		for (int i = 0; i < n; i++) s += weights[i][m[i]];
		return s;
	}

	// ------------------------------------------------------------------
	// Hungarian algorithm, minimisation of cost = -weight, 1-indexed arrays.
	// ------------------------------------------------------------------
	private static final class Result {
		int[] match;   // row -> col (0-indexed)
		double[] u;    // row potentials (0-indexed)
		double[] v;    // col potentials (0-indexed)
	}

	private Result solve() {
		final double INF = Double.POSITIVE_INFINITY;
		double[] u = new double[n + 1];
		double[] v = new double[n + 1];
		int[] p = new int[n + 1];   // p[j] = row matched to column j (1-indexed), 0 = free
		int[] way = new int[n + 1];
		for (int i = 1; i <= n; i++) {
			p[0] = i;
			int j0 = 0;
			double[] minv = new double[n + 1];
			boolean[] used = new boolean[n + 1];
			java.util.Arrays.fill(minv, INF);
			do {
				used[j0] = true;
				int i0 = p[j0];
				double delta = INF;
				int j1 = -1;
				for (int j = 1; j <= n; j++) {
					if (!used[j]) {
						double cur = cost(i0 - 1, j - 1) - u[i0] - v[j];
						if (cur < minv[j]) {        // strict: earliest row keeps ties
							minv[j] = cur;
							way[j] = j0;
						}
						if (minv[j] < delta) {      // strict: lowest column index wins ties
							delta = minv[j];
							j1 = j;
						}
					}
				}
				for (int j = 0; j <= n; j++) {
					if (used[j]) {
						u[p[j]] += delta;
						v[j] -= delta;
					} else {
						minv[j] -= delta;
					}
				}
				j0 = j1;
			} while (p[j0] != 0);
			do {
				int j1 = way[j0];
				p[j0] = p[j1];
				j0 = j1;
			} while (j0 != 0);
		}
		Result r = new Result();
		r.match = new int[n];
		r.u = new double[n];
		r.v = new double[n];
		for (int j = 1; j <= n; j++) {
			if (p[j] != 0) r.match[p[j] - 1] = j - 1;
			r.v[j - 1] = v[j];
		}
		for (int i = 1; i <= n; i++) r.u[i - 1] = u[i];
		return r;
	}

	private double cost(int i, int j) {
		return -weights[i][j];
	}

	// ------------------------------------------------------------------
	// Canonical lexicographically smallest optimal matching.
	// ------------------------------------------------------------------
	private int[] getMatchingLexMin() {
		Result r = solve();
		if (n == 0) return r.match;
		double maxAbs = 1.0;
		for (int i = 0; i < n; i++)
			for (int j = 0; j < n; j++)
				maxAbs = Math.max(maxAbs, Math.abs(weights[i][j]));
		final double eps = 1e-9 * maxAbs;

		boolean[][] tight = new boolean[n][n];
		for (int i = 0; i < n; i++)
			for (int j = 0; j < n; j++)
				tight[i][j] = Math.abs(cost(i, j) - r.u[i] - r.v[j]) <= eps;

		int[] rowToCol = r.match.clone();
		int[] colToRow = new int[n];
		for (int i = 0; i < n; i++) colToRow[rowToCol[i]] = i;
		boolean[] rowFixed = new boolean[n];
		boolean[] colFixed = new boolean[n];

		for (int i = 0; i < n; i++) {
			for (int j = 0; j < n; j++) {
				if (!tight[i][j] || colFixed[j]) continue;
				if (rowToCol[i] == j) break; // current choice is already the smallest feasible
				// Try to give column j to row i: the row r currently holding j must
				// reach column c = rowToCol[i] via an alternating path over unfixed rows.
				int target = rowToCol[i];
				int r0 = colToRow[j];
				// parentRow[y] = x means: x will take the column currently held by y.
				int[] parentRow = new int[n];
				boolean[] seenRow = new boolean[n];
				seenRow[r0] = true;
				parentRow[r0] = -1;
				int endRow = -1;
				// BFS (deterministic order: rows FIFO, columns ascending)
				java.util.ArrayDeque<Integer> queue = new java.util.ArrayDeque<Integer>();
				queue.add(r0);
				while (!queue.isEmpty() && endRow < 0) {
					int x = queue.poll();
					for (int c = 0; c < n; c++) {
						if (!tight[x][c] || colFixed[c] || c == j) continue;
						if (c == rowToCol[x]) continue;
						if (c == target) {
							endRow = x;
							break;
						}
						int y = colToRow[c];
						if (y == i || rowFixed[y] || seenRow[y]) continue;
						seenRow[y] = true;
						parentRow[y] = x;
						queue.add(y);
					}
				}
				if (endRow < 0) continue;
				// Rotate: endRow takes target; walk back: each parent takes the column
				// held by its child.
				int x = endRow;
				int newCol = target;
				while (x != -1) {
					int old = rowToCol[x];
					rowToCol[x] = newCol;
					colToRow[newCol] = x;
					newCol = old;
					x = parentRow[x];
				}
				// newCol is now j (the column r0 released)
				rowToCol[i] = j;
				colToRow[j] = i;
				break;
			}
			rowFixed[i] = true;
			colFixed[rowToCol[i]] = true;
		}
		return rowToCol;
	}
}
