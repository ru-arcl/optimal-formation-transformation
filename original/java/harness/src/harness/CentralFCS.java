package harness;

import java.util.ArrayList;
import java.util.List;

import geometry.drawable.DrawingContext;
import projects.formation.system.FormationControlSystem;
import projects.formation.system.Lemma6Tracer;
import projects.formation.system.Path;
import projects.formation.system.Vertex;

/**
 * Recording subclass of the CDC'12 (centralized) {@link FormationControlSystem}.
 *
 * <p>It overrides only public methods, and every override calls {@code super} with unchanged
 * arguments, so the original behaviour (including exceptions) is preserved; the overrides just
 * snapshot what flows through them (as vertex ids, immediately, because the original mutates path
 * objects later):
 * <ul>
 *   <li>{@code addStartAndEnd} (FormationControlSystem.java:2818-2849): every attempt and whether it
 *       was accepted. It is reached virtually from {@code addRandomStartEnd} (:2811-2816) and from
 *       every {@code do*} map method, so random and hard-coded instances are both captured in call
 *       order;</li>
 *   <li>{@code getShortestPathSet} (:3399-3416): the source/target arrays in the order fed to the
 *       matcher (HashSet order) and the matched paths (CDC'12 Algorithm 1 line 4);</li>
 *   <li>{@code computeAllPairsShortestPaths} (:3418-3444): all BFS paths (Algorithm 1 lines 1-3);</li>
 *   <li>{@code getUpdatedShortestPathSet} (:3268-3344, Lemma 6): inputs and output, plus a trace
 *       from {@link Lemma6Tracer} run on the same inputs and checked against the output.</li>
 * </ul>
 */
public class CentralFCS extends FormationControlSystem {

	/** Which overridden method is currently executing ("setup" outside all of them). */
	String phase = "setup";

	final List<int[]> accepted = new ArrayList<int[]>();
	final List<int[]> acceptedCoords = new ArrayList<int[]>();
	final List<int[]> rejected = new ArrayList<int[]>();

	int[] sOrder, tOrder;
	int[][][] pss;          // pss[i][j] = BFS path S[i] -> T[j] as ids (null if missing)
	int[][] matched;        // Algorithm 1 output (S order)
	int[] matching;
	int matcherCalls = 0;

	int[] lemmaS, lemmaT;
	int[][] lemmaInput;
	int[][] lemmaOutput;
	Lemma6Tracer.Result lemmaTrace;
	String lemmaTraceMismatch;
	int lemmaCalls = 0;

	public CentralFCS(DrawingContext dc) {
		super(dc);
	}

	void clearCapture() {
		phase = "setup";
		accepted.clear();
		acceptedCoords.clear();
		rejected.clear();
		sOrder = tOrder = null;
		pss = null;
		matched = null;
		matching = null;
		matcherCalls = 0;
		lemmaS = lemmaT = null;
		lemmaInput = lemmaOutput = null;
		lemmaTrace = null;
		lemmaTraceMismatch = null;
		lemmaCalls = 0;
	}

	static int[] ids(Vertex[] vs) {
		int[] a = new int[vs.length];
		for (int k = 0; k < vs.length; k++) a[k] = vs[k] == null ? -1 : vs[k].id;
		return a;
	}

	static int[] ids(Path p) {
		if (p == null) return null;
		int[] a = new int[p.vertexList.size()];
		for (int k = 0; k < a.length; k++) {
			Vertex v = p.vertexList.get(k);
			a[k] = v == null ? -1 : v.id;
		}
		return a;
	}

	static int[][] ids(Path[] ps) {
		int[][] a = new int[ps.length][];
		for (int k = 0; k < ps.length; k++) a[k] = ids(ps[k]);
		return a;
	}

	@Override
	public boolean addStartAndEnd(int sx, int sy, int ex, int ey) {
		boolean ok = super.addStartAndEnd(sx, sy, ex, ey);
		if (ok) {
			accepted.add(new int[] { graph.getId(sx, sy), graph.getId(ex, ey) });
			acceptedCoords.add(new int[] { sx, sy, ex, ey });
		} else {
			rejected.add(new int[] { sx, sy, ex, ey });
		}
		return ok;
	}

	@Override
	public Path[][] computeAllPairsShortestPaths(Vertex[] sources, Vertex[] targets) {
		Path[][] r = super.computeAllPairsShortestPaths(sources, targets);
		pss = new int[r.length][][];
		for (int i = 0; i < r.length; i++) {
			pss[i] = new int[r[i].length][];
			for (int j = 0; j < r[i].length; j++) pss[i][j] = ids(r[i][j]);
		}
		return r;
	}

	@Override
	public Path[] getShortestPathSet(Vertex[] sources, Vertex[] targets) {
		matcherCalls++;
		sOrder = ids(sources);
		tOrder = ids(targets);
		String saved = phase;
		phase = "plan";
		Path[] r = super.getShortestPathSet(sources, targets);
		phase = saved;
		matched = ids(r);
		// paths[i] = pss[i][matching[i]] and pss[i][j] ends at targets[j]
		// (FormationControlSystem.java:3410-3412, 3438-3441).
		matching = new int[r.length];
		for (int i = 0; i < r.length; i++) {
			Vertex last = r[i].vertexList.get(r[i].vertexList.size() - 1);
			matching[i] = -1;
			for (int j = 0; j < targets.length; j++) if (targets[j] == last) matching[i] = j;
		}
		return r;
	}

	@Override
	public Path[] getUpdatedShortestPathSet(Path[] ps, Vertex[] sources, Vertex[] targets) {
		lemmaCalls++;
		lemmaS = ids(sources);
		lemmaT = ids(targets);
		lemmaInput = ids(ps);
		String saved = phase;
		phase = "lemma6";
		Path[] r;
		try {
			r = super.getUpdatedShortestPathSet(ps, sources, targets);
		} catch (RuntimeException e) {
			// Trace up to the failure point, then let the original exception propagate.
			lemmaTrace = Lemma6Tracer.trace(this, ps, sources, targets);
			throw e;
		}
		phase = saved;
		lemmaOutput = ids(r);
		lemmaTrace = Lemma6Tracer.trace(this, ps, sources, targets);
		if (lemmaTrace.error != null) {
			lemmaTraceMismatch = "tracer threw " + lemmaTrace.error;
		} else if (lemmaTrace.output.length != r.length) {
			lemmaTraceMismatch = "tracer output length differs";
		} else {
			for (int i = 0; i < r.length; i++) {
				if (!r[i].vertexList.equals(lemmaTrace.output[i].vertexList)) {
					lemmaTraceMismatch = "tracer path " + i + " differs";
					break;
				}
			}
		}
		return r;
	}
}
