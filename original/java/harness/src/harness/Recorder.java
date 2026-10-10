package harness;

import java.awt.Graphics2D;
import java.awt.image.BufferedImage;
import java.io.OutputStream;
import java.io.PrintStream;
import java.lang.management.ManagementFactory;
import java.lang.reflect.Field;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

import javax.swing.JTextArea;

/**
 * Golden recorder: runs one request against the ORIGINAL Java code (src/, unmodified) and returns
 * a JSON-ready record. Shared by {@link Live} (one request per JVM, for differential tests) and
 * {@link RecordGoldens} (all scenarios of harness/scenarios.json).
 *
 * <p>The request format and the record format are documented in original/java/README.md and
 * tests/fixtures/golden/README.md. Positions, paths, start/goal orders etc. are vertex ids
 * (grid: id = y*cols + x + 1, x = column, y = row; custom graph: id = 1 + index in the request's
 * vertex list). Robot index semantics: central = Lemma-6 priority order (paths[] after
 * getUpdatedShortestPathSet); distributed = addStartAndEnd call order (agent index); legacy =
 * startLocationSet order used by planPaths.
 *
 * <p>Reference configuration (docs/DESIGN.md section 6): JDK 17, {@code -XX:hashCode=2}, the
 * reconstructed stubs, {@code bipartite.tiebreak=hungarian}; Math.random() is reseeded by
 * reflection when the request has a seed.
 */
public final class Recorder {
	private Recorder() {
	}

	public static final String FORMAT = "optimal-formation-golden/1";
	public static final String HARNESS_VERSION = "1";
	public static final int DEFAULT_MAX_STEPS = 10000;
	/** Stop when this many consecutive steps move nobody (cannot happen in the paper schedulers). */
	public static final int NO_PROGRESS_LIMIT = 50;
	/** Graphs up to this many vertices get their Java adjacency iteration order recorded. */
	public static final int ADJACENCY_RECORD_LIMIT = 100;
	/** Instances up to this many robots get their full distance matrix recorded. */
	public static final int DIST_RECORD_LIMIT = 12;

	static final PrintStream NULL_OUT = new PrintStream(new OutputStream() {
		@Override
		public void write(int b) {
		}

		@Override
		public void write(byte[] b, int off, int len) {
		}
	});

	/** Captures GlobalConstants.sysInfo.append(...) calls (the GUI's "Information Dump"). */
	@SuppressWarnings("serial")
	static final class LogArea extends JTextArea {
		final List<String> lines = new ArrayList<String>();

		@Override
		public void append(String str) {
			String s = str;
			while (s.endsWith("\n")) s = s.substring(0, s.length() - 1);
			lines.add(s);
		}

		List<String> drain() {
			List<String> l = new ArrayList<String>(lines);
			lines.clear();
			return l;
		}
	}

	/** Signals a problem with the request or with the harness itself (not with the original). */
	public static final class HarnessError extends RuntimeException {
		private static final long serialVersionUID = 1L;

		public HarnessError(String m) {
			super(m);
		}
	}

	// ------------------------------------------------------------------ entry point

	public static Map<String, Object> run(Map<String, Object> req) {
		Map<String, Object> rec = new LinkedHashMap<String, Object>();
		String variant = str(req, "variant", "central");
		String scheduler = str(req, "scheduler", variant.equals("distributed") ? "distributed" : "ordered_move");
		String tiebreak = str(req, "tiebreak", "hungarian");
		Long seed = req.get("seed") == null ? null : ((Number) req.get("seed")).longValue();

		rec.put("format", FORMAT);
		rec.put("meta", meta(req, variant, scheduler, tiebreak, seed));
		rec.put("request", req);

		System.setProperty("bipartite.tiebreak", tiebreak);
		if (seed != null) seedMathRandom(seed);

		PrintStream saved = System.out;
		System.setOut(NULL_OUT); // the original code prints a lot of debug chatter
		try {
			if (variant.equals("central")) {
				if (!scheduler.equals("ordered_move") && !scheduler.equals("legacy_greedy"))
					throw new HarnessError("central scheduler must be ordered_move or legacy_greedy: " + scheduler);
				new CentralRun(req, rec, scheduler, seed).run();
			} else if (variant.equals("distributed")) {
				if (!scheduler.equals("distributed"))
					throw new HarnessError("distributed scheduler must be 'distributed': " + scheduler);
				new DistributedRun(req, rec, seed).run();
			} else {
				throw new HarnessError("unknown variant " + variant);
			}
		} finally {
			System.setOut(saved);
		}
		return rec;
	}

	static Map<String, Object> meta(Map<String, Object> req, String variant, String scheduler, String tiebreak,
			Long seed) {
		Map<String, Object> m = new LinkedHashMap<String, Object>();
		m.put("name", req.get("name"));
		m.put("variant", variant);
		m.put("scheduler", scheduler);
		m.put("tiebreak", tiebreak);
		m.put("seed", seed);
		m.put("java_version", System.getProperty("java.version"));
		m.put("java_vendor", System.getProperty("java.vendor"));
		m.put("java_vm_version", System.getProperty("java.vm.version"));
		m.put("jvm_flags", jvmFlags());
		boolean constHash = identityHashIsConstant();
		m.put("identity_hash_constant", constHash);
		String v = System.getProperty("java.version");
		m.put("reference_jvm", constHash && v != null && (v.equals("17") || v.startsWith("17.")));
		m.put("harness_version", HARNESS_VERSION);
		return m;
	}

	/** JVM input arguments that can influence the run (no paths: -cp is not an input argument). */
	static List<Object> jvmFlags() {
		List<Object> l = new ArrayList<Object>();
		for (String a : ManagementFactory.getRuntimeMXBean().getInputArguments()) {
			if (a.startsWith("-Dsun.") || a.startsWith("-Djava.class.path")) continue;
			l.add(a);
		}
		return l;
	}

	/** True under -XX:hashCode=2 (every identity hash is 1). */
	static boolean identityHashIsConstant() {
		for (int k = 0; k < 4; k++) {
			if (System.identityHashCode(new Object()) != 1) return false;
		}
		return true;
	}

	/**
	 * Math.random() draws from the private static java.util.Random
	 * java.lang.Math$RandomNumberGeneratorHolder.randomNumberGenerator; re-seeding it makes every
	 * Math.random() call in the original reproducible (equivalent to new java.util.Random(seed)).
	 * Needs --add-opens java.base/java.lang=ALL-UNNAMED.
	 */
	static void seedMathRandom(long seed) {
		try {
			Class<?> holder = Class.forName("java.lang.Math$RandomNumberGeneratorHolder");
			Field f = holder.getDeclaredField("randomNumberGenerator");
			f.setAccessible(true);
			((Random) f.get(null)).setSeed(seed);
		} catch (Exception e) {
			throw new HarnessError("cannot reseed Math.random() (run with --add-opens "
					+ "java.base/java.lang=ALL-UNNAMED): " + e);
		}
	}

	static Graphics2D graphics() {
		return new BufferedImage(1, 1, BufferedImage.TYPE_INT_RGB).createGraphics();
	}

	// ------------------------------------------------------------------ request helpers

	static String str(Map<String, Object> m, String k, String def) {
		Object v = m.get(k);
		return v == null ? def : v.toString();
	}

	static int integer(Map<String, Object> m, String k, int def) {
		Object v = m.get(k);
		return v == null ? def : ((Number) v).intValue();
	}

	static boolean bool(Map<String, Object> m, String k, boolean def) {
		Object v = m.get(k);
		return v == null ? def : (Boolean) v;
	}

	@SuppressWarnings("unchecked")
	static Map<String, Object> map(Map<String, Object> m, String k) {
		return (Map<String, Object>) m.get(k);
	}

	@SuppressWarnings("unchecked")
	static List<Object> list(Object o) {
		return (List<Object>) o;
	}

	static int[] ints(Object o) {
		List<Object> l = list(o);
		int[] a = new int[l.size()];
		for (int k = 0; k < a.length; k++) a[k] = ((Number) l.get(k)).intValue();
		return a;
	}

	/** Custom graph: vertex name (String.valueOf of the JSON value) -> 0-based index. */
	static Map<String, Integer> nameIndex(List<Object> vertices) {
		Map<String, Integer> m = new HashMap<String, Integer>();
		for (int k = 0; k < vertices.size(); k++) {
			String key = String.valueOf(vertices.get(k));
			if (m.put(key, k) != null) throw new HarnessError("duplicate vertex " + key);
		}
		return m;
	}

	static int idx(Map<String, Integer> names, Object v) {
		Integer k = names.get(String.valueOf(v));
		if (k == null) throw new HarnessError("unknown vertex " + v);
		return k;
	}

	static int[][] customEdges(Map<String, Object> g, Map<String, Integer> names) {
		List<Object> es = list(g.get("edges"));
		int[][] a = new int[es.size()][];
		for (int k = 0; k < a.length; k++) {
			List<Object> e = list(es.get(k));
			a[k] = new int[] { idx(names, e.get(0)), idx(names, e.get(1)) };
		}
		return a;
	}

	// ------------------------------------------------------------------ hole-generator shadows

	/**
	 * Replays Graph.createGeneric2DGridGraphWithHoles(rows, cols, pct, dc)
	 * (system/Graph.java:381-397, identical in the distributed copy) with a java.util.Random(seed)
	 * to recover the removal ORDER (the original only leaves the final vertex set). The caller
	 * checks that the replay removed exactly the vertices the original removed.
	 *
	 * @return {removed ids in removal order, number of attempts}
	 */
	static Object[] shadowPctHoles(long seed, int rows, int cols, double pct) {
		Random r = new Random(seed);
		projects.formation.system.Graph g = projects.formation.system.Graph.create2DGridGraph(rows, cols,
				new geometry.drawable.DrawingContext());
		List<Integer> order = new ArrayList<Integer>();
		int attempts = 0;
		int verticesToRemove = (int) (rows * cols * pct);
		while (verticesToRemove > 0) {
			attempts++;
			int yToRemove = (int) (r.nextDouble() * rows);
			int xToRemove = (int) (r.nextDouble() * cols);
			int vId = g.getId(xToRemove, yToRemove);
			if (projects.formation.system.HarnessAccess.vertex(g, vId) != null) {
				if (g.isConnectedWithoutVertex(vId)) {
					g.removeVertex(yToRemove, xToRemove);
					order.add(vId);
					verticesToRemove--;
				}
			}
		}
		return new Object[] { order, attempts };
	}

	/** Same for the city-map band generator Graph.createGeneric2DGridGraphWithHoles(rows, cols, dc) (Graph.java:407-432). */
	static Object[] shadowBandHoles(long seed, int rows, int cols) {
		Random r = new Random(seed);
		projects.formation.system.Graph g = projects.formation.system.Graph.create2DGridGraph(rows, cols,
				new geometry.drawable.DrawingContext());
		List<Integer> order = new ArrayList<Integer>();
		int obs = 60;
		while (obs-- > 0) {
			int yToRemove = 12 + (int) (r.nextDouble() * 5);
			int xToRemove = (int) (r.nextDouble() * 72);
			int vId = g.getId(xToRemove, yToRemove);
			if (projects.formation.system.HarnessAccess.vertex(g, vId) != null) {
				if (g.isConnectedWithoutVertex(vId)) {
					g.removeVertex(yToRemove, xToRemove);
					order.add(vId);
				}
			}
		}
		return new Object[] { order, 60 };
	}

	// ------------------------------------------------------------------ graph record

	/**
	 * Builds the "graph" record. Grid: rows, cols, removed cells [x,y] sorted by id (cells of the
	 * rows x cols rectangle that are not vertices). Custom: the request's vertex names and edges.
	 */
	static Map<String, Object> graphRecord(Map<String, Object> customSpec, int rows, int cols, List<Integer> vertexIds,
			Map<Integer, int[]> adjacency) {
		Map<String, Object> g = new LinkedHashMap<String, Object>();
		if (customSpec != null) {
			g.put("kind", "custom");
			g.put("vertices", customSpec.get("vertices"));
			g.put("edges", customSpec.get("edges"));
			g.put("id_rule", "id = 1 + index in vertices; edges added in order as a->b then b->a");
		} else {
			g.put("kind", "grid");
			g.put("rows", rows);
			g.put("cols", cols);
			boolean[] present = new boolean[rows * cols + 2];
			for (int id : vertexIds) if (id >= 1 && id <= rows * cols) present[id] = true;
			List<Object> removed = new ArrayList<Object>();
			for (int id = 1; id <= rows * cols; id++) {
				if (!present[id]) removed.add(xy(id, cols));
			}
			g.put("removed", removed);
		}
		g.put("num_vertices", vertexIds.size());
		if (vertexIds.size() <= ADJACENCY_RECORD_LIMIT) {
			List<Object> adj = new ArrayList<Object>();
			for (Map.Entry<Integer, int[]> e : adjacency.entrySet()) {
				List<Object> row = new ArrayList<Object>();
				row.add(e.getKey());
				row.add(e.getValue());
				adj.add(row);
			}
			g.put("adjacency", adj);
		}
		return g;
	}

	static int[] xy(int id, int cols) {
		return new int[] { (id - 1) % cols, (id - 1) / cols };
	}

	static void addRemovalOrder(Map<String, Object> graphRec, Object[] shadow, int cols, List<Integer> vertexIds,
			int rows) {
		@SuppressWarnings("unchecked")
		List<Integer> order = (List<Integer>) shadow[0];
		List<Object> o = new ArrayList<Object>();
		boolean[] removed = new boolean[rows * cols + 2];
		for (int id : order) {
			o.add(xy(id, cols));
			removed[id] = true;
		}
		boolean ok = true;
		boolean[] present = new boolean[rows * cols + 2];
		for (int id : vertexIds) present[id] = true;
		for (int id = 1; id <= rows * cols; id++) if (present[id] == removed[id]) ok = false;
		graphRec.put("removed_order", o);
		graphRec.put("hole_attempts", shadow[1]);
		graphRec.put("removed_order_verified", ok);
		if (!ok) throw new HarnessError("hole-generator replay does not match the original graph");
	}

	// ------------------------------------------------------------------ plan record

	static Map<String, Object> planRecord(int[] s, int[] t, int[][][] pss, int[][] matched, int[] matching,
			boolean checksumOnly) {
		Map<String, Object> p = new LinkedHashMap<String, Object>();
		p.put("S", s);
		p.put("T", t);
		if (pss != null) {
			int[][] dist = new int[pss.length][];
			for (int i = 0; i < pss.length; i++) {
				dist[i] = new int[pss[i].length];
				for (int j = 0; j < pss[i].length; j++) dist[i][j] = pss[i][j] == null ? -1 : pss[i][j].length - 1;
			}
			p.put("dist_sha256", Json.sha256(dist));
			p.put("pss_sha256", Json.sha256(pss));
			if (dist.length <= DIST_RECORD_LIMIT) p.put("dist", dist);
		}
		if (matched != null) {
			p.put("matching", matching);
			if (checksumOnly) p.put("matched_paths_sha256", Json.sha256(matched));
			else p.put("matched_paths", matched);
			p.put("total_length", totalLength(matched));
			p.put("ell_matched", maxLength(matched));
		}
		return p;
	}

	static int totalLength(int[][] paths) {
		int s = 0;
		for (int[] p : paths) if (p != null) s += p.length - 1;
		return s;
	}

	static int maxLength(int[][] paths) {
		int m = 0;
		for (int[] p : paths) if (p != null) m = Math.max(m, p.length - 1);
		return m;
	}

	// ------------------------------------------------------------------ exception record

	static Map<String, Object> exceptionRecord(Throwable t, String phase, Integer step) {
		Map<String, Object> e = new LinkedHashMap<String, Object>();
		e.put("class", t.getClass().getName());
		e.put("message", t.getMessage());
		e.put("phase", phase);
		e.put("step", step);
		List<Object> at = new ArrayList<Object>();
		for (StackTraceElement f : t.getStackTrace()) {
			String c = f.getClassName();
			boolean original = (c.startsWith("projects.formation.") && !c.endsWith(".HarnessAccess")
					&& !c.endsWith(".Lemma6Tracer")) || c.startsWith("common.util.");
			if (!original) continue;
			at.add(c + "." + f.getMethodName() + ":" + f.getLineNumber());
			if (at.size() >= 8) break;
		}
		e.put("at", at);
		return e;
	}

	// ------------------------------------------------------------------ steps, checks, metrics

	/**
	 * Collision checks on the recorded positions: meets (two robots on one vertex at the end of a
	 * step; [t, first robot, other robot, vertex]), head-on swaps across one edge ([t, i, j]) and
	 * moves between non-adjacent vertices ([t, robot, from, to]).
	 */
	static Map<String, Object> checks(List<int[]> steps, Map<Integer, int[]> adjacency) {
		List<Object> meets = new ArrayList<Object>();
		List<Object> headOn = new ArrayList<Object>();
		List<Object> nonUnit = new ArrayList<Object>();
		for (int t = 0; t < steps.size(); t++) {
			int[] pos = steps.get(t);
			Map<Integer, Integer> occ = new HashMap<Integer, Integer>();
			for (int i = 0; i < pos.length; i++) {
				Integer o = occ.get(pos[i]);
				if (o != null) meets.add(new int[] { t, o, i, pos[i] });
				else occ.put(pos[i], i);
			}
			if (t == 0) continue;
			int[] prev = steps.get(t - 1);
			Map<Long, Integer> moves = new HashMap<Long, Integer>();
			for (int i = 0; i < pos.length; i++) {
				if (prev[i] == pos[i]) continue;
				int[] nb = adjacency.get(prev[i]);
				boolean adj = false;
				if (nb != null) for (int x : nb) if (x == pos[i]) adj = true;
				if (!adj) nonUnit.add(new int[] { t, i, prev[i], pos[i] });
				moves.put(((long) prev[i] << 32) | (pos[i] & 0xffffffffL), i);
			}
			for (int i = 0; i < pos.length; i++) {
				if (prev[i] == pos[i]) continue;
				Integer j = moves.get(((long) pos[i] << 32) | (prev[i] & 0xffffffffL));
				if (j != null && i < j) headOn.add(new int[] { t, i, j });
			}
		}
		Map<String, Object> c = new LinkedHashMap<String, Object>();
		c.put("meets", meets);
		c.put("head_on", headOn);
		c.put("non_unit", nonUnit);
		return c;
	}

	/** max over s in S, t in T of the BFS distance (CDC'12 eq. (1)); -1 if some pair is disconnected. */
	static int ell(int[] starts, int[] goals, Map<Integer, int[]> adjacency) {
		int best = 0;
		for (int s : starts) {
			Map<Integer, Integer> d = new HashMap<Integer, Integer>();
			ArrayDeque<Integer> q = new ArrayDeque<Integer>();
			d.put(s, 0);
			q.add(s);
			while (!q.isEmpty()) {
				int v = q.poll();
				int[] nb = adjacency.get(v);
				if (nb == null) continue;
				for (int w : nb) {
					if (!d.containsKey(w)) {
						d.put(w, d.get(v) + 1);
						q.add(w);
					}
				}
			}
			for (int g : goals) {
				Integer x = d.get(g);
				if (x == null) return -1;
				best = Math.max(best, x);
			}
		}
		return best;
	}

	static Map<String, Object> metrics(List<int[]> steps, int[][] schedulePaths, int fcsMoves, int[] starts,
			int[] goals, Map<Integer, int[]> adjacency, Map<String, Object> checks, String terminated,
			Integer ellMatched) {
		Map<String, Object> m = new LinkedHashMap<String, Object>();
		int n = steps.isEmpty() ? 0 : steps.get(0).length;
		int makespan = 0, unit = 0;
		for (int t = 1; t < steps.size(); t++) {
			int[] a = steps.get(t - 1), b = steps.get(t);
			boolean moved = false;
			for (int i = 0; i < n; i++) {
				if (a[i] != b[i]) {
					moved = true;
					unit++;
				}
			}
			if (moved) makespan = t;
		}
		m.put("n", n);
		m.put("terminated", terminated);
		m.put("steps_executed", Math.max(0, steps.size() - 1));
		m.put("makespan", makespan);
		m.put("fcs_moves", fcsMoves);
		m.put("total_unit_moves", unit);
		int total = schedulePaths == null ? -1 : totalLength(schedulePaths);
		m.put("total_length", schedulePaths == null ? null : total);
		int l = ell(starts, goals, adjacency);
		m.put("ell", l < 0 ? null : l);
		m.put("n_plus_ell_minus_1", l < 0 ? null : n + l - 1);
		m.put("ell_matched", ellMatched);
		m.put("within_bound", l < 0 || !"done".equals(terminated) ? null : makespan <= n + l - 1);
		m.put("distance_optimal_execution", schedulePaths == null || !"done".equals(terminated) ? null
				: unit == total);
		m.put("meets", ((List<?>) checks.get("meets")).size());
		m.put("head_on", ((List<?>) checks.get("head_on")).size());
		m.put("non_unit", ((List<?>) checks.get("non_unit")).size());
		return m;
	}

	static List<Object> intRows(List<int[]> rows) {
		return new ArrayList<Object>(rows);
	}

	static int[] column(List<int[]> pairs, int k) {
		int[] a = new int[pairs.size()];
		for (int i = 0; i < a.length; i++) a[i] = pairs.get(i)[k];
		return a;
	}

	static boolean sameInts(int[] a, int[] b) {
		return Arrays.equals(a, b);
	}
}
