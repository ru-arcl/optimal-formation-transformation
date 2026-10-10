import java.awt.geom.Point2D;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.PrintStream;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import java.util.TreeSet;

import geometry.drawable.DrawingContext;

/**
 * Probe for optimal_formation/graph.py and bfs.py: drives the ORIGINAL Graph / BFS /
 * FormationControlSystem classes (both the centralized package projects.formation.system, "cs",
 * and the distributed one projects.formation.distributed.schedule.system, "ds") and prints
 * adjacency iteration orders, generated holes, generated start/goal sets and BFS paths.
 * Package-private members are read by reflection (classpath mode, no --add-opens needed for them).
 *
 * Needs the compiled original code + stubs on the classpath, and the reference JVM flags
 *   -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 --add-opens java.base/java.lang=ALL-UNNAMED
 *
 * stdin: one command per line, stdout: one JSON line per command.
 *   grid R C | generic R C | example | example2         Graph builders (cs)
 *   holes V R C PCT SEED                                createGeneric2DGridGraphWithHoles(R,C,PCT) (V = cs|ds)
 *   band R C SEED                                       createGeneric2DGridGraphWithHoles(R,C) (cs only)
 *   inst V R C N HOLES SEED APSP                        createGridSystem2 / ds createGridSystem set-up:
 *                                                       graph (HOLES=1: 20% holes), N x addRandomStartEnd;
 *                                                       APSP=1 also runs computeAllPairsShortestPaths
 *   dg ROOT T1,T2,.. OPS                                cs Graph built by OPS (comma list of e:a:b =
 *                                                       addDirectedEdge, d:a:b = decrementEdgeCount,
 *                                                       x:a = removeVertex), then BFS.bfsStopper and
 *                                                       BFS.bfsStopper2 from ROOT to the targets
 *   apsp S1,S2,.. T1,T2,.. OPS                          cs FormationControlSystem.computeAllPairsShortestPaths
 *                                                       on the Graph built by OPS
 * Every output carries "next": raw bits of the next Math.random() (checks the number of draws).
 */
public class GraphProbe {

	static final DrawingContext DC = new DrawingContext();

	public static void main(String[] args) throws Exception {
		PrintStream out = new PrintStream(new java.io.FileOutputStream(java.io.FileDescriptor.out), false, "UTF-8");
		BufferedReader br = new BufferedReader(new InputStreamReader(System.in, "UTF-8"));
		String line;
		while ((line = br.readLine()) != null) {
			line = line.trim();
			if (line.isEmpty()) continue;
			String r;
			try {
				r = run(line.split("\\s+"));
			} catch (Throwable t) {
				Throwable c = (t instanceof java.lang.reflect.InvocationTargetException) ? t.getCause() : t;
				r = "{\"error\":\"" + c.getClass().getName() + "\"}";
			}
			out.println(r);
		}
		out.flush();
	}

	static String run(String[] a) throws Exception {
		String cmd = a[0];
		StringBuilder sb = new StringBuilder("{\"cmd\":\"").append(String.join(" ", a)).append('"');
		if (cmd.equals("grid") || cmd.equals("generic") || cmd.equals("example") || cmd.equals("example2")) {
			projects.formation.system.Graph g;
			if (cmd.equals("grid")) g = projects.formation.system.Graph.create2DGridGraph(i(a[1]), i(a[2]), DC);
			else if (cmd.equals("generic")) g = projects.formation.system.Graph.createGeneric2DGridGraph(i(a[1]), i(a[2]), DC);
			else if (cmd.equals("example")) g = projects.formation.system.Graph.createExampleGeneric2DGridGraph(DC);
			else g = projects.formation.system.Graph.createExampleGeneric2DGridGraph2(DC);
			graphJson(sb, g);
		} else if (cmd.equals("holes")) {
			seedMathRandom(Long.parseLong(a[5]));
			Object g = a[1].equals("cs")
					? projects.formation.system.Graph.createGeneric2DGridGraphWithHoles(i(a[2]), i(a[3]), Double.parseDouble(a[4]), DC)
					: projects.formation.distributed.schedule.system.Graph.createGeneric2DGridGraphWithHoles(i(a[2]), i(a[3]), Double.parseDouble(a[4]), DC);
			graphJson(sb, g);
		} else if (cmd.equals("band")) {
			seedMathRandom(Long.parseLong(a[3]));
			graphJson(sb, projects.formation.system.Graph.createGeneric2DGridGraphWithHoles(i(a[1]), i(a[2]), DC));
		} else if (cmd.equals("inst")) {
			inst(sb, a[1].equals("cs"), i(a[2]), i(a[3]), i(a[4]), a[5].equals("1"), Long.parseLong(a[6]), a[7].equals("1"));
		} else if (cmd.equals("dg")) {
			dg(sb, i(a[1]), a[2], a.length > 3 ? a[3] : "");
		} else if (cmd.equals("apsp")) {
			apsp(sb, a[1], a[2], a.length > 3 ? a[3] : "");
		} else {
			throw new IllegalArgumentException(cmd);
		}
		sb.append(",\"next\":").append(Double.doubleToRawLongBits(Math.random()));
		return sb.append('}').toString();
	}

	static int i(String s) { return Integer.parseInt(s); }

	static void seedMathRandom(long seed) throws Exception {
		Class<?> holder = Class.forName("java.lang.Math$RandomNumberGeneratorHolder");
		Field f = holder.getDeclaredField("randomNumberGenerator");
		f.setAccessible(true);
		((Random) f.get(null)).setSeed(seed);
	}

	static Object field(Object o, String name) throws Exception {
		Field f = o.getClass().getDeclaredField(name);
		f.setAccessible(true);
		return f.get(o);
	}

	static int vid(Object v) throws Exception {
		return v.getClass().getField("id").getInt(v);
	}

	/** vertices (sorted ids) and adjacency (keys sorted; each set in iteration order). */
	@SuppressWarnings("unchecked")
	static void graphJson(StringBuilder sb, Object g) throws Exception {
		Map<Integer, Object> idVertexMap = (Map<Integer, Object>) field(g, "idVertexMap");
		Map<Integer, Set<Integer>> adj = (Map<Integer, Set<Integer>>) field(g, "adjacencySetMap");
		sb.append(",\"vertices\":").append(new TreeSet<Integer>(idVertexMap.keySet()).toString().replace(" ", ""));
		sb.append(",\"adj\":[");
		boolean first = true;
		for (Integer k : new TreeSet<Integer>(adj.keySet())) {
			if (!first) sb.append(',');
			first = false;
			sb.append('[').append(k).append(',').append(adj.get(k).toString().replace(" ", "")).append(']');
		}
		sb.append(']');
	}

	static String ids(Collection<?> vs) throws Exception {
		StringBuilder sb = new StringBuilder("[");
		boolean first = true;
		for (Object v : vs) {
			if (!first) sb.append(',');
			first = false;
			sb.append(vid(v));
		}
		return sb.append(']').toString();
	}

	@SuppressWarnings("unchecked")
	static void inst(StringBuilder sb, boolean cs, int rows, int cols, int n, boolean holes, long seed, boolean apsp)
			throws Exception {
		seedMathRandom(seed);
		Object fcs;
		Object graph;
		if (cs) {
			projects.formation.system.FormationControlSystem f = new projects.formation.system.FormationControlSystem(DC);
			f.reset();
			f.graph = holes ? projects.formation.system.Graph.createGeneric2DGridGraphWithHoles(rows, cols, 0.2, DC)
					: projects.formation.system.Graph.create2DGridGraph(rows, cols, DC);
			fcs = f;
			graph = f.graph;
		} else {
			projects.formation.distributed.schedule.system.FormationControlSystem f =
					new projects.formation.distributed.schedule.system.FormationControlSystem(DC);
			f.reset();
			f.graph = holes ? projects.formation.distributed.schedule.system.Graph.createGeneric2DGridGraphWithHoles(rows, cols, 0.2, DC)
					: projects.formation.distributed.schedule.system.Graph.create2DGridGraph(rows, cols, DC);
			fcs = f;
			graph = f.graph;
		}
		Method m = fcs.getClass().getDeclaredMethod("addRandomStartEnd", int.class, int.class);
		m.setAccessible(true);
		for (int k = 0; k < n; k++) m.invoke(fcs, rows, cols);
		Map<Integer, Object> idVertexMap = (Map<Integer, Object>) field(graph, "idVertexMap");
		sb.append(",\"vertices\":").append(new TreeSet<Integer>(idVertexMap.keySet()).toString().replace(" ", ""));
		Set<Object> ss = (Set<Object>) fcs.getClass().getField("startLocationSet").get(fcs);
		Set<Object> es = (Set<Object>) fcs.getClass().getField("endLocationSet").get(fcs);
		sb.append(",\"startSet\":").append(ids(ss)).append(",\"endSet\":").append(ids(es));
		Object[] sources, targets;
		if (!cs) {
			List<Object> sv = (List<Object>) field(fcs, "startVertexVector");
			List<Object> gv = (List<Object>) field(fcs, "goalVertexVector");
			sb.append(",\"starts\":").append(ids(sv)).append(",\"goals\":").append(ids(gv));
			sources = sv.toArray();
			targets = gv.toArray();
		} else {
			sources = ss.toArray();
			targets = es.toArray();
		}
		if (apsp) {
			Object[][] pss;
			if (cs) {
				projects.formation.system.Vertex[] s = Arrays.copyOf(sources, sources.length, projects.formation.system.Vertex[].class);
				projects.formation.system.Vertex[] t = Arrays.copyOf(targets, targets.length, projects.formation.system.Vertex[].class);
				pss = ((projects.formation.system.FormationControlSystem) fcs).computeAllPairsShortestPaths(s, t);
			} else {
				projects.formation.distributed.schedule.system.Vertex[] s = Arrays.copyOf(sources, sources.length, projects.formation.distributed.schedule.system.Vertex[].class);
				projects.formation.distributed.schedule.system.Vertex[] t = Arrays.copyOf(targets, targets.length, projects.formation.distributed.schedule.system.Vertex[].class);
				pss = ((projects.formation.distributed.schedule.system.FormationControlSystem) fcs).computeAllPairsShortestPaths(s, t);
			}
			sb.append(",\"pss\":[");
			for (int x = 0; x < pss.length; x++) {
				if (x > 0) sb.append(',');
				sb.append('[');
				for (int y = 0; y < pss[x].length; y++) {
					if (y > 0) sb.append(',');
					sb.append(ids((List<?>) pss[x][y].getClass().getField("vertexList").get(pss[x][y])));
				}
				sb.append(']');
			}
			sb.append(']');
		}
	}

	static projects.formation.system.Graph build(Map<Integer, projects.formation.system.Vertex> vs, String ops) {
		projects.formation.system.Graph g = new projects.formation.system.Graph(DC);
		if (!ops.isEmpty()) {
			for (String op : ops.split(",")) {
				String[] p = op.split(":");
				if (p[0].equals("e")) g.addDirectedEdge(v(vs, i(p[1])), v(vs, i(p[2])));
				else if (p[0].equals("d")) g.decrementEdgeCount(v(vs, i(p[1])), v(vs, i(p[2])));
				else if (p[0].equals("x")) g.removeVertex(v(vs, i(p[1])));
				else throw new IllegalArgumentException(op);
			}
		}
		return g;
	}

	static projects.formation.system.Vertex[] vlist(Map<Integer, projects.formation.system.Vertex> vs, String list) {
		List<projects.formation.system.Vertex> l = new ArrayList<projects.formation.system.Vertex>();
		for (String t : list.split(",")) l.add(v(vs, i(t)));
		return l.toArray(new projects.formation.system.Vertex[0]);
	}

	static void apsp(StringBuilder sb, String sources, String targets, String ops) throws Exception {
		Map<Integer, projects.formation.system.Vertex> vs = new HashMap<Integer, projects.formation.system.Vertex>();
		projects.formation.system.Graph g = build(vs, ops);
		projects.formation.system.FormationControlSystem f = new projects.formation.system.FormationControlSystem(DC);
		f.graph = g;
		projects.formation.system.Path[][] pss = f.computeAllPairsShortestPaths(vlist(vs, sources), vlist(vs, targets));
		sb.append(",\"pss\":[");
		for (int x = 0; x < pss.length; x++) {
			if (x > 0) sb.append(',');
			sb.append('[');
			for (int y = 0; y < pss[x].length; y++) {
				if (y > 0) sb.append(',');
				sb.append(pss[x][y] == null ? "null" : ids(pss[x][y].vertexList));
			}
			sb.append(']');
		}
		sb.append(']');
	}

	@SuppressWarnings("unchecked")
	static void dg(StringBuilder sb, int root, String targetList, String ops) throws Exception {
		Map<Integer, projects.formation.system.Vertex> vs = new HashMap<Integer, projects.formation.system.Vertex>();
		projects.formation.system.Graph g = build(vs, ops);
		graphJson(sb, g);
		projects.formation.system.Vertex[] targets = vlist(vs, targetList);
		projects.formation.system.Vertex r = v(vs, root);
		// bfsStopper, as addShortestPathFromGoal (FormationControlSystem.java:3363-3374)
		for (Object o : (Set<Object>) field(g, "vertices")) ((projects.formation.system.Vertex) o).parentId = -1;
		r.parentId = r.id;
		projects.formation.system.PathFinderWorker w = new projects.formation.system.PathFinderWorker(g, targets);
		projects.formation.system.BFS.bfsStopper(g, r, w);
		sb.append(",\"first\":[");
		boolean first = true;
		for (projects.formation.system.Path p : w.pathSet) {
			if (!first) sb.append(',');
			first = false;
			sb.append(ids(p.vertexList));
		}
		sb.append(']');
		// bfsStopper2 with stopSize = #targets (no zero-length pre-insertion)
		for (Object o : (Set<Object>) field(g, "vertices")) ((projects.formation.system.Vertex) o).parentId = -1;
		r.parentId = r.id;
		w = new projects.formation.system.PathFinderWorker(g, targets);
		projects.formation.system.BFS.bfsStopper2(g, r, w, targets.length);
		List<String> all = new ArrayList<String>();
		for (projects.formation.system.Path p : w.pathSet) all.add(ids(p.vertexList));
		java.util.Collections.sort(all);
		sb.append(",\"all\":[").append(String.join(",", all)).append(']');
	}

	static projects.formation.system.Vertex v(Map<Integer, projects.formation.system.Vertex> vs, int id) {
		projects.formation.system.Vertex v = vs.get(id);
		if (v == null) {
			v = new projects.formation.system.Vertex(new Point2D.Double(id, 0), 1, DC);
			v.id = id;
			vs.put(id, v);
		}
		return v;
	}
}
