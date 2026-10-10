package projects.formation.distributed.schedule.system;

import geometry.drawable.DrawingContext;

import java.awt.geom.Point2D;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

/**
 * Golden-recorder helper (NOT part of the original code) for the CDC'13 distributed-schedule
 * package. It lives in the original package only to read package-private members:
 * {@link Graph} internals and the per-step collections of {@link FormationControlSystem}
 * ({@code startVertexVector}, {@code goalVertexVector}, {@code forwardRequestMap},
 * {@code forwardMovableSet}, {@code checkedAgentSet}; FormationControlSystem.java:32-33, 203-205).
 * It never changes the behaviour of the original classes.
 */
public final class HarnessAccess {
	private HarnessAccess() {
	}

	/** Same construction as the centralized helper; see projects.formation.system.HarnessAccess. */
	public static Graph customGraph(int n, int[][] edges, DrawingContext dc) {
		Graph g = new Graph(dc);
		g.rows = 1;
		g.columns = n;
		Vertex[] vs = new Vertex[n];
		for (int k = 0; k < n; k++) {
			vs[k] = new Vertex(new Point2D.Double(k, 0), 1, dc);
			vs[k].id = k + 1;
			g.addVertex(vs[k]);
		}
		for (int[] e : edges) {
			g.addDirectedEdge(vs[e[0]], vs[e[1]]);
			g.addDirectedEdge(vs[e[1]], vs[e[0]]);
		}
		g.boundRect.width = n * 10;
		g.boundRect.height = 10;
		return g;
	}

	public static int rows(Graph g) {
		return g.rows;
	}

	public static int columns(Graph g) {
		return g.columns;
	}

	public static Vertex vertex(Graph g, int id) {
		return g.idVertexMap.get(id);
	}

	public static Vertex vertexAt(Graph g, int x, int y) {
		return g.idVertexMap.get(g.getId(x, y));
	}

	public static List<Integer> vertexIds(Graph g) {
		return new ArrayList<Integer>(new TreeMap<Integer, Vertex>(g.idVertexMap).keySet());
	}

	public static Map<Integer, int[]> adjacency(Graph g) {
		Map<Integer, int[]> m = new TreeMap<Integer, int[]>();
		for (Map.Entry<Integer, Set<Integer>> e : g.adjacencySetMap.entrySet()) {
			int[] a = new int[e.getValue().size()];
			int k = 0;
			for (Integer x : e.getValue()) a[k++] = x;
			m.put(e.getKey(), a);
		}
		return m;
	}

	public static Path newPath(List<Vertex> vertices) {
		Path p = new Path();
		for (Vertex v : vertices) p.addVertex(v);
		p.length = vertices.size() - 1;
		return p;
	}

	public static Vertex[] startVertexVector(FormationControlSystem fcs) {
		return fcs.startVertexVector.toArray(new Vertex[0]);
	}

	public static Vertex[] goalVertexVector(FormationControlSystem fcs) {
		return fcs.goalVertexVector.toArray(new Vertex[0]);
	}

	/** forwardRequestMap entries (occupant p, requester i) in HashMap iteration order. */
	public static List<int[]> forwardRequests(FormationControlSystem fcs) {
		List<int[]> l = new ArrayList<int[]>();
		for (Map.Entry<Integer, Integer> e : fcs.forwardRequestMap.entrySet()) {
			l.add(new int[] { e.getKey(), e.getValue() });
		}
		return l;
	}

	/** forwardMovableSet in HashSet iteration order (= the order of the backward phase). */
	public static int[] forwardMovable(FormationControlSystem fcs) {
		int[] a = new int[fcs.forwardMovableSet.size()];
		int k = 0;
		for (Integer x : fcs.forwardMovableSet) a[k++] = x;
		return a;
	}

	/** checkedAgentSet in HashSet iteration order. */
	public static int[] checkedAgents(FormationControlSystem fcs) {
		int[] a = new int[fcs.checkedAgentSet.size()];
		int k = 0;
		for (Integer x : fcs.checkedAgentSet) a[k++] = x;
		return a;
	}
}
