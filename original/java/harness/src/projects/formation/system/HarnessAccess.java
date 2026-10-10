package projects.formation.system;

import geometry.drawable.DrawingContext;

import java.awt.geom.Point2D;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

/**
 * Golden-recorder helper (NOT part of the original code). It lives in the original package only
 * to reach package-private members of {@link Graph} ({@code rows}, {@code columns},
 * {@code idVertexMap}, {@code adjacencySetMap}, {@code dc}); it never changes the behaviour of the
 * original classes.
 */
public final class HarnessAccess {
	private HarnessAccess() {
	}

	/**
	 * Builds an arbitrary undirected graph with the original {@link Graph} API: vertex k (0-based)
	 * gets id k+1 and position (k, 0); each edge {a,b} is added as {@code addDirectedEdge(a,b)}
	 * then {@code addDirectedEdge(b,a)} in the given order (Graph.java:83-102). rows=1 and
	 * columns=n, so {@code getId(k, 0) == k+1} and {@code addStartAndEnd(k, 0, ...)} addresses
	 * vertex k.
	 */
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

	/** Ids of all vertices, ascending. */
	public static List<Integer> vertexIds(Graph g) {
		return new ArrayList<Integer>(new TreeMap<Integer, Vertex>(g.idVertexMap).keySet());
	}

	/** Adjacency as id -> neighbour ids in the Java iteration order of the HashSet; keys ascending. */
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

	public static DrawingContext dc(Graph g) {
		return g.dc;
	}
}
