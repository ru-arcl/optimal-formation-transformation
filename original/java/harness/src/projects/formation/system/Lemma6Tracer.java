package projects.formation.system;

import java.awt.geom.Point2D;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

/**
 * Golden-recorder helper (NOT part of the original code): a line-by-line shadow copy of
 * {@code FormationControlSystem.getUpdatedShortestPathSet} and its private helpers
 * ({@code addHead}, {@code reversePath}, {@code addShortestPathFromGoal},
 * {@code resetVertexParentId}; FormationControlSystem.java:3268-3374, 3469-3476) that additionally
 * records, per iteration (CDC'12 Lemma 6 / Sec. V-A):
 * <ul>
 *   <li>{@code sag}: the standalone-goal array {@code sag[]} in its HashSet iteration order
 *       (FormationControlSystem.java:3284-3293), as vertex ids;</li>
 *   <li>{@code branch}: {@code "zero"} when a standalone goal is still a valid source
 *       (0-length path, last put wins; :3296-3303) or {@code "bfs"} (head v0 + BFS; :3304-3309);</li>
 *   <li>{@code path}: the extracted path q_i (start to goal, after reversePath; :3322).</li>
 * </ul>
 * The recorder runs this copy on the same inputs right after the original method and asserts that
 * both produce the same vertex sequences, so the copy cannot silently drift from the original.
 * The only deliberate difference is the recording; collections, iteration and mutation order are
 * identical.
 */
public final class Lemma6Tracer {
	private Lemma6Tracer() {
	}

	public static final class Iteration {
		public int[] sag;
		public String branch;
		public int[] path;
	}

	public static final class Result {
		public final List<Iteration> iterations = new ArrayList<Iteration>();
		public Path[] output;
		public Throwable error;
	}

	public static Result trace(FormationControlSystem fcs, Path[] ps, Vertex[] sources, Vertex[] targets) {
		Result res = new Result();
		try {
			res.output = run(fcs, ps, sources, targets, res);
		} catch (Throwable t) {
			res.error = t;
		}
		return res;
	}

	private static int[] ids(Vertex[] vs) {
		int[] a = new int[vs.length];
		for (int k = 0; k < vs.length; k++) a[k] = vs[k].id;
		return a;
	}

	private static Path[] run(FormationControlSystem fcs, Path[] ps, Vertex[] sources, Vertex[] targets,
			Result res) {
		Graph dg = fcs.buildDirectedGraph(ps);
		Vertex head = new Vertex(new Point2D.Double(-1, -1), -1, fcs.graph.dc);
		List<Path> updatedPathList = new LinkedList<Path>();

		Set<Vertex> validSources = new HashSet<Vertex>();
		for (int i = 0; i < sources.length; i++) {
			validSources.add(sources[i]);
		}

		for (int i = 0; i < sources.length; i++) {
			Vertex[] ss = validSources.toArray(new Vertex[0]);

			Set<Vertex> standAloneGoals = new HashSet<Vertex>();
			for (int j = 0; j < targets.length; j++) {
				if (targets[j].count == 1) {
					standAloneGoals.add(targets[j]);
				}
			}

			Map<Integer, Path> lengthPathMap = new TreeMap<Integer, Path>();
			Vertex sag[] = standAloneGoals.toArray(new Vertex[0]);
			Iteration it = new Iteration();
			it.sag = ids(sag);
			res.iterations.add(it);

			for (int j = 0; j < sag.length; j++) {
				if (validSources.contains(sag[j])) {
					Path p = new Path();
					p.length = 0;
					p.addVertex(sag[j]);
					lengthPathMap.put(0, p);
				}
			}
			if (lengthPathMap.size() == 0) {
				it.branch = "bfs";
				addHead(dg, head, sag);
				addShortestPathFromGoal(lengthPathMap, head, ss, dg);
				dg.removeVertex(head);
			} else {
				it.branch = "zero";
			}
			Path sp = lengthPathMap.values().toArray(new Path[0])[0];

			Path rp = reversePath(sp);
			updatedPathList.add(rp);
			it.path = ids(rp.vertexList.toArray(new Vertex[0]));

			validSources.remove(rp.vertexList.get(0));
			Vertex[] vs = sp.vertexList.toArray(new Vertex[0]);
			for (int j = 0; j < vs.length; j++) {
				vs[j].count--;
				if (vs[j].count == 0) {
					dg.removeVertex(vs[j]);
				} else {
					if (j < vs.length - 1) {
						dg.decrementEdgeCount(vs[j], vs[j + 1]);
					}
				}
			}
		}
		return updatedPathList.toArray(new Path[0]);
	}

	private static void addHead(Graph g, Vertex v, Vertex[] connectTo) {
		g.addVertex(v);
		for (int i = 0; i < connectTo.length; i++) {
			g.addDirectedEdge(v, connectTo[i]);
		}
	}

	private static Path reversePath(Path p) {
		Path rp = new Path();
		rp.length = -1;
		Vertex vs[] = p.vertexList.toArray(new Vertex[0]);
		for (int i = 0; i < vs.length; i++) {
			rp.vertexList.add(0, vs[i]);
			rp.length++;
		}
		return rp;
	}

	private static void addShortestPathFromGoal(Map<Integer, Path> lengthPathMap, Vertex v, Vertex[] targets, Graph g) {
		resetVertexParentId(g);
		v.parentId = v.id;
		PathFinderWorker worker = new PathFinderWorker(g, targets);
		BFS.bfsStopper(g, v, worker);
		Path[] ps = worker.pathSet.toArray(new Path[0]);
		for (int i = 0; i < ps.length; i++) {
			ps[i].vertexList.remove(0);
			lengthPathMap.put(ps[i].length - 1, ps[i]);
		}
	}

	private static void resetVertexParentId(Graph g) {
		Vertex[] vs = g.vertices.toArray(new Vertex[0]);
		for (int i = 0; i < vs.length; i++) {
			vs[i].parentId = -1;
		}
	}
}
