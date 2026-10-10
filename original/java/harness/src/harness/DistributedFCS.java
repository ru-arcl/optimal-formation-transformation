package harness;

import java.util.ArrayList;
import java.util.List;

import geometry.drawable.DrawingContext;
import projects.formation.distributed.schedule.system.FormationControlSystem;
import projects.formation.distributed.schedule.system.Path;
import projects.formation.distributed.schedule.system.Vertex;

/**
 * Recording subclass of the CDC'13 distributed-schedule {@link FormationControlSystem}
 * (projects.formation.distributed.schedule.system). Same contract as {@link CentralFCS}: public
 * overrides that call {@code super} unchanged and snapshot ids:
 * <ul>
 *   <li>{@code addStartAndEnd} (FormationControlSystem.java:125-152), reached virtually from
 *       {@code addRandomStartEnd} (:118-123);</li>
 *   <li>{@code getShortestPathSet} (:336-353) and {@code computeAllPairsShortestPaths} (:355-381).</li>
 * </ul>
 */
public class DistributedFCS extends FormationControlSystem {

	String phase = "setup";

	final List<int[]> accepted = new ArrayList<int[]>();
	final List<int[]> acceptedCoords = new ArrayList<int[]>();
	final List<int[]> rejected = new ArrayList<int[]>();

	int[] sOrder, tOrder;
	int[][][] pss;
	int[][] matched;
	int[] matching;
	int matcherCalls = 0;

	public DistributedFCS(DrawingContext dc) {
		super(dc);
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
		matching = new int[r.length];
		for (int i = 0; i < r.length; i++) {
			Vertex last = r[i].vertexList.get(r[i].vertexList.size() - 1);
			matching[i] = -1;
			for (int j = 0; j < targets.length; j++) if (targets[j] == last) matching[i] = j;
		}
		return r;
	}
}
