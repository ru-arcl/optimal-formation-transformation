package harness;

import java.awt.Graphics2D;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import geometry.drawable.DrawingContext;
import projects.formation.distributed.schedule.system.GlobalConstants;
import projects.formation.distributed.schedule.system.Graph;
import projects.formation.distributed.schedule.system.HarnessAccess;
import projects.formation.distributed.schedule.system.Path;
import projects.formation.distributed.schedule.system.Vertex;

/**
 * One request against the CDC'13 distributed-schedule code
 * (package projects.formation.distributed.schedule.system).
 *
 * <p>Setup: builder {@code createGridSystem} (FormationControlSystem.java:67-87, the GUI "Launch
 * simulation" button, distributed/schedule/ui/SimuWindow.java:27), or the generic pipeline, which
 * repeats the body of createGridSystem on a given graph: {@code reset()}, graph, addStartAndEnd per
 * pair, {@code startVertices = startVertexVector}, {@code goalVertexMap[i] = goalVertexVector[i]},
 * {@code paths = getShortestPathSet(startVertices, goalVertexMap.values())} (:76-86); or an injected
 * path set Q ({@code paths = Q}, agent i = Q[i]).
 *
 * <p>Execution: {@code runSimulation(g)} per GUI frame (:46-65). Tick 1 only calls
 * updateStartAndGoals (no motion); every later tick is {@code moves++; distributedSchedule()}, one
 * time step (Schedule 12: forward phase :206-213, 233-302, backward phase :215-231). After each step
 * the recorder reads forwardRequestMap / forwardMovableSet (package-private) and the sysInfo lines.
 */
final class DistributedRun {
	final Map<String, Object> req;
	final Map<String, Object> rec;
	final Long seed;
	final boolean checksumOnly;
	final int maxSteps;
	final int idleLimit;
	final DistributedFCS fcs = new DistributedFCS(new DrawingContext());
	final Recorder.LogArea log = new Recorder.LogArea();
	Map<String, Object> customSpec = null;
	Map<String, Integer> names = null;
	Object[] holeShadow = null;

	DistributedRun(Map<String, Object> req, Map<String, Object> rec, Long seed) {
		this.req = req;
		this.rec = rec;
		this.seed = seed;
		this.checksumOnly = "checksum".equals(Recorder.str(req, "detail", "full"));
		this.maxSteps = Recorder.integer(req, "max_steps", Recorder.DEFAULT_MAX_STEPS);
		this.idleLimit = Recorder.integer(req, "idle_limit", Recorder.NO_PROGRESS_LIMIT);
	}

	void run() {
		GlobalConstants.sysInfo = log;
		Map<String, Object> builder = Recorder.map(req, "builder");
		String call = builder == null ? null : Recorder.str(builder, "call", null);
		List<Object> legsRec = new ArrayList<Object>();
		rec.put("graph", null);
		rec.put("legs", legsRec);
		rec.put("exception", null);
		Map<String, Object> leg = new LinkedHashMap<String, Object>();
		leg.put("name", "main");
		legsRec.add(leg);

		Throwable error = null;
		try {
			if (call == null) {
				genericSetup();
			} else if (call.equals("createGridSystem")) {
				fcs.createGridSystem(Recorder.integer(builder, "rows", 21), Recorder.integer(builder, "cols", 21),
						Recorder.integer(builder, "n", 30), Recorder.bool(builder, "grid", true));
				if (!Recorder.bool(builder, "grid", true) && seed != null) {
					holeShadow = Recorder.shadowPctHoles(seed, Recorder.integer(builder, "rows", 21),
							Recorder.integer(builder, "cols", 21), 0.2);
				}
			} else {
				throw new Recorder.HarnessError("unknown distributed builder " + call);
			}
		} catch (Recorder.HarnessError e) {
			throw e;
		} catch (Throwable t) {
			error = t;
		}
		if (fcs.graph != null) recordGraph();
		recordSetup(leg);
		if (error != null) {
			leg.put("exception", Recorder.exceptionRecord(error, fcs.phase, null));
			rec.put("exception", leg.get("exception"));
			return;
		}
		execute(leg);
	}

	Graph buildGraph(Map<String, Object> g) {
		if (g == null) throw new Recorder.HarnessError("request needs 'graph' or 'builder'");
		DrawingContext dc = fcs.getDc();
		if (g.containsKey("vertices")) {
			customSpec = g;
			List<Object> vs = Recorder.list(g.get("vertices"));
			names = Recorder.nameIndex(vs);
			return HarnessAccess.customGraph(vs.size(), Recorder.customEdges(g, names), dc);
		}
		int rows = Recorder.integer(g, "rows", -1), cols = Recorder.integer(g, "cols", -1);
		Object holes = g.get("holes");
		if (holes == null) {
			Graph gr = Graph.create2DGridGraph(rows, cols, dc);
			Object removed = g.get("removed");
			if (removed != null) {
				for (Object o : Recorder.list(removed)) {
					int[] xy = Recorder.ints(o);
					gr.removeVertex(xy[1], xy[0]);
				}
				if (!Recorder.list(removed).isEmpty()) gr.generic = true;
			}
			return gr;
		}
		if ("band".equals(holes)) throw new Recorder.HarnessError("band holes exist only in the centralized Graph");
		@SuppressWarnings("unchecked")
		double pct = ((Number) ((Map<String, Object>) holes).get("pct")).doubleValue();
		Graph gr = Graph.createGeneric2DGridGraphWithHoles(rows, cols, pct, dc); // Graph.java:381-397
		if (seed != null) holeShadow = Recorder.shadowPctHoles(seed, rows, cols, pct);
		return gr;
	}

	void recordGraph() {
		Graph g = fcs.graph;
		int rows = HarnessAccess.rows(g), cols = HarnessAccess.columns(g);
		List<Integer> ids = HarnessAccess.vertexIds(g);
		Map<String, Object> gr = Recorder.graphRecord(customSpec, rows, cols, ids, HarnessAccess.adjacency(g));
		if (holeShadow != null) Recorder.addRemovalOrder(gr, holeShadow, cols, ids, rows);
		rec.put("graph", gr);
	}

	/** Generic pipeline: the body of createGridSystem (FCS:67-87) on a given graph and pairs. */
	void genericSetup() throws Exception {
		fcs.reset();
		fcs.graph = buildGraph(Recorder.map(req, "graph"));
		Graph g = fcs.graph;
		List<Object> pairs = req.get("pairs") == null ? null : Recorder.list(req.get("pairs"));
		List<Object> inject = req.get("paths") == null ? null : Recorder.list(req.get("paths"));
		List<Path> injected = null;
		if (inject != null) {
			injected = new ArrayList<Path>();
			for (Object po : inject) {
				List<Vertex> vl = new ArrayList<Vertex>();
				for (Object vo : Recorder.list(po)) vl.add(vertexOf(g, vo));
				injected.add(HarnessAccess.newPath(vl));
			}
			if (pairs == null) {
				for (Path p : injected) {
					Vertex s = p.vertexList.get(0), t = p.vertexList.get(p.vertexList.size() - 1);
					fcs.addStartAndEnd(s.getIX(), s.getIY(), t.getIX(), t.getIY());
				}
			}
		}
		if (pairs != null) {
			for (Object po : pairs) {
				List<Object> p = Recorder.list(po);
				if (customSpec != null) {
					fcs.addStartAndEnd(Recorder.idx(names, p.get(0)), 0, Recorder.idx(names, p.get(1)), 0);
				} else {
					int[] a = Recorder.ints(p);
					fcs.addStartAndEnd(a[0], a[1], a[2], a[3]);
				}
			}
		}
		int randomPairs = Recorder.integer(req, "random_pairs", 0);
		if (randomPairs > 0) {
			Method m = projects.formation.distributed.schedule.system.FormationControlSystem.class
					.getDeclaredMethod("addRandomStartEnd", int.class, int.class);
			m.setAccessible(true);
			for (int k = 0; k < randomPairs; k++) {
				try {
					m.invoke(fcs, HarnessAccess.rows(g), HarnessAccess.columns(g));
				} catch (java.lang.reflect.InvocationTargetException e) {
					throw (Exception) e.getCause();
				}
			}
		}
		// FormationControlSystem.java:76-86
		fcs.startVertices = HarnessAccess.startVertexVector(fcs);
		Vertex[] gvs = HarnessAccess.goalVertexVector(fcs);
		for (int i = 0; i < gvs.length; i++) {
			fcs.goalVertexMap.put(i, gvs[i]);
		}
		if (injected != null) {
			if (injected.size() != gvs.length)
				throw new Recorder.HarnessError("injected paths do not match the accepted pairs");
			fcs.paths = injected.toArray(new Path[0]);
		} else {
			fcs.paths = fcs.getShortestPathSet(fcs.startVertices, fcs.goalVertexMap.values().toArray(new Vertex[0]));
		}
	}

	Vertex vertexOf(Graph g, Object o) {
		Vertex v;
		if (customSpec != null) {
			v = HarnessAccess.vertex(g, Recorder.idx(names, o) + 1);
		} else {
			int[] xy = Recorder.ints(o);
			v = HarnessAccess.vertexAt(g, xy[0], xy[1]);
		}
		if (v == null) throw new Recorder.HarnessError("injected path uses a missing vertex " + o);
		return v;
	}

	void recordSetup(Map<String, Object> leg) {
		Map<String, Object> inst = new LinkedHashMap<String, Object>();
		inst.put("pairs", Recorder.intRows(fcs.accepted));
		inst.put("rejected_attempts", fcs.rejected.size());
		inst.put("rejected", Recorder.intRows(fcs.rejected));
		leg.put("instance", inst);
		leg.put("log_setup", log.drain());
		if (fcs.matcherCalls > 0) {
			leg.put("plan", Recorder.planRecord(fcs.sOrder, fcs.tOrder, fcs.pss, fcs.matched, fcs.matching,
					checksumOnly));
		} else {
			leg.put("plan", null);
		}
		leg.put("lemma6", null);
	}

	int[] positions() {
		int[] p = new int[fcs.paths.length];
		for (int i = 0; i < p.length; i++) {
			Vertex v = fcs.paths[i].vertexList.isEmpty() ? null : fcs.paths[i].vertexList.get(0);
			p[i] = v == null ? -1 : v.id;
		}
		return p;
	}

	static final java.util.regex.Pattern SWITCH =
			java.util.regex.Pattern.compile("Goals for agents (\\d+) and (\\d+) will be switched\\.");

	void execute(Map<String, Object> leg) {
		int[][] schedulePaths = DistributedFCS.ids(fcs.paths);
		if (fcs.matched == null) leg.put("schedule_paths", schedulePaths); // injected Q
		List<int[]> steps = new ArrayList<int[]>();
		List<Object> events = new ArrayList<Object>();
		steps.add(positions());
		String terminated;
		Throwable error = null;
		int t = 0, idle = 0;
		Graphics2D g = Recorder.graphics();
		List<String> tickLog = new ArrayList<String>();
		try {
			if (maxSteps > 0) {
				// Tick 1: updateStartAndGoals only, no motion (FCS:48-52).
				fcs.runSimulation(g);
				tickLog.addAll(log.drain());
			}
		} catch (Throwable e) {
			error = e;
		}
		while (true) {
			if (error != null) {
				terminated = "exception";
				break;
			}
			if (maxSteps == 0) {
				terminated = "plan_only";
				break;
			}
			if (fcs.justDone) {
				terminated = "done";
				break;
			}
			if (t >= maxSteps) {
				terminated = "step_cap";
				break;
			}
			try {
				fcs.runSimulation(g);
			} catch (Throwable e) {
				error = e;
				terminated = "exception";
				break;
			}
			if (fcs.justDone) {
				tickLog.addAll(log.drain());
				terminated = "done";
				break;
			}
			t++;
			int[] p = positions();
			idle = java.util.Arrays.equals(p, steps.get(steps.size() - 1)) ? idle + 1 : 0;
			steps.add(p);
			Map<String, Object> ev = new LinkedHashMap<String, Object>();
			List<String> lines = log.drain();
			List<Object> swaps = new ArrayList<Object>();
			for (String line : lines) {
				java.util.regex.Matcher m = SWITCH.matcher(line);
				if (m.matches()) {
					swaps.add(new int[] { Integer.parseInt(m.group(1)) - 1, Integer.parseInt(m.group(2)) - 1 });
				}
			}
			ev.put("t", t);
			ev.put("swaps", swaps);
			ev.put("requests", Recorder.intRows(HarnessAccess.forwardRequests(fcs)));
			ev.put("movers", HarnessAccess.forwardMovable(fcs));
			ev.put("log", lines);
			events.add(ev);
			if (idle >= idleLimit) {
				terminated = "no_progress";
				break;
			}
		}
		g.dispose();
		leg.put("steps", Recorder.intRows(steps));
		leg.put("events", events);
		tickLog.addAll(log.drain());
		leg.put("log", tickLog);
		Map<Integer, int[]> adj = HarnessAccess.adjacency(fcs.graph);
		Map<String, Object> checks = Recorder.checks(steps, adj);
		leg.put("checks", checks);
		int[] starts = Recorder.column(fcs.accepted, 0), goals = Recorder.column(fcs.accepted, 1);
		Integer ellMatched = fcs.matched == null ? null : Recorder.maxLength(fcs.matched);
		leg.put("metrics", Recorder.metrics(steps, schedulePaths, fcs.moves, starts, goals, adj, checks, terminated,
				ellMatched));
		if (error != null) {
			leg.put("exception", Recorder.exceptionRecord(error, "step", t + 1));
			rec.put("exception", leg.get("exception"));
		} else {
			leg.put("exception", null);
		}
	}
}
