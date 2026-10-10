package harness;

import java.awt.Graphics2D;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import geometry.drawable.DrawingContext;
import projects.formation.system.GlobalConstants;
import projects.formation.system.Graph;
import projects.formation.system.HarnessAccess;
import projects.formation.system.Lemma6Tracer;
import projects.formation.system.Path;
import projects.formation.system.Vertex;

/**
 * One request against the CDC'12 centralized code (package projects.formation.system).
 *
 * <p>Setup paths (request field {@code builder.call}, else the generic pipeline):
 * <ul>
 *   <li>{@code createGridSystem2}: FormationControlSystem.java:613-658, the GUI "Launch
 *       simulation" button (ui/SimuWindow.java:132-139): grid or 20% random holes, random
 *       starts/goals, Algorithm 1, Lemma 6;</li>
 *   <li>{@code createExampleGridSystem}: :271-287, the CDC'12 Fig. 1 instance;</li>
 *   <li>{@code createGridSystem}: :259-269, legacy greedy {@code planPaths} (scheduler
 *       {@code legacy_greedy});</li>
 *   <li>{@code maps}: the hard-coded letter/city scenarios ({@code do*} methods, e.g. doCAtoCH
 *       :949-1118). All legs run on ONE FormationControlSystem and ONE graph, as the GUI does
 *       (ui/SimuWindow.java:34-123); {@code drawBoxes} is forced to 1 so that runSimulation does not
 *       sleep and switch scenarios by itself (:59-254);</li>
 *   <li>generic: graph + pairs (+ optional injected path set Q); the pipeline then repeats the
 *       body of createExampleGridSystem (:281-285): getShortestPathSet then
 *       getUpdatedShortestPathSet, both on startLocationSet/endLocationSet.toArray().</li>
 * </ul>
 * Execution: {@code runSimulation(g)} once per GUI frame (:48-58: one {@code orderedMove()} per
 * call while not all done) or, for {@code legacy_greedy}, {@code runGenericSimulation(g)}
 * (:2796-2809: one {@code move()} per call), until {@code justDone}.
 */
final class CentralRun {
	final Map<String, Object> req;
	final Map<String, Object> rec;
	final String scheduler;
	final Long seed;
	final boolean checksumOnly;
	final int maxSteps;
	final int idleLimit;
	final CentralFCS fcs = new CentralFCS(new DrawingContext());
	final Recorder.LogArea log = new Recorder.LogArea();
	Map<String, Object> customSpec = null;
	Map<String, Integer> names = null;
	Object[] holeShadow = null;

	CentralRun(Map<String, Object> req, Map<String, Object> rec, String scheduler, Long seed) {
		this.req = req;
		this.rec = rec;
		this.scheduler = scheduler;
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

		// Graph for the generic pipeline and for the map scenarios (built before any leg).
		if (call == null || call.equals("maps")) {
			try {
				fcs.reset();
				fcs.graph = buildGraph(Recorder.map(req, "graph"));
			} catch (Recorder.HarnessError e) {
				throw e;
			} catch (Throwable t) {
				rec.put("exception", Recorder.exceptionRecord(t, "setup", null));
				return;
			}
		}

		List<String> legNames = new ArrayList<String>();
		if (call != null && call.equals("maps")) {
			for (Object o : Recorder.list(builder.get("legs"))) legNames.add(o.toString());
		} else {
			legNames.add("main");
		}

		for (int k = 0; k < legNames.size(); k++) {
			Map<String, Object> leg = new LinkedHashMap<String, Object>();
			leg.put("name", legNames.get(k));
			legsRec.add(leg);
			fcs.clearCapture();
			log.drain();
			boolean ok = setupLeg(call, builder, legNames.get(k), leg);
			if (rec.get("graph") == null && fcs.graph != null) recordGraph(call, builder);
			if (!ok) break;
			if (!execute(leg)) break;
		}
	}

	// ------------------------------------------------------------------ graph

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
					gr.removeVertex(xy[1], xy[0]); // removeVertex(row, col)  (Graph.java:42)
				}
				if (!Recorder.list(removed).isEmpty()) gr.generic = true;
			}
			return gr;
		}
		if ("band".equals(holes)) {
			Graph gr = Graph.createGeneric2DGridGraphWithHoles(rows, cols, dc); // Graph.java:407-432
			if (seed != null) holeShadow = Recorder.shadowBandHoles(seed, rows, cols);
			return gr;
		}
		@SuppressWarnings("unchecked")
		double pct = ((Number) ((Map<String, Object>) holes).get("pct")).doubleValue();
		Graph gr = Graph.createGeneric2DGridGraphWithHoles(rows, cols, pct, dc); // Graph.java:381-397
		if (seed != null) holeShadow = Recorder.shadowPctHoles(seed, rows, cols, pct);
		return gr;
	}

	void recordGraph(String call, Map<String, Object> builder) {
		Graph g = fcs.graph;
		int rows = HarnessAccess.rows(g), cols = HarnessAccess.columns(g);
		List<Integer> ids = HarnessAccess.vertexIds(g);
		Map<String, Object> gr = Recorder.graphRecord(customSpec, rows, cols, ids, HarnessAccess.adjacency(g));
		if (call != null && call.equals("createGridSystem2") && !Recorder.bool(builder, "grid", true)
				&& seed != null) {
			// createGridSystem2(rows, cols, n, false) builds the graph with 20% holes (FCS:619-623)
			holeShadow = Recorder.shadowPctHoles(seed, rows, cols, 0.2);
		}
		if (holeShadow != null) Recorder.addRemovalOrder(gr, holeShadow, cols, ids, rows);
		rec.put("graph", gr);
	}

	// ------------------------------------------------------------------ setup of one leg

	/** @return false if the original threw (recorded in the leg). */
	boolean setupLeg(String call, Map<String, Object> builder, String legName, Map<String, Object> leg) {
		Throwable error = null;
		try {
			if (call == null) {
				genericSetup();
			} else if (call.equals("createGridSystem2")) {
				fcs.createGridSystem2(Recorder.integer(builder, "rows", 21), Recorder.integer(builder, "cols", 21),
						Recorder.integer(builder, "n", 30), Recorder.bool(builder, "grid", true));
			} else if (call.equals("createExampleGridSystem")) {
				fcs.createExampleGridSystem();
			} else if (call.equals("createGridSystem")) {
				fcs.createGridSystem(Recorder.integer(builder, "rows", 21), Recorder.integer(builder, "cols", 21),
						Recorder.integer(builder, "n", 30));
			} else if (call.equals("maps")) {
				fcs.drawBoxes = 1;
				Method m = fcs.getClass().getMethod(legName);
				try {
					m.invoke(fcs);
				} catch (java.lang.reflect.InvocationTargetException e) {
					throw e.getCause();
				}
			} else {
				throw new Recorder.HarnessError("unknown central builder " + call);
			}
		} catch (Recorder.HarnessError e) {
			throw e;
		} catch (NoSuchMethodException e) {
			throw new Recorder.HarnessError("no map method " + legName);
		} catch (Throwable t) {
			error = t;
		}
		recordSetup(leg);
		if (error != null) {
			leg.put("exception", Recorder.exceptionRecord(error, fcs.phase, null));
			rec.put("exception", leg.get("exception"));
			return false;
		}
		return true;
	}

	/** Generic pipeline: pairs (addStartAndEnd), optional random pairs, then plan or injected paths. */
	void genericSetup() throws Exception {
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
			// private addRandomStartEnd(rows, columns) (FCS:2811-2816), called as createGridSystem2 does.
			Method m = projects.formation.system.FormationControlSystem.class.getDeclaredMethod("addRandomStartEnd",
					int.class, int.class);
			m.setAccessible(true);
			for (int k = 0; k < randomPairs; k++) {
				try {
					m.invoke(fcs, HarnessAccess.rows(g), HarnessAccess.columns(g));
				} catch (java.lang.reflect.InvocationTargetException e) {
					throw (Exception) e.getCause();
				}
			}
		}
		Vertex[] s = fcs.startLocationSet.toArray(new Vertex[0]);
		Vertex[] t = fcs.endLocationSet.toArray(new Vertex[0]);
		if (scheduler.equals("legacy_greedy")) {
			fcs.planPaths(); // FCS:2851-2864
			return;
		}
		if (injected != null) {
			Path[] q = injected.toArray(new Path[0]);
			if (Recorder.bool(req, "lemma6", true)) {
				fcs.paths = fcs.getUpdatedShortestPathSet(q, s, t);
			} else {
				fcs.paths = q;
			}
			return;
		}
		// FormationControlSystem.java:281-285 (createExampleGridSystem body)
		fcs.paths = fcs.getShortestPathSet(fcs.startLocationSet.toArray(new Vertex[0]),
				fcs.endLocationSet.toArray(new Vertex[0]));
		fcs.paths = fcs.getUpdatedShortestPathSet(fcs.paths, fcs.startLocationSet.toArray(new Vertex[0]),
				fcs.endLocationSet.toArray(new Vertex[0]));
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
			if (fcs.matcherCalls > 1) throw new Recorder.HarnessError("matcher called more than once in a leg");
		} else {
			leg.put("plan", null);
		}
		if (fcs.lemmaCalls > 0) {
			Map<String, Object> l6 = new LinkedHashMap<String, Object>();
			l6.put("S", fcs.lemmaS);
			l6.put("T", fcs.lemmaT);
			l6.put("input_is_matched", fcs.matched != null && deepEq(fcs.matched, fcs.lemmaInput));
			if (!(fcs.matched != null && deepEq(fcs.matched, fcs.lemmaInput))) {
				l6.put("input_paths", fcs.lemmaInput);
			}
			Lemma6Tracer.Result tr = fcs.lemmaTrace;
			List<Object> its = new ArrayList<Object>();
			List<Object> itsCompact = new ArrayList<Object>();
			if (tr != null) {
				for (Lemma6Tracer.Iteration it : tr.iterations) {
					Map<String, Object> m = new LinkedHashMap<String, Object>();
					m.put("sag", it.sag);
					m.put("branch", it.branch);
					m.put("path", it.path);
					its.add(m);
					List<Object> c = new ArrayList<Object>();
					c.add(it.sag);
					c.add(it.branch);
					c.add(it.path);
					itsCompact.add(c);
				}
			}
			if (checksumOnly) l6.put("iterations_sha256", Json.sha256(itsCompact));
			else l6.put("iterations", its);
			if (fcs.lemmaOutput != null) {
				if (checksumOnly) l6.put("ordered_paths_sha256", Json.sha256(fcs.lemmaOutput));
				else l6.put("ordered_paths", fcs.lemmaOutput);
				l6.put("total_length", Recorder.totalLength(fcs.lemmaOutput));
			} else {
				l6.put("ordered_paths", null);
			}
			if (fcs.lemmaTraceMismatch != null) {
				throw new Recorder.HarnessError("Lemma6Tracer disagrees with the original: " + fcs.lemmaTraceMismatch);
			}
			l6.put("trace_checked", fcs.lemmaOutput != null);
			leg.put("lemma6", l6);
			if (fcs.lemmaCalls > 1) throw new Recorder.HarnessError("lemma6 called more than once in a leg");
		} else {
			leg.put("lemma6", null);
		}
	}

	static boolean deepEq(int[][] a, int[][] b) {
		if (a.length != b.length) return false;
		for (int i = 0; i < a.length; i++) if (!java.util.Arrays.equals(a[i], b[i])) return false;
		return true;
	}

	// ------------------------------------------------------------------ execution

	int[] positions() {
		int[] p = new int[fcs.paths.length];
		for (int i = 0; i < p.length; i++) {
			Vertex v = fcs.paths[i].vertexList.isEmpty() ? null : fcs.paths[i].vertexList.get(0);
			p[i] = v == null ? -1 : v.id;
		}
		return p;
	}

	/** @return false if the original threw. */
	boolean execute(Map<String, Object> leg) {
		boolean legacy = scheduler.equals("legacy_greedy");
		int[][] schedulePaths = CentralFCS.ids(fcs.paths);
		if (legacy) {
			Map<String, Object> lp = new LinkedHashMap<String, Object>();
			lp.put("S", CentralFCS.ids(fcs.startLocationSet.toArray(new Vertex[0])));
			lp.put("T", CentralFCS.ids(fcs.endLocationSet.toArray(new Vertex[0])));
			lp.put("paths", schedulePaths);
			leg.put("legacy_plan", lp);
		} else if (fcs.lemmaCalls == 0) {
			leg.put("schedule_paths", schedulePaths); // injected Q with lemma6 = false
		}
		List<int[]> steps = new ArrayList<int[]>();
		steps.add(positions());
		String terminated;
		Throwable error = null;
		int t = 0, idle = 0;
		Graphics2D g = Recorder.graphics();
		List<Object> events = new ArrayList<Object>();
		java.io.ByteArrayOutputStream chatter = new java.io.ByteArrayOutputStream();
		java.io.PrintStream quiet = System.out;
		while (true) {
			int[] goalsBefore = legacy ? goals() : null;
			if (legacy) {
				chatter.reset();
				System.setOut(new java.io.PrintStream(chatter, true));
			}
			if (maxSteps == 0) {
				terminated = "plan_only";
				break;
			}
			if (t >= maxSteps) {
				terminated = "step_cap";
				break;
			}
			try {
				if (legacy) fcs.runGenericSimulation(g); // FCS:2796-2809
				else fcs.runSimulation(g);               // FCS:48-58
			} catch (Throwable e) {
				error = e;
				terminated = "exception";
				break;
			} finally {
				if (legacy) System.setOut(quiet);
			}
			if (fcs.justDone) {
				terminated = "done";
				break;
			}
			t++;
			if (legacy) {
				Map<String, Object> ev = legacyEvent(t, goalsBefore, goals(), chatter);
				if (ev != null) events.add(ev); // only steps with goal changes or kept log lines
			}
			int[] p = positions();
			idle = java.util.Arrays.equals(p, steps.get(steps.size() - 1)) ? idle + 1 : 0;
			steps.add(p);
			if (idle >= idleLimit) {
				terminated = "no_progress";
				break;
			}
		}
		g.dispose();
		leg.put("steps", Recorder.intRows(steps));
		if (legacy) leg.put("events", events);
		leg.put("log", log.drain());
		Map<Integer, int[]> adj = HarnessAccess.adjacency(fcs.graph);
		Map<String, Object> checks = Recorder.checks(steps, adj);
		leg.put("checks", checks);
		int[] starts = Recorder.column(fcs.accepted, 0), goals = Recorder.column(fcs.accepted, 1);
		Integer ellMatched = fcs.matched == null ? null : Recorder.maxLength(fcs.matched);
		leg.put("metrics", Recorder.metrics(steps, legacy ? null : schedulePaths, fcs.moves, starts, goals, adj, checks, terminated,
				ellMatched));
		if (error != null) {
			leg.put("exception", Recorder.exceptionRecord(error, "step", t + 1));
			rec.put("exception", leg.get("exception"));
			return false;
		}
		leg.put("exception", null);
		return true;
	}

	/** Current goal (last path vertex) of every robot; -1 for an empty path or a null vertex. */
	int[] goals() {
		int[] a = new int[fcs.paths.length];
		for (int i = 0; i < a.length; i++) {
			List<Vertex> vl = fcs.paths[i].vertexList;
			Vertex v = vl.isEmpty() ? null : vl.get(vl.size() - 1);
			a[i] = v == null ? -1 : v.id;
		}
		return a;
	}

	/**
	 * Legacy move() events of one step: goal reassignments [robot, old goal, new goal] (by
	 * switchTargets / updateTargets / pickAnotherGoal, FCS:3196-3266) and the original's own stdout
	 * lines about them. Lines that print Path ids ("I am blocked by <id>", FCS:3153) or per-move
	 * chatter ("Moving i", dumpPathInfo) are dropped: Path ids come from a JVM-global counter, so
	 * they depend on what ran before in the same JVM. The indices in the kept lines index the
	 * filtered HashSet<Path> arrays inside move(), not robots.
	 */
	static Map<String, Object> legacyEvent(int t, int[] before, int[] after, java.io.ByteArrayOutputStream chatter) {
		Map<String, Object> ev = new LinkedHashMap<String, Object>();
		ev.put("t", t);
		List<Object> changes = new ArrayList<Object>();
		for (int i = 0; i < after.length; i++) {
			if (before[i] != after[i]) changes.add(new int[] { i, before[i], after[i] });
		}
		ev.put("goal_changes", changes);
		List<Object> lines = new ArrayList<Object>();
		for (String line : chatter.toString().split("\\r?\\n")) {
			if (line.startsWith("Switched targets") || line.startsWith("Updated targets")
					|| line.startsWith("I am circularlly blocked")) {
				lines.add(line);
			}
		}
		ev.put("log", lines);
		return changes.isEmpty() && lines.isEmpty() ? null : ev;
	}
}
