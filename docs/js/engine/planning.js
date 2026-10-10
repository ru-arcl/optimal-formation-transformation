/* Distance-optimal path planning: CDC'12 Algorithm 1 (lines 1-5) and the Lemma-6 update.
 * Port of optimal_formation/planning.py (computeAllPairsShortestPaths, getShortestPathSet,
 * getUpdatedShortestPathSet / buildDirectedGraph / addHead / addShortestPathFromGoal). */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var G = OF.graph;
  var B = OF.bfs;

  var HEAD_ID = 0;

  function pathLength(p) { return !p || p.length === 0 ? 0 : p.length - 1; }

  function pyList(vs) { return '[' + vs.join(', ') + ']'; }

  function check(compat, order, tiebreak) {
    G.checkModes(compat, order);
    if (tiebreak !== undefined && tiebreak !== null && OF.matching.MODES.indexOf(tiebreak) < 0) {
      throw new J.ValueError("tiebreak must be one of ('hungarian', 'lexmin'), got '" + tiebreak + "'");
    }
  }

  /** PathSet: sources/targets (matcher order), pss, matching, matchedPaths, orderedPaths, lemma6Trace. */
  function PathSet(fields) {
    this.graph = fields.graph;
    this.sources = fields.sources;
    this.targets = fields.targets;
    this.pss = fields.pss || null;
    this.matching = fields.matching || null;
    this.matchedPaths = fields.matchedPaths || null;
    this.orderedPaths = fields.orderedPaths || null;
    this.lemma6Trace = fields.lemma6Trace || [];
    this.compat = fields.compat || 'fixed';
    this.order = fields.order || 'java';
    this.tiebreak = fields.tiebreak || 'hungarian';
    this.variant = fields.variant || 'central';
  }
  Object.defineProperty(PathSet.prototype, 'paths', {
    get: function () {
      if (this.orderedPaths !== null) return this.orderedPaths;
      return (this.matchedPaths || []).filter(function (p) { return p !== null; });
    }
  });

  function hasDuplicates(vs) { return new Set(vs).size !== vs.length; }

  function validateEndpoints(graph, sources, targets) {
    if (sources.length !== targets.length) {
      throw new J.ValueError('need as many goals as starts (|S| = ' + sources.length + ', |T| = ' + targets.length + ')');
    }
    var groups = [['start', sources], ['goal', targets]];
    for (var g = 0; g < 2; g++) {
      var name = groups[g][0], vs = groups[g][1];
      if (hasDuplicates(vs)) throw new J.ValueError(name + 's must be distinct vertices: ' + pyList(vs));
      for (var i = 0; i < vs.length; i++) {
        if (!graph.hasVertex(vs[i])) throw new J.ValueError(name + ' ' + vs[i] + ' is not a vertex of the graph');
      }
    }
  }

  function allPairsShortestPaths(graph, sources, targets, compat, variant) {
    if (compat === 'fixed') {
      validateEndpoints(graph, sources, targets);
      var pss = B.computeAllPairsShortestPaths(graph, sources, targets, 'fixed');
      for (var i = 0; i < pss.length; i++) {
        for (var j = 0; j < pss[i].length; j++) {
          if (pss[i][j] === null) {
            throw new J.ValueError('goal ' + targets[j] + ' is not reachable from start ' + sources[i]);
          }
        }
      }
      return pss;
    }
    return B.computeAllPairsShortestPaths(graph, sources, targets, 'original', variant);
  }

  function shortestPathSet(graph, sources, targets, compat, tiebreak, variant) {
    tiebreak = tiebreak || 'hungarian';
    check(compat, 'java', tiebreak);
    var pss = allPairsShortestPaths(graph, sources, targets, compat, variant);
    var n = sources.length;
    var bm = new OF.matching.BipartiteMatcher(n);
    for (var i = 0; i < n; i++) {
      for (var j = 0; j < targets.length; j++) {
        var p = pss[i][j];
        if (p === null) {
          throw new J.JavaNullPointerException('getShortestPathSet: no path S[' + i + '] -> T[' + j + '] ' +
            '(FormationControlSystem.java:' + (variant === 'distributed' ? 343 : 3406) + ')');
        }
        bm.setWeight(i, j, 10000 - (p.length - 1));
      }
    }
    var matching = bm.getMatching(tiebreak);
    var paths = [];
    for (i = 0; i < n; i++) {
      var m = matching[i];
      var q = m < pss[i].length ? pss[i][m] : null;
      paths.push(q === null || q === undefined ? null : q.slice());
    }
    if (compat === 'fixed' && paths.some(function (x) { return x === null; })) {
      throw new J.ValueError('matching left a start without a path');
    }
    return { pss: pss, matching: matching, paths: paths };
  }

  /** buildDirectedGraph: the DAG of the path set with every edge reversed (goal -> start), plus
   *  per-vertex path counts. */
  function buildDirectedGraph(paths, order, coords) {
    var dg = new G.Graph(0, 0, order);
    var count = new Map();
    for (var i = 0; i < paths.length; i++) {
      var p = paths[i];
      if (p === null) throw new J.JavaNullPointerException('buildDirectedGraph: path ' + i + ' is null (FormationControlSystem.java:3387)');
      var vs = p[0];
      count.set(vs, (count.get(vs) || 0) + 1);
      for (var k = 1; k < p.length; k++) {
        var ve = p[k];
        count.set(ve, (count.get(ve) || 0) + 1);
        if (coords) {
          var a = coords.get(ve), b = coords.get(vs);
          dg.addDirectedEdge(ve, vs, a === undefined ? null : a, b === undefined ? null : b);
        } else {
          dg.addDirectedEdge(ve, vs);
        }
        vs = ve;
      }
    }
    return { dg: dg, count: count };
  }

  function sagOrder(targets, count, order) {
    var i;
    if (order === 'sorted') {
      var out = [];
      var seen = new Set();
      for (i = 0; i < targets.length; i++) {
        var t = targets[i];
        if (!seen.has(t) && (count.get(t) || 0) === 1) out.push(t);
        seen.add(t);
      }
      return G.numSort(out);
    }
    var s = new J.JavaHashSet(null, 'identity');
    for (i = 0; i < targets.length; i++) if ((count.get(targets[i]) || 0) === 1) s.add(targets[i]);
    return s.toList();
  }

  function sortedEq(a, b) {
    if (a.length !== b.length) return false;
    var x = G.numSort(a), y = G.numSort(b);
    for (var i = 0; i < x.length; i++) if (x[i] !== y[i]) return false;
    return true;
  }

  function validateLemma6Input(graph, paths, sources, targets) {
    validateEndpoints(graph, sources, targets);
    if (paths.length !== sources.length) {
      throw new J.ValueError('need one path per start (' + paths.length + ' paths, ' + sources.length + ' starts)');
    }
    for (var k = 0; k < paths.length; k++) {
      var p = paths[k];
      if (!p || p.length === 0) throw new J.ValueError('path ' + k + ' is empty');
      for (var i = 0; i + 1 < p.length; i++) {
        if (graph.neighbors(p[i]).indexOf(p[i + 1]) < 0) {
          throw new J.ValueError('path ' + k + ' uses ' + p[i] + ' -> ' + p[i + 1] + ', which is not an edge');
        }
      }
      var seen = new Set();
      for (i = 0; i < p.length; i++) {
        if (seen.has(p[i])) {
          throw new J.ValueError('path ' + k + ' is not a simple path (vertex ' + p[i] + ' appears twice); ' +
            'Lemma 6 needs a shortest path set');
        }
        seen.add(p[i]);
      }
    }
    if (!sortedEq(paths.map(function (q) { return q[0]; }), sources)) {
      throw new J.ValueError('the paths must start at the starts, one path per start');
    }
    if (!sortedEq(paths.map(function (q) { return q[q.length - 1]; }), targets)) {
      throw new J.ValueError('the paths must end at the goals, one path per goal');
    }
    var cycle = directedCycle(paths);
    if (cycle) {
      throw new J.ValueError('the paths are not a shortest path set: their union contains the directed cycle ' +
        cycle.join(' -> ') + ' (Lemma 6 needs an acyclic union)');
    }
  }

  /** A directed cycle [u, ..., u] in the union of the paths' edges, or null (planning.py
   *  _directed_cycle: DFS from the smallest vertex id, successors in ascending order). */
  function directedCycle(paths) {
    var succ = new Map();
    paths.forEach(function (p) {
      for (var i = 0; i + 1 < p.length; i++) {
        if (!succ.has(p[i])) succ.set(p[i], []);
        var vs = succ.get(p[i]);
        if (vs.indexOf(p[i + 1]) < 0) vs.push(p[i + 1]);
      }
    });
    succ.forEach(function (vs, k) { succ.set(k, G.numSort(vs)); });
    var state = new Map(); // 1 = on the DFS stack, 2 = finished
    var roots = G.numSort(Array.from(succ.keys()));
    for (var r = 0; r < roots.length; r++) {
      if (state.has(roots[r])) continue;
      var trail = [roots[r]], nxt = [0];
      state.set(roots[r], 1);
      while (trail.length) {
        var u = trail[trail.length - 1];
        var vs = succ.get(u) || [];
        if (nxt[nxt.length - 1] === vs.length) {
          state.set(u, 2);
          trail.pop();
          nxt.pop();
          continue;
        }
        var v = vs[nxt[nxt.length - 1]];
        nxt[nxt.length - 1] += 1;
        if (state.get(v) === 1) return trail.slice(trail.indexOf(v)).concat([v]);
        if (!state.has(v)) {
          state.set(v, 1);
          trail.push(v);
          nxt.push(0);
        }
      }
    }
    return null;
  }

  function checkLemma6Output(paths, out, sources, targets) {
    var tin = 0, tout = 0;
    paths.forEach(function (p) { if (p !== null) tin += p.length - 1; });
    out.forEach(function (p) { tout += p.length - 1; });
    if (!sortedEq(out.map(function (p) { return p[0]; }), sources) ||
        !sortedEq(out.map(function (p) { return p[p.length - 1]; }), targets) || tin !== tout) {
      throw new Error('Lemma 6 post-condition violated (internal error): the ordered paths do not ' +
        'connect the starts to the goals with the input\'s total length');
    }
  }

  /** CDC'12 Lemma 6: getUpdatedShortestPathSet. Returns {orderedPaths, trace}; `trace` (if given)
   *  is filled in place. */
  function lemma6Update(graph, paths, sources, targets, compat, order, trace) {
    order = order || graph.order;
    check(compat, order);
    if (compat === 'fixed') validateLemma6Input(graph, paths, sources, targets);
    var built = buildDirectedGraph(paths, order, graph.coords);
    var dg = built.dg, count = built.count;
    var head = HEAD_ID;
    if (compat === 'fixed' && (graph.coords.has(head) || count.has(head))) {
      var mins = 0, minc = 0, first = true;
      graph.coords.forEach(function (_, k) { if (first || k < mins) { mins = k; first = false; } });
      if (first) mins = 0;
      first = true;
      count.forEach(function (_, k) { if (first || k < minc) { minc = k; first = false; } });
      if (first) minc = 0;
      head = Math.min(mins, minc) - 1;
    }
    var valid = new Set(sources);
    var out = [];
    if (!trace) trace = [];
    for (var iter = 0; iter < sources.length; iter++) {
      var ss = sources.filter(function (s) { return valid.has(s); });
      var sag = sagOrder(targets, count, order);
      var it = { sag: sag, branch: '', path: [] };
      trace.push(it);
      var sp = null;
      for (var a = 0; a < sag.length; a++) if (valid.has(sag[a])) sp = [sag[a]];
      if (sp !== null) {
        it.branch = 'zero';
      } else {
        it.branch = 'bfs';
        dg.addVertex(head);
        for (a = 0; a < sag.length; a++) dg.addDirectedEdge(head, sag[a]);
        var found = B.bfsStopper(dg, head, ss);
        dg.removeVertex(head);
        if (found === null) {
          it.path = null;
          var msg = 'Lemma 6: no remaining start is reachable from a standalone goal ' +
            '(the input is not a shortest path set)';
          if (compat === 'original') throw new J.JavaArrayIndexOutOfBoundsException(msg + ' (FormationControlSystem.java:3319)');
          throw new J.ValueError(msg);
        }
        sp = found.slice(1);
      }
      var rp = sp.slice().reverse();
      it.path = rp;
      out.push(rp);
      valid.delete(rp[0]);
      for (var j = 0; j < sp.length; j++) {
        var v = sp[j];
        var c = (count.get(v) || 0) - 1;
        count.set(v, c);
        if (c === 0) {
          dg.removeVertex(v);
        } else if (j < sp.length - 1) {
          try {
            dg.decrementEdgeCount(v, sp[j + 1]);
          } catch (e) {
            if (!(e instanceof J.JavaNullPointerException) || compat === 'original') throw e;
            throw new J.ValueError('Lemma 6: inconsistent DAG edge ' + v + ' -> ' + sp[j + 1]);
          }
        }
      }
    }
    if (compat === 'fixed') checkLemma6Output(paths, out, sources, targets);
    return { orderedPaths: out, trace: trace };
  }

  function endpointOrders(sets, variant, order) {
    if (variant === 'distributed') {
      if (order === 'sorted') return [G.numSort(sets.starts), G.numSort(sets.goals)];
      return [sets.starts.slice(), sets.goals.slice()];
    }
    return [sets.startOrder(), sets.goalOrder()];
  }

  /** Algorithm 1 lines 1-5 on a StartGoalSets (or {starts, goals} id arrays taken as S/T arrays).
   *  opts: {compat, tiebreak, lemma6, variant}. Errors carry .pathSet (the partial result). */
  function plan(graph, sets, opts) {
    opts = opts || {};
    var compat = opts.compat || 'fixed';
    var tiebreak = opts.tiebreak || 'hungarian';
    var variant = opts.variant || 'central';
    var order = graph.order;
    check(compat, order, tiebreak);
    if (variant !== 'central' && variant !== 'distributed') throw new J.ValueError("variant must be 'central' or 'distributed'");
    var lemma6 = opts.lemma6 === undefined || opts.lemma6 === null ? variant === 'central' : !!opts.lemma6;
    var ST;
    if (sets instanceof G.StartGoalSets) {
      ST = endpointOrders(sets, variant, order);
    } else {
      ST = [sets.starts.slice(), sets.goals.slice()];
      if (order === 'sorted') ST = [G.numSort(ST[0]), G.numSort(ST[1])];
    }
    var ps = new PathSet({ graph: graph, sources: ST[0], targets: ST[1], compat: compat, order: order,
      tiebreak: tiebreak, variant: variant });
    try {
      var r = shortestPathSet(graph, ps.sources, ps.targets, compat, tiebreak, variant);
      ps.pss = r.pss;
      ps.matching = r.matching;
      ps.matchedPaths = r.paths;
      if (lemma6) {
        ps.orderedPaths = lemma6Update(graph, ps.matchedPaths, ps.sources, ps.targets, compat, order, ps.lemma6Trace).orderedPaths;
      }
    } catch (e) {
      if (e instanceof J.OriginalCodeError || e instanceof J.ValueError) e.pathSet = ps;
      throw e;
    }
    return ps;
  }

  /** Lemma 6 on a given path set Q: starts/goals added with addStartAndEnd from the path endpoints. */
  function orderInjectedPaths(graph, paths, compat) {
    compat = compat || 'fixed';
    var sets = new G.StartGoalSets(graph, 'central', compat);
    for (var i = 0; i < paths.length; i++) sets.addIds(paths[i][0], paths[i][paths[i].length - 1]);
    var S = sets.startOrder(), T = sets.goalOrder();
    var copy = paths.map(function (p) { return p.slice(); });
    var ps = new PathSet({ graph: graph, sources: S, targets: T, matchedPaths: copy, compat: compat, order: graph.order });
    try {
      ps.orderedPaths = lemma6Update(graph, paths.map(function (p) { return p.slice(); }), S, T, compat, undefined,
        ps.lemma6Trace).orderedPaths;
    } catch (e) {
      if (e instanceof J.OriginalCodeError || e instanceof J.ValueError) e.pathSet = ps;
      throw e;
    }
    return ps;
  }

  OF.planning = {
    HEAD_ID: HEAD_ID,
    PathSet: PathSet,
    pathLength: pathLength,
    allPairsShortestPaths: allPairsShortestPaths,
    shortestPathSet: shortestPathSet,
    buildDirectedGraph: buildDirectedGraph,
    lemma6Update: lemma6Update,
    plan: plan,
    orderInjectedPaths: orderInjectedPaths,
    directedCycle: directedCycle
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
