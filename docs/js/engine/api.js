/* Public API of the browser engine: OF.solve(instance, opts), mirroring optimal_formation.solve
 * (and optimal_formation.schedule for instances given as paths). See README.md for the instance
 * forms and the result fields. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var G = OF.graph;
  var S = OF.schedulers;

  var PATH_SET_METHODS = ['ordered_move', 'schedule5', 'algorithm2', 'distributed'];
  var DEFAULT_BAND_SEED = 1;

  function idToXY(vid, cols) { return [(vid - 1) % cols, Math.floor((vid - 1) / cols)]; }
  function xyToId(x, y, cols) { return y * cols + x + 1; }

  function mapsData() { return root.OF_MAPS || {}; }
  function listMaps() { return Object.keys(mapsData()).sort(); }
  function getMap(id) {
    var maps = mapsData();
    var m = Object.prototype.hasOwnProperty.call(maps, id) ? maps[id] : null;
    if (!m) throw new Error('unknown map ' + JSON.stringify(id) + '; available: ' + listMaps().join(', '));
    return m;
  }
  function getStage(map, key) {
    var stages = map.stages || [];
    if (typeof key === 'number') {
      if (!(key >= 0 && key < stages.length) || Math.floor(key) !== key) {
        throw new Error(map.id + ': no stage ' + key + ' (have indices 0..' + (stages.length - 1) + ')');
      }
      return stages[key];
    }
    for (var i = 0; i < stages.length; i++) if (stages[i].name === key) return stages[i];
    throw new Error(map.id + ': no stage ' + JSON.stringify(key));
  }

  function isPair(v) { return Array.isArray(v); }

  /** Graph of an instance {rows, cols, holes}: holes absent -> create2DGridGraph; an array of
   *  [x, y] cells -> gridWithHoles; {kind: "random_band", seed, ...params} -> the city maps' band;
   *  {kind: "random_percent", fraction, seed}; {kind: "generic"} -> createGeneric2DGridGraph. */
  function buildGraph(rows, cols, holes, compat, order) {
    if (holes === undefined || holes === null) return G.create2DGridGraph(rows, cols, order, compat);
    if (Array.isArray(holes)) return G.gridWithHoles(rows, cols, holes, order, compat);
    var kind = holes.kind;
    if (kind === 'none') return G.gridWithHoles(rows, cols, [], order, compat);
    if (kind === 'fixed') return G.gridWithHoles(rows, cols, holes.cells || [], order, compat);
    if (kind === 'random_band') {
      var seed = holes.seed === undefined || holes.seed === null ? DEFAULT_BAND_SEED : holes.seed;
      return G.createGeneric2DGridGraphWithBandHoles(rows, cols, new J.JavaRandom(seed), compat, order, holes.params || holes);
    }
    if (kind === 'random_percent') {
      return G.createGeneric2DGridGraphWithHoles(rows, cols, holes.fraction, new J.JavaRandom(holes.seed), compat, order);
    }
    if (kind === 'generic') return G.createGeneric2DGridGraph(rows, cols, order, compat);
    throw new Error('unknown hole kind ' + JSON.stringify(kind));
  }

  function xyIndex(g) {
    var m = new Map();
    g.coords.forEach(function (xy, vid) { if (xy !== null) m.set(xy[0] + ',' + xy[1], vid); });
    return m;
  }

  function vertexId(g, v, compat, byXY) {
    if (isPair(v)) {
      if (v.length !== 2) throw new J.ValueError('a vertex is an id or an (x, y) pair, got ' + JSON.stringify(v));
      var x = Math.trunc(v[0]), y = Math.trunc(v[1]);
      if (compat === 'original') return g.getId(x, y);
      if (!byXY) byXY = xyIndex(g);
      var vid = byXY.get(x + ',' + y);
      if (vid === undefined) throw new J.ValueError('no vertex at (x, y) = (' + x + ', ' + y + ')');
      return vid;
    }
    return Math.trunc(v);
  }

  /** addStartAndEnd for every pair, as optimal_formation.solve does. */
  function buildSets(g, starts, goals, variant, compat, fromMap) {
    if (starts.length !== goals.length) {
      throw new J.ValueError('need as many goals as starts (' + starts.length + ' != ' + goals.length + ')');
    }
    var strict = compat === 'fixed' && !fromMap;
    var sets = new G.StartGoalSets(g, variant, compat, strict);
    var byXY = strict ? xyIndex(g) : null;
    for (var i = 0; i < starts.length; i++) {
      var s = starts[i], t = goals[i];
      if (strict) sets.addIds(vertexId(g, s, compat, byXY), vertexId(g, t, compat, byXY));
      else if (isPair(s) && isPair(t)) sets.add(Math.trunc(s[0]), Math.trunc(s[1]), Math.trunc(t[0]), Math.trunc(t[1]));
      else sets.addIds(vertexId(g, s, 'original'), vertexId(g, t, 'original'));
    }
    return sets;
  }

  function runScheduler(paths, method, compat, order, g, opts) {
    var o = { compat: compat, graph: g };
    if (method === 'ordered_move' || method === 'distributed') {
      if (opts.maxSteps !== undefined) o.maxSteps = opts.maxSteps;
      if (opts.idleLimit !== undefined) o.idleLimit = opts.idleLimit;
    }
    if (method === 'ordered_move') return S.orderedMove(paths, o);
    if (method === 'schedule5') return S.schedule5(paths, o);
    if (method === 'algorithm2') {
      if (opts.tieBreak !== undefined) o.tieBreak = opts.tieBreak;
      var res = S.algorithm2(paths, o);
      res.compat = compat;
      return res;
    }
    o.order = order;
    return S.distributedSchedule(paths, o);
  }

  function errorInfo(e) {
    if (e instanceof J.OriginalCodeError) return { name: e.javaName, message: e.message, original: true };
    if (e instanceof J.ValueError) return { name: 'ValueError', message: e.message, original: false };
    return null;
  }

  function normOpts(opts) {
    opts = opts || {};
    var method = opts.method || 'ordered_move';
    if (PATH_SET_METHODS.indexOf(method) < 0) {
      throw new Error('unknown method ' + JSON.stringify(method) + '; choose one of ' + PATH_SET_METHODS.join(', '));
    }
    var compat = opts.compat || 'fixed';
    if (G.COMPAT_MODES.indexOf(compat) < 0) throw new Error('compat must be "original" or "fixed"');
    var order = opts.order || 'java';
    if (G.ORDER_MODES.indexOf(order) < 0) throw new Error('order must be "java" or "sorted"');
    if (compat === 'original' && order !== 'java') throw new Error('compat="original" requires order="java"');
    return { method: method, compat: compat, order: order, tiebreak: opts.tiebreak || 'hungarian',
      maxSteps: opts.maxSteps, idleLimit: opts.idleLimit, tieBreak: opts.tieBreak };
  }

  function finish(out, g, sched, starts, goals) {
    out.graph = g;
    out.holes = g ? g.removedCells() : [];
    out.positions = sched.positions;
    out.paths = sched.paths;
    out.makespan = sched.makespan;
    out.totalDistance = sched.totalDistance;
    out.meets = OF.check.findMeets(sched.positions);
    out.headOns = OF.check.findHeadOns(sched.positions);
    // steps along a non-edge (a teleport): only possible on injected paths in compat="original"
    // (fixed mode rejects such paths); reported so that a caller never mistakes them for valid
    out.nonUnit = g ? OF.check.findNonUnitMoves(g, sched.positions) : [];
    out.terminated = sched.terminated;
    out.moves = sched.fcsMoves;
    out.events = sched.events;
    out.log = sched.log;
    out.schedule = sched;
    var dist = starts.length ? OF.check.distanceMatrix(g, starts, goals) : null;
    var l = starts.length ? OF.check.ell(g, starts, goals, dist) : 0;
    out.ell = l === null ? 0 : l;
    out.bound = out.n ? out.n + out.ell - 1 : 0;
    var opt = 0;
    if (starts.length) {
      try {
        opt = OF.check.optimalTotalDistance(g, starts, goals, dist);
      } catch (e) {
        if (!(e instanceof J.ValueError)) throw e;
        opt = null;
      }
    }
    out.optimalTotalDistance = opt;
    out.collisionFree = out.meets.length === 0 && out.headOns.length === 0;
    return out;
  }

  function fail(out, e) {
    var info = errorInfo(e);
    if (info === null) throw e;
    out.error = info;
    out.terminated = 'exception';
    var sched = e.schedule || null;
    out.positions = sched ? sched.positions : null;
    out.paths = sched ? sched.paths : null;
    out.pathSet = e.pathSet || null;
    return out;
  }

  /** Schedule given paths ({rows, cols, holes?, paths: [[[x, y] | id, ...], ...], lemma6?}). */
  function schedulePaths(instance, opts) {
    var o = normOpts(opts);
    var out = { method: o.method, compat: o.compat, order: o.order, rows: instance.rows, cols: instance.cols, error: null };
    var g;
    try {
      g = buildGraph(instance.rows, instance.cols, instance.holes, o.compat, o.order);
    } catch (e) {
      out.n = 0; out.starts = []; out.goals = [];
      return fail(out, e);
    }
    var paths = instance.paths.map(function (p) {
      return p.map(function (v) { return isPair(v) ? g.getId(v[0], v[1]) : v; });
    });
    out.n = paths.length;
    out.starts = paths.map(function (p) { return p[0]; });
    out.goals = paths.map(function (p) { return p[p.length - 1]; });
    out.rejected = 0;
    out.graph = g;
    var sched;
    try {
      var input = paths;
      if (instance.lemma6) input = OF.planning.orderInjectedPaths(g, paths, o.compat).paths;
      sched = runScheduler(input, o.method, o.compat, o.order, g, o);
    } catch (e) {
      return fail(out, e);
    }
    return finish(out, g, sched, out.starts, out.goals);
  }

  /** Plan and schedule one instance; see README.md. Never throws for instance-dependent failures:
   *  `error` = {name (Java exception or "ValueError"), message, original} and the partial
   *  `positions` (or null). */
  function solve(instance, opts) {
    if (instance.paths) return schedulePaths(instance, opts);
    var o = normOpts(opts);
    var variant = o.method === 'distributed' ? 'distributed' : 'central';
    var out = { method: o.method, compat: o.compat, order: o.order, mapId: null, stage: null, error: null };
    var g, sets;
    try {
      if (instance.map !== undefined) {
        var m = getMap(instance.map);
        out.mapId = m.id;
        out.rows = m.rows;
        out.cols = m.cols;
        var holes = m.holes.kind === 'random_band'
          ? { kind: 'random_band', seed: instance.seed === undefined || instance.seed === null ? DEFAULT_BAND_SEED : instance.seed,
            params: m.holes.params }
          : { kind: 'fixed', cells: m.holes.kind === 'fixed' ? m.holes.cells : [] };
        g = buildGraph(m.rows, m.cols, holes, o.compat, o.order);
        if (instance.starts) {
          sets = buildSets(g, instance.starts, instance.goals, variant, o.compat, false);
        } else {
          if (!m.stages || !m.stages.length) {
            throw new J.ValueError('map ' + JSON.stringify(m.id) + ' has no start/goal data (graph only); give starts and goals');
          }
          var st = getStage(m, instance.stage === undefined || instance.stage === null ? 0 : instance.stage);
          out.stage = st.name;
          sets = buildSets(g, st.starts, st.goals, variant, o.compat, true);
        }
      } else if (instance.random) {
        out.rows = instance.rows;
        out.cols = instance.cols;
        var r = instance.random;
        var frac = r.holes || 0;
        var gi = G.randomGridInstance(instance.rows, instance.cols, r.n, {
          holes: frac > 0, seed: r.seed === undefined || r.seed === null ? 1 : r.seed, variant: variant,
          compat: o.compat, order: o.order, holeFraction: frac });
        g = gi.graph;
        sets = gi.sets;
      } else {
        out.rows = instance.rows;
        out.cols = instance.cols;
        g = buildGraph(instance.rows, instance.cols, instance.holes, o.compat, o.order);
        sets = buildSets(g, instance.starts || [], instance.goals || [], variant, o.compat, false);
      }
    } catch (e) {
      out.graph = g || null;
      out.n = 0; out.starts = []; out.goals = [];
      return fail(out, e);
    }
    out.graph = g;
    out.n = sets.starts.length;
    out.starts = sets.starts.slice();
    out.goals = sets.goals.slice();
    out.rejected = sets.rejected;
    var sched;
    try {
      var ps = OF.planning.plan(g, sets, { compat: o.compat, tiebreak: o.tiebreak, variant: variant });
      out.pathSet = ps;
      sched = runScheduler(ps.paths, o.method, o.compat, o.order, g, o);
    } catch (e) {
      return fail(out, e);
    }
    return finish(out, g, sched, out.starts, out.goals);
  }

  OF.PATH_SET_METHODS = PATH_SET_METHODS;
  OF.METHODS = PATH_SET_METHODS;
  OF.DEFAULT_BAND_SEED = DEFAULT_BAND_SEED;
  OF.idToXY = idToXY;
  OF.xyToId = xyToId;
  OF.listMaps = listMaps;
  OF.getMap = getMap;
  OF.getStage = getStage;
  OF.buildGraph = buildGraph;
  OF.solve = solve;
  OF.schedulePaths = schedulePaths;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
