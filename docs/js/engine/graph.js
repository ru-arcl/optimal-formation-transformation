/* Graphs, grid builders, hole generators and start/goal sets: port of optimal_formation/graph.py.
 *
 * x = column, y = row, origin top-left, vertex id getId(x, y) = y*cols + x + 1 (no bounds check).
 * order="java": every adjacency set is a JavaHashSet receiving exactly the original sequence of
 * add/remove calls; order="sorted": ascending ids.
 */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;

  var COMPAT_MODES = ['original', 'fixed'];
  var ORDER_MODES = ['java', 'sorted'];

  function numSort(a) { return a.slice().sort(function (x, y) { return x - y; }); }

  function checkModes(compat, order) {
    if (COMPAT_MODES.indexOf(compat) < 0) throw new J.ValueError("compat must be one of ('original', 'fixed'), got '" + compat + "'");
    if (ORDER_MODES.indexOf(order) < 0) throw new J.ValueError("order must be one of ('java', 'sorted'), got '" + order + "'");
    if (compat === 'original' && order !== 'java') throw new J.ValueError('compat="original" requires order="java" (docs/DESIGN.md sec. 3)');
  }

  // ------------------------------------------------------------------ sorted set
  function SortedIntSet() {
    this.s = new Set();
    this.cache = null;
  }
  SortedIntSet.prototype.add = function (x) {
    if (this.s.has(x)) return false;
    this.s.add(x);
    this.cache = null;
    return true;
  };
  SortedIntSet.prototype.remove = function (x) {
    if (!this.s.has(x)) return false;
    this.s.delete(x);
    this.cache = null;
    return true;
  };
  SortedIntSet.prototype.has = function (x) { return this.s.has(x); };
  Object.defineProperty(SortedIntSet.prototype, 'size', { get: function () { return this.s.size; } });
  SortedIntSet.prototype.toList = function () {
    if (this.cache === null) this.cache = numSort(Array.from(this.s));
    return this.cache.slice();
  };

  // ------------------------------------------------------------------ Graph
  function Graph(rows, cols, order) {
    order = order || 'java';
    if (ORDER_MODES.indexOf(order) < 0) throw new J.ValueError("order must be one of ('java', 'sorted')");
    this.rows = rows || 0;
    this.cols = cols || 0;
    this.order = order;
    this.generic = false;
    this.coords = new Map();   // id -> [x, y] or null
    this.adj = new Map();      // id -> adjacency set
    this.rev = new Map();      // id -> Set of keys whose set contains id
    this.empty = new Set();    // keys of empty adjacency sets
    this.edgeCount = new Map(); // "a,b" -> multiplicity
    this.nbrCache = new Map();
  }

  Graph.prototype.getId = function (x, y) { return y * this.cols + x + 1; };
  Graph.prototype.xy = function (vid) { var c = this.coords.get(vid); return c === undefined ? null : c; };
  Graph.prototype.hasVertex = function (vid) { return this.coords.has(vid); };
  Graph.prototype.vertexIds = function () { return Array.from(this.coords.keys()); };
  Object.defineProperty(Graph.prototype, 'size', { get: function () { return this.coords.size; } });
  Graph.prototype.inBounds = function (x, y) { return x >= 0 && x < this.cols && y >= 0 && y < this.rows; };

  /** adjacencySetMap.get(id).toArray() (do not mutate the returned array). */
  Graph.prototype.neighbors = function (vid) {
    var c = this.nbrCache.get(vid);
    if (c === undefined) {
      var s = this.adj.get(vid);
      c = s === undefined ? [] : s.toList();
      this.nbrCache.set(vid, c);
    }
    return c;
  };
  Graph.prototype.hasAdjacencySet = function (vid) { return this.adj.has(vid); };

  Graph.prototype.newSet = function () { return this.order === 'java' ? new J.JavaHashSet() : new SortedIntSet(); };

  Graph.prototype.putSet = function (vid) {
    if (this.adj.has(vid)) this.deleteSet(vid);
    var s = this.newSet();
    this.adj.set(vid, s);
    this.empty.add(vid);
    this.nbrCache.delete(vid);
    return s;
  };

  Graph.prototype.setAdd = function (vid, s, x) {
    if (s.add(x)) {
      var r = this.rev.get(x);
      if (r === undefined) { r = new Set(); this.rev.set(x, r); }
      r.add(vid);
      this.empty.delete(vid);
      this.nbrCache.delete(vid);
    }
  };

  Graph.prototype.setRemove = function (vid, s, x) {
    if (s.remove(x)) {
      var r = this.rev.get(x);
      if (r !== undefined) r.delete(vid);
      if (s.size === 0) this.empty.add(vid);
      this.nbrCache.delete(vid);
    }
  };

  Graph.prototype.deleteSet = function (vid) {
    var s = this.adj.get(vid);
    if (s === undefined) return;
    this.adj.delete(vid);
    var xs = s.toList();
    for (var i = 0; i < xs.length; i++) {
      var r = this.rev.get(xs[i]);
      if (r !== undefined) r.delete(vid);
    }
    this.empty.delete(vid);
    this.nbrCache.delete(vid);
  };

  Graph.prototype.addVertex = function (vid, xy) {
    if (xy === undefined) xy = null;
    if (xy !== null || !this.coords.has(vid)) this.coords.set(vid, xy);
  };

  Graph.prototype.addDirectedEdge = function (a, b, xyA, xyB) {
    this.addVertex(a, xyA === undefined ? null : xyA);
    this.addVertex(b, xyB === undefined ? null : xyB);
    var s = this.adj.get(a);
    if (s === undefined) s = this.putSet(a);
    this.setAdd(a, s, b);
    var key = a + ',' + b;
    this.edgeCount.set(key, (this.edgeCount.get(key) || 0) + 1);
  };

  Graph.prototype.addUndirectedEdge = function (a, b) {
    this.addDirectedEdge(a, b);
    this.addDirectedEdge(b, a);
  };

  Graph.prototype.decrementEdgeCount = function (a, b) {
    var key = a + ',' + b;
    var count = this.edgeCount.get(key);
    if (count === undefined) {
      throw new J.JavaNullPointerException('decrementEdgeCount: no edge ' + a + ' -> ' + b + ' (Graph.java:107)');
    }
    if (count === 1) {
      this.edgeCount.delete(key);
      var s = this.adj.get(a);
      if (s === undefined) {
        throw new J.JavaNullPointerException('decrementEdgeCount: no adjacency set for ' + a + ' (Graph.java:110)');
      }
      this.setRemove(a, s, b);
      if (s.size === 0) this.deleteSet(a);
    } else {
      this.edgeCount.set(key, count - 1);
    }
  };

  Graph.prototype.removeVertex = function (vid) {
    this.coords.delete(vid);
    this.deleteSet(vid);
    var r = this.rev.get(vid);
    var holders = r === undefined ? [] : numSort(Array.from(r));
    for (var i = 0; i < holders.length; i++) {
      var k = holders[i];
      this.setRemove(k, this.adj.get(k), vid);
    }
    var empties = numSort(Array.from(this.empty));
    for (var j = 0; j < empties.length; j++) this.deleteSet(empties[j]);
    this.rev.delete(vid);
  };

  /** removeVertex(int row, int col): note the (row, col) order. */
  Graph.prototype.removeVertexRC = function (row, col) { this.removeVertex(this.getId(col, row)); };

  Graph.prototype.isConnectedWithoutVertex = function (vid, compat) {
    if (!this.adj.has(vid)) {
      if (compat === 'original') {
        throw new J.JavaNullPointerException('isConnectedWithoutVertex(' + vid + '): no neighbour set (Graph.java:323)');
      }
      return true;
    }
    var nbrs = this.neighbors(vid);
    if (nbrs.length === 1) return true;
    for (var i = 0; i < nbrs.length - 1; i++) {
      if (!this.connectedWithout(nbrs[i], nbrs[i + 1], vid)) return false;
    }
    return true;
  };

  Graph.prototype.connectedWithout = function (a, b, avoid) {
    var visited = new Set([avoid]);
    var queue = [a];
    var head = 0;
    while (head < queue.length) {
      var v = queue[head++];
      var ns = this.neighbors(v);
      for (var i = 0; i < ns.length; i++) {
        var n = ns[i];
        if (!visited.has(n)) {
          if (n === b) return true;
          queue.push(n);
          visited.add(n);
        }
      }
    }
    return false;
  };

  /** Grid cells [x, y] without a vertex (holes), sorted by id. */
  Graph.prototype.removedCells = function () {
    var out = [];
    for (var y = 0; y < this.rows; y++) {
      for (var x = 0; x < this.cols; x++) {
        if (!this.coords.has(this.getId(x, y))) out.push([x, y]);
      }
    }
    return out;
  };

  // ------------------------------------------------------------------ builders
  function create2DGridGraph(rows, cols, order, compat) {
    order = order || 'java';
    compat = compat || 'fixed';
    if (COMPAT_MODES.indexOf(compat) < 0) throw new J.ValueError("compat must be one of ('original', 'fixed')");
    var lr = cols > 1 || compat === 'original';
    var g = new Graph(rows, cols, order);
    var i, j;
    for (i = 0; i < rows; i++) for (j = 0; j < cols; j++) g.coords.set(g.getId(j, i), [j, i]);
    for (i = 0; i < rows; i++) {
      for (j = 0; j < cols; j++) {
        var vid = g.getId(j, i);
        var s = g.putSet(vid);
        g.setAdd(vid, s, vid - 1);
        g.setAdd(vid, s, vid + 1);
        g.setAdd(vid, s, vid - cols);
        g.setAdd(vid, s, vid + cols);
        if (i === 0) g.setRemove(vid, s, vid - cols);
        if (j === 0 && lr) g.setRemove(vid, s, vid - 1);
        if (i === rows - 1) g.setRemove(vid, s, vid + cols);
        if (j === cols - 1 && lr) g.setRemove(vid, s, vid + 1);
      }
    }
    var dead = [];
    g.rev.forEach(function (r, x) { if (r.size === 0) dead.push(x); });
    for (var k = 0; k < dead.length; k++) g.rev.delete(dead[k]);
    return g;
  }

  /** create2DGridGraph with the cells [x, y] removed one by one in the given order. */
  function gridWithHoles(rows, cols, holes, order, compat) {
    var g = create2DGridGraph(rows, cols, order, compat);
    g.generic = true;
    for (var i = 0; i < holes.length; i++) g.removeVertexRC(holes[i][1], holes[i][0]);
    return g;
  }

  function genericHoleRC(rows, cols) {
    var r2 = Math.floor(rows / 2), c2 = Math.floor(cols / 2), r4 = Math.floor(rows / 4), c4 = Math.floor(cols / 4);
    var r34 = Math.floor(rows * 3 / 4), c34 = Math.floor(cols * 3 / 4);
    return [
      [r2 - 1, c2 - 1], [r2 - 1, c2], [r2, c2 - 1], [r2, c2], [r2, c2 + 1], [r2 + 1, c2], [r2 + 1, c2 + 1],
      [r4 - 1, c4 - 1], [r4 - 1, c4], [r4, c4 - 1], [r4, c4],
      [r34, c34], [r34, c34 + 1], [r34 + 1, c34], [r34 + 1, c34 + 1],
      [r4 - 1, c34], [r4 - 1, c34 + 1], [r4, c34], [r4, c34 + 1],
      [r34, c4 - 1], [r34, c4], [r34 + 1, c4 - 1], [r34 + 1, c4]
    ];
  }

  /** Graph.createGeneric2DGridGraph: fixed blocks of holes. */
  function createGeneric2DGridGraph(rows, cols, order, compat) {
    var g = create2DGridGraph(rows, cols, order, compat);
    g.generic = true;
    var rc = genericHoleRC(rows, cols);
    for (var i = 0; i < rc.length; i++) g.removeVertexRC(rc[i][0], rc[i][1]);
    return g;
  }

  function anyRemovable(g, compat) {
    var ids = g.vertexIds();
    for (var i = 0; i < ids.length; i++) {
      var vid = ids[i];
      if (!g.hasAdjacencySet(vid) && compat === 'original') return true;
      if (g.isConnectedWithoutVertex(vid, compat)) return true;
    }
    return false;
  }

  /** Graph.createGeneric2DGridGraphWithHoles(rows, cols, pct): (int)(rows*cols*pct) random holes. */
  function createGeneric2DGridGraphWithHoles(rows, cols, percentObstacle, rng, compat, order) {
    compat = compat || 'fixed';
    order = order || 'java';
    checkModes(compat, order);
    var g = create2DGridGraph(rows, cols, order, compat);
    g.generic = true;
    var toRemove = Math.trunc(rows * cols * percentObstacle);
    var fails = 0;
    var checkEvery = 4 * rows * cols + 64;
    while (toRemove > 0) {
      var y = Math.floor(rng.random() * rows);
      var x = Math.floor(rng.random() * cols);
      var vid = g.getId(x, y);
      if (g.coords.has(vid) && g.isConnectedWithoutVertex(vid, compat)) {
        g.removeVertexRC(y, x);
        toRemove--;
        fails = 0;
        continue;
      }
      fails++;
      if (fails >= checkEvery) {
        fails = 0;
        if (!anyRemovable(g, compat)) {
          var msg = 'createGeneric2DGridGraphWithHoles: ' + toRemove + ' more vertices to remove but none is removable';
          if (compat === 'original') throw new J.OriginalCodeHang(msg + ' (Graph.java:385 loops forever)');
          throw new J.ValueError(msg);
        }
      }
    }
    return g;
  }

  /** Graph.createGeneric2DGridGraphWithHoles(rows, cols): the random band of the city maps.
   *  params (optional): {attempts: 60, y_min: 12, y_count: 5, x_count: 72}. */
  function createGeneric2DGridGraphWithBandHoles(rows, cols, rng, compat, order, params) {
    compat = compat || 'fixed';
    order = order || 'java';
    checkModes(compat, order);
    params = params || {};
    var attempts = params.attempts === undefined ? 60 : params.attempts;
    var yMin = params.y_min === undefined ? 12 : params.y_min;
    var yCount = params.y_count === undefined ? 5 : params.y_count;
    var xCount = params.x_count === undefined ? 72 : params.x_count;
    var g = create2DGridGraph(rows, cols, order, compat);
    g.generic = true;
    var width = compat === 'original' ? xCount : cols;
    for (var a = 0; a < attempts; a++) {
      var y = yMin + Math.floor(rng.random() * yCount);
      var x = Math.floor(rng.random() * width);
      var vid = g.getId(x, y);
      if (g.coords.has(vid) && g.isConnectedWithoutVertex(vid, compat)) g.removeVertexRC(y, x);
    }
    return g;
  }

  // ------------------------------------------------------------------ start / goal sets
  function StartGoalSets(graph, variant, compat, strict) {
    variant = variant || 'central';
    compat = compat || 'fixed';
    if (variant !== 'central' && variant !== 'distributed') throw new J.ValueError("variant must be 'central' or 'distributed'");
    if (COMPAT_MODES.indexOf(compat) < 0) throw new J.ValueError("compat must be one of ('original', 'fixed')");
    this.graph = graph;
    this.variant = variant;
    this.compat = compat;
    this.strict = !!strict;
    this.starts = [];
    this.goals = [];
    this.startSet = new J.JavaHashSet(null, 'identity');
    this.endSet = new J.JavaHashSet(null, 'identity');
    this.rejected = 0;
    this.rejectedPairs = [];
  }
  Object.defineProperty(StartGoalSets.prototype, 'length', { get: function () { return this.starts.length; } });

  StartGoalSets.prototype.startOrder = function () {
    return this.graph.order === 'sorted' ? numSort(this.starts) : this.startSet.toList();
  };
  StartGoalSets.prototype.goalOrder = function () {
    return this.graph.order === 'sorted' ? numSort(this.goals) : this.endSet.toList();
  };

  StartGoalSets.prototype.reject = function (reason, raw) {
    this.rejected++;
    this.rejectedPairs.push(raw ? raw.slice() : []);
    if (this.strict) throw new J.ValueError('addStartAndEnd rejected: ' + reason);
    return false;
  };

  StartGoalSets.prototype.add = function (sx, sy, ex, ey) {
    var g = this.graph;
    var raw = [sx, sy, ex, ey];
    if (this.compat === 'fixed' && !(g.inBounds(sx, sy) && g.inBounds(ex, ey))) {
      return this.reject('coordinates out of range: (' + sx + ',' + sy + ') -> (' + ex + ',' + ey + ')', raw);
    }
    return this.addIds(g.getId(sx, sy), g.getId(ex, ey), raw);
  };

  StartGoalSets.prototype.addIds = function (s, t, raw) {
    var g = this.graph;
    if (!raw) {
      var xs = g.xy(s), xt = g.xy(t);
      raw = (xs || [null, null]).concat(xt || [null, null]);
    }
    if (!g.coords.has(s) || !g.coords.has(t)) return this.reject('not a vertex: ' + s + ' -> ' + t, raw);
    if (this.startSet.has(s) || this.endSet.has(t)) return this.reject('start already used or goal already used', raw);
    if (this.variant === 'distributed' && (this.startSet.has(t) || this.endSet.has(s))) {
      return this.reject('start/goal sets must be disjoint (distributed variant)', raw);
    }
    this.startSet.add(s);
    this.endSet.add(t);
    this.starts.push(s);
    this.goals.push(t);
    return true;
  };

  StartGoalSets.prototype.addRandom = function (rng, rows, cols) {
    rows = rows === undefined || rows === null ? this.graph.rows : rows;
    cols = cols === undefined || cols === null ? this.graph.cols : cols;
    var xr = this.compat === 'original' ? rows : cols;
    var yr = this.compat === 'original' ? cols : rows;
    var strict = this.strict;
    this.strict = false;
    try {
      var attempts = 0, fails = 0, checkEvery = null;
      for (;;) {
        attempts++;
        var sx = Math.floor(rng.random() * xr);
        var sy = Math.floor(rng.random() * yr);
        var ex = Math.floor(rng.random() * xr);
        var ey = Math.floor(rng.random() * yr);
        if (this.add(sx, sy, ex, ey)) return attempts;
        fails++;
        if (checkEvery === null) checkEvery = 4 * Math.max(1, xr * yr) + 64;
        if (fails >= checkEvery) {
          fails = 0;
          if (!this.feasible(xr, yr)) {
            var msg = 'addRandomStartEnd: no admissible start/goal pair left (' + this.starts.length + ' placed)';
            if (this.compat === 'original') {
              var line = this.variant === 'distributed' ? 118 : 2811;
              throw new J.OriginalCodeHang(msg + ' (FormationControlSystem.java:' + line + ' loops forever)');
            }
            throw new J.ValueError(msg);
          }
        }
      }
    } finally {
      this.strict = strict;
    }
  };

  /** The vertices addRandomStartEnd can draw (getId(x, y) for x < xr, y < yr). */
  StartGoalSets.prototype.drawable = function (xr, yr) {
    var g = this.graph;
    var drawable = new Set();
    for (var x = 0; x < xr; x++) {
      for (var y = 0; y < yr; y++) {
        if (this.compat === 'fixed' && !g.inBounds(x, y)) continue;
        var vid = g.getId(x, y);
        if (g.coords.has(vid)) drawable.add(vid);
      }
    }
    return drawable;
  };

  StartGoalSets.prototype.feasible = function (xr, yr) {
    var self = this;
    var d = Array.from(this.drawable(xr, yr));
    if (this.variant === 'distributed') {
      return d.some(function (v) { return !self.startSet.has(v) && !self.endSet.has(v); });
    }
    return d.some(function (v) { return !self.startSet.has(v); }) && d.some(function (v) { return !self.endSet.has(v); });
  };

  /** The GUI's seeded random set-up: grid (optionally (int)(rows*cols*holeFraction) random holes), then
   *  n addRandomStartEnd calls, all from Math.random() re-seeded with `seed` (or the given rng). */
  function randomGridInstance(rows, cols, n, opts) {
    opts = opts || {};
    var compat = opts.compat || 'fixed';
    var order = opts.order || 'java';
    checkModes(compat, order);
    var rng = opts.rng;
    if (!rng) {
      if (opts.seed === undefined || opts.seed === null) throw new J.ValueError('give seed or rng');
      rng = J.mathRandomGenerator(opts.seed);
    }
    var holeFraction = opts.holeFraction === undefined ? 0.2 : opts.holeFraction;
    var g = opts.holes ? createGeneric2DGridGraphWithHoles(rows, cols, holeFraction, rng, compat, order)
      : create2DGridGraph(rows, cols, order, compat);
    var variant = opts.variant || 'central';
    var sets = new StartGoalSets(g, variant, compat);
    // More pairs requested than can ever fit: report the certain hang (Q11) before drawing
    // (graph.py random_grid_instance; feasible runs and the draw sequence are unchanged).
    var drawable = compat === 'original' ? sets.drawable(rows, cols) : sets.drawable(cols, rows);
    var freeS = drawable.size, freeT = drawable.size, fresh = drawable.size;
    for (var i = 0; i < n; i++) {
      var cap = variant === 'distributed' ? fresh : Math.min(freeS, freeT);
      if (n - i > cap) {
        var msg = 'addRandomStartEnd: ' + n + ' start/goal pairs requested but at most ' + (i + cap) + ' fit (' + i + ' placed)';
        if (compat === 'original') {
          throw new J.OriginalCodeHang(msg + ' (FormationControlSystem.java:' + (variant === 'distributed' ? 118 : 2811) + ' loops forever)');
        }
        throw new J.ValueError(msg);
      }
      sets.addRandom(rng, rows, cols);
      var s = sets.starts[sets.starts.length - 1], t = sets.goals[sets.goals.length - 1];
      freeS--;
      freeT--;
      fresh -= s === t ? 1 : 2;
    }
    return { graph: g, sets: sets };
  }

  OF.graph = {
    COMPAT_MODES: COMPAT_MODES,
    ORDER_MODES: ORDER_MODES,
    checkModes: checkModes,
    numSort: numSort,
    Graph: Graph,
    SortedIntSet: SortedIntSet,
    create2DGridGraph: create2DGridGraph,
    gridWithHoles: gridWithHoles,
    genericHoleRC: genericHoleRC,
    createGeneric2DGridGraph: createGeneric2DGridGraph,
    createGeneric2DGridGraphWithHoles: createGeneric2DGridGraphWithHoles,
    createGeneric2DGridGraphWithBandHoles: createGeneric2DGridGraphWithBandHoles,
    StartGoalSets: StartGoalSets,
    randomGridInstance: randomGridInstance
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
