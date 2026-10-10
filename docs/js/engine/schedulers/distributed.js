/* CDC'13 Schedule 12 as implemented in the original code (distributedSchedule, lazy goal switch).
 * Port of optimal_formation/schedulers/distributed.py. compat="original": exact, including the
 * double grant (Q2) and the HashSet<Integer> orders (forwardMovableSet / forwardRequestMap are
 * cleared, not re-created, so their capacity persists, Q18); compat="fixed": the free-vertex grant
 * is memoized per vertex and step. order="sorted": ascending agent indices instead of Java orders. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var S = OF.schedulers = OF.schedulers || {};

  var DEFAULT_MAX_STEPS = 10000;
  var NO_PROGRESS_LIMIT = 50;

  // Python list semantics where the original can only fail after a collision corrupted its state
  function head(p) {
    if (p.length === 0) throw new J.IndexError('list index out of range');
    return p[0];
  }
  function popFront(p) {
    if (p.length === 0) throw new J.IndexError('pop from empty list');
    return p.shift();
  }

  function validateDistinct(starts, goals) {
    var groups = [['start', starts], ['goal', goals]];
    for (var g = 0; g < 2; g++) {
      var seen = new Set();
      var vs = groups[g][1];
      for (var i = 0; i < vs.length; i++) {
        if (seen.has(vs[i])) throw new J.ValueError(groups[g][0] + 's must be distinct vertices; ' + vs[i] + ' appears twice');
        seen.add(vs[i]);
      }
    }
  }

  /** compat="fixed" input check (distributed.py _validate_paths): distinct starts and goals, simple
   *  paths, an acyclic union of the path edges. */
  function validatePaths(paths) {
    validateDistinct(paths.map(function (p) { return p[0]; }), paths.map(function (p) { return p[p.length - 1]; }));
    for (var k = 0; k < paths.length; k++) {
      var p = paths[k];
      for (var a = 0; a + 1 < p.length; a++) {
        if (p[a] === p[a + 1]) {
          throw new J.ValueError('path ' + k + ' repeats a vertex consecutively (a wait); Schedule 12 needs simple paths');
        }
      }
      if (new Set(p).size !== p.length) {
        throw new J.ValueError('path ' + k + ' is not simple (it visits a vertex twice); Schedule 12 needs simple paths');
      }
    }
    var cycle = OF.planning.directedCycle(paths);
    if (cycle) {
      throw new J.ValueError("the paths' edges contain the directed cycle " + cycle.join(' -> ') +
        '; Schedule 12 needs a distance-optimal path set');
    }
  }

  function firstInJavaIntSet(elems) {
    var s = new J.JavaHashSet();
    for (var i = 0; i < elems.length; i++) s.add(elems[i]);
    return s.toList()[0];
  }

  function DistributedSchedule(paths, compat, order) {
    compat = compat || 'fixed';
    order = order || 'java';
    OF.graph.checkModes(compat, order);
    this.compat = compat;
    this.order = order;
    this.paths = paths.map(function (p) { return p.slice(); });
    if (this.paths.some(function (p) { return p.length === 0; })) throw new J.ValueError('every path needs at least one vertex');
    if (compat === 'fixed') validatePaths(this.paths);
    this.n = this.paths.length;
    this.moves = 0;
    this.justDone = false;
    this.initialPathPlanned = false;
    this.goalMap = new Map();
    for (var i = 0; i < this.n; i++) this.goalMap.set(i, this.paths[i][this.paths[i].length - 1]);
    this.log = [];
    if (order === 'java') {
      this.requestsMap = new J.JavaHashMap('int');
      this.movable = new J.JavaHashSet();
    } else {
      this.requestsMap = new Map();
      this.movable = new Set();
    }
    this.checked = new Set();
    this.granted = new Map();
    this.swaps = [];
    this.occupied = new Set();
    this.occupant = new Map();
  }

  DistributedSchedule.prototype.positions = function () {
    return this.paths.map(function (p) { return p.length ? p[0] : -1; });
  };
  DistributedSchedule.prototype.isAllDone = function () {
    return this.paths.every(function (p) { return p.length <= 1; });
  };
  DistributedSchedule.prototype.drainLog = function () {
    var out = this.log;
    this.log = [];
    return out;
  };
  DistributedSchedule.prototype.append = function (text) {
    var lines = text.split('\n');
    for (var i = 0; i < lines.length; i++) if (lines[i]) this.log.push(lines[i]);
  };
  DistributedSchedule.prototype.requests = function () {
    if (this.order === 'java') return this.requestsMap.items();
    return Array.from(this.requestsMap.entries()).sort(function (a, b) { return a[0] - b[0]; });
  };
  DistributedSchedule.prototype.movers = function () {
    if (this.order === 'java') return this.movable.toList();
    return Array.from(this.movable).sort(function (a, b) { return a - b; });
  };

  DistributedSchedule.prototype.runSimulation = function () {
    if (!this.isAllDone()) {
      if (!this.initialPathPlanned) {
        for (var i = 0; i < this.n; i++) this.goalMap.set(i, this.paths[i][this.paths[i].length - 1]);
        this.append('Updating targets for agents to achieve distance optimality.\n');
        this.initialPathPlanned = true;
        return false;
      }
      this.moves++;
      this.step();
      return true;
    }
    if (!this.justDone) {
      this.justDone = true;
      this.append('Total number of steps: ' + this.moves + '\n\n');
    }
    return false;
  };

  DistributedSchedule.prototype.step = function () {
    try {
      var occ = new Set();
      for (var a = 0; a < this.paths.length; a++) occ.add(head(this.paths[a]));
      this.occupied = occ;
      this.occupant = new Map();
      for (var p = 0; p < this.paths.length; p++) {
        var v = head(this.paths[p]);
        if (!this.occupant.has(v)) this.occupant.set(v, p);
      }
      this.swaps = [];
      this.forward();
      this.backward();
    } catch (e) {
      if (e instanceof J.IndexError) throw new J.JavaIndexOutOfBoundsException('distributedSchedule: ' + e.message);
      throw e;
    }
  };

  DistributedSchedule.prototype.lastSwaps = function () {
    return this.swaps.map(function (s) { return s.slice(); });
  };

  DistributedSchedule.prototype.forward = function () {
    this.requestsMap.clear();
    this.movable.clear();
    this.checked.clear();
    this.granted.clear();
    for (var i = 0; i < this.n; i++) this.singleForwardCheck(i);
  };

  DistributedSchedule.prototype.singleForwardCheck = function (i) {
    var paths = this.paths;
    for (;;) {
      if (paths[i].length <= 1 || this.checked.has(i)) return;
      this.checked.add(i);
      var nxt = paths[i][1];
      if (!this.occupied.has(nxt)) {
        this.twoStepCheck(i);
        return;
      }
      var p = this.occupant.get(nxt);
      if (p === undefined) return;
      if (this.order === 'java') this.requestsMap.put(p, i); else this.requestsMap.set(p, i);
      if (paths[p].length === 1) {
        this.append('Goals for agents ' + (i + 1) + ' and ' + (p + 1) + ' will be switched.\n');
        this.swaps.push([i, p]);
        var tmp = paths[i];
        paths[i] = paths[p];
        paths[p] = tmp;
        paths[i].unshift(head(paths[p]));
        popFront(paths[p]);
        this.goalMap.set(i, paths[i][paths[i].length - 1]);
        this.goalMap.set(p, paths[p][paths[p].length - 1]);
      }
      i = p;
    }
  };

  DistributedSchedule.prototype.twoStepCheck = function (i) {
    var nxt = this.paths[i][1];
    if (this.compat === 'fixed' && this.granted.has(nxt)) return;
    var contenders = [];
    for (var p = 0; p < this.paths.length; p++) {
      var path = this.paths[p];
      if (path.length > 1 && path[1] === nxt) contenders.push(p);
    }
    var winner = this.order === 'java' ? firstInJavaIntSet(contenders) : contenders[0];
    if (this.compat === 'fixed') this.granted.set(nxt, winner);
    this.movable.add(winner);
  };

  DistributedSchedule.prototype.backward = function () {
    var paths = this.paths;
    var movers = this.movers();
    for (var m = 0; m < movers.length; m++) {
      var i = movers[m];
      this.append('Agent ' + (i + 1) + ' will move.\n');
      popFront(paths[i]);
      var cur = i;
      for (;;) {
        var nxt = this.order === 'java' ? this.requestsMap.get(cur) : (this.requestsMap.has(cur) ? this.requestsMap.get(cur) : null);
        if (nxt === null || nxt === undefined) break;
        cur = nxt;
        if (paths[cur].length > 1) {
          this.append('Agent ' + (cur + 1) + ' will move.\n');
          popFront(paths[cur]);
        } else {
          break;
        }
      }
    }
  };

  /** The golden recorder's loop: one planning tick, then one tick per step until done, maxSteps
   *  steps (null = no cap, 0 = plan only) or idleLimit steps without any change. */
  DistributedSchedule.prototype.run = function (maxSteps, idleLimit, graph) {
    if (maxSteps === undefined) maxSteps = DEFAULT_MAX_STEPS;
    if (idleLimit === undefined) idleLimit = NO_PROGRESS_LIMIT;
    if (graph === undefined) graph = null;
    var self = this;
    var steps = [this.positions()];
    var events = [];
    var startPaths = this.paths.map(function (p) { return p.slice(); });
    var runLog = [];
    var t = 0;
    var idle = 0;
    var terminated = 'done';

    function result() {
      var res = new S.Schedule({ positions: steps, paths: startPaths, scheduler: 'distributed', compat: self.compat,
        terminated: terminated, fcsMoves: self.moves, events: events, log: runLog, graph: graph });
      res.finalPaths = self.paths.map(function (p) { return p.slice(); });
      return res;
    }

    function tick() {
      self.runSimulation();
      if (self.compat === 'original') {
        try {
          S.originalRender(graph, 'distributed');
        } catch (e) {
          if (e instanceof J.OriginalCodeError) {
            Array.prototype.push.apply(runLog, self.drainLog());
            var res = result();
            res.terminated = 'exception';
            e.schedule = res;
          }
          throw e;
        }
      }
    }

    if (maxSteps !== 0) {
      tick();
      Array.prototype.push.apply(runLog, this.drainLog());
    }
    for (;;) {
      if (maxSteps === 0) {
        terminated = 'plan_only';
        break;
      }
      if (this.justDone) {
        terminated = 'done';
        break;
      }
      if (maxSteps !== null && t >= maxSteps) {
        terminated = 'step_cap';
        break;
      }
      tick();
      if (this.justDone) {
        Array.prototype.push.apply(runLog, this.drainLog());
        terminated = 'done';
        break;
      }
      t++;
      var pos = this.positions();
      idle = S.sameRow(pos, steps[steps.length - 1]) ? idle + 1 : 0;
      steps.push(pos);
      events.push({ t: t, swaps: this.lastSwaps(), requests: this.requests(), movers: this.movers(), log: this.drainLog() });
      if (this.compat === 'fixed' && idle) {
        // valid input always makes progress (distributed.py run): this proves invalid input
        terminated = 'no_progress';
        Array.prototype.push.apply(runLog, this.drainLog());
        var err = new J.ValueError('distributed: no agent can move at t=' + t + ' although not all are at their ' +
          'goals; the paths are not a distance-optimal path set');
        err.schedule = result();
        throw err;
      }
      if (idle >= idleLimit) {
        terminated = 'no_progress';
        break;
      }
    }
    Array.prototype.push.apply(runLog, this.drainLog());
    return result();
  };

  /** opts: {compat, order, maxSteps, idleLimit, graph}. */
  function distributedSchedule(paths, opts) {
    opts = opts || {};
    return new DistributedSchedule(paths, opts.compat, opts.order).run(opts.maxSteps, opts.idleLimit, opts.graph);
  }

  S.DistributedSchedule = DistributedSchedule;
  S.distributedSchedule = distributedSchedule;
  S.DEFAULT_MAX_STEPS = DEFAULT_MAX_STEPS;
  S.NO_PROGRESS_LIMIT = NO_PROGRESS_LIMIT;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
