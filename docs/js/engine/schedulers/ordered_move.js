/* orderedMove: the scheduler of the CDC'12 GUI, Tables I/III and the demo video.
 * Port of optimal_formation/schedulers/ordered_move.py. compat="original": exact, including the
 * meet bug (Q1); compat="fixed": hand-offs + fixpoint cancellation, identical to the original
 * whenever the original run has no collision. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var S = OF.schedulers = OF.schedulers || {};

  function roundOriginal(cur) {
    var moved = false;
    var occupied = new Set();
    for (var i = 0; i < cur.length; i++) {
      var p = cur[i];
      if (p.length === 1) {
        occupied.add(p[0]);
        continue;
      }
      if (!occupied.has(p[1])) {
        p.shift();
        moved = true;
      }
      occupied.add(p[0]);
    }
    return moved;
  }

  function handoffs(cur, t, events) {
    var finishedAt = new Map();
    var k;
    for (k = 0; k < cur.length; k++) if (cur[k].length === 1) finishedAt.set(cur[k][0], k);
    if (finishedAt.size === 0) return;
    var work = [];
    for (var i = 0; i < cur.length; i++) if (cur[i].length > 1) work.push(i);
    while (work.length) {
      i = work.shift();
      var p = cur[i];
      for (var idx = 1; idx < p.length; idx++) {
        k = finishedAt.get(p[idx]);
        if (k === undefined) continue;
        var v = p[idx];
        cur[k] = p.slice(idx);
        cur[i] = p.slice(0, idx + 1);
        finishedAt.delete(v);
        events.push({ t: t, handoff: [i, k], vertex: v });
        if (cur[k].length > 1) work.push(k);
        break;
      }
    }
  }

  function roundFixed(cur) {
    var n = cur.length;
    var target = new Array(n);
    var occupied = new Set();
    var i;
    for (i = 0; i < n; i++) {
      var p = cur[i];
      if (p.length > 1 && !occupied.has(p[1])) {
        target[i] = p[1];
        occupied.add(p[1]);
      } else {
        target[i] = null;
        occupied.add(p[0]);
      }
    }
    var holder = new Map();
    for (i = 0; i < n; i++) holder.set(cur[i][0], i);
    var changed = true;
    while (changed) {
      changed = false;
      for (i = 0; i < n; i++) {
        var v = target[i];
        if (v === null) continue;
        var h = holder.get(v);
        if (h === undefined || h === i) continue;
        if (target[h] === null) {
          target[i] = null;
          changed = true;
        } else if (target[h] === cur[i][0]) {
          target[i] = target[h] = null;
          changed = true;
        }
      }
    }
    var moved = false;
    for (i = 0; i < n; i++) {
      if (target[i] !== null) {
        cur[i].shift();
        moved = true;
      }
    }
    return moved;
  }

  function orderedMoveRound(cur, compat, t, events) {
    if (compat === 'original') return roundOriginal(cur);
    if (compat !== 'fixed') throw new J.ValueError("compat must be 'original' or 'fixed'");
    handoffs(cur, t || 0, events || []);
    return roundFixed(cur);
  }

  function render(sched, graph) {
    try {
      S.originalRender(graph, 'central');
    } catch (e) {
      if (e instanceof J.OriginalCodeError) {
        sched.terminated = 'exception';
        e.schedule = sched;
      }
      throw e;
    }
  }

  /** Run orderedMove until every robot is at its goal. opts: {compat, graph, maxSteps (default
   *  10000, null = no cap, 0 = plan only), idleLimit (default 50)}. */
  function orderedMove(paths, opts) {
    opts = opts || {};
    var compat = opts.compat || 'fixed';
    var graph = opts.graph === undefined ? null : opts.graph;
    var maxSteps = opts.maxSteps === undefined ? 10000 : opts.maxSteps;
    var idleLimit = opts.idleLimit === undefined ? 50 : opts.idleLimit;
    if (compat !== 'original' && compat !== 'fixed') throw new J.ValueError("compat must be 'original' or 'fixed'");
    var k;
    for (k = 0; k < paths.length; k++) if (paths[k].length === 0) throw new J.ValueError('path ' + k + ' is empty');
    if (compat === 'fixed') {
      var heads = new Set(paths.map(function (p) { return p[0]; }));
      var tails = new Set(paths.map(function (p) { return p[p.length - 1]; }));
      if (heads.size !== paths.length || tails.size !== paths.length) {
        throw new J.ValueError('ordered_move: starts and goals must be distinct vertices');
      }
    }
    var cur = paths.map(function (p) { return p.slice(); });
    var positions = [cur.map(function (p) { return p[0]; })];
    var events = [];
    var moves = 0;
    var idle = 0;
    var sched = new S.Schedule({ positions: positions, paths: paths.map(function (p) { return p.slice(); }), graph: graph,
      scheduler: 'ordered_move', compat: compat, events: events });
    var t = 0;
    for (;;) {
      if (maxSteps !== null && t >= maxSteps) {
        sched.terminated = maxSteps > 0 ? 'step_cap' : 'plan_only';
        break;
      }
      if (cur.every(function (p) { return p.length <= 1; })) {
        sched.terminated = 'done';
        sched.log.push('Total number of steps: ' + moves);
        sched.fcsMoves = moves;
        if (compat === 'original') render(sched, graph);
        break;
      }
      var moved = orderedMoveRound(cur, compat, t + 1, events);
      if (moved) moves++;
      sched.fcsMoves = moves;
      if (compat === 'original') render(sched, graph);
      t++;
      positions.push(cur.map(function (p) { return p[0]; }));
      if (compat === 'fixed') {
        if (moved) continue;
        sched.terminated = 'no_progress';
        var err = new J.ValueError('ordered_move: no robot can move at t=' + t + ' although not all are at their goals; ' +
          'the paths are not a distance-optimal path set');
        err.schedule = sched;
        throw err;
      }
      idle = S.sameRow(positions[positions.length - 1], positions[positions.length - 2]) ? idle + 1 : 0;
      if (idle >= idleLimit) {
        sched.terminated = 'no_progress';
        break;
      }
    }
    sched.fcsMoves = moves;
    return sched;
  }

  S.orderedMove = orderedMove;
  S.orderedMoveRound = orderedMoveRound;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
