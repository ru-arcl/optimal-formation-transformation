/* Shortest-path-set induced vertex ordering d_c (CDC'13 Lemma 7 / Theorem 8): port of
 * optimal_formation/ordering.py. Values are shifted per cluster to have minimum 0 (erratum P2). */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;

  function pathDistanceValues(q, length) {
    var d = new Map();
    var acc = 0;
    var prev = null;
    for (var k = 0; k < q.length; k++) {
      var u = q[k];
      if (k > 0) acc += length ? Math.trunc(length(prev, u)) : 1;
      if (d.has(u)) throw new J.ValueError('path visits ' + u + ' twice; not a shortest path');
      d.set(u, acc);
      prev = u;
    }
    return d;
  }

  function clusters(Q) {
    var parent = [];
    for (var i = 0; i < Q.length; i++) parent.push(i);
    function find(a) {
      while (parent[a] !== a) {
        parent[a] = parent[parent[a]];
        a = parent[a];
      }
      return a;
    }
    var owner = new Map();
    for (i = 0; i < Q.length; i++) {
      var q = Q[i];
      for (var k = 0; k < q.length; k++) {
        var u = q[k];
        if (!owner.has(u)) owner.set(u, i);
        var j = owner.get(u);
        if (j !== i) {
          var ri = find(i), rj = find(j);
          if (ri !== rj) parent[Math.max(ri, rj)] = Math.min(ri, rj);
        }
      }
    }
    var groups = new Map();
    for (i = 0; i < Q.length; i++) {
      var r = find(i);
      if (!groups.has(r)) groups.set(r, []);
      groups.get(r).push(i);
    }
    var keys = Array.from(groups.keys()).sort(function (a, b) { return a - b; });
    return keys.map(function (key) { return groups.get(key); });
  }

  function lemma7Merge(Q, cluster, length) {
    var todo = cluster.slice();
    var dc = new Map();
    if (todo.length === 0) return dc;
    var di = new Map();
    todo.forEach(function (i) { di.set(i, pathDistanceValues(Q[i], length)); });
    var first = todo.shift();
    di.get(first).forEach(function (val, u) { dc.set(u, val); });
    while (todo.length) {
      var k, j = -1, ustar;
      var hit = false;
      for (k = 0; k < todo.length; k++) {
        j = todo[k];
        var q = Q[j];
        ustar = undefined;
        for (var a = 0; a < q.length; a++) {
          if (dc.has(q[a])) { ustar = q[a]; break; }
        }
        if (ustar !== undefined) { hit = true; break; }
      }
      if (!hit) throw new J.ValueError('paths do not form a cluster');
      todo.splice(k, 1);
      var dj = di.get(j);
      var base = dc.get(ustar) - dj.get(ustar);
      var qj = Q[j];
      for (var b = 0; b < qj.length; b++) {
        if (!dc.has(qj[b])) dc.set(qj[b], base + dj.get(qj[b]));
      }
    }
    return dc;
  }

  function respects(dc, d) {
    if (d.size === 0) return true;
    var it = d.entries().next().value;
    var u0 = it[0], d0 = it[1];
    if (!dc.has(u0)) return false;
    var off = dc.get(u0) - d0;
    var ok = true;
    d.forEach(function (du, u) { if (!dc.has(u) || dc.get(u) - du !== off) ok = false; });
    return ok;
  }

  function checkRespectsAll(dc, Q, length) {
    for (var i = 0; i < Q.length; i++) {
      var q = Q[i];
      var d = pathDistanceValues(q, length);
      if (!respects(dc, d)) {
        var bad = q.filter(function (u) { return !dc.has(u); });
        if (bad.length) throw new J.ValueError('d_c undefined on vertex ' + bad[0] + ' of path ' + i);
        var off = dc.get(q[0]) - d.get(q[0]);
        var u = q.find(function (x) { return dc.get(x) - d.get(x) !== off; });
        throw new J.ValueError('no consistent vertex ordering: d_c does not respect d_' + i + ' at ' + u + ' ' +
          "(Q is not a distance-optimal shortest path set? CDC'13 Theorem 8 needs Properties 2-4)");
      }
    }
  }

  /** d_c as a Map vertex -> value. shift: "cluster" (default), "global" or null. */
  function distanceValues(Q, length, shift, doCheck) {
    if (shift === undefined) shift = 'cluster';
    if (doCheck === undefined) doCheck = true;
    var dc = new Map();
    var cls = clusters(Q);
    for (var c = 0; c < cls.length; c++) {
      var part = lemma7Merge(Q, cls[c], length);
      if (shift === 'cluster' && part.size) {
        var m = Infinity;
        part.forEach(function (x) { if (x < m) m = x; });
        part.forEach(function (x, u) { part.set(u, x - m); });
      }
      part.forEach(function (x, u) { dc.set(u, x); });
    }
    if (shift === 'global' && dc.size) {
      var mg = Infinity;
      dc.forEach(function (x) { if (x < mg) mg = x; });
      dc.forEach(function (x, u) { dc.set(u, x - mg); });
    } else if (shift !== null && shift !== 'cluster' && shift !== 'global') {
      throw new J.ValueError("shift must be 'cluster', 'global' or None");
    }
    if (doCheck) checkRespectsAll(dc, Q, length);
    return dc;
  }

  OF.ordering = {
    pathDistanceValues: pathDistanceValues,
    clusters: clusters,
    lemma7Merge: lemma7Merge,
    respects: respects,
    checkRespectsAll: checkRespectsAll,
    distanceValues: distanceValues
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
