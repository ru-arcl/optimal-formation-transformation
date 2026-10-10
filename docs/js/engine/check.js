/* Independent validators: port of the parts of optimal_formation/check.py the demo needs (meets,
 * head-ons, non-unit moves, BFS distances, l and the optimal total distance). Nothing here uses the
 * planning code: distances come from an own BFS, the optimum from an own min-cost assignment. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};

  /** [t, first robot, other robot, vertex] for every robot sharing a vertex at time t. */
  function findMeets(positions) {
    var out = [];
    for (var t = 0; t < positions.length; t++) {
      var occ = new Map();
      var pos = positions[t];
      for (var i = 0; i < pos.length; i++) {
        var o = occ.get(pos[i]);
        if (o !== undefined) out.push([t, o, i, pos[i]]);
        else occ.set(pos[i], i);
      }
    }
    return out;
  }

  /** [t, i, j] (i < j) for robots swapping along one edge during step t. */
  function findHeadOns(positions) {
    var out = [];
    for (var t = 1; t < positions.length; t++) {
      var prev = positions[t - 1], pos = positions[t];
      var n = Math.min(prev.length, pos.length);
      var moves = new Map();
      var i;
      for (i = 0; i < n; i++) if (prev[i] !== pos[i]) moves.set(prev[i] + ',' + pos[i], i);
      for (i = 0; i < n; i++) {
        if (prev[i] !== pos[i]) {
          var j = moves.get(pos[i] + ',' + prev[i]);
          if (j !== undefined && i < j) out.push([t, i, j]);
        }
      }
    }
    return out;
  }

  /** [t, robot, from, to] for every move between non-adjacent vertices. */
  function findNonUnitMoves(graph, positions) {
    var out = [];
    for (var t = 1; t < positions.length; t++) {
      var a = positions[t - 1], b = positions[t];
      for (var i = 0; i < Math.min(a.length, b.length); i++) {
        if (a[i] !== b[i] && graph.neighbors(a[i]).indexOf(b[i]) < 0) out.push([t, i, a[i], b[i]]);
      }
    }
    return out;
  }

  function bfsDistances(graph, source) {
    var dist = new Map();
    dist.set(source, 0);
    var q = [source], head = 0;
    while (head < q.length) {
      var v = q[head++];
      var ns = graph.hasVertex(v) ? graph.neighbors(v) : [];
      for (var i = 0; i < ns.length; i++) {
        if (!dist.has(ns[i])) {
          dist.set(ns[i], dist.get(v) + 1);
          q.push(ns[i]);
        }
      }
    }
    return dist;
  }

  /** d[i][j] = distance starts[i] -> goals[j] (null if unreachable). */
  function distanceMatrix(graph, starts, goals) {
    return starts.map(function (s) {
      var d = bfsDistances(graph, s);
      return goals.map(function (g) { return d.has(g) ? d.get(g) : null; });
    });
  }

  /** l = max dist(s, t); null if some pair is disconnected. */
  function ell(graph, starts, goals, dist) {
    dist = dist || distanceMatrix(graph, starts, goals);
    var best = 0;
    for (var i = 0; i < dist.length; i++) {
      for (var j = 0; j < dist[i].length; j++) {
        if (dist[i][j] === null) return null;
        if (dist[i][j] > best) best = dist[i][j];
      }
    }
    return best;
  }

  /** Minimum-cost perfect assignment (Hungarian, potentials); returns the total cost. */
  function minCostAssignmentTotal(cost) {
    var n = cost.length;
    var INF = Infinity;
    var u = new Float64Array(n + 1), v = new Float64Array(n + 1);
    var p = new Int32Array(n + 1), way = new Int32Array(n + 1);
    for (var i = 1; i <= n; i++) {
      p[0] = i;
      var j0 = 0;
      var minv = new Float64Array(n + 1).fill(INF);
      var used = new Uint8Array(n + 1);
      do {
        used[j0] = 1;
        var i0 = p[j0], delta = INF, j1 = 0;
        for (var j = 1; j <= n; j++) {
          if (!used[j]) {
            var cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
            if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
            if (minv[j] < delta) { delta = minv[j]; j1 = j; }
          }
        }
        for (j = 0; j <= n; j++) {
          if (used[j]) { u[p[j]] += delta; v[j] -= delta; } else { minv[j] -= delta; }
        }
        j0 = j1;
      } while (p[j0] !== 0);
      do {
        var jj = way[j0];
        p[j0] = p[jj];
        j0 = jj;
      } while (j0 !== 0);
    }
    var total = 0;
    for (var c = 1; c <= n; c++) if (p[c] !== 0) total += cost[p[c] - 1][c - 1];
    return total;
  }

  /** Minimum total distance from starts to goals (unlabeled); throws if a goal is unreachable. */
  function optimalTotalDistance(graph, starts, goals, dist) {
    if (starts.length !== goals.length) throw new OF.java.ValueError('|S| != |T|');
    var d = dist || distanceMatrix(graph, starts, goals);
    for (var i = 0; i < d.length; i++) {
      for (var j = 0; j < d[i].length; j++) {
        if (d[i][j] === null) throw new OF.java.ValueError('goal ' + goals[j] + ' unreachable from start ' + starts[i]);
      }
    }
    return Math.round(minCostAssignmentTotal(d));
  }

  OF.check = {
    findMeets: findMeets,
    findHeadOns: findHeadOns,
    findNonUnitMoves: findNonUnitMoves,
    bfsDistances: bfsDistances,
    distanceMatrix: distanceMatrix,
    ell: ell,
    minCostAssignmentTotal: minCostAssignmentTotal,
    optimalTotalDistance: optimalTotalDistance
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
