/* Maximum-weight perfect bipartite matching: port of optimal_formation/matching.py (the reconstructed
 * BipartiteMatcher stub). Same double arithmetic in the same order, same tie-breaks:
 * "hungarian" (rows in index order, lowest column wins slack ties, earliest row keeps predecessor
 * ties) and "lexmin" (lexicographically smallest optimal assignment). */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};

  var MODES = ['hungarian', 'lexmin'];

  function BipartiteMatcher(n) { this.reset(n); }

  BipartiteMatcher.prototype.reset = function (n) {
    if (n < 0) throw new Error('n must be >= 0');
    this.n = n;
    this.weights = [];
    for (var i = 0; i < n; i++) this.weights.push(new Float64Array(n));
  };

  BipartiteMatcher.prototype.setWeight = function (i, j, w) {
    w = +w;
    if (!isFinite(w)) throw new Error('weight must be finite: ' + w);
    this.weights[i][j] = w;
  };

  BipartiteMatcher.prototype.getMatching = function (mode) {
    mode = mode || 'hungarian';
    if (mode === 'lexmin') return this.lexmin();
    if (mode !== 'hungarian') throw new Error('unknown tie-break mode ' + mode);
    return this.solve().match;
  };

  BipartiteMatcher.prototype.solve = function () {
    var n = this.n;
    var cost = [new Float64Array(n + 1)];
    var i, j;
    for (i = 0; i < n; i++) {
      var row = new Float64Array(n + 1);
      for (j = 0; j < n; j++) row[j + 1] = -this.weights[i][j];
      cost.push(row);
    }
    var u = new Float64Array(n + 1);
    var v = new Float64Array(n + 1);
    var p = new Int32Array(n + 1);
    var way = new Int32Array(n + 1);
    var minv = new Float64Array(n + 1);
    var used = new Uint8Array(n + 1);
    for (i = 1; i <= n; i++) {
      p[0] = i;
      var j0 = 0;
      minv.fill(Infinity);
      used.fill(0);
      for (;;) {
        used[j0] = 1;
        var i0 = p[j0];
        var crow = cost[i0];
        var ui0 = u[i0];
        var delta = Infinity;
        var j1 = -1;
        for (j = 1; j <= n; j++) {
          if (!used[j]) {
            var cur = crow[j] - ui0 - v[j];
            if (cur < minv[j]) {
              minv[j] = cur;
              way[j] = j0;
            }
            if (minv[j] < delta) {
              delta = minv[j];
              j1 = j;
            }
          }
        }
        for (j = 0; j <= n; j++) {
          if (used[j]) {
            u[p[j]] += delta;
            v[j] -= delta;
          } else {
            minv[j] -= delta;
          }
        }
        j0 = j1;
        if (p[j0] === 0) break;
      }
      for (;;) {
        var jj = way[j0];
        p[j0] = p[jj];
        j0 = jj;
        if (j0 === 0) break;
      }
    }
    var match = new Array(n);
    for (j = 0; j < n; j++) match[j] = 0;
    for (j = 1; j <= n; j++) if (p[j] !== 0) match[p[j] - 1] = j - 1;
    return { match: match, u: Array.from(u.subarray(1)), v: Array.from(v.subarray(1)) };
  };

  BipartiteMatcher.prototype.lexmin = function () {
    var sol = this.solve();
    var match = sol.match, u = sol.u, v = sol.v;
    var n = this.n;
    if (n === 0) return match;
    var w = this.weights;
    var maxAbs = 1.0;
    var i, j;
    for (i = 0; i < n; i++) for (j = 0; j < n; j++) maxAbs = Math.max(maxAbs, Math.abs(w[i][j]));
    var eps = 1e-9 * maxAbs;
    var tight = [];
    for (i = 0; i < n; i++) {
      var tr = new Uint8Array(n);
      for (j = 0; j < n; j++) tr[j] = Math.abs(-w[i][j] - u[i] - v[j]) <= eps ? 1 : 0;
      tight.push(tr);
    }
    var rowToCol = match.slice();
    var colToRow = new Array(n);
    for (i = 0; i < n; i++) colToRow[rowToCol[i]] = i;
    var rowFixed = new Uint8Array(n);
    var colFixed = new Uint8Array(n);
    for (i = 0; i < n; i++) {
      for (j = 0; j < n; j++) {
        if (!tight[i][j] || colFixed[j]) continue;
        if (rowToCol[i] === j) break;
        var target = rowToCol[i];
        var r0 = colToRow[j];
        var parentRow = new Int32Array(n);
        var seenRow = new Uint8Array(n);
        seenRow[r0] = 1;
        parentRow[r0] = -1;
        var endRow = -1;
        var queue = [r0];
        var qh = 0;
        while (qh < queue.length && endRow < 0) {
          var x = queue[qh++];
          for (var c = 0; c < n; c++) {
            if (!tight[x][c] || colFixed[c] || c === j) continue;
            if (c === rowToCol[x]) continue;
            if (c === target) {
              endRow = x;
              break;
            }
            var y = colToRow[c];
            if (y === i || rowFixed[y] || seenRow[y]) continue;
            seenRow[y] = 1;
            parentRow[y] = x;
            queue.push(y);
          }
        }
        if (endRow < 0) continue;
        var xr = endRow;
        var newCol = target;
        while (xr !== -1) {
          var old = rowToCol[xr];
          rowToCol[xr] = newCol;
          colToRow[newCol] = xr;
          newCol = old;
          xr = parentRow[xr];
        }
        rowToCol[i] = j;
        colToRow[j] = i;
        break;
      }
      rowFixed[i] = 1;
      colFixed[rowToCol[i]] = 1;
    }
    return rowToCol;
  };

  function maxWeightMatching(weights, mode) {
    var n = weights.length;
    var bm = new BipartiteMatcher(n);
    for (var i = 0; i < n; i++) {
      if (weights[i].length !== n) throw new Error('weight matrix must be square');
      for (var j = 0; j < n; j++) bm.setWeight(i, j, weights[i][j]);
    }
    return bm.getMatching(mode);
  }

  function minCostMatching(lengths, mode) {
    return maxWeightMatching(lengths.map(function (row) {
      return row.map(function (x) { return 10000 - Math.trunc(x); });
    }), mode);
  }

  OF.matching = {
    MODES: MODES,
    BipartiteMatcher: BipartiteMatcher,
    maxWeightMatching: maxWeightMatching,
    minCostMatching: minCostMatching
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
