/* CDC'13 Algorithm 2 (SCHEDULESHORTESTPATHS) with eager goal switch; not in the original code.
 * Port of optimal_formation/schedulers/algorithm2.py (ambiguities resolved as documented there:
 * parked agents keep their vertex first, the switch fires on arrival, closest partner, d_c ties by
 * tieBreak "low" (default) or "high"). */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var S = OF.schedulers = OF.schedulers || {};

  var TIE_BREAKS = ['low', 'high'];

  function switchParked(routes, t, log, busy) {
    for (;;) {
      var ahead = new Map(); // vertex -> [distance k, path j]
      var j, k, i;
      for (j = 0; j < routes.length; j++) {
        var r = routes[j];
        for (k = 1; k < r.length; k++) {
          var best = ahead.get(r[k]);
          if (best === undefined || k < best[0] || (k === best[0] && j < best[1])) ahead.set(r[k], [k, j]);
        }
      }
      var fired = false;
      for (i = 0; i < routes.length; i++) {
        var ri = routes[i];
        if (ri.length === 1 && ahead.has(ri[0]) && !(busy && busy[i])) {
          var w = ri[0];
          var kj = ahead.get(w);
          k = kj[0];
          j = kj[1];
          routes[i] = [w].concat(routes[j].slice(k + 1));
          routes[j] = routes[j].slice(0, k + 1);
          log.push([t, i, j, w]);
          fired = true;
          break;
        }
      }
      if (!fired) return;
    }
  }

  /** opts: {dc (Map), tieBreak ("low"|"high"), length, graph}. */
  function algorithm2(Q, opts) {
    opts = opts || {};
    var tieBreak = opts.tieBreak || 'low';
    if (TIE_BREAKS.indexOf(tieBreak) < 0) throw new J.ValueError("tie_break must be one of ('low', 'high')");
    var routes = Q.map(function (q) { return q.slice(); });
    var n = routes.length;
    if (routes.some(function (r) { return r.length === 0; })) throw new J.ValueError('every path needs at least one vertex');
    var heads = new Set(routes.map(function (r) { return r[0]; }));
    var tails = new Set(routes.map(function (r) { return r[r.length - 1]; }));
    if (heads.size !== n || tails.size !== n) throw new J.ValueError("heads and tails must be distinct (CDC'13 Property 2)");
    var dc = opts.dc || OF.ordering.distanceValues(routes, opts.length);
    var sign = tieBreak === 'low' ? 1 : -1;
    var res = new S.Schedule({ positions: [routes.map(function (r) { return r[0]; })], paths: Q.map(function (q) { return q.slice(); }),
      graph: opts.graph === undefined ? null : opts.graph, scheduler: 'algorithm2', compat: 'fixed' });
    res.switches = [];
    res.dc = dc;
    var budget = 0;
    routes.forEach(function (r) { budget += r.length - 1; });
    var t = 0;
    while (routes.some(function (r) { return r.length > 1; })) {
      t++;
      if (t > budget) throw new Error('Algorithm 2 exceeded ' + budget + ' steps');
      switchParked(routes, t, res.switches);
      var assigned = new Map();
      var i;
      for (i = 0; i < routes.length; i++) if (routes[i].length === 1) assigned.set(routes[i][0], i);
      var cands = [];
      for (i = 0; i < routes.length; i++) if (routes[i].length > 1) cands.push(i);
      var key = new Map();
      cands.forEach(function (c) { key.set(c, dc.get(routes[c][1])); });
      cands.sort(function (a, b) {
        var da = -key.get(a), db = -key.get(b);
        if (da !== db) return da < db ? -1 : 1;
        return sign * a - sign * b;
      });
      var moved = 0;
      for (var c = 0; c < cands.length; c++) {
        i = cands[c];
        var nxt = routes[i][1];
        if (!assigned.has(nxt)) {
          assigned.set(nxt, i);
          routes[i].shift();
          moved++;
        } else {
          var cur = routes[i][0];
          if (assigned.has(cur)) throw new Error('ordering violated: vertex ' + cur + ' assigned twice at t=' + t);
          assigned.set(cur, i);
        }
      }
      if (moved === 0) throw new Error('Algorithm 2 made no progress at t=' + t);
      res.positions.push(routes.map(function (r) { return r[0]; }));
    }
    res.events = res.switches.map(function (s) { return { t: s[0], switch: [s[1], s[2], s[3]] }; });
    return res;
  }

  S.TIE_BREAKS = TIE_BREAKS;
  S.algorithm2 = algorithm2;
  S.switchParked = switchParked;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
