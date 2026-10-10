/* CDC'12 Schedule 5 (the paper's reference schedule; not in the original code): robot i departs
 * at t = i and follows its path. Port of optimal_formation/schedulers/schedule5.py. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;
  var S = OF.schedulers = OF.schedulers || {};

  function schedule5Positions(paths) {
    var makespan = 0;
    for (var k = 0; k < paths.length; k++) {
      var p = paths[k];
      if (p.length === 0) throw new J.ValueError('path ' + k + ' is empty');
      if (p.length > 1) makespan = Math.max(makespan, k + p.length - 1);
    }
    var out = [];
    for (var t = 0; t <= makespan; t++) {
      out.push(paths.map(function (q, i) { return q[Math.min(Math.max(t - i, 0), q.length - 1)]; }));
    }
    return out;
  }

  function schedule5(paths, opts) {
    opts = opts || {};
    var compat = opts.compat || 'fixed';
    if (compat !== 'original' && compat !== 'fixed') throw new J.ValueError("compat must be 'original' or 'fixed'");
    var positions = schedule5Positions(paths);
    if (compat === 'fixed') {
      // Validation of the fixed mode (see schedule5.py): distinct ends, and a Lemma-6 order.
      var heads = new Set(), tails = new Set();
      paths.forEach(function (p) { heads.add(p[0]); tails.add(p[p.length - 1]); });
      if (heads.size !== paths.length || tails.size !== paths.length) {
        throw new J.ValueError('schedule5: starts and goals must be distinct vertices');
      }
      var conflicts = OF.check.findMeets(positions).concat(OF.check.findHeadOns(positions));
      if (conflicts.length) {
        throw new J.ValueError('schedule5: the paths are not in a Lemma-6 order (the strict schedule collides at t=' +
          conflicts[0][0] + '); order them with Lemma 6 first (order_injected_paths)');
      }
    }
    return new S.Schedule({ positions: positions, paths: paths.map(function (p) { return p.slice(); }),
      graph: opts.graph === undefined ? null : opts.graph, scheduler: 'schedule5', compat: compat, terminated: 'done' });
  }

  S.schedule5 = schedule5;
  S.schedule5Positions = schedule5Positions;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
