/* The result type shared by all schedulers: port of optimal_formation/schedulers/common.py.
 * positions[t][i] = vertex of robot i after t steps (positions[0] = the starts). */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;

  var TERMINATIONS = ['done', 'step_cap', 'no_progress', 'plan_only', 'exception'];

  var RENDER_SITES = {
    central: 'FormationControlSystem.render:3515 <- runSimulation:256',
    legacy: 'FormationControlSystem.render:3515 <- runGenericSimulation:2807',
    distributed: 'distributed FormationControlSystem.render:419 <- runSimulation:64'
  };

  /** The render(g2d) call ending every GUI tick of the original: Graph.paint on an empty generic
   *  graph throws ArrayIndexOutOfBoundsException (Q32). compat="original" only. */
  function originalRender(graph, site) {
    if (graph && graph.generic && graph.size === 0) {
      throw new J.JavaArrayIndexOutOfBoundsException(
        'Graph.paint: the generic graph has no vertex, idVertexMap.values().toArray()[0] ' +
        '(Graph.java:309; ' + RENDER_SITES[site] + ')');
    }
  }

  function Schedule(fields) {
    this.positions = fields.positions;
    this.paths = fields.paths;
    this.graph = fields.graph === undefined ? null : fields.graph;
    this.scheduler = fields.scheduler || '';
    this.compat = fields.compat || 'fixed';
    this.terminated = fields.terminated || 'done';
    this.fcsMoves = fields.fcsMoves === undefined ? null : fields.fcsMoves;
    this.events = fields.events || [];
    this.log = fields.log || [];
  }

  function sameRow(a, b) {
    if (a.length !== b.length) return false;
    for (var i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
    return true;
  }

  Object.defineProperty(Schedule.prototype, 'n', {
    get: function () { return this.positions.length ? this.positions[0].length : 0; }
  });
  Object.defineProperty(Schedule.prototype, 'makespan', {
    get: function () {
      var m = 0;
      for (var t = 1; t < this.positions.length; t++) if (!sameRow(this.positions[t], this.positions[t - 1])) m = t;
      return m;
    }
  });
  Object.defineProperty(Schedule.prototype, 'totalDistance', {
    get: function () {
      var s = 0;
      for (var t = 1; t < this.positions.length; t++) {
        var a = this.positions[t - 1], b = this.positions[t];
        for (var i = 0; i < Math.min(a.length, b.length); i++) if (a[i] !== b[i]) s++;
      }
      return s;
    }
  });

  OF.schedulers = OF.schedulers || {};
  OF.schedulers.TERMINATIONS = TERMINATIONS;
  OF.schedulers.Schedule = Schedule;
  OF.schedulers.originalRender = originalRender;
  OF.schedulers.sameRow = sameRow;
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
