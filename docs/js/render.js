/* Canvas renderer of the demo (docs/index.html): the grid graph (faint vertices and edges, holes
 * left out and marked), goals as hollow rings, robots as filled discs, the remaining part of every
 * robot's trajectory as a line (as in CDC'13 Fig. 4), and collisions (meets, head-ons) in red.
 * Classic script; defines window.OFDemoRender. Colors come from the CSS custom properties --cv-*. */
(function (root) {
  'use strict';

  var COLOR_VARS = {
    bg: '--cv-bg', edge: '--cv-edge', vertex: '--cv-vertex', hole: '--cv-hole', holeFill: '--cv-hole-fill',
    agent: '--cv-agent',
    agentEdge: '--cv-agent-edge', goal: '--cv-goal', path: '--cv-path', meet: '--cv-meet'
  };

  function readColors() {
    var cs = root.getComputedStyle(root.document.documentElement);
    var out = {};
    Object.keys(COLOR_VARS).forEach(function (k) {
      out[k] = (cs.getPropertyValue(COLOR_VARS[k]) || '').trim() || '#888';
    });
    return out;
  }

  function ease(f) { return f * f * (3 - 2 * f); }

  /**
   * scene = {rows, cols, graph (engine Graph or null), goals: [vid], starts: [vid],
   *          positions: [[vid]] (at least one frame), meets: [[t, i, j, vid]], headOns: [[t, i, j]],
   *          plannedPaths: [[vid]] | null (drawn when there is no schedule)}
   */
  function Renderer(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.scene = null;
    this.colors = readColors();
    this.layer = null;
    this.cell = 10;
    this.pad = 10;
    this.cssW = 0;
    this.cssH = 0;
    this.dpr = 1;
  }

  Renderer.prototype.refreshColors = function () {
    this.colors = readColors();
    this.layer = null;
  };

  Renderer.prototype.setScene = function (scene) {
    var cols = scene.cols;
    var P = scene.positions;
    var n = P.length ? P[0].length : 0;
    var T = P.length - 1;
    // Compressed trajectories: the vertex sequence of each robot and the times it arrives there.
    var trajV = [], trajT = [];
    for (var i = 0; i < n; i++) {
      var vs = [P[0][i]], ts = [0];
      for (var t = 1; t <= T; t++) {
        var v = P[t][i];
        if (v !== undefined && v !== vs[vs.length - 1]) { vs.push(v); ts.push(t); }
      }
      trajV.push(vs);
      trajT.push(ts);
    }
    var meetsAt = new Map(), headOnsAt = new Map();
    (scene.meets || []).forEach(function (m) {
      if (!meetsAt.has(m[0])) meetsAt.set(m[0], []);
      meetsAt.get(m[0]).push(m);
    });
    (scene.headOns || []).forEach(function (h) {
      if (!headOnsAt.has(h[0])) headOnsAt.set(h[0], []);
      headOnsAt.get(h[0]).push(h);
    });
    scene.n = n;
    scene.T = T;
    scene.trajV = trajV;
    scene.trajT = trajT;
    scene.meetsAt = meetsAt;
    scene.headOnsAt = headOnsAt;
    scene.xyOf = function (vid) { return [(vid - 1) % cols, Math.floor((vid - 1) / cols)]; };
    this.scene = scene;
    this.layer = null;
  };

  /** Size the canvas to fit availW x availH CSS pixels, keeping square cells. */
  Renderer.prototype.resize = function (availW, availH) {
    var s = this.scene;
    if (!s) return;
    var span = 1.7; // room for the outer rings: 0.85 cell on each side
    var cell = Math.min(availW / (s.cols - 1 + span), availH / (s.rows - 1 + span));
    cell = Math.max(2, Math.min(cell, 60));
    var pad = cell * span / 2;
    var w = Math.floor((s.cols - 1) * cell + 2 * pad);
    var h = Math.floor((s.rows - 1) * cell + 2 * pad);
    var dpr = Math.max(1, Math.min(root.devicePixelRatio || 1, 3));
    if (w === this.cssW && h === this.cssH && dpr === this.dpr && cell === this.cell) return;
    this.cell = cell;
    this.pad = pad;
    this.cssW = w;
    this.cssH = h;
    this.dpr = dpr;
    this.canvas.style.width = w + 'px';
    this.canvas.style.height = h + 'px';
    this.canvas.width = Math.round(w * dpr);
    this.canvas.height = Math.round(h * dpr);
    this.layer = null;
  };

  Renderer.prototype.px = function (x) { return this.pad + x * this.cell; };

  /** The static layer: background, edges, vertices, hole marks and goals. */
  Renderer.prototype.buildLayer = function () {
    var s = this.scene, c = this.colors, cell = this.cell, self = this;
    var cv = root.document.createElement('canvas');
    cv.width = this.canvas.width;
    cv.height = this.canvas.height;
    var g = cv.getContext('2d');
    g.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    g.fillStyle = c.bg;
    g.fillRect(0, 0, this.cssW, this.cssH);

    var present = new Set();
    var edges = [];
    if (s.graph) {
      var ids = s.graph.vertexIds();
      ids.forEach(function (v) {
        var xy = s.xyOf(v);
        if (xy[0] >= 0 && xy[0] < s.cols && xy[1] >= 0 && xy[1] < s.rows) present.add(v);
      });
      ids.forEach(function (v) {
        if (!present.has(v)) return;
        var a = s.xyOf(v);
        s.graph.neighbors(v).forEach(function (u) {
          if (u <= v && s.graph.neighbors(u).indexOf(v) >= 0) return; // drawn from the other side
          if (!present.has(u)) return;
          var b = s.xyOf(u);
          if (Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]) !== 1) return;
          edges.push(a, b);
        });
      });
    } else {
      for (var y0 = 0; y0 < s.rows; y0++) for (var x0 = 0; x0 < s.cols; x0++) present.add(y0 * s.cols + x0 + 1);
    }

    // Holes, part 1: tint the cell of every missing vertex, so that bands of holes read as obstacles
    // even when the cells are only a few pixels wide.
    var holes = [];
    if (s.graph) {
      for (var yh = 0; yh < s.rows; yh++) {
        for (var xh = 0; xh < s.cols; xh++) if (!present.has(yh * s.cols + xh + 1)) holes.push([xh, yh]);
      }
      g.fillStyle = c.holeFill;
      holes.forEach(function (xy) {
        g.fillRect(self.px(xy[0]) - cell / 2, self.px(xy[1]) - cell / 2, cell, cell);
      });
    }

    g.strokeStyle = c.edge;
    g.lineWidth = Math.max(0.75, Math.min(1.6, cell * 0.06));
    g.lineCap = 'round';
    g.beginPath();
    for (var e = 0; e < edges.length; e += 2) {
      g.moveTo(self.px(edges[e][0]), self.px(edges[e][1]));
      g.lineTo(self.px(edges[e + 1][0]), self.px(edges[e + 1][1]));
    }
    g.stroke();

    var vr = Math.max(0.8, Math.min(3.2, cell * 0.075));
    g.fillStyle = c.vertex;
    g.beginPath();
    present.forEach(function (v) {
      var xy = s.xyOf(v);
      var X = self.px(xy[0]), Y = self.px(xy[1]);
      g.moveTo(X + vr, Y);
      g.arc(X, Y, vr, 0, 2 * Math.PI);
    });
    g.fill();

    // Holes, part 2: a cross where the vertex is missing (as in the legend).
    if (holes.length) {
      var hr = Math.max(1.4, Math.min(6, cell * 0.18));
      g.strokeStyle = c.hole;
      g.lineWidth = Math.max(1, Math.min(2.2, cell * 0.08));
      g.lineCap = 'round';
      g.beginPath();
      holes.forEach(function (xy) {
        var X = self.px(xy[0]), Y = self.px(xy[1]);
        g.moveTo(X - hr, Y - hr); g.lineTo(X + hr, Y + hr);
        g.moveTo(X + hr, Y - hr); g.lineTo(X - hr, Y + hr);
      });
      g.stroke();
    }

    // Goals: hollow rings.
    var gr = Math.max(1.8, cell * 0.4);
    g.strokeStyle = c.goal;
    g.lineWidth = Math.max(1, Math.min(3, cell * 0.09));
    g.beginPath();
    (s.goals || []).forEach(function (v) {
      var xy = s.xyOf(v);
      var X = self.px(xy[0]), Y = self.px(xy[1]);
      g.moveTo(X + gr, Y);
      g.arc(X, Y, gr, 0, 2 * Math.PI);
    });
    g.stroke();
    this.layer = cv;
  };

  /** Position of robot i at fractional time tf, in grid units. */
  Renderer.prototype.robotXY = function (i, tf) {
    var s = this.scene, P = s.positions, T = s.T;
    if (tf >= T) return s.xyOf(P[T][i] !== undefined ? P[T][i] : P[0][i]);
    var t0 = Math.floor(tf), f = ease(tf - t0);
    var a = s.xyOf(P[t0][i]);
    var bv = P[t0 + 1][i];
    if (bv === undefined || bv === P[t0][i]) return a;
    var b = s.xyOf(bv);
    if (Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]) !== 1) return f < 0.5 ? a : b; // not a unit move
    return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
  };

  /** A red map pin with a "!" above vertex vid. */
  Renderer.prototype.drawPin = function (vid, haloR) {
    var g = this.ctx, s = this.scene, c = this.colors;
    var xy = s.xyOf(vid);
    var X = this.px(xy[0]), Y = this.px(xy[1]);
    var r = Math.max(6.5, Math.min(13, this.cell * 0.55));
    var cy = Y - haloR - r - 3;
    if (cy - r < 1) cy = Y + haloR + r + 3; // no room above: put it below
    var tipY = cy < Y ? Y - haloR - 1 : Y + haloR + 1;
    g.fillStyle = c.meet;
    g.beginPath();
    g.moveTo(X - r * 0.55, cy + (cy < Y ? r * 0.6 : -r * 0.6));
    g.lineTo(X, tipY);
    g.lineTo(X + r * 0.55, cy + (cy < Y ? r * 0.6 : -r * 0.6));
    g.closePath();
    g.fill();
    g.beginPath();
    g.arc(X, cy, r, 0, 2 * Math.PI);
    g.fill();
    g.fillStyle = '#ffffff';
    g.font = '700 ' + Math.round(r * 1.35) + 'px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText('!', X, cy + r * 0.06);
  };

  /** Draw the state at fractional time tf (0 <= tf <= T). */
  Renderer.prototype.draw = function (tf) {
    var s = this.scene;
    if (!s || !this.cssW) return;
    if (!this.layer) this.buildLayer();
    var g = this.ctx, c = this.colors, cell = this.cell, self = this;
    tf = Math.max(0, Math.min(tf, s.T));
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.drawImage(this.layer, 0, 0);
    g.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);

    var n = s.n;
    var cur = new Array(n);
    for (var i = 0; i < n; i++) cur[i] = this.robotXY(i, tf);
    var t0 = Math.floor(tf);

    // Remaining trajectories (or the planned paths when there is no schedule).
    g.strokeStyle = c.path;
    g.globalAlpha = 0.62;
    g.lineWidth = Math.max(1.1, Math.min(4, cell * 0.12));
    g.lineJoin = 'round';
    g.lineCap = 'round';
    g.beginPath();
    if (s.T === 0 && s.plannedPaths) {
      s.plannedPaths.forEach(function (p) {
        p.forEach(function (v, k) {
          var xy = s.xyOf(v);
          if (k === 0) g.moveTo(self.px(xy[0]), self.px(xy[1]));
          else g.lineTo(self.px(xy[0]), self.px(xy[1]));
        });
      });
    } else {
      for (i = 0; i < n; i++) {
        var ts = s.trajT[i], vs = s.trajV[i];
        var k = 0;
        // first arrival strictly after t0 (binary search)
        var lo = 0, hi = ts.length;
        while (lo < hi) { var mid = (lo + hi) >> 1; if (ts[mid] <= t0) lo = mid + 1; else hi = mid; }
        k = lo;
        if (k >= vs.length) continue;
        g.moveTo(self.px(cur[i][0]), self.px(cur[i][1]));
        for (; k < vs.length; k++) {
          var xy = s.xyOf(vs[k]);
          g.lineTo(self.px(xy[0]), self.px(xy[1]));
        }
      }
    }
    g.stroke();
    g.globalAlpha = 1;

    // Collisions: markers for the ones already passed, a halo for the current one.
    var tNear = Math.round(tf);
    var redRobots = new Set();
    var markR = Math.max(3, cell * 0.62);
    g.strokeStyle = c.meet;
    g.lineWidth = Math.max(1.2, Math.min(2.6, cell * 0.08));
    g.setLineDash([Math.max(2, cell * 0.16), Math.max(2, cell * 0.12)]);
    g.beginPath();
    (s.meets || []).forEach(function (m) {
      if (m[0] >= tNear) return;
      var xy = s.xyOf(m[3]);
      var X = self.px(xy[0]), Y = self.px(xy[1]);
      g.moveTo(X + markR, Y);
      g.arc(X, Y, markR, 0, 2 * Math.PI);
    });
    g.stroke();
    g.setLineDash([]);

    var active = s.meetsAt.get(tNear) || [];
    var haloR = Math.max(6, cell * 0.95);
    active.forEach(function (m) {
      redRobots.add(m[1]);
      redRobots.add(m[2]);
      var xy = s.xyOf(m[3]);
      var X = self.px(xy[0]), Y = self.px(xy[1]);
      g.fillStyle = c.meet;
      g.globalAlpha = 0.18;
      g.beginPath();
      g.arc(X, Y, haloR, 0, 2 * Math.PI);
      g.fill();
      g.globalAlpha = 1;
      g.lineWidth = Math.max(1.6, Math.min(3, cell * 0.1));
      g.strokeStyle = c.meet;
      g.beginPath();
      g.arc(X, Y, haloR, 0, 2 * Math.PI);
      g.stroke();
    });
    // A pin above every current collision, so it is visible even on small cells.
    var pins = active.concat((s.headOnsAt.get(tNear) || []).map(function (h) { return [h[0], h[1], h[2], s.positions[h[0]][h[1]]]; }));
    var hoActive = s.headOnsAt.get(tNear) || [];
    hoActive.forEach(function (h) {
      redRobots.add(h[1]);
      redRobots.add(h[2]);
      var a = s.xyOf(s.positions[h[0] - 1][h[1]]), b = s.xyOf(s.positions[h[0]][h[1]]);
      g.strokeStyle = c.meet;
      g.lineWidth = Math.max(2, cell * 0.22);
      g.globalAlpha = 0.5;
      g.beginPath();
      g.moveTo(self.px(a[0]), self.px(a[1]));
      g.lineTo(self.px(b[0]), self.px(b[1]));
      g.stroke();
      g.globalAlpha = 1;
    });

    // Robots.
    var ar = Math.max(1.6, Math.min(cell * 0.32, 26));
    var outline = cell >= 7;
    g.lineWidth = Math.max(0.8, Math.min(2, cell * 0.06));
    g.strokeStyle = c.agentEdge;
    g.fillStyle = c.agent;
    g.beginPath();
    for (i = 0; i < n; i++) {
      if (redRobots.has(i)) continue;
      var X = self.px(cur[i][0]), Y = self.px(cur[i][1]);
      g.moveTo(X + ar, Y);
      g.arc(X, Y, ar, 0, 2 * Math.PI);
    }
    g.fill();
    if (outline) g.stroke();
    if (redRobots.size) {
      g.fillStyle = c.meet;
      g.beginPath();
      redRobots.forEach(function (j) {
        var X = self.px(cur[j][0]), Y = self.px(cur[j][1]);
        g.moveTo(X + ar, Y);
        g.arc(X, Y, ar, 0, 2 * Math.PI);
      });
      g.fill();
      if (outline) g.stroke();
    }
    pins.forEach(function (m) { self.drawPin(m[3], haloR); });
  };

  root.OFDemoRender = { Renderer: Renderer, readColors: readColors };
})(window);
