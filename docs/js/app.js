/* The demo page (docs/index.html): controls, playback, stats, URL hash state and the test hooks
 * (window.__demo). Classic script, no dependencies; the computation is OF.solve from js/engine/. */
(function (root) {
  'use strict';
  var doc = root.document;
  var OF = root.OF;
  var Render = root.OFDemoRender;

  // ---------------------------------------------------------------- settings
  var DEFAULTS = {
    map: 'cambridge-champaign-video', stage: 0, method: 'ordered_move', compat: 'fixed', seed: 1,
    rows: 21, cols: 21, n: 75, holes: 20, speed: 4, auto: true
  };
  var LIMITS = { rows: [2, 60], cols: [2, 80], n: [1, 800], holes: [0, 60], seed: [0, 2147483647] };
  var SPEEDS = [1, 2, 4, 8, 16, 32];
  var METHODS = ['ordered_move', 'schedule5', 'algorithm2', 'distributed'];
  var RANDOM = 'random';
  var HOLD_MS = 1100; // pause at the end of a stage before auto-advancing

  var METHOD_INFO = {
    ordered_move: { name: 'Ordered move', hint: 'The scheduler of the original CDC’12 demo: robots advance in the Lemma 6 order whenever their next vertex is free.' },
    schedule5: { name: 'Schedule 5', hint: 'CDC’12 Schedule 5: robot i departs at time i − 1. Slow, but it proves the n + ℓ − 1 bound. Not part of the original code.' },
    algorithm2: { name: 'Algorithm 2', hint: 'CDC’13 Algorithm 2: the vertex ordering induced by the shortest path set lets robots move concurrently. Not part of the original code.' },
    distributed: { name: 'Distributed', hint: 'CDC’13 Schedule 12 as the original code implements it: every robot decides from local information.' }
  };

  var MAP_HINTS = {
    'paper-example': '6 × 7 grid with 5 holes; 6 robots move from the left column to the right column (Table I of both papers).',
    uiuc: 'The original GUI’s “UIUC” run: 27 robots cycle U → I → U → C → U. Robots may already stand on a goal.',
    uiuc2: 'Small letters moving around the four quadrants of a 21 × 21 grid.',
    'cambridge-champaign-video': 'The instance of our 2012 demo video, holes read off the video. The video shows 28 and 27 steps and one meet per leg; our original code now gives 27 and 26, also with one meet per leg (the tie-breaks of the recorded run are lost; <a href="https://github.com/ru-arcl/optimal-formation-transformation/blob/main/docs/notes/maps-provenance.md#the-demo-video-cambridge-champaign-videojson">details</a>).',
    'cambridge-champaign': 'Same words, with the GUI’s random band of holes (rows 12–16), seeded here.',
    'siebel-talbot': 'With the GUI’s random band of holes, seeded here.',
    'urbana-maui': 'With the GUI’s random band of holes, seeded here.',
    'champaign-pittsburgh': 'With the GUI’s random band of holes, seeded here.',
    'evanston-cambridge': 'With the GUI’s random band of holes, seeded here.',
    'minnesota-cambridge': 'With the GUI’s random band of holes, seeded here.',
    'buffalo-boston': 'In the original code but not reachable from its GUI. Random band of holes, seeded here.',
    random: 'The original GUI’s random instance: random holes (kept connected), then random start/goal pairs.'
  };

  // ---------------------------------------------------------------- elements
  function $(id) { return doc.getElementById(id); }
  var el = {
    map: $('map'), stage: $('stage'), stageField: $('stage-field'), mapHint: $('map-hint'),
    randomFields: $('random-fields'), rows: $('rows'), cols: $('cols'), agents: $('agents'), holes: $('holes'),
    seed: $('seed'), seedField: $('seed-field'), seedLabel: $('seed-label'), seedHint: $('seed-hint'), reseed: $('btn-reseed'),
    auto: $('auto'), autoHint: $('auto-hint'),
    method: $('method'), methodHint: $('method-hint'), compatFixed: $('compat-fixed'), compatOriginal: $('compat-original'),
    labFixed: $('lab-fixed'), labOriginal: $('lab-original'), compatHint: $('compat-hint'),
    title: $('viewer-title'), sub: $('viewer-sub'), pill: $('status-pill'),
    wrap: $('canvas-wrap'), canvas: $('view'),
    banner: $('banner'), bannerTitle: $('banner-title'), bannerMsg: $('banner-msg'), bannerNote: $('banner-note'), bannerFix: $('banner-fix'),
    back: $('btn-back'), play: $('btn-play'), fwd: $('btn-fwd'), iconPlay: $('icon-play'), iconPause: $('icon-pause'),
    scrub: $('scrub'), ticks: $('ticks'), time: $('time-readout'), speed: $('speed'),
    stN: $('st-n'), stNSub: $('st-n-sub'), stDist: $('st-dist'), stDistSub: $('st-dist-sub'),
    stMakespan: $('st-makespan'), stMakespanSub: $('st-makespan-sub'), stMeter: $('st-meter'),
    stBound: $('st-bound'), stBoundSub: $('st-bound-sub'), stColl: $('st-coll'), stCollSub: $('st-coll-sub'),
    timing: $('timing'), live: $('live'), theme: $('theme-toggle'), themeLabel: $('theme-label'),
    viewer: $('viewer'), mini: $('mini-status'), miniPill: $('mini-pill'), miniText: $('mini-text'), miniShow: $('mini-show')
  };

  var DEMO_MAPS = Array.prototype.map.call(el.map.options, function (o) { return o.value; });

  // ---------------------------------------------------------------- state
  var state = copy(DEFAULTS);
  var run = null;        // {result, T, ms, error}
  var tf = 0;            // fractional time shown
  var playing = false;
  var holdUntil = 0;
  var lastFrame = 0;
  var rafId = 0;
  var lastHash = '';
  var inputTimer = 0;
  var pendingInputs = {};
  var renderer = new Render.Renderer(el.canvas);
  var reduceMotion = false;
  try { reduceMotion = root.matchMedia('(prefers-reduced-motion: reduce)').matches; } catch (e) { /* ignore */ }

  function copy(o) { var r = {}; for (var k in o) if (Object.prototype.hasOwnProperty.call(o, k)) r[k] = o[k]; return r; }
  function clampInt(v, lim, dflt) {
    var x = parseInt(v, 10);
    if (!isFinite(x)) return dflt;
    return Math.max(lim[0], Math.min(lim[1], x));
  }
  /** Only the maps offered in the Map select (graph-only and internal maps of OF_MAPS are not
   *  demo scenarios; a link naming one falls back to the default map). */
  function isMap(id) {
    return id !== RANDOM && DEMO_MAPS.indexOf(id) >= 0 && !!root.OF_MAPS &&
      Object.prototype.hasOwnProperty.call(root.OF_MAPS, id);
  }
  function mapData() { return isMap(state.map) ? OF.getMap(state.map) : null; }
  function stages() { var m = mapData(); return m && m.stages ? m.stages : []; }
  function usesSeed() {
    if (state.map === RANDOM) return true;
    var m = mapData();
    return !!(m && m.holes && m.holes.kind === 'random_band');
  }
  function fmt(n) { return n === null || n === undefined ? '–' : String(n).replace(/\B(?=(\d{3})+(?!\d))/g, ','); }
  function arrow(label) { return String(label).replace(/\s*->\s*/g, ' → '); }
  function plural(k, one, many) { return k + ' ' + (k === 1 ? one : (many || one + 's')); }

  /** Normalize a (partial) state object, e.g. from the URL hash or setState. */
  function normalize(s) {
    var out = copy(state);
    if (s.map !== undefined) out.map = (s.map === RANDOM || isMap(s.map)) ? String(s.map) : DEFAULTS.map;
    if (s.method !== undefined) out.method = METHODS.indexOf(s.method) >= 0 ? s.method : DEFAULTS.method;
    if (s.compat !== undefined) out.compat = s.compat === 'original' ? 'original' : 'fixed';
    if (s.seed !== undefined) out.seed = clampInt(s.seed, LIMITS.seed, DEFAULTS.seed);
    if (s.rows !== undefined) out.rows = clampInt(s.rows, LIMITS.rows, DEFAULTS.rows);
    if (s.cols !== undefined) out.cols = clampInt(s.cols, LIMITS.cols, DEFAULTS.cols);
    var nIn = s.n !== undefined ? s.n : s.agents;
    if (nIn !== undefined) out.n = clampInt(nIn, LIMITS.n, DEFAULTS.n);
    if (s.holes !== undefined) out.holes = clampInt(s.holes, LIMITS.holes, DEFAULTS.holes);
    if (s.speed !== undefined) {
      var sp = parseFloat(s.speed);
      out.speed = isFinite(sp) && sp > 0 ? Math.max(SPEEDS[0], Math.min(64, sp)) : DEFAULTS.speed;
    }
    if (s.auto !== undefined) out.auto = !(s.auto === false || s.auto === 0 || s.auto === '0' || s.auto === 'false');
    if (s.map !== undefined && s.map !== state.map && s.stage === undefined) out.stage = 0;
    if (s.stage !== undefined) out.stage = s.stage;
    // stage: index or method name
    var st = out.map !== RANDOM && isMap(out.map) ? (OF.getMap(out.map).stages || []) : [];
    if (typeof out.stage === 'string' && !/^\d+$/.test(out.stage)) {
      var idx = -1;
      st.forEach(function (x, k) { if (x.name === out.stage) idx = k; });
      out.stage = idx >= 0 ? idx : 0;
    }
    out.stage = parseInt(out.stage, 10);
    if (!(out.stage >= 0 && out.stage < st.length)) out.stage = 0;
    return out;
  }

  // ---------------------------------------------------------------- URL hash
  function parseHash() {
    var h = (root.location.hash || '').replace(/^#/, '');
    var out = {};
    if (!h) return out;
    h.split('&').forEach(function (kv) {
      if (!kv) return;
      var i = kv.indexOf('=');
      var k, v;
      try {
        k = decodeURIComponent(i < 0 ? kv : kv.slice(0, i));
        v = i < 0 ? '1' : decodeURIComponent(kv.slice(i + 1).replace(/\+/g, ' '));
      } catch (e) {
        return; // malformed %-escape (e.g. a share link cut off mid-escape): skip this pair
      }
      if (Object.prototype.hasOwnProperty.call(Object.prototype, k)) return; // __proto__ etc.
      out[k] = v;
    });
    return out;
  }

  function hashFor(includeTime) {
    var p = [['map', state.map]];
    if (state.map === RANDOM) {
      p.push(['rows', state.rows], ['cols', state.cols], ['n', state.n], ['holes', state.holes]);
    } else if (stages().length > 1) {
      p.push(['stage', state.stage]);
    }
    if (usesSeed()) p.push(['seed', state.seed]);
    p.push(['method', state.method], ['compat', state.compat]);
    if (state.speed !== DEFAULTS.speed) p.push(['speed', state.speed]);
    if (!state.auto) p.push(['auto', 0]);
    if (includeTime && !playing && run) p.push(['t', Math.round(tf)]);
    return '#' + p.map(function (kv) { return kv[0] + '=' + encodeURIComponent(kv[1]); }).join('&');
  }

  /** Update the address bar (debounced: browsers throttle bursts of history updates). */
  var hashTimer = 0;
  function writeHash() {
    clearTimeout(hashTimer);
    hashTimer = setTimeout(writeHashNow, 150);
  }

  function writeHashNow() {
    hashTimer = 0;
    var h = hashFor(true);
    if (h === root.location.hash) { lastHash = h; return; }
    lastHash = h;
    try {
      root.history.replaceState(null, '', h);
    } catch (e) {
      try { root.location.replace(h); } catch (e2) { /* ignore */ }
    }
  }

  // ---------------------------------------------------------------- theme
  function systemDark() {
    try { return root.matchMedia('(prefers-color-scheme: dark)').matches; } catch (e) { return false; }
  }
  function effectiveTheme() {
    var t = doc.documentElement.getAttribute('data-theme');
    return t === 'dark' || t === 'light' ? t : (systemDark() ? 'dark' : 'light');
  }
  function updateThemeButton() {
    var next = effectiveTheme() === 'dark' ? 'light' : 'dark';
    el.theme.setAttribute('aria-label', 'Switch to ' + next + ' theme');
    el.theme.title = 'Switch to ' + next + ' theme';
    el.themeLabel.textContent = next === 'dark' ? 'Dark' : 'Light';
  }
  function setTheme(t, persist) {
    doc.documentElement.setAttribute('data-theme', t);
    if (persist) {
      try { root.localStorage.setItem('of-demo-theme', t); } catch (e) { /* ignore */ }
    }
    themeChanged();
  }
  function themeChanged() {
    updateThemeButton();
    renderer.refreshColors();
    draw();
  }

  // ---------------------------------------------------------------- solving
  function instanceFor(s) {
    if (s.map === RANDOM) {
      return { rows: s.rows, cols: s.cols, random: { n: s.n, holes: s.holes / 100, seed: s.seed } };
    }
    var inst = { map: s.map, stage: s.stage };
    if (usesSeed()) inst.seed = s.seed;
    return inst;
  }

  /** Solve the current state synchronously. `quiet`: no screen-reader announcement (auto-advance). */
  function solve(quiet) {
    var t0 = (root.performance || Date).now();
    var r, thrown = null;
    try {
      r = OF.solve(instanceFor(state), { method: state.method, compat: state.compat });
    } catch (e) {
      thrown = e;
      r = null;
    }
    var ms = (root.performance || Date).now() - t0;
    if (!r) {
      var m = mapData();
      r = {
        n: 0, starts: [], goals: [], positions: null, meets: [], headOns: [], graph: null,
        rows: m ? m.rows : state.rows, cols: m ? m.cols : state.cols,
        error: { name: thrown && thrown.name ? thrown.name : 'Error', message: thrown ? String(thrown.message || thrown) : 'unknown error', original: false, internal: true },
        terminated: 'exception'
      };
    }
    if (!r.graph) r.graph = fallbackGraph(r);
    var positions = r.positions && r.positions.length ? r.positions : [r.starts || []];
    var planned = null;
    if (!(r.positions && r.positions.length > 1) && r.paths && r.paths.length) planned = r.paths;
    run = { result: r, T: positions.length - 1, ms: ms };
    renderer.setScene({
      rows: r.rows, cols: r.cols, graph: r.graph || null, goals: r.goals || [], starts: r.starts || [],
      positions: positions, meets: r.meets || [], headOns: r.headOns || [], plannedPaths: planned
    });
    tf = 0;
    el.wrap.removeAttribute('aria-busy');
    layout();
    updateResultUI(quiet);
    if (root.__demo) root.__demo.ready = true; // the first solve ends the loading
  }

  /** Run fn once the browser has painted (so a busy state set just before is visible); a timer
   *  backs up requestAnimationFrame, which does not fire in hidden tabs. */
  function afterPaint(fn) {
    var done = false;
    function go() { if (!done) { done = true; fn(); } }
    try { root.requestAnimationFrame(function () { setTimeout(go, 0); }); } catch (e) { /* no rAF */ }
    setTimeout(go, 150);
  }

  var solveToken = 0; // a newer request cancels a deferred solve that has not started yet

  /** Show the busy state, let it paint, then solve (large random grids take seconds). */
  function solveDeferred(then) {
    var token = ++solveToken;
    setPill('idle', 'Computing…');
    el.timing.textContent = 'Computing in your browser…';
    el.miniText.textContent = '';
    el.wrap.setAttribute('aria-busy', 'true');
    afterPaint(function () {
      if (token !== solveToken) return;
      solve();
      then();
    });
  }

  /** The graph of an instance whose set-up failed (e.g. no room for the random start/goal pairs),
   *  rebuilt from the same seed so the page still shows the grid and its holes. */
  function fallbackGraph(r) {
    try {
      if (state.map === RANDOM) {
        var holes = state.holes > 0 ? { kind: 'random_percent', fraction: state.holes / 100, seed: state.seed } : null;
        return OF.buildGraph(state.rows, state.cols, holes, state.compat, 'java');
      }
      var m = mapData();
      if (!m) return null;
      var h = m.holes.kind === 'random_band' ? { kind: 'random_band', seed: state.seed, params: m.holes.params }
        : { kind: 'fixed', cells: m.holes.kind === 'fixed' ? m.holes.cells : [] };
      return OF.buildGraph(m.rows, m.cols, h, state.compat, 'java');
    } catch (e) {
      return null;
    }
  }

  // ---------------------------------------------------------------- instance differences
  var diffCache = {};
  /** Why the original code draws a different instance than the fixed code for the current
   *  settings (so that toggling the code version also changes the instance), or null. Random
   *  grids: the original swaps rows and columns when it draws the start/goal pairs (Q7), which
   *  changes them unless the grid is square. Band maps: the original draws the hole columns from
   *  a hard-coded 0-71 and wraps larger ones into the next row (Q8, Q9); the hole sets of both
   *  versions are compared (cheap: 60 draws). */
  function instanceDifference() {
    if (state.map === RANDOM) {
      return state.rows !== state.cols
        ? 'it swaps rows and columns when it draws the start/goal pairs on a grid that is not square (' + qLink('q7', 'Q7') + ')'
        : null;
    }
    var m = mapData();
    if (!m || !m.holes || m.holes.kind !== 'random_band') return null;
    var key = state.map + '/' + state.seed;
    if (!Object.prototype.hasOwnProperty.call(diffCache, key)) {
      var differs = false;
      try {
        var cells = ['fixed', 'original'].map(function (c) {
          var g = OF.buildGraph(m.rows, m.cols, { kind: 'random_band', seed: state.seed, params: m.holes.params }, c, 'java');
          return JSON.stringify(g.removedCells());
        });
        differs = cells[0] !== cells[1];
      } catch (e) { differs = false; }
      diffCache[key] = differs;
    }
    return diffCache[key]
      ? 'its band of holes draws columns from a hard-coded 0–71 and wraps larger ones into the next row of this ' + m.cols + '-column map (' + qLink('q8', 'Q8') + '), so the holes differ'
      : null;
  }
  function qLink(anchor, label) {
    return '<a href="https://github.com/ru-arcl/optimal-formation-transformation/blob/main/docs/notes/original-code-issues.md#' + anchor + '">' + label + '</a>';
  }

  // ---------------------------------------------------------------- UI sync
  function syncControls() {
    el.map.value = state.map;
    var st = stages();
    el.stageField.hidden = state.map === RANDOM || st.length === 0;
    var opts = st.map(function (x, k) { return '<option value="' + k + '">' + (k + 1) + '. ' + escapeHtml(arrow(x.label)) + '</option>'; });
    var html = opts.join('');
    if (el.stage.getAttribute('data-map') !== state.map) {
      el.stage.innerHTML = html;
      el.stage.setAttribute('data-map', state.map);
    }
    el.stage.value = String(state.stage);
    el.stage.disabled = st.length < 2;

    el.randomFields.hidden = state.map !== RANDOM;
    el.rows.value = state.rows;
    el.cols.value = state.cols;
    el.agents.value = state.n;
    el.holes.value = state.holes;

    el.seedField.hidden = !usesSeed();
    el.seed.value = state.seed;
    if (state.map === RANDOM) {
      el.seedLabel.textContent = 'Seed';
      el.seedHint.textContent = 'Seeds the holes and the start/goal pairs, as java.util.Random would.';
    } else {
      el.seedLabel.textContent = 'Hole seed';
      el.seedHint.textContent = 'The original GUI drew a new random band of holes at every launch; a seed makes it repeatable.';
    }
    el.mapHint.innerHTML = MAP_HINTS[state.map] || ''; // static strings of this file (one has a link)

    el.auto.checked = !!state.auto;
    el.autoHint.textContent = st.length > 1
      ? 'Cycle through the ' + st.length + ' stages like the original GUI.'
      : 'Replay the run when it ends.';

    el.method.value = state.method;
    el.methodHint.textContent = METHOD_INFO[state.method].hint;
    el.compatFixed.checked = state.compat === 'fixed';
    el.compatOriginal.checked = state.compat === 'original';
    el.labFixed.classList.toggle('checked', state.compat === 'fixed');
    el.labOriginal.classList.toggle('checked', state.compat === 'original');
    var ch;
    if (state.compat === 'original') {
      ch = '<strong>Original code</strong> reproduces our 2011–13 Java code exactly under our reference configuration (JDK 17, our reconstruction of its lost matcher), including its collision bugs. Where its random set-up would retry forever (too many robots), we stop and say so.';
      if (state.method === 'schedule5' || state.method === 'algorithm2') {
        ch += ' This scheduler is not in that code, so only the planning runs as the original did.';
      }
    } else {
      ch = '<strong>Fixed</strong> repairs the collisions, crashes and other bugs we found in the original code and, on the same instance, gives identical results wherever the original was correct. A few behaviours that cause no collision are kept, such as the lazy goal switch (<a href="https://github.com/ru-arcl/optimal-formation-transformation/blob/main/docs/notes/original-code-issues.md#q3">Q3</a>) of the distributed scheduler, which is slower than Algorithm 2.';
    }
    var diff = instanceDifference();
    if (diff) ch += ' <span class="hint-note"><strong>Different instance:</strong> the original code draws another instance here than the fixed code: ' + diff + '.</span>';
    el.compatHint.innerHTML = ch; // static strings of this file and numbers

    // A speed from the URL that is not in the list gets one extra option (replaced, never repeated).
    var custom = el.speed.querySelector('option[data-custom]');
    if (SPEEDS.indexOf(state.speed) < 0) {
      if (!custom) {
        custom = doc.createElement('option');
        custom.setAttribute('data-custom', '1');
        el.speed.appendChild(custom);
      }
      custom.value = String(state.speed);
      custom.textContent = state.speed + ' steps/s';
    } else if (custom) {
      custom.parentNode.removeChild(custom);
    }
    el.speed.value = String(state.speed);
  }

  function escapeHtml(s) {
    return String(s).replace(/[&<>"']/g, function (ch) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch];
    });
  }

  function titleText() {
    var r = run && run.result;
    if (state.map === RANDOM) return 'Random grid';
    var st = stages()[state.stage];
    return st ? arrow(st.label) : (mapData() ? mapData().title : state.map);
  }

  function subText() {
    var r = run.result;
    var parts = [];
    parts.push(r.rows + ' × ' + r.cols + ' grid');
    var holes = r.holes ? r.holes.length : (r.graph ? r.graph.removedCells().length : null);
    if (holes !== null) parts.push(plural(holes, 'hole'));
    if (r.error && !r.n && state.map === RANDOM) parts.push(plural(state.n, 'robot') + ' requested');
    else parts.push(plural(r.n || 0, 'robot'));
    if (state.map === RANDOM) parts.push('seed ' + state.seed);
    else {
      var st = stages();
      if (st.length > 1) parts.push('stage ' + (state.stage + 1) + ' of ' + st.length);
      if (usesSeed()) parts.push('hole seed ' + state.seed);
    }
    if (instanceDifference()) parts.push((state.compat === 'original' ? 'original' : 'fixed') + ' code’s instance');
    return parts.join(' · ');
  }

  function setPill(kind, text) {
    el.pill.className = 'pill ' + kind;
    el.pill.textContent = text;
    el.miniPill.className = 'pill ' + kind;
    el.miniPill.textContent = text;
  }

  function collisionCount(r) { return (r.meets ? r.meets.length : 0) + (r.headOns ? r.headOns.length : 0); }

  /** Plain-language text for "more robots than fit" (the random set-up's addRandomStartEnd), else null. */
  function roomText(err) {
    var m = /addRandomStartEnd: (\d+) start\/goal pairs requested but at most (\d+) fit/.exec(err.message);
    if (m) {
      return plural(+m[1], 'robot') + ' requested, but at most ' + m[2] + ' fit: every robot needs a start cell and a goal cell of its own' +
        (state.method === 'distributed' ? ', and the distributed set-up keeps starts and goals apart.' : '.');
    }
    m = /no admissible start\/goal pair left \((\d+) placed\)/.exec(err.message);
    return m ? 'Only ' + m[1] + ' of the ' + plural(state.n, 'requested robot') + ' could be placed.' : null;
  }

  /** Whether the fixed code solves the current instance (asked before offering to show it). For a
   *  random set-up without room (the only original failure the demo's inputs reach) only the
   *  fixed set-up is run, not its planning: the fixed code plans every instance it can place, and
   *  the set-up is cheap. Any other original failure needs the full fixed solve. The time spent
   *  is kept in run.probeMs and reported on the timing line. */
  function fixedVersionWorks(room) {
    if (run.fixedOk === undefined) {
      var t0 = (root.performance || Date).now();
      try {
        if (room && state.map === RANDOM) {
          OF.graph.randomGridInstance(state.rows, state.cols, state.n, {
            holes: state.holes > 0, holeFraction: state.holes / 100, seed: state.seed,
            variant: state.method === 'distributed' ? 'distributed' : 'central', compat: 'fixed', order: 'java' });
          run.fixedOk = true;
        } else {
          run.fixedOk = !OF.solve(instanceFor(state), { method: state.method, compat: 'fixed' }).error;
        }
      } catch (e) {
        run.fixedOk = false;
      }
      run.probeMs = (root.performance || Date).now() - t0;
    }
    return run.fixedOk;
  }

  function updateResultUI(quiet) {
    var r = run.result;
    el.title.textContent = titleText();
    el.sub.textContent = subText();
    var err = r.error;
    var coll = collisionCount(r);
    var stopped = !err && r.terminated && r.terminated !== 'done';
    var room = err && !err.internal ? roomText(err) : null;

    if (room) setPill('warn', 'Too many robots');
    else if (err) setPill(err.original ? 'bad' : 'warn', err.name === '<infinite loop>' ? 'Never terminates' : (err.original ? 'Exception' : 'Invalid input'));
    else if (stopped) setPill('warn', 'Stopped early');
    else if (coll) setPill('bad', plural(coll, 'collision'));
    else setPill('ok', 'Collision-free');

    // banner
    if (err) {
      el.banner.className = 'banner ' + (err.original && !room ? 'bad' : 'warn');
      var title;
      if (err.internal) title = 'Something went wrong in the demo';
      else if (room) title = 'Not enough room for ' + plural(state.n, 'robot');
      else if (err.name === '<infinite loop>') title = 'The original code never finishes on this input';
      else if (err.original) title = 'The original code throws ' + err.name;
      else title = 'This instance is not valid';
      el.bannerTitle.textContent = title;
      el.bannerMsg.textContent = room || err.message;
      el.bannerMsg.classList.toggle('plain', !!room);
      var fixedWorks = state.compat === 'original' && err.original && !err.internal && fixedVersionWorks(!!room);
      var note;
      if (room && fixedWorks) note = 'The original code would retry forever here. The fixed code draws from the whole grid (the original swaps rows and columns, Q7) and places them.';
      else if (room) note = (err.original ? 'The original code would retry forever here, and the fixed code cannot place them either. ' : '') +
        'Try fewer robots, fewer holes or a larger grid.';
      else if (r.positions && r.positions.length > 1) note = 'The animation shows the ' + plural(r.positions.length - 1, 'step') + ' before the failure.';
      else if (err.original) note = 'It fails before any robot moves.';
      else note = state.map === RANDOM ? 'Try fewer robots, fewer holes or a larger grid.' : '';
      el.bannerNote.textContent = note;
      el.bannerNote.hidden = !note;
      el.bannerFix.hidden = !fixedWorks;
      el.banner.hidden = false;
    } else if (stopped) {
      el.banner.className = 'banner warn';
      el.bannerTitle.textContent = r.terminated === 'no_progress' ? 'No robot can move any more' : 'The run was cut off';
      el.bannerMsg.textContent = r.terminated === 'no_progress'
        ? 'The schedule stalled after ' + plural(run.T, 'step') + ' (the original loop would spin forever).'
        : 'Stopped after ' + plural(run.T, 'step') + '.';
      el.bannerNote.hidden = true;
      el.bannerFix.hidden = state.compat !== 'original';
      el.banner.hidden = false;
    } else {
      el.banner.hidden = true;
    }

    // stats
    el.stN.textContent = fmt(r.n);
    var nSub = '';
    if (state.map !== RANDOM && r.rejected) {
      // visible text (a title tooltip is out of reach for touch and keyboard users)
      nSub = plural(r.rejected, 'pair') + ' of the map skipped: ' + (state.method === 'distributed'
        ? 'the distributed set-up rejects a start that is already a goal, or a goal that is already a start (Q10).'
        : 'the set-up rejects a repeated start or a repeated goal (Q10).');
    }
    el.stNSub.textContent = nSub;
    el.stNSub.hidden = !nSub;

    var hasSched = !err && r.totalDistance !== undefined;
    el.stDist.textContent = hasSched ? fmt(r.totalDistance) : '–';
    el.stDist.className = 'value';
    if (hasSched && r.optimalTotalDistance !== null && r.optimalTotalDistance !== undefined) {
      if (r.totalDistance === r.optimalTotalDistance) {
        el.stDistSub.textContent = '✓ the minimum (checked independently)';
        el.stDist.className = 'value ok';
      } else {
        el.stDistSub.textContent = 'minimum ' + fmt(r.optimalTotalDistance) + ' (+' + fmt(r.totalDistance - r.optimalTotalDistance) + ')';
        el.stDist.className = 'value warn';
      }
    } else {
      el.stDistSub.textContent = err ? 'No complete schedule.' : '';
    }

    if (hasSched) {
      el.stMakespan.textContent = plural(r.makespan, 'step');
      var frac = r.bound > 0 ? Math.min(1, r.makespan / r.bound) : 0;
      el.stMeter.style.width = (frac * 100).toFixed(1) + '%';
      el.stMakespanSub.textContent = r.bound > 0 ? Math.round(frac * 100) + '% of the bound' : '';
    } else {
      el.stMakespan.textContent = r.positions && r.positions.length > 1 ? 'failed at ' + (r.positions.length - 1) : '–';
      el.stMeter.style.width = '0';
      el.stMakespanSub.textContent = '';
    }
    if (r.bound !== undefined && r.n) {
      el.stBound.textContent = fmt(r.bound);
      el.stBoundSub.textContent = 'ℓ = ' + r.ell + ' (largest start–goal distance)';
    } else {
      el.stBound.textContent = '–';
      el.stBoundSub.textContent = '';
    }

    var meets = r.meets ? r.meets.length : 0, hos = r.headOns ? r.headOns.length : 0;
    if (r.positions && r.positions.length) {
      el.stColl.textContent = String(coll);
      el.stColl.className = 'value ' + (coll ? 'bad' : 'ok');
      var cs = [];
      if (meets) cs.push(plural(meets, 'meet') + ': two robots on one vertex');
      if (hos) cs.push(plural(hos, 'head-on swap'));
      el.stCollSub.textContent = coll ? cs.join('; ') : 'no shared vertex, no swap';
    } else {
      el.stColl.textContent = '–';
      el.stColl.className = 'value';
      el.stCollSub.textContent = '';
    }
    el.timing.textContent = (err ? 'Failed after ' : 'Planned and scheduled in ') + fmt(Math.max(1, Math.round(run.ms))) + ' ms in your browser' +
      (run.probeMs !== undefined ? '; checking the fixed code took ' + fmt(Math.max(1, Math.round(run.probeMs))) + ' ms.' : '.');

    // timeline
    el.scrub.max = String(run.T);
    el.scrub.disabled = run.T === 0;
    var ticks = [];
    var seen = {};
    (r.meets || []).concat(r.headOns || []).forEach(function (m) {
      if (seen[m[0]] || run.T === 0) return;
      seen[m[0]] = 1;
      ticks.push('<span class="tick" style="left:' + (100 * m[0] / run.T).toFixed(3) + '%" title="collision at t = ' + m[0] + '"></span>');
    });
    el.ticks.innerHTML = ticks.join('');

    el.canvas.setAttribute('aria-label', summaryText());
    if (!quiet) announce(summaryText());
    el.miniText.textContent = err ? el.bannerTitle.textContent
      : plural(r.n || 0, 'robot') + ' · makespan ' + fmt(r.makespan);
    updateMini();
    updateTimeUI();
  }

  function summaryText() {
    var r = run.result;
    var s = titleText() + ', ' + METHOD_INFO[state.method].name + ' (' + (state.compat === 'original' ? 'original code' : 'fixed') + '): ';
    if (r.error) {
      var e = r.error, room = e.internal ? null : roomText(e);
      if (room) return s + 'not enough room. ' + room;
      if (e.name === '<infinite loop>') return s + 'the original code never terminates.';
      if (e.original) return s + 'the original code throws ' + e.name + '.';
      return s + (e.internal ? 'the demo failed: ' : 'invalid input: ') + e.message;
    }
    return s + plural(r.n, 'robot') + ', total distance ' + r.totalDistance + ', makespan ' + plural(r.makespan, 'step') +
      ' (bound ' + r.bound + '), ' + (collisionCount(r) ? plural(collisionCount(r), 'collision') + '.' : 'collision-free.');
  }

  var announceTimer = 0;
  function announce(text) {
    clearTimeout(announceTimer);
    announceTimer = setTimeout(function () { el.live.textContent = text; }, 400);
  }

  function updateTimeUI() {
    var t = Math.floor(tf + 1e-9);
    el.time.innerHTML = 't <b>' + t + '</b> / ' + run.T;
    if (String(el.scrub.value) !== String(t)) el.scrub.value = String(t);
    el.scrub.setAttribute('aria-valuetext', 'step ' + t + ' of ' + run.T);
    el.iconPlay.style.display = playing ? 'none' : '';
    el.iconPause.style.display = playing ? '' : 'none';
    el.play.setAttribute('aria-label', playing ? 'Pause' : 'Play');
    var off = { fwd: tf >= run.T, back: tf <= 0, play: run.T === 0 };
    var btn = { fwd: el.fwd, back: el.back, play: el.play };
    var keys = ['fwd', 'back', 'play'];
    keys.forEach(function (k) { if (!off[k]) btn[k].disabled = false; });
    // Disabling the focused button would drop keyboard focus to <body>: hand it to a neighbour.
    var active = doc.activeElement;
    keys.forEach(function (k) {
      if (off[k] && active === btn[k]) {
        var next = keys.filter(function (k2) { return !off[k2]; })[0];
        if (next) btn[next].focus(); else if (!el.scrub.disabled) el.scrub.focus();
      }
    });
    keys.forEach(function (k) { if (off[k]) btn[k].disabled = true; });
  }

  // ---------------------------------------------------------------- layout & drawing
  function layout() {
    if (!run) return;
    var w = el.wrap.clientWidth;
    if (!w) return;
    var vh = root.innerHeight || 800;
    var availH = Math.max(220, Math.min(vh * 0.64, 760));
    renderer.resize(w - 2, availH);
    draw();
  }

  function draw() {
    if (!run) return;
    renderer.draw(tf);
  }

  // ---------------------------------------------------------------- playback
  function play() {
    if (!run) return;
    if (tf >= run.T) tf = 0;
    playing = true;
    holdUntil = 0;
    lastFrame = 0;
    updateTimeUI();
    if (!rafId) rafId = root.requestAnimationFrame(frame);
  }

  function pause() {
    playing = false;
    holdUntil = 0;
    if (rafId) { root.cancelAnimationFrame(rafId); rafId = 0; }
    updateTimeUI();
    writeHash();
  }

  function frame(now) {
    rafId = 0;
    if (!playing) return;
    if (!lastFrame) lastFrame = now;
    var dt = Math.min(0.25, (now - lastFrame) / 1000);
    lastFrame = now;
    if (holdUntil) {
      if (now < holdUntil) { rafId = root.requestAnimationFrame(frame); return; }
      holdUntil = 0;
      advance();
      lastFrame = 0;
      rafId = root.requestAnimationFrame(frame);
      return;
    }
    tf += dt * state.speed;
    if (tf >= run.T) {
      tf = run.T;
      if (state.auto && !run.result.error && !(run.result.terminated && run.result.terminated !== 'done')) {
        holdUntil = now + HOLD_MS;
      } else {
        playing = false;
      }
    }
    draw();
    updateTimeUI();
    if (playing) rafId = root.requestAnimationFrame(frame);
    else writeHash();
  }

  /** Auto-advance: next stage of the cycle (or replay a single-stage run). */
  function advance() {
    var st = stages();
    if (st.length > 1) {
      state.stage = (state.stage + 1) % st.length;
      solveToken++;
      syncControls();
      solve(true); // no announcement every few seconds
      writeHash();
    } else {
      tf = 0;
    }
  }

  function seek(t) {
    if (!run) return;
    tf = Math.max(0, Math.min(run.T, t));
    draw();
    updateTimeUI();
  }

  function step(k) {
    if (!run) return;
    if (playing) { playing = false; holdUntil = 0; }
    var t = k > 0 ? Math.floor(tf + 1e-9) + k : Math.ceil(tf - 1e-9) + k;
    seek(t);
    writeHash();
  }

  // ---------------------------------------------------------------- applying changes
  /** Apply a partial state; re-solve when the instance or the algorithm changed. With
   *  opts.defer the solve waits until the busy state has been painted (user input, page load);
   *  the test hooks solve synchronously. opts.done runs once everything is applied. */
  function apply(patch, opts) {
    opts = opts || {};
    // Keep edits to different number fields in one request. Other controls consume the
    // pending edits too, before syncControls writes the state back into their inputs.
    clearTimeout(inputTimer);
    inputTimer = 0;
    var merged = copy(pendingInputs);
    Object.keys(patch).forEach(function (k) { merged[k] = patch[k]; });
    patch = merged;
    pendingInputs = {};
    var before = copy(state);
    state = normalize(patch);
    var keys = ['map', 'stage', 'method', 'compat', 'seed', 'rows', 'cols', 'n', 'holes'];
    var changed = !run || keys.some(function (k) {
      if (k === 'seed' && !usesSeed()) return false;
      if ((k === 'rows' || k === 'cols' || k === 'n' || k === 'holes') && state.map !== RANDOM) return false;
      return before[k] !== state[k];
    });
    syncControls();
    function finish(wasPlaying) {
      if (opts.t !== undefined) seek(opts.t);
      if (opts.play === true || (opts.play === undefined && wasPlaying)) play();
      if (opts.play === false && playing) pause();
      updateTimeUI();
      writeHash();
      if (opts.done) opts.done();
    }
    if (changed) {
      var wasPlaying = playing;
      if (playing) { playing = false; if (rafId) { root.cancelAnimationFrame(rafId); rafId = 0; } }
      holdUntil = 0;
      if (opts.defer) {
        solveDeferred(function () { finish(wasPlaying); });
        return;
      }
      solveToken++;
      solve();
      finish(wasPlaying);
      return;
    }
    if (run) finish(false);
    else if (opts.done) opts.done();
  }

  function fromHash(initial) {
    var h = parseHash();
    if ((h.theme === 'dark' || h.theme === 'light') && h.theme !== doc.documentElement.getAttribute('data-theme')) {
      doc.documentElement.setAttribute('data-theme', h.theme);
      themeChanged();
    }
    var patch = {};
    ['map', 'stage', 'method', 'compat', 'seed', 'rows', 'cols', 'n', 'agents', 'holes', 'speed', 'auto'].forEach(function (k) {
      if (h[k] !== undefined) patch[k] = h[k];
    });
    var opts = {};
    if (h.t !== undefined && isFinite(parseFloat(h.t))) opts.t = parseFloat(h.t);
    if (h.play !== undefined) opts.play = !(h.play === '0' || h.play === 'false');
    else if (initial) opts.play = !reduceMotion && opts.t === undefined;
    else opts.play = undefined;
    if (opts.t !== undefined && h.play === undefined) opts.play = false;
    opts.defer = true;
    apply(patch, opts);
  }

  // ---------------------------------------------------------------- events
  var DEFER = { defer: true };
  /** A number field changed. Spinner steps and typing are debounced (one solve ~400 ms after the
   *  last change, at once on Enter); an empty or unreadable field gets its current value back
   *  and solves nothing (the page defaults are only for URLs). */
  function readInt(input, key, now) {
    var x = parseInt(String(input.value).trim(), 10);
    if (!isFinite(x)) {
      delete pendingInputs[key];
      input.value = String(state[key]);
      if (!Object.keys(pendingInputs).length) {
        clearTimeout(inputTimer);
        inputTimer = 0;
      }
      return;
    }
    pendingInputs[key] = x;
    clearTimeout(inputTimer);
    function go() {
      inputTimer = 0;
      apply({}, DEFER);
    }
    if (now) go(); else inputTimer = setTimeout(go, 400);
  }

  el.map.addEventListener('change', function () { apply({ map: el.map.value, stage: 0 }, DEFER); });
  el.stage.addEventListener('change', function () { apply({ stage: parseInt(el.stage.value, 10) }, DEFER); });
  el.method.addEventListener('change', function () { apply({ method: el.method.value }, DEFER); });
  el.compatFixed.addEventListener('change', function () { if (el.compatFixed.checked) apply({ compat: 'fixed' }, DEFER); });
  el.compatOriginal.addEventListener('change', function () { if (el.compatOriginal.checked) apply({ compat: 'original' }, DEFER); });
  [[el.seed, 'seed'], [el.rows, 'rows'], [el.cols, 'cols'], [el.agents, 'n'], [el.holes, 'holes']].forEach(function (f) {
    f[0].addEventListener('change', function () { readInt(f[0], f[1], false); });
    f[0].addEventListener('keydown', function (ev) { if (ev.key === 'Enter') readInt(f[0], f[1], true); });
  });
  el.reseed.addEventListener('click', function () {
    var seed = pendingInputs.seed === undefined ? state.seed : clampInt(pendingInputs.seed, LIMITS.seed, state.seed);
    apply({ seed: (seed + 1) % (LIMITS.seed[1] + 1) }, DEFER);
  });
  el.auto.addEventListener('change', function () { apply({ auto: el.auto.checked }, DEFER); });
  el.speed.addEventListener('change', function () { apply({ speed: el.speed.value }, DEFER); });
  el.bannerFix.addEventListener('click', function () { apply({ compat: 'fixed' }, DEFER); el.compatFixed.focus(); });

  el.play.addEventListener('click', function () { if (playing) pause(); else play(); });
  el.back.addEventListener('click', function () { step(-1); });
  el.fwd.addEventListener('click', function () { step(1); });
  el.scrub.addEventListener('input', function () {
    if (playing) { playing = false; holdUntil = 0; }
    seek(parseInt(el.scrub.value, 10));
  });
  el.scrub.addEventListener('change', function () { writeHash(); });

  el.theme.addEventListener('click', function () {
    setTheme(effectiveTheme() === 'dark' ? 'light' : 'dark', true);
  });
  try {
    root.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', function () {
      if (!doc.documentElement.getAttribute('data-theme')) themeChanged();
    });
  } catch (e) { /* old browsers: no live updates */ }

  doc.addEventListener('keydown', function (ev) {
    if (ev.defaultPrevented || ev.altKey || ev.ctrlKey || ev.metaKey) return;
    var tag = ev.target && ev.target.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    if (ev.key === ' ' || ev.key === 'Spacebar') {
      if (tag === 'BUTTON' || tag === 'A') return; // native activation
      ev.preventDefault();
      if (playing) pause(); else play();
    } else if (ev.key === 'ArrowRight') { ev.preventDefault(); step(1); }
    else if (ev.key === 'ArrowLeft') { ev.preventDefault(); step(-1); }
    else if (ev.key === 'Home') { ev.preventDefault(); pause(); seek(0); writeHash(); }
    else if (ev.key === 'End') { ev.preventDefault(); pause(); seek(run ? run.T : 0); writeHash(); }
  });

  root.addEventListener('hashchange', function () {
    if (root.location.hash === lastHash) return;
    fromHash(false);
  });

  var resizeTimer = 0;
  function onResize() {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(layout, 60);
  }
  root.addEventListener('resize', onResize);
  if (root.ResizeObserver) {
    var lastW = 0;
    new root.ResizeObserver(function () {
      var w = el.wrap.clientWidth;
      if (w !== lastW) { lastW = w; onResize(); }
    }).observe(el.wrap);
  }
  if (root.matchMedia) {
    try {
      // devicePixelRatio changes (zoom, moving to another screen)
      root.matchMedia('(resolution: ' + (root.devicePixelRatio || 1) + 'dppx)').addEventListener('change', onResize);
    } catch (e) { /* ignore */ }
  }

  // ---------------------------------------------------------------- compact status (phones)
  // In the one-column layout the controls are far below the viewer: when the viewer is out of
  // sight, a compact status bar at the bottom shows the pill and the headline numbers, so a change
  // made at the controls gives visible feedback. Desktop layouts never show it (CSS).
  var viewerInSight = true;
  function updateMini() {
    var show = !viewerInSight && !!run;
    if (show && root.matchMedia) {
      try { show = root.matchMedia('(max-width: 1040px)').matches; } catch (e) { /* keep */ }
    }
    el.mini.hidden = !show;
    doc.body.classList.toggle('has-mini', show);
  }
  if (root.IntersectionObserver) {
    new root.IntersectionObserver(function (entries) {
      var e = entries[entries.length - 1];
      viewerInSight = e.isIntersecting && e.intersectionRatio >= 0.2;
      updateMini();
    }, { threshold: [0, 0.2, 0.5, 1] }).observe(el.wrap);
  }
  root.addEventListener('resize', function () { updateMini(); });
  el.miniShow.addEventListener('click', function () {
    try {
      el.viewer.scrollIntoView({ block: 'start', behavior: reduceMotion ? 'auto' : 'smooth' });
    } catch (e) {
      el.viewer.scrollIntoView(true);
    }
    el.play.focus({ preventScroll: true });
  });

  // ---------------------------------------------------------------- test hooks
  function summary() {
    var r = run ? run.result : null;
    return {
      map: state.map, stage: state.stage, method: state.method, compat: state.compat, seed: state.seed,
      rows: r ? r.rows : null, cols: r ? r.cols : null,
      n: r ? r.n : null, makespan: r ? (r.makespan === undefined ? null : r.makespan) : null,
      totalDistance: r ? (r.totalDistance === undefined ? null : r.totalDistance) : null,
      optimalTotalDistance: r ? (r.optimalTotalDistance === undefined ? null : r.optimalTotalDistance) : null,
      bound: r ? (r.bound === undefined ? null : r.bound) : null, ell: r ? (r.ell === undefined ? null : r.ell) : null,
      meets: r && r.meets ? r.meets.length : 0, headOns: r && r.headOns ? r.headOns.length : 0,
      terminated: r ? r.terminated : null,
      error: r && r.error ? { name: r.error.name, message: r.error.message } : null,
      T: run ? run.T : 0, t: tf, playing: playing, ms: run ? run.ms : null,
      theme: effectiveTheme(), hash: hashFor(true)
    };
  }

  root.__demo = {
    ready: false,
    get state() { var s = copy(state); s.t = tf; s.playing = playing; return s; },
    setState: function (patch, opts) { apply(patch || {}, opts || { play: false }); return summary(); },
    step: function (k) { step(k === undefined ? 1 : k); return summary(); },
    seek: function (t) { if (playing) pause(); seek(t); writeHash(); return summary(); },
    play: function () { play(); return summary(); },
    pause: function () { pause(); return summary(); },
    summary: summary,
    result: function () { return run ? run.result : null; },
    setTheme: function (t) { setTheme(t, false); return effectiveTheme(); },
    draw: draw
  };

  // ---------------------------------------------------------------- start
  updateThemeButton();
  fromHash(true); // solves after the first paint, then sets __demo.ready
})(window);
