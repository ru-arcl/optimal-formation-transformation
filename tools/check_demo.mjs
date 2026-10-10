#!/usr/bin/env node
// Headless check of the static demo (docs/index.html), opened from file:// in Chrome through the
// DevTools protocol. Dependency-free: Node >= 22 (built-in WebSocket) and a Chrome/Chromium binary.
//
//   node tools/check_demo.mjs [--shots DIR] [--sweep] [--chrome PATH]
//
// It loads the page at desktop and phone sizes in light and dark mode, fails on any console error,
// uncaught exception or failed request, checks that the page does not scroll horizontally and that
// the canvas is drawn, drives the window.__demo hooks (every map x method x code version with
// --sweep; a few representative cases otherwise, including an original-code exception), and with
// --shots writes PNG screenshots to DIR. Chrome is taken from --chrome, $CHROME, or the first of
// google-chrome, google-chrome-stable, chromium, chromium-browser on PATH.

import { spawn } from 'node:child_process';
import { mkdtempSync, mkdirSync, writeFileSync, existsSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname, delimiter } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const pageUrl = pathToFileURL(join(here, '..', 'docs', 'index.html')).href;

const args = process.argv.slice(2);
const opt = (name) => { const i = args.indexOf(name); return i >= 0 ? args[i + 1] : undefined; };
const flag = (name) => args.includes(name);
const shotsDir = opt('--shots');
const sweep = flag('--sweep');

function findChrome() {
  const explicit = opt('--chrome') || process.env.CHROME;
  if (explicit) return explicit;
  for (const dir of (process.env.PATH || '').split(delimiter)) {
    for (const name of ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser']) {
      const p = join(dir, name);
      if (existsSync(p)) return p;
    }
  }
  throw new Error('no Chrome found: pass --chrome PATH or set CHROME');
}

function launch() {
  const profile = mkdtempSync(join(tmpdir(), 'of-demo-chrome-'));
  const proc = spawn(findChrome(), [
    '--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run',
    '--no-default-browser-check', '--disable-gpu', '--hide-scrollbars', '--mute-audio',
    '--allow-file-access-from-files', 'about:blank'
  ], { stdio: ['ignore', 'ignore', 'pipe'] });
  return new Promise((resolve, reject) => {
    let buf = '';
    const timer = setTimeout(() => reject(new Error('Chrome did not start:\n' + buf)), 20000);
    proc.stderr.on('data', (d) => {
      buf += d;
      const m = buf.match(/DevTools listening on (ws:\/\/\S+)/);
      if (m) { clearTimeout(timer); resolve({ proc, ws: m[1], profile }); }
    });
    proc.on('exit', (code) => reject(new Error('Chrome exited (' + code + '):\n' + buf)));
  });
}

class CDP {
  constructor(url) {
    this.ws = new WebSocket(url);
    this.id = 0;
    this.pending = new Map();
    this.handlers = [];
    this.ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.id !== undefined) {
        const p = this.pending.get(msg.id);
        if (!p) return;
        this.pending.delete(msg.id);
        if (msg.error) p.reject(new Error(p.method + ': ' + msg.error.message));
        else p.resolve(msg.result);
      } else {
        for (const h of this.handlers) h(msg);
      }
    };
  }
  open() { return new Promise((res, rej) => { this.ws.onopen = res; this.ws.onerror = rej; }); }
  send(method, params = {}, sessionId) {
    const id = ++this.id;
    this.ws.send(JSON.stringify({ id, method, params, sessionId }));
    return new Promise((resolve, reject) => this.pending.set(id, { resolve, reject, method }));
  }
  on(fn) { this.handlers.push(fn); }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function main() {
  const chrome = await launch();
  const cdp = new CDP(chrome.ws);
  await cdp.open();
  const failures = [];
  const problems = []; // console errors etc. of the current page
  let session;

  cdp.on((msg) => {
    if (msg.sessionId !== session) return;
    if (msg.method === 'Runtime.exceptionThrown') {
      const d = msg.params.exceptionDetails;
      problems.push('exception: ' + (d.exception && d.exception.description || d.text));
    } else if (msg.method === 'Runtime.consoleAPICalled' && ['error', 'warning', 'assert'].includes(msg.params.type)) {
      problems.push('console.' + msg.params.type + ': ' + msg.params.args.map((a) => a.value ?? a.description).join(' '));
    } else if (msg.method === 'Log.entryAdded' && ['error', 'warning'].includes(msg.params.entry.level)) {
      problems.push('log ' + msg.params.entry.level + ': ' + msg.params.entry.text + ' ' + (msg.params.entry.url || ''));
    } else if (msg.method === 'Network.loadingFailed') {
      problems.push('request failed: ' + msg.params.errorText);
    } else if (msg.method === 'Network.requestWillBeSent') {
      const u = msg.params.request.url;
      if (!/^(file:|data:|about:)/.test(u)) problems.push('network request: ' + u);
    }
  });

  const { targetId } = await cdp.send('Target.createTarget', { url: 'about:blank' });
  ({ sessionId: session } = await cdp.send('Target.attachToTarget', { targetId, flatten: true }));
  const s = (method, params) => cdp.send(method, params, session);
  await s('Runtime.enable');
  await s('Log.enable');
  await s('Page.enable');
  await s('Network.enable');

  async function evaluate(expr) {
    const r = await s('Runtime.evaluate', { expression: expr, returnByValue: true, awaitPromise: true });
    if (r.exceptionDetails) throw new Error('evaluate failed: ' + (r.exceptionDetails.exception?.description || r.exceptionDetails.text));
    return r.result.value;
  }

  async function load(hash, { width, height, mobile, scheme }) {
    problems.length = 0;
    await s('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: mobile ? 3 : 2, mobile: !!mobile });
    await s('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: scheme }] });
    await s('Page.navigate', { url: 'about:blank' });
    await s('Page.navigate', { url: pageUrl + hash });
    for (let i = 0; i < 200; i++) {
      await sleep(50);
      try { if (await evaluate('!!(window.__demo && window.__demo.ready)')) break; } catch (e) { /* loading */ }
    }
    await sleep(150);
  }

  function check(label, cond, detail) {
    if (!cond) failures.push(label + (detail ? ': ' + detail : ''));
  }

  async function pageChecks(label) {
    const info = await evaluate(`(() => {
      const de = document.documentElement, cv = document.getElementById('view');
      const g = cv.getContext('2d'), d = g.getImageData(0, 0, cv.width, cv.height).data;
      const colors = new Set();
      for (let i = 0; i < d.length; i += 4 * 97) colors.add(d[i] + ',' + d[i + 1] + ',' + d[i + 2]);
      const bad = [];
      for (const e of document.querySelectorAll('body *')) {
        const r = e.getBoundingClientRect();
        if (r.width && r.right > de.clientWidth + 0.5 && getComputedStyle(e).position !== 'absolute') bad.push(e.tagName + '#' + e.id + '.' + e.className);
      }
      const unlabeled = [...document.querySelectorAll('input, select, button')].filter((e) => {
        if (e.closest('[hidden]')) return false;
        return !(e.labels && e.labels.length) && !e.getAttribute('aria-label') && !e.textContent.trim();
      }).map((e) => e.id);
      return { scrollW: de.scrollWidth, clientW: de.clientWidth, canvasW: cv.width, canvasH: cv.height,
        colors: colors.size, overflow: bad.slice(0, 5), unlabeled, summary: window.__demo.summary() };
    })()`);
    check(label + ' no horizontal scroll', info.scrollW <= info.clientW, `${info.scrollW} > ${info.clientW} ${info.overflow.join(' ')}`);
    check(label + ' canvas drawn', info.canvasW > 0 && info.colors >= 3, JSON.stringify(info));
    check(label + ' controls labelled', info.unlabeled.length === 0, info.unlabeled.join(','));
    return info;
  }

  function noProblems(label) {
    check(label + ' clean console', problems.length === 0, problems.join(' | '));
    problems.length = 0;
  }

  async function shot(name) {
    if (!shotsDir) return;
    mkdirSync(shotsDir, { recursive: true });
    const { data } = await s('Page.captureScreenshot', { format: 'png', captureBeyondViewport: false });
    writeFileSync(join(shotsDir, name + '.png'), Buffer.from(data, 'base64'));
    const metrics = await s('Page.getLayoutMetrics');
    const h = Math.ceil(metrics.cssContentSize.height);
    const full = await s('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true,
      clip: { x: 0, y: 0, width: metrics.cssLayoutViewport.clientWidth, height: h, scale: 1 } });
    writeFileSync(join(shotsDir, name + '-full.png'), Buffer.from(full.data, 'base64'));
  }

  const views = [
    { name: 'desktop', width: 1280, height: 800 },
    { name: 'phone', width: 375, height: 812, mobile: true },
    { name: 'phone360', width: 360, height: 740, mobile: true }
  ];
  for (const v of views) {
    for (const scheme of ['light', 'dark']) {
      const label = `${v.name}/${scheme}`;
      await load('#map=cambridge-champaign-video&method=ordered_move&compat=original&t=19', { ...v, scheme });
      const info = await pageChecks(label);
      check(label + ' theme follows system', info.summary.theme === scheme, info.summary.theme);
      check(label + ' video map solved', info.summary.n === 155 && info.summary.error === null, JSON.stringify(info.summary));
      noProblems(label);
      if (v.name !== 'phone360') await shot(`${v.name}-${scheme}`);
    }
  }

  // Phones: the controls are far below the viewer; a change made there shows a compact status
  // bar (pill + headline numbers) until the viewer is back in sight.
  const phone = { width: 375, height: 740, mobile: true, scheme: 'light' };
  await load('#map=paper-example&play=0', phone);
  let mini = await evaluate("document.getElementById('mini-status').hidden");
  check('phone: no compact status while the viewer is in sight', mini === true, String(mini));
  await evaluate("document.getElementById('compat-original').scrollIntoView({ block: 'center' })");
  await sleep(300);
  await evaluate("(() => { const c = document.getElementById('compat-original'); c.checked = true; c.dispatchEvent(new Event('change')); })()");
  await sleep(800);
  const miniState = `(() => { const m = document.getElementById('mini-status'), r = m.getBoundingClientRect();
    return { hidden: m.hidden, inView: r.top >= 0 && r.bottom <= innerHeight, pill: document.getElementById('mini-pill').textContent,
      text: document.getElementById('mini-text').textContent, compat: window.__demo.state.compat }; })()`;
  mini = await evaluate(miniState);
  check('phone: compact status near the controls', !mini.hidden && mini.inView && mini.compat === 'original' &&
    mini.pill === 'Collision-free' && /^6 robots · makespan 8/.test(mini.text), JSON.stringify(mini));
  await pageChecks('phone compact status');
  await evaluate("document.getElementById('mini-show').click()");
  await sleep(1200);
  mini = await evaluate(miniState);
  check('phone: compact status hides with the viewer in sight', mini.hidden, JSON.stringify(mini));
  noProblems('phone compact status');

  // Interaction and hooks at desktop size.
  const desk = { width: 1280, height: 800, scheme: 'light' };
  // The original code draws another instance than the fixed code on narrow band maps (Q8) and on
  // random grids that are not square (Q7); the page says so where the code version is chosen.
  const diffInfo = "[document.getElementById('compat-hint').textContent, document.getElementById('viewer-sub').textContent]";
  await load('#map=evanston-cambridge&stage=0&seed=1&method=ordered_move&compat=original&play=0', desk);
  let diff = await evaluate(diffInfo);
  check('different instance noted (band map)', /Different instance/.test(diff[0]) && /Q8/.test(diff[0]) &&
    /original code’s instance/.test(diff[1]), JSON.stringify(diff));
  await load('#map=cambridge-champaign&stage=0&seed=1&method=ordered_move&compat=original&play=0', desk);
  diff = await evaluate(diffInfo);
  check('same instance not flagged (72-column band map)', !/Different instance/.test(diff[0]) && !/instance/.test(diff[1]), JSON.stringify(diff));
  await load('#map=random&rows=10&cols=40&n=75&holes=20&seed=1&method=algorithm2&compat=fixed&play=0', desk);
  diff = await evaluate(diffInfo);
  check('different instance noted (random, not square)', /Different instance/.test(diff[0]) && /Q7/.test(diff[0]) &&
    /fixed code’s instance/.test(diff[1]), JSON.stringify(diff));
  // Screen-reader summary: singular and plural forms.
  await load('#map=random&rows=4&cols=4&n=1&holes=0&seed=1&method=algorithm2&play=0', desk);
  let label = await evaluate("document.getElementById('view').getAttribute('aria-label')");
  check('summary: one robot', /: 1 robot, /.test(label) && !/1 robots/.test(label), label);
  await load('#map=cambridge-champaign-video&stage=0&method=ordered_move&compat=original&play=0', desk);
  label = await evaluate("document.getElementById('view').getAttribute('aria-label')");
  check('summary: one collision', /155 robots, /.test(label) && /, 1 collision\.$/.test(label), label);
  // Skipped pairs are explained in visible text, not only in a tooltip.
  await load('#map=uiuc&method=distributed&play=0', desk);
  const nSub = await evaluate("[document.getElementById('st-n-sub').hidden, document.getElementById('st-n-sub').textContent]");
  check('skipped pairs explained', nSub[0] === false && /^1 pair of the map skipped: the distributed set-up rejects/.test(nSub[1]), JSON.stringify(nSub));
  noProblems('notes');
  await load('#map=paper-example&play=0', desk);
  let sm = await evaluate('window.__demo.summary()');
  check('paper example numbers', sm.n === 6 && sm.totalDistance === 44 && sm.makespan === 8 && sm.bound === 16, JSON.stringify(sm));
  sm = await evaluate('window.__demo.step(3)');
  check('step', sm.t === 3 && /t=3/.test(sm.hash), JSON.stringify(sm));
  sm = await evaluate(`(() => { window.__demo.play(); return new Promise(r => setTimeout(() => r(window.__demo.summary()), 600)); })()`);
  check('play advances', sm.t > 3 && sm.playing, JSON.stringify(sm));
  await evaluate('window.__demo.pause()');
  // Keyboard: End jumps to the end, Home to the start.
  await s('Input.dispatchKeyEvent', { type: 'keyDown', key: 'End', code: 'End', windowsVirtualKeyCode: 35 });
  sm = await evaluate('window.__demo.summary()');
  check('End key', sm.t === sm.T, JSON.stringify(sm));
  await s('Input.dispatchKeyEvent', { type: 'keyDown', key: 'Home', code: 'Home', windowsVirtualKeyCode: 36 });
  sm = await evaluate('window.__demo.summary()');
  check('Home key', sm.t === 0, JSON.stringify(sm));
  // Theme toggle persists.
  await evaluate("document.getElementById('theme-toggle').click()");
  const stored = await evaluate("(() => { try { return localStorage.getItem('of-demo-theme'); } catch (e) { return 'n/a'; } })()");
  check('theme toggle persists', stored === 'dark' || stored === 'n/a', String(stored));
  await evaluate("try { localStorage.removeItem('of-demo-theme'); } catch (e) {}");
  noProblems('interaction');

  // The address bar follows the state (debounced), and auto-advance cycles the stages.
  await load('#map=uiuc2&speed=32&play=0', desk);
  await evaluate('window.__demo.step(2)');
  await sleep(400);
  const hash = await evaluate('location.hash');
  check('hash follows state', /map=uiuc2/.test(hash) && /t=2/.test(hash) && /speed=32/.test(hash), hash);
  await evaluate('window.__demo.play()');
  await sleep(2600);
  sm = await evaluate('window.__demo.summary()');
  check('auto-advance', sm.stage >= 1 && sm.playing, JSON.stringify(sm));
  await evaluate('window.__demo.pause()');
  noProblems('auto-advance');

  // An original-code failure is shown, not thrown.
  await load('#map=random&rows=8&cols=12&n=40&holes=25&seed=1&method=distributed&compat=original&play=0', desk);
  sm = await evaluate('window.__demo.summary()');
  const banner = await evaluate("!document.getElementById('banner').hidden && document.getElementById('banner-title').textContent");
  check('original failure reported', sm.error && sm.error.name === '<infinite loop>' && banner, JSON.stringify(sm) + ' ' + banner);
  await pageChecks('error case');
  noProblems('error case');
  await shot('desktop-error');
  // A request that cannot fit in any version: plain words, no "Show the fixed version", fast.
  let t0 = Date.now();
  await load('#map=random&rows=2&cols=2&n=800&method=distributed&compat=original&play=0', desk);
  const loadMs = Date.now() - t0;
  const room = await evaluate(`({ title: document.getElementById('banner-title').textContent,
    msg: document.getElementById('banner-msg').textContent, fix: document.getElementById('banner-fix').hidden,
    pill: document.getElementById('status-pill').textContent, timing: document.getElementById('timing').textContent,
    label: document.getElementById('view').getAttribute('aria-label') })`);
  check('infeasible request explained', /^Not enough room for 800 robots/.test(room.title) && /at most 4 fit/.test(room.msg) &&
    room.fix && room.pill === 'Too many robots' && /^Failed after/.test(room.timing) && /not enough room/.test(room.label) &&
    !/addRandomStartEnd/.test(room.msg), JSON.stringify(room));
  check('infeasible request is quick', loadMs < 5000, String(loadMs));
  // Too many robots for the original only (its rows/columns swap, Q7): the fixed version is offered.
  await load('#map=random&rows=2&cols=20&n=10&holes=0&method=ordered_move&compat=original&play=0', desk);
  const q7 = await evaluate(`[document.getElementById('banner-fix').hidden, document.getElementById('banner-note').textContent]`);
  check('fixed version offered when it fits', q7[0] === false && /fixed code draws from the whole grid/.test(q7[1]), JSON.stringify(q7));
  const probeTiming = await evaluate("document.getElementById('timing').textContent");
  check('fixed-code check timed', /^Failed after [\d,]+ ms in your browser; checking the fixed code took [\d,]+ ms\.$/.test(probeTiming), probeTiming);
  await evaluate("document.getElementById('banner-fix').click()");
  await sleep(500);
  sm = await evaluate('window.__demo.summary()');
  check('fixed version shown', sm.compat === 'fixed' && sm.error === null && sm.n === 10, JSON.stringify(sm));
  t0 = Date.now();
  await load('#map=random&rows=60&cols=80&n=800&holes=60&seed=1&method=distributed&compat=original&play=0', desk);
  check('hopeless large request fails fast', Date.now() - t0 < 5000, String(Date.now() - t0));
  noProblems('infeasible');
  // Maps that are not in the Map select (graph-only / internal) fall back to the default map.
  await load('#map=example-graph2&play=0', desk);
  sm = await evaluate('window.__demo.summary()');
  const mapSel = await evaluate("document.getElementById('map').value");
  check('hidden map falls back', sm.map === 'cambridge-champaign-video' && mapSel === sm.map && sm.error === null, JSON.stringify(sm) + ' ' + mapSel);
  // A custom speed adds one option, never more; speeds near zero are clamped.
  await load('#map=paper-example&speed=3&play=0', desk);
  for (const method of ['schedule5', 'algorithm2', 'distributed']) await evaluate(`window.__demo.setState({ method: '${method}' })`);
  const nSpeed = await evaluate(`document.querySelectorAll('#speed option[value="3"]').length`);
  check('custom speed listed once', nSpeed === 1, String(nSpeed));
  await load('#map=paper-example&speed=1e-9&play=0', desk);
  check('tiny speed clamped', (await evaluate('window.__demo.state.speed')) === 1);
  // Keyboard focus stays on a control when Step forward / Step back become disabled.
  await load('#map=paper-example&play=0', desk);
  const focusIds = await evaluate(`(() => { const f = document.getElementById('btn-fwd'); f.focus();
    for (let i = 0; i < 12; i++) document.activeElement.click();
    const atEnd = document.activeElement.id; const b = document.getElementById('btn-back');
    for (let i = 0; i < 12; i++) b.click();
    return [atEnd, document.activeElement.id, window.__demo.summary().t]; })()`);
  check('focus survives disabled step buttons', focusIds[0] === 'btn-back' && focusIds[1] === 'btn-fwd' && focusIds[2] === 0, JSON.stringify(focusIds));
  // Clearing a number field restores its value and solves nothing; typing is debounced.
  await load('#map=random&rows=10&cols=12&n=20&play=0', desk);
  const cleared = await evaluate(`(() => { const r = document.getElementById('rows'); const before = window.__demo.result();
    r.value = ''; r.dispatchEvent(new Event('change'));
    return [r.value, window.__demo.state.rows, window.__demo.result() === before]; })()`);
  check('cleared field restored', cleared[0] === '10' && cleared[1] === 10 && cleared[2], JSON.stringify(cleared));
  const typed = await evaluate(`(() => { const a = document.getElementById('agents');
    for (const v of ['21', '22', '23']) { a.value = v; a.dispatchEvent(new Event('change')); }
    const early = window.__demo.state.n;
    return new Promise(r => setTimeout(() => r([early, window.__demo.summary().n]), 900)); })()`);
  check('number fields debounced', typed[0] === 20 && typed[1] === 23, JSON.stringify(typed));
  // Debouncing across fields must retain every edit, including when another control applies
  // the pending request before the timer expires.
  const batched = await evaluate(`(async () => { const r = document.getElementById('rows'), c = document.getElementById('cols');
    r.value = '11'; r.dispatchEvent(new Event('change'));
    await new Promise(resolve => setTimeout(resolve, 100));
    c.value = '13'; c.dispatchEvent(new Event('change'));
    await new Promise(resolve => setTimeout(resolve, 800));
    return [window.__demo.state.rows, window.__demo.state.cols, r.value, c.value]; })()`);
  check('number edits batched across fields', JSON.stringify(batched) === '[11,13,"11","13"]', JSON.stringify(batched));
  const pendingMethod = await evaluate(`(async () => { const r = document.getElementById('rows'), m = document.getElementById('method');
    r.value = '12'; r.dispatchEvent(new Event('change'));
    m.value = 'algorithm2'; m.dispatchEvent(new Event('change'));
    const immediate = r.value;
    await new Promise(resolve => setTimeout(resolve, 200)); const result = window.__demo.result();
    await new Promise(resolve => setTimeout(resolve, 500));
    return [immediate, window.__demo.state.rows, window.__demo.state.method, window.__demo.result() === result]; })()`);
  check('method change consumes pending number edit once', JSON.stringify(pendingMethod) === '["12",12,"algorithm2",true]', JSON.stringify(pendingMethod));
  const clearOther = await evaluate(`(async () => { const r = document.getElementById('rows'), c = document.getElementById('cols');
    r.value = '14'; r.dispatchEvent(new Event('change'));
    c.value = ''; c.dispatchEvent(new Event('change'));
    await new Promise(resolve => setTimeout(resolve, 800));
    return [window.__demo.state.rows, window.__demo.state.cols, c.value]; })()`);
  check('clearing a field retains other pending edits', JSON.stringify(clearOther) === '[14,13,"13"]', JSON.stringify(clearOther));
  const pendingSeed = await evaluate(`(async () => { const seed = document.getElementById('seed');
    seed.value = '17'; seed.dispatchEvent(new Event('change')); document.getElementById('btn-reseed').click();
    await new Promise(resolve => setTimeout(resolve, 800));
    return [window.__demo.state.seed, seed.value]; })()`);
  check('reseed increments the pending seed', JSON.stringify(pendingSeed) === '[18,"18"]', JSON.stringify(pendingSeed));
  // A change from the controls shows the busy state first and solves after it has been painted.
  const busy = await evaluate(`(() => { const m = document.getElementById('map'); m.value = 'uiuc';
    m.dispatchEvent(new Event('change'));
    const now = [document.getElementById('status-pill').textContent, window.__demo.result().mapId === 'uiuc'];
    return new Promise(r => setTimeout(() => r(now.concat([window.__demo.summary().n])), 600)); })()`);
  check('busy state before solving', busy[0] === 'Computing…' && busy[1] === false && busy[2] === 27, JSON.stringify(busy));
  noProblems('controls');
  // Meets in the original ordered move are counted and marked.
  await load('#map=siebel-talbot&seed=1&method=ordered_move&compat=original&play=0', desk);
  sm = await evaluate('window.__demo.summary()');
  const ticks = await evaluate("document.querySelectorAll('#ticks .tick').length");
  check('meets marked', sm.meets === 17 && ticks > 0, JSON.stringify(sm) + ' ticks=' + ticks);
  noProblems('meets');

  // Every map x method x code version (with --sweep) or a sample.
  const maps = await evaluate("[...document.querySelectorAll('#map option')].map(o => o.value)");
  const methods = ['ordered_move', 'schedule5', 'algorithm2', 'distributed'];
  const results = [];
  for (const map of maps) {
    const nst = await evaluate(`window.OF_MAPS[${JSON.stringify(map)}] ? window.OF_MAPS[${JSON.stringify(map)}].stages.length : 1`);
    for (let stage = 0; stage < (sweep ? nst : 1); stage++) {
      for (const method of sweep ? methods : [methods[(maps.indexOf(map) + stage) % 4]]) {
        for (const compat of ['fixed', 'original']) {
          const r = await evaluate(`(() => { const s = window.__demo.setState(${JSON.stringify({ map, stage, method, compat })}); window.__demo.seek(1e9); return s; })()`);
          results.push(r);
          check(`${map}/${stage}/${method}/${compat} solved`, r.n > 0 && (r.error === null || compat === 'original'), JSON.stringify(r));
          if (r.error === null) {
            check(`${map}/${stage}/${method}/${compat} optimal`, r.totalDistance === r.optimalTotalDistance, JSON.stringify(r));
            check(`${map}/${stage}/${method}/${compat} bound`, r.makespan <= r.bound, JSON.stringify(r));
            if (compat === 'fixed') check(`${map}/${stage}/${method}/fixed collision-free`, r.meets === 0 && r.headOns === 0, JSON.stringify(r));
          }
        }
      }
    }
  }
  noProblems('sweep');
  const slowest = results.reduce((a, b) => (b.ms > a.ms ? b : a), results[0]);
  console.log(`${results.length} runs in the page; slowest ${Math.round(slowest.ms)} ms (${slowest.map} ${slowest.method} ${slowest.compat})`);

  await cdp.send('Target.closeTarget', { targetId });
  try { await cdp.send('Browser.close'); } catch (e) { /* closing */ }
  // Remove the temporary profile only after Chrome has exited (it writes to it until then).
  const exited = chrome.proc.exitCode !== null ? Promise.resolve() : new Promise((r) => chrome.proc.once('exit', r));
  chrome.proc.kill();
  await Promise.race([exited, sleep(5000)]);
  try { rmSync(chrome.profile, { recursive: true, force: true }); } catch (e) { /* ignore */ }

  if (failures.length) {
    console.error('FAILED (' + failures.length + '):\n  ' + failures.join('\n  '));
    process.exit(1);
  }
  console.log('demo OK' + (shotsDir ? '; screenshots in ' + shotsDir : ''));
}

main().catch((e) => { console.error(e); process.exit(2); });
