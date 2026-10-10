// Shared helper of make_demo_gif.mjs and make_social.mjs (not a script of its own): opens the
// browser demo (docs/index.html) from file:// in headless Chrome through the DevTools protocol and
// returns a small handle to drive it. Dependency-free: Node >= 22 (built-in WebSocket) and a
// Chrome/Chromium binary, taken from `chrome`, $CHROME, or the first of google-chrome,
// google-chrome-stable, chromium, chromium-browser on PATH. Same approach as tools/check_demo.mjs.

import { spawn } from 'node:child_process';
import { mkdtempSync, existsSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname, delimiter } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
export const PAGE_URL = pathToFileURL(join(here, '..', 'index.html')).href;

export function argOption(name) {
  const args = process.argv.slice(2);
  const i = args.indexOf(name);
  return i >= 0 ? args[i + 1] : undefined;
}

function findChrome(explicit) {
  if (explicit || process.env.CHROME) return explicit || process.env.CHROME;
  for (const dir of (process.env.PATH || '').split(delimiter)) {
    for (const name of ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser']) {
      const p = join(dir, name);
      if (existsSync(p)) return p;
    }
  }
  throw new Error('no Chrome found: pass --chrome PATH or set CHROME');
}

function launch(chromePath) {
  const profile = mkdtempSync(join(tmpdir(), 'of-media-chrome-'));
  const proc = spawn(findChrome(chromePath), [
    '--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run',
    '--no-default-browser-check', '--disable-gpu', '--hide-scrollbars', '--mute-audio',
    '--allow-file-access-from-files', '--force-color-profile=srgb', '--font-render-hinting=none',
    'about:blank'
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
    this.ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.id === undefined) return;
      const p = this.pending.get(msg.id);
      if (!p) return;
      this.pending.delete(msg.id);
      if (msg.error) p.reject(new Error(p.method + ': ' + msg.error.message));
      else p.resolve(msg.result);
    };
  }
  open() { return new Promise((res, rej) => { this.ws.onopen = res; this.ws.onerror = rej; }); }
  send(method, params = {}, sessionId) {
    const id = ++this.id;
    this.ws.send(JSON.stringify({ id, method, params, sessionId }));
    return new Promise((resolve, reject) => this.pending.set(id, { resolve, reject, method }));
  }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/**
 * Open the demo at `hash` (light theme, device scale 1, no autoplay) with the canvas area fixed to
 * `canvasWidth` CSS pixels. Returns { evaluate(expr), close() }.
 */
export async function openDemo({ hash, canvasWidth, chrome: chromePath }) {
  const chrome = await launch(chromePath);
  const cdp = new CDP(chrome.ws);
  await cdp.open();
  const { targetId } = await cdp.send('Target.createTarget', { url: 'about:blank' });
  const { sessionId } = await cdp.send('Target.attachToTarget', { targetId, flatten: true });
  const s = (method, params) => cdp.send(method, params, sessionId);
  const evaluate = async (expr) => {
    const r = await s('Runtime.evaluate', { expression: expr, returnByValue: true, awaitPromise: true });
    if (r.exceptionDetails) throw new Error('evaluate failed: ' + (r.exceptionDetails.exception?.description || r.exceptionDetails.text));
    return r.result.value;
  };
  await s('Runtime.enable');
  await s('Page.enable');
  await s('Emulation.setDeviceMetricsOverride', { width: Math.max(1280, canvasWidth + 500), height: 900, deviceScaleFactor: 1, mobile: false });
  // Reduced motion: the page does not start playing by itself.
  await s('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: 'light' }, { name: 'prefers-reduced-motion', value: 'reduce' }] });
  await s('Page.navigate', { url: PAGE_URL + hash });
  let ready = false;
  for (let i = 0; i < 200 && !ready; i++) {
    await sleep(50);
    try { ready = await evaluate('!!(window.__demo && window.__demo.ready)'); } catch (e) { /* loading */ }
  }
  if (!ready) throw new Error('the demo page did not load');
  await evaluate("window.__demo.pause(); window.__demo.setTheme('light')");
  // Fix the canvas area width (+2 for its border), independent of the page layout.
  await evaluate(`(() => { const w = document.getElementById('canvas-wrap'); w.style.width = '${canvasWidth + 2}px'; w.style.flex = 'none'; window.dispatchEvent(new Event('resize')); })()`);
  await sleep(400);
  const close = async () => {
    await cdp.send('Target.closeTarget', { targetId });
    try { await cdp.send('Browser.close'); } catch (e) { /* closing */ }
    // Remove the temporary profile only after Chrome has exited (it writes to it until then).
    const exited = chrome.proc.exitCode !== null ? Promise.resolve() : new Promise((r) => chrome.proc.once('exit', r));
    chrome.proc.kill();
    await Promise.race([exited, sleep(5000)]);
    try { rmSync(chrome.profile, { recursive: true, force: true }); } catch (e) { /* ignore */ }
  };
  return { evaluate, close, sleep };
}
