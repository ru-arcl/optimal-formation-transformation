#!/usr/bin/env node
// Regenerates docs/media/demo.gif (the README hero) from the live browser demo (docs/index.html).
//
//   node docs/media/make_demo_gif.mjs [--chrome PATH] [--keep-frames DIR]
//
// Dependencies: Node >= 22 (built-in WebSocket), a Chrome/Chromium binary (from --chrome, $CHROME,
// or the first of google-chrome, google-chrome-stable, chromium, chromium-browser on PATH) and
// ffmpeg (4.4 or newer) on PATH. No npm packages; the Chrome driver is ./demo_page.mjs.
//
// What it does: opens the demo page from file:// in headless Chrome (light theme, device scale 1),
// selects the "cambridge-champaign-video" map (the hole pattern of our 2012 demo video), the
// ordered_move scheduler and the fixed code, and steps through CAMBRIDGE -> CHAMPAIGN (stage 0) and
// CHAMPAIGN -> CAMBRIDGE (stage 1) with the page's window.__demo.seek hook (SUB frames per time
// step, the page's own interpolation). Each frame is the page's canvas, copied pixel for pixel,
// between a caption strip and a status line drawn in the page from window.__demo.summary(). The
// frames are assembled with ffmpeg (palettegen + paletteuse, one global palette); the first and
// last frame of each stage are held 1.1 s, and the GIF loops (its last frame equals its first).
// --keep-frames DIR keeps the PNG frames (f0000.png, ...) in DIR.
//
// Deterministic: with the same Chrome and ffmpeg builds the output is byte-identical between runs
// (software rasterization; playback is driven by seek, not by the clock). Other builds or fonts
// give a visually identical result.

import { spawnSync } from 'node:child_process';
import { mkdtempSync, mkdirSync, writeFileSync, rmSync, statSync, copyFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { openDemo, argOption as opt } from './demo_page.mjs';

const here = dirname(fileURLToPath(import.meta.url));
const outGif = join(here, 'demo.gif');

// ---------------------------------------------------------------- parameters
const CANVAS_W = 720;      // CSS width of the canvas area (device scale 1: pixels)
const SUB = 3;             // frames per time step
const FRAME_CS = 5;        // centiseconds per moving frame (3 frames/step -> ~6.7 steps/s)
const HOLD_CS = 110;       // first/last frame of each stage
const STAGES = [0, 1];     // doCAtoCH, doCHtoCA

// In-page: the canvas under a caption strip, as a PNG data URL.
const COMPOSE = `(() => {
  const cv = document.getElementById('view');
  const s = window.__demo.summary();
  const st = OF.getMap(s.map).stages[s.stage];
  const label = String(st.label || st.name).replace(/\\s*->\\s*/g, ' \\u2192 ');
  const W = cv.width, H = cv.height, top = 30, bottom = 22;
  const out = document.createElement('canvas');
  out.width = W; out.height = H + top + bottom;
  const g = out.getContext('2d');
  const css = getComputedStyle(document.documentElement);
  const v = (k) => css.getPropertyValue(k).trim();
  const font = v('--font');
  g.fillStyle = v('--cv-bg'); g.fillRect(0, 0, out.width, out.height);
  g.drawImage(cv, 0, top);
  g.textBaseline = 'middle';
  g.fillStyle = v('--ink');
  g.font = '600 15px ' + font;
  g.fillText(label, 12, top / 2 + 1);
  g.textAlign = 'right';
  g.font = '500 13px ' + font;
  g.fillStyle = v('--muted');
  const t = Math.floor(s.t + 1e-9);
  g.fillText('t = ' + String(t).padStart(2, '\\u2007') + ' / ' + s.T, W - 12, top / 2 + 1);
  g.textAlign = 'left';
  g.font = '12px ' + font;
  const fmt = (x) => String(x).replace(/\\B(?=(\\d{3})+(?!\\d))/g, ',');
  g.fillText(s.n + ' robots \\u00b7 total distance ' + fmt(s.totalDistance) + ' (optimal ' + fmt(s.optimalTotalDistance) +
    ') \\u00b7 makespan ' + s.makespan + ' \\u2264 n + \\u2113 \\u2212 1 = ' + s.bound + ' \\u00b7 ' +
    (s.meets + s.headOns) + ' collisions', 12, top + H + bottom / 2 - 2);
  return { url: out.toDataURL('image/png'), t: s.t, T: s.T, n: s.n, w: out.width, h: out.height, label };
})()`;

async function main() {
  const page = await openDemo({ hash: '#map=cambridge-champaign-video&stage=0&method=ordered_move&compat=fixed', canvasWidth: CANVAS_W, chrome: opt('--chrome') });
  const { evaluate, sleep } = page;

  const workDir = opt('--keep-frames') || mkdtempSync(join(tmpdir(), 'of-media-frames-'));
  mkdirSync(workDir, { recursive: true });
  const list = [];
  let k = 0;
  let size = null;
  const grab = async (cs) => {
    const f = await evaluate(COMPOSE);
    if (size && (size.w !== f.w || size.h !== f.h)) throw new Error('frame size changed');
    size = { w: f.w, h: f.h };
    const name = `f${String(k++).padStart(4, '0')}.png`;
    writeFileSync(join(workDir, name), Buffer.from(f.url.split(',')[1], 'base64'));
    list.push({ name, cs });
    return f;
  };

  for (const stage of STAGES) {
    const sm = await evaluate(`window.__demo.setState({ map: 'cambridge-champaign-video', stage: ${stage}, method: 'ordered_move', compat: 'fixed' }, { play: false })`);
    if (sm.error || sm.meets || sm.headOns || sm.totalDistance !== sm.optimalTotalDistance) throw new Error('unexpected result: ' + JSON.stringify(sm));
    await sleep(100);
    const T = sm.T;
    for (let j = 0; j <= T * SUB; j++) {
      await evaluate(`window.__demo.seek(${j / SUB})`);
      const f = await grab(j === 0 || j === T * SUB ? HOLD_CS : FRAME_CS);
      if (j === 0) console.log(`stage ${stage}: ${f.label}, n=${f.n}, T=${T}, frame ${f.w}x${f.h}`);
    }
  }

  await page.close();

  // A constant-rate sequence (a held frame is repeated), so that every GIF delay is exactly FRAME_CS:
  // ffmpeg's GIF muxer rounds variable durations unevenly. Repeated frames cost a few bytes each
  // (diff_mode=rectangle encodes only the changed rectangle).
  let seq = 0;
  for (const f of list) {
    for (let r = 0; r < Math.round(f.cs / FRAME_CS); r++) {
      copyFileSync(join(workDir, f.name), join(workDir, `s${String(seq++).padStart(5, '0')}.png`));
    }
  }
  const fps = String(100 / FRAME_CS);
  const run = (argv) => {
    const r = spawnSync('ffmpeg', ['-hide_banner', '-loglevel', 'error', '-y', ...argv], { cwd: workDir, stdio: 'inherit' });
    if (r.status !== 0) throw new Error('ffmpeg failed: ' + argv.join(' '));
  };
  const input = ['-framerate', fps, '-i', 's%05d.png'];
  run([...input, '-vf', 'palettegen=max_colors=128:stats_mode=full:reserve_transparent=0', '-frames:v', '1', '-update', '1', 'palette.png']);
  run([...input, '-i', 'palette.png', '-lavfi', 'paletteuse=dither=none:diff_mode=rectangle', '-loop', '0',
    '-fflags', '+bitexact', '-flags', '+bitexact', outGif]);
  if (!opt('--keep-frames')) rmSync(workDir, { recursive: true, force: true });
  console.log(`wrote ${outGif}: ${list.length} distinct frames (${seq} at ${fps} fps), ${size.w}x${size.h}, ${(statSync(outGif).size / 1024).toFixed(0)} KiB`);
}

main().catch((e) => { console.error(e); process.exit(1); });
