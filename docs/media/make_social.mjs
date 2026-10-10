#!/usr/bin/env node
// Regenerates docs/media/social.png, the 1200 x 675 preview card for posts and link previews,
// from a real frame of the browser demo (docs/index.html). docs/index.html names it in its
// og:image meta tag (by its GitHub Pages URL), so link previews of the demo show it.
//
//   node docs/media/make_social.mjs [--chrome PATH] [--t T]
//
// Dependencies: Node >= 22 (built-in WebSocket) and a Chrome/Chromium binary (from --chrome,
// $CHROME, or the first of google-chrome, google-chrome-stable, chromium, chromium-browser on
// PATH). No npm packages; the Chrome driver is ./demo_page.mjs.
//
// What it does: opens the demo in headless Chrome (light theme, device scale 1) on the
// "cambridge-champaign-video" map, CAMBRIDGE -> CHAMPAIGN, ordered_move, fixed code; seeks to time
// T (default 16.5, mid-transformation; the page's own interpolation) and composes, inside the page,
// the canvas (copied pixel for pixel) with a title and the run's numbers from
// window.__demo.summary(). Text uses the page's system font stack.
//
// Deterministic: byte-identical between runs with the same Chrome build and fonts; visually
// identical otherwise.

import { writeFileSync } from 'node:fs';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { openDemo, argOption as opt } from './demo_page.mjs';

const here = dirname(fileURLToPath(import.meta.url));
const out = join(here, 'social.png');
const W = 1200, H = 675, MARGIN = 40;
const T = opt('--t') !== undefined ? Number(opt('--t')) : 16.5;

const COMPOSE = `((W, H, M) => {
  const cv = document.getElementById('view');
  const s = window.__demo.summary();
  const css = getComputedStyle(document.documentElement);
  const v = (k) => css.getPropertyValue(k).trim();
  const font = v('--font');
  const fmt = (x) => String(x).replace(/\\B(?=(\\d{3})+(?!\\d))/g, ',');
  const st = OF.getMap(s.map).stages[s.stage];
  const label = String(st.label || st.name).replace(/\\s*->\\s*/g, ' \\u2192 ');
  const c = document.createElement('canvas');
  c.width = W; c.height = H;
  const g = c.getContext('2d');
  g.fillStyle = v('--bg'); g.fillRect(0, 0, W, H);
  // Header.
  g.textBaseline = 'alphabetic';
  g.fillStyle = v('--accent');
  g.font = '600 17px ' + font;
  g.fillText('IEEE CDC 2012 \\u00b7 IEEE CDC 2013 \\u00b7 open source, runs in the browser', M, 58);
  g.fillStyle = v('--ink');
  const title = 'Distance Optimal Multi-Agent Formation Transformation';
  let titleSize = 42;
  do { g.font = '700 ' + titleSize + 'px ' + font; titleSize--; }
  while (g.measureText(title).width > W - 2 * M && titleSize >= 24);
  if (g.measureText(title).width > W - 2 * M) throw new Error('title overflows preview card');
  g.fillText(title, M, 108);
  g.fillStyle = v('--muted');
  g.font = '400 21px ' + font;
  g.fillText('n robots, minimum total distance, no collisions, at most n + \\u2113 \\u2212 1 steps', M, 142);
  // The canvas, in a white card.
  const x0 = Math.round((W - cv.width) / 2), y0 = 166;
  g.fillStyle = v('--border');
  g.fillRect(x0 - 1, y0 - 1, cv.width + 2, cv.height + 2);
  g.drawImage(cv, x0, y0);
  // Footer.
  const yF = y0 + cv.height + 34;
  const left = label + ' \u00b7 ' + s.n + ' robots \u00b7 distance ' + fmt(s.totalDistance) +
    ' (optimal) \u00b7 ' + s.makespan + ' steps';
  const right = 'ru-arcl.github.io/optimal-formation-transformation';
  g.font = '500 16px ' + font;
  const wl = g.measureText(left).width;
  g.fillStyle = v('--ink');
  g.fillText(left, M, yF);
  g.font = '400 16px ' + font;
  const wr = g.measureText(right).width;
  g.textAlign = 'right';
  g.fillStyle = v('--muted');
  g.fillText(right, W - M, yF);
  if (M + wl + 24 > W - M - wr) throw new Error('footer texts overlap');
  return { url: c.toDataURL('image/png'), s, cw: cv.width, ch: cv.height, yF };
})(${W}, ${H}, ${MARGIN})`;

async function main() {
  const page = await openDemo({ hash: '#map=cambridge-champaign-video&stage=0&method=ordered_move&compat=fixed', canvasWidth: W - 2 * MARGIN, chrome: opt('--chrome') });
  const sm = await page.evaluate(`window.__demo.seek(${T})`).catch(async (e) => { await page.close(); throw e; });
  if (sm.error || sm.meets || sm.headOns || sm.totalDistance !== sm.optimalTotalDistance) throw new Error('unexpected result: ' + JSON.stringify(sm));
  let r;
  try {
    r = await page.evaluate(COMPOSE);
  } finally {
    await page.close();
  }
  if (r.yF > H - 12) throw new Error('layout overflow: footer at ' + r.yF);
  writeFileSync(out, Buffer.from(r.url.split(',')[1], 'base64'));
  console.log(`wrote ${out}: ${W}x${H}, canvas ${r.cw}x${r.ch}, t = ${r.s.t} / ${r.s.T}`);
}

main().catch((e) => { console.error(e); process.exit(1); });
