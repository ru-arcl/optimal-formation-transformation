'use strict';
// Shared helpers for the parity tests: load the classic-script engine into node (globalThis.OF) in
// dependency order, read the fixtures written by tools/make_parity.py and compare outputs.
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');

const ROOT = path.resolve(__dirname, '..', '..');
const ENGINE_FILES = [
  'docs/js/maps-data.js',
  'docs/js/engine/_java.js',
  'docs/js/engine/graph.js',
  'docs/js/engine/bfs.js',
  'docs/js/engine/matching.js',
  'docs/js/engine/planning.js',
  'docs/js/engine/ordering.js',
  'docs/js/engine/check.js',
  'docs/js/engine/schedulers/common.js',
  'docs/js/engine/schedulers/ordered_move.js',
  'docs/js/engine/schedulers/schedule5.js',
  'docs/js/engine/schedulers/algorithm2.js',
  'docs/js/engine/schedulers/distributed.js',
  'docs/js/engine/api.js',
];

function loadEngine() {
  for (const f of ENGINE_FILES) require(path.join(ROOT, f));
  return globalThis.OF;
}

function fixture(group) {
  const p = path.join(ROOT, 'tests', 'fixtures', 'parity', group + '.json');
  return JSON.parse(fs.readFileSync(p, 'utf8'));
}

function fixtureGroups() {
  return fs.readdirSync(path.join(ROOT, 'tests', 'fixtures', 'parity'))
    .filter((f) => f.endsWith('.json') && f !== 'java.json')
    .map((f) => f.slice(0, -5))
    .sort();
}

/** Inverse of make_parity.encode_seq: "<first>:<moves>" -> ids. */
function decodeSeq(text, cols) {
  if (text === '') return [];
  const colon = text.indexOf(':');
  const seq = [parseInt(text.slice(0, colon), 10)];
  const moves = text.slice(colon + 1);
  const delta = { '.': 0, r: 1, l: -1, d: cols, u: -cols };
  let i = 0;
  while (i < moves.length) {
    let k = 0;
    while (moves[i] >= '0' && moves[i] <= '9') k = 10 * k + (moves.charCodeAt(i++) - 48);
    if (k === 0) k = 1;
    const c = moves[i];
    if (c === '(') {
      const j = moves.indexOf(')', i);
      seq.push(parseInt(moves.slice(i + 1, j), 10));
      i = j + 1;
      continue;
    }
    if (!(c in delta)) throw new Error('bad move ' + c + ' in ' + text);
    for (let r = 0; r < k; r++) seq.push(seq[seq.length - 1] + delta[c]);
    i++;
  }
  return seq;
}

/** Trajectories (one string per agent) + number of states T -> positions[t][i]. */
function decodePositions(trajs, T, cols) {
  const tr = trajs.map((s) => decodeSeq(s, cols));
  for (const t of tr) if (t.length !== T) throw new Error('trajectory length ' + t.length + ' != T ' + T);
  const out = [];
  for (let t = 0; t < T; t++) out.push(tr.map((x) => x[t]));
  return out;
}

function digest(events, log, moves) {
  const text = JSON.stringify([events, log, moves === undefined ? null : moves]);
  return crypto.createHash('sha1').update(text).digest('hex').slice(0, 16);
}

function eq(a, b) { return JSON.stringify(a) === JSON.stringify(b); }

function short(x) {
  const s = JSON.stringify(x);
  return s === undefined ? 'undefined' : (s.length > 160 ? s.slice(0, 160) + '...' : s);
}

/** Differences between a JS result and a fixture output (empty array = identical). */
function compare(res, exp, cols, blobs) {
  const diffs = [];
  const get = (k) => (typeof exp[k] === 'number' && ['starts', 'goals', 'holes', 'paths'].includes(k) ? blobs[exp[k]] : exp[k]);
  const check = (name, a, b) => { if (!eq(a, b)) diffs.push(name + ': js ' + short(a) + ' != py ' + short(b)); };
  if (exp.error) {
    check('error', res.error ? { name: res.error.name, message: res.error.message } : null, exp.error);
    const pos = exp.positions === null ? null : decodePositions(exp.positions, exp.T, cols);
    check('positions', res.positions === undefined ? null : res.positions, pos);
    return diffs;
  }
  if (res.error) {
    diffs.push('unexpected error ' + res.error.name + ': ' + res.error.message);
    return diffs;
  }
  for (const k of ['n', 'starts', 'goals', 'rejected']) check(k, res[k], get(k));
  check('holes', res.holes.map((c) => c[1] * cols + c[0] + 1), get('holes'));
  check('paths', res.paths, get('paths').map((s) => decodeSeq(s, cols)));
  check('positions', res.positions, decodePositions(exp.positions, exp.T, cols));
  for (const k of ['makespan', 'totalDistance', 'optimalTotalDistance', 'ell', 'bound', 'meets', 'headOns',
    'terminated', 'moves']) check(k, res[k] === undefined ? null : res[k], exp[k]);
  if (exp.events !== undefined) check('events', res.events, exp.events);
  check('digest', digest(res.events, res.log, res.moves), exp.digest);
  return diffs;
}

/** Run every case of a fixture group; returns {runs, mismatches: [text]}. */
function runGroup(OF, group, filter) {
  const fx = fixture(group);
  const mismatches = [];
  let runs = 0;
  for (const c of fx.cases) {
    if (filter && !filter(c)) continue;
    for (const [method, compat, order, k] of c.runs) {
      const opts = Object.assign({ method, compat, order }, c.opts || {});
      let res;
      try {
        res = OF.solve(c.instance, opts);
      } catch (e) {
        mismatches.push(`${group} ${c.id} ${method}/${compat}/${order}: threw ${e && e.stack}`);
        runs++;
        continue;
      }
      const d = compare(res, fx.outputs[k], c.cols, fx.blobs);
      if (d.length) mismatches.push(`${group} ${c.id} ${method}/${compat}/${order}:\n    ` + d.join('\n    '));
      runs++;
    }
  }
  return { runs, mismatches };
}

module.exports = { ROOT, ENGINE_FILES, loadEngine, fixture, fixtureGroups, decodeSeq, decodePositions, digest, compare, runGroup };
