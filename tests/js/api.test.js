'use strict';
// API-level checks of the browser engine (independent of the parity fixtures).
const test = require('node:test');
const assert = require('node:assert');
const fs = require('fs');
const path = require('path');
const H = require('./helpers.js');

const OF = H.loadEngine();

test('engine files are classic scripts that work from file:// (no modules, no fetch)', () => {
  for (const f of H.ENGINE_FILES) {
    const src = fs.readFileSync(path.join(H.ROOT, f), 'utf8');
    assert.ok(!/^\s*(import|export)\s/m.test(src), f + ' uses ES module syntax');
    assert.ok(!/\bfetch\s*\(|XMLHttpRequest|\brequire\s*\(/.test(src), f + ' loads data at run time');
    assert.ok(src.includes("typeof window !== 'undefined' ? window : globalThis"), f + ' lacks the wrapper');
  }
});

test('paper example (CDC\'12 Fig. 1 / Table I)', () => {
  const r = OF.solve({ map: 'paper-example' });
  assert.strictEqual(r.error, null);
  assert.deepStrictEqual([r.n, r.totalDistance, r.optimalTotalDistance, r.makespan, r.ell, r.bound], [6, 44, 44, 8, 11, 16]);
  assert.strictEqual(r.collisionFree, true);
  assert.strictEqual(r.stage, 'createExampleGridSystem');
  const t1 = OF.solve({ map: 'paper-example' }, { method: 'algorithm2', tieBreak: 'high' });
  assert.strictEqual(t1.makespan, 8);
});

test('every method on every compat/order is collision-free in fixed mode on a city map', () => {
  for (const method of OF.METHODS) {
    for (const order of ['java', 'sorted']) {
      const r = OF.solve({ map: 'cambridge-champaign-video', stage: 1 }, { method, order });
      assert.strictEqual(r.error, null);
      assert.strictEqual(r.collisionFree, true, method + '/' + order);
      assert.strictEqual(r.totalDistance, r.optimalTotalDistance, method + '/' + order);
      assert.strictEqual(r.terminated, 'done');
    }
  }
});

test('155 agents on 28x72 solve in under a second', () => {
  for (const method of OF.METHODS) {
    for (const compat of ['original', 'fixed']) {
      const t0 = process.hrtime.bigint();
      const r = OF.solve({ map: 'cambridge-champaign', stage: 0, seed: 2 }, { method, compat });
      const ms = Number(process.hrtime.bigint() - t0) / 1e6;
      assert.strictEqual(r.n, 155);
      assert.ok(ms < 1000, method + '/' + compat + ' took ' + ms.toFixed(0) + ' ms');
    }
  }
});

test('original-code exceptions and invalid input are returned, not thrown', () => {
  const r = OF.solve({ rows: 3, cols: 3, holes: [[1, 0], [1, 1], [1, 2]], starts: [[0, 0]], goals: [[2, 2]] },
    { compat: 'original' });
  assert.strictEqual(r.error.name, 'java.lang.ArrayIndexOutOfBoundsException');
  assert.strictEqual(r.error.original, true);
  const v = OF.solve({ rows: 3, cols: 3, starts: [[5, 0]], goals: [[0, 2]] });
  assert.strictEqual(v.error.name, 'ValueError');
  assert.strictEqual(v.error.original, false);
  assert.throws(() => OF.solve({ map: 'no-such-map' }));
  for (const id of ['__proto__', 'constructor', 'toString', 'hasOwnProperty']) {
    assert.throws(() => OF.getMap(id), /unknown map/);
    assert.throws(() => OF.solve({ map: id }), /unknown map/);
  }
  assert.throws(() => OF.solve({ map: 'uiuc' }, { method: 'legacy_greedy' }));
});

test('Lemma 6 in fixed mode rejects injected paths that are not a shortest path set', () => {
  // a non-simple path, and simple paths whose union has the cycle 4 -> 7 -> 4: ValueError (as
  // planning.py), never the internal post-condition error; original mode keeps the Java result
  const nonSimple = { rows: 3, cols: 3, paths: [[5, 2, 5, 4]], lemma6: true };
  const cyclic = { rows: 3, cols: 3, paths: [[4, 7, 8], [7, 4, 5, 8, 9, 6], [5, 8, 9, 6, 3]], lemma6: true };
  for (const method of OF.METHODS) {
    const a = OF.solve(nonSimple, { method });
    assert.strictEqual(a.error.name, 'ValueError');
    assert.strictEqual(a.error.message,
      'path 0 is not a simple path (vertex 5 appears twice); Lemma 6 needs a shortest path set');
    const b = OF.solve(cyclic, { method });
    assert.strictEqual(b.error.name, 'ValueError');
    assert.match(b.error.message, /directed cycle 4 -> 7 -> 4 /);
  }
  const g = OF.buildGraph(3, 3, null, 'fixed', 'java');
  assert.throws(() => OF.planning.orderInjectedPaths(g, [[5, 2, 5, 4]], 'fixed'),
    (e) => e instanceof OF.java.ValueError && /not a simple path/.test(e.message));
  assert.deepStrictEqual(OF.solve(nonSimple, { compat: 'original', maxSteps: 0 }).paths, [[5, 4]]);
  assert.strictEqual(OF.solve(cyclic, { compat: 'original', maxSteps: 0 }).error, null);
});

test('Lemma 6 in fixed mode rejects injected paths with a non-edge step (as planning.py)', () => {
  // 1 -> 3 and 2 -> 4 on a 1x4 grid are not edges: fixed mode refuses them for every method; the
  // original keeps them, and the result reports the teleports in nonUnit
  const inst = { rows: 1, cols: 4, paths: [[1, 3], [2, 4]], lemma6: true };
  for (const method of OF.METHODS) {
    const r = OF.solve(inst, { method });
    assert.ok(r.error, method);
    assert.strictEqual(r.error.name, 'ValueError', method);
    assert.strictEqual(r.error.message, 'path 0 uses 1 -> 3, which is not an edge', method);
    const o = OF.solve(inst, { method, compat: 'original' });
    assert.strictEqual(o.error, null, method);
    assert.deepStrictEqual(o.nonUnit.map((m) => m.slice(1)), [[0, 1, 3], [1, 2, 4]], method);
  }
  const ok = OF.solve({ rows: 1, cols: 4, paths: [[1, 2], [3, 4]], lemma6: true });
  assert.deepStrictEqual(ok.nonUnit, []);
});

test('schedule5 in fixed mode refuses a head-on-only collision (as schedule5.py)', () => {
  // strict schedule positions [[1, 3], [2, 3], [3, 2]]: no meet, but robots 0 and 1 swap at t = 2
  const S = OF.schedulers;
  const q = [[1, 2, 3], [3, 2]];
  assert.deepStrictEqual(OF.check.findMeets(S.schedule5(q, { compat: 'original' }).positions), []);
  assert.deepStrictEqual(OF.check.findHeadOns(S.schedule5(q, { compat: 'original' }).positions), [[2, 0, 1]]);
  assert.throws(() => S.schedule5(q, {}), (e) => e instanceof OF.java.ValueError && /Lemma-6 order .*t=2/.test(e.message));
  const r = OF.solve({ rows: 1, cols: 3, paths: q }, { method: 'schedule5' });
  assert.strictEqual(r.error.name, 'ValueError');
});

test('Algorithm 2 switches with the lower index on a distance tie (as algorithm2.py)', () => {
  const r = OF.solve({ rows: 3, cols: 3, paths: [[5], [4, 5, 6], [2, 5, 8]] }, { method: 'algorithm2' });
  assert.strictEqual(r.error, null);
  assert.deepStrictEqual(r.events, [{ t: 1, switch: [0, 1, 5] }, { t: 2, switch: [1, 2, 5] }]);
  assert.deepStrictEqual(r.positions, [[5, 4, 2], [6, 5, 2], [6, 8, 5]]);
});

test('original-mode render does not throw on a generic graph with exactly one vertex (Q32 boundary)', () => {
  const inst = { rows: 1, cols: 1, holes: { kind: 'random_percent', fraction: 0, seed: 1 },
    starts: [[0, 0]], goals: [[0, 0]] };
  for (const method of OF.METHODS) {
    const r = OF.solve(inst, { method, compat: 'original' });
    assert.strictEqual(r.error, null, method);
    assert.strictEqual(r.graph.generic && r.graph.size, 1, method);
  }
});

test('schedule5 in fixed mode refuses paths that are not in a Lemma-6 order (as schedule5.py)', () => {
  const S = OF.schedulers;
  const q = [[3, 4], [1, 2, 3, 4, 5, 6]]; // CDC'13 Fig. 3, Q as drawn
  assert.throws(() => S.schedule5(q, {}), (e) => e instanceof OF.java.ValueError && /Lemma-6 order .*t=4/.test(e.message));
  assert.deepStrictEqual(OF.check.findMeets(S.schedule5(q, { compat: 'original' }).positions), [[4, 0, 1, 4]]);
  assert.throws(() => S.schedule5([[1, 2], [1, 3]], {}), /distinct/);
  assert.throws(() => S.schedule5([[1, 3], [2, 3]], {}), /distinct/);
  const r = OF.solve({ rows: 1, cols: 6, paths: q, lemma6: true }, { method: 'schedule5' });
  assert.strictEqual(r.error, null);
  assert.strictEqual(r.collisionFree, true);
  const bad = OF.solve({ rows: 1, cols: 6, paths: q }, { method: 'schedule5' });
  assert.strictEqual(bad.error.name, 'ValueError');
});

test('distributed in fixed mode validates its input (as distributed.py)', () => {
  const S = OF.schedulers;
  assert.throws(() => S.distributedSchedule([[1, 2], [2, 1]], {}), /directed cycle 1 -> 2 -> 1/);
  assert.strictEqual(S.distributedSchedule([[1, 2], [2, 1]], { compat: 'original' }).terminated, 'no_progress');
  assert.throws(() => S.distributedSchedule([[1, 2, 1, 2]], {}), /not simple/);
  assert.throws(() => S.distributedSchedule([[1, 2, 3], [3, 2]], {}), /directed cycle/);
  assert.throws(() => S.distributedSchedule([[1, 1, 2]], {}), /consecutively/);
});

test('a hopeless random request fails at once, with the numbers (as graph.py)', () => {
  const t0 = Date.now();
  const r = OF.solve({ rows: 60, cols: 80, random: { n: 800, holes: 0.6, seed: 1 } }, { method: 'distributed', compat: 'original' });
  assert.strictEqual(r.error.name, '<infinite loop>');
  assert.match(r.error.message, /800 start\/goal pairs requested but at most 799 fit \(645 placed\)/);
  assert.ok(Date.now() - t0 < 3000);
  const f = OF.solve({ rows: 2, cols: 2, random: { n: 800, holes: 0, seed: 1 } }, { method: 'distributed' });
  assert.strictEqual(f.error.name, 'ValueError');
  assert.match(f.error.message, /at most 4 fit \(0 placed\)/);
});

test('APSP keeps the last index of a repeated target (HashMap.put)', () => {
  const g = OF.graph.create2DGridGraph(1, 3, 'java', 'original');
  assert.deepStrictEqual(OF.bfs.computeAllPairsShortestPaths(g, [1, 1], [1, 1], 'original'), [[null, [1]], [null, [1]]]);
  assert.throws(() => OF.bfs.computeAllPairsShortestPaths(g, [1], [1, 1], 'original'), /\|T\| > \|S\|/);
});

test('coordinate helpers and map listing', () => {
  assert.deepStrictEqual(OF.idToXY(1, 7), [0, 0]);
  assert.deepStrictEqual(OF.idToXY(OF.xyToId(5, 3, 7), 7), [5, 3]);
  assert.ok(OF.listMaps().includes('cambridge-champaign-video'));
  const m = OF.getMap('uiuc');
  assert.strictEqual(OF.getStage(m, 'doUtoC').n, 27);
});

test('fixture encoding round-trips (decoder agrees with the Python encoder)', () => {
  assert.deepStrictEqual(H.decodeSeq('5:3r.d(40)2u', 10), [5, 6, 7, 8, 8, 18, 40, 30, 20]);
  for (const group of H.fixtureGroups()) {
    const fx = H.fixture(group);
    for (const o of fx.outputs) if (o.positions) H.decodePositions(o.positions, o.T, 7);
  }
});
