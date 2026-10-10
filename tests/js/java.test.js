'use strict';
// JavaHashSet / JavaHashMap iteration orders, JavaRandom streams and grid adjacency orders against
// tests/fixtures/parity/java.json (written by tools/make_parity.py from optimal_formation._java).
const test = require('node:test');
const assert = require('node:assert');
const crypto = require('crypto');
const H = require('./helpers.js');

const OF = H.loadEngine();
const J = OF.java;
const fx = H.fixture('java');

test('JavaHashSet / JavaHashMap operation sequences', () => {
  for (const seq of fx.hash) {
    const m = seq.map ? new J.JavaHashMap(seq.kind) : new J.JavaHashSet(null, seq.kind);
    const snaps = new Map(seq.snaps.map(([i, s]) => [i, s]));
    seq.ops.forEach((op, i) => {
      if (op[0] === 2) m.clear();
      else if (op[0] === 1) m.remove(op[1]);
      else if (seq.map) m.put(op[1], op[2]);
      else m.add(op[1]);
      if (snaps.has(i)) {
        const got = seq.map ? m.items() : m.toList();
        assert.deepStrictEqual(got, snaps.get(i), seq.id + ' after op ' + i);
      }
    });
    assert.deepStrictEqual(seq.map ? m.items() : m.toList(), seq.final, seq.id + ' final');
    assert.strictEqual(m.capacity, seq.capacity, seq.id + ' capacity');
    assert.strictEqual(m.size, seq.size, seq.id + ' size');
  }
});

test('JavaHashSet bulk insertion orders (incl. treeified identity bins)', () => {
  for (const b of fx.bulk) {
    let s;
    if (b.collection) {
      s = new J.JavaHashSet(b.keys, b.kind);
    } else {
      s = new J.JavaHashSet(null, b.kind);
      for (const k of b.keys) s.add(k);
    }
    assert.deepStrictEqual(s.toList(), b.order, b.kind + ' n=' + b.keys.length);
    assert.strictEqual(s.capacity, b.capacity);
  }
});

test('JavaRandom streams', () => {
  for (const r of fx.random) {
    const g = new J.JavaRandom(BigInt(r.seed));
    assert.deepStrictEqual(r.nextDouble.map(() => g.nextDouble()), r.nextDouble, 'nextDouble seed ' + r.seed);
    assert.deepStrictEqual(r.nextInt.map(() => g.nextInt()), r.nextInt, 'nextInt seed ' + r.seed);
    assert.deepStrictEqual(r.bounds.map((b) => g.nextInt(b)), r.nextIntBound, 'nextInt(bound) seed ' + r.seed);
    assert.deepStrictEqual(r.nextLong.map(() => String(g.nextLong())), r.nextLong, 'nextLong seed ' + r.seed);
    assert.deepStrictEqual(r.nextBoolean.map(() => g.nextBoolean()), r.nextBoolean);
    assert.deepStrictEqual(r.nextFloat.map(() => g.nextFloat()), r.nextFloat);
    assert.deepStrictEqual(r.mathRandomTimes21.map(() => Math.trunc(g.random() * 21)), r.mathRandomTimes21);
  }
});

test('grid adjacency orders (HashSet<Integer> per vertex)', () => {
  for (const a of fx.adjacency) {
    const g = OF.graph.gridWithHoles(a.rows, a.cols, a.holes, 'java', a.compat);
    const keys = Array.from(g.adj.keys()).sort((x, y) => x - y);
    const adj = keys.map((k) => [k, g.neighbors(k)]);
    if (a.adj) {
      assert.deepStrictEqual(adj, a.adj, a.rows + 'x' + a.cols + ' ' + a.compat);
    } else {
      const h = crypto.createHash('sha1').update(JSON.stringify(adj)).digest('hex');
      assert.strictEqual(h, a.sha1, a.rows + 'x' + a.cols);
    }
  }
});
