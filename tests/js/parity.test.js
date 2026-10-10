'use strict';
// Every run recorded in tests/fixtures/parity/*.json (written from the Python package by
// tools/make_parity.py) must be reproduced exactly by the browser engine.
const test = require('node:test');
const assert = require('node:assert');
const H = require('./helpers.js');

const OF = H.loadEngine();

for (const group of H.fixtureGroups()) {
  test('parity: ' + group, () => {
    const { runs, mismatches } = H.runGroup(OF, group);
    assert.ok(runs > 0, 'no runs in ' + group);
    assert.strictEqual(mismatches.length, 0,
      mismatches.length + ' of ' + runs + ' runs differ from Python:\n' + mismatches.slice(0, 15).join('\n'));
  });
}
