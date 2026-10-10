'use strict';
// Entry point for `node --test tests/js/` (npm test): Node 22 resolves the directory argument to
// this file, which loads every *.test.js next to it into one test run. (A runner that expands
// directories itself picks up the *.test.js files directly and ignores this file.)
const fs = require('fs');
const path = require('path');

for (const f of fs.readdirSync(__dirname).sort()) {
  if (f.endsWith('.test.js')) require(path.join(__dirname, f));
}
