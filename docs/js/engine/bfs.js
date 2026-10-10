/* Breadth-first search with the original's tie-breaks: port of optimal_formation/bfs.py
 * (BFS.java + PathFinderWorker.java). FIFO queue, neighbours in adjacency-set order, the root is not
 * marked visited, doWork(v, n) for every neighbour, stop rules checked after every doWork. */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};
  var J = OF.java;

  /** The path root..v recorded by PathFinderWorker.doWork. */
  function walkParents(parent, v) {
    var out = [];
    var temp = v;
    for (;;) {
      out.push(temp);
      temp = parent.get(temp);
      if (parent.get(temp) === temp) break;
    }
    out.push(temp);
    out.reverse();
    return out;
  }

  /** BFS.bfs / bfsStopper* loop; work(v, n) returning true stops the search. */
  function bfs(graph, rootId, work) {
    var visited = new Set();
    var queue = [rootId];
    var head = 0;
    while (head < queue.length) {
      var v = queue[head++];
      var ns = graph.neighbors(v);
      for (var i = 0; i < ns.length; i++) {
        var n = ns[i];
        if (!graph.hasVertex(n)) {
          throw new J.JavaNullPointerException('BFS: neighbour id ' + n + ' of ' + v + ' has no vertex (PathFinderWorker.java:23)');
        }
        if (!visited.has(n)) {
          queue.push(n);
          visited.add(n);
        }
        if (work(v, n)) return;
      }
    }
  }

  function search(graph, rootId, targets, stop, preset) {
    preset = preset || 0;
    var targetSet = new Set(targets);
    var parent = new Map();
    parent.set(rootId, rootId);
    var found = [];
    bfs(graph, rootId, function (v, n) {
      if (!parent.has(n)) {
        parent.set(n, v);
        if (targetSet.has(n)) found.push(walkParents(parent, n));
      }
      return stop(found.length + preset);
    });
    return found;
  }

  /** BFS.bfsStopper: the first target reached, as the path root..target (null if none). */
  function bfsStopper(graph, rootId, targets) {
    var found = search(graph, rootId, targets, function (k) { return k > 0; });
    return found.length ? found[0] : null;
  }

  /** BFS.bfsStopper2: paths root..t in discovery order, stopping when preset + found == stopSize. */
  function bfsStopper2(graph, rootId, targets, stopSize, preset) {
    return search(graph, rootId, targets, function (k) { return k === stopSize; }, preset);
  }

  /** computeShortestPaths: [source] once per occurrence of source in targets, then BFS paths. */
  function computeShortestPaths(graph, source, targets) {
    var pre = [];
    for (var i = 0; i < targets.length; i++) if (targets[i] === source) pre.push([source]);
    return pre.concat(bfsStopper2(graph, source, targets, targets.length, pre.length));
  }

  var APSP_LINES = { central: [3439, 3440], distributed: [376, 377] };

  /** computeAllPairsShortestPaths: pss[i][j] = path sources[i] -> targets[j]. */
  function computeAllPairsShortestPaths(graph, sources, targets, compat, variant) {
    compat = compat || 'fixed';
    var lines = APSP_LINES[variant || 'central'];
    var index = new Map();
    for (var j = 0; j < targets.length; j++) index.set(targets[j], j);
    var nCols = compat === 'original' ? sources.length : targets.length;
    var pss = [];
    for (var i = 0; i < sources.length; i++) {
      var row = new Array(nCols);
      for (var c = 0; c < nCols; c++) row[c] = null;
      pss.push(row);
    }
    for (i = 0; i < sources.length; i++) {
      var s = sources[i];
      var ps = computeShortestPaths(graph, s, targets);
      if (compat === 'original') {
        if (ps.length < targets.length) {
          throw new J.JavaArrayIndexOutOfBoundsException('computeAllPairsShortestPaths: ' + ps.length + ' of ' +
            targets.length + ' targets reachable from ' + s + ' (FormationControlSystem.java:' + lines[0] + ')');
        }
        for (j = 0; j < targets.length; j++) {
          var col = index.get(ps[j][ps[j].length - 1]);
          if (col >= nCols) {
            throw new J.JavaArrayIndexOutOfBoundsException('computeAllPairsShortestPaths: |T| > |S| (FormationControlSystem.java:' +
              lines[1] + ')');
          }
          pss[i][col] = ps[j];
        }
      } else {
        for (var k = 0; k < ps.length; k++) pss[i][index.get(ps[k][ps[k].length - 1])] = ps[k];
      }
    }
    return pss;
  }

  OF.bfs = {
    walkParents: walkParents,
    bfs: bfs,
    bfsStopper: bfsStopper,
    bfsStopper2: bfsStopper2,
    computeShortestPaths: computeShortestPaths,
    computeAllPairsShortestPaths: computeAllPairsShortestPaths
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
