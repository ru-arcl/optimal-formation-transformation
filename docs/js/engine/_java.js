/* Java library emulation: port of optimal_formation/_java.py.
 *
 * - JavaHashMap / JavaHashSet: JDK 17 java.util.HashMap iteration order (putVal, resize with the
 *   order-preserving lo/hi split, treeifyBin / TreeNode.putTreeVal / treeify / untreeify / split /
 *   removeTreeNode, red-black balancing, moveRootToFront). Key kinds: "int" (java.lang.Integer,
 *   hash = value) and "identity" (no equals/hashCode override; hash 1 under -XX:hashCode=2,
 *   tieBreakOrder always "left").
 * - JavaRandom: java.util.Random (48-bit LCG, exact; the 48-bit state is kept as two 24-bit halves)
 *   = Math.random() after the golden recorder re-seeds its hidden generator.
 * - OriginalCodeError and subclasses (Java exceptions of compat="original"), ValueError (invalid
 *   input in compat="fixed"), IndexError (internal, mirrors Python's).
 */
(function (root) {
  'use strict';
  var OF = root.OF = root.OF || {};

  // ------------------------------------------------------------------ exceptions
  function defineError(name, parent, javaName) {
    function E(message) {
      var e = new Error(message);
      Object.setPrototypeOf(e, E.prototype);
      if (Error.captureStackTrace) Error.captureStackTrace(e, E);
      return e;
    }
    E.prototype = Object.create(parent.prototype, {
      constructor: { value: E, writable: true, configurable: true },
      name: { value: name, writable: true, configurable: true }
    });
    if (javaName !== undefined) E.prototype.javaName = javaName;
    Object.setPrototypeOf(E, parent);
    return E;
  }

  var OriginalCodeError = defineError('OriginalCodeError', Error, 'java.lang.RuntimeException');
  var JavaNullPointerException = defineError('JavaNullPointerException', OriginalCodeError,
    'java.lang.NullPointerException');
  var JavaArrayIndexOutOfBoundsException = defineError('JavaArrayIndexOutOfBoundsException', OriginalCodeError,
    'java.lang.ArrayIndexOutOfBoundsException');
  var JavaIllegalArgumentException = defineError('JavaIllegalArgumentException', OriginalCodeError,
    'java.lang.IllegalArgumentException');
  var JavaIndexOutOfBoundsException = defineError('JavaIndexOutOfBoundsException', OriginalCodeError,
    'java.lang.IndexOutOfBoundsException');
  var OriginalCodeHang = defineError('OriginalCodeHang', OriginalCodeError, '<infinite loop>');
  /** Python's ValueError: invalid input (compat="fixed"). */
  var ValueError = defineError('ValueError', Error);
  /** Python's IndexError (only used internally by the distributed scheduler). */
  var IndexError = defineError('IndexError', Error);

  // ------------------------------------------------------------------ HashMap
  var DEFAULT_INITIAL_CAPACITY = 16;
  var MAXIMUM_CAPACITY = 1 << 30;
  var DEFAULT_LOAD_FACTOR = 0.75;
  var TREEIFY_THRESHOLD = 8;
  var UNTREEIFY_THRESHOLD = 6;
  var MIN_TREEIFY_CAPACITY = 64;
  var INT_MAX = 0x7FFFFFFF;

  function tableSizeFor(cap) {
    var c = cap - 1;
    if (c <= 0) return 1;
    var n = Math.pow(2, 32 - Math.clz32(c)) - 1;
    return n >= MAXIMUM_CAPACITY ? MAXIMUM_CAPACITY : n + 1;
  }

  function Node(h, key, value, next) {
    this.hash = h;
    this.key = key;
    this.value = value;
    this.next = next;
    this.tree = false;
    this.parent = null;
    this.left = null;
    this.right = null;
    this.prev = null;
    this.red = false;
  }

  /** java.util.HashMap with "int" or "identity" keys (keys are JS numbers). */
  function JavaHashMap(keyKind, initialCapacity) {
    keyKind = keyKind || 'int';
    if (keyKind !== 'int' && keyKind !== 'identity') throw new Error("key_kind must be 'int' or 'identity'");
    this.kind = keyKind;
    this.table = null;
    this.size = 0;
    this.threshold = 0;
    if (initialCapacity !== undefined && initialCapacity !== null) {
      if (initialCapacity < 0) throw new Error('Illegal initial capacity: ' + initialCapacity);
      this.threshold = tableSizeFor(Math.min(initialCapacity, MAXIMUM_CAPACITY));
    }
    this.index = new Map();
    this.cache = null;
  }

  JavaHashMap.prototype.javaHashCode = function (key) {
    if (this.kind === 'int') {
      if (typeof key !== 'number' || (key | 0) !== key) throw new TypeError('Integer key out of range: ' + key);
      return key;
    }
    return 1;
  };

  JavaHashMap.prototype.spread = function (key) {
    var h = this.javaHashCode(key);
    return (h ^ (h >>> 16)) | 0;
  };

  JavaHashMap.prototype.compareSameHash = function (k, pk) {
    if (this.kind !== 'identity') {
      var d = (k > pk ? 1 : 0) - (k < pk ? 1 : 0);
      if (d !== 0) return d;
    }
    return -1; // tieBreakOrder: identityHashCode(a) == identityHashCode(b) == 1
  };

  JavaHashMap.prototype.has = function (key) { return this.index.has(key); };

  JavaHashMap.prototype.get = function (key, dflt) {
    var node = this.index.get(key);
    return node === undefined ? (dflt === undefined ? null : dflt) : node.value;
  };

  Object.defineProperty(JavaHashMap.prototype, 'capacity', {
    get: function () { return this.table === null ? 0 : this.table.length; }
  });

  JavaHashMap.prototype.put = function (key, value) {
    var node = this.index.get(key);
    if (node !== undefined) {
      var old = node.value;
      node.value = value;
      return old;
    }
    var h = this.spread(key);
    var tab = this.table;
    if (tab === null || tab.length === 0) tab = this.resize();
    var n = tab.length;
    var i = (n - 1) & h;
    var p = tab[i];
    var nw;
    if (p === null) {
      nw = new Node(h, key, value, null);
      tab[i] = nw;
    } else if (p.tree) {
      nw = this.putTreeVal(tab, p, h, key, value);
    } else {
      var binCount = 0;
      while (p.next !== null) {
        p = p.next;
        binCount++;
      }
      nw = new Node(h, key, value, null);
      p.next = nw;
      if (binCount >= TREEIFY_THRESHOLD - 1) this.treeifyBin(tab, h);
    }
    this.index.set(key, nw);
    this.cache = null;
    this.size++;
    if (this.size > this.threshold) this.resize();
    return null;
  };

  JavaHashMap.prototype.remove = function (key) {
    var node = this.index.get(key);
    if (node === undefined) return null;
    this.index.delete(key);
    var tab = this.table;
    var index = (tab.length - 1) & node.hash;
    var p = tab[index];
    if (node.tree) {
      this.removeTreeNode(node, tab, true);
    } else if (node === p) {
      tab[index] = node.next;
    } else {
      while (p.next !== node) p = p.next;
      p.next = node.next;
    }
    this.size--;
    this.cache = null;
    return node.value;
  };

  JavaHashMap.prototype.clear = function () {
    var tab = this.table;
    if (tab !== null && this.size > 0) {
      this.size = 0;
      for (var i = 0; i < tab.length; i++) tab[i] = null;
    }
    this.index.clear();
    this.cache = null;
  };

  JavaHashMap.prototype.nodes = function () {
    var cache = this.cache;
    if (cache === null) {
      cache = [];
      var tab = this.table;
      if (tab !== null && this.size > 0) {
        for (var i = 0; i < tab.length; i++) {
          var e = tab[i];
          while (e !== null) {
            cache.push(e);
            e = e.next;
          }
        }
      }
      this.cache = cache;
    }
    return cache;
  };

  JavaHashMap.prototype.keys = function () { return this.nodes().map(function (e) { return e.key; }); };
  JavaHashMap.prototype.values = function () { return this.nodes().map(function (e) { return e.value; }); };
  JavaHashMap.prototype.items = function () { return this.nodes().map(function (e) { return [e.key, e.value]; }); };

  JavaHashMap.prototype.resize = function () {
    var oldTab = this.table;
    var oldCap = oldTab === null ? 0 : oldTab.length;
    var oldThr = this.threshold;
    var newThr = 0;
    var newCap;
    if (oldCap > 0) {
      if (oldCap >= MAXIMUM_CAPACITY) {
        this.threshold = INT_MAX;
        return oldTab;
      }
      newCap = oldCap * 2;
      if (newCap < MAXIMUM_CAPACITY && oldCap >= DEFAULT_INITIAL_CAPACITY) newThr = (oldThr << 1) | 0;
    } else if (oldThr > 0) {
      newCap = oldThr;
    } else {
      newCap = DEFAULT_INITIAL_CAPACITY;
      newThr = Math.trunc(DEFAULT_LOAD_FACTOR * DEFAULT_INITIAL_CAPACITY);
    }
    if (newThr === 0) {
      var ft = Math.fround(Math.fround(newCap) * DEFAULT_LOAD_FACTOR);
      newThr = (newCap < MAXIMUM_CAPACITY && ft < MAXIMUM_CAPACITY) ? Math.trunc(ft) : INT_MAX;
    }
    this.threshold = newThr;
    var newTab = new Array(newCap);
    for (var z = 0; z < newCap; z++) newTab[z] = null;
    this.table = newTab;
    if (oldTab !== null) {
      for (var j = 0; j < oldCap; j++) {
        var e = oldTab[j];
        if (e === null) continue;
        oldTab[j] = null;
        if (e.next === null) {
          newTab[e.hash & (newCap - 1)] = e;
        } else if (e.tree) {
          this.split(e, newTab, j, oldCap);
        } else {
          var loHead = null, loTail = null, hiHead = null, hiTail = null;
          while (e !== null) {
            var nxt = e.next;
            if ((e.hash & oldCap) === 0) {
              if (loTail === null) loHead = e; else loTail.next = e;
              loTail = e;
            } else {
              if (hiTail === null) hiHead = e; else hiTail.next = e;
              hiTail = e;
            }
            e = nxt;
          }
          if (loTail !== null) {
            loTail.next = null;
            newTab[j] = loHead;
          }
          if (hiTail !== null) {
            hiTail.next = null;
            newTab[j + oldCap] = hiHead;
          }
        }
      }
    }
    return newTab;
  };

  JavaHashMap.prototype.treeifyBin = function (tab, h) {
    var n = tab.length;
    if (n < MIN_TREEIFY_CAPACITY) {
      this.resize();
      return;
    }
    var index = (n - 1) & h;
    var e = tab[index];
    if (e === null) return;
    var hd = e;
    var tl = null;
    while (e !== null) {
      e.tree = true;
      e.prev = tl;
      e.parent = e.left = e.right = null;
      e.red = false;
      tl = e;
      e = e.next;
    }
    this.treeify(hd, tab);
  };

  function rootOf(x) {
    while (x.parent !== null) x = x.parent;
    return x;
  }

  function moveRootToFront(tab, root) {
    if (root === null || !tab || tab.length === 0) return;
    var index = (tab.length - 1) & root.hash;
    var first = tab[index];
    if (root !== first) {
      tab[index] = root;
      var rp = root.prev;
      var rn = root.next;
      if (rn !== null) rn.prev = rp;
      if (rp !== null) rp.next = rn;
      if (first !== null) first.prev = root;
      root.next = first;
      root.prev = null;
    }
  }

  JavaHashMap.prototype.treeify = function (head, tab) {
    var root = null;
    var x = head;
    while (x !== null) {
      var nxt = x.next;
      x.left = x.right = null;
      if (root === null) {
        x.parent = null;
        x.red = false;
        root = x;
      } else {
        var k = x.key, h = x.hash;
        var p = root;
        for (;;) {
          var ph = p.hash;
          var d;
          if (ph > h) d = -1;
          else if (ph < h) d = 1;
          else d = this.compareSameHash(k, p.key);
          var xp = p;
          p = d <= 0 ? p.left : p.right;
          if (p === null) {
            x.parent = xp;
            if (d <= 0) xp.left = x; else xp.right = x;
            root = balanceInsertion(root, x);
            break;
          }
        }
      }
      x = nxt;
    }
    moveRootToFront(tab, root);
  };

  function untreeify(first) {
    var q = first;
    while (q !== null) {
      q.tree = false;
      q.parent = q.left = q.right = q.prev = null;
      q.red = false;
      q = q.next;
    }
    return first;
  }

  JavaHashMap.prototype.putTreeVal = function (tab, first, h, k, v) {
    var root = rootOf(first);
    var p = root;
    for (;;) {
      var ph = p.hash;
      var d;
      if (ph > h) d = -1;
      else if (ph < h) d = 1;
      else d = this.compareSameHash(k, p.key);
      var xp = p;
      p = d <= 0 ? p.left : p.right;
      if (p === null) {
        var xpn = xp.next;
        var x = new Node(h, k, v, xpn);
        x.tree = true;
        if (d <= 0) xp.left = x; else xp.right = x;
        xp.next = x;
        x.parent = x.prev = xp;
        if (xpn !== null) xpn.prev = x;
        moveRootToFront(tab, balanceInsertion(root, x));
        return x;
      }
    }
  };

  JavaHashMap.prototype.removeTreeNode = function (node, tab, movable) {
    var n = tab.length;
    if (n === 0) return;
    var index = (n - 1) & node.hash;
    var first = tab[index];
    var root = first;
    var succ = node.next, pred = node.prev;
    if (pred === null) {
      tab[index] = first = succ;
    } else {
      pred.next = succ;
    }
    if (succ !== null) succ.prev = pred;
    if (first === null) return;
    if (root.parent !== null) root = rootOf(root);
    if (root === null || (movable && (root.right === null || root.left === null || root.left.left === null))) {
      tab[index] = untreeify(first);
      return;
    }
    var p = node, pl = node.left, pr = node.right;
    var replacement, pp;
    if (pl !== null && pr !== null) {
      var s = pr;
      while (s.left !== null) s = s.left;
      var c = s.red;
      s.red = p.red;
      p.red = c;
      var sr = s.right;
      pp = p.parent;
      if (s === pr) {
        p.parent = s;
        s.right = p;
      } else {
        var sp = s.parent;
        p.parent = sp;
        if (sp !== null) {
          if (s === sp.left) sp.left = p; else sp.right = p;
        }
        s.right = pr;
        if (pr !== null) pr.parent = s;
      }
      p.left = null;
      p.right = sr;
      if (sr !== null) sr.parent = p;
      s.left = pl;
      if (pl !== null) pl.parent = s;
      s.parent = pp;
      if (pp === null) root = s;
      else if (p === pp.left) pp.left = s;
      else pp.right = s;
      replacement = sr !== null ? sr : p;
    } else if (pl !== null) {
      replacement = pl;
    } else if (pr !== null) {
      replacement = pr;
    } else {
      replacement = p;
    }
    if (replacement !== p) {
      pp = replacement.parent = p.parent;
      if (pp === null) {
        root = replacement;
        root.red = false;
      } else if (p === pp.left) {
        pp.left = replacement;
      } else {
        pp.right = replacement;
      }
      p.left = p.right = p.parent = null;
    }
    var r = p.red ? root : balanceDeletion(root, replacement);
    if (replacement === p) {
      pp = p.parent;
      p.parent = null;
      if (pp !== null) {
        if (p === pp.left) pp.left = null;
        else if (p === pp.right) pp.right = null;
      }
    }
    if (movable) moveRootToFront(tab, r);
  };

  JavaHashMap.prototype.split = function (b, tab, index, bit) {
    var loHead = null, loTail = null, hiHead = null, hiTail = null;
    var lc = 0, hc = 0;
    var e = b;
    while (e !== null) {
      var nxt = e.next;
      e.next = null;
      if ((e.hash & bit) === 0) {
        e.prev = loTail;
        if (loTail === null) loHead = e; else loTail.next = e;
        loTail = e;
        lc++;
      } else {
        e.prev = hiTail;
        if (hiTail === null) hiHead = e; else hiTail.next = e;
        hiTail = e;
        hc++;
      }
      e = nxt;
    }
    if (loHead !== null) {
      if (lc <= UNTREEIFY_THRESHOLD) {
        tab[index] = untreeify(loHead);
      } else {
        tab[index] = loHead;
        if (hiHead !== null) this.treeify(loHead, tab);
      }
    }
    if (hiHead !== null) {
      if (hc <= UNTREEIFY_THRESHOLD) {
        tab[index + bit] = untreeify(hiHead);
      } else {
        tab[index + bit] = hiHead;
        if (loHead !== null) this.treeify(hiHead, tab);
      }
    }
  };

  // -- red-black tree helpers (HashMap.java, "adapted from CLR") --
  function rotateLeft(root, p) {
    if (p !== null) {
      var r = p.right;
      if (r !== null) {
        var rl = p.right = r.left;
        if (rl !== null) rl.parent = p;
        var pp = r.parent = p.parent;
        if (pp === null) {
          root = r;
          r.red = false;
        } else if (pp.left === p) {
          pp.left = r;
        } else {
          pp.right = r;
        }
        r.left = p;
        p.parent = r;
      }
    }
    return root;
  }

  function rotateRight(root, p) {
    if (p !== null) {
      var l = p.left;
      if (l !== null) {
        var lr = p.left = l.right;
        if (lr !== null) lr.parent = p;
        var pp = l.parent = p.parent;
        if (pp === null) {
          root = l;
          l.red = false;
        } else if (pp.right === p) {
          pp.right = l;
        } else {
          pp.left = l;
        }
        l.right = p;
        p.parent = l;
      }
    }
    return root;
  }

  function balanceInsertion(root, x) {
    x.red = true;
    for (;;) {
      var xp = x.parent;
      if (xp === null) {
        x.red = false;
        return x;
      }
      var xpp = xp.parent;
      if (!xp.red || xpp === null) return root;
      var xppl = xpp.left;
      if (xp === xppl) {
        var xppr = xpp.right;
        if (xppr !== null && xppr.red) {
          xppr.red = false;
          xp.red = false;
          xpp.red = true;
          x = xpp;
        } else {
          if (x === xp.right) {
            x = xp;
            root = rotateLeft(root, x);
            xp = x.parent;
            xpp = xp === null ? null : xp.parent;
          }
          if (xp !== null) {
            xp.red = false;
            if (xpp !== null) {
              xpp.red = true;
              root = rotateRight(root, xpp);
            }
          }
        }
      } else {
        if (xppl !== null && xppl.red) {
          xppl.red = false;
          xp.red = false;
          xpp.red = true;
          x = xpp;
        } else {
          if (x === xp.left) {
            x = xp;
            root = rotateRight(root, x);
            xp = x.parent;
            xpp = xp === null ? null : xp.parent;
          }
          if (xp !== null) {
            xp.red = false;
            if (xpp !== null) {
              xpp.red = true;
              root = rotateLeft(root, xpp);
            }
          }
        }
      }
    }
  }

  function balanceDeletion(root, x) {
    for (;;) {
      if (x === null || x === root) return root;
      var xp = x.parent;
      if (xp === null) {
        x.red = false;
        return x;
      }
      if (x.red) {
        x.red = false;
        return root;
      }
      var xpl = xp.left;
      var sl, sr;
      if (xpl === x) {
        var xpr = xp.right;
        if (xpr !== null && xpr.red) {
          xpr.red = false;
          xp.red = true;
          root = rotateLeft(root, xp);
          xp = x.parent;
          xpr = xp === null ? null : xp.right;
        }
        if (xpr === null) {
          x = xp;
        } else {
          sl = xpr.left;
          sr = xpr.right;
          if ((sr === null || !sr.red) && (sl === null || !sl.red)) {
            xpr.red = true;
            x = xp;
          } else {
            if (sr === null || !sr.red) {
              if (sl !== null) sl.red = false;
              xpr.red = true;
              root = rotateRight(root, xpr);
              xp = x.parent;
              xpr = xp === null ? null : xp.right;
            }
            if (xpr !== null) {
              xpr.red = xp === null ? false : xp.red;
              sr = xpr.right;
              if (sr !== null) sr.red = false;
            }
            if (xp !== null) {
              xp.red = false;
              root = rotateLeft(root, xp);
            }
            x = root;
          }
        }
      } else {
        if (xpl !== null && xpl.red) {
          xpl.red = false;
          xp.red = true;
          root = rotateRight(root, xp);
          xp = x.parent;
          xpl = xp === null ? null : xp.left;
        }
        if (xpl === null) {
          x = xp;
        } else {
          sl = xpl.left;
          sr = xpl.right;
          if ((sl === null || !sl.red) && (sr === null || !sr.red)) {
            xpl.red = true;
            x = xp;
          } else {
            if (sl === null || !sl.red) {
              if (sr !== null) sr.red = false;
              xpl.red = true;
              root = rotateLeft(root, xpl);
              xp = x.parent;
              xpl = xp === null ? null : xp.left;
            }
            if (xpl !== null) {
              xpl.red = xp === null ? false : xp.red;
              sl = xpl.left;
              if (sl !== null) sl.red = false;
            }
            if (xp !== null) {
              xp.red = false;
              root = rotateRight(root, xp);
            }
            x = root;
          }
        }
      }
    }
  }

  // ------------------------------------------------------------------ HashSet
  var PRESENT = {};

  /** java.util.HashSet: new JavaHashSet() / (null, kind, initialCapacity) / (items, kind). */
  function JavaHashSet(items, keyKind, initialCapacity) {
    var seq = null;
    if (items !== undefined && items !== null) {
      seq = Array.from(items);
      if (initialCapacity !== undefined && initialCapacity !== null) throw new Error('give either items or initial_capacity');
      initialCapacity = Math.max(Math.trunc(Math.fround(Math.fround(seq.length) / Math.fround(0.75))) + 1, 16);
    }
    this.map = new JavaHashMap(keyKind || 'int', initialCapacity);
    if (seq !== null) for (var i = 0; i < seq.length; i++) this.add(seq[i]);
  }
  JavaHashSet.prototype.add = function (x) { return this.map.put(x, PRESENT) === null; };
  JavaHashSet.prototype.remove = function (x) { return this.map.remove(x) === PRESENT; };
  JavaHashSet.prototype.clear = function () { this.map.clear(); };
  JavaHashSet.prototype.has = function (x) { return this.map.has(x); };
  JavaHashSet.prototype.toList = function () { return this.map.keys(); };
  Object.defineProperty(JavaHashSet.prototype, 'size', { get: function () { return this.map.size; } });
  Object.defineProperty(JavaHashSet.prototype, 'capacity', { get: function () { return this.map.capacity; } });

  // ------------------------------------------------------------------ Random
  var TWO24 = 16777216;
  var MASK24 = 0xFFFFFF;
  var MUL_HI = 0x5DE;       // 0x5DEECE66D = 0x5DE * 2^24 + 0xECE66D
  var MUL_LO = 0xECE66D;
  var ADDEND = 0xB;

  /** java.util.Random(seed) (seed: a safe integer Number or a BigInt). */
  function JavaRandom(seed) {
    this.hi = 0;
    this.lo = 0;
    this.setSeed(seed);
  }
  JavaRandom.prototype.setSeed = function (seed) {
    var s = BigInt.asUintN(48, BigInt(seed) ^ BigInt('0x5DEECE66D'));
    this.hi = Number(s >> BigInt(24));
    this.lo = Number(s & BigInt(MASK24));
  };
  /** protected int next(int bits) */
  JavaRandom.prototype.next = function (bits) {
    var p = this.lo * MUL_LO + ADDEND;            // < 2^48 + 11: exact
    var lo = p % TWO24;
    var carry = Math.floor(p / TWO24);
    var mid = this.hi * MUL_LO + this.lo * MUL_HI + carry; // < 2^50: exact
    this.hi = mid % TWO24;
    this.lo = lo;
    var v = Math.floor((this.hi * TWO24 + this.lo) / Math.pow(2, 48 - bits));
    return v | 0;
  };
  JavaRandom.prototype.nextInt = function (bound) {
    if (bound === undefined || bound === null) return this.next(32);
    if (bound <= 0) throw new JavaIllegalArgumentException('bound must be positive');
    var r = this.next(31);
    var m = bound - 1;
    if ((bound & m) === 0) return Math.floor(bound * r / 2147483648) | 0;
    var u = r;
    for (;;) {
      r = u % bound;
      if (((u - r + m) | 0) >= 0) return r;
      u = this.next(31);
    }
  };
  /** nextLong() as a BigInt. */
  JavaRandom.prototype.nextLong = function () {
    var a = BigInt(this.next(32));
    var b = BigInt(this.next(32));
    return BigInt.asIntN(64, (a << BigInt(32)) + b);
  };
  JavaRandom.prototype.nextBoolean = function () { return this.next(1) !== 0; };
  JavaRandom.prototype.nextFloat = function () { return this.next(24) / TWO24; };
  JavaRandom.prototype.nextDouble = function () {
    return (this.next(26) * 134217728 + this.next(27)) * Math.pow(2, -53);
  };
  /** Math.random() of the re-seeded hidden generator. */
  JavaRandom.prototype.random = JavaRandom.prototype.nextDouble;

  function mathRandomGenerator(seed) { return new JavaRandom(seed); }

  OF.java = {
    JavaHashMap: JavaHashMap,
    JavaHashSet: JavaHashSet,
    JavaRandom: JavaRandom,
    mathRandomGenerator: mathRandomGenerator,
    OriginalCodeError: OriginalCodeError,
    JavaNullPointerException: JavaNullPointerException,
    JavaArrayIndexOutOfBoundsException: JavaArrayIndexOutOfBoundsException,
    JavaIllegalArgumentException: JavaIllegalArgumentException,
    JavaIndexOutOfBoundsException: JavaIndexOutOfBoundsException,
    OriginalCodeHang: OriginalCodeHang,
    ValueError: ValueError,
    IndexError: IndexError
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = OF;
})(typeof window !== 'undefined' ? window : globalThis);
