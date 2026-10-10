"""Validation of optimal_formation._java against the real JDK 17.

* ``JavaHashSet`` / ``JavaHashMap`` iteration orders: random operation sequences (add / put
  with value replacement / remove / clear / copy constructor, sizes 0..400, Integer, Long,
  identity and custom-hash keys, many treeified bins) are generated deterministically from a
  ``JavaRandom`` seed. The expected per-snapshot order digests were recorded by running the
  same sequences through ``original/java/probe/OrderProbe.java`` on JDK 17 with the reference
  flags ``-XX:+UnlockExperimentalVMOptions -XX:hashCode=2`` (fixtures in
  ``tests/fixtures/java_orders/``).
* ``JavaRandom`` / ``math_random_generator`` against ``java.util.Random`` and ``Math.random()``
  after the golden recorder's reflective re-seeding.

The fixture tests always run. Tests marked ``java`` also run fresh sequences live when a JDK is
found (``$OPTIMAL_FORMATION_JAVA_HOME`` or ``$JAVA_HOME``, else ``java``/``javac`` on PATH).

Re-record the fixtures (needs a JDK 17)::

    python tests/test_java_emulation.py record            # hash_orders*.json, random.json
    python tests/test_java_emulation.py record-long-tree  # hash_orders_long_tree.json
"""
from __future__ import annotations

import json
import os
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

import pytest

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from optimal_formation._java import (  # noqa: E402
    JavaHashMap,
    JavaHashSet,
    JavaIllegalArgumentException,
    JavaRandom,
    java_int,
    java_long,
    math_random_generator,
)

FIXTURES = ROOT / "tests" / "fixtures" / "java_orders"
PROBE_DIR = ROOT / "original" / "java" / "probe"
JVM_FLAGS = [
    "-XX:+UnlockExperimentalVMOptions",
    "-XX:hashCode=2",
    "--add-opens", "java.base/java.util=ALL-UNNAMED",
    "--add-opens", "java.base/java.lang=ALL-UNNAMED",
]
GENERATOR_VERSION = 1  # bump when gen_sequence changes (fixtures must then be re-recorded)

# ---------------------------------------------------------------------------
# Deterministic sequence generator (shared by fixtures, live runs and Python checks)
# ---------------------------------------------------------------------------

_STRIDES = [16, 32, 64, 128, 256, 512, 1024, 4096, 65536, 1 << 20]


def gen_sequence(seed: int) -> Dict[str, Any]:
    """Operation sequence for :class:`OrderProbe` (format in OrderProbe.java)."""
    r = JavaRandom(seed * 7919 + 17)
    u = r.next_int(100)
    if u < 40:
        kind, is_map = "int", False
    elif u < 60:
        kind, is_map = "ident", False
    elif u < 75:
        kind, is_map = "hash", False
    elif u < 80:
        kind, is_map = "long", False
    else:
        kind, is_map = "int", True
    size = r.next_int(401)
    cap = -1 if r.next_int(4) else r.next_int(101)

    mode = r.next_int(5)
    stride = _STRIDES[r.next_int(len(_STRIDES))]
    base = r.next_int(64)
    c16 = r.next_int(1 << 16)
    hash_range = [1, 1, 2, 3, 8, 64, 1000, 1 << 20][r.next_int(8)]

    def new_label(i: int) -> int:
        if kind in ("ident", "hash"):
            return i
        if kind == "long":
            if mode == 0:
                return r.next_long()
            return r.next_int(1 << 20) * (1 << 32) + r.next_int(4) * stride  # equal Long hashes
        if mode == 0:
            return r.next_int(3 * size + 10)
        if mode == 1:
            return java_int(base + stride * r.next_int(2 * size + 5))
        if mode == 2:
            return r.next_int()
        if mode == 3:
            return 1 + r.next_int(2000)
        hi = r.next_int(1 << 15)  # spread(k) has the same low 16 bits for every key
        return java_int((hi << 16) | ((c16 ^ hi) & 0xFFFF))

    hashes: Dict[int, int] = {}

    def key_op(op: str, lab: int) -> List[Any]:
        if kind == "hash":
            if lab not in hashes:
                hashes[lab] = r.next_int(hash_range) if hash_range > 1 else 7
            return [op, lab, hashes[lab]]
        if is_map and op == "a":
            return [op, lab, r.next_int(1000)]
        return [op, lab]

    ops: List[List[Any]] = []
    present: List[int] = []
    present_set = set()
    counter = 0
    snap_every = max(1, size // 12)

    def add_one() -> None:
        nonlocal counter
        if kind in ("ident", "hash"):
            if present and r.next_int(10) == 0:
                lab = present[r.next_int(len(present))]  # re-add an existing object
            else:
                counter += 1
                lab = counter
        else:
            if present and r.next_int(10) == 0:
                lab = present[r.next_int(len(present))]  # existing key (map: value replaced)
            else:
                lab = new_label(counter)
        ops.append(key_op("a", lab))
        if lab not in present_set:
            present_set.add(lab)
            present.append(lab)

    def remove_one() -> None:
        if present and r.next_int(8):
            i = r.next_int(len(present))
            lab = present[i]
            present[i] = present[-1]
            present.pop()
            present_set.discard(lab)
        else:
            lab = new_label(counter) if kind not in ("ident", "hash") else -1 - r.next_int(5)
            if lab in present_set:
                present_set.discard(lab)
                present.remove(lab)
        if kind in ("ident", "hash") and lab < 0:
            return  # removing a never-added object is a no-op; skip (needs an object)
        ops.append(key_op("r", lab))

    def maybe_snapshot() -> None:
        if len(ops) % snap_every == 0:
            ops.append(["p"])

    # grow to `size` (some removals), shrink to a random target (mostly removals), grow again
    phases = [(size, 15), (r.next_int(size + 1) if size else 0, 80), (size, 20)]
    for target, p_remove in phases:
        steps = 0
        growing = len(present) < target
        while steps < 5 * size + 5 and (len(present) < target if growing else len(present) > target):
            steps += 1
            if r.next_int(100) < (p_remove if growing else 100 - p_remove):
                remove_one()
            else:
                add_one()
            maybe_snapshot()
            if r.next_int(500) == 0:
                ops.append(["c"])
                present.clear()
                present_set.clear()
                ops.append(["p"])
            if not is_map and r.next_int(300) == 0:
                ops.append(["k"])
                ops.append(["p"])
        ops.append(["p"])
    return {"id": seed, "kind": kind, "map": is_map, "cap": cap, "ops": ops}


def gen_long_tree_sequence(seed: int) -> Dict[str, Any]:
    """A sequence that builds tree bins of ``Long`` keys with *equal* hash codes, so that the
    tree is ordered by ``compareComparables`` (``Long.compareTo``) -- a path the main corpus
    (:func:`gen_sequence`) never reaches. Keys ``(a << 32) | (a ^ c)`` all have
    ``Long.hashCode == c``; one to three such groups share a table of capacity 64-256 (tree bins
    need >= 64), with removals (tree shrinking, untreeify), replaced map values, random filler
    keys (resizes split the trees) and copies. Ids start at :data:`LONG_TREE_ID0`."""
    r = JavaRandom(seed * 104729 + 3)
    is_map = r.next_int(4) == 0
    cap = 64 << r.next_int(3)
    groups = [r.next_int(1 << 16) for _ in range(1 + r.next_int(3))]
    ops: List[List[Any]] = []
    present: List[int] = []
    present_set = set()

    def add(k: int) -> None:
        ops.append(["a", k, r.next_int(1000)] if is_map else ["a", k])
        if k not in present_set:
            present_set.add(k)
            present.append(k)

    for step in range(20 + r.next_int(140)):
        u = r.next_int(100)
        if u < 62 or not present:
            c = groups[r.next_int(len(groups))]
            while True:
                a = r.next_int(1 << 20)
                k = (a << 32) | (a ^ c)
                if k not in present_set:
                    break
            add(k)
        elif u < 86:
            i = r.next_int(len(present))
            k = present[i]
            present[i] = present[-1]
            present.pop()
            present_set.discard(k)
            ops.append(["r", k])
        elif u < 90:
            add(present[r.next_int(len(present))])  # existing key (map: value replaced)
        elif u < 97:
            k = r.next_long()
            if k not in present_set:
                add(k)
        elif not is_map:
            ops.append(["k"])
        if step % 8 == 7:
            ops.append(["p"])
    ops.append(["p"])
    return {"id": LONG_TREE_ID0 + seed, "kind": "long", "map": is_map, "cap": cap, "ops": ops}


LONG_TREE_ID0 = 1000000
N_LONG_TREE = 300

# ---------------------------------------------------------------------------
# Python execution of a sequence
# ---------------------------------------------------------------------------

_DIGEST0 = 1125899906842597
_M64 = (1 << 64) - 1


class _Obj:
    """An object that overrides neither ``equals`` nor (kind ``ident``) ``hashCode``."""

    __slots__ = ("label", "h")

    def __init__(self, label: int, h: int) -> None:
        self.label = label
        self.h = h


def run_python(spec: Dict[str, Any], full: bool = False) -> Dict[str, Any]:
    kind, is_map, cap = spec["kind"], spec["map"], spec["cap"]
    init = None if cap < 0 else cap
    key_kind = {"int": "int", "long": "long", "ident": "identity", "hash": "identity"}[kind]
    opts: Dict[str, Any] = {}
    if kind == "hash":
        opts["hash_code"] = lambda o: o.h
    objects: Dict[int, _Obj] = {}

    def key(op: List[Any]) -> Any:
        if kind in ("int", "long"):
            return op[1]
        o = objects.get(op[1])
        if o is None:
            o = objects[op[1]] = _Obj(op[1], op[2] if kind == "hash" else 0)
        return o

    def label(k: Any) -> int:
        return k if isinstance(k, int) else k.label

    coll: Any = JavaHashMap(key_kind, init, **opts) if is_map else JavaHashSet(None, key_kind, init, **opts)
    digest = _DIGEST0
    snaps = []
    for op in spec["ops"]:
        c = op[0]
        if c == "a":
            if is_map:
                coll.put(key(op), op[2])
            else:
                coll.add(key(op))
        elif c == "r":
            coll.remove(key(op))
        elif c == "c":
            coll.clear()
        elif c == "k":
            coll = JavaHashSet(coll.to_list(), key_kind, **opts)
        elif c == "p":
            snap = []
            if is_map:
                for k, v in coll.items():
                    digest = (31 * digest + label(k)) & _M64
                    digest = (31 * digest + v) & _M64
                    snap.append([label(k), v])
            else:
                for k in coll.to_list():
                    digest = (31 * digest + label(k)) & _M64
                    snap.append(label(k))
            digest = (31 * digest - 7) & _M64
            if full:
                snaps.append(snap)
    final = [label(k) for k in (coll.keys() if is_map else coll.to_list())]
    out = {"id": spec["id"], "digest": java_long(digest), "cap": coll.capacity, "final": final}
    if full:
        out["snaps"] = snaps
    return out


# ---------------------------------------------------------------------------
# JDK discovery / probe build
# ---------------------------------------------------------------------------


def _java_major(home: Path) -> int:
    try:
        out = subprocess.run([str(home / "bin" / "java"), "-version"], capture_output=True, text=True).stderr
    except OSError:
        return 0
    m = re.search(r'version "(\d+)(?:\.(\d+))?', out)
    if not m:
        return 0
    major = int(m.group(1))
    return int(m.group(2) or 0) if major == 1 else major


_JAVA_HOME_CACHE: List[Optional[Path]] = []


def find_java_home() -> Optional[Path]:
    """A JDK >= 9 (``--add-opens``; the reference configuration is JDK 17, and
    ``java.util.HashMap``/``Random`` behave identically in JDK 8-21):
    ``$OPTIMAL_FORMATION_JAVA_HOME``, ``$JAVA_HOME``, else ``javac`` on PATH."""
    if _JAVA_HOME_CACHE:
        return _JAVA_HOME_CACHE[0]
    cands = [Path(v) for v in (os.environ.get("OPTIMAL_FORMATION_JAVA_HOME"), os.environ.get("JAVA_HOME")) if v]
    javac = shutil.which("javac")
    if javac:
        cands.append(Path(javac).resolve().parent.parent)
    found = None
    for c in cands:
        if (c / "bin" / "javac").exists() and _java_major(c) >= 9:
            found = c
            break
    _JAVA_HOME_CACHE.append(found)
    return found


def build_probe(out_dir: Path, original_classes: Optional[Path] = None) -> Path:
    """Run original/java/probe/build_probe.sh into ``out_dir``."""
    jh = find_java_home()
    if jh is None:
        raise RuntimeError("no JDK found")
    env = dict(os.environ, JAVA_HOME=str(jh), PROBE_OUT=str(out_dir))
    env.pop("JAVAC", None)
    if original_classes is not None:
        env["ORIGINAL_CLASSES"] = str(original_classes)
    subprocess.run(["bash", str(PROBE_DIR / "build_probe.sh")], check=True, env=env,
                   stdout=subprocess.DEVNULL)
    return out_dir


def run_java(classpath: str, main: List[str], stdin: str) -> str:
    jh = find_java_home()
    assert jh is not None
    cmd = [str(jh / "bin" / "java")] + JVM_FLAGS + ["-cp", classpath] + main
    return subprocess.run(cmd, input=stdin, capture_output=True, text=True, check=True).stdout


def run_order_probe(classpath: str, specs: List[Dict[str, Any]], full: bool = False) -> List[Dict[str, Any]]:
    out = run_java(classpath, ["OrderProbe", "orders"] + (["full"] if full else []),
                   json.dumps(specs, separators=(",", ":")))
    return [json.loads(line) for line in out.splitlines() if line.strip()]


# ---------------------------------------------------------------------------
# Random
# ---------------------------------------------------------------------------

_BOUNDS = [1, 2, 3, 5, 7, 16, 21, 64, 100, 1000, 1 << 30, (1 << 30) + 1, 0x7FFFFFFF]


def _bits(d: float) -> int:
    return struct.unpack("<q", struct.pack("<d", d))[0]


def _fbits(f: float) -> int:
    return struct.unpack("<i", struct.pack("<f", f))[0]


def random_dump(seed: int) -> Dict[str, Any]:
    """Python counterpart of OrderProbe.randomDump."""
    r = JavaRandom(seed)
    d: Dict[str, Any] = {"seed": seed}
    d["nextDouble"] = [_bits(r.next_double()) for _ in range(6)]
    d["nextInt"] = [r.next_int() for _ in range(4)]
    d["nextIntBound"] = [r.next_int(b) for b in _BOUNDS]
    d["nextLong"] = [r.next_long() for _ in range(3)]
    d["nextBoolean"] = [r.next_boolean() for _ in range(3)]
    d["nextFloat"] = [_fbits(r.next_float()) for _ in range(3)]
    m = math_random_generator(seed)
    d["mathRandom"] = [_bits(m.random()) for _ in range(8)]
    d["mathRandomTimes21"] = [int(m.random() * 21) for _ in range(8)]
    return d


RANDOM_SEEDS = [0, 1, 2, 3, 4, 5, 7, 42, 1234, -1, -5, 2026, 123456789, -987654321,
                (1 << 47) + 3, -(1 << 62), (1 << 63) - 1, -(1 << 63)] + list(range(100, 132))

# ---------------------------------------------------------------------------
# Fixture tests
# ---------------------------------------------------------------------------


def _load(name: str) -> Any:
    with open(FIXTURES / name) as f:
        return json.load(f)


def test_hash_order_fixtures():
    data = _load("hash_orders.json")
    assert data["generator_version"] == GENERATOR_VERSION
    assert len(data["sequences"]) >= 2000
    bad = []
    for rec in data["sequences"]:
        got = run_python(gen_sequence(rec["id"]))
        if got["digest"] != rec["digest"] or got["cap"] != rec["cap"] or len(got["final"]) != rec["size"]:
            bad.append(rec["id"])
    assert not bad, "order mismatches for sequence seeds %s" % bad[:20]


def test_hash_order_full_snapshot_fixtures():
    """A subset recorded with every snapshot spelled out (readable diffs)."""
    data = _load("hash_orders_full.json")
    for rec in data["sequences"]:
        got = run_python(gen_sequence(rec["id"]), full=True)
        assert got["snaps"] == rec["snaps"], rec["id"]
        assert got["final"] == rec["final"]


def test_random_fixtures():
    data = _load("random.json")
    for rec in data:
        assert random_dump(rec["seed"]) == rec


def test_long_tree_bin_fixtures():
    """Tree bins of equal-hash ``Long`` keys (``compareComparables``), recorded on JDK 17."""
    data = _load("hash_orders_long_tree.json")
    assert len(data["sequences"]) == N_LONG_TREE
    for k, rec in enumerate(data["sequences"]):
        got = run_python(gen_long_tree_sequence(k))
        assert [got["id"], got["digest"], got["cap"], len(got["final"])] == \
            [rec["id"], rec["digest"], rec["cap"], rec["size"]], rec["id"]
    for rec in data["full"]:  # every snapshot spelled out (readable diffs)
        assert run_python(gen_long_tree_sequence(rec["id"] - LONG_TREE_ID0), full=True) == rec, rec["id"]


def test_long_tree_corpus_reaches_compare_comparables(monkeypatch):
    """Sanity check of that corpus: equal-hash ``Long`` keys are ordered by value in tree bins
    (``JavaHashMap._compare_same_hash`` with a non-zero ``compareTo``), and tree bins also lose
    nodes."""
    calls = {"compare": 0}
    orig = JavaHashMap._compare_same_hash

    def counting(self, k, pk):  # type: ignore[no-untyped-def]
        if self._kind == "long" and k != pk:
            calls["compare"] += 1
        return orig(self, k, pk)

    monkeypatch.setattr(JavaHashMap, "_compare_same_hash", counting)
    reached = 0
    for k in range(N_LONG_TREE):
        before = calls["compare"]
        run_python(gen_long_tree_sequence(k))
        reached += calls["compare"] > before
    assert reached >= N_LONG_TREE // 2, reached


def test_long_tree_bin_order_by_value():
    """10 ``Long`` keys with one hash code in one bin of a 64-slot table: a red-black tree ordered
    by ``Long.compareTo``; iteration follows the bin's linked order (recorded from JDK 17 as
    sequence ``LONG_TREE_ID0 - 1`` of ``hash_orders_long_tree.json``)."""
    keys = [(a << 32) | (a ^ 5) for a in (9, 3, 12, 1, 7, 4, 11, 2, 10, 6)]  # Long.hashCode == 5
    data = _load("hash_orders_long_tree.json")
    rec = data["example"]
    s = JavaHashSet(None, "long", 64)
    for k in keys:
        s.add(k)
    assert [k >> 32 for k in s.to_list()] == [k >> 32 for k in rec["snaps"][0]]
    for k in keys[:3]:
        s.remove(k)
    assert s.to_list() == rec["final"] and s.capacity == rec["cap"] == 64


def _long_tree_example() -> Dict[str, Any]:
    keys = [(a << 32) | (a ^ 5) for a in (9, 3, 12, 1, 7, 4, 11, 2, 10, 6)]
    ops: List[List[Any]] = [["a", k] for k in keys] + [["p"]] + [["r", k] for k in keys[:3]] + [["p"]]
    return {"id": LONG_TREE_ID0 - 1, "kind": "long", "map": False, "cap": 64, "ops": ops}


def test_generator_exercises_treeification():
    """Sanity check of the corpus: many sequences build tree bins."""
    seen_tree = 0
    for seed in range(200):
        spec = gen_sequence(seed)
        if spec["kind"] != "ident":
            continue
        s = JavaHashSet(key_kind="identity")
        for op in spec["ops"]:
            if op[0] == "a":
                s.add(op[1])
        if any(e is not None and e.tree for e in s._map._table or []):
            seen_tree += 1
    assert seen_tree > 10


# ---------------------------------------------------------------------------
# Hand-written unit tests
# ---------------------------------------------------------------------------


def test_small_int_order_matches_bucket_model():
    """For small sets, HashSet<Integer> order = (bucket, insertion) (docs/DESIGN.md sec. 3.1)."""
    xs = [44, 46, 23, 67, 3, 19, 35]
    s = JavaHashSet()
    for x in xs:
        s.add(x)
    assert s.to_list() == sorted(xs, key=lambda v: (v & 15, xs.index(v)))


def test_grid_cols72_tie():
    # id +- 72 share a bucket (docs/DESIGN.md sec. 3.1): insertion order decides
    s = JavaHashSet()
    for x in [1000 - 1, 1000 + 1, 1000 - 72, 1000 + 72]:
        s.add(x)
    assert s.to_list() == [1000 - 72, 1000 + 72, 999, 1001]


def test_resize_and_clear_keep_capacity():
    s = JavaHashSet()
    for x in range(13):
        s.add(x)
    assert s.capacity == 32
    s.clear()
    assert len(s) == 0 and s.capacity == 32
    for x in [16, 0]:
        s.add(x)
    assert s.to_list() == [0, 16]  # cap 32: different buckets; with cap 16 it would be [16, 0]
    t = JavaHashSet()
    for x in [16, 0]:
        t.add(x)
    assert t.to_list() == [16, 0]


def test_map_value_replacement_keeps_position():
    m = JavaHashMap()
    m.put(5, "a")
    m.put(21, "b")
    m.put(5, "c")
    assert m.items() == [(5, "c"), (21, "b")]
    assert m.remove(5) == "c" and m.remove(5) is None
    assert 21 in m and 5 not in m and m.get(21) == "b"


def test_identity_treeify_order():
    # 12 identity objects (hash 1): resize at 9 and 10 (cap < 64), treeify at 11, then putTreeVal
    s = JavaHashSet(key_kind="identity")
    for i in range(1, 13):
        s.add(i)
    assert s.capacity == 64
    assert s.to_list() == [4, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12]  # recorded from JDK 17


def test_copy_constructor_presize():
    s = JavaHashSet(range(13))
    assert s.capacity == 32  # max((int)(13/.75f)+1, 16) = 18 -> tableSizeFor = 32
    assert JavaHashSet([]).capacity == 0


def test_random_basics():
    r = JavaRandom(42)
    assert [r.next_int(10) for _ in range(5)] == [0, 3, 8, 4, 0]  # new Random(42).nextInt(10) x5
    with pytest.raises(JavaIllegalArgumentException):
        r.next_int(0)
    assert java_int(1 << 31) == -(1 << 31)


# ---------------------------------------------------------------------------
# Live comparison with the JDK
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def probe_classpath(tmp_path_factory):
    if find_java_home() is None:
        pytest.skip("no JDK found")
    return str(build_probe(tmp_path_factory.mktemp("probe")))


@pytest.mark.java
def test_live_hash_orders(probe_classpath):
    specs = [gen_sequence(seed) for seed in range(100000, 100400)]
    java = run_order_probe(probe_classpath, specs)
    bad = [s["id"] for s, j in zip(specs, java) if run_python(s) != j]
    assert not bad, bad[:20]


@pytest.mark.java
def test_live_long_tree_orders(probe_classpath):
    specs = [gen_long_tree_sequence(seed) for seed in range(5000, 5100)]
    java = run_order_probe(probe_classpath, specs, full=True)
    bad = [s["id"] for s, j in zip(specs, java) if run_python(s, full=True) != j]
    assert not bad, bad[:20]


@pytest.mark.java
def test_live_random(probe_classpath):
    seeds = [3, -77, 31337, 1 << 40]
    out = run_java(probe_classpath, ["OrderProbe", "random"], json.dumps(seeds))
    for seed, line in zip(seeds, out.splitlines()):
        assert json.loads(line) == random_dump(seed)


@pytest.mark.java
def test_live_identity_hash_is_constant(probe_classpath):
    out = run_java(probe_classpath, ["OrderProbe", "identity"], "")
    assert json.loads(out) == [1, 1, 1, 1, 1]


# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------


def record(n_sequences: int = 2000, n_full: int = 40) -> None:  # pragma: no cover - tool
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        cp = str(build_probe(Path(tmp)))
        specs = [gen_sequence(seed) for seed in range(n_sequences)]
        java: List[Dict[str, Any]] = []
        for i in range(0, len(specs), 200):
            java += run_order_probe(cp, specs[i:i + 200])
        mismatches = [s["id"] for s, j in zip(specs, java) if run_python(s) != j]
        print("sequences: %d, python/java mismatches: %d %s" % (len(specs), len(mismatches), mismatches[:20]))
        seqs = [{"id": j["id"], "digest": j["digest"], "cap": j["cap"], "size": len(j["final"])} for j in java]
        stats = {k: sum(1 for s in specs if s["kind"] == k) for k in ("int", "long", "ident", "hash")}
        FIXTURES.mkdir(parents=True, exist_ok=True)
        with open(FIXTURES / "hash_orders.json", "w") as f:
            json.dump({"generator_version": GENERATOR_VERSION,
                       "jvm": "JDK 17.0.20.1, " + " ".join(JVM_FLAGS),
                       "kinds": stats,
                       "ops_total": sum(len(s["ops"]) for s in specs),
                       "sequences": seqs}, f, separators=(",", ":"))
        # full snapshots for a few short sequences
        small = [s for s in specs if len(s["ops"]) < 120][:n_full]
        full = run_order_probe(cp, small, full=True)
        with open(FIXTURES / "hash_orders_full.json", "w") as f:
            json.dump({"generator_version": GENERATOR_VERSION, "sequences": full}, f, separators=(",", ":"))
        out = run_java(cp, ["OrderProbe", "random"], json.dumps(RANDOM_SEEDS))
        rand = [json.loads(line) for line in out.splitlines()]
        assert all(random_dump(r["seed"]) == r for r in rand)
        with open(FIXTURES / "random.json", "w") as f:
            json.dump(rand, f, separators=(",", ":"))
        if mismatches:
            raise SystemExit(1)


def record_long_tree() -> None:  # pragma: no cover - tool
    """Record ``hash_orders_long_tree.json`` (full snapshots; the sequences are short)."""
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        cp = str(build_probe(Path(tmp)))
        specs = [gen_long_tree_sequence(k) for k in range(N_LONG_TREE)]
        java = run_order_probe(cp, specs, full=True)
        example = run_order_probe(cp, [_long_tree_example()], full=True)[0]
        mismatches = [s["id"] for s, j in zip(specs, java) if run_python(s, full=True) != j]
        seqs = [{"id": j["id"], "digest": j["digest"], "cap": j["cap"], "size": len(j["final"])} for j in java]
        mismatches += [] if run_python(_long_tree_example(), full=True) == example else [example["id"]]
        print("long tree sequences: %d, python/java mismatches: %d %s" % (len(specs), len(mismatches), mismatches[:20]))
        with open(FIXTURES / "hash_orders_long_tree.json", "w") as f:
            json.dump({"jvm": "JDK 17.0.20.1, " + " ".join(JVM_FLAGS),
                       "generator": "tests/test_java_emulation.py gen_long_tree_sequence(0..%d)" % (N_LONG_TREE - 1),
                       "example": example, "sequences": seqs, "full": java[:20]}, f, separators=(",", ":"))
        if mismatches:
            raise SystemExit(1)


if __name__ == "__main__":  # pragma: no cover
    if sys.argv[1:] == ["record"]:
        record()
    elif sys.argv[1:] == ["record-long-tree"]:
        record_long_tree()
    else:
        print(__doc__)
