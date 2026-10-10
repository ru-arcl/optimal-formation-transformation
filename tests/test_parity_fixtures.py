"""The JS parity fixtures (``tests/fixtures/parity/*.json``) and ``docs/js/maps-data.js`` are current.

Both are generated from this package (``tools/make_parity.py``, ``tools/build_demo_data.py``) and
replayed by the browser engine's tests (``npm test``). The default run checks the case matrix, the
Java-emulation fixture and every output of the cases marked ``quick`` (a few seconds); the full
regeneration (byte-identical files, about 2.5 minutes) is marked ``slow``.
"""
from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path
from typing import Any, Dict

import pytest

ROOT = Path(__file__).resolve().parent.parent


def _load(name: str) -> Any:
    path = ROOT / "tools" / ("%s.py" % name)
    spec = importlib.util.spec_from_file_location("_tools_" + name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


make_parity = _load("make_parity")
build_demo_data = _load("build_demo_data")


def _committed(group: str) -> Dict[str, Any]:
    return json.loads(make_parity.path_of(group).read_text(encoding="utf-8"))


def _expand(out: Dict[str, Any], blobs: Any) -> Dict[str, Any]:
    out = dict(out)
    for k in ("starts", "goals", "holes", "paths"):
        if isinstance(out.get(k), int) and not isinstance(out.get(k), bool):
            out[k] = blobs[out[k]]
    return out


def test_maps_data_current() -> None:
    assert build_demo_data.OUT.read_text(encoding="utf-8") == build_demo_data.render(), \
        "docs/js/maps-data.js is stale: run python tools/build_demo_data.py"


def test_parity_files_exist_and_are_small() -> None:
    total = 0
    for g in make_parity.GROUPS:
        p = make_parity.path_of(g)
        assert p.is_file(), "missing %s: run python tools/make_parity.py" % p
        size = p.stat().st_size
        assert size < 2_000_000, "%s is %d bytes" % (p.name, size)
        total += size
    assert total < 6_000_000
    extra = {p.stem for p in make_parity.OUT_DIR.glob("*.json")} - set(make_parity.GROUPS)
    assert not extra, "stale fixture files: %s" % sorted(extra)


@pytest.mark.parametrize("group", [g for g in make_parity.GROUPS if g != "java"])
def test_parity_case_matrix_current(group: str) -> None:
    """Same cases (ids, instances, options, runs) as the generator would write now."""
    committed = _committed(group)
    assert committed["format"] == make_parity.FORMAT
    want = [(c["id"], c["cols"], c["instance"], c["opts"], c["runs"]) for c in make_parity.cases(group)]
    have = [(c["id"], c["cols"], c["instance"], c.get("opts", {}), [r[:3] for r in c["runs"]])
            for c in committed["cases"]]
    assert have == want, "the case matrix changed: run python tools/make_parity.py"


@pytest.mark.parametrize("group", [g for g in make_parity.GROUPS if g != "java"])
def test_parity_quick_outputs_current(group: str) -> None:
    """Every run of the cases marked quick reproduces its committed output."""
    committed = _committed(group)
    by_id = {c["id"]: c for c in committed["cases"]}
    checked = 0
    for case in make_parity.cases(group):
        if not case["quick"]:
            continue
        rec = by_id[case["id"]]
        for (spec, enc), run in zip(make_parity.run_case(case), rec["runs"]):
            assert spec == run[:3]
            exp = _expand(committed["outputs"][run[3]], committed["blobs"])
            assert enc == exp, "%s %s differs: run python tools/make_parity.py" % (case["id"], spec)
            checked += 1
    if group in ("maps", "random", "edge"):
        assert checked > 0


def test_java_fixture_current() -> None:
    text = make_parity.render(make_parity.build_group("java"))
    assert make_parity.path_of("java").read_text(encoding="utf-8") == text


def test_encoding_round_trip() -> None:
    for cols in (1, 2, 7):
        for seq in ([], [5], [5, 6, 7, 8, 8, 8, 1, -1, 5 + cols, 5]):
            assert make_parity.decode_seq(make_parity.encode_seq(seq, cols), cols) == seq


@pytest.mark.slow
# ids: a bare "java" id would be taken for the opt-in ``java`` marker (tests/conftest.py)
@pytest.mark.parametrize("group", make_parity.GROUPS, ids=lambda g: "group-" + g)
def test_parity_fixture_regenerates_identically(group: str) -> None:
    text = make_parity.render(make_parity.build_group(group))
    assert make_parity.path_of(group).read_text(encoding="utf-8") == text, \
        "%s is stale: run python tools/make_parity.py" % group
