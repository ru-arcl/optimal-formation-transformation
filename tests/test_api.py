"""The public API (``optimal_formation/__init__.py``, ``schedulers/__init__.py``) and the CLI
(``python -m optimal_formation``), plus repository hygiene (no local absolute paths, Python 3.9
compatible modules)."""
from __future__ import annotations

import ast
import doctest
import io
import json
import re
import subprocess
import sys
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from typing import List, Tuple

import pytest

import optimal_formation as of
from optimal_formation import __main__ as cli
from optimal_formation import schedulers

ROOT = Path(__file__).resolve().parent.parent


# ---------------------------------------------------------------------------
# Package surface
# ---------------------------------------------------------------------------


def test_all_exports_resolve() -> None:
    for name in of.__all__:
        assert hasattr(of, name), name
    for name in schedulers.__all__:
        assert hasattr(schedulers, name), name
    assert of.METHODS == ("ordered_move", "schedule5", "algorithm2", "distributed", "legacy_greedy")
    assert set(of.PATH_SET_METHODS) < set(of.METHODS)
    assert issubclass(of.JavaNullPointerException, of.OriginalCodeError)
    assert of.__version__


def test_package_doctests() -> None:
    import optimal_formation.maps
    import optimal_formation.ordering

    for mod in (of, optimal_formation.ordering, optimal_formation.maps):
        res = doctest.testmod(mod)
        assert res.failed == 0 and res.attempted > 0, mod.__name__


# ---------------------------------------------------------------------------
# solve()
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("method", ["ordered_move", "schedule5", "algorithm2", "distributed"])
@pytest.mark.parametrize("compat", ["fixed", "original"])
def test_solve_paper_example_every_method(method: str, compat: str) -> None:
    res = of.solve("paper-example", method=method, compat=compat)
    assert isinstance(res, of.Result) and isinstance(res.schedule, of.Schedule)
    assert (res.n, res.total_distance, res.optimal_total_distance, res.ell, res.bound) == (6, 44, 44, 11, 16)
    assert res.collision_free and res.terminated == "done" and res.makespan <= res.bound
    assert res.map_id == "paper-example" and res.stage == "createExampleGridSystem"
    assert res.method == method and res.compat == compat and res.order == "java"
    rep = res.report()
    assert rep.ok and rep.distance_optimal and rep.within_bound
    s = res.summary()
    assert s["distance_optimal"] and s["within_bound"] and s["collision_free"]
    json.dumps(res.to_dict(positions=True))


def test_solve_inputs_are_equivalent() -> None:
    """Map id, MapSpec, Graph with (x, y) pairs, Graph with ids and a StartGoalSets give the same
    result."""
    spec = of.load_map("paper-example")
    st = spec.stage(0)
    a = of.solve("paper-example")
    b = of.solve(spec)
    g = spec.build_graph()
    c = of.solve(g, list(st.starts), list(st.goals))
    d = of.solve(g, [g.get_id(*xy) for xy in st.starts], [g.get_id(*xy) for xy in st.goals])
    sets = of.StartGoalSets(g)
    for (sx, sy), (gx, gy) in st.pairs():
        sets.add(sx, sy, gx, gy)
    e = of.solve(g, sets)
    for r in (b, c, d, e):
        assert r.schedule.positions == a.schedule.positions
        assert r.path_set.ordered_paths == a.path_set.ordered_paths


def test_solve_plan_and_schedule_compose() -> None:
    g = of.create_2d_grid_graph(5, 5)
    starts, goals = [1, 2, 3, 4], [25, 24, 23, 22]
    ps = of.plan(g, starts, goals)
    assert isinstance(ps, of.PathSet) and ps.total_length == of.optimal_total_distance(g, starts, goals)
    for method in of.PATH_SET_METHODS:
        s = of.schedule(ps, method)
        r = of.solve(g, starts, goals, method=method)
        if method != "distributed":  # solve() plans the CDC'13 copy for the distributed scheduler
            assert s.positions == r.schedule.positions
        assert of.check_schedule(g, s.positions, starts, goals).ok
    # a plain list of paths is accepted too; schedule5 on a path set without Lemma 6 orders it
    paths = [list(p) for p in ps.ordered_paths]
    assert of.schedule(paths, "ordered_move", graph=g).positions == of.schedule(ps, "ordered_move").positions
    ds_plan = of.plan(g, starts, goals, variant="distributed")
    assert ds_plan.ordered_paths is None
    s5 = of.schedule(ds_plan, "schedule5")
    assert not of.find_meets(s5.positions) and not of.find_head_ons(s5.positions)
    with pytest.raises(ValueError, match="legacy_greedy"):
        of.schedule(ps, "legacy_greedy")
    with pytest.raises(ValueError, match="unknown method"):
        of.schedule(ps, "nope")


def test_solve_errors_and_modes() -> None:
    g = of.create_2d_grid_graph(3, 3)
    with pytest.raises(ValueError, match="unknown method"):
        of.solve(g, [1], [9], method="fastest")
    with pytest.raises(ValueError, match="compat"):
        of.solve(g, [1], [9], compat="faithful")
    with pytest.raises(ValueError, match="order"):
        of.solve(g, [1], [9], order="sorted")  # the graph was built with order="java"
    with pytest.raises(ValueError, match="requires order"):
        of.solve(of.create_2d_grid_graph(3, 3, order="sorted"), [1], [9], compat="original")
    with pytest.raises(ValueError, match="as many goals"):
        of.solve(g, [1, 2], [9])
    # fixed mode: an invalid pair is an error; original mode: silently rejected, as in Java
    with pytest.raises(ValueError, match="rejected"):
        of.solve(g, [1, 1], [8, 9])
    r = of.solve(g, [1, 1], [8, 9], compat="original")
    assert r.n == 1 and r.sets.rejected == 1
    with pytest.raises(TypeError):
        of.solve(42, [1], [2])  # type: ignore[arg-type]
    with pytest.raises(KeyError):
        of.solve("no-such-map")
    with pytest.raises(ValueError, match="graph only"):
        of.solve("generic-grid-21x21")
    # sorted tie-breaks: still valid and optimal
    gs = of.create_2d_grid_graph(4, 4, order="sorted")
    for method in of.PATH_SET_METHODS:
        res = of.solve(gs, [1, 2, 5], [16, 15, 12], method=method)
        assert res.order == "sorted" and res.collision_free
        assert res.total_distance == res.optimal_total_distance


def test_original_code_errors_surface() -> None:
    """Unreachable goal: the original's ArrayIndexOutOfBoundsException (FCS:3439-3440) vs a clear
    ValueError in fixed mode."""
    g = of.Graph.from_edges([(1, 2), (3, 4)])
    with pytest.raises(of.JavaArrayIndexOutOfBoundsException):
        of.solve(g, [1], [4], compat="original")
    with pytest.raises(ValueError, match="not reachable"):
        of.solve(g, [1], [4])
    legacy = of.random_grid_instance(9, 9, 27, seed=7643, compat="original")
    res = of.solve(legacy[0], legacy[1], method="legacy_greedy", compat="original", max_steps=400, idle_limit=80)
    assert res.terminated == "no_progress"
    g2, sets2 = of.random_grid_instance(9, 9, 27, seed=7643, compat="original")
    with pytest.raises(ValueError, match="livelock"):
        of.solve(g2, sets2, method="legacy_greedy", compat="fixed", max_steps=400, idle_limit=80)


def test_solve_random_and_maps() -> None:
    g, sets = of.random_grid_instance(12, 12, 40, holes=True, seed=3)
    res = of.solve(g, sets)
    assert res.collision_free and res.total_distance == res.optimal_total_distance
    res = of.solve("uiuc2", stage="doUtoC2", method="algorithm2")
    assert res.n == 8 and res.collision_free and res.stage == "doUtoC2"
    res = of.solve("siebel-talbot", stage=1, seed=5, compat="original")
    assert res.n == 93 and res.terminated == "done"
    # UIUC under the CDC'13 start/goal rules: one pair is rejected (a start is another's goal)
    res = of.solve("uiuc", stage="doUtoC", method="distributed")
    assert res.n == 26 and res.sets.rejected == 1 and res.collision_free
    assert "uiuc" in of.list_maps() and isinstance(of.load_map("uiuc"), of.MapSpec)


def test_distance_values_exported() -> None:
    dc = of.distance_values([[1, 2, 3], [5, 2, 3, 4]])
    assert [dc[v] for v in (1, 5, 2, 3, 4)] == [0, 0, 1, 2, 3]


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def run_cli(*argv: str) -> Tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        rc = cli.main(list(argv))
    return rc, out.getvalue(), err.getvalue()


def test_cli_maps() -> None:
    rc, out, _ = run_cli("maps")
    assert rc == 0
    for mid in of.list_maps():
        assert mid in out
    assert "doCAtoCH (155)" in out


def test_cli_run_map_text() -> None:
    rc, out, _ = run_cli("run", "--map", "paper-example")
    assert rc == 0
    assert re.search(r"^n\s+6$", out, re.M)
    assert re.search(r"^total distance\s+44 \(optimal 44\)$", out, re.M)
    assert re.search(r"^makespan\s+8$", out, re.M)
    assert re.search(r"^n \+ l - 1\s+16 \(l = 11\)$", out, re.M)
    assert re.search(r"^collisions\s+0 \(meets 0, head-ons 0\)$", out, re.M)


def test_cli_run_json_and_original_meets() -> None:
    """The demo-video map in original mode reproduces the orderedMove meets (issue Q1)."""
    rc, out, _ = run_cli("run", "--map", "cambridge-champaign", "--stage", "doCAtoCH", "--seed", "1",
                         "--compat", "original", "--json")
    assert rc == 0
    d = json.loads(out)
    assert d["n"] == 155 and d["meets"] > 0 and not d["collision_free"]
    assert d["total_distance"] == d["optimal_total_distance"]
    rc, out, _ = run_cli("run", "--map", "cambridge-champaign", "--stage", "0", "--seed", "1", "--json")
    d2 = json.loads(out)
    assert rc == 0 and d2["collision_free"] and d2["makespan"] <= d2["n_plus_ell_minus_1"]


@pytest.mark.parametrize("method", ["ordered_move", "schedule5", "algorithm2", "distributed", "legacy_greedy"])
def test_cli_run_random(method: str) -> None:
    holes = "0" if method == "legacy_greedy" else "20"
    rc, out, _ = run_cli("run", "--random", "10x10", "--agents", "15", "--holes", holes, "--seed", "4",
                         "--method", method, "--json", "--positions")
    assert rc == 0, out
    d = json.loads(out)
    assert d["n"] == 15 and d["method"] == method and d["collision_free"] and d["terminated"] == "done"
    assert sorted(d["positions"][0]) == sorted(d["starts"]) and len(d["positions"]) > d["makespan"]
    if method != "legacy_greedy":
        assert d["distance_optimal"] and sorted(d["positions"][-1]) == sorted(d["goals"])


def test_cli_errors() -> None:
    rc, _, err = run_cli("run", "--random", "5x5")
    assert rc == 2 and "--agents" in err
    rc, _, err = run_cli("run", "--map", "nope")
    assert rc == 2 and "unknown map" in err
    rc, out, _ = run_cli("run", "--map", "paper-example", "--method", "legacy_greedy", "--compat", "original")
    assert rc == 3 and "java.lang.NullPointerException" in out
    rc, _, err = run_cli("run", "--map", "paper-example", "--method", "legacy_greedy")
    assert rc == 2 and "full rectangular grid" in err
    with pytest.raises(SystemExit):
        run_cli("run", "--random", "5by5", "--agents", "2")
    rc, out, _ = run_cli()
    assert rc == 2 and "usage" in out


def test_cli_viewer_without_matplotlib(monkeypatch: pytest.MonkeyPatch) -> None:
    """The viewer imports matplotlib lazily; without it the CLI says so and returns 2 (runs with
    or without matplotlib installed: the import is blocked)."""
    monkeypatch.setitem(sys.modules, "matplotlib", None)
    rc, out, err = run_cli("viewer", "--map", "uiuc2", "--headless")
    assert rc == 2 and out == ""
    assert "the viewer needs matplotlib" in err and "'viewer' extra" in err
    monkeypatch.setitem(sys.modules, "optimal_formation.viewer", None)  # the module itself missing
    rc, _, err = run_cli("viewer", "--map", "uiuc2")
    assert rc == 2 and "the viewer is not available" in err


def test_cli_module_entry_point() -> None:
    proc = subprocess.run([sys.executable, "-m", "optimal_formation", "run", "--map", "uiuc2", "--json"],
                          cwd=str(ROOT), capture_output=True, text=True, timeout=120)
    assert proc.returncode == 0, proc.stderr
    assert json.loads(proc.stdout)["n"] == 8


# ---------------------------------------------------------------------------
# Repository hygiene
# ---------------------------------------------------------------------------


#: Fallback (no git): directories that .gitignore excludes, never published.
_IGNORED_DIRS = {".git", ".pytest_cache", ".ruff_cache", "__pycache__", ".venv", "venv", "build", "dist",
                 "node_modules", ".tox", ".mypy_cache"}


def _published_files() -> List[Path]:
    """Files that would be published: ``git ls-files --cached --others --exclude-standard`` (tracked
    plus untracked-but-not-ignored, so a local ``.venv/``, ``*.egg-info/`` or ``uv.lock`` created by
    ``uv run`` / ``pip install -e .`` is skipped); without git, a walk that skips the ignored
    directories."""
    try:
        proc = subprocess.run(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
                              cwd=str(ROOT), capture_output=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        proc = None
    if proc is not None and proc.returncode == 0 and proc.stdout:
        return [ROOT / f for f in proc.stdout.decode("utf-8").split("\0") if f and (ROOT / f).is_file()]
    out = []
    for p in ROOT.rglob("*"):
        rel = p.relative_to(ROOT).parts
        if not p.is_file() or any(part in _IGNORED_DIRS or part.endswith(".egg-info") for part in rel):
            continue
        out.append(p)
    return out


def _repo_text_files() -> List[Path]:
    out = []
    for p in _published_files():
        rel = p.relative_to(ROOT).parts
        if "classes" in rel or p.suffix in (".class", ".png", ".jpg", ".mp4", ".pdf", ".pyc"):
            continue
        out.append(p)
    return out


def test_repo_file_listing_skips_ignored_paths() -> None:
    """Regression: a virtualenv / build artefacts inside the checkout (e.g. from ``uv run``) are
    not publishable files and must not trip the hygiene checks."""
    names = {p.relative_to(ROOT).parts[0] for p in _published_files()}
    assert "optimal_formation" in names and "tests" in names
    assert not names & {".venv", "venv", "build", "dist", "uv.lock"}
    assert not any(n.endswith(".egg-info") for n in names)
    ignore = (ROOT / ".gitignore").read_text(encoding="utf-8").split()
    assert {".venv/", "*.egg-info/", "uv.lock"} <= set(ignore)


def test_no_local_absolute_paths() -> None:
    pat = re.compile(r"(/home/[A-Za-z]|/tmp/|/Users/[A-Za-z]|[A-Z]:\\\\Users)")
    bad = []
    for p in _repo_text_files():
        try:
            text = p.read_text(encoding="utf-8")
        except (UnicodeDecodeError, OSError):
            continue
        for k, line in enumerate(text.splitlines(), 1):
            if pat.search(line) and "pat = re.compile" not in line:
                bad.append("%s:%d" % (p.relative_to(ROOT), k))
    assert not bad, bad[:20]


def test_python39_compatible_sources() -> None:
    """Every package module uses postponed annotations and no 3.10+ syntax (match statements,
    parenthesized context managers are caught by parsing with feature_version=(3, 9))."""
    for p in sorted((ROOT / "optimal_formation").rglob("*.py")):
        src = p.read_text(encoding="utf-8")
        if src.strip():
            assert "from __future__ import annotations" in src, p.name
        ast.parse(src, filename=str(p), feature_version=(3, 9))
