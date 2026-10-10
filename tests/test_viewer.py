"""The live viewer (``optimal_formation.viewer``), driven headless.

Mouse, keyboard and timer events are simulated by calling the handlers with synthetic events and
an injected clock; every plan the viewer makes is checked to be collision-free and distance
optimal (against the independent assignment in :mod:`optimal_formation.check`), to start where
the robots are, and to end on the ghost formation's cells.
"""
from __future__ import annotations

import random
from types import SimpleNamespace
from typing import Any, List

import pytest

try:
    import matplotlib
except ImportError:  # the Session logic below runs without it; drawing tests are skipped
    matplotlib = None
else:
    matplotlib.use("Agg")

#: Tests that draw (ViewerApp, PNG/GIF output) need the 'viewer' extra; the rest run without it.
needs_mpl = pytest.mark.skipif(matplotlib is None, reason="needs matplotlib (the 'viewer' extra)")

import optimal_formation as of  # noqa: E402
from optimal_formation import __main__ as cli  # noqa: E402
from optimal_formation import viewer as V  # noqa: E402


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def make_app(*args: Any, **kw: Any) -> V.ViewerApp:
    clock = Clock()
    app = V.ViewerApp(V.build_session(*args, **kw), clock=clock)
    app.clock_obj = clock  # type: ignore[attr-defined]
    return app


def mouse(app: V.ViewerApp, x: float, y: float, button: int = 1) -> SimpleNamespace:
    return SimpleNamespace(inaxes=app.ax, xdata=x, ydata=y, button=button)


def key(k: str) -> SimpleNamespace:
    return SimpleNamespace(key=k)


def wait(app: V.ViewerApp, seconds: float) -> None:
    """Let ``seconds`` pass on the injected clock and fire the animation timer."""
    clock = app.clock_obj  # type: ignore[attr-defined]
    step = 0.05
    while seconds > 1e-9:
        dt = min(step, seconds)
        clock.now += dt
        seconds -= dt
        app.tick()


def check_plan(session: V.Session, entry: dict) -> None:
    res: of.Result = entry["result"]
    rep = res.report()
    assert res.collision_free and rep.collision_free
    assert rep.goals_reached and res.terminated == "done"
    assert res.total_distance == res.optimal_total_distance
    assert sorted(res.starts) == sorted(entry["starts"])
    assert sorted(res.goals) == sorted(entry["goals"])
    assert sorted(res.schedule.positions[0]) == sorted(entry["starts"])
    assert sorted(res.schedule.positions[-1]) == sorted(entry["goals"])
    if res.method in ("schedule5", "algorithm2"):
        assert res.makespan <= res.bound
    for c in [session.graph.xy(v) for v in entry["goals"]]:
        assert c in session.free


# ---------------------------------------------------------------------------------------------
# shapes and placement
# ---------------------------------------------------------------------------------------------


def test_shapes() -> None:
    assert len(V.word_cells("I")) == 9 and len(set(V.word_cells("UIUC"))) == len(V.word_cells("UIUC"))
    assert max(x for x, _ in V.word_cells("HI")) == 6
    for kind in ("block", "diamond", "disk"):
        for n in (1, 6, 27, 155):
            cells = V.shape_cells(kind, n)
            assert len(cells) == len(set(cells)) == n
    sh = V.Shape("x", [(5, 7), (6, 7), (5, 8)])
    assert sh.cells == [(0, 0), (1, 0), (0, 1)] and (sh.width, sh.height) == (2, 2)
    assert V.Shape.absolute("x", [(5, 7), (6, 7)]).home == (5, 7)
    with pytest.raises(ValueError):
        V.word_cells("a?")
    with pytest.raises(ValueError):
        V.shape_cells("star", 4)


@needs_mpl
def test_ghost_follows_mouse_snapped_and_on_free_vertices() -> None:
    app = make_app("cambridge-champaign-video")
    s = app.session
    g = s.graph
    rng = random.Random(5)
    for _ in range(60):
        x, y = rng.uniform(-3, g.cols + 3), rng.uniform(-3, g.rows + 3)
        app.on_motion(mouse(app, x, y))
        cells = s.ghost_cells()
        assert s.ghost_exact and len(cells) == s.n == len(set(cells))
        assert all(c in s.free for c in cells)  # never on a hole or off the grid
        # snapped: the ghost's anchor is the valid placement nearest to the rounded cursor
        want = (round(x) - s.shape.anchor[0], round(y) - s.shape.anchor[1])
        d = lambda o: (o[0] - want[0]) ** 2 + (o[1] - want[1]) ** 2  # noqa: E731
        assert d(s.ghost_offset) == min(d(o) for o in s.valid_offsets())
    # events outside the map axes are ignored
    before = s.ghost_offset
    app.on_motion(SimpleNamespace(inaxes=None, xdata=None, ydata=None))
    assert s.ghost_offset == before


@needs_mpl
def test_projection_when_the_shape_fits_nowhere() -> None:
    app = make_app(random_size=(21, 21), agents=30, holes=20, seed=3)
    s = app.session
    assert not s.valid_offsets() and not s.ghost_exact
    cells = s.ghost_cells()
    assert len(set(cells)) == 30 and all(c in s.free for c in cells)
    app.on_click(mouse(app, 4, 4))
    check_plan(s, s.history[-1])


def test_session_state_machine_without_drawing() -> None:
    """The Session logic (hover debounce, click, replans from the current vertices mid-motion,
    method/compat switches, reset) needs no matplotlib: it runs with the 'test' extra only."""
    s = V.build_session("uiuc", debounce=0.2)
    assert s.result is None and "move the mouse" in s.status_line()
    s.request_replan("start")
    check_plan(s, s.history[-1])
    s.run_to_end()
    assert not s.moving and sorted(s.current_positions()) == sorted(s.goals)
    n_plans = len(s.history)
    assert s.hover((4, 6), now=1.0)
    assert not s.poll(now=1.1) and len(s.history) == n_plans  # still resting
    assert s.poll(now=1.25) and len(s.history) == n_plans + 1  # rested: replanned to the ghost
    entry = s.history[-1]
    assert entry["reason"] == "cursor" and sorted(entry["goals"]) == sorted(s.id_of[c] for c in s.ghost_cells())
    check_plan(s, entry)
    s.advance(0.5)  # mid-step: a click waits for the step to end
    s.click((15, 3))
    assert len(s.history) == n_plans + 1 and "queued" in s.message
    s.advance(1.0)
    assert len(s.history) == n_plans + 2 and s.history[-1]["mid_motion"]
    check_plan(s, s.history[-1])
    for method in ("schedule5", "algorithm2", "distributed"):
        s.run_to_end()
        s.set_method(method)
        assert s.history[-1]["result"].method == method
        check_plan(s, s.history[-1])
    s.run_to_end()
    s.toggle_compat()
    assert s.compat == "original" and s.history[-1]["result"].compat == "original"
    s.reset()
    assert s.message == "reset" and s.t == 0


# ---------------------------------------------------------------------------------------------
# replanning
# ---------------------------------------------------------------------------------------------


@needs_mpl
def test_start_plans_to_the_map_formation() -> None:
    app = make_app("uiuc")
    s = app.session
    assert s.result is None and "move the mouse" in s.status_line()
    s.request_replan("start")
    spec = of.load_map("uiuc")
    assert sorted(s.goals) == sorted(s.graph.get_id(x, y) for x, y in spec.stages[0].goals)
    check_plan(s, s.history[-1])
    wait(app, 10.0)
    assert not s.moving and sorted(s.current_positions()) == sorted(s.goals)
    st = s.stats()
    assert st["total_distance"] == st["optimal"] == 124 and st["collisions"] == 0
    text = app.status_art.get_text()
    assert "total distance 124 = optimal 124" in text and "n+l−1 45" in text and "collisions 0" in text


@needs_mpl
def test_debounce_then_replan_from_current_positions() -> None:
    app = make_app("uiuc", debounce=0.15)
    s = app.session
    s.request_replan("start")
    s.run_to_end()  # robots at the I
    n_plans = len(s.history)
    app.on_motion(mouse(app, 4.2, 5.8))
    wait(app, 0.1)
    assert len(s.history) == n_plans  # still moving the mouse: no replan yet
    app.on_motion(mouse(app, 5.4, 6.1))  # moved again: the debounce restarts
    wait(app, 0.1)
    assert len(s.history) == n_plans
    wait(app, 0.1)
    assert len(s.history) == n_plans + 1  # rested 0.2 s
    entry = s.history[-1]
    assert entry["reason"] == "cursor"
    assert sorted(entry["goals"]) == sorted(s.id_of[c] for c in s.ghost_cells())
    check_plan(s, entry)
    wait(app, 1.0)
    assert len(s.history) == n_plans + 1  # resting longer does not replan again


@needs_mpl
def test_click_replans_and_mid_motion_waits_for_the_step() -> None:
    app = make_app("uiuc")
    s = app.session
    s.request_replan("start")
    first = s.history[-1]
    s.advance(2.5)  # half way through step 3
    old = [list(tr) for tr in s.traj]
    xy_before = s.current_xy()
    app.on_click(mouse(app, 15, 15))
    assert len(s.history) == 1 and s._pending == "click"  # robots are between vertices
    assert s.current_xy() == xy_before
    s.advance(0.8)  # stops at the boundary t = 3 and replans there
    assert len(s.history) == 2
    entry = s.history[-1]
    assert entry["mid_motion"] and "mid-motion" in s.message
    assert entry["starts"] == [tr[3] for tr in old]  # robot k continues from its own vertex
    assert s.t == 0.0 and s.current_positions() == entry["starts"]
    check_plan(s, first)
    check_plan(s, entry)
    # a plan that is replaced right at a boundary: no waiting
    s.advance(2.0)
    app.on_click(mouse(app, 3, 3))
    assert len(s.history) == 3 and s.history[-1]["mid_motion"]
    check_plan(s, s.history[-1])


@needs_mpl
@pytest.mark.parametrize("k,method", list(zip("1234", V.VIEWER_METHODS)))
def test_method_keys(k: str, method: str) -> None:
    app = make_app("uiuc")
    s = app.session
    s.request_replan("start")
    s.advance(4)
    app.on_key(key(k))
    assert s.method == method and s.result.method == method
    assert method in app.mode_art.get_text()
    entry = s.history[-1]
    assert entry["reason"] == "mode"
    check_plan(s, entry)
    # then follow the mouse with this method, replanning mid-motion each time
    for x, y in ((3, 4), (17, 16), (10, 2)):
        s.advance(1.5)
        app.on_motion(mouse(app, x, y))
        wait(app, 0.3)
        check_plan(s, s.history[-1])


@needs_mpl
def test_distributed_with_goals_overlapping_robots() -> None:
    app = make_app("uiuc2", method="distributed")
    s = app.session
    s.request_replan("start")
    s.run_to_end()
    here = s.current_positions()
    # the ghost one cell to the right overlaps most robots (CDC'13 rules: starts/goals disjoint
    # except for self-pairs)
    xy = [s.graph.xy(v) for v in here]
    target = [s.id_of[(x + 1, y)] for x, y in xy]
    res = s.replan(target, reason="test")
    assert res is not None and res.n == s.n and res.method == "distributed"
    check_plan(s, s.history[-1])


@needs_mpl
def test_compat_toggle_highlights_meets() -> None:
    app = make_app("cambridge-champaign-video")
    s = app.session
    s.request_replan("start")
    assert not s.result.meets
    app.on_key(key("o"))
    assert s.compat == "original" and s.result.compat == "original"
    meets = s.result.meets
    assert meets, "the video map's leg has a meet in the original code"
    t_meet = meets[0][0]
    s.advance(t_meet)
    red = s.meeting_robots()
    assert {meets[0][1], meets[0][2]} <= red or len(red) >= 2
    app.redraw()
    faces = app.agent_art.get_facecolors()
    assert sum(1 for f in faces if matplotlib.colors.to_hex(f) == V.COLORS["meet"]) >= 2
    assert len(app.meet_art.get_offsets()) >= 1
    assert "collisions %d" % len(meets) in app.status_art.get_text()
    # a replan requested while robots share a vertex waits until they separate
    app.on_click(mouse(app, 30, 20))
    while s._pending is not None and s.moving:
        s.advance(0.5)
    entry = s.history[-1]
    assert len(set(entry["starts"])) == s.n
    app.on_key(key("o"))
    assert s.compat == "fixed" and not s.result.meets
    check_plan(s, s.history[-1])


@needs_mpl
def test_pause_reset_speed_and_shapes() -> None:
    app = make_app("uiuc")
    s = app.session
    s.request_replan("start")
    app.on_key(key(" "))
    assert app.paused
    wait(app, 1.0)
    assert s.t == 0.0
    app.on_key(key(" "))
    wait(app, 0.5)
    assert s.t > 0.0
    speed = app.speed
    app.on_key(key("+"))
    assert app.speed > speed
    app.on_key(key("-"))
    app.on_key(key("-"))
    assert app.speed < speed
    app.on_key(key("r"))
    assert s.result is None and s.current_positions() == s.initial and s.t == 0.0
    names = []
    for _ in range(len(s.shapes)):
        app.on_key(key("f"))
        names.append(s.shape.name)
        check_plan(s, s.history[-1])
        assert sorted(s.history[-1]["goals"]) == sorted(s.id_of[c] for c in s.ghost_cells())
    assert names[:2] == ["U", "C"] and names[-1] == "I" and "block" in names
    app.on_key(key("x"))  # unknown keys are ignored


@needs_mpl
def test_random_cursor_walk_every_plan_valid() -> None:
    """A random walk of the cursor with clicks, rests, method/compat switches and mid-motion
    replans on a random grid with holes."""
    app = make_app(random_size=(15, 18), agents=12, holes=12, seed=7, shape="diamond")
    s = app.session
    g = s.graph
    rng = random.Random(11)
    s.request_replan("start")
    for i in range(40):
        r = rng.random()
        if r < 0.1:
            app.on_key(key(rng.choice("1234o")))
        elif r < 0.3:
            app.on_click(mouse(app, rng.uniform(0, g.cols - 1), rng.uniform(0, g.rows - 1)))
        else:
            app.on_motion(mouse(app, rng.uniform(0, g.cols - 1), rng.uniform(0, g.rows - 1)))
        wait(app, rng.choice((0.05, 0.1, 0.2, 0.4, 1.0)))
    assert len(s.history) > 10
    assert any(e["mid_motion"] for e in s.history)
    for entry in s.history:
        res = entry["result"]
        if res.compat == "original" and res.meets:
            assert res.total_distance == res.optimal_total_distance
            continue
        check_plan(s, entry)
    # consecutive plans chain: robot k starts the next plan on the vertex it had reached
    for a, b in zip(s.history, s.history[1:]):
        k = b["from_step"]
        assert k is not None and k <= a["result"].makespan
        assert b["starts"] == [tr[k] for tr in a["traj"]]
    # and the robots end on the last plan's goals
    s.run_to_end()
    assert sorted(s.current_positions()) == sorted(s.history[-1]["goals"])


@needs_mpl
def test_interactive_entry_point_runs_the_timer(monkeypatch: Any) -> None:
    import matplotlib.pyplot as plt

    shown = []
    monkeypatch.setattr(plt, "show", lambda *a, **k: shown.append(True))
    clock = Clock()
    s = V.build_session("uiuc2")
    app = V.run_interactive(s, speed=4.0)
    try:
        assert shown and app.anim is not None and app.interactive
        assert s.result is not None  # planned on start
        app.clock = clock
        for _ in range(30):
            clock.now += 0.1
            app.anim._step()  # one timer tick of FuncAnimation (draws the frame)
        assert s.t > 0.0
        app.on_motion(mouse(app, 3, 3))
        for _ in range(5):
            clock.now += 0.1
            app.anim._step()
        assert s.history[-1]["reason"] == "cursor"
        check_plan(s, s.history[-1])
    finally:
        plt.close("all")


# ---------------------------------------------------------------------------------------------
# sessions, CLI, headless output
# ---------------------------------------------------------------------------------------------


def test_build_session_variants_and_errors() -> None:
    s = V.build_session("uiuc", word="HI")
    assert s.n == len(V.word_cells("HI")) and s.shape.name == "HI"
    s = V.build_session("generic-grid-21x21", agents=9)
    assert s.n == 9 and s.shape.name == "block"
    s = V.build_session(random_size=(10, 12), agents=8, seed=2, shape="map")
    assert s.shape.name == "random goals" and s.ghost_offset == (0, 0)
    s = V.build_session("uiuc", stage=2)
    assert s.shape.name == "C"
    with pytest.raises(ValueError):
        V.build_session("generic-grid-21x21", shape="map")
    with pytest.raises(ValueError):
        V.build_session("uiuc", method="legacy_greedy")
    with pytest.raises(KeyError):
        V.build_session("no-such-map")


def _is_png(path: Any) -> bool:
    return path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


@needs_mpl
def test_headless_png_and_gif(tmp_path: Any) -> None:
    png = tmp_path / "v.png"
    assert V.main(["--map", "uiuc", "--save", str(png), "--hover", "4,6"]) == 0
    assert _is_png(png) and png.stat().st_size > 10000
    gif = tmp_path / "v.gif"
    assert V.main(["--map", "paper-example", "--method", "algorithm2", "--save", str(gif),
                   "--then", "1,1", "--at", "0.5"]) == 0
    from PIL import Image

    im = Image.open(gif)
    assert im.format == "GIF" and getattr(im, "n_frames", 1) > 10
    # through the package CLI
    png2 = tmp_path / "w.png"
    assert cli.main(["viewer", "--random", "12x12", "--agents", "10", "--seed", "4", "--method", "schedule5",
                     "--save", str(png2), "--then", "2,2"]) == 0
    assert _is_png(png2)
    assert cli.main(["viewer", "--map", "uiuc2", "--headless"]) == 0
    assert cli.main(["viewer", "--map", "no-such-map", "--headless"]) == 2


@needs_mpl
def test_no_display_is_an_error(capsys: Any) -> None:
    # Without a display matplotlib falls back to Agg, where plt.show() silently does nothing.
    assert V.interactive_backend() is None  # this module selected Agg
    assert V.main(["--map", "paper-example"]) == 2
    assert "--headless --save" in capsys.readouterr().err


@needs_mpl
def test_run_headless_mid_motion_replan() -> None:
    s = V.build_session("uiuc")
    app = V.run_headless(s, None, then=(15, 3), at=0.5)
    assert len(s.history) == 2 and s.history[1]["mid_motion"]
    for e in s.history:
        check_plan(s, e)
    assert app.fig.get_size_inches()[0] >= 9.0


@needs_mpl
def test_figure_text_is_complete() -> None:
    app = make_app("uiuc")
    app.session.request_replan("start")
    app.redraw()
    texts: List[str] = [t.get_text() for t in app.fig.texts]
    assert any("uiuc" in t for t in texts)
    assert any("ordered_move" in t and "compat fixed" in t for t in texts)
    assert any("1–4 method" in t for t in texts)
    leg = app.fig.legends[0]
    assert [t.get_text() for t in leg.get_texts()][:2] == ["robot", "formation (mouse)"]
