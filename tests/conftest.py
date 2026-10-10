"""Shared pytest configuration.

Markers (declared in ``pyproject.toml``):

``java``
    Live differential tests against the original Java code (``tests/java_bridge.py``). They need a
    JDK (``JAVA``, ``JAVA_HOME`` or ``java`` on ``PATH``; JDK 17 is the reference configuration,
    docs/DESIGN.md sec. 6) and take about a minute, so they are **opt-in**: run them with
    ``python -m pytest -m java`` (or ``--run-java``, or ``OPTIMAL_FORMATION_RUN_JAVA=1``). Without a
    JDK they skip.
``slow``
    Long randomized sweeps; opt-in in the same way (``-m slow``, ``--run-slow`` or
    ``OPTIMAL_FORMATION_RUN_SLOW=1``).

The default ``python -m pytest -q`` therefore runs everything that needs neither a JVM nor much
time (about a minute and a half).
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
TESTS = ROOT / "tests"
for _p in (str(ROOT), str(TESTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

_OPT_IN = {
    "java": ("--run-java", "OPTIMAL_FORMATION_RUN_JAVA",
             "live Java test: run with -m java (or --run-java / OPTIMAL_FORMATION_RUN_JAVA=1)"),
    "slow": ("--run-slow", "OPTIMAL_FORMATION_RUN_SLOW",
             "slow test: run with -m slow (or --run-slow / OPTIMAL_FORMATION_RUN_SLOW=1)"),
}


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup("optimal_formation")
    group.addoption("--run-java", action="store_true", default=False,
                    help="also run the live differential tests against the original Java code")
    group.addoption("--run-slow", action="store_true", default=False,
                    help="also run the slow randomized sweeps")


def _enabled(config: pytest.Config, marker: str) -> bool:
    flag, env, _ = _OPT_IN[marker]
    if config.getoption(flag.lstrip("-").replace("-", "_")):
        return True
    if os.environ.get(env, "").strip() not in ("", "0"):
        return True
    # an explicit marker expression that names the marker selects those tests
    expr = config.getoption("markexpr", "") or ""
    return marker in expr


def pytest_collection_modifyitems(config: pytest.Config, items: list) -> None:
    for marker, (_, _, reason) in _OPT_IN.items():
        if _enabled(config, marker):
            continue
        skip = pytest.mark.skip(reason=reason)
        for item in items:
            if marker in item.keywords:
                item.add_marker(skip)
