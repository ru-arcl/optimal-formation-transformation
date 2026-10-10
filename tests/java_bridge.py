"""Bridge from the Python tests to the ORIGINAL Java code (live differential testing).

The Java side is ``original/java/harness/src/harness/Live.java``: it reads one JSON request (or a
JSON array of requests) on stdin, runs it against the unmodified original sources under the
reference configuration (docs/DESIGN.md section 6) and writes a record in the golden-fixture format
(tests/fixtures/golden/README.md) to stdout.

Usage from tests::

    from java_bridge import live_or_skip
    rec = live_or_skip({"variant": "distributed", "seed": 3,
                        "builder": {"call": "createGridSystem", "rows": 21, "cols": 21,
                                    "n": 30, "grid": True}})
    steps = rec["legs"][0]["steps"]

``run_live`` raises :class:`JavaUnavailable` when no JDK can be found (or the classes are missing
or stale and no ``javac`` is found); ``live_or_skip`` turns that into ``pytest.skip``. When a
``javac`` is found but ``original/java/build.sh`` fails, it raises :class:`JavaBuildError`, which is
never turned into a skip: a compile error with a JDK present is a defect of the repository. Java is located through the ``JAVA``
environment variable (path to a ``java`` binary), then ``JAVA_HOME``, then ``PATH``; ``javac`` (only
needed when ``original/java/classes`` is missing or stale) through ``JAVAC``, the directory of the
chosen ``java``, ``JAVA_HOME``, then ``PATH``.

Command line (debugging, and the Java reproduction commands of docs/notes/)::

    python3 tests/java_bridge.py request.json             # prints the record
    python3 tests/java_bridge.py --brief GOLDEN.json      # replays a golden's request, one line per leg
    echo '{"variant": ...}' | python3 tests/java_bridge.py --brief -
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

REPO = Path(__file__).resolve().parent.parent
JAVA_DIR = REPO / "original" / "java"
CLASSES = JAVA_DIR / "classes"
BUILD_SH = JAVA_DIR / "build.sh"
SOURCE_DIRS = [JAVA_DIR / "src", JAVA_DIR / "stubs", JAVA_DIR / "harness" / "src"]

#: Reference JVM flags: every identity hash is 1 (deterministic HashSet<Vertex> order), headless
#: AWT, and the opens needed to reseed the java.util.Random behind Math.random() by reflection.
REFERENCE_FLAGS: List[str] = [
    "-XX:+UnlockExperimentalVMOptions",
    "-XX:hashCode=2",
    "-Djava.awt.headless=true",
    "--add-opens", "java.base/java.lang=ALL-UNNAMED",
    "--add-opens", "java.base/java.util=ALL-UNNAMED",
]

Request = Dict[str, Any]
Record = Dict[str, Any]


class JavaUnavailable(RuntimeError):
    """No usable JDK (no java, or no javac when the classes must be built): live tests are skipped."""


class JavaBuildError(RuntimeError):
    """A javac was found but ``original/java/build.sh`` failed: live tests fail (never skipped)."""


class JavaHarnessError(RuntimeError):
    """The Java harness rejected the request or crashed (exit status != 0)."""


def _executable(path: Optional[str]) -> Optional[str]:
    if path and os.path.isfile(path) and os.access(path, os.X_OK):
        return path
    return None


def find_java() -> str:
    """Path of the ``java`` binary to use, or raise :class:`JavaUnavailable`."""
    candidates = [os.environ.get("JAVA")]
    home = os.environ.get("JAVA_HOME")
    if home:
        candidates.append(os.path.join(home, "bin", "java"))
    candidates.append(shutil.which("java"))
    for c in candidates:
        exe = _executable(c)
        if exe:
            return exe
    raise JavaUnavailable("no java found (set JAVA or JAVA_HOME, or put java on PATH)")


def find_javac(java: Optional[str] = None) -> Optional[str]:
    """Path of ``javac`` (for building the classes), or None."""
    candidates = [os.environ.get("JAVAC")]
    if java:
        candidates.append(os.path.join(os.path.dirname(java), "javac"))
    home = os.environ.get("JAVA_HOME")
    if home:
        candidates.append(os.path.join(home, "bin", "javac"))
    candidates.append(shutil.which("javac"))
    for c in candidates:
        exe = _executable(c)
        if exe:
            return exe
    return None


def java_version(java: Optional[str] = None) -> str:
    """The ``java.version`` string of the JVM (e.g. ``17.0.20.1``)."""
    java = java or find_java()
    out = subprocess.run([java, "-XshowSettings:properties", "-version"], capture_output=True,
                         text=True, timeout=60)
    for line in (out.stderr + out.stdout).splitlines():
        line = line.strip()
        if line.startswith("java.version ="):
            return line.split("=", 1)[1].strip()
    raise JavaUnavailable(f"cannot determine the version of {java}")


def is_reference_jvm(java: Optional[str] = None) -> bool:
    """True for JDK 17, the JDK the goldens were recorded with (docs/DESIGN.md section 6)."""
    v = java_version(java)
    return v == "17" or v.startswith("17.")


def _stale() -> bool:
    marker = CLASSES / "harness" / "Live.class"
    if not marker.is_file():
        return True
    built = marker.stat().st_mtime
    for d in SOURCE_DIRS:
        for src in d.rglob("*.java"):
            if src.stat().st_mtime > built:
                return True
    return False


def ensure_built(java: Optional[str] = None, force: bool = False) -> None:
    """Run original/java/build.sh if the classes are missing or older than a source file.

    Raises :class:`JavaUnavailable` without java/javac and :class:`JavaBuildError` when the build
    itself fails (build.sh leaves an existing ``classes/`` untouched in that case)."""
    if not force and not _stale():
        return
    java = java or find_java()
    javac = find_javac(java)
    if javac is None:
        raise JavaUnavailable("original/java/classes is missing or stale and no javac was found "
                              "(set JAVAC or JAVA_HOME)")
    env = dict(os.environ, JAVAC=javac)
    proc = subprocess.run(["bash", str(BUILD_SH)], capture_output=True, text=True, env=env, timeout=600)
    if proc.returncode != 0:
        raise JavaBuildError(f"original/java/build.sh failed (javac {javac}):\n{proc.stderr}")


def run_live(request: Union[Request, List[Request]], timeout: float = 1800.0,
             java: Optional[str] = None) -> Union[Record, List[Record]]:
    """Run one request (dict) or a batch (list, one JVM for all) through ``harness.Live``.

    Returns the parsed record(s). Raises :class:`JavaUnavailable` without a JDK, :class:`JavaBuildError`
    when the classes cannot be compiled, and
    :class:`JavaHarnessError` if the harness rejects the request. An exception thrown by the
    ORIGINAL code is not an error: it is part of the record (``record["exception"]``).
    """
    java = java or find_java()
    ensure_built(java)
    cmd = [java, *REFERENCE_FLAGS, "-cp", str(CLASSES), "harness.Live"]
    proc = subprocess.run(cmd, input=json.dumps(request), capture_output=True, text=True,
                          timeout=timeout)
    if proc.returncode != 0:
        raise JavaHarnessError(f"harness.Live exited with {proc.returncode}:\n{proc.stderr}")
    return json.loads(proc.stdout)


def live_or_skip(request: Union[Request, List[Request]], **kwargs: Any) -> Union[Record, List[Record]]:
    """:func:`run_live`, but ``pytest.skip`` when no JDK is available. A failed build
    (:class:`JavaBuildError`) or a harness error propagates and fails the test."""
    try:
        return run_live(request, **kwargs)
    except JavaUnavailable as e:
        import pytest

        pytest.skip(f"live Java differential test skipped: {e}")
        raise  # unreachable; keeps type checkers happy


def brief(rec: Record) -> str:
    """One line per leg: termination, number of states, collisions, exception (class, phase,
    step, top frame) -- what the reproduction commands in docs/notes/ print."""
    lines = []
    for leg in rec.get("legs", []):
        m = leg.get("metrics") or {}
        e = leg.get("exception")
        parts = ["%s:" % leg.get("name")]
        if "steps" in leg:
            parts.append("terminated=%s states=%d makespan=%s fcs_moves=%s meets=%s head_on=%s"
                         % (m.get("terminated"), len(leg["steps"]), m.get("makespan"), m.get("fcs_moves"),
                            leg["checks"]["meets"], leg["checks"]["head_on"]))
        if e is not None:
            parts.append("exception=%s phase=%s step=%s at=%s"
                         % (e["class"], e["phase"], e["step"], e["at"][0] if e["at"] else "?"))
        lines.append(" ".join(parts))
    return "\n".join(lines)


def main(argv: List[str]) -> int:
    args = [a for a in argv[1:] if a != "--brief"]
    if len(args) != 1:
        print("usage: python3 tests/java_bridge.py [--brief] REQUEST.json|GOLDEN.json|-", file=sys.stderr)
        return 2
    if args[0] == "-":
        req = json.load(sys.stdin)
    else:
        with open(args[0], encoding="utf-8") as f:
            req = json.load(f)
    if isinstance(req, dict) and "request" in req and "legs" in req:
        req = req["request"]  # a golden record: replay its request
    try:
        rec = run_live(req)
    except JavaUnavailable as e:
        print(f"java_bridge: {e}", file=sys.stderr)
        return 3
    if "--brief" in argv:
        print(brief(rec) if isinstance(rec, dict) else "\n".join(brief(r) for r in rec))
    else:
        json.dump(rec, sys.stdout, indent=1)
        sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
