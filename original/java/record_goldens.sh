#!/usr/bin/env bash
# Regenerate every golden fixture (tests/fixtures/golden/*.json) from the ORIGINAL Java code
# under the reference configuration (docs/DESIGN.md section 6).
#
#   original/java/record_goldens.sh                 # rebuild, regenerate scenarios.json, record all
#   original/java/record_goldens.sh --check         # compare with the committed goldens instead
#   original/java/record_goldens.sh --only REGEX    # record a subset (INDEX.json is left alone)
#   JOBS=4 original/java/record_goldens.sh          # number of parallel JVMs (default: CPUs, max 8)
#
# java is taken from $JAVA, else $JAVA_HOME/bin/java, else PATH. The reference is JDK 17; another
# JDK runs, but its HashMap/identity-hash behaviour may differ and meta.reference_jvm is false.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
OUT="$REPO/tests/fixtures/golden"

if [ -n "${JAVA:-}" ]; then
    JAVA_BIN="$JAVA"
elif [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/java" ]; then
    JAVA_BIN="$JAVA_HOME/bin/java"
elif command -v java >/dev/null 2>&1; then
    JAVA_BIN="$(command -v java)"
else
    echo "record_goldens.sh: no java found (set JAVA or JAVA_HOME, or put java on PATH)" >&2
    exit 2
fi
# Use the javac next to that java unless JAVAC is set.
if [ -z "${JAVAC:-}" ] && [ -x "$(dirname "$JAVA_BIN")/javac" ]; then
    export JAVAC="$(dirname "$JAVA_BIN")/javac"
fi

"$HERE/build.sh"
python3 "$HERE/harness/make_scenarios.py" >&2

# Reference JVM flags: constant identity hash (=1) for every object, headless AWT, and the opens
# needed to reseed the java.util.Random behind Math.random() by reflection.
CMD=("$JAVA_BIN" -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 -Djava.awt.headless=true
     --add-opens java.base/java.lang=ALL-UNNAMED --add-opens java.base/java.util=ALL-UNNAMED
     -cp "$HERE/classes" harness.RecordGoldens
     --scenarios "$HERE/harness/scenarios.json" --out "$OUT")

# Scenarios are independent (every identity hash is 1, Math.random() is reseeded per scenario), so
# they can be recorded by several JVMs in parallel; the output does not depend on JOBS.
JOBS="${JOBS:-$( (nproc 2>/dev/null || echo 1) )}"
[ "$JOBS" -gt 8 ] && JOBS=8
[ "$JOBS" -lt 1 ] && JOBS=1
pids=()
for k in $(seq 0 $((JOBS - 1))); do
    "${CMD[@]}" --shard "$k/$JOBS" "$@" &
    pids+=($!)
done
fail=0
for p in "${pids[@]}"; do wait "$p" || fail=1; done

ONLY=0; CHECK=()
for a in "$@"; do
    [ "$a" = "--only" ] && ONLY=1
    [ "$a" = "--check" ] && CHECK=(--check)
done
if [ "$ONLY" -eq 0 ] && [ "$fail" -eq 0 ]; then
    "${CMD[@]}" --index-only ${CHECK[@]+"${CHECK[@]}"} || fail=1
fi
exit "$fail"
