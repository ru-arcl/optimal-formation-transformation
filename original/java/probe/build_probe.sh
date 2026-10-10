#!/usr/bin/env bash
# Build the Java probes used to validate optimal_formation/_java.py, graph.py, bfs.py, matching.py.
#
#   original/java/probe/build_probe.sh
#
# javac: $JAVAC, else $JAVA_HOME/bin/javac, else javac on PATH (JDK 17 = reference configuration).
# OrderProbe needs only the JDK. MatcherProbe and GraphProbe need the compiled original code and
# stubs (original/java/build.sh): set ORIGINAL_CLASSES to that class directory
# (default: original/java/classes).
# Output: $PROBE_OUT (default original/java/probe/build/; OrderProbe always; the others when ORIGINAL_CLASSES exists).
#
# Run with the reference JVM flags, e.g.
#   java -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 \
#        --add-opens java.base/java.util=ALL-UNNAMED --add-opens java.base/java.lang=ALL-UNNAMED \
#        -cp original/java/probe/build OrderProbe orders < sequences.json
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -n "${JAVAC:-}" ]; then :
elif [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/javac" ]; then JAVAC="$JAVA_HOME/bin/javac"
else JAVAC="javac"; fi
ORIG="${ORIGINAL_CLASSES:-$HERE/../classes}"
OUT="${PROBE_OUT:-$HERE/build}"
rm -rf "$OUT"
mkdir -p "$OUT"
"$JAVAC" -encoding UTF-8 -nowarn -d "$OUT" "$HERE/OrderProbe.java"
echo "built OrderProbe -> $OUT"
if [ -d "$ORIG" ]; then
    "$JAVAC" -encoding UTF-8 -nowarn -cp "$ORIG" -d "$OUT" "$HERE/MatcherProbe.java" "$HERE/GraphProbe.java"
    echo "built MatcherProbe, GraphProbe (against $ORIG) -> $OUT"
else
    echo "ORIGINAL_CLASSES ($ORIG) not found: MatcherProbe/GraphProbe skipped" >&2
fi
