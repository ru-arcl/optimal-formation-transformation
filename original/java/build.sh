#!/usr/bin/env bash
# Build the original Java sources (src/, verbatim), the reconstructed stubs (stubs/) and the
# golden recorder (harness/src/) into original/java/classes.
#
# javac is taken from $JAVAC, else $JAVA_HOME/bin/javac, else the first javac on PATH.
# The reference configuration is JDK 17 (docs/DESIGN.md section 6); the sources are compiled
# with --release 8 so that any JDK >= 9 can build them (JDK 8 itself gets -source/-target 8).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$HERE/classes"

if [ -n "${JAVAC:-}" ]; then
    JAVAC_BIN="$JAVAC"
elif [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/javac" ]; then
    JAVAC_BIN="$JAVA_HOME/bin/javac"
elif command -v javac >/dev/null 2>&1; then
    JAVAC_BIN="$(command -v javac)"
else
    echo "build.sh: no javac found (set JAVAC or JAVA_HOME, or put javac on PATH)" >&2
    exit 2
fi

# --release exists from JDK 9 on.
if "$JAVAC_BIN" --help 2>&1 | grep -q -- '--release'; then
    RELEASE=(--release 8)
else
    RELEASE=(-source 8 -target 8)
fi

# Compile into a scratch directory (original/java/build/, git-ignored) and replace classes/ only
# on success, so a failed build never destroys a working classes/ directory.
NEW="$HERE/build/classes"
rm -rf "$NEW"
mkdir -p "$NEW"
LIST="$(mktemp)"
trap 'rm -f "$LIST"' EXIT
# src/ is laid out by package, but every file is listed explicitly so that the build does not
# depend on -sourcepath resolution order. harness/src/ contains the recorder (package harness)
# plus small same-package helpers that need package-private access to the original classes.
find "$HERE/src" "$HERE/stubs" "$HERE/harness/src" -name '*.java' | LC_ALL=C sort > "$LIST"

echo "build.sh: $("$JAVAC_BIN" -version 2>&1), ${RELEASE[*]}, $(wc -l < "$LIST") source files" >&2
LOG="$(mktemp)"
trap 'rm -f "$LIST" "$LOG"' EXIT
set +e
"$JAVAC_BIN" "${RELEASE[@]}" -encoding US-ASCII -nowarn -Xlint:none -Xmaxerrs 500 \
    -d "$NEW" @"$LIST" > "$LOG" 2>&1
rc=$?
set -e
grep -v -e '^Note: ' -e 'warning: \[options\]' -e '^1 warning$' "$LOG" >&2 || true
if [ "$rc" -ne 0 ]; then
    rm -rf "$NEW"
    rmdir "$HERE/build" 2>/dev/null || true
    echo "build.sh: compilation failed (javac exit $rc); $OUT left unchanged" >&2
    exit 1
fi
rm -rf "$OUT"
mv "$NEW" "$OUT"
rmdir "$HERE/build" 2>/dev/null || true
echo "build.sh: OK -> $OUT ($(find "$OUT" -name '*.class' | wc -l) class files)" >&2
