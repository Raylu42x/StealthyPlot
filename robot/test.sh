#!/bin/sh
# Compiles the robot core and runs its laptop tests. Needs a JDK 17 or newer.
# "robot/test.sh bench" measures how much work it does instead.
set -e
cd "$(dirname "$0")"
JDK="${JDK:-$HOME/wpilib/2026/jdk}"
BIN="$JDK/bin/"; [ -x "${BIN}javac" ] || BIN=""
OUT="$(mktemp -d)"; trap 'rm -rf "$OUT"' EXIT
"${BIN}javac" -Xlint:all -Werror -d "$OUT" library/core/*.java test/*.java
if [ "$1" = bench ]; then
  echo "Normal:"; "${BIN}java" -cp "$OUT" Bench test/golden.json
  echo "With Java's compiler switched off, as a stand-in for a much slower computer:"; "${BIN}java" -Xint -cp "$OUT" Bench test/golden.json
else
  "${BIN}java" -cp "$OUT" CoreTest test/golden.json
fi
