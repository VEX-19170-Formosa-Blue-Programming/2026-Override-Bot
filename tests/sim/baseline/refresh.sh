#!/usr/bin/env bash
# Re-snapshot the ORIGINAL code (branch `main` by default) into this folder.
# Usage: tests/sim/baseline/refresh.sh [git-ref]
set -euo pipefail
ref="${1:-main}"
here="$(cd "$(dirname "$0")" && pwd)"
root="$(git -C "$here" rev-parse --show-toplevel)"
mkdir -p "$here/src" "$here/headers"
for f in src/drivetrain.cpp src/intake.cpp src/globals.cpp src/main.cpp \
         headers/drivetrain.h headers/globals.h headers/intake.h; do
	git -C "$root" show "$ref:$f" > "$here/$f"
done
# The routines live in main.cpp's anonymous namespace; pull that block out so the
# harness can call them without initialize()/opcontrol().
sed -n '/^namespace {/,/^}  \/\/ namespace$/p' "$here/src/main.cpp" > "$here/main_routines.inc"
git -C "$root" rev-parse --short "$ref" > "$here/SNAPSHOT_REF"
echo "baseline snapshot of $ref ($(cat "$here/SNAPSHOT_REF")) written to $here"
