#!/usr/bin/env bash
# Build and run the host-side simulation tests. Usage: tests/sim/run.sh
# Exit code is non-zero if any test of the CURRENT code fails (baseline is informational).
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
out="$here/build"
mkdir -p "$out"
CXX="${CXX:-clang++}"
FLAGS=(-std=c++20 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function)

# Mock main.h/api.h must come before anything else: include/ is deliberately NOT on the path.
echo "== building current src/"
"$CXX" "${FLAGS[@]}" -I"$here/mock" -I"$here" -I"$root/headers" \
	"$root/src/drivetrain.cpp" "$root/src/intake.cpp" "$root/src/auton.cpp" "$root/src/globals.cpp" "$root/src/motor_temp.cpp" \
	"$here/sim.cpp" "$here/test_main.cpp" -o "$out/sim_tests" || exit 2

echo "== building baseline ($(cat "$here/baseline/SNAPSHOT_REF" 2>/dev/null || echo '?'))"
baseline_ok=1
"$CXX" "${FLAGS[@]}" -I"$here/mock" -I"$here/baseline" -I"$here/baseline/headers" -I"$here" \
	"$here/baseline/src/drivetrain.cpp" "$here/baseline/src/intake.cpp" "$here/baseline/src/globals.cpp" \
	"$here/sim.cpp" "$here/baseline/test_baseline.cpp" -o "$out/sim_baseline" || baseline_ok=0

echo
"$out/sim_tests" | tee "$out/current.log"
status=${PIPESTATUS[0]}

if [[ $baseline_ok == 1 ]]; then
	echo
	"$out/sim_baseline" | tee "$out/baseline.log" >/dev/null
	grep -E '^\s+\[(PASS|WARN)\]' "$out/baseline.log" | sed 's/^/  baseline:/'
	echo
	echo "== auton time, old (main) vs new (current src), simulated ms"
	printf '%-22s %8s %8s %8s\n' routine old new delta
	# new index -> old (main) index for the same routine; mirrored "L" variants
	# are compared against the old routine they mirror.
	names=("0 Safe Pre R" "1 Safe Pre L" "2 Quad+Tgl R" "3 Quad+Tgl L" "4 AWP 2Goal R" "5 AWP 2Goal L" "6 Skills 60s" "7 Do Nothing")
	old_of=(0 0 1 2 3 3 4 5)
	for i in 0 1 2 3 4 5 6 7; do
		oi=${old_of[$i]}
		o=$(awk -v i=$oi '$1=="TIMING" && $2=="old" && $3==i {print $4}' "$out/baseline.log")
		n=$(awk -v i=$i '$1=="TIMING" && $2=="new" && $3==i {print $4}' "$out/current.log")
		if [[ -n "$o" && -n "$n" ]]; then d=$((n - o)); else d="-"; fi
		printf '%-22s %8s %8s %8s\n' "${names[$i]}" "${o:--}" "${n:--}" "$d"
	done
else
	echo "(baseline failed to build; comparison skipped)"
fi
exit $status
