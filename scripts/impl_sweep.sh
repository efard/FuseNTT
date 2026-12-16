#!/bin/bash
# Find the tightest clock a design closes at, on a 0.05 ns grid.
#   impl_sweep.sh <part> <ptag> <design> [first_period]
# Run 1 is at the first period given (default 5.0 ns). Each next run is at the slack-based period of the
# last one, 1000 / Fmax = period - WNS, rounded up to 0.05 ns, until that period is already known to meet
# (or at most 6 runs). "Met" means routed setup WNS >= 0 and hold WHS >= 0. A period that already has a result
# under results/impl/ is not routed again (delete the folder to force a new run).
set -euo pipefail

part=$1
ptag=$2
design=$3
p=${4:-5.00}
here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/.." && pwd)
best=""
for run in 1 2 3 4 5 6; do
	prev="$pkg/results/impl/${ptag}_${design}_${p}/summary.txt"
	if [ -f "$prev" ]; then
		s=$(tr -d '\r' < "$prev")
	else
		s=$(bash "$here/run_impl.sh" "$part" "$ptag" "$design" "$p" | tail -1)
	fi
	echo "$s"
	wns=$(sed -E 's/.*wns_ns=([-0-9.]+).*/\1/' <<< "$s")
	whs=$(sed -E 's/.*whs_ns=([-0-9.]+).*/\1/' <<< "$s")
	met=$(python3 -I -c "print(int(float('$wns')>=0 and float('$whs')>=0))")
	if [ "$met" = 1 ] && { [ -z "$best" ] || python3 -I -c "import sys; sys.exit(not $p < $best)"; }; then best=$p; fi
	next=$(python3 -I -c "import math; print('%.2f' % (math.ceil(round(($p - ($wns)) / 0.05, 6)) * 0.05))")
	# stop once the next step would not beat the tightest period known to meet
	if [ -n "$best" ] && python3 -I -c "import sys; sys.exit(not $next >= $best)"; then break; fi
	[ "$next" = "$p" ] && break
	p=$next
done
echo "SWEEP $ptag $design best_met_period_ns=${best:-none}"
