#!/bin/bash
# One out-of-context place and route, Vivado 2024.1 (Windows, C:\Xilinx\Vivado\2024.1).
#   run_impl.sh <part> <ptag> <design> <period_ns>      e.g. run_impl.sh xczu4ev-sfvc784-1-e zu4 perf3 3.40
# design: perf2, perf3, res2, res3, lee (see impl.tcl). Reports in results/impl/<ptag>_<design>_<period>/.
set -euo pipefail

part=$1
ptag=$2
design=$3
period=$4
here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/.." && pwd)
name="${ptag}_${design}_${period}"
stage="/mnt/c/temp/fusentt_impl/$name"
winstage="C:\\temp\\fusentt_impl\\$name"
win='C:\Xilinx\Vivado\2024.1\bin'
res="$pkg/results/impl/$name"

rm -rf "$stage"
if [ "$design" = lee ]; then
	mkdir -p "$stage/src"
	cp "$pkg/rtl/baseline/"* "$stage/src/"
else
	bash "$here/stage.sh" "$stage/src" "${design%%[0-9]*}" 768
	rm -f "$stage/src/"*.mem "$stage/src/tb_"*.sv
fi
cp "$here/impl.tcl" "$stage/"
printf '%s\r\n' "@echo off" "cd /d $winstage" \
	"call $win\\vivado.bat -mode batch -nojournal -nolog -source impl.tcl -tclargs src $design out $part $period > impl.log 2>&1" \
	"exit /b %ERRORLEVEL%" > "$stage/run.bat"
# Vivado on Windows sometimes fails to read its own temporary files; up to 4 attempts
for try in 1 2 3 4; do
	rm -f "$stage/out/summary.txt"
	(cd /mnt/c/temp && cmd.exe /c "cd /d $winstage && run.bat" < /dev/null) > /dev/null 2>&1 || true
	[ -f "$stage/out/summary.txt" ] && break
	echo "retry $try $name" >&2
	sleep 20
done
[ -f "$stage/out/summary.txt" ] || { tail -30 "$stage/impl.log" >&2; exit 1; }
mkdir -p "$res"
cp "$stage/out/"*.txt "$stage/out/"*.rpt "$res/"
grep -E "^(ERROR|CRITICAL WARNING)" "$stage/impl.log" > "$res/messages.txt" || true
tr -d '\r' < "$res/summary.txt"
rm -rf "$stage"
