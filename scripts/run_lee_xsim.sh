#!/bin/bash
# Vivado Simulator 2024.1 on the Lee et al. rebuild (rtl/baseline) with tb/tb_lee_ntt_core.sv: 8 NTT and 8 INTT
# vectors from the unmodified NTRU+768 C reference (tests/lee), every coefficient compared, core cycles reported,
# then one run with a flipped golden word that must fail. Summary in results/lee_xsim.txt.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/.." && pwd)
stage=/mnt/c/temp/fusentt_xsim/lee
winstage='C:\temp\fusentt_xsim\lee'
win='C:\Xilinx\Vivado\2024.1\bin'
out="$pkg/results/lee_xsim.txt"

rm -rf "$stage"
mkdir -p "$stage"
cp "$pkg/rtl/baseline/"* "$pkg/tb/tb_lee_ntt_core.sv" "$pkg/tests/lee/"*.mem "$stage/"
printf '%s\r\n' "@echo off" "cd /d $winstage" \
	"call $win\\xvlog.bat -sv lee_unified_but.sv lee_ntt_core.sv tb_lee_ntt_core.sv > compile.log 2>&1" \
	"if errorlevel 1 exit /b 1" \
	"call $win\\xelab.bat tb_lee_ntt_core -s tb -debug off > elab.log 2>&1" \
	"if errorlevel 1 exit /b 2" \
	"call $win\\xsim.bat tb -R -testplusarg \"VEC=.\" -testplusarg \"NVEC=8\" > sim.log 2>&1" \
	"call $win\\xsim.bat tb -R -testplusarg \"VEC=.\" -testplusarg \"NVEC=1\" -testplusarg INJECT_ERROR > sim_negative.log 2>&1" \
	"exit /b 0" > "$stage/run.bat"
(cd /mnt/c/temp && cmd.exe /c "cd /d $winstage && run.bat" < /dev/null) > /dev/null 2>&1 || {
	echo "lee compile failed" >&2; tail -20 "$stage"/compile.log "$stage"/elab.log >&2; exit 1; }
grep -q LEE_CORE_PASS "$stage/sim.log" && ! grep -q '^ERROR' "$stage/sim.log" || { tail -20 "$stage/sim.log" >&2; exit 1; }
grep -q LEE_CORE_FAIL "$stage/sim_negative.log" || { echo "negative test did not fail" >&2; exit 1; }
{
	echo "xsim 2024.1; lee_ntt_core (rtl/baseline) with tb/tb_lee_ntt_core.sv, vectors tests/lee"
	grep -E '^LEE_CORE' "$stage/sim.log" | tr -d '\r'
	echo "negative: $(grep -m1 -E '^ERROR' "$stage/sim_negative.log" | tr -d '\r'), $(grep LEE_CORE_FAIL "$stage/sim_negative.log" | tr -d '\r')"
} | tee "$out"
