#!/bin/bash
# Vivado Simulator 2024.1 on the release bench (tb/tb_release.sv) and the flag test (N = 768).
#   run_xsim.sh [build ...]    build = <perf|res>_<N>_<NSETS>, default: the list below
# Runs per build: single (24 jobs, isolated latency), stress (24 jobs with gaps,
# stalls, mode changes, 3 resets), corrupt (one golden word flipped, must fail), tput_ntt / tput_intt (128 jobs,
# cycles from output 8 to output 128). The 864 and 1152 builds skip the throughput runs.
# Staged under C:\temp\fusentt_xsim (cmd.exe will not cd into a WSL path). Summary in results/xsim_summary.txt.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/.." && pwd)
out="$pkg/results"
logs="$out/xsim"
stage=/mnt/c/temp/fusentt_xsim
winstage='C:\temp\fusentt_xsim'
win='C:\Xilinx\Vivado\2024.1\bin'
perf_srcs='lee_unified_but.sv lee_ntt_core.sv ntt_fast_but.sv intt_fast_but.sv fast_but_dual.sv r6_unit.sv dec_secondary_twiddles.sv r8_schedule.sv ntru768_fused_core.sv ntruplus_scheduled_core.sv FuseNTT_top.sv'
res_srcs='lee_unified_but.sv lee_ntt_core.sv ntt_fast_but.sv intt_fast_but.sv fast_but_dual.sv r6_unit.sv r6_core.sv FuseNTT_res_top.sv'
builds=("$@")
[ ${#builds[@]} -eq 0 ] && builds=(perf_768_3 perf_768_2 perf_864_2 perf_864_3 perf_1152_2 perf_1152_3 res_768_2 res_768_3)
mkdir -p "$logs"
sum="$out/xsim_summary.txt"
[ -f "$sum" ] || echo "xsim 2024.1; perf = ntt_core_v3 files + FuseNTT_top; res = r6_core + FuseNTT_res_top" > "$sum"

bat() { local dest=$1; shift; printf '%s\r\n' "$@" > "$dest"; }

for b in "${builds[@]}"; do
	IFS=_ read -r var n s <<< "$b"
	d="$stage/$b"
	wd="$winstage\\$b"
	rm -rf "$d"
	bash "$here/stage.sh" "$d" "$var" "$n"
	srcs=$perf_srcs; top=FuseNTT_top
	[ "$var" = res ] && { srcs=$res_srcs; top=FuseNTT_res_top; }
	tbs="tb_release.sv"; [ "$n" = 768 ] && tbs="tb_release.sv tb_flag.sv"
	flag_elab="exit /b 0"
	[ "$n" = 768 ] && flag_elab="call $win\\xelab.bat tb_flag -generic_top \"NSETS=$s\" -s flag_sim -debug off > elab_flag.log 2>&1"
	bat "$d/compile.bat" "@echo off" "cd /d $wd" \
		"call $win\\xvlog.bat -sv $srcs $tbs > compile.log 2>&1" \
		"if errorlevel 1 exit /b 1" \
		"call $win\\xelab.bat tb_release -generic_top \"N=$n\" -generic_top \"NSETS=$s\" -s rel_sim -debug off > elab.log 2>&1" \
		"if errorlevel 1 exit /b 2" \
		"$flag_elab"
	bat "$d/run.bat" "@echo off" "cd /d $wd" "call $win\\xsim.bat %*" "exit /b %ERRORLEVEL%"
	(cd /mnt/c/temp && cmd.exe /c "cd /d $wd && compile.bat" < /dev/null) > /dev/null 2>&1 || {
		echo "compile failed, $b" >&2; tail -20 "$d"/compile.log "$d"/elab*.log >&2; exit 1; }
	cases="single stress corrupt tput_ntt tput_intt"
	[ "$n" != 768 ] && cases="single stress corrupt"
	for c in $cases; do
		case $c in
		single) a='-testplusarg "SINGLE"' ;;
		stress) a='-testplusarg "STRESS"' ;;
		corrupt) a='-testplusarg "CORRUPT"' ;;
		tput_ntt) a='-testplusarg "TPUT" -testplusarg "MODE=1"' ;;
		tput_intt) a='-testplusarg "TPUT" -testplusarg "MODE=0"' ;;
		esac
		log="$logs/${b}_$c.log"
		(cd /mnt/c/temp && cmd.exe /c "cd /d $wd && run.bat rel_sim -R $a" < /dev/null) > "$log" 2>&1 || true
		if [ "$c" = corrupt ]; then
			grep -q E_COEFF "$log" && ! grep -q RELEASE_PASS "$log" || { echo "$b corrupt: not caught" >&2; exit 1; }
			grep -m1 E_COEFF "$log" | tr -d '\r' | sed "s/^.*E_COEFF/$b corrupt: rejected E_COEFF/" | tee -a "$sum"
		else
			grep -q RELEASE_PASS "$log" && ! grep -q -E "Fatal|E_(COEFF|STALL|ORDER|RESET|COVERAGE|TIMEOUT)" "$log" || { echo "$b $c failed" >&2; tail -20 "$log" >&2; exit 1; }
			grep -E "^(ISOLATED|TPUT |RESET_PASS|RELEASE_PASS)" "$log" | tr -d '\r' | sed "s/^/$b $c: /" | tee -a "$sum"
		fi
	done
	if [ "$n" = 768 ]; then
		log="$logs/${b}_flag.log"
		(cd /mnt/c/temp && cmd.exe /c "cd /d $wd && run.bat flag_sim -R" < /dev/null) > "$log" 2>&1 || true
		grep -q FLAG_PASS "$log" && ! grep -q -E "Fatal|FLAG_MISMATCH" "$log" || { echo "$b flag failed" >&2; tail -20 "$log" >&2; exit 1; }
		grep FLAG_PASS "$log" | tr -d '\r' | sed "s/^/$b flag: /" | tee -a "$sum"
	fi
done
echo "XSIM_DONE ${builds[*]}" | tee -a "$sum"
