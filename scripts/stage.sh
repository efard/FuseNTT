#!/bin/bash
# Stage the sources for one build.
#   stage.sh <dest> <perf|res> <N>
# perf: rtl/performance (ntt_core_v3 files plus FuseNTT_top.sv).
# res:  rtl/resource (radix-6 core r6_core.sv plus FuseNTT_res_top.sv); N = 768 only.
# The release bench (tb/tb_release.sv, unchanged) binds the dut by name with (.*). Its staged copy
#   instantiates the FuseNTT top and declares the flag; nothing else in it changes.
set -euo pipefail

dest=$1
var=$2
n=$3
here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/.." && pwd)
ref="$pkg"

mkdir -p "$dest"
case "$var" in
perf) top=FuseNTT_top ;;
res)  top=FuseNTT_res_top ;;
*)    echo "variant must be perf or res" >&2; exit 1 ;;
esac
[ "$var" = res ] && [ "$n" != 768 ] && { echo "res is N = 768 only" >&2; exit 1; }
cp "$pkg/rtl/$( [ $var = perf ] && echo performance || echo resource )/"* "$dest/"
cp "$pkg/tb/tb_release.sv" "$pkg/tb/tb_flag.sv" "$dest/"
cp "$ref/tests/vectors/$n/vectors_in.mem" "$ref/tests/vectors/$n/vectors_out.mem" "$dest/"
sed -i "s/^    ntt_core_v3 #(.N(N),.NSETS(NSETS)) dut (.\*);/    logic o_out_of_range_inputs;\n    $top #(.N(N),.NSETS(NSETS)) dut (.*);/" "$dest/tb_release.sv"
grep -q "$top #(.N(N),.NSETS(NSETS)) dut" "$dest/tb_release.sv"
sed -i "s/FuseNTT_DUT/$top/" "$dest/tb_flag.sv"
