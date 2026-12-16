# Out-of-context synthesis, place and route of one build.
#   vivado -mode batch -source impl.tcl -tclargs <src_dir> <design> <out_dir> <part> <period_ns>
# design: perf<NSETS> = FuseNTT_top, res<NSETS> = FuseNTT_res_top (N = 768, NSETS = 2 / 3),
#   lee = lee_ntt_core from rtl/baseline, the rebuild of Lee et al. used as the baseline (bare core, 12-bit host port).
lassign $argv src design out part period
set_param general.maxThreads 1
set_param synth.maxThreads 1
file mkdir $out
if {$design eq "lee"} {
    set files {lee_unified_but.sv lee_ntt_core.sv}
    set top lee_ntt_core
    set clk clk
    set generics {}
} elseif {[regexp {^(perf|res)([23])$} $design -> var sets]} {
    if {$var eq "perf"} {
        set files {lee_unified_but.sv lee_ntt_core.sv ntt_fast_but.sv intt_fast_but.sv fast_but_dual.sv r6_unit.sv \
                   dec_secondary_twiddles.sv r8_schedule.sv ntru768_fused_core.sv ntruplus_scheduled_core.sv FuseNTT_top.sv}
        set top FuseNTT_top
    } else {
        set files {lee_unified_but.sv lee_ntt_core.sv ntt_fast_but.sv intt_fast_but.sv fast_but_dual.sv r6_unit.sv r6_core.sv \
                   FuseNTT_res_top.sv}
        set top FuseNTT_res_top
    }
    set clk i_clk
    set generics [list -generic N=768 -generic NSETS=$sets]
} else {
    error "unknown design $design"
}
set core {}
foreach f $files { lappend core $src/$f }
read_verilog -sv $core
set_property include_dirs $src [current_fileset]
synth_design -part $part -mode out_of_context -include_dirs $src -top $top {*}$generics
create_clock -name clk -period $period [get_ports $clk]
opt_design
place_design
route_design
report_utilization -file $out/utilization.rpt
report_utilization -hierarchical -file $out/utilization_hier.rpt
report_timing_summary -file $out/timing.rpt
set ps [get_timing_paths -max_paths 1 -setup]
set ph [get_timing_paths -max_paths 1 -hold]
set wns [get_property SLACK $ps]
set whs [get_property SLACK $ph]
set fh [open $out/summary.txt w]
puts $fh "design=$design part=$part period_ns=$period wns_ns=$wns whs_ns=$whs fmax_mhz=[format %.1f [expr {1000.0/($period-$wns)}]] levels=[get_property LOGIC_LEVELS $ps] start=[get_property STARTPOINT_PIN $ps] end=[get_property ENDPOINT_PIN $ps]"
close $fh
