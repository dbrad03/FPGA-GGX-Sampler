# Measure ONE module out of context: OOC synth + opt/place/route at 5 ns.
#
#   vivado -mode batch -source sim/ooc_module.tcl -tclargs <top> [directives...]
#
# Every other Tcl in this directory hardcodes `axis_ggx_control`, because until
# now the only thing worth measuring was the whole Lane. The one per-module
# measurement this project ever did -- the CORDIC block, 2026-07-27 -- was an
# ad-hoc script in /tmp that is gone; the numbers in sim/cordic_util.rpt survive
# with no reproducible way to regenerate them. This file is that script, kept.
#
# WHAT AN OOC NUMBER IS, AND IS NOT
#
# It SIZES a block: DSP, LUT, FF, BRAM and CARRY4 out of here are what the block
# costs, and that is what docs/BVH_SCOPING.md §2's estimated table needs.
#
# It does NOT say the block closes. The same RTL in this project measured -0.097
# ns out of context and -2.083 ns in context; the Oct32 encoder synthesized
# standalone at -0.282, was integrated on that basis, and post-route in context
# was -2.154 and the design's worst path. An OOC WNS is an upper bound on
# nothing. Quote it as a size, and say which it is every time.
#
# Post-route, never post-synth: OOC *synth* timing is optimistic on this design
# by margins that have repeatedly reversed a decision. And no phys_opt_design --
# every figure this project compares against comes from a flow without it, and a
# row from a different flow is not comparable to the record.
#
# Output is one `GGXMETRIC <key> <value>` line per quantity plus a final
# OOC_MODULE_DONE. Vivado exits 0 after plenty of failures that matter, so that
# sentinel and not the exit status is what proves the flow reached the end --
# the same contract sim/harness_pnr.tcl uses.
#
# Metric extraction follows sim/harness_pnr.tcl exactly, including its two
# hard-won details: WNS/TNS come from Vivado's own Design Timing Summary rather
# than from summing per-path slacks in Tcl (which came out 0.032 ns off over
# 1852 endpoints, because it accumulates values already rounded to 3 decimals),
# and LUTs come from the utilization report's "Slice LUTs" row rather than a
# cell query, because that row counts SITES -- which is both what competes for
# the device and what every LUT figure in this project's record is in.

if {[llength $argv] < 1} {
  error "usage: -tclargs <top> \[synth_directive place_directive route_directive\]"
}

set top          [lindex $argv 0]
set synth_dir    [expr {[llength $argv] > 1 ? [lindex $argv 1] : "default"}]
set place_dir    [expr {[llength $argv] > 2 ? [lindex $argv 2] : "default"}]
set route_dir    [expr {[llength $argv] > 3 ? [lindex $argv 3] : "default"}]

puts "GGXMETRIC top $top"
puts "GGXMETRIC synth_directive $synth_dir"
puts "GGXMETRIC place_directive $place_dir"
puts "GGXMETRIC route_directive $route_dir"

create_project -in_memory -part xc7z020clg400-1

source [file join [file dirname [info script]] rtl_sources.tcl]

if {![info exists RTL_SOURCES($top)]} {
  error "no source list for '$top' -- add it to sim/sources.py and run\
         `python sim/sources.py --emit-tcl`. rtl_sources.tcl is GENERATED;\
         editing it by hand is what this indirection exists to prevent."
}

read_verilog -sv $RTL_SOURCES($top)
synth_design -top $top -part xc7z020clg400-1 -mode out_of_context \
             -directive $synth_dir

# 5.000 ns unless GGX_PERIOD says otherwise. Rows of sim/timing_history.csv up to
# 59f3c93 are at 5.000; the target since is 6.000.
# An OOC module has no I/O delays, so only register-to-register paths are timed;
# that is a property of the measurement, not a mistake, but it is another reason
# the WNS below is not a closure statement.
set period [expr {[info exists ::env(GGX_PERIOD)] ? $::env(GGX_PERIOD) : 5.000}]
puts "GGXMETRIC period $period"
create_clock -period $period -name clk [get_ports -quiet {s00_axis_aclk aclk}]

opt_design
place_design -directive $place_dir
route_design -directive $route_dir
# No phys_opt_design -- see the header.

# Save the routed design so later questions about THIS netlist cost a minute to
# reopen instead of another full run. P&R is deterministic here, so a reopened
# checkpoint answers exactly what a re-run would have.
write_checkpoint -force ${top}_routed.dcp

report_timing_summary -file ${top}_ooc_timing_summary.rpt
report_utilization    -file ${top}_ooc_util.rpt
report_timing -delay_type max -max_paths 10 -file ${top}_ooc_timing.rpt

set util_text [report_utilization -return_string]
set summary   [report_timing_summary -return_string]

# The Design Timing Summary's data row is 12 numeric columns, and the
# design-level summary is the first such row, ahead of the per-clock breakdown:
#   WNS  TNS  TNS-failing  TNS-total  WHS  THS  THS-failing  THS-total  WPWS ...
if {![regexp -line \
      {^\s*(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(\d+)\s+(\d+)\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(\d+)\s+(\d+)\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(\d+)\s+(\d+)\s*$} \
      $summary -> wns tns failing total_endpoints whs ths thsfail thstotal wpws tpws pwsfail pwstotal]} {
  error "report_timing_summary printed no Design Timing Summary data row --\
         either the design has no constrained paths, or the report layout changed"
}

proc ggx_count {pattern} {
  set cells [get_cells -quiet -hier -filter "REF_NAME =~ $pattern"]
  return [llength $cells]
}

set dsp    [ggx_count {DSP48*}]
set carry4 [ggx_count {CARRY4*}]
set ramb36 [ggx_count {RAMB36*}]
set ramb18 [ggx_count {RAMB18*}]
# A RAMB18 is half a Block RAM Tile, which is the unit both the utilization
# report and the datasheet budget are in.
set bram [expr {$ramb36 + 0.5 * $ramb18}]

if {![regexp {\|\s*Slice LUTs\s*\|\s*(\d+)\s*\|} $util_text -> lut]} {
  error "report_utilization printed no 'Slice LUTs' row -- its table layout\
         changed, and the LUT column would silently stop being comparable"
}
if {![regexp {\|\s*Slice Registers\s*\|\s*(\d+)\s*\|} $util_text -> ff]} {
  error "report_utilization printed no 'Slice Registers' row"
}
# Slices, not LUTs, is what a BVH engine actually competes for: BVH_SCOPING.md
# §1 measured this design at 44.9% of slices occupied for 22.9% of LUTs, and
# said to read the Slice row. So report it here rather than let the reader
# divide LUTs by four.
if {![regexp {\|\s*Slice\s*\|\s*(\d+)\s*\|} $util_text -> slice]} {
  set slice -1
}

puts "GGXMETRIC wns $wns"
puts "GGXMETRIC tns $tns"
puts "GGXMETRIC failing_endpoints $failing"
puts "GGXMETRIC total_endpoints $total_endpoints"
puts "GGXMETRIC whs $whs"
puts "GGXMETRIC dsp $dsp"
puts "GGXMETRIC lut $lut"
puts "GGXMETRIC ff $ff"
puts "GGXMETRIC slice $slice"
puts "GGXMETRIC bram [format %.1f $bram]"
puts "GGXMETRIC carry4 $carry4"
puts "OOC_MODULE_DONE"
