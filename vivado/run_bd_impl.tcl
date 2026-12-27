# Implement the IN-CONTEXT block design and report the numbers that matter.
#
#   vivado -mode batch -source vivado/run_bd_impl.tcl
#
# Expects vivado/ggx_bd/ggx_bd.xpr to exist -- build it first with
# vivado/build_bd_project.tcl. Takes ~12 minutes; the routed checkpoint it
# leaves behind is the thing to re-open for follow-up queries rather than
# re-running this.
#
# Prints a per-cell slack split, not just WNS. That split is the whole point of
# the in-context build: "the design misses 200 MHz" is not a finding until you
# know whether it missed inside ggx_0 or inside the DMA, and those have
# completely different fixes. See vivado/FLOORPLAN_GUIDE.md.
#
# These numbers do NOT belong in sim/timing_history.csv -- that file is the OOC
# harness and its rows have to stay comparable. Record results in
# docs/archive/handoff.md.

# Optional args: <project-dir-name> <strategy>
#
#   vivado -mode batch -source vivado/run_bd_impl.tcl
#   vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs ggx_bd_2clk
#   vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs ggx_bd_mdma Performance_NetDelay_high
#
# The project name is an argument because there is now more than one BD variant
# (ggx_bd, ggx_bd_2clk, ggx_bd_mdma) and they all implement the same way.
#
# STRATEGY IS LOAD-BEARING, not a tuning knob. Measured on both BD variants:
#
#   ggx_bd_mdma (realigner-free) : default -0.051 / 1 ep  ->  NetDelay_high +0.063 / 0
#   ggx_bd_2clk (150 + 200)      : default -0.234 / 40 eps ->  NetDelay_high +0.035 / 0
#
# Route B gained 0.269 ns from the strategy alone -- no RTL, no BD parameter, no
# constraint changed. Sweep the strategy BEFORE editing RTL. Never quote a WNS
# from these builds without naming the strategy beside it.
set origin [file normalize [file join [file dirname [info script]] ..]]
set projname [expr {$argc > 0 ? [lindex $argv 0] : "ggx_bd"}]
set strategy [expr {$argc > 1 ? [lindex $argv 1] : ""}]
set projdir  $origin/vivado/$projname
# The .xpr basename is the project NAME, which every build script sets to
# ggx_bd regardless of the directory it lives in -- so derive it, do not assume
# it matches the directory.
set found [glob -nocomplain -directory $projdir *.xpr]
if {[llength $found] != 1} {
  error "expected exactly one .xpr in $projdir, found [llength $found] -- run the matching vivado/build_bd_project*.tcl first"
}
set proj    [lindex $found 0]
set runsdir $projdir/[file rootname [file tail $proj]].runs

open_project $proj
if {$strategy ne ""} { set_property strategy $strategy [get_runs impl_1] }
reset_run synth_1
launch_runs impl_1 -to_step route_design -jobs 8
wait_on_run impl_1
# open_checkpoint, not open_run: after a reset_run/launch_runs pair in the same
# session Vivado can report "Run 'impl_1' has not been launched" even though the
# route completed and the checkpoint was written.
open_checkpoint $runsdir/impl_1/design_1_wrapper_routed.dcp

# Reports are named for the variant AND the strategy that produced them. All three
# BD variants used to write ggx_bd_timing_summary.rpt, so whichever ran last was
# the only surviving evidence and two results could never be compared on disk --
# in a flow where the strategy IS part of the result, that is a trap.
set tag $projname[expr {$strategy eq "" ? "_default" : "_$strategy"}]
report_timing_summary -file $origin/vivado/${tag}_timing_summary.rpt
report_utilization    -file $origin/vivado/${tag}_util.rpt
puts "REPORTS vivado/${tag}_timing_summary.rpt vivado/${tag}_util.rpt"

puts "=== RESULT BEGIN ==="
puts "WNS [get_property SLACK [get_timing_paths -max_paths 1 -delay_type max]]"

foreach c {ggx_0 axi_dma_0 axi_mem_intercon processing_system7_0 ps7_0_axi_periph} {
  set cs [get_cells -quiet -hier -filter "NAME =~ */$c/*"]
  if {[llength $cs] == 0} { puts "SLACK $c (absent)"; continue }
  set p [get_timing_paths -quiet -max_paths 1 -to $cs]
  if {[llength $p] == 0} { puts "SLACK $c (no paths)"; continue }
  puts "SLACK $c [get_property SLACK $p]"
}

# The shape of the worst path decides which lever applies: high route % with few
# logic levels is a floorplan question, several logic levels is a pipelining one.
foreach {label filt} [list \
    "DESIGN" "" \
    "GGX"    "*/ggx_0/*"] {
  if {$filt eq ""} {
    set p [get_timing_paths -max_paths 1 -delay_type max]
  } else {
    set p [get_timing_paths -quiet -max_paths 1 -to [get_cells -hier -filter "NAME =~ $filt"]]
  }
  if {[llength $p] == 0} continue
  puts "--- $label worst path: [get_property SLACK $p]"
  puts "    FROM   [get_property STARTPOINT_PIN $p]"
  puts "    TO     [get_property ENDPOINT_PIN $p]"
  puts "    LEVELS [get_property LOGIC_LEVELS $p]  LOGIC [get_property DATAPATH_LOGIC_DELAY $p]  DATAPATH [get_property DATAPATH_DELAY $p]"
}
puts "=== RESULT END ==="
