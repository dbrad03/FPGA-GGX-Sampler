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
# docs/handoff.md.

set origin [file normalize [file join [file dirname [info script]] ..]]
set proj   $origin/vivado/ggx_bd/ggx_bd.xpr

if {![file exists $proj]} {
  error "no project at $proj -- run vivado/build_bd_project.tcl first"
}

open_project $proj
reset_run synth_1
launch_runs impl_1 -to_step route_design -jobs 8
wait_on_run impl_1
open_run impl_1

report_timing_summary -file $origin/vivado/ggx_bd_timing_summary.rpt
report_utilization    -file $origin/vivado/ggx_bd_util.rpt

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
