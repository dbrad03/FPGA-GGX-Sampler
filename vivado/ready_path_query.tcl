# What does the DMA wrapper's ready chain cost on the routed netlist?
#
#     vivado -mode batch -source vivado/ready_path_query.tcl -tclargs <routed.dcp>
#
# ADR-0003's rule -- "a tready may cross at most one core boundary
# combinationally" -- is explicitly "a property of the routed netlist, not of the
# source", and the ADR is equally explicit that the measurement, not the source,
# is the evidence. sim/ready_census.tcl answers the question by counting FAILING
# endpoints per ready net, which is the right instrument on a failing design and
# a vacuous one on a design with zero failing endpoints. This asks the version of
# the question that still has an answer once the design closes: what is the worst
# slack on any path THROUGH the wrapper's ready nets, and how many logic levels
# does it carry?
#
# Motivated by #46: the 2:1 packer puts a mux on ggx_m_axis_tready
# (`pack_swallow || pack_tready`), which lengthens that path by a LUT without
# adding a core boundary. That is the claim; this measures it.
set dcp [lindex $argv 0]
if {$dcp eq "" || ![file exists $dcp]} {
  error "usage: vivado -mode batch -source vivado/ready_path_query.tcl -tclargs <routed.dcp>"
}
open_checkpoint $dcp

puts "=== READY PATH QUERY BEGIN ==="
foreach pat {*ggx_0*pack_tready* *ggx_0*ggx_m_axis_tready* *ggx_0*pack_swallow* *ggx_0*m_axis_tready*} {
  set nets [get_nets -quiet -hier -filter "NAME =~ $pat"]
  puts "NET_PATTERN $pat RESOLVED [llength $nets]"
  if {[llength $nets] == 0} continue
  set p [get_timing_paths -quiet -setup -max_paths 1 -through $nets]
  if {[llength $p] == 0} { puts "  (no timing paths through it)"; continue }
  puts "  WORST_SLACK [get_property SLACK $p]"
  puts "  LEVELS [get_property LOGIC_LEVELS $p]"
  puts "  LOGIC [get_property DATAPATH_LOGIC_DELAY $p] DATAPATH [get_property DATAPATH_DELAY $p]"
  puts "  FROM [get_property STARTPOINT_PIN $p]"
  puts "  TO   [get_property ENDPOINT_PIN $p]"
}

# POSITIVE CONTROL for vivado/check_realigner.tcl. That script reports zero
# realigner cells on route A and concludes the realigner is absent -- but a
# filter that matches nothing returns zero too, and "0 cells" from a broken
# pattern is indistinguishable from "0 cells" from a correct one. Route B is
# known to KEEP the realigner (Simple DMA forces indeterminate BTT), so running
# the identical filter here must return a non-zero count. If it does not, the
# route A verdict is an artefact of the pattern and means nothing.
set realigner [get_cells -quiet -hier -filter {NAME =~ *GEN_INCLUDE_REALIGNER*}]
set scatter   [get_cells -quiet -hier -filter {NAME =~ *I_S2MM_SCATTER*}]
puts "CONTROL_REALIGNER_CELLS [llength $realigner]"
puts "CONTROL_SCATTER_CELLS [llength $scatter]"
if {[llength $realigner] == 0} {
  puts "CONTROL FAILED -- route B should HAVE a realigner; the filter is wrong,\
        and check_realigner.tcl's route A verdict cannot be trusted"
} else {
  puts "CONTROL PASSED -- the filter finds a realigner where one exists"
}
puts "=== READY PATH QUERY END ==="
