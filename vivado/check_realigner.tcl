# Is the DataMover's S2MM realigner present in a synthesised build?
#
#     vivado -mode batch -source vivado/check_realigner.tcl -tclargs <project-dir-name>
#
# The realigner gate is ADD_REALIGNER = indet_btt OR dre OR gp_sf
# (axi_datamover_v5_1_vh_rfs.vhd:50351) -- there is NO width term. Route A
# (ggx_bd_mdma) exists solely to be the proof of what that realigner costs, so
# "this config still zeroes it" must be MEASURED on the netlist and never
# inferred from the parameters, which is how the width story went wrong the
# first time. Route B keeps it regardless: Simple DMA forces indeterminate BTT.
#
# Reports the count of realigner cells. Zero means the gate is off.
set origin [file normalize [file join [file dirname [info script]] ..]]
set projname [expr {$argc > 0 ? [lindex $argv 0] : "ggx_bd_mdma"}]
set projdir  $origin/vivado/$projname
set found [glob -nocomplain -directory $projdir *.xpr]
if {[llength $found] != 1} {
  error "expected exactly one .xpr in $projdir, found [llength $found]"
}
open_project [lindex $found 0]

reset_run synth_1
launch_runs synth_1 -jobs 8
wait_on_run synth_1
open_run synth_1 -name synth_1

# GEN_INCLUDE_REALIGNER is the generate label the IP wraps the realigner in, so
# its presence in a cell's hierarchical name is the netlist's own answer.
set realigner [get_cells -quiet -hier -filter {NAME =~ *GEN_INCLUDE_REALIGNER*}]
set scatter   [get_cells -quiet -hier -filter {NAME =~ *I_S2MM_SCATTER*}]
puts "=== REALIGNER CHECK BEGIN ==="
puts "PROJECT $projname"
puts "REALIGNER_CELLS [llength $realigner]"
puts "SCATTER_CELLS [llength $scatter]"
if {[llength $realigner] == 0} {
  puts "VERDICT realigner ABSENT"
} else {
  puts "VERDICT realigner PRESENT"
}
puts "=== REALIGNER CHECK END ==="
