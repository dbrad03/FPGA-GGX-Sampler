# The live path tracer on the Zybo Z7-20, from sources to a bitstream.
#
#   vivado -mode batch -source vivado/pt_build.tcl [-tclargs NAME [DIVIDER [JOBS]]]
#
# One clock for everything, FCLK0 = 1000 MHz / DIVIDER (6: 166.667 MHz; the board's IO PLL
# is at 1000 whatever this says). pt_top's memory ports go straight to HP0 and HP1. Writes
# deploy/NAME.{bit,hwh,json}, but only if timing is met.
set origin [file normalize [file join [file dirname [info script]] ..]]
set name [expr {$argc > 0 ? [lindex $argv 0] : "pt_166"}]
set div  [expr {$argc > 1 ? [lindex $argv 1] : 6}]
set jobs [expr {$argc > 2 ? [lindex $argv 2] : 2}]
set proj $origin/vivado/$name

create_project pt $proj -part xc7z020clg400-1 -force
source $origin/sim/rtl_sources.tcl
add_files -norecurse [concat $RTL_SOURCES(pt_top) [list $origin/sim/ggx_trig_rom.mem]]
set_property file_type SystemVerilog [get_files $origin/hdl/axis_pre_ggx_sampler.v]
update_compile_order -fileset sources_1

create_bd_design design_1
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 ps7]
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
  -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} $ps
set_property -dict [list \
  CONFIG.PCW_OVERRIDE_BASIC_CLOCK {1} \
  CONFIG.PCW_IOPLL_CTRL_FBDIV {30} \
  CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR0 $div \
  CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR1 {1} \
  CONFIG.PCW_USE_M_AXI_GP0 {1} \
  CONFIG.PCW_USE_S_AXI_HP0 {1} CONFIG.PCW_S_AXI_HP0_DATA_WIDTH {64} \
  CONFIG.PCW_USE_S_AXI_HP1 {1} CONFIG.PCW_S_AXI_HP1_DATA_WIDTH {64} ] $ps
set pt [create_bd_cell -type module -reference pt_top pt_0]
connect_bd_net [get_bd_pins $ps/FCLK_CLK0] [get_bd_pins $pt/aclk] [get_bd_pins $ps/S_AXI_HP0_ACLK] [get_bd_pins $ps/S_AXI_HP1_ACLK]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config [list Master "/ps7/M_AXI_GP0" Clk "Auto"] [get_bd_intf_pins $pt/s_axi]
connect_bd_intf_net [get_bd_intf_pins $pt/M0_AXI] [get_bd_intf_pins $ps/S_AXI_HP0]
connect_bd_intf_net [get_bd_intf_pins $pt/M1_AXI] [get_bd_intf_pins $ps/S_AXI_HP1]
assign_bd_address
validate_bd_design
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces]] { puts "PT_SEGMENT $s [get_property OFFSET $s] [get_property RANGE $s]" }
save_bd_design

# What the clock will be on the board, and no other
set got [expr {33.333333 * [get_property CONFIG.PCW_IOPLL_CTRL_FBDIV $ps] / ([get_property CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR0 $ps] * [get_property CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR1 $ps])}]
if {abs($got - 1000.0 / $div) > 0.1} { error "FCLK0 would be $got MHz, not [expr {1000.0 / $div}]" }

make_wrapper -files [get_files design_1.bd] -top
add_files -norecurse $proj/pt.gen/sources_1/bd/design_1/hdl/design_1_wrapper.v
set_property top design_1_wrapper [current_fileset]
update_compile_order -fileset sources_1
if {[info exists ::env(PT_BD_ONLY)]} { puts "PT_BD_DONE"; exit }

# The same directives as sim/ooc_module.tcl, with phys_opt before and after the route.
set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE PerformanceOptimized [get_runs synth_1]
set run [get_runs impl_1]
set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE Explore $run
set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true $run
set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $run
set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE Explore $run
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true $run
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $run
launch_runs impl_1 -jobs $jobs
wait_on_run impl_1
set dcp $proj/pt.runs/impl_1/design_1_wrapper_postroute_physopt.dcp
if {![file exists $dcp]} { set dcp $proj/pt.runs/impl_1/design_1_wrapper_routed.dcp }
open_checkpoint $dcp
report_timing_summary -file $proj/timing.rpt
report_utilization -file $proj/util.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $proj/hier.rpt
report_timing -max_paths 20 -file $proj/paths.rpt
set wns [get_property SLACK [get_timing_paths -delay_type max]]
set whs [get_property SLACK [get_timing_paths -delay_type min]]
set clk [get_property PERIOD [get_clocks clk_fpga_0]]
set bad [llength [get_timing_paths -quiet -max_paths 100000 -slack_lesser_than 0]]
regexp {\|\s*Slice LUTs\s*\|\s*(\d+)} [report_utilization -return_string] -> lut
set dsp [llength [get_cells -hier -filter {REF_NAME =~ DSP48*}]]
puts "PT_RESULT wns $wns whs $whs failing $bad period $clk lut $lut dsp $dsp"
if {abs($clk - 0.001 * 1000 * $div) > 0.01} { error "timed at $clk ns, meant $div" }
if {$wns < 0 || $whs < 0} { puts "PT_NO_BITSTREAM timing is not met"; exit }

file mkdir $origin/deploy
write_bitstream -force $origin/deploy/$name.bit
file copy -force $proj/pt.gen/sources_1/bd/design_1/hw_handoff/design_1.hwh $origin/deploy/$name.hwh
set f [open $origin/deploy/$name.json w]
puts $f "{\"tag\": \"$name\", \"git_sha\": \"[exec git -C $origin rev-parse HEAD]\", \"git_dirty\": [expr {[exec git -C $origin status --porcelain -- hdl vivado sim] ne "" ? "true" : "false"}], \"wns_ns\": $wns, \"whs_ns\": $whs, \"mhz\": [format %.3f [expr {1000.0 / $div}]], \"lut\": $lut, \"dsp\": $dsp}"
close $f
puts "PT_BITSTREAM deploy/$name.bit"
