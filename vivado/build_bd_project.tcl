# Build the IN-CONTEXT block design for the single-lane GGX sampler, clocked at
# 200 MHz, as a Vivado project you can open in the GUI.
#
#   vivado -mode batch -source vivado/build_bd_project.tcl     # build it
#   vivado vivado/ggx_bd/ggx_bd.xpr                            # then: Open Block Design
#
# WHY THIS EXISTS
# ---------------
# Every timing number in sim/timing_history.csv comes from sim/harness_pnr.tcl,
# which is `synth_design -mode out_of_context` with `create_clock` on a port.
# Every timing report from that flow carries Vivado's warning that clock
# delay/skew CANNOT BE ESTIMATED in OOC mode -- on a clock net with fanout
# >23000. The campaign is inside 0.1 ns of closing on a measurement that does not
# model the clock tree, so the OOC number needs a companion that does.
#
# The design has been built in-context before: vivado/design_1.hwh and
# design_1_wrapper.bit are a previously working PS7 + AXI DMA + wrapper system.
# It ran at 100 MHz (PCW_FPGA0_PERIPHERAL_FREQMHZ = 100). This script rebuilds
# that same topology and asks it for 200 MHz.
#
# READING THE RESULT
# ------------------
# Everything here shares one clock, so the AXI DMA and the interconnect are asked
# for 200 MHz too. If the implemented design misses timing, check WHERE before
# concluding anything about the datapath:
#   report_timing_summary  ->  are the failing paths in ggx_0/ (our RTL), or in
#                              axi_dma_0 / axi_smc / processing_system7_0?
# Infrastructure IP missing 200 MHz on a -1 part is a real finding, but it is a
# DIFFERENT finding from the datapath missing it, and it is fixable by clocking
# the infrastructure at 100 MHz and crossing into a 200 MHz datapath domain.
#
# Also confirm the PS actually delivered 200 MHz rather than the tool quietly
# rounding FCLK_CLK0 to the nearest achievable value -- the script prints it.

set origin [file normalize [file join [file dirname [info script]] ..]]
set proj   $origin/vivado/ggx_bd

create_project ggx_bd $proj -part xc7z020clg400-1 -force

# --- RTL sources -------------------------------------------------------------
# Same source set the harness uses, plus the DMA-facing wrapper that is the BD's
# view of the design. rtl_sources.tcl is generated from sim/sources.py.
source $origin/sim/rtl_sources.tcl
add_files -norecurse [concat $RTL_SOURCES(axis_ggx_control) \
                             [list $origin/hdl/axis_ggx_control_dma_wrapper.v] \
                             [list $origin/sim/ggx_trig_rom.mem]]

# axis_pre_ggx_sampler keeps its .v extension but imports ggx_latency_pkg, which
# is SystemVerilog. Vivado infers Verilog-2001 from the extension and would
# reject the package scope resolution. (Same workaround as
# vivado/build_floorplan_project.tcl.)
set_property file_type SystemVerilog [get_files $origin/hdl/axis_pre_ggx_sampler.v]
update_compile_order -fileset sources_1

# --- Block design ------------------------------------------------------------
create_bd_design design_1

# Zynq PS. FCLK_CLK0 is the whole point of this script: 200, not the 100 the
# previous build used.
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 processing_system7_0]
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
  -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} \
  $ps
set_property -dict [list \
  CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {200} \
  CONFIG.PCW_USE_S_AXI_HP0 {1} \
] $ps

# AXI DMA in simple mode: MM2S 64-bit (the 3-beat command stream), S2MM 128-bit
# (the Oct32 output). Matches axis_ggx_control_dma_wrapper's port widths and the
# c_* values recorded in design_1.hwh.
set dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma axi_dma_0]
set_property -dict [list \
  CONFIG.c_include_sg {0} \
  CONFIG.c_sg_include_stscntrl_strm {0} \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {1} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_m_axi_s2mm_data_width {128} \
  CONFIG.c_s_axis_s2mm_tdata_width {128} \
] $dma

# The design under test, as an RTL module. Its port names (aclk, aresetn,
# s_axis_*, m_axis_*) follow the standard conventions, so IP Integrator infers
# the AXI-Stream interfaces without an IP-XACT wrapper.
set ggx [create_bd_cell -type module -reference axis_ggx_control_dma_wrapper ggx_0]

# --- Connectivity ------------------------------------------------------------
connect_bd_intf_net [get_bd_intf_pins $dma/M_AXIS_MM2S] [get_bd_intf_pins $ggx/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $ggx/M_AXIS]      [get_bd_intf_pins $dma/S_AXIS_S2MM]

# PS <-> DMA: control (AXI-Lite) and the two data masters into HP0.
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/processing_system7_0/M_AXI_GP0" Clk "Auto"] \
  [get_bd_intf_pins $dma/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_0/M_AXI_MM2S" Slave "/processing_system7_0/S_AXI_HP0" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $ps/S_AXI_HP0]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_0/M_AXI_S2MM" Slave "/processing_system7_0/S_AXI_HP0" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $dma/M_AXI_S2MM]

# The datapath's own clock/reset. Automation above created the clock and the
# proc_sys_reset; hook the module to the same pair.
connect_bd_net [get_bd_pins $ggx/aclk]    [get_bd_pins $ps/FCLK_CLK0]
set rstn [get_bd_pins -quiet -of_objects [get_bd_cells -quiet -filter {VLNV =~ *proc_sys_reset*}] \
                      -filter {NAME =~ peripheral_aresetn}]
if {[llength $rstn] == 0} {
  error "no proc_sys_reset peripheral_aresetn found -- AXI automation did not create one"
}
connect_bd_net [get_bd_pins $ggx/aresetn] [lindex $rstn 0]

assign_bd_address
validate_bd_design
save_bd_design

# --- Top-level wrapper -------------------------------------------------------
set bd_file [get_files design_1.bd]
make_wrapper -files $bd_file -top
add_files -norecurse $proj/ggx_bd.gen/sources_1/bd/design_1/hdl/design_1_wrapper.v
set_property top design_1_wrapper [current_fileset]
update_compile_order -fileset sources_1

puts "BD_ACHIEVED_FCLK0_MHZ [get_property CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ $ps]"
puts "BD_PROJECT_CREATED $proj/ggx_bd.xpr"
