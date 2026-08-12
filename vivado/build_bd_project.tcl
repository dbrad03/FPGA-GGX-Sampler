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
# Same source set the harness uses. The DMA-facing wrapper that is the BD's view
# of the design used to be appended here by hand, on top of the control's list;
# it is a toplevel in sim/sources.py now (issue #41) so this script and
# sim/test_ggx_control_dma_wrapper.py compile the same file set.
# rtl_sources.tcl is generated from sim/sources.py.
source $origin/sim/rtl_sources.tcl
add_files -norecurse [concat $RTL_SOURCES(axis_ggx_control_dma_wrapper) \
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
# HP1 as well as HP0: MM2S and S2MM get a slave port each. Sharing one port is
# what made the automation build axi_mem_intercon's crossbar, and that crossbar
# held 1008 failing endpoints at -1.718.
set_property -dict [list \
  CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {200} \
  CONFIG.PCW_USE_S_AXI_HP0 {1} \
  CONFIG.PCW_USE_S_AXI_HP1 {1} \
] $ps

# AXI DMA in simple mode (NOT scatter-gather: SG adds a descriptor-fetch engine
# and a second AXI master inside this same failing clock domain -- it answers a
# software question, not a timing one).
#
# STREAM widths match axis_ggx_control_dma_wrapper: MM2S 64-bit (the 3-beat
# command stream), S2MM 32-bit (one Oct32 word = one Sample, no padding).
#
# MEMORY-MAP widths are both 64, because that is what S_AXI_HP0/HP1 are. Stream
# and memory-map width are independent -- the DMA only requires memory map >=
# stream -- so it packs two 32-bit Sample beats into one 64-bit DDR beat itself.
#
# The earlier build ran a 128-bit S2MM stream AND memory map, carrying a 32-bit
# payload. The axi4 automation therefore wrapped the crossbar in an upsizer
# (64->128) and a downsizer (128->64 back out to HP), and the single worst path
# in the whole design was inside that downsizer:
#   auto_ds/.../length_counter_1_reg[1]/C -> I_S2MM_MMAP_SKID_BUF/sig_strb_reg_out_reg[15]/CE
#   -2.083 ns
# Do not raise these back to 128 to "get bandwidth". The 96 dead bits are gone
# and are not coming back; HP is a 64b port regardless.
#
# The S2MM STREAM is 64 as of #46, carrying two PACKED Samples per beat -- all
# payload, no padding. This build is the single-domain variant and is kept only
# for comparison (route B, build_bd_project_2clk.tcl, is what ships -- #45); the
# width tracks the wrapper because the wrapper's m_axis is 64 bits wide now, so
# leaving it at 32 would not build at all.
set dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma axi_dma_0]
set_property -dict [list \
  CONFIG.c_include_sg {0} \
  CONFIG.c_sg_include_stscntrl_strm {0} \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {1} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_m_axi_s2mm_data_width {64} \
  CONFIG.c_s_axis_s2mm_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {16} \
  CONFIG.c_s2mm_burst_size {16} \
] $dma

# The design under test, as an RTL module. Its port names (aclk, aresetn,
# s_axis_*, m_axis_*) follow the standard conventions, so IP Integrator infers
# the AXI-Stream interfaces without an IP-XACT wrapper.
set ggx [create_bd_cell -type module -reference axis_ggx_control_dma_wrapper ggx_0]

# --- Connectivity ------------------------------------------------------------
connect_bd_intf_net [get_bd_intf_pins $dma/M_AXIS_MM2S] [get_bd_intf_pins $ggx/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $ggx/M_AXIS]      [get_bd_intf_pins $dma/S_AXIS_S2MM]

# PS <-> DMA: control (AXI-Lite), then ONE data master per HP port. MM2S -> HP0,
# S2MM -> HP1. Pointing both at HP0 is what forced a 2x1 crossbar with arbitration;
# one master per port leaves a plain 1x1 coupler on each path.
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/processing_system7_0/M_AXI_GP0" Clk "Auto"] \
  [get_bd_intf_pins $dma/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_0/M_AXI_MM2S" Slave "/processing_system7_0/S_AXI_HP0" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $ps/S_AXI_HP0]
if {[llength [get_bd_intf_pins -quiet $ps/S_AXI_HP1]] == 0} {
  error "S_AXI_HP1 not present -- PCW_USE_S_AXI_HP1 did not take"
}
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_0/M_AXI_S2MM" Slave "/processing_system7_0/S_AXI_HP1" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $ps/S_AXI_HP1]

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

# The width fix is only real if the automation stopped inserting converters. If
# this fires, a memory-map width still disagrees with the HP port it lands on.
set dwc [get_bd_cells -quiet -hier -filter {VLNV =~ *axi_dwidth_converter*}]
if {[llength $dwc] > 0} {
  error "axi_dwidth_converter still present -- width fix did not take: $dwc"
}
puts "BD_DWIDTH_CONVERTERS 0"

# Note: interconnect CONFIG.STRATEGY is deliberately left at its default (0,
# minimum area, no register slices). Raise it to 2 (maximum performance) only if
# a measured run still shows an interconnect path worse than ggx_0's -- register
# slices cost LUT/FF and should not be spent on a guess.

save_bd_design

# --- Top-level wrapper -------------------------------------------------------
set bd_file [get_files design_1.bd]
make_wrapper -files $bd_file -top
add_files -norecurse $proj/ggx_bd.gen/sources_1/bd/design_1/hdl/design_1_wrapper.v
set_property top design_1_wrapper [current_fileset]

# Floorplan constraints. Starts empty; Pblocks drawn in the GUI save here, which
# is what makes a floorplan experiment survive a project rebuild. Not ggx_clk.xdc
# -- that one belongs to the OOC project and would fight the PS7's generated
# clock. See vivado/FLOORPLAN_GUIDE.md.
add_files -fileset constrs_1 -norecurse $origin/vivado/ggx_bd_pblocks.xdc
update_compile_order -fileset sources_1

puts "BD_ACHIEVED_FCLK0_MHZ [get_property CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ $ps]"
puts "BD_PROJECT_CREATED $proj/ggx_bd.xpr"
