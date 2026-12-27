# REALIGNER-FREE DMA at a single 200 MHz clock. THIS IS A MEASUREMENT BUILD.
#
#   vivado -mode batch -source vivado/build_bd_project_mdma.tcl
#   vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs ggx_bd_mdma Performance_NetDelay_high
#
# WHAT THIS PROVES
# ----------------
# The AXI DMA misses 200 MHz ONLY because of its S2MM realigner. 100% of its
# failing endpoints lived in GEN_INCLUDE_REALIGNER/GEN_INCLUDE_SCATTER. Delete
# that block and the whole design closes at 200 MHz on this -1 part:
#
#   stock config, one domain   WNS -0.671  TNS -20.161  185 eps  dma -0.671
#   infra 150 / datapath 200   WNS -0.234  TNS  -1.185   40 eps  dma +0.452
#   realigner-free, default    WNS -0.051  TNS  -0.051    1 ep   dma +0.084
#   realigner-free, NetDelay   WNS +0.063  TNS   0.000    0 eps  dma +0.414   <-- CLOSED
#   infra 150/200, NetDelay    WNS +0.035  TNS   0.000    0 eps  dma +0.582   <-- CLOSED
#
# THAT LAST ROW DECIDED #45 AGAINST THIS BUILD. Route B closes too, an exact
# 0.028 ns behind -- smaller than the 0.033 ns a pure signal rename has moved this
# design by, so the lead does not attribute to the route -- and it does it with a
# stock axi_dma, a stock dmaengine driver and no new RTL, whereas the +0.063
# below comes from a config that cannot ship (see WHY THIS IS NOT SHIPPABLE).
# Keep this build as the proof of what the realigner costs; do not quote its
# +0.063 as a shippable number.
#
# DSP stays at 79 throughout. Strategy is load-bearing: default leaves one
# endpoint failing, Performance_NetDelay_high closes it. Both measured.
#
# The realigner gate is ADD_REALIGNER = indet_btt OR dre OR gp_sf
# (axi_datamover_v5_1_vh_rfs.vhd:50351). It is NOT driven by stream vs
# memory-map width -- that claim was wrong and is corrected in docs/archive/handoff.md.
# Here: c_micro_dma zeroes indet_btt, SF off plus MATCHED widths zeroes gp_sf,
# dre was already 0. The widths are 64/64 as of #46 (the wrapper now packs two
# Samples per beat); what gp_sf cares about is that they MATCH, not what they
# are, so this build stays realigner-free. Never let these two diverge.
#
# WHY THIS IS NOT SHIPPABLE
# -------------------------
# c_micro_dma caps a transfer at a single burst (documented IP behaviour, PG021 --
# not verified in these sources), which is far too small for real Bursts. Micro
# DMA was chosen because it is the only config-only way to reach indet_btt=0, so
# the question could be answered without a driver rewrite.
#
# The shippable version of this result is to instantiate axi_datamover DIRECTLY
# and drive its command stream from our own FSM: C_S2MM_SUPPORT_INDET_BTT (which
# already DEFAULTS to 0), C_S2MM_INCLUDE_SF and C_INCLUDE_S2MM_DRE are all plain
# generics on its top-level entity. No descriptors, no SG, no dmaengine driver.
# See docs/archive/handoff.md.
#
# Bandwidth here was exactly break-even at 32 bits: 800 MB/s against an 800 MB/s
# Sample rate, zero headroom. With the #46 packer it is 64b x 200 MHz =
# 1600 MB/s, 2x the source. Route B is the route that ships regardless (#45).
#

set origin [file normalize [file join [file dirname [info script]] ..]]
set proj   $origin/vivado/ggx_bd_mdma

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
  CONFIG.PCW_S_AXI_HP1_DATA_WIDTH {64} \
] $ps

# AXI DMA in simple mode (NOT scatter-gather: SG adds a descriptor-fetch engine
# and a second AXI master inside this same failing clock domain -- it answers a
# software question, not a timing one).
#
# STREAM widths match axis_ggx_control_dma_wrapper: MM2S 64-bit (the 3-beat
# command stream), S2MM 64-bit as of #46 (TWO packed Oct32 Samples per beat).
#
# THE S2MM STREAM AND MEMORY MAP MUST STAY EQUAL, AND SO MUST S_AXI_HP1. This
# build's entire value is being realigner-free, and it gets there by zeroing
# gp_sf, which is what EQUAL stream and memory-map widths buy (c_micro_dma zeroes
# indet_btt, dre was already 0). The widths were 32/32; #46 makes them 64/64.
# Equality is the invariant, not the number.
#
# PCW_S_AXI_HP1_DATA_WIDTH moves with them, and it is easy to miss: it was 32 to
# match the 32-bit memory map, and leaving it there while the map went to 64 put
# an axi_dwidth_converter (auto_ds, 64->32) back into axi_mem_intercon_1 -- the
# exact family of cell whose removal this whole line of work is about. The guard
# below caught it; that is what the guard is for.
#
# The earlier build ran a 128-bit S2MM stream AND memory map, carrying a 32-bit
# payload. The axi4 automation therefore wrapped the crossbar in an upsizer
# (64->128) and a downsizer (128->64 back out to HP), and the single worst path
# in the whole design was inside that downsizer:
#   auto_ds/.../length_counter_1_reg[1]/C -> I_S2MM_MMAP_SKID_BUF/sig_strb_reg_out_reg[15]/CE
#   -2.083 ns
# Do not raise these back to 128 to "get bandwidth". 32b x 200 MHz = 800 MB/s is
# the actual Sample rate; the 64-bit memory map leaves 2x headroom, and HP is a
# 64b port regardless, so the extra width was never reaching DDR.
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
  CONFIG.c_micro_dma {1} \
  CONFIG.c_include_mm2s_sf {0} \
  CONFIG.c_include_s2mm_sf {0} \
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
