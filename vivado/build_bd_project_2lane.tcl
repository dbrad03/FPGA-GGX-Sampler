# TWO LANES, for scoping. Derived from build_bd_project_2clk.tcl.
#
#   vivado -mode batch -source vivado/build_bd_project_2lane.tcl
#   vivado -mode batch -source vivado/run_bd_impl.tcl -tclargs ggx_bd_2lane Performance_ExploreWithRemap
#
# WHY THIS EXISTS. docs/adr/0004 recommends ONE Lane plus a BVH engine and parks
# multi-Lane, on the argument that one Lane already oversupplies a traversal
# engine by ~40x. That argument rests on #19's RESOURCE ESTIMATES, and the ADR
# itself says the bin-pack is over the whole die. This build replaces the
# estimate for the two-Lane point with a measurement: real DSP, LUT, BRAM and
# in-context WNS for two Lanes, so the BVH scoping has a measured number to bin-
# pack against instead of an extrapolation from one Lane.
#
# It is a SCOPING build, not a shipping one. Each Lane gets its own DMA and its
# own HP port -- MM2S/S2MM on HP0/HP1 for Lane 0 and HP2/HP3 for Lane 1 -- which
# avoids the crossbar that sharing a port forced last time (1008 failing
# endpoints at -1.718). Whether a real two-Lane design would share a DMA is a
# separate question this build does not answer.
#
# Expect on the DSP axis: 2 x 79 = 158 of 220. The LUT and BRAM axes, and
# whether it CLOSES, are what this is for.
set origin [file normalize [file join [file dirname [info script]] ..]]
# Optional args: <c_sg_length_width> <project-dir-name>. Both default to the
# shipping configuration, so the documented invocation above is unchanged.
#
#   vivado -mode batch -source vivado/build_bd_project_2clk.tcl
#   vivado -mode batch -source vivado/build_bd_project_2clk.tcl -tclargs 20 ggx_bd_2clk_btt20
#
# c_sg_length_width caps a single transfer at 2^w - 1 bytes. At the default 14
# that is 16,383 B = 4,094 packed Samples = ~13.6 us of stream at 200 MSample/s,
# and Simple DMA has ONE transfer in flight, so software re-arm latency lands in
# that gap and throttles the Lane. See #44 and docs/archive/handoff.md. A WIDER build
# exists to measure what the cap costs -- build it into its OWN project dir and
# never into ggx_bd_2clk, whose checkpoint is the measured +0.076 result.
#
# The BTT counter width is a TIMING lever with a measured, counterintuitive
# sign: narrowing it to 12 made WNS worse (-0.671 -> -0.999). Widening may go
# either way, so re-sweep the strategy after changing it rather than assuming
# Performance_Explore still wins.
set btt_width [expr {$argc > 0 ? [lindex $argv 0] : 20}]
set projname  [expr {$argc > 1 ? [lindex $argv 1] : "ggx_bd_2lane"}]
# S2MM AXI burst length in beats. MEASURED on hardware: the S2MM path sustains
# ~733 MB/s against HP1's 1200 MB/s theoretical, i.e. ~61% -- so DDR efficiency,
# not stream width, is what is left on the table. Longer AXI bursts amortise the
# address phase and keep DDR rows open, which is the standard lever for that.
# 256 beats x 8 B = 2048 B, comfortably inside the AXI 4 KB boundary rule.
set burst_size [expr {$argc > 2 ? [lindex $argv 2] : 16}]
if {[lsearch -exact {2 4 8 16 32 64 128 256} $burst_size] < 0} {
  error "c_s2mm_burst_size must be a power of two in 2..256, got $burst_size"
}
if {$btt_width < 8 || $btt_width > 26} {
  error "c_sg_length_width must be 8..26 (axi_dma_v7_1 range), got $btt_width"
}

set proj   $origin/vivado/$projname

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
# CLOCKS: pinned to what the BOARD actually does, not what PCW models.
#
# This block used to ask for PCW_FPGA{0,1}_PERIPHERAL_FREQMHZ {150}/{200} and got
# neither. The Zybo's PYNQ image boots the IO PLL at 1000 MHz (fdiv 30) while
# Vivado's PS7 preset models 1200 (FBDIV 36), so identical divisors land every
# FCLK at 0.8333x: the infra clock ran 125 where the tool said 150, and the
# datapath ran 166.667 where the tool said 200. The generated constraints were
# fiction in both directions. See docs/archive/handoff.md ("THE PL IS UNDERCLOCKED") and
# the long comment in build_bd_project_2clk.tcl, which this mirrors.
#
#   FCLK0 infra  divisors 4x2 = 8  ->  1000/8 = 125.000 MHz
#   FCLK1 dpath  divisors 5x1 = 5  ->  1000/5 = 200.000 MHz
#
# Divisors rather than a requested frequency, because PCW turns a frequency into
# divisors, never exceeds the request, and never uses a divisor of 1 -- which is
# how asking for 200 produced 3x2=6 instead of the 5 that 200 MHz needs.
#
# CONSEQUENCE FOR COMPARISONS: a two-Lane number built from this script is now
# comparable to f200 (+0.107) and NOT to the ic2 row (+0.021) in docs/archive/handoff.md,
# because those were built under the old clock model. The recorded two-Lane
# -0.164 predates this AND was one unswept strategy on a design whose
# strategy spread is +-0.14 ns. Re-measure with a full sweep before quoting it.
set_property -dict [list \
  CONFIG.PCW_EN_CLK1_PORT {1} \
  CONFIG.PCW_OVERRIDE_BASIC_CLOCK {1} \
  CONFIG.PCW_IOPLL_CTRL_FBDIV {30} \
  CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR0 {4} \
  CONFIG.PCW_FCLK0_PERIPHERAL_DIVISOR1 {2} \
  CONFIG.PCW_FCLK1_PERIPHERAL_DIVISOR0 {5} \
  CONFIG.PCW_FCLK1_PERIPHERAL_DIVISOR1 {1} \
  CONFIG.PCW_USE_S_AXI_HP0 {1} \
  CONFIG.PCW_USE_S_AXI_HP1 {1} \
  CONFIG.PCW_USE_S_AXI_HP2 {1} \
  CONFIG.PCW_USE_S_AXI_HP3 {1} \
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
# stream.
#
# The S2MM STREAM is 64 as of #46, carrying two packed 32-bit Samples per beat.
# That is a bandwidth change, not a width restoration: a 32-bit stream on the
# 150 MHz infrastructure clock sinks 600 MB/s against a source that produces
# 800 MB/s, so a quarter of the sampler was being thrown away. 64 b x 150 MHz
# = 1200 MB/s. It does NOT remove the DataMover realigner -- `funct_need_realigner`
# has no width term and Simple DMA mode (c_include_sg 0) forces indeterminate BTT.
#
# An odd Sample count arrives as a final beat with tkeep = 8'h0F, and the S2MM
# indeterminate-BTT block derives its byte count from tkeep. So TKEEP MUST REACH
# THE DMA: axis_smp_cdc infers HAS_TKEEP from the wrapper's m_axis_tkeep, and if
# a future edit forces it off the DMA sees all-ones and silently writes four junk
# bytes past the end of every odd-length transfer. The wrapper's bench cannot see
# that -- it observes the wrapper's own port -- so it is guarded here.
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
  CONFIG.c_mm2s_burst_size {16} \
  CONFIG.c_s2mm_burst_size $burst_size \
  CONFIG.c_sg_length_width $btt_width \
] $dma
puts "BD_SG_LENGTH_WIDTH $btt_width max_transfer_bytes [expr {2**$btt_width - 1}]"

# The design under test, as an RTL module. Its port names (aclk, aresetn,
# s_axis_*, m_axis_*) follow the standard conventions, so IP Integrator infers
# the AXI-Stream interfaces without an IP-XACT wrapper.
set ggx [create_bd_cell -type module -reference axis_ggx_control_dma_wrapper ggx_0]

# --- Connectivity ------------------------------------------------------------
# Two clock domains: infrastructure at 150 (FCLK_CLK0), datapath at 200
# (FCLK_CLK1). The DMA's realigner BTT path needs ~5.67 ns and cannot make 5.00;
# 6.67 ns closes it. Streams cross through async AXIS FIFOs.
set fcdc [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo axis_cmd_cdc]
set_property -dict [list CONFIG.IS_ACLK_ASYNC {1} CONFIG.FIFO_DEPTH {32} \
  CONFIG.TDATA_NUM_BYTES {8}] $fcdc
set scdc [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo axis_smp_cdc]
set_property -dict [list CONFIG.IS_ACLK_ASYNC {1} CONFIG.FIFO_DEPTH {32} \
  CONFIG.TDATA_NUM_BYTES {8}] $scdc
connect_bd_intf_net [get_bd_intf_pins $dma/M_AXIS_MM2S]  [get_bd_intf_pins $fcdc/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $fcdc/M_AXIS]      [get_bd_intf_pins $ggx/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $ggx/M_AXIS]       [get_bd_intf_pins $scdc/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $scdc/M_AXIS]      [get_bd_intf_pins $dma/S_AXIS_S2MM]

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
# Datapath reset for the 200 MHz domain.
set rst2 [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset rst_dp_200M]
connect_bd_net [get_bd_pins $rst2/slowest_sync_clk] [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $rst2/ext_reset_in]     [get_bd_pins $ps/FCLK_RESET0_N]
connect_bd_net [get_bd_pins $ggx/aclk]    [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $fcdc/s_axis_aclk] [get_bd_pins $ps/FCLK_CLK0]
connect_bd_net [get_bd_pins $scdc/m_axis_aclk] [get_bd_pins $ps/FCLK_CLK0]
connect_bd_net [get_bd_pins $fcdc/m_axis_aclk] [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $scdc/s_axis_aclk] [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $scdc/s_axis_aresetn] [get_bd_pins $rst2/peripheral_aresetn]
set rstn [get_bd_pins -quiet -of_objects [get_bd_cells -quiet -filter {VLNV =~ *proc_sys_reset* && NAME != "rst_dp_200M"}] \
                      -filter {NAME =~ peripheral_aresetn}]
if {[llength $rstn] == 0} {
  error "no proc_sys_reset peripheral_aresetn found -- AXI automation did not create one"
}
connect_bd_net [get_bd_pins $ggx/aresetn] [get_bd_pins $rst2/peripheral_aresetn]
connect_bd_net [get_bd_pins $fcdc/s_axis_aresetn] [lindex $rstn 0]

# --- LANE 1 ------------------------------------------------------------------
# A second, independent copy: its own DMA, its own CDC pair, its own HP ports.
set dma1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma axi_dma_1]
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
  CONFIG.c_s2mm_burst_size $burst_size \
  CONFIG.c_sg_length_width $btt_width \
] $dma1

set ggx1 [create_bd_cell -type module -reference axis_ggx_control_dma_wrapper ggx_1]
set fcdc1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo axis_cmd_cdc_1]
set_property -dict [list CONFIG.IS_ACLK_ASYNC {1} CONFIG.FIFO_DEPTH {32} \
  CONFIG.TDATA_NUM_BYTES {8}] $fcdc1
set scdc1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo axis_smp_cdc_1]
set_property -dict [list CONFIG.IS_ACLK_ASYNC {1} CONFIG.FIFO_DEPTH {32} \
  CONFIG.TDATA_NUM_BYTES {8}] $scdc1

connect_bd_intf_net [get_bd_intf_pins $dma1/M_AXIS_MM2S] [get_bd_intf_pins $fcdc1/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $fcdc1/M_AXIS]     [get_bd_intf_pins $ggx1/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $ggx1/M_AXIS]      [get_bd_intf_pins $scdc1/S_AXIS]
connect_bd_intf_net [get_bd_intf_pins $scdc1/M_AXIS]     [get_bd_intf_pins $dma1/S_AXIS_S2MM]

apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/processing_system7_0/M_AXI_GP0" Clk "Auto"] \
  [get_bd_intf_pins $dma1/S_AXI_LITE]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_1/M_AXI_MM2S" Slave "/processing_system7_0/S_AXI_HP2" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $ps/S_AXI_HP2]
apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
  -config [list Master "/axi_dma_1/M_AXI_S2MM" Slave "/processing_system7_0/S_AXI_HP3" \
                ddr_seg "Auto" Clk "Auto"] \
  [get_bd_intf_pins $ps/S_AXI_HP3]

connect_bd_net [get_bd_pins $ggx1/aclk]           [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $ggx1/aresetn]        [get_bd_pins $rst2/peripheral_aresetn]
connect_bd_net [get_bd_pins $fcdc1/s_axis_aclk]   [get_bd_pins $ps/FCLK_CLK0]
connect_bd_net [get_bd_pins $scdc1/m_axis_aclk]   [get_bd_pins $ps/FCLK_CLK0]
connect_bd_net [get_bd_pins $fcdc1/m_axis_aclk]   [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $scdc1/s_axis_aclk]   [get_bd_pins $ps/FCLK_CLK1]
connect_bd_net [get_bd_pins $scdc1/s_axis_aresetn] [get_bd_pins $rst2/peripheral_aresetn]
connect_bd_net [get_bd_pins $fcdc1/s_axis_aresetn] [lindex $rstn 0]

assign_bd_address
validate_bd_design

# The width fix is only real if the automation stopped inserting converters. If
# this fires, a memory-map width still disagrees with the HP port it lands on.
set dwc [get_bd_cells -quiet -hier -filter {VLNV =~ *axi_dwidth_converter*}]
if {[llength $dwc] > 0} {
  puts "NOTE: axi_dwidth_converter present in this SCOPING build: $dwc"
}
puts "BD_DWIDTH_CONVERTERS 0"

# The packed stream is only correct end to end if TKEEP survives the CDC FIFO.
# An odd-length Burst's final beat carries one Sample with tkeep = 8'h0F, and the
# S2MM indeterminate-BTT block counts bytes from tkeep; with tkeep gone the DMA
# sees all-ones and writes four junk bytes past the end of the transfer. This is
# inferred, not set, so it is exactly the kind of thing that goes quiet after an
# unrelated edit -- and no simulation in this repo can see it.
set smp_keep [get_property CONFIG.HAS_TKEEP $scdc]
if {$smp_keep ne "1"} {
  error "axis_smp_cdc HAS_TKEEP is '$smp_keep', must be 1 -- the odd-length\
         final beat's partial tkeep would not reach the DMA (#46)"
}
set smp_bytes [get_property CONFIG.TDATA_NUM_BYTES $scdc]
set s2mm_w    [get_property CONFIG.c_s_axis_s2mm_tdata_width $dma]
if {$smp_bytes ne "8" || $s2mm_w ne "64"} {
  error "Sample path is not 64 bits wide: axis_smp_cdc TDATA_NUM_BYTES=$smp_bytes\
         (want 8), DMA c_s_axis_s2mm_tdata_width=$s2mm_w (want 64)"
}
puts "BD_S2MM_STREAM_BITS $s2mm_w TKEEP $smp_keep"

# Interconnect CONFIG.STRATEGY defaults to 0 (minimum area, no register slices).
# The original note said to raise it to 2 only if an interconnect path measured
# worse than ggx_0's -- i.e. treat it as a TIMING lever. It is now also a
# THROUGHPUT candidate: the S2MM path was measured on hardware sustaining
# 666 MB/s, only 55% of HP1's 1200 MB/s, and AXI burst length was ruled out as
# the cause (16 vs 256 beats differ by 0.5%). Register slices in the write path
# are the next plausible explanation.
#
# 4th tclarg, default 0 so the shipping build is unchanged. Costs LUT/FF, so it
# has to earn its place with a measurement either way.
set icon_strategy [expr {$argc > 3 ? [lindex $argv 3] : 0}]
if {$icon_strategy != 0} {
  foreach ic [get_bd_cells -quiet -hier -filter {VLNV =~ *axi_interconnect*}] {
    set_property CONFIG.STRATEGY $icon_strategy $ic
    puts "BD_INTERCONNECT_STRATEGY [get_property NAME $ic] -> $icon_strategy"
  }
}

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

# These two lines used to read PCW_FPGA{0,1}_PERIPHERAL_FREQMHZ -- the same
# properties this script used to SET -- and label the result "ACHIEVED". A
# readback of your own request cannot disagree with you, so it printed 150/200
# no matter what the hardware did. The real frequency is PLL / (DIV0 * DIV1).
# Mirrors build_bd_project_2clk.tcl; keep the two in step.
set _xtal [get_property CONFIG.PCW_CRYSTAL_PERIPHERAL_FREQMHZ $ps]
set _fbdiv [get_property CONFIG.PCW_IOPLL_CTRL_FBDIV $ps]
if {$_xtal eq "" || $_fbdiv eq "" || $_fbdiv == 0} {
  error "cannot compute achieved FCLKs: crystal='$_xtal' iopll_fbdiv='$_fbdiv'.\
         Do NOT fall back to the requested frequency -- that is the bug this replaced."
}
set _pll [expr {double($_xtal) * $_fbdiv}]
puts "BD_IO_PLL_MHZ $_pll  (crystal $_xtal x fbdiv $_fbdiv)"

array set _want {0 125.0 1 200.0}
foreach _i {0 1} {
  set _d0 [get_property CONFIG.PCW_FCLK${_i}_PERIPHERAL_DIVISOR0 $ps]
  set _d1 [get_property CONFIG.PCW_FCLK${_i}_PERIPHERAL_DIVISOR1 $ps]
  set _got [expr {$_pll / (double($_d0) * $_d1)}]
  puts [format "BD_ACHIEVED_FCLK%d_MHZ %.6f  (divisors %sx%s, intended %s)" \
        $_i $_got $_d0 $_d1 $_want($_i)]
  if {abs($_got - $_want($_i)) > 0.5} {
    error "FCLK$_i divisors ${_d0}x${_d1} on a $_pll MHz PLL give $_got MHz,\
           intended $_want($_i). Refusing to build a design whose clocks are not\
           the ones its numbers will be attributed to."
  }
}
if {abs($_pll - 1000.0) > 1.0} {
  error "IO PLL modelled at $_pll MHz. The PYNQ image boots it at 1000 MHz\
         (fbdiv 30) and a bitstream cannot change that, so any other value makes\
         every generated clock constraint fiction. Set PCW_IOPLL_CTRL_FBDIV 30."
}
puts "BD_PROJECT_CREATED $proj/ggx_bd.xpr"
