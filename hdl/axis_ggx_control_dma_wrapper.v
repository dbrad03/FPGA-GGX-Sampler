`timescale 1ns / 1ps
`default_nettype none

// -----------------------------------------------------------------------------
// DMA-friendly wrapper for axis_ggx_control.
//
// Command stream format on S_AXIS (3 beats, 64-bit each):
//   Beat0: {start_index[15:0], burst_len[15:0], seed_base[31:0]}   TLAST=0
//          with TLAST=1 here instead, it is a complete MATTE Command
//   Beat1: {view_y[31:0], view_x[31:0]}                       TLAST=0
//   Beat2: {alpha[31:0], view_z[31:0]}                        TLAST=1
//
// Output stream on M_AXIS (DMA-facing), 64 bits carrying TWO Samples:
//   Beat : {Sample 2k+1 [31:0], Sample 2k [31:0]}   tkeep = 8'hFF
//   Final beat of an odd-length Burst: {32'b0, Sample N-1}, tkeep = 8'h0F
//   TLAST asserted on the final beat of the Burst.
//
// PACKING (issue #46). This is a BANDWIDTH change and only a bandwidth change.
// One Lane produces 4 B/Sample at 200 MHz = 800 MB/s, and a 32-bit S2MM stream
// clocked at the 150 MHz infrastructure clock sinks only 600 MB/s, so a quarter
// of the sampler was thrown away. Two Samples per 64-bit beat sinks 1200 MB/s
// and moves the binding constraint off this stream. It does NOT remove the
// DataMover realigner -- that is gated on `indet_btt_enabled OR dre_included OR
// gp_sf_included` with no width term, and Simple DMA mode forces indet_btt.
//
// ODD SAMPLE COUNTS END ON A PARTIAL BEAT, tkeep = 8'h0F, rather than being
// padded out with a junk Sample. The S2MM indeterminate-BTT store-and-forward
// block derives each beat's byte count from tkeep (contiguous from the LSB;
// sparse strobes count as zero) and reports the total in S2MM_LENGTH, so the
// host reads back exactly 4*(burst_len+1) bytes. Padding would instead put four
// bytes MORE on the stream than the Command's BTT -- the S2MM overlength
// condition -- and hand the host a Sample it must know to discard.
//
// WIDTH HISTORY (read before widening this again). This wrapper used to declare
// M_AXIS_TDATA_WIDTH = 128 and instantiate axis_ggx_control at 96, from the
// pre-ADR-0001 days when a Sample was {hz,hy,hx} Q1.31. Oct32 made the payload
// 32 bits and the wrapper was never narrowed, so 96 of every 128 bits reaching
// DDR were hardwired zero. That dead width was not free: it forced the BD's
// crossbar to 128 bits, which forced a 128->64 axi_dwidth_converter down to the
// 64-bit S_AXI_HP port, and that converter held the worst path in the whole
// in-context design (-2.083 ns at 4a507af).
//
// The stream is 64 bits because that is TWO Samples of payload -- still no
// padding. The 96 dead bits do not come back. The DMA's MEMORY-MAP width stays
// 64 to match S_AXI_HP1, which now equals the stream width; stream width and
// memory-map width remain independent parameters and the DMA only requires
// memory map >= stream.
// -----------------------------------------------------------------------------
module axis_ggx_control_dma_wrapper #
(
  parameter S_AXIS_TDATA_WIDTH = 64,
  // 64 is the only supported value: the packer below is 2:1, not N:1. The block
  // design does not override this, so the default is what reaches hardware.
  parameter M_AXIS_TDATA_WIDTH = 64
)
(
  input  wire                         aclk,
  input  wire                         aresetn,

  // AXI4-Stream Slave (from DMA MM2S)
  input  wire [S_AXIS_TDATA_WIDTH-1:0] s_axis_tdata,
  input  wire [(S_AXIS_TDATA_WIDTH/8)-1:0] s_axis_tkeep,
  input  wire                         s_axis_tvalid,
  output wire                         s_axis_tready,
  input  wire                         s_axis_tlast,

  // AXI4-Stream Master (to DMA S2MM)
  output wire [M_AXIS_TDATA_WIDTH-1:0] m_axis_tdata,
  output wire [(M_AXIS_TDATA_WIDTH/8)-1:0] m_axis_tkeep,
  output wire                         m_axis_tvalid,
  input  wire                         m_axis_tready,
  output wire                         m_axis_tlast
);

  // ---------------------------------------------------------------------------
  // Input skid (DMA MM2S -> GGX control)
  // ---------------------------------------------------------------------------
  wire [S_AXIS_TDATA_WIDTH-1:0]           cmd_tdata;
  wire [(S_AXIS_TDATA_WIDTH/8)-1:0]       cmd_tkeep;
  wire                                     cmd_tvalid;
  wire                                     cmd_tready;
  wire                                     cmd_tlast;

  axis_skid_buffer #(
    .C_S00_AXIS_TDATA_WIDTH(S_AXIS_TDATA_WIDTH),
    .C_M00_AXIS_TDATA_WIDTH(S_AXIS_TDATA_WIDTH)
  ) u_cmd_skid (
    .s00_axis_aclk(aclk),
    .s00_axis_aresetn(aresetn),
    .s00_axis_tlast(s_axis_tlast),
    .s00_axis_tvalid(s_axis_tvalid),
    .s00_axis_tdata(s_axis_tdata),
    .s00_axis_tstrb(s_axis_tkeep),
    .s00_axis_tready(s_axis_tready),

    .m00_axis_aclk(aclk),
    .m00_axis_aresetn(aresetn),
    .m00_axis_tready(cmd_tready),
    .m00_axis_tvalid(cmd_tvalid),
    .m00_axis_tlast(cmd_tlast),
    .m00_axis_tdata(cmd_tdata),
    .m00_axis_tstrb(cmd_tkeep)
  );

  // Internal GGX output is one 32-bit Oct32 word {w_field, u_field} (ADR-0001).
  localparam GGX_OUT_W = 32;

  wire [GGX_OUT_W-1:0] ggx_m_axis_tdata;
  wire ggx_m_axis_tvalid;
  wire ggx_m_axis_tready;
  wire ggx_m_axis_tlast;
  wire [(GGX_OUT_W/8)-1:0] ggx_m_axis_tstrb;

  axis_ggx_control #(
    .C_S00_AXIS_TDATA_WIDTH(S_AXIS_TDATA_WIDTH),
    .C_M00_AXIS_TDATA_WIDTH(GGX_OUT_W),
    .FRAC_BITS(32)
  ) u_axis_ggx_control (
    .s00_axis_aclk(aclk),
    .s00_axis_aresetn(aresetn),
    .s00_axis_tlast(cmd_tlast),
    .s00_axis_tvalid(cmd_tvalid),
    .s00_axis_tdata(cmd_tdata),
    .s00_axis_tstrb(cmd_tkeep),
    .s00_axis_tready(cmd_tready),

    .m00_axis_aclk(aclk),
    .m00_axis_aresetn(aresetn),
    .m00_axis_tready(ggx_m_axis_tready),
    .m00_axis_tvalid(ggx_m_axis_tvalid),
    .m00_axis_tlast(ggx_m_axis_tlast),
    .m00_axis_tdata(ggx_m_axis_tdata),
    .m00_axis_tstrb(ggx_m_axis_tstrb)
  );

  // ---------------------------------------------------------------------------
  // 2:1 Sample packer + output skid (GGX control -> DMA S2MM)
  // ---------------------------------------------------------------------------
  // Gathers two consecutive 32-bit Samples into one 64-bit beat, low half
  // first. Purely a gather -- no elastic storage of its own beyond the one held
  // Sample, and the existing output skid still provides the elasticity, so this
  // adds no new buffering primitive to the Ready chain.
  //
  // pack_half is the only state: 0 means "no Sample held", 1 means "the low
  // half of the beat being assembled is in pack_lo".
  //
  //   pack_half=0, !tlast : swallow the Sample into pack_lo, emit nothing
  //   pack_half=0,  tlast : the odd tail -- emit it alone, tkeep 8'h0F
  //   pack_half=1         : emit {this Sample, pack_lo}, tkeep 8'hFF
  //
  // Flushing at TLAST in the pack_half=0 case is what keeps Bursts independent.
  // A packer that held the Sample instead would pair the last Sample of an
  // odd-length Burst with the first Sample of the next Command and shift every
  // Sample after that boundary by one.
  localparam PACK_W    = 2 * GGX_OUT_W;      // 64
  localparam PACK_KEEP = PACK_W / 8;         // 8

  // The packer is 2:1, not N:1, so PACK_W is derived from the payload and not
  // from the parameter. If someone overrides M_AXIS_TDATA_WIDTH the two stop
  // agreeing and the skid buffer would silently truncate or zero-extend every
  // beat -- the same class of bug as the 128/96 mismatch in WIDTH HISTORY, which
  // was invisible for an entire ADR. Elaboration is the right place to catch it:
  // the block design does not set this parameter, so no bench can see a BD that
  // starts to.
  //
  // The bad case instantiates a module that does not exist, so elaboration fails
  // with the missing module's NAME as the error message. Blunt, but it is the
  // one construct both Icarus and Vivado reject identically, and the name is the
  // diagnostic. (A reversed-range wire does not work: [-1:0] is a legal 2-bit
  // vector, so that version of this guard silently passed -- checked, not
  // assumed.)
  generate
    if (M_AXIS_TDATA_WIDTH != PACK_W) begin : gen_bad_width
      M_AXIS_TDATA_WIDTH_must_equal_64_the_packer_is_2_to_1 u_width_error ();
    end
  endgenerate

  reg                  pack_half;
  reg [GGX_OUT_W-1:0]  pack_lo;

  // The swallow case takes the Sample unconditionally: it goes into a register
  // that is by construction empty, so it does not need the downstream ready and
  // must not wait for it. Only a Sample that actually produces a beat is gated
  // on pack_tready.
  //
  // ADR-0003 AND THIS MUX. The rule is "a tready may cross at most one core
  // boundary combinationally", and this does not add one: m_axis_tready already
  // reached axis_ggx_control through u_out_skid (axis_skid_buffer's ready is
  // combinational -- it is NOT a Cut, axis_fifo_2deep is), and the packer adds a
  // LUT inside that existing hop rather than a second hop. No cut is therefore
  // required by the rule. What it does add is ggx_m_axis_tlast into the ready
  // cone; that is a registered output of u_reproject_normalize, so it is a fanin
  // from a flip-flop and not another chain hop.
  //
  // ADR-0003 is explicit that this is "a property of the routed netlist, not of
  // the source" and that the measurement, not the source, is the evidence.
  // IT IS MEASURED (vivado/ready_path_query.tcl, 2026-08-05, Performance_Explore):
  //
  //   worst path through ggx_m_axis_tready: +0.466, 3 logic levels,
  //   logic 0.828 / datapath 4.132 (80% route)
  //   u_reproject_normalize/m00_axis_tlast_reg/C -> FSM_onehot_state_reg[3]/CE
  //
  // The startpoint being a FLIP-FLOP is the half of the argument above that
  // actually needed checking, and the endpoint is the control FSM's clock enable
  // -- the pipe_en fanout ADR-0003 was written about. +0.466 against a design
  // WNS of +0.076 means this mux costs something, and that something is not on
  // the critical path. Re-measure if the worst path migrates into this cone.
  wire pack_swallow = (pack_half == 1'b0) && !ggx_m_axis_tlast;

  wire                   pack_tvalid;
  wire                   pack_tready;
  wire [PACK_W-1:0]      pack_tdata;
  wire [PACK_KEEP-1:0]   pack_tkeep;
  wire                   pack_tlast;

  assign pack_tvalid       = ggx_m_axis_tvalid && !pack_swallow;
  assign ggx_m_axis_tready = pack_swallow || pack_tready;

  assign pack_tdata = pack_half ? {ggx_m_axis_tdata, pack_lo}
                                : {{GGX_OUT_W{1'b0}}, ggx_m_axis_tdata};
  assign pack_tkeep = pack_half ? {PACK_KEEP{1'b1}}
                                : {{(PACK_KEEP/2){1'b0}}, {(PACK_KEEP/2){1'b1}}};
  assign pack_tlast = ggx_m_axis_tlast;

  always @(posedge aclk) begin
    if (!aresetn) begin
      pack_half <= 1'b0;
      pack_lo   <= {GGX_OUT_W{1'b0}};
    end else if (ggx_m_axis_tvalid && ggx_m_axis_tready) begin
      if (pack_half == 1'b0) begin
        pack_lo   <= ggx_m_axis_tdata;
        // TLAST here already flushed as a partial beat, so nothing is held.
        pack_half <= !ggx_m_axis_tlast;
      end else begin
        pack_half <= 1'b0;
      end
    end
  end

  axis_skid_buffer #(
    .C_S00_AXIS_TDATA_WIDTH(M_AXIS_TDATA_WIDTH),
    .C_M00_AXIS_TDATA_WIDTH(M_AXIS_TDATA_WIDTH)
  ) u_out_skid (
    .s00_axis_aclk(aclk),
    .s00_axis_aresetn(aresetn),
    .s00_axis_tlast(pack_tlast),
    .s00_axis_tvalid(pack_tvalid),
    .s00_axis_tdata(pack_tdata),
    .s00_axis_tstrb(pack_tkeep),
    .s00_axis_tready(pack_tready),

    .m00_axis_aclk(aclk),
    .m00_axis_aresetn(aresetn),
    .m00_axis_tready(m_axis_tready),
    .m00_axis_tvalid(m_axis_tvalid),
    .m00_axis_tlast(m_axis_tlast),
    .m00_axis_tdata(m_axis_tdata),
    .m00_axis_tstrb(m_axis_tkeep)
  );

endmodule

`default_nettype wire
