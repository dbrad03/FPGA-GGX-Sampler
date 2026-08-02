`timescale 1ns / 1ps
`default_nettype none

module axis_ggx_reproject_normalize #
  (
    parameter integer C_S00_AXIS_TDATA_WIDTH = 352,
    parameter integer C_M00_AXIS_TDATA_WIDTH = 32,   // Oct32: {w_field, u_field}
    parameter integer FRAC_BITS              = 32
  )
  (
    // Ports of Axi Slave Bus Interface S00_AXIS
    input  wire s00_axis_aclk,
    input  wire s00_axis_aresetn,
    input  wire s00_axis_tlast,
    input  wire s00_axis_tvalid,
    // {Vh(96), T2(96), T1(96), {t2,t1}(64)}
    input  wire [C_S00_AXIS_TDATA_WIDTH-1:0] s00_axis_tdata,
    input  wire [(C_S00_AXIS_TDATA_WIDTH/8)-1:0] s00_axis_tstrb,
    output logic s00_axis_tready,

    // Ports of Axi Master Bus Interface M00_AXIS
    input  wire m00_axis_aclk,
    input  wire m00_axis_aresetn,
    input  wire m00_axis_tready,
    output logic m00_axis_tvalid,
    output logic m00_axis_tlast,
    // Oct32: {w_field[15:0], u_field[15:0]} -- see ADR-0001. NOT a half-vector.
    output logic [C_M00_AXIS_TDATA_WIDTH-1:0] m00_axis_tdata,
    output logic [(C_M00_AXIS_TDATA_WIDTH/8)-1:0] m00_axis_tstrb
  );

  // These two are ELASTIC buffers: they need only EXCEED the latency they span
  // (one entry per beat that can be in flight), unlike the exact-match sideband
  // delay lines inside the cores. The bound comes from the package; the depth
  // stays an explicit power-of-two choice with headroom above it.
  // See docs/adr/0002-latency-package-is-law.md.

  // META0 spans u_sqrt_t3 AND the ready-cut FIFO on its output (u_sqrt_out_fifo,
  // see "Cutting the b-side ready chain" below). The cut sits BEHIND the core
  // rather than in front of it, but the span arithmetic is the same one
  // `fifo_2deep_span` exists for: the beats inside the sqrt, plus the beat in
  // flight through the cut, plus the two parked in it.
  localparam int META0_MIN_DEPTH =
      ggx_latency_pkg::elastic_min_depth(
          ggx_latency_pkg::fifo_2deep_span(ggx_latency_pkg::SQRT_LATENCY_INST)); // 30
  localparam int META0_DEPTH = 128;
  localparam int META0_AW    = $clog2(META0_DEPTH);

  // META1 spans the output block. That used to be norm3 (151 cycles); it is now
  // the Oct32 encoder. If this FIFO overflows, its TLAST tracking emits a
  // spurious TLAST. The depth is left at 256 -- it is a power-of-two ring
  // buffer with headroom either way, and shrinking it is an area decision for
  // the multi-Lane bin-pack, not part of deleting the normalize.
  //
  // The bound is the encoder's CAPACITY, not its latency (issue #33). Its
  // dividers went rigid, so beats now queue in their output rings under
  // backpressure instead of stalling in place: 85 cycles of pipeline, but up to
  // 213 beats resident. Sizing this against the latency would have left it
  // bounded against a fiction -- exactly what ADR-0002 exists to prevent, and
  // it would have held right up until something downstream backpressured hard.
  // (84/212/213 before issue #32 added the encoder's fold stage.)
  localparam int META1_MIN_DEPTH =
      ggx_latency_pkg::elastic_min_depth(
          ggx_latency_pkg::oct32_encode_capacity(ggx_latency_pkg::OCT32_DIV_WIDTH,
                                                 ggx_latency_pkg::OCT32_DIV_FRAC)); // 214
  localparam int META1_DEPTH = 256;
  localparam int META1_AW    = $clog2(META1_DEPTH);

  initial begin
    if (META0_DEPTH < META0_MIN_DEPTH)
      $fatal(1, "axis_ggx_reproject_normalize: META0_DEPTH=%0d is below the %0d entries needed to span the sqrt latency of %0d plus the ready-cut FIFO on its output",
             META0_DEPTH, META0_MIN_DEPTH, ggx_latency_pkg::SQRT_LATENCY_INST);
    if (META1_DEPTH < META1_MIN_DEPTH)
      $fatal(1, "axis_ggx_reproject_normalize: META1_DEPTH=%0d is below the %0d entries needed to span the Oct32 encoder's capacity (its latency is %0d, but its rigid dividers queue behind it)",
             META1_DEPTH, META1_MIN_DEPTH, ggx_latency_pkg::OCT32_ENCODE_LATENCY_INST);
  end

  localparam logic [31:0] ONE_UQ0_32 = 32'hFFFF_FFFF;
  localparam logic signed [31:0] ONE_Q1 = 32'sh7FFF_FFFF;
  localparam logic signed [31:0] NEG_ONE_Q1 = 32'sh8000_0000;

  // ---------------------------------------------------------------------------
  // Round-half-up operand narrowing.
  //
  // Plain bit-slicing truncates toward -inf, so the quantisation error is not
  // zero-mean: measured on the full pipeline it showed up as a systematic bias
  // (mean_signed z = -1.4e-05, ~97% of total error) that Monte Carlo averaging
  // will NOT remove, unlike random noise. Adding the MSB of the discarded field
  // makes the error zero-mean. The cost is an increment on the narrowed value,
  // not a full-width add, which keeps the DSP input path cheap. The equality
  // guard stops the increment overflowing the narrowed width at top of range.
  // ---------------------------------------------------------------------------
  function automatic logic signed [17:0] rnd_s18(input logic signed [31:0] a);
    logic signed [17:0] t;
    begin
      t = $signed(a[31:14]);
      rnd_s18 = (a[13] && t != 18'sh1FFFF) ? t + 18'sh00001 : t;
    end
  endfunction

  function automatic logic signed [24:0] rnd_s25(input logic signed [31:0] a);
    logic signed [24:0] t;
    begin
      t = $signed(a[31:7]);
      rnd_s25 = (a[6] && t != 25'sh0FFFFFF) ? t + 25'sh0000001 : t;
    end
  endfunction

  function automatic logic signed [31:0] satq131(input logic signed [63:0] val);
    begin
      if (val > $signed(64'sh0000_0000_7FFF_FFFF)) satq131 = ONE_Q1;
      else if (val < $signed(64'shFFFF_FFFF_8000_0000)) satq131 = NEG_ONE_Q1;
      else satq131 = val[31:0];
    end
  endfunction

  // Narrow saturation on a 34-bit Q1.31 accumulator (the wide 64-bit satq131 is
  // unnecessary once the sum is width-reduced to 34 bits).
  function automatic logic signed [31:0] satq131_34(input logic signed [33:0] val);
    begin
      if (val > $signed(34'sh0_7FFF_FFFF)) satq131_34 = ONE_Q1;
      else if (val < $signed(34'sh3_8000_0000)) satq131_34 = NEG_ONE_Q1;
      else satq131_34 = val[31:0];
    end
  endfunction

  // Quantized to a single DSP48E1 (18b x 25b), same as sq_q131_to_q262 below.
  // A full 32x32 product needs a 4-DSP cascade whose A->PCOUT delay is 4.21 ns
  // with zero logic levels, so it cannot be pipelined below the 5 ns target --
  // it has to be narrowed instead. Q1.31 x Q1.31 -> Q2.62, low bits zero-filled.
  function automatic logic signed [63:0] mul_q131_q131_to_q262(
    input logic signed [31:0] q131_a,
    input logic signed [31:0] q131_b
  );
    logic signed [17:0] a_18;       // Q1.17
    logic signed [24:0] b_25;       // Q1.24
    logic signed [42:0] prod_q2_41; // Q2.41
    begin
      a_18       = rnd_s18(q131_a);
      b_25       = rnd_s25(q131_b);
      prod_q2_41 = a_18 * b_25;                       // Q1.17 * Q1.24 -> Q2.41
      mul_q131_q131_to_q262 = 64'(prod_q2_41) <<< 21; // Q2.41 -> Q2.62
    end
  endfunction

  // Operands ALREADY narrowed+rounded upstream (registered), so only a clean
  // reg -> DSP path remains. Q1.17 x Q1.24 -> Q2.62.
  function automatic logic signed [63:0] mul_pre_q131_q131_to_q262(
    input logic signed [17:0] a_18,
    input logic signed [24:0] b_25
  );
    logic signed [42:0] prod_q2_41;
    begin
      prod_q2_41 = a_18 * b_25;
      mul_pre_q131_q131_to_q262 = 64'(prod_q2_41) <<< 21;
    end
  endfunction

  // Same product, carried at its natural 43-bit Q2.41 instead of zero-inflated to
  // Q2.62. The old form's low 21 bits were always zero; scale_q241_to_q131 below
  // re-indexes by -21. Used by the b-section's 18 product registers -- shrinks
  // those registers and their (congested) nets with zero accuracy change.
  function automatic logic signed [42:0] mul_pre_q131_q131_to_q241(
    input logic signed [17:0] a_18,
    input logic signed [24:0] b_25
  );
    begin
      mul_pre_q131_q131_to_q241 = a_18 * b_25; // Q1.17 * Q1.24 -> Q2.41
    end
  endfunction

  // Quantized square: truncate the operand to 18b and 25b so the product fits
  // ONE DSP48E1 (auto AREG/MREG/PREG, no fabric cascade). Q1.31 -> Q2.62 with
  // the low bits zero-filled. Both truncations keep the operand's sign, so the
  // result stays non-negative exactly as a true square does.
  function automatic logic signed [63:0] sq_q131_to_q262(
    input logic signed [31:0] q131
  );
    logic signed [17:0] a_18;       // Q1.17
    logic signed [24:0] b_25;       // Q1.24
    logic signed [42:0] prod_q2_41; // Q2.41
    begin
      a_18       = rnd_s18(q131);
      b_25       = rnd_s25(q131);
      prod_q2_41 = a_18 * b_25;                 // Q1.17 * Q1.24 -> Q2.41
      sq_q131_to_q262 = 64'(prod_q2_41) <<< 21; // Q2.41 -> Q2.62
    end
  endfunction

  // Q2.41 product -> Q1.31. Re-indexed by -21 from the old Q2.62 scale: the two
  // sign/guard bits are [42:41] (were [63:62]), and the [41:10] slice is exactly
  // the old [62:31]. Only overflow is [42:41]==2'b01 (INT_MIN*INT_MIN -> positive,
  // clamp to ONE_Q1); negative overflow cannot occur (inputs in [-1,1)).
  function automatic logic signed [31:0] scale_q241_to_q131(
    input logic signed [42:0] prod_q241
  );
    begin
      if (prod_q241[42:41] == 2'b01)
        scale_q241_to_q131 = ONE_Q1;
      else
        scale_q241_to_q131 = $signed(prod_q241[41:10]);
    end
  endfunction

  function automatic logic signed [31:0] uq032_to_q131(input logic [31:0] uq032);
    logic [32:0] uq_plus_one;
    logic [31:0] q131_u;
    begin
      uq_plus_one = {1'b0, uq032} + 33'd1;
      q131_u = uq_plus_one[32:1];
      uq032_to_q131 = q131_u[31] ? ONE_Q1 : $signed(q131_u);
    end
  endfunction

  // --------------------------------------------------------------------------
  // Stage A0: Capture input sample
  // Stage A1A: Register raw signed t1^2 and t2^2
  // Stage A1: Register unsigned t1^2 and t2^2
  // Stage A2: Register sqrt argument t3 = max(0, 1 - t1^2 - t2^2)
  // --------------------------------------------------------------------------
  // Stage A0I: capture the slave port, and NOTHING else (issue #35).
  //
  // s00_axis_tdata arrives from u_skid_proj, an axis_fifo_2deep whose storage
  // Vivado infers as distributed RAM -- m_axis_tdata is a RAMD32 read addressed
  // by the FIFO's registered rd_ptr, so a consumer's cycle does not start at
  // zero. Measured on the routed netlist at 9fceeb1: rd_ptr's clock-to-out, its
  // 1.160 ns route to 68 RAM address pins, the RAMD32 read and the 0.969 ns
  // route off it spend 2.737 ns before the consumer's first LUT. A0 then ran
  // the round-half-up narrowing (2 LUT6, 1 LUT4 and SEVEN CARRY4) in what was
  // left, for a 5.344 ns path at -0.366 -- the same "RAM read sharing a cycle
  // with arithmetic" shape as issues #24 and #33, and two more carry chains
  // than the five that made #25 the design's worst path.
  //
  // A0I is that read's own cycle: a flop with no logic in front of it. The
  // rounding below now starts from a0i_data, a flip-flop output, and gets the
  // whole cycle it needs. Costs one cycle of Per-sample LATENCY; II=1 is
  // unaffected (this is an ordinary elastic stage) and no exact-match sideband
  // spans it -- meta0 and meta1 are elastic, keyed on fire signals, and both
  // sit downstream of the sqrt. Arithmetic and Q-formats are unchanged.
  logic a0i_valid, a0i_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a0i_data;

  logic a0_valid, a0_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a0_data;
  // t1/t2 pre-narrowed+rounded as A0 captures a0i_data, so the A1A square is a
  // clean reg -> DSP multiply (round-half-up carry rides the A0 capture path).
  // KEEP is what makes that true in the netlist: without it synthesis absorbs
  // all four into the DSP48E1's pre-adder register (routed cell: ADREG=1
  // USE_DPORT=1, zero a0_t*_r* flops in fabric), which deletes the reg -> DSP
  // hop and leaves the Cut's distributed-RAM read, the round-half-up
  // conditioning and the DSP's 1.756 ns A-port setup sharing one cycle. Held
  // in fabric that work spans the two cycles the RTL already gave it.
  // Arithmetic, Q-formats and cycle count unchanged. Was WNS -1.045 absorbed
  // (28489e4), -0.764 held in fabric (504f007) -- same lever as the `keep` on
  // b0_t1_s/b0_t2_s/b0_t3_s below.
  (* keep = "true" *) logic signed [17:0] a0_t1_r18, a0_t2_r18;
  (* keep = "true" *) logic signed [24:0] a0_t1_r25, a0_t2_r25;
  // Stage A0P (issue #40): one dedicated operand register pair per multiply,
  // for the DSP to absorb as AREG/BREG. Same stage B0P below already is, and
  // the same one #34 added to norm3 as 00p/s3p.
  //
  // Without it these two DSPs routed AREG=0 BREG=0 MREG=0, and with no register
  // anywhere between the operand pin and the array, the whole 18x25 multiply
  // sat inside the pin's SETUP requirement: 3.722 ns of a 5 ns period, leaving
  // 1.19 ns for clock-to-Q plus route against a measured 1.295 ns. That was 16
  // failing endpoints at zero logic levels -- nothing on the path to pipeline,
  // because the path is a flop, a wire and a setup arc.
  //
  // Note what this is NOT: a0_t*_r18/r25 above stay under `keep`. #24 measured
  // that letting the DSP eat THOSE costs 0.281 ns, because it deletes the
  // reg -> DSP hop the RTL already paid a cycle for. The DSP needs a register
  // of its own to absorb, which is what these are -- fanout-1, no other reader.
  logic signed [17:0] a0p_t1_a, a0p_t2_a;
  logic signed [24:0] a0p_t1_b, a0p_t2_b;
  logic a0p_valid, a0p_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a0p_data;
  logic a1a_valid, a1a_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a1a_data;
  logic signed [63:0] a1a_t1_sq_q262_s, a1a_t2_sq_q262_s;
  logic a1_valid, a1_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a1_data;
  logic [63:0] a1_t1_sq_q262_u, a1_t2_sq_q262_u;
  // Stage A1B: register the t1^2+t2^2 sum so the wide add and the (1-sum)
  // subtract in A2 no longer chain in a single cycle.
  logic a1b_valid, a1b_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a1b_data;
  logic        a1b_sum_ge_one;
  logic [31:0] a1b_sum_uq032;
  logic a2_valid, a2_last;
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] a2_data;
  logic [31:0] a2_t3_arg_uq032;

  wire a0_to_a1;
  wire a0i_to_a0;
  wire a0i_ready;
  wire a0_ready;
  wire a0_to_a0p;
  wire a0p_ready;
  wire a0p_to_a1a;
  wire a1a_ready;
  wire a1a_to_a1;
  wire a1_ready;
  wire a1_to_a1b;
  wire a1b_ready;
  wire a1b_to_a2;
  wire a2_to_sqrt;
  wire a2_ready;
  wire s00_axis_fire = s00_axis_tvalid && s00_axis_tready;

  wire signed [63:0] a1a_t1_sq_q262_s_w = mul_pre_q131_q131_to_q262(a0p_t1_a, a0p_t1_b);
  wire signed [63:0] a1a_t2_sq_q262_s_w = mul_pre_q131_q131_to_q262(a0p_t2_a, a0p_t2_b);
  // t1^2 and t2^2 are non-negative for any input (even (-1.0)^2 = +1.0), so the
  // old sign-bit clamp to zero was dead logic on a register reset path; drop it.
  wire [63:0] a1_t1_sq_q262_u_w = $unsigned(a1a_t1_sq_q262_s);
  wire [63:0] a1_t2_sq_q262_u_w = $unsigned(a1a_t2_sq_q262_s);

  // A1B combinational: sum of the two squares.
  wire [64:0] a1b_sum_q262_w   = {1'b0, a1_t1_sq_q262_u} + {1'b0, a1_t2_sq_q262_u};
  wire        a1b_sum_ge_one_w = |a1b_sum_q262_w[64:62];
  wire [31:0] a1b_sum_uq032_w  = a1b_sum_q262_w[61:30];

  // A2 combinational: 1 - sum (clamped to 0 when sum >= 1).
  wire [31:0] a2_t3_arg_uq032_w = a1b_sum_ge_one ? 32'd0 : (ONE_UQ0_32 - a1b_sum_uq032);

  wire sqrt_in_ready;
  wire sqrt_in_fire;
  wire sqrt_out_valid;
  wire [31:0] sqrt_out_uq032;
  logic sqrt_out_ready;

  // Output side of the ready cut (u_sqrt_out_fifo below). `b0_ready` is the head
  // of the b-side ready chain and is driven further down with the rest of it;
  // it is declared here because the cut consumes it.
  wire        sqrt_out_fifo_ready;
  wire        b0_in_valid;
  wire [31:0] b0_in_uq032;
  wire        b0_ready;

  // sqrt input skid FIFO: registers the ready path so the upstream A-stage
  // backpressure no longer depends combinationally on the sqrt's ready. The
  // FIFO carries the {metadata, t3_arg} pair, so the metadata written into
  // meta0 stays aligned with the t3_arg entering the sqrt.
  wire         a2_fifo_ready;
  wire         fifo_sqrt_valid;
  wire         fifo_sqrt_last;
  wire [383:0] fifo_sqrt_data;

  assign a0i_to_a0 = a0i_valid && a0_ready;
  assign a0i_ready = !a0i_valid || a0i_to_a0;
  assign a0_to_a0p = a0_valid && a0p_ready;
  assign a0_ready = !a0_valid || a0_to_a0p;
  assign a0p_to_a1a = a0p_valid && a1a_ready;
  assign a0p_ready = !a0p_valid || a0p_to_a1a;
  assign a1a_to_a1 = a1a_valid && a1_ready;
  assign a1a_ready = !a1a_valid || a1a_to_a1;
  assign a1_to_a1b = a1_valid && a1b_ready;
  assign a1_ready = !a1_valid || a1_to_a1b;
  assign a1b_to_a2 = a1b_valid && a2_ready;
  assign a1b_ready = !a1b_valid || a1b_to_a2;
  assign a2_to_sqrt = a2_valid && a2_fifo_ready;
  assign a2_ready = !a2_valid || a2_to_sqrt;
  assign s00_axis_tready = a0i_ready;
  assign sqrt_in_fire = fifo_sqrt_valid && sqrt_in_ready;

  axis_fifo_2deep #(
    .DATA_WIDTH(384)
  ) u_sqrt_fifo (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .s_axis_tvalid(a2_valid),
    .s_axis_tready(a2_fifo_ready),
    .s_axis_tdata({a2_data, a2_t3_arg_uq032}),
    .s_axis_tlast(a2_last),
    .m_axis_tvalid(fifo_sqrt_valid),
    .m_axis_tready(sqrt_in_ready),
    .m_axis_tdata(fifo_sqrt_data),
    .m_axis_tlast(fifo_sqrt_last)
  );

  axis_fixed_sqrt #(
    .FRAC_BITS(FRAC_BITS),
    .SIG_BITS(24)
  ) u_sqrt_t3 (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b0),
    .s00_axis_tvalid(fifo_sqrt_valid),
    .s00_axis_tdata(fifo_sqrt_data[31:0]),
    .s00_axis_tstrb('1),
    .s00_axis_tready(sqrt_in_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(sqrt_out_ready),
    .m00_axis_tvalid(sqrt_out_valid),
    .m00_axis_tlast(),
    .m00_axis_tdata(sqrt_out_uq032), // here
    .m00_axis_tstrb()
  );

  // --------------------------------------------------------------------------
  // Cutting the b-side ready chain.
  //
  // `sqrt_out_ready` used to be `b0_ready` directly, and `b0_ready` is the far
  // end of EIGHT combinational ready hops -- b2 -> b1c -> b1b -> b1 -> b1p ->
  // b1a -> b0p -> b0 (see the assigns below). u_sqrt_t3 then passed it straight
  // through (`pipe_en = m00_axis_tready || !m00_axis_tvalid`, and
  // `s00_axis_tready = pipe_en`) onto `sqrt_in_ready` -- a net with FANOUT 879,
  // which drives every meta0 write-enable and every clock enable in the sqrt.
  //
  // Routed at `1b29990` that chain owned 21 of the design's 29 failing
  // endpoints, all of them ~80% ROUTE at 2-3 logic levels:
  //   b1b_valid_reg -> b0_t3_s_reg[6]/R                    -0.083
  //   b1b_valid_reg -> meta0_data_reg_*/RAM?/WE  (x16)     -0.047
  //   u_norm_fifo ready -> b1_h*_t1_reg[*]/CE    (x4)      -0.018
  // MAX_FANOUT is NOT the lever here -- #31 and #33 both measured that. The
  // lever is a registered-ready cut, and axis_fifo_2deep is the one this design
  // uses for it (ADR-0003; axis_skid_buffer is not a cut, its ready is still
  // combinational).
  //
  // The cut carries the sqrt RESULT only, not the metadata: meta0 is elastic
  // and keyed on fire signals, so it simply advances one beat later. Its depth
  // bound grows by the cut's latency + depth, which is what `fifo_2deep_span`
  // at the top of the file now accounts for.
  //
  // Costs one cycle of Per-sample LATENCY; II=1 is unaffected, and no
  // exact-match sideband spans it (meta0 and meta1 are both elastic, and both
  // are keyed on fires that move with the cut).
  // --------------------------------------------------------------------------
  axis_fifo_2deep #(
    .DATA_WIDTH(32)
  ) u_sqrt_out_fifo (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .s_axis_tvalid(sqrt_out_valid),
    .s_axis_tready(sqrt_out_fifo_ready),
    .s_axis_tdata(sqrt_out_uq032),
    .s_axis_tlast(1'b0),          // TLAST rides meta0, not the sqrt result
    .m_axis_tvalid(b0_in_valid),
    .m_axis_tready(b0_ready),
    .m_axis_tdata(b0_in_uq032),
    .m_axis_tlast()
  );

  wire sqrt_out_fire;

  // A0I: the skid FIFO's RAM read, and nothing else, in its own cycle.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a0i_valid <= 1'b0;
      a0i_last <= 1'b0;
      a0i_data <= '0;
    end else begin
      if (s00_axis_fire) begin
        a0i_valid <= 1'b1;
        a0i_last <= s00_axis_tlast;
        a0i_data <= s00_axis_tdata;
      end else if (a0i_to_a0) begin
        a0i_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a0_valid <= 1'b0;
      a0_last <= 1'b0;
      a0_data <= '0;
      a0_t1_r18 <= '0; a0_t2_r18 <= '0;
      a0_t1_r25 <= '0; a0_t2_r25 <= '0;
    end else begin
      if (a0i_to_a0) begin
        a0_valid <= 1'b1;
        a0_last <= a0i_last;
        a0_data <= a0i_data;
        a0_t1_r18 <= rnd_s18($signed(a0i_data[31:0]));
        a0_t1_r25 <= rnd_s25($signed(a0i_data[31:0]));
        a0_t2_r18 <= rnd_s18($signed(a0i_data[63:32]));
        a0_t2_r25 <= rnd_s25($signed(a0i_data[63:32]));
      end else if (a0_to_a0p) begin
        a0_valid <= 1'b0;
      end
    end
  end

  // Stage A0P: the operand register pair the two square DSPs absorb as
  // AREG/BREG. A straight copy -- no arithmetic, no Q-format change -- whose
  // only job is to exist between the kept fabric capture and the DSP pin.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a0p_valid <= 1'b0;
      a0p_last <= 1'b0;
      a0p_data <= '0;
      a0p_t1_a <= '0; a0p_t1_b <= '0;
      a0p_t2_a <= '0; a0p_t2_b <= '0;
    end else begin
      if (a0_to_a0p) begin
        a0p_valid <= 1'b1;
        a0p_last <= a0_last;
        a0p_data <= a0_data;
        a0p_t1_a <= a0_t1_r18; a0p_t1_b <= a0_t1_r25;
        a0p_t2_a <= a0_t2_r18; a0p_t2_b <= a0_t2_r25;
      end else if (a0p_to_a1a) begin
        a0p_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a1a_valid <= 1'b0;
      a1a_last <= 1'b0;
      a1a_data <= '0;
      a1a_t1_sq_q262_s <= '0;
      a1a_t2_sq_q262_s <= '0;
    end else begin
      if (a0p_to_a1a) begin
        a1a_valid <= 1'b1;
        a1a_last <= a0p_last;
        a1a_data <= a0p_data;
        a1a_t1_sq_q262_s <= a1a_t1_sq_q262_s_w;
        a1a_t2_sq_q262_s <= a1a_t2_sq_q262_s_w;
      end else if (a1a_to_a1) begin
        a1a_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a1_valid <= 1'b0;
      a1_last <= 1'b0;
      a1_data <= '0;
      a1_t1_sq_q262_u <= '0;
      a1_t2_sq_q262_u <= '0;
    end else begin
      if (a1a_to_a1) begin
        a1_valid <= 1'b1;
        a1_last <= a1a_last;
        a1_data <= a1a_data;
        a1_t1_sq_q262_u <= a1_t1_sq_q262_u_w;
        a1_t2_sq_q262_u <= a1_t2_sq_q262_u_w;
      end else if (a1_to_a1b) begin
        a1_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a1b_valid <= 1'b0;
      a1b_last <= 1'b0;
      a1b_data <= '0;
      a1b_sum_ge_one <= 1'b0;
      a1b_sum_uq032 <= '0;
    end else begin
      if (a1_to_a1b) begin
        a1b_valid <= 1'b1;
        a1b_last <= a1_last;
        a1b_data <= a1_data;
        a1b_sum_ge_one <= a1b_sum_ge_one_w;
        a1b_sum_uq032 <= a1b_sum_uq032_w;
      end else if (a1b_to_a2) begin
        a1b_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      a2_valid <= 1'b0;
      a2_last <= 1'b0;
      a2_data <= '0;
      a2_t3_arg_uq032 <= '0;
    end else begin
      if (a1b_to_a2) begin
        a2_valid <= 1'b1;
        a2_last <= a1b_last;
        a2_data <= a1b_data;
        a2_t3_arg_uq032 <= a2_t3_arg_uq032_w;
      end else if (a2_to_sqrt) begin
        a2_valid <= 1'b0;
      end
    end
  end

  // Metadata alignment for basis/scalars and TLAST through sqrt stage.
  logic [C_S00_AXIS_TDATA_WIDTH-1:0] meta0_data [0:META0_DEPTH-1];
  logic meta0_last [0:META0_DEPTH-1];
  logic [META0_AW-1:0] meta0_wr_ptr, meta0_rd_ptr;
  logic [META0_AW:0] meta0_count;

  wire [C_S00_AXIS_TDATA_WIDTH-1:0] sqrt_aligned_data = meta0_data[meta0_rd_ptr];
  wire sqrt_aligned_last = meta0_last[meta0_rd_ptr];

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      meta0_wr_ptr <= '0;
      meta0_rd_ptr <= '0;
      meta0_count <= '0;
    end else begin
      if (sqrt_in_fire) begin
        meta0_data[meta0_wr_ptr] <= fifo_sqrt_data[383:32];
        meta0_last[meta0_wr_ptr] <= fifo_sqrt_last;
        meta0_wr_ptr <= meta0_wr_ptr + 1'b1;
      end
      if (sqrt_out_fire) begin
        meta0_rd_ptr <= meta0_rd_ptr + 1'b1;
      end
      case ({sqrt_in_fire, sqrt_out_fire})
        2'b10: meta0_count <= meta0_count + 1'b1;
        2'b01: meta0_count <= meta0_count - 1'b1;
        default: begin end
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // Stage B0:  Register sqrt-aligned inputs to cut the sqrt->multiply path
  // Stage B0P: Per-multiply operand registers (fanout-1) -> DSP AREG/BREG
  // Stage B1A: Raw Q2.62 reprojection products                -> DSP MREG
  // Stage B1P: Product pipeline copy                          -> DSP PREG
  // Stage B1:  Clamp/scale products back to Q1.31
  // Stage B1B: Partial sum (t1+t2), carry vh forward
  // Stage B2:  Final sum (+vh) + saturate to form unnormalized H
  //
  // The 9 reprojection products are signed 32x32 multiplies, each mapping to a
  // 2-slice DSP48E1 cascade. To close 200 MHz the cascade must be fully
  // pipelined (AREG/BREG -> MREG -> PREG). b0 stays in fabric (it registers the
  // combinational BRAM read); B0R does the round-half-up narrowing and is held
  // in fabric so it cannot be absorbed; B0P then gives every multiply its OWN
  // fanout-1 operand pair so Vivado can pack them as AREG/BREG, and B1A/B1P
  // provide the two product-register levels (MREG/PREG) the cascade needs.
  // --------------------------------------------------------------------------
  logic b0_valid, b0_last;
  (* keep = "true" *) logic signed [95:0] b0_t1, b0_t2, b0_vh;
  (* keep = "true" *) logic signed [31:0] b0_t1_s, b0_t2_s, b0_t3_s;

  // Stage B0R: the round-half-up narrowing, HELD IN FABRIC.
  //
  // B0P used to do the rounding AND be the fan-out operand register, on the
  // theory that the carry chain then rides the B0->B0P hop. It does -- but that
  // hop does not end at a flip-flop. Vivado absorbs B0P into the DSP48E1's
  // PRE-ADDER register (routed: USE_DPORT=1 ADREG=1 AREG=0 BREG=0, zero b0p_*
  // flops in fabric), and the A pin's setup requirement through the pre-adder is
  // 1.756 ns -- a third of the period gone before clock-to-Q. Routed at
  // `6f1e93f` that left 7 of the design's 11 failing endpoints here:
  //   b0_t2_reg[79]  -> b1p_hz_t2_q241_reg/B[17]  -0.226 (WNS), 7 levels
  //   b0_t1_s_reg[7] -> b1p_h?_t1_q241_reg/A[0]   -0.160, 3 levels
  //
  // This is exactly the a-side's shape and it takes the a-side's fix: `keep` the
  // rounded values in fabric so the narrowing ends on a 0.109 ns D pin, and give
  // the DSP a SEPARATE plain-copy stage to absorb (B0P below, unchanged in role,
  // now carrying no logic at all). See the `keep` on a0_t*_r18/r25 and stage A0P
  // above -- measured there at WNS -1.045 absorbed vs -0.764 held in fabric.
  //
  // The 'b' operands are only three distinct values (t1_s/t2_s/t3_s), replicated
  // across hx/hy/hz, so they are rounded once here and fanned out by B0P.
  logic b0r_valid, b0r_last;
  (* keep = "true" *) logic signed [17:0] b0r_hx_t1_a, b0r_hx_t2_a, b0r_hx_vh_a;
  (* keep = "true" *) logic signed [17:0] b0r_hy_t1_a, b0r_hy_t2_a, b0r_hy_vh_a;
  (* keep = "true" *) logic signed [17:0] b0r_hz_t1_a, b0r_hz_t2_a, b0r_hz_vh_a;
  (* keep = "true" *) logic signed [24:0] b0r_t1_b, b0r_t2_b, b0r_t3_b;

  // B0P: one fanout-1 operand pair per multiply, for the DSP to absorb. Plain
  // copies -- every bit of arithmetic that used to be here is in B0R now.
  logic b0p_valid, b0p_last;
  logic signed [17:0] b0p_hx_t1_a, b0p_hx_t2_a, b0p_hx_vh_a;
  logic signed [17:0] b0p_hy_t1_a, b0p_hy_t2_a, b0p_hy_vh_a;
  logic signed [17:0] b0p_hz_t1_a, b0p_hz_t2_a, b0p_hz_vh_a;
  logic signed [24:0] b0p_hx_t1_b, b0p_hx_t2_b, b0p_hx_vh_b;
  logic signed [24:0] b0p_hy_t1_b, b0p_hy_t2_b, b0p_hy_vh_b;
  logic signed [24:0] b0p_hz_t1_b, b0p_hz_t2_b, b0p_hz_vh_b;

  logic b1a_valid, b1a_last;
  logic signed [42:0] b1a_hx_t1_q241, b1a_hx_t2_q241, b1a_hx_vh_q241;
  logic signed [42:0] b1a_hy_t1_q241, b1a_hy_t2_q241, b1a_hy_vh_q241;
  logic signed [42:0] b1a_hz_t1_q241, b1a_hz_t2_q241, b1a_hz_vh_q241;

  logic b1p_valid, b1p_last;
  logic signed [42:0] b1p_hx_t1_q241, b1p_hx_t2_q241, b1p_hx_vh_q241;
  logic signed [42:0] b1p_hy_t1_q241, b1p_hy_t2_q241, b1p_hy_vh_q241;
  logic signed [42:0] b1p_hz_t1_q241, b1p_hz_t2_q241, b1p_hz_vh_q241;

  logic b1_valid, b1_last;
  (* keep = "true" *) logic signed [31:0] b1_hx_t1, b1_hx_t2, b1_hx_vh;
  (* keep = "true" *) logic signed [31:0] b1_hy_t1, b1_hy_t2, b1_hy_vh;
  (* keep = "true" *) logic signed [31:0] b1_hz_t1, b1_hz_t2, b1_hz_vh;

  logic b1b_valid, b1b_last;
  logic signed [32:0] b1b_hx_sum, b1b_hy_sum, b1b_hz_sum;
  logic signed [31:0] b1b_hx_vh, b1b_hy_vh, b1b_hz_vh;

  // Stage B1C: final 34-bit sum (+vh), registered before saturation so the add
  // carry chain and the satq131_34 comparators no longer chain in one cycle.
  logic b1c_valid, b1c_last;
  logic signed [33:0] b1c_hx_sum, b1c_hy_sum, b1c_hz_sum;

  logic b2_valid, b2_last;
  logic signed [31:0] b2_hx, b2_hy, b2_hz;

  wire norm_in_ready;
  wire b2_to_norm = b2_valid && norm_in_ready;
  wire b2_ready = !b2_valid || b2_to_norm;

  wire b1c_to_b2 = b1c_valid && b2_ready;
  wire b1c_ready = !b1c_valid || b1c_to_b2;

  wire b1b_to_b1c = b1b_valid && b1c_ready;
  wire b1b_ready = !b1b_valid || b1b_to_b1c;

  wire b1_to_b1b = b1_valid && b1b_ready;
  wire b1_ready = !b1_valid || b1_to_b1b;

  wire b1p_to_b1 = b1p_valid && b1_ready;
  wire b1p_ready = !b1p_valid || b1p_to_b1;

  wire b1a_to_b1p = b1a_valid && b1p_ready;
  wire b1a_ready = !b1a_valid || b1a_to_b1p;

  wire b0p_to_b1a = b0p_valid && b1a_ready;
  wire b0p_ready = !b0p_valid || b0p_to_b1a;

  wire b0r_to_b0p = b0r_valid && b0p_ready;
  wire b0r_ready = !b0r_valid || b0r_to_b0p;

  wire b0_to_b0r = b0_valid && b0r_ready;
  assign b0_ready = !b0_valid || b0_to_b0r;
  // B0 now consumes the CUT's output, not the sqrt's. `sqrt_out_fire` keeps its
  // meaning -- "a sqrt result is consumed by B0", the event meta0's read pointer
  // advances on -- it is just one cut later. `sqrt_out_ready` is the FIFO's
  // registered slave-side ready, so the eight-hop b-chain terminates on a
  // flip-flop here instead of continuing through u_sqrt_t3 onto sqrt_in_ready.
  assign sqrt_out_fire = b0_in_valid && b0_ready;
  assign sqrt_out_ready = sqrt_out_fifo_ready;

  wire signed [42:0] b1a_hx_t1_q241_w = mul_pre_q131_q131_to_q241(b0p_hx_t1_a, b0p_hx_t1_b);
  wire signed [42:0] b1a_hx_t2_q241_w = mul_pre_q131_q131_to_q241(b0p_hx_t2_a, b0p_hx_t2_b);
  wire signed [42:0] b1a_hx_vh_q241_w = mul_pre_q131_q131_to_q241(b0p_hx_vh_a, b0p_hx_vh_b);
  wire signed [42:0] b1a_hy_t1_q241_w = mul_pre_q131_q131_to_q241(b0p_hy_t1_a, b0p_hy_t1_b);
  wire signed [42:0] b1a_hy_t2_q241_w = mul_pre_q131_q131_to_q241(b0p_hy_t2_a, b0p_hy_t2_b);
  wire signed [42:0] b1a_hy_vh_q241_w = mul_pre_q131_q131_to_q241(b0p_hy_vh_a, b0p_hy_vh_b);
  wire signed [42:0] b1a_hz_t1_q241_w = mul_pre_q131_q131_to_q241(b0p_hz_t1_a, b0p_hz_t1_b);
  wire signed [42:0] b1a_hz_t2_q241_w = mul_pre_q131_q131_to_q241(b0p_hz_t2_a, b0p_hz_t2_b);
  wire signed [42:0] b1a_hz_vh_q241_w = mul_pre_q131_q131_to_q241(b0p_hz_vh_a, b0p_hz_vh_b);

  wire signed [31:0] b1_hx_t1_w = scale_q241_to_q131(b1p_hx_t1_q241);
  wire signed [31:0] b1_hx_t2_w = scale_q241_to_q131(b1p_hx_t2_q241);
  wire signed [31:0] b1_hx_vh_w = scale_q241_to_q131(b1p_hx_vh_q241);
  wire signed [31:0] b1_hy_t1_w = scale_q241_to_q131(b1p_hy_t1_q241);
  wire signed [31:0] b1_hy_t2_w = scale_q241_to_q131(b1p_hy_t2_q241);
  wire signed [31:0] b1_hy_vh_w = scale_q241_to_q131(b1p_hy_vh_q241);
  wire signed [31:0] b1_hz_t1_w = scale_q241_to_q131(b1p_hz_t1_q241);
  wire signed [31:0] b1_hz_t2_w = scale_q241_to_q131(b1p_hz_t2_q241);
  wire signed [31:0] b1_hz_vh_w = scale_q241_to_q131(b1p_hz_vh_q241);

  wire signed [33:0] b2_hx_sum_w = $signed({b1b_hx_sum[32], b1b_hx_sum}) + $signed({{2{b1b_hx_vh[31]}}, b1b_hx_vh});
  wire signed [33:0] b2_hy_sum_w = $signed({b1b_hy_sum[32], b1b_hy_sum}) + $signed({{2{b1b_hy_vh[31]}}, b1b_hy_vh});
  wire signed [33:0] b2_hz_sum_w = $signed({b1b_hz_sum[32], b1b_hz_sum}) + $signed({{2{b1b_hz_vh[31]}}, b1b_hz_vh});

  wire signed [31:0] b2_hx_w = satq131_34(b1c_hx_sum);
  wire signed [31:0] b2_hy_w = satq131_34(b1c_hy_sum);
  wire signed [31:0] b2_hz_w = satq131_34(b1c_hz_sum);

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b0_valid <= 1'b0;
      b0_last <= 1'b0;
    end else begin
      if (sqrt_out_fire) begin
        b0_valid <= 1'b1;
        b0_last <= sqrt_aligned_last;
        b0_t1 <= $signed(sqrt_aligned_data[159:64]);
        b0_t2 <= $signed(sqrt_aligned_data[255:160]);
        b0_vh <= $signed(sqrt_aligned_data[351:256]);
        b0_t1_s <= $signed(sqrt_aligned_data[31:0]);
        b0_t2_s <= $signed(sqrt_aligned_data[63:32]);
        b0_t3_s <= uq032_to_q131(b0_in_uq032);
      end else if (b0_to_b0r) begin
        b0_valid <= 1'b0;
      end
    end
  end

  // Stage B0R: round-half-up narrowing, and nothing else. Ends on fabric
  // flip-flops (`keep`), so the carry chains get a whole cycle against a 0.109 ns
  // D-pin setup instead of the DSP's 1.756 ns pre-adder A-pin setup.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b0r_valid <= 1'b0;
      b0r_last <= 1'b0;
    end else begin
      if (b0_to_b0r) begin
        b0r_valid <= 1'b1;
        b0r_last <= b0_last;
        b0r_hx_t1_a <= rnd_s18($signed(b0_t1[31:0]));
        b0r_hx_t2_a <= rnd_s18($signed(b0_t2[31:0]));
        b0r_hx_vh_a <= rnd_s18($signed(b0_vh[31:0]));
        b0r_hy_t1_a <= rnd_s18($signed(b0_t1[63:32]));
        b0r_hy_t2_a <= rnd_s18($signed(b0_t2[63:32]));
        b0r_hy_vh_a <= rnd_s18($signed(b0_vh[63:32]));
        b0r_hz_t1_a <= rnd_s18($signed(b0_t1[95:64]));
        b0r_hz_t2_a <= rnd_s18($signed(b0_t2[95:64]));
        b0r_hz_vh_a <= rnd_s18($signed(b0_vh[95:64]));
        b0r_t1_b <= rnd_s25(b0_t1_s);
        b0r_t2_b <= rnd_s25(b0_t2_s);
        b0r_t3_b <= rnd_s25(b0_t3_s);
      end else if (b0r_to_b0p) begin
        b0r_valid <= 1'b0;
      end
    end
  end

  // Stage B0P: fan the ROUNDED operands out into one dedicated register pair per
  // multiply. Each _a/_b register drives exactly one DSP, so it packs cleanly
  // into that DSP's operand register. Plain copies -- no arithmetic here.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b0p_valid <= 1'b0;
      b0p_last <= 1'b0;
    end else begin
      if (b0r_to_b0p) begin
        b0p_valid <= 1'b1;
        b0p_last <= b0r_last;
        b0p_hx_t1_a <= b0r_hx_t1_a;  b0p_hx_t1_b <= b0r_t1_b;
        b0p_hx_t2_a <= b0r_hx_t2_a;  b0p_hx_t2_b <= b0r_t2_b;
        b0p_hx_vh_a <= b0r_hx_vh_a;  b0p_hx_vh_b <= b0r_t3_b;
        b0p_hy_t1_a <= b0r_hy_t1_a;  b0p_hy_t1_b <= b0r_t1_b;
        b0p_hy_t2_a <= b0r_hy_t2_a;  b0p_hy_t2_b <= b0r_t2_b;
        b0p_hy_vh_a <= b0r_hy_vh_a;  b0p_hy_vh_b <= b0r_t3_b;
        b0p_hz_t1_a <= b0r_hz_t1_a;  b0p_hz_t1_b <= b0r_t1_b;
        b0p_hz_t2_a <= b0r_hz_t2_a;  b0p_hz_t2_b <= b0r_t2_b;
        b0p_hz_vh_a <= b0r_hz_vh_a;  b0p_hz_vh_b <= b0r_t3_b;
      end else if (b0p_to_b1a) begin
        b0p_valid <= 1'b0;
      end
    end
  end

  // Stage B1A: registered products (DSP MREG).
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b1a_valid <= 1'b0;
      b1a_last <= 1'b0;
    end else begin
      if (b0p_to_b1a) begin
        b1a_valid <= 1'b1;
        b1a_last <= b0p_last;
        b1a_hx_t1_q241 <= b1a_hx_t1_q241_w;
        b1a_hx_t2_q241 <= b1a_hx_t2_q241_w;
        b1a_hx_vh_q241 <= b1a_hx_vh_q241_w;
        b1a_hy_t1_q241 <= b1a_hy_t1_q241_w;
        b1a_hy_t2_q241 <= b1a_hy_t2_q241_w;
        b1a_hy_vh_q241 <= b1a_hy_vh_q241_w;
        b1a_hz_t1_q241 <= b1a_hz_t1_q241_w;
        b1a_hz_t2_q241 <= b1a_hz_t2_q241_w;
        b1a_hz_vh_q241 <= b1a_hz_vh_q241_w;
      end else if (b1a_to_b1p) begin
        b1a_valid <= 1'b0;
      end
    end
  end

  // Stage B1P: product pipeline copy (DSP PREG).
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b1p_valid <= 1'b0;
      b1p_last <= 1'b0;
    end else begin
      if (b1a_to_b1p) begin
        b1p_valid <= 1'b1;
        b1p_last <= b1a_last;
        b1p_hx_t1_q241 <= b1a_hx_t1_q241;
        b1p_hx_t2_q241 <= b1a_hx_t2_q241;
        b1p_hx_vh_q241 <= b1a_hx_vh_q241;
        b1p_hy_t1_q241 <= b1a_hy_t1_q241;
        b1p_hy_t2_q241 <= b1a_hy_t2_q241;
        b1p_hy_vh_q241 <= b1a_hy_vh_q241;
        b1p_hz_t1_q241 <= b1a_hz_t1_q241;
        b1p_hz_t2_q241 <= b1a_hz_t2_q241;
        b1p_hz_vh_q241 <= b1a_hz_vh_q241;
      end else if (b1p_to_b1) begin
        b1p_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b1_valid <= 1'b0;
      b1_last <= 1'b0;
    end else begin
      if (b1p_to_b1) begin
        b1_valid <= 1'b1;
        b1_last <= b1p_last;
        b1_hx_t1 <= b1_hx_t1_w;
        b1_hx_t2 <= b1_hx_t2_w;
        b1_hx_vh <= b1_hx_vh_w;
        b1_hy_t1 <= b1_hy_t1_w;
        b1_hy_t2 <= b1_hy_t2_w;
        b1_hy_vh <= b1_hy_vh_w;
        b1_hz_t1 <= b1_hz_t1_w;
        b1_hz_t2 <= b1_hz_t2_w;
        b1_hz_vh <= b1_hz_vh_w;
      end else if (b1_to_b1b) begin
        b1_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b1b_valid  <= 1'b0;
      b1b_last   <= 1'b0;
    end else begin
      if (b1_to_b1b) begin
        b1b_valid  <= 1'b1;
        b1b_last   <= b1_last;
        b1b_hx_sum <= $signed({b1_hx_t1[31], b1_hx_t1}) + $signed({b1_hx_t2[31], b1_hx_t2});
        b1b_hx_vh  <= b1_hx_vh;
        b1b_hy_sum <= $signed({b1_hy_t1[31], b1_hy_t1}) + $signed({b1_hy_t2[31], b1_hy_t2});
        b1b_hy_vh  <= b1_hy_vh;
        b1b_hz_sum <= $signed({b1_hz_t1[31], b1_hz_t1}) + $signed({b1_hz_t2[31], b1_hz_t2});
        b1b_hz_vh  <= b1_hz_vh;
      end else if (b1b_to_b1c) begin
        b1b_valid  <= 1'b0;
      end
    end
  end

  // Stage B1C: register the final (+vh) sum ahead of saturation.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b1c_valid <= 1'b0;
      b1c_last  <= 1'b0;
    end else begin
      if (b1b_to_b1c) begin
        b1c_valid  <= 1'b1;
        b1c_last   <= b1b_last;
        b1c_hx_sum <= b2_hx_sum_w;
        b1c_hy_sum <= b2_hy_sum_w;
        b1c_hz_sum <= b2_hz_sum_w;
      end else if (b1c_to_b2) begin
        b1c_valid  <= 1'b0;
      end
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      b2_valid <= 1'b0;
      b2_last <= 1'b0;
    end else begin
      if (b1c_to_b2) begin
        b2_valid <= 1'b1;
        b2_last <= b1c_last;
        b2_hx <= b2_hx_w;
        b2_hy <= b2_hy_w;
        b2_hz <= b2_hz_w;
      end else if (b2_to_norm) begin
        b2_valid <= 1'b0;
      end
    end
  end

  // --------------------------------------------------------------------------
  // Stage C: Normalize H
  // --------------------------------------------------------------------------
  wire norm_out_valid;
  wire [31:0]  norm_out_data;   // Oct32 fields
  wire out_pipe_en = m00_axis_tready || !m00_axis_tvalid;
  wire norm_out_fire = norm_out_valid && out_pipe_en;

  // norm input skid FIFO: registers the ready path so the B-stage backpressure
  // does not depend combinationally on norm3's (deep) ready. TLAST is still
  // tracked by meta1 keyed on b2_to_norm (in-order, depth covers norm3 latency).
  wire         fifo_norm_valid;
  wire         fifo_norm_ready;
  wire [127:0] fifo_norm_data;
  wire         fifo_norm_last;

  axis_fifo_2deep #(
    .DATA_WIDTH(128)
  ) u_norm_fifo (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .s_axis_tvalid(b2_valid),
    .s_axis_tready(norm_in_ready),
    .s_axis_tdata({32'b0, b2_hz, b2_hy, b2_hx}),
    .s_axis_tlast(b2_last),
    .m_axis_tvalid(fifo_norm_valid),
    .m_axis_tready(fifo_norm_ready),
    .m_axis_tdata(fifo_norm_data),
    .m_axis_tlast(fifo_norm_last)
  );

  // The per-sample L2 normalize USED TO BE HERE (axis_fixed_norm3 u_norm_h): a
  // ~151-cycle block wrapping a digit-recurrence sqrt and a 116-stage split
  // divider, the largest in the design and the holder of worst negative slack.
  // It is DELETED, not bypassed. Octahedral projection is exactly
  // scale-invariant -- oct(c*v) == oct(v) -- so encoding an un-normalized
  // half-vector gives an identical result. See ADR-0001 and sim/oct32_model.py,
  // where scale invariance is checked over c in [1e-3, 1e3].
  axis_oct32_encode u_oct32 (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b0),
    .s00_axis_tvalid(fifo_norm_valid),
    .s00_axis_tdata(fifo_norm_data[95:0]),
    .s00_axis_tstrb('1),
    .s00_axis_tready(fifo_norm_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(out_pipe_en),
    .m00_axis_tvalid(norm_out_valid),
    .m00_axis_tlast(),
    .m00_axis_tdata(norm_out_data),
    .m00_axis_tstrb()
  );

  // TLAST alignment through normalization stage.
  logic meta1_last [0:META1_DEPTH-1];
  logic [META1_AW-1:0] meta1_wr_ptr, meta1_rd_ptr;
  logic [META1_AW:0] meta1_count;
  wire norm_aligned_last = meta1_last[meta1_rd_ptr];

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      meta1_wr_ptr <= '0;
      meta1_rd_ptr <= '0;
      meta1_count <= '0;
    end else begin
      if (b2_to_norm) begin
        meta1_last[meta1_wr_ptr] <= b2_last;
        meta1_wr_ptr <= meta1_wr_ptr + 1'b1;
      end
      if (norm_out_fire) begin
        meta1_rd_ptr <= meta1_rd_ptr + 1'b1;
      end
      case ({b2_to_norm, norm_out_fire})
        2'b10: meta1_count <= meta1_count + 1'b1;
        2'b01: meta1_count <= meta1_count - 1'b1;
        default: begin end
      endcase
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      m00_axis_tvalid <= 1'b0;
      m00_axis_tlast <= 1'b0;
      m00_axis_tdata <= '0;
    end else if (out_pipe_en) begin
      m00_axis_tvalid <= norm_out_valid;
      if (norm_out_valid) begin
        m00_axis_tlast <= norm_aligned_last;
        // BEAT PACKING: one 32-bit Sample per beat, NOT two packed into 64.
        // Packing pairs would make TLAST ambiguous on odd-length Bursts and
        // would need a flush beat, and it would break the one-beat-per-Sample
        // correspondence the stream-integrity gate relies on. The DDR3
        // bandwidth argument is already satisfied by 128 -> 32 bits.
        m00_axis_tdata <= norm_out_data;
      end
    end
  end

  assign m00_axis_tstrb = '1;

endmodule

`default_nettype wire
