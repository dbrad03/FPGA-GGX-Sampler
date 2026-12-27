`timescale 1ns / 1ps
`default_nettype none

// ============================================================
// axis_fixed_norm3
//
// Normalize a 3D vector (x,y,z) given as signed Q1.31 each.
// Uses axis_fixed_inv_sqrt (input UQ0.32 lensq in [0,1), output Q7.25 inv_len_scaled)
// to compute inv_len = 1/sqrt(lensq), then multiplies components by inv_len.
//
// Input payload  (128b): {pad[31:0], in_z[31:0], in_y[31:0], in_x[31:0]}
// Output payload (128b): {pad[31:0], out_z[31:0], out_y[31:0], out_x[31:0]}
//
// Formats:
//   in_x/in_y/in_z  : signed Q1.31
//   lensq_uq0_32    : unsigned UQ0.32  (clamped to <1.0)
//   inv_len_q7_25   : unsigned Q7.25 (from axis_fixed_inv_sqrt; scaled by S internally)
//   out_*           : signed Q1.31  (normalized vector)
//
// Handshake:
//   Fully backpressure-safe, with two independent enables either side of the
//   inverse-sqrt: norm_en (front, set by the engine's input handshake) and
//   pipe_en (back, set by the output). See the note at norm_en for why the
//   front must not look at pipe_en.
//
// NOTE: Set INV_SQRT_LATENCY to your measured inv_sqrt latency (you said ~8 cycles).
// ============================================================

module axis_fixed_norm3#
  (
    parameter integer C_S00_AXIS_TDATA_WIDTH	= 128,
		parameter integer C_M00_AXIS_TDATA_WIDTH	= 128,
		parameter integer FRAC_BITS = 32,
		// 0 = pipelined inv_sqrt (throughput, per-sample use e.g. reproject).
		// 1 = FOLDED sequential inv_sqrt (per-burst use e.g. event_basis): same
		//     bits, ~75x fewer FFs, no scattered sideband delay lines. The norm3
		//     handshake is backpressure-safe so the folded engine's busy-stall is
		//     absorbed; only pick 1 where norm3 runs once per burst.
		parameter integer FOLD_INVSQRT = 0
	)
	(
		// Ports of Axi Slave Bus Interface S00_AXIS
		input wire  s00_axis_aclk, s00_axis_aresetn,
		input wire  s00_axis_tlast, s00_axis_tvalid,
		input wire [C_S00_AXIS_TDATA_WIDTH-1 : 0] s00_axis_tdata, // {pass, in_z, in_y, in_x}
		input wire [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] s00_axis_tstrb,
		output logic  s00_axis_tready,

		// Ports of Axi Master Bus Interface M00_AXIS
		input wire  m00_axis_aclk, m00_axis_aresetn,
		input wire  m00_axis_tready,
		output logic  m00_axis_tvalid, m00_axis_tlast,
		output logic [C_M00_AXIS_TDATA_WIDTH-1 : 0] m00_axis_tdata, // (pass, out_z, out_y, out_x)
		output logic [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] m00_axis_tstrb
	);

  // localparam logic [31:0] LENSQ_MIN_UQ0_32 = 32'h0004_0000; // 1/128^2
  localparam logic [31:0] LENSQ_MIN_UQ0_32 = 32'h0002_0000; // 2**-15

  // Register stages this block adds AROUND whichever inverse-sqrt engine the
  // FOLD_INVSQRT generate selects, by segment:
  localparam int PRE_INVSQRT_STAGES  =
        1   // s00a:      input capture + rnd_s18 operands
      + 1   // s00p:      operand stage the square DSPs absorb as AREG/BREG (#34)
      + 1   // dims_sq:   x^2, y^2, z^2
      + 1   // sq_0:      x^2 + y^2
      + 1   // lensq_a:   + z^2
      + 1;  // lensq:     normalize lensq to UQ0.32 + shift
  localparam int POST_INVSQRT_STAGES =
        1   // s3r:       re-register inv_len and the delayed vector
      + 1   // s3p:       operand stage the s3a DSPs absorb as AREG/BREG (#34)
      + 1   // s3a:       the Q8.56 product
      + 1   // s3s:       the >>> (23 + shift) barrel shift
      + 1   // s3b:       saturate to Q1.31
      + 1;  // m00_axis:  output register
  localparam int WRAPPER_STAGES = PRE_INVSQRT_STAGES + POST_INVSQRT_STAGES;

  // This figure has to be this block's, not a number that once matched --
  // stages HAVE been added here before (see "norm3: add a stage so the
  // normalize multiply feeds DSPs from clean registers", and the #25
  // shift/saturate split). See docs/adr/0002-latency-package-is-law.md.
  //
  // The reader this check was written for is GONE: reproject used to size its
  // META1 TLAST FIFO from NORM3_WRAPPER_STAGES, and stopped when the Oct32
  // encoder replaced the per-sample normalize (issue #16). Nothing outside
  // this file reads the constant today. The check stays anyway, because
  // ADR-0002's rule is that the producer derives from the package too -- a
  // constant only consumers read is documentation, and documentation drifts.
  // If a second reader ever appears, it inherits a figure that is already
  // known to be true.
  initial begin
    if (WRAPPER_STAGES != ggx_latency_pkg::NORM3_WRAPPER_STAGES)
      $fatal(1, "axis_fixed_norm3: this block wraps its inverse-sqrt in %0d register stages but ggx_latency_pkg::NORM3_WRAPPER_STAGES says %0d. Update the package.",
             WRAPPER_STAGES, ggx_latency_pkg::NORM3_WRAPPER_STAGES);
  end

  logic pipe_en;
  assign pipe_en = m00_axis_tready || !m00_axis_tvalid;

  wire inv_in_ready;
  wire inv_out_valid;
  // The FRONT (00a..lensq) advances on its own handshake with the inverse-sqrt.
  // `!lensq_valid` lets the next beat walk up to the engine while it is busy, so
  // back to back beats leave one engine pass apart (84 cycles folded). The old
  // `pipe_en && inv_in_ready` froze the whole front while the engine ran and
  // added the walk to every interval.
  //
  // pipe_en stays out of it on purpose: the engine accepts on `lensq_valid &&
  // inv_in_ready` alone, so an enable needing anything more can leave a beat
  // standing that has already been taken. Here the folded engine's spacing keeps
  // that unreachable; the same shape in axis_ggx_event_basis was a live bug.
  logic lensq_valid;
  wire norm_en = !lensq_valid || inv_in_ready;

  assign s00_axis_tready = norm_en;
  assign m00_axis_tlast = 1'b0;
  assign m00_axis_tstrb = '1;

  // Unpack input
  wire signed [FRAC_BITS-1:0] in_x = s00_axis_tdata[31:0];
  wire signed [FRAC_BITS-1:0] in_y = s00_axis_tdata[63:32];
  wire signed [FRAC_BITS-1:0] in_z = s00_axis_tdata[95:64];
  wire        [31:0]          in_pad = s00_axis_tdata[127:96];


  /// STAGE 00a: register inputs (breaks long comb path into module; allows DSP PREG in 00b)
  logic signed [31:0] x_in_r, y_in_r, z_in_r;
  // 18-bit rounded operands for the squares, captured here alongside x_in_r so the
  // round-half-up carry rides the input-capture path, not the reg -> DSP path.
  //
  // (* keep *) because stage 00p below is a SECOND operand register, added for
  // #34 so the square DSPs have one to absorb as AREG. Without the keep Vivado
  // would happily absorb BOTH (AREG=2) and leave nothing in fabric, which puts
  // the rnd_s18 carry back on the reg -> DSP path -- exactly the relocation #24
  // paid 0.281 ns to undo. The added stage has to be an EXTRA register, not a
  // moved one. See docs/archive/handoff.md, "#24 is DONE".
  (* keep = "true" *) logic signed [17:0] x18_r, y18_r, z18_r;
  logic              s00a_valid;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      x_in_r <= '0; y_in_r <= '0; z_in_r <= '0;
      x18_r <= '0; y18_r <= '0; z18_r <= '0;
      s00a_valid <= 1'b0;
    end else if (norm_en) begin
      s00a_valid <= s00_axis_tvalid;
      if (s00_axis_tvalid) begin
        x_in_r <= in_x;
        y_in_r <= in_y;
        z_in_r <= in_z;
        x18_r <= rnd_s18(in_x);
        y18_r <= rnd_s18(in_y);
        z18_r <= rnd_s18(in_z);
      end
    end
  end

  /// STAGE 00p (#34): a second operand register, for the square DSPs to absorb.
  ///
  /// 00a already registered the operands, but the routed netlist read
  /// `AREG=0 BREG=0 MREG=0 PREG=1` on x2_reg/y2_reg: the DSP held nothing on its
  /// input side, so the route out of the x18_r flop AND the whole 18x18 array sat
  /// in one cycle against a 3.722 ns Setup_dsp48e1_CLK_A arc. 11 of u_basis's
  /// failing endpoints were these two cells. Vivado absorbs THIS stage as AREG,
  /// which splits that into (route to AREG) + (array to PREG). 00a stays in
  /// fabric under its keep. norm3's only instance is per-burst, so the cycle
  /// is free.
  logic signed [31:0] x_in_p, y_in_p, z_in_p;
  logic signed [17:0] x18_p, y18_p, z18_p;
  logic              s00p_valid;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      x_in_p <= '0; y_in_p <= '0; z_in_p <= '0;
      x18_p <= '0; y18_p <= '0; z18_p <= '0;
      s00p_valid <= 1'b0;
    end else if (norm_en) begin
      s00p_valid <= s00a_valid;
      if (s00a_valid) begin
        x_in_p <= x_in_r; y_in_p <= y_in_r; z_in_p <= z_in_r;
        x18_p <= x18_r;   y18_p <= y18_r;   z18_p <= z18_r;
      end
    end
  end

  /// STAGE 00b: compute x^2, y^2, z^2 from registered inputs.
  /// Driving from a registered source lets Vivado infer DSP PREG, cutting the
  /// external-input → y2_reg carry chain that was causing the -4.3 ns violation.
  /// Squares of real numbers are always non-negative in Q2.62, so no sign check needed.
  logic        [35:0] x2, y2, z2;        // magnitude squared Q2.34 (unsigned)
  logic        [31:0] x00, y00, z00;     // registered input copy for downstream alignment
  logic              dims_sq_valid;
  // Quantize the square operands to 18-bit (Q1.17 = top 18 bits of the Q1.31
  // input). An 18x18 multiply fits a SINGLE DSP48E1 (25x18), which Vivado fully
  // pipelines internally (AREG/MREG/PREG) -- no fabric cascade -- so it closes
  // timing AND drops from 4 DSPs to 1 per square. The Q2.34 product is shifted
  // back up to Q2.62 so the downstream lensq/shift logic is unchanged. 17-bit
  // magnitude precision is far inside the 0.065 sampling tolerance.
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

  function automatic logic signed [24:0] rnd_u25(input logic [31:0] u);
    logic [23:0] t;
    begin
      t = u[31:8];
      rnd_u25 = $signed({1'b0, ((u[7] && t != 24'hFFFFFF) ? t + 24'h000001 : t)});
    end
  endfunction

  wire signed [35:0] x18_sq = x18_p * x18_p; // Q2.34, single DSP (registered operand)
  wire signed [35:0] y18_sq = y18_p * y18_p;
  wire signed [35:0] z18_sq = z18_p * z18_p;
  // Keep the squares at their natural Q2.34 width. The old code zero-extended to
  // Q2.62 ({x18_sq, 28'b0}); those low 28 bits are structurally zero, so the
  // lensq sum, the 66-way MSB scan and the barrel shifter all ran 28 bits too
  // wide. Drop them here (accuracy-neutral) -- everything downstream is
  // re-indexed by -28 (thresholds, output slice). Squares are non-negative.
  wire [35:0] x2_w = $unsigned(x18_sq); // Q2.34
  wire [35:0] y2_w = $unsigned(y18_sq);
  wire [35:0] z2_w = $unsigned(z18_sq);

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      x00 <= '0; y00 <= '0; z00 <= '0;
      x2 <= '0; y2 <= '0; z2 <= '0;
      dims_sq_valid <= 1'b0;
    end else if (norm_en) begin
      dims_sq_valid <= s00p_valid;
      if (s00p_valid) begin
        x00 <= x_in_p; y00 <= y_in_p; z00 <= z_in_p;
        x2 <= $unsigned(x2_w);
        y2 <= $unsigned(y2_w);
        z2 <= $unsigned(z2_w);
      end
    end
  end

  /// STAGE 01a0: partial sum x^2 + y^2. Split from the 3-way sum so the two
  /// 64-bit carry chains no longer chain within one cycle (this was the -0.827
  /// ns lensq critical path). z^2 and the x/y/z passthrough are delayed one
  /// stage to stay aligned.
  logic [36:0]        xy2_sum;   // x2 + y2, Q3.34
  logic [35:0]        z2_d;      // z2 held one stage, Q2.34
  logic signed [31:0] x000, y000, z000;
  logic               sq_valid_0;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      sq_valid_0 <= 1'b0;
      xy2_sum <= '0; z2_d <= '0;
      x000 <= '0; y000 <= '0; z000 <= '0;
    end else if (norm_en) begin
      sq_valid_0 <= dims_sq_valid;
      if (dims_sq_valid) begin
        xy2_sum <= {1'b0, x2} + {1'b0, y2};
        z2_d    <= z2;
        x000 <= x00; y000 <= y00; z000 <= z00;
      end
    end
  end

  /// STAGE 01a: final sum (+ z^2)
  logic [37:0] lensq_q4_34;   // x2+y2+z2, Q4.34 (was Q2.62 with 28 dead low bits)
  logic signed [31:0] x01a, y01a, z01a;
  logic              lensq_valid_a;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      lensq_valid_a <= 1'b0;
      lensq_q4_34   <= '0;
      x01a <= 0;
      y01a <= 0;
      z01a <= 0;
    end else if (norm_en) begin
      lensq_valid_a <= sq_valid_0;
      if (sq_valid_0) begin
        lensq_q4_34 <= {1'b0, xy2_sum} + {2'b0, z2_d};
        x01a <= x000;
        y01a <= y000;
        z01a <= z000;
      end
    end
  end

  /// MSB Index and Shift logic on registered sum lensq_q2_62
  logic [3:0] lensq_shift;
  logic [5:0] msb_idx;   // 0..37 now (was 0..65 in the Q2.62 form)
  always_comb begin
    msb_idx = '0;
    for (int i = 0; i <= 37; i=i+1) begin
      if (lensq_q4_34[i])
        msb_idx = i[5:0];
    end
    // Thresholds re-indexed by -28 vs the old Q2.62 form (61 -> 33).
    if (msb_idx <= 33) begin
      lensq_shift = 0;
    end else begin
      logic [5:0] d;
      d = msb_idx - 6'd33;
      lensq_shift = (d[0]) ? ( (d>>1) + 1 ) : (d>>1);
    end
  end

  logic [37:0] lensq_q4_34_shifted;
  logic [31:0] lensq_q0_32_shifted;
  assign lensq_q4_34_shifted = lensq_q4_34 >> (lensq_shift << 1);
  // Old slice [61:30] of the Q2.62 form == [33:2] here (all indices -28).
  assign lensq_q0_32_shifted = lensq_q4_34_shifted[33:2];

  /// STAGE 01b: register shift and shifted lensq
  logic signed [31:0] x01, y01, z01;
  logic [3:0] lensq_shift_reg;
  logic [31:0] lensq_u32;
  // lensq_valid is declared beside norm_en, which reads it.

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      lensq_valid <= 1'b0;
      lensq_shift_reg <= '0;
      lensq_u32 <= '0;
      x01 <= 0;
      y01 <= 0;
      z01 <= 0;
    end else if (norm_en) begin
      lensq_valid <= lensq_valid_a;
      if (lensq_valid_a) begin
        lensq_shift_reg <= lensq_shift;
        lensq_u32 <= lensq_q0_32_shifted;
        x01 <= x01a;
        y01 <= y01a;
        z01 <= z01a;
      end
    end
  end

  /// INSTANTIATE INV_SQRT MODULE
  /// input: UQ0.32 output: Q7.25
  
  logic [31:0] lensq_u32_clamped;
  assign lensq_u32_clamped = (lensq_u32 < LENSQ_MIN_UQ0_32) ? LENSQ_MIN_UQ0_32 : lensq_u32;
  logic [31:0] inv_len_q7_25;
  wire         [3:0] delayed_shift;
  wire signed [31:0] delayed_x;
  wire signed [31:0] delayed_y;
  wire signed [31:0] delayed_z;

  // Pick the pipelined or folded inv_sqrt (identical ports + bit-identical math).
  generate
  if (FOLD_INVSQRT) begin : g_folded_invsqrt
    axis_fixed_inv_sqrt_folded # (
      .FRAC_BITS(FRAC_BITS),
      .ADDR_BITS(14)
    ) u_inv_sqrt (
      .s00_axis_aclk(s00_axis_aclk),
      .s00_axis_aresetn(s00_axis_aresetn),
      .s00_axis_tlast(1'b0),
      .s00_axis_tvalid(lensq_valid),
      .s00_axis_tdata(lensq_u32_clamped),
      .s00_axis_tstrb('1),
      .s00_axis_tready(inv_in_ready),

      .s00_axis_user_x(x01),
      .s00_axis_user_y(y01),
      .s00_axis_user_z(z01),
      .s00_axis_user_shift(lensq_shift_reg),

      .m00_axis_aclk(s00_axis_aclk),
      .m00_axis_aresetn(s00_axis_aresetn),
      .m00_axis_tlast(),
      .m00_axis_tvalid(inv_out_valid),
      .m00_axis_tdata(inv_len_q7_25),
      .m00_axis_tstrb(),
      .m00_axis_tready(pipe_en),

      .m00_axis_user_x(delayed_x),
      .m00_axis_user_y(delayed_y),
      .m00_axis_user_z(delayed_z),
      .m00_axis_user_shift(delayed_shift)
    );
  end else begin : g_pipe_invsqrt
    axis_fixed_inv_sqrt_nodsp # (
      .FRAC_BITS(FRAC_BITS),
      .ADDR_BITS(14)
    ) u_inv_sqrt (
      .s00_axis_aclk(s00_axis_aclk),
      .s00_axis_aresetn(s00_axis_aresetn),
      .s00_axis_tlast(1'b0),
      .s00_axis_tvalid(lensq_valid),
      .s00_axis_tdata(lensq_u32_clamped),
      .s00_axis_tstrb('1),
      .s00_axis_tready(inv_in_ready),

      .s00_axis_user_x(x01),
      .s00_axis_user_y(y01),
      .s00_axis_user_z(z01),
      .s00_axis_user_shift(lensq_shift_reg),

      .m00_axis_aclk(s00_axis_aclk),
      .m00_axis_aresetn(s00_axis_aresetn),
      .m00_axis_tlast(),
      .m00_axis_tvalid(inv_out_valid),
      .m00_axis_tdata(inv_len_q7_25),
      .m00_axis_tstrb(),
      .m00_axis_tready(pipe_en),

      .m00_axis_user_x(delayed_x),
      .m00_axis_user_y(delayed_y),
      .m00_axis_user_z(delayed_z),
      .m00_axis_user_shift(delayed_shift)
    );
  end
  endgenerate

  /// FINAL MULTIPLY
  /// (Q1.32 signed * Q7.25 unsigned) -> Q8.56 signed
  /// Shift right by 25 to get Q1.31, normalized vec should stay within [-1,1]
  /// Saturate if necessary
  localparam logic signed [31:0] MAX_Q1_31 = 32'sh7FFF_FFFF;
  localparam logic signed [31:0] MIN_Q1_31 = 32'sh8000_0000;

  function automatic logic signed [31:0] saturate_q1_31(input logic signed [63:0] val);
    begin
      if (val > $signed(64'sh0000_0000_7FFF_FFFF)) saturate_q1_31 = MAX_Q1_31;
      else if (val < $signed(64'shFFFF_FFFF_8000_0000)) saturate_q1_31 = MIN_Q1_31;
      else saturate_q1_31 = val[31:0];
    end
  endfunction

  function automatic logic signed [63:0] mul_q131_q725_to_q856(
    input logic signed [31:0] q131,  // Q1.31
    input logic        [31:0] q725   // Q7.25
  );
    logic signed [17:0] q131_18;
    logic signed [24:0] q725_25;
    logic signed [42:0] prod_q8_34;
    begin
      q131_18 = rnd_s18(q131);
      q725_25 = rnd_u25(q725);
      prod_q8_34 = q131_18 * q725_25;
      mul_q131_q725_to_q856 = 64'(prod_q8_34) <<< 22;
    end
  endfunction

  // Operands ALREADY narrowed+rounded upstream (registered), clean reg -> DSP.
  function automatic logic signed [63:0] mul_pre_q131_q725_to_q856(
    input logic signed [17:0] a_18,
    input logic signed [24:0] b_25
  );
    logic signed [42:0] prod_q8_34;
    begin
      prod_q8_34 = a_18 * b_25;
      mul_pre_q131_q725_to_q856 = 64'(prod_q8_34) <<< 22;
    end
  endfunction

  // scale_q856_to_q131 used to be one function -- barrel shift then saturate --
  // evaluated in a single cycle: 9 logic levels and 5 CARRY4, the 16-way
  // shifter's mux tree feeding the saturate comparators' carry chains, the
  // most carry chains in one cycle anywhere in the T16 survey. It measured
  // -0.822 as this BLOCK's worst path at T16 (`docs/surveys/t16-path-shapes.md`,
  // where the design's WNS was -1.330 elsewhere), and became the design's WNS
  // holder at -0.764 by `504f007`. Issue #25 splits it at the obvious seam, so
  // each half gets a cycle of its own. The two halves below compose to exactly
  // the old expression -- this is a register split, not an arithmetic change.
  //
  // Format note: what leaves this function is NOT still Q8.56. It is the Q1.31
  // result sitting in a 64-bit container, with the out-of-range headroom above
  // bit 31 that saturate_q1_31 then inspects. The name says where the shift
  // starts, because the s3s_*_q856 registers it feeds are the cells the #25
  // writeup and its survey_paths.rpt quote by name; renaming them would
  // desynchronize that writeup from its own evidence.
  function automatic logic signed [63:0] shift_q856(
    input logic signed [63:0] prod_q8_56,
    input logic         [3:0] shift
  );
    begin
      shift_q856 = prod_q8_56 >>> (25-2+shift);
    end
  endfunction

  // Stage S3R: pre-round the normalize multiply operands (from the delay line +
  // inv_sqrt output) into registers so the S3A DSP multiply is a clean reg -> DSP
  // path. delayed_* and inv_len are already aligned at inv_out_valid; S3R just
  // registers them narrowed. Adds one cycle to norm3's latency (shift/branch ride
  // through), absorbed by the elastic consumers (event_basis s2a, reproject META).
  logic s3r_valid;
  logic [3:0] s3r_shift;
  // (* keep *) for the same reason as x18_r above: stage S3P is the register the
  // DSP is meant to absorb, and these are the fabric capture that must survive it.
  (* keep = "true" *) logic signed [17:0] dx_r18, dy_r18, dz_r18;
  (* keep = "true" *) logic signed [24:0] invlen_r25;
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      s3r_valid <= 1'b0;
      s3r_shift <= '0;
      dx_r18 <= '0; dy_r18 <= '0; dz_r18 <= '0;
      invlen_r25 <= '0;
    end else if (pipe_en) begin
      s3r_valid <= inv_out_valid;
      if (inv_out_valid) begin
        s3r_shift  <= delayed_shift;
        dx_r18     <= rnd_s18(delayed_x);
        dy_r18     <= rnd_s18(delayed_y);
        dz_r18     <= rnd_s18(delayed_z);
        invlen_r25 <= rnd_u25(inv_len_q7_25);
      end
    end
  end

  /// Stage S3P (#34): the operand register the three s3a DSPs absorb as AREG/BREG.
  ///
  /// S3R above rounds; it does not help the DSP, because the routed netlist read
  /// `AREG=0 BREG=0 MREG=0 PREG=1` on all three mul_pre_q131_q725_to_q856 cells.
  /// The block's worst endpoint was one of these at -0.158 with ZERO logic levels
  /// -- 1.352 ns of data path against a 3.722 ns Setup_dsp48e1_CLK_A[19], i.e. the
  /// whole 18x25 array sharing the operand route's cycle. 10 of u_basis's failing
  /// endpoints are these three cells. Per-burst, so the cycle is free.
  logic s3p_valid;
  logic [3:0] s3p_shift;
  logic signed [17:0] dx_p18, dy_p18, dz_p18;
  logic signed [24:0] invlen_p25;
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      s3p_valid <= 1'b0;
      s3p_shift <= '0;
      dx_p18 <= '0; dy_p18 <= '0; dz_p18 <= '0;
      invlen_p25 <= '0;
    end else if (pipe_en) begin
      s3p_valid <= s3r_valid;
      if (s3r_valid) begin
        s3p_shift  <= s3r_shift;
        dx_p18     <= dx_r18;
        dy_p18     <= dy_r18;
        dz_p18     <= dz_r18;
        invlen_p25 <= invlen_r25;
      end
    end
  end

  logic s3a_valid, s3s_valid, s3b_valid;
  logic [3:0] s3a_shift;
  logic signed [63:0] s3a_x_q856, s3a_y_q856, s3a_z_q856;
  logic signed [63:0] s3s_x_q856, s3s_y_q856, s3s_z_q856;
  logic signed [31:0] s3b_x_q131, s3b_y_q131, s3b_z_q131;

  wire signed [63:0] s3a_x_q856_w = mul_pre_q131_q725_to_q856(dx_p18, invlen_p25);
  wire signed [63:0] s3a_y_q856_w = mul_pre_q131_q725_to_q856(dy_p18, invlen_p25);
  wire signed [63:0] s3a_z_q856_w = mul_pre_q131_q725_to_q856(dz_p18, invlen_p25);

  wire signed [63:0] s3s_x_q856_w = shift_q856(s3a_x_q856, s3a_shift);
  wire signed [63:0] s3s_y_q856_w = shift_q856(s3a_y_q856, s3a_shift);
  wire signed [63:0] s3s_z_q856_w = shift_q856(s3a_z_q856, s3a_shift);

  wire signed [31:0] s3b_x_q131_w = saturate_q1_31(s3s_x_q856);
  wire signed [31:0] s3b_y_q131_w = saturate_q1_31(s3s_y_q856);
  wire signed [31:0] s3b_z_q131_w = saturate_q1_31(s3s_z_q856);

  /// OUTPUT REGISTERS
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      s3a_valid <= 1'b0;
      s3a_shift <= '0;
      s3a_x_q856 <= '0;
      s3a_y_q856 <= '0;
      s3a_z_q856 <= '0;
      s3s_valid <= 1'b0;
      s3s_x_q856 <= '0;
      s3s_y_q856 <= '0;
      s3s_z_q856 <= '0;
      s3b_valid <= 1'b0;
      s3b_x_q131 <= '0;
      s3b_y_q131 <= '0;
      s3b_z_q131 <= '0;
      m00_axis_tvalid <= 1'b0;
      m00_axis_tdata <= '0;
      // m00_axis_tlast <= 1'b0;
      // m00_axis_tstrb <= '1;
    end else if (pipe_en) begin
      s3a_valid <= s3p_valid;
      if (s3p_valid) begin
        s3a_shift <= s3p_shift;
        s3a_x_q856 <= s3a_x_q856_w;
        s3a_y_q856 <= s3a_y_q856_w;
        s3a_z_q856 <= s3a_z_q856_w;
      end

      s3s_valid <= s3a_valid;
      if (s3a_valid) begin
        s3s_x_q856 <= s3s_x_q856_w;
        s3s_y_q856 <= s3s_y_q856_w;
        s3s_z_q856 <= s3s_z_q856_w;
      end

      s3b_valid <= s3s_valid;
      if (s3s_valid) begin
        s3b_x_q131 <= s3b_x_q131_w;
        s3b_y_q131 <= s3b_y_q131_w;
        s3b_z_q131 <= s3b_z_q131_w;
      end

      m00_axis_tvalid <= s3b_valid;
      if (s3b_valid) begin
        m00_axis_tdata <= {32'b0, s3b_z_q131, s3b_y_q131, s3b_x_q131};
        // m00_axis_tlast <= 1'b0;
        // m00_axis_tstrb <= '1;
      end
    end
  end

endmodule

`default_nettype wire
