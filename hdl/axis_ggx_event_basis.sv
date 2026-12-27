`timescale 1ns / 1ps
`default_nettype none

module axis_ggx_event_basis #
  (
    parameter integer C_S00_AXIS_TDATA_WIDTH	= 128,
		parameter integer C_M00_AXIS_TDATA_WIDTH	= 96,
		parameter integer FRAC_BITS = 32
	)
	(
		// Ports of Axi Slave Bus Interface S00_AXIS
		input wire  s00_axis_aclk, s00_axis_aresetn,
		input wire  s00_axis_tlast, s00_axis_tvalid,
		input wire [C_S00_AXIS_TDATA_WIDTH-1 : 0] s00_axis_tdata, // {alpha, view_z, view_y, view_x}
		input wire [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] s00_axis_tstrb,
		output logic  s00_axis_tready,

		// Ports of Axi Master Bus Interface M00_AXIS
		input wire  m00_axis_aclk, m00_axis_aresetn,
		input wire  m00_axis_tready,
		output logic  m00_axis_tvalid, m00_axis_tlast,
		output logic signed [C_M00_AXIS_TDATA_WIDTH-1 : 0] m00_axis_tdata, // (vhz, vhy, vhx) (Q1.31 signed)
		output logic [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] m00_axis_tstrb,

    /// ADDITIONAL OUTPUTS
    output logic signed [C_M00_AXIS_TDATA_WIDTH-1:0] T1, // {t1z, t1y, t1x}
    output logic signed [C_M00_AXIS_TDATA_WIDTH-1:0] T2  // {t2z, t2y, t2x}
	);

	localparam logic signed [FRAC_BITS-1:0] ONE_Q1 		 = 32'h7FFF_FFFF; // 1 in Q1.31
	localparam logic signed [FRAC_BITS-1:0] NEG_ONE_Q1 = 32'h8000_0000; // -1
	localparam logic 		[FRAC_BITS-1:0] ONE_Q0 		 = 32'hFFFF_FFFF; // 1 in UQ0.32
	localparam logic 		[FRAC_BITS-1:0] UQ0_32_MIN = 32'h0002_0000; // XMIN = 2^-15

	wire 				[31:0] alpha_in  = s00_axis_tdata[127:96];
	wire signed [31:0] view_z_in = s00_axis_tdata[95:64];
	wire signed [31:0] view_y_in = s00_axis_tdata[63:32];
	wire signed [31:0] view_x_in = s00_axis_tdata[31:0];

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

  // These roundings synthesise as a saturation compare feeding the increment's
  // carry chain (9-10 levels, ~2.3-2.5 ns of logic), which is what puts them on
  // the critical path. DO NOT try to fix that by rewriting the expression:
  // computing `t+1` and the condition in parallel and muxing was built and
  // MEASURED here, and Vivado canonicalises it to the byte-identical netlist --
  // same endpoint, same 9 levels, same 2.314 ns, same slack to three decimals.
  // Only a real register between the route and the carry chain moves it; see
  // STAGE 0Q below.
  function automatic logic signed [24:0] rnd_s25(input logic signed [31:0] a);
    logic signed [24:0] t;
    begin
      t = $signed(a[31:7]);
      rnd_s25 = (a[6] && t != 25'sh0FFFFFF) ? t + 25'sh0000001 : t;
    end
  endfunction

  function automatic logic signed [24:0] rnd_u25(input logic [31:0] u);
    logic [23:0] t;
    begin
      t = u[31:8];
      rnd_u25 = $signed({1'b0, ((u[7] && t != 24'hFFFFFF) ? t + 24'h000001 : t)});
    end
  endfunction

	// Quantized to a single DSP48E1 (18b x 25b) with round-half-up operands, so
	// the product needs no fabric cascade. Q1.31 x UQ0.32 -> Q1.31.
	function automatic logic signed [31:0] mul_q131_uq032_to_q131(
		input logic signed [31:0] q131,
		input logic 			 [31:0] uq032
	);
		logic signed [17:0] q131_18;    // Q1.17
		logic signed [24:0] uq032_25;   // UQ0.24 (positive)
		logic signed [42:0] prod_q1_41; // Q1.41
		begin
				q131_18    = rnd_s18(q131);
				uq032_25   = rnd_u25(uq032);
				prod_q1_41 = q131_18 * uq032_25;                 // Q1.17 * UQ0.24 -> Q1.41
				// Round-half-up on the product too: a bare >>> truncates toward -inf and
			// reintroduces the same systematic bias the operand rounding removes.
			// The constant add maps to the DSP48E1 C port, so it costs no fabric.
			mul_q131_uq032_to_q131 = 32'((prod_q1_41 + 43'sh200) >>> 10); // Q1.41 -> Q1.31
		end
	endfunction

	// Operands ALREADY narrowed+rounded upstream (registered), clean reg -> DSP.
	// The `>>>10` (with round constant) is a constant shift = free bit-select.
	function automatic logic signed [31:0] mul_pre_q131_uq032_to_q131(
		input logic signed [17:0] q131_18,
		input logic signed [24:0] uq032_25
	);
		logic signed [42:0] prod_q1_41;
		begin
			prod_q1_41 = q131_18 * uq032_25;
			mul_pre_q131_uq032_to_q131 = 32'((prod_q1_41 + 43'sh200) >>> 10);
		end
	endfunction

	// Product carried at its natural 43-bit Q2.41 (was zero-inflated to Q2.62; the
	// low 21 bits were always zero). Operands are ALREADY narrowed+rounded upstream
	// (registered), so this is a clean reg -> DSP. Consumers (sat_shift31_q241, the
	// z2 bit-slices) re-index by -21. Shrinks the t2a / z2 registers + their nets.
	function automatic logic signed [42:0] mul_pre_q131_q131_to_q241(
		input logic signed [17:0] a_18,
		input logic signed [24:0] b_25
	);
		begin
			mul_pre_q131_q131_to_q241 = a_18 * b_25; // Q1.17 * Q1.24 -> Q2.41
		end
	endfunction

	// Operands ALREADY narrowed+rounded upstream (registered), clean reg -> DSP.
	//
	// #36, MEASURED AND REJECTED: a negating variant of this function
	// (`-48'(a_18 * b_25)` before the <<<22, so the negate is only 42 bits) does
	// NOT put the negate on the DSP48E1 post-adder. Vivado builds it in fabric
	// instead, and the cost is not the 11 CARRY4 -- it is that a combinational
	// negate between the multiply array and t1a_x takes t1a_x's PREG absorption
	// away. The DSP then reports Prop_dsp48e1_CLK_P = 4.009 ns (AREG/BREG -> the
	// whole 18x25 array -> P, unregistered) and the negate lands on top of it:
	//   u_basis/mul_pre_neg_.../CLK -> u_basis/t1a_x_reg[63]/D
	//   -1.663 (WNS), 6.688 ns, 90.3% logic, 350 failing endpoints design-wide
	// against -0.341 / 12 before it. Do not re-derive; see stage 4AN below for
	// the split that was taken instead.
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

	function automatic logic signed [63:0] mul_q131_q725_to_q856(
		input logic signed [31:0] q131,
		input logic 			 [31:0] q725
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
  
	function automatic logic signed [63:0] round_shift_right_signed(
		input logic signed [63:0] val_wide,
		input int unsigned sh
	);
		logic signed [63:0] add;
		begin
			if (sh==0) round_shift_right_signed = val_wide;
			else begin
				add = (val_wide >>> (sh-1)) & 64'sd1; // "round half up"
				round_shift_right_signed = (val_wide >>> sh) + add;
			end
		end
	endfunction

	// Q1.31 saturation by OVERFLOW DECODE, not by comparison.
	//
	// This was two 64-bit magnitude compares (`> 0x7FFF_FFFF`, `< 0xFFFF_FFFF_
	// 8000_0000`) -- two full-width carry chains, on both lanes, in stage 4c.
	// A signed 64-bit value fits in signed 32 bits exactly when val[63:31] are
	// all copies of the sign bit, so the compares are really a 33-bit all-equal
	// reduction: ~2 LUT6 levels and no carry chain at all. Same idiom as
	// sat_shift31 below, which decides overflow with `r[32] != r[31]`.
	//
	// Bit-identical, and the four boundaries that prove it:
	//   0x0000_0000_7FFF_FFFF -> top all 0 -> in range  -> 0x7FFF_FFFF
	//   0x0000_0000_8000_0000 -> top = 0..01           -> ONE_Q1
	//   0xFFFF_FFFF_8000_0000 -> top all 1 -> in range  -> 0x8000_0000 (= NEG_ONE_Q1)
	//   0xFFFF_FFFF_7FFF_FFFF -> top = 1..10           -> NEG_ONE_Q1
	//
	// Cheapening this cone is what makes the z2 operand register (stage SQP)
	// affordable: SQP closed its own 16 endpoints but pushed THIS cone to -0.243.
	function automatic logic signed [31:0] satq131(input logic signed [63:0] val);
    logic [32:0] top;
    begin
      top = val[63:31];
      if (&top || ~|top) satq131 = val[31:0];               // sign-extended: fits
      else               satq131 = val[63] ? NEG_ONE_Q1 : ONE_Q1;
    end
  endfunction

  // Fast round-shift-right-by-31 + saturate for Q2.62 -> Q1.31.
  // Uses val64[63:62] 2-bit overflow decode instead of 64-bit comparison.
  // val64[63:62]==01 -> positive overflow -> ONE_Q1
  // val64[63:62]==10 -> negative overflow -> NEG_ONE_Q1
  // else: 33-bit add for rounding, overflow check on sign bits.
  function automatic logic signed [31:0] sat_shift31(input logic signed [63:0] val64);
    logic [32:0] r;
    begin
      r = {val64[63], val64[62:31]} + 33'(val64[30]);
      if (r[32] != r[31])
        sat_shift31 = r[32] ? NEG_ONE_Q1 : ONE_Q1;
      else
        sat_shift31 = r[31:0];
    end
  endfunction

  // Q2.41 (44-bit, one guard bit above Q2.41 so the t2a subtraction can't wrap)
  // -> Q1.31, saturating. Equivalent to sat_shift31 with indices -21: v>>10 is
  // the old val64>>31, v[9] the old round bit [30]. Bit-identical to sat_shift31
  // for every non-overflow value, and saturates correctly at the boundary.
  localparam logic signed [33:0] Q131_MAX_34 =  34'sd2147483647; //  2^31 - 1
  localparam logic signed [33:0] Q131_MIN_34 = -34'sd2147483648; // -2^31
  // Split out of the old sat_shift31_q241 (issue #17): the 34-bit rounding add
  // and the two 34-bit saturating compares used to share a cycle, ~9 CARRY4
  // back to back. Stage 5c now does the add, stage 5d the saturate.
  function automatic logic signed [33:0] rnd_shift31_q241(input logic signed [43:0] v);
    begin
      rnd_shift31_q241 = $signed(v[43:10]) + $signed({33'b0, v[9]});
    end
  endfunction

  function automatic logic signed [31:0] sat34_to_q131(input logic signed [33:0] s);
    begin
      if      (s > Q131_MAX_34) sat34_to_q131 = ONE_Q1;
      else if (s < Q131_MIN_34) sat34_to_q131 = NEG_ONE_Q1;
      else                      sat34_to_q131 = s[31:0];
    end
  endfunction

	function automatic logic [31:0] clamp_uq032_min(input logic [31:0] x);
		clamp_uq032_min = (x > UQ0_32_MIN) ? x : UQ0_32_MIN;
	endfunction

	logic pipe_en;
	assign pipe_en = m00_axis_tready || !m00_axis_tvalid;

	wire norm_in_ready;
	wire norm_out_valid;
	// Front enable (s0r, s0p, s0): advances on norm3's handshake alone.
	//
	// This was `pipe_en && norm_in_ready`. norm3 accepts on `s0_valid &&
	// norm_in_ready`, so whenever the output was stalled and norm3 was not, s0
	// stood still while norm3 took it, once per free slot: 12 Commands in, 18
	// bases out. Unreachable with one Command in flight, which was the rule until
	// Commands overlapped. sim/test_ggx_event_basis.py keeps the case.
	logic s0_valid;
	wire norm_en = !s0_valid || norm_in_ready;

	assign s00_axis_tready = norm_en;

	wire inv_in_ready;
  wire inv_out_valid;
	logic [31:0] inv_len_q7_25;

	/// STAGE 0R: pre-round the warp multiply operands into registers so stage 0's
	/// DSP multiply is a clean reg -> DSP path. Shares the norm_en enable, so the
	/// whole front (s0r, s0) stalls together with no data loss; adds one cycle.
	///
	/// A further input-capture stage ahead of this one (raw alpha/view registered
	/// before rounding) was BUILT AND MEASURED, to split the module-boundary route
	/// out of axis_ggx_control from the rnd_u25 carry chain. It fixed its own
	/// target -- alpha_r25 went -0.051 -> +0.132 -- and LOST 0.091 ns of design
	/// WNS anyway: -0.051/1 endpoint became -0.142/24, the new ones mostly clock
	/// enable routes (t2b_y_r_reg/CEB2, t2a_x_reg/CEA2) at 1 logic level and
	/// ~4.2 ns of route. The 128 extra flops and the longer enable chain cost
	/// more in placement than the split bought. Do not re-add it.
	logic s0r_valid;
	// (* keep *): stage 0P below is a SECOND operand register, for the warp DSPs to
	// absorb as AREG/BREG (#34). Without the keep Vivado absorbs both and the
	// rnd_s18/rnd_u25 carry lands back on the reg -> DSP path -- the relocation
	// #24 paid 0.281 ns to undo. See docs/archive/handoff.md, "#24 is DONE".
	(* keep = "true" *) logic signed [17:0] vx_r18, vy_r18;
	(* keep = "true" *) logic signed [24:0] alpha_r25;
	logic signed [31:0] vz_0r;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s0r_valid <= 1'b0;
			vx_r18 <= '0; vy_r18 <= '0; alpha_r25 <= '0; vz_0r <= '0;
		end else if (norm_en) begin
			s0r_valid <= s00_axis_tvalid;
			if (s00_axis_tvalid) begin
				vx_r18    <= rnd_s18(view_x_in);
				vy_r18    <= rnd_s18(view_y_in);
				alpha_r25 <= rnd_u25(alpha_in);
				vz_0r     <= view_z_in;
			end
		end
	end

	/// STAGE 0P (#34): the operand register the two warp DSPs absorb as AREG/BREG.
	///
	/// 0R already registered these, but the routed netlist read `AREG=0 BREG=0
	/// MREG=0 PREG=1` on both mul_pre_q131_uq032_to_q131 cells: nothing on the
	/// DSP's input side, so the route out of vx_r18 and the whole 18x25 array sat
	/// in one cycle. 10 of u_basis's 40 failing endpoints were these two cells
	/// (8 on _return0, 2 on __0). Per-burst, so the cycle is free.
	logic s0p_valid;
	logic signed [17:0] vx_p18, vy_p18;
	logic signed [24:0] alpha_p25;
	logic signed [31:0] vz_0p;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s0p_valid <= 1'b0;
			vx_p18 <= '0; vy_p18 <= '0; alpha_p25 <= '0; vz_0p <= '0;
		end else if (norm_en) begin
			s0p_valid <= s0r_valid;
			if (s0r_valid) begin
				vx_p18    <= vx_r18;
				vy_p18    <= vy_r18;
				alpha_p25 <= alpha_r25;
				vz_0p     <= vz_0r;
			end
		end
	end

	/// STAGE 0: WARP VIEW VECTOR
	// s0_valid is declared beside norm_en, which reads it.
	logic signed [31:0] vx_scaled, vy_scaled, vz_00; // Q1.31
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s0_valid <= 1'b0;
			vx_scaled <= '0; vy_scaled <= '0; vz_00 <= '0;
		end else if (norm_en) begin
			s0_valid <= s0p_valid;
			if (s0p_valid) begin
				vx_scaled <= mul_pre_q131_uq032_to_q131(vx_p18, alpha_p25);
				vy_scaled <= mul_pre_q131_uq032_to_q131(vy_p18, alpha_p25);
				vz_00 		<= vz_0p;
			end
		end
	end

	/// STAGE 1: NORMALIZE WARPED VIEW VECTOR w/ axis_fixed_norm3
	logic [127:0] norm_out;
	wire signed [31:0] vh_z = $signed(norm_out[95:64]);
	wire signed [31:0] vh_y = $signed(norm_out[63:32]);
	wire signed [31:0] vh_x = $signed(norm_out[31:0]);
	// ---------------------------------------------------------------------
	// HANDSHAKE CHAIN (hs_*)
	//
	// Named hs_* on purpose. The T2 arithmetic band further down this same
	// file uses t2a_*/t2b_*, and the handshake stages used to be s2a_*/s2b_*
	// -- one character apart, in a 630-line file, which has already caused
	// real confusion about which band holds the critical path.
	//
	// Four uniform elastic register stages: zop -> sq -> sub -> clamp. A stage
	// may accept when it is empty, or when its successor is accepting this
	// cycle. Nothing here observes pipe_en. Backpressure arrives through
	// inv_in_ready, which the folded inverse-sqrt drops while busy and which
	// goes low when that engine's own output stalls against pipe_en. One
	// discipline, propagating one way.
	//
	// The old chain read:
	//     stage_2a_ready = stage_2b_ready || !s2a_valid_reg
	// With pipe_en low, stage_2b_ready was low, so this reduced to "stage 2a
	// is empty" and asserted anyway. Stage 2 -- not gated by pipe_en -- then
	// cleared its valid bit, while stage 2a -- which was gated -- never
	// latched the payload. The beat vanished with no error and no stall.
	// Issue #11 has the test that reaches it: 6 items in, 2 out.
	//
	// Do NOT reintroduce that bypass term to save a cycle. With one basis in
	// flight it never saved one; it was pure risk.
	// ---------------------------------------------------------------------
	logic hs_zop_valid, hs_sqp_valid, hs_sq_valid, hs_sub_valid, hs_clamp_valid;

	wire hs_clamp_ready = !hs_clamp_valid || inv_in_ready;
	wire hs_sub_ready   = !hs_sub_valid   || hs_clamp_ready;
	wire hs_sq_ready    = !hs_sq_valid    || hs_sub_ready;
	wire hs_sqp_ready   = !hs_sqp_valid   || hs_sq_ready;
	// ZOP feeds SQP twice, x then y, and is free only once y has gone.
	logic zop_on_y;
	wire hs_zop_ready   = !hs_zop_valid   || (hs_sqp_ready && zop_on_y);

	// A load is also exactly the condition under which the PRECEDING stage's
	// payload leaves, so each stage clears on its successor's load.
	wire hs_zop_load   = norm_out_valid && hs_zop_ready;
	wire hs_sqp_load   = hs_zop_valid   && hs_sqp_ready;
	wire hs_sq_load    = hs_sqp_valid   && hs_sq_ready;
	wire hs_sub_load   = hs_sq_valid    && hs_sub_ready;
	wire hs_clamp_load = hs_sub_valid   && hs_clamp_ready;
	wire hs_zop_done   = hs_sqp_load    && zop_on_y;

	// event_basis is once-per-burst: fold this norm3's inv_sqrt (bit-identical,
	// removes its scattered sideband delay lines = the biggest route-bound bucket).
	axis_fixed_norm3 #(.FOLD_INVSQRT(1)) normalize_warped_view (
		.s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b0),
    .s00_axis_tvalid(s0_valid),
    .s00_axis_tdata({32'b0, vz_00, vy_scaled, vx_scaled}),
    .s00_axis_tstrb('1),
    .s00_axis_tready(norm_in_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tlast(),
    .m00_axis_tvalid(norm_out_valid),
    .m00_axis_tdata(norm_out),
    .m00_axis_tstrb(),
    .m00_axis_tready(hs_zop_ready)
	);

	/// STAGE 2 computes lensq = Vh.x^2 + Vh.y^2, the squared length T1 divides by.
	///
	/// Both squares go through ONE DSP, x then y: SQP and SQ carry two beats per
	/// Command and SUB adds them.
	///
	/// It used to be 1 - Vh.z^2, equal on paper. Near
	/// normal incidence that subtracts two numbers close to 1, so the 18-bit
	/// rounding of z (2^-18) became the answer: with alpha 0.35 and the view 1
	/// degree off normal, lensq is 3.7e-5 and T1 and T2 came out the wrong length,
	/// moving the lobe's median angle by 21%. Squares of the small components keep
	/// their relative precision.
	///
	/// STAGE ZOP payload: the ROUNDED operands, registered ahead of the squares so
	/// each is a clean reg -> DSP -> reg multiply. Its handshake is the hs_* chain
	/// above, the same one every stage here uses. The z in the stage names is
	/// historical.
	// ZOP does the rounding and is HELD IN FABRIC; SQP below is the fanout-1 pair
	// the squaring DSP absorbs.
	//
	// Without SQP this DSP carries #40's defect: routed it read `AREG=0 BREG=0
	// MREG=0 PREG=1 USE_DPORT=1 ADREG=1` -- the 25-bit operand absorbed into the
	// pre-adder register, the 18-bit B port with NO register between the pin and
	// the multiply array, so 3.711 ns of the 5 ns period went to the B pin's setup
	// arc alone. It held WNS at -0.105 over 16 endpoints, every one at ZERO logic
	// levels, and phys_opt could not touch them (nothing on the path to move).
	//
	// SQP was built at `5a2619e` and reverted once: it fixed the cell
	// (`AREG=1 BREG=1 USE_DPORT=0`, all 16 endpoints closed) but the placer then
	// pushed `satq131 -> t1c_x_reg[*]` to -0.243. It is reinstated here on top of
	// the satq131 overflow decode above, which took that cone off its carry chains.
	(* keep = "true" *) logic signed [17:0] hx_r18, hy_r18;
	(* keep = "true" *) logic signed [24:0] hx_r25, hy_r25;
	logic [95:0] Vh_2r;

	/// STAGE SQP payload: the operand pair the squaring DSP absorbs as AREG/BREG.
	logic signed [17:0] h_p18;
	logic signed [24:0] h_p25;
	logic sqp_is_y, sq_is_y;
	logic [95:0] Vh_2p;

	/// STAGE 2: COMPUTE LENGTH SQAURED (vhx^2 + vhy^2)
	logic signed [42:0] h2_q241;   // Q2.41, x^2 then y^2
	// Both attributes keep this at ONE DSP. Left alone Vivado moves the add into a
	// DSP48 and clones the multiplier to feed it (measured at cc65f12: 80, not 79).
	(* keep = "true" *) logic signed [42:0] x2_hold;
	logic [95:0] Vh_20;

	// Both squares are non-negative and sum to at most 1 plus rounding.
	(* use_dsp = "no" *) wire [42:0] sum_q241 = x2_hold + h2_q241;

	// Payload registers for the clamp stage (was "stage 2b")
	logic [31:0] lensq_xy_reg;
	logic        lensq_branch_reg;
	logic [95:0] Vh_21_reg;

	// Payload registers for the sub stage (was "stage 2a")
	logic [31:0] lensq_sub_reg;
	logic [95:0] Vh_21a_reg;

	// STAGE ZOP -- register the rounded z operands (the rounding rides
	// norm3_out -> reg, keeping it off the DSP path).
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			hs_zop_valid <= 1'b0;
			hx_r18 <= '0; hx_r25 <= '0; hy_r18 <= '0; hy_r25 <= '0;
			Vh_2r <= '0;
		end else begin
			if (hs_zop_load) begin
				hs_zop_valid <= 1'b1;
				hx_r18 <= rnd_s18(vh_x);  hx_r25 <= rnd_s25(vh_x);
				hy_r18 <= rnd_s18(vh_y);  hy_r25 <= rnd_s25(vh_y);
				Vh_2r   <= norm_out[95:0];
			end else if (hs_zop_done) begin
				hs_zop_valid <= 1'b0;
			end
		end
	end

	// STAGE SQP -- the operand pair the squaring DSP absorbs as AREG/BREG. The
	// x/y select sits ahead of it; the rounding is in ZOP, which `keep` pins in fabric.
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			hs_sqp_valid <= 1'b0;
			h_p18 <= '0; h_p25 <= '0;
			sqp_is_y <= 1'b0; zop_on_y <= 1'b0;
			Vh_2p <= '0;
		end else begin
			if (hs_sqp_load) begin
				hs_sqp_valid <= 1'b1;
				h_p18    <= zop_on_y ? hy_r18 : hx_r18;
				h_p25    <= zop_on_y ? hy_r25 : hx_r25;
				sqp_is_y <= zop_on_y;
				zop_on_y <= !zop_on_y;
				Vh_2p   <= Vh_2r;
			end else if (hs_sq_load) begin
				hs_sqp_valid <= 1'b0;
			end
		end
	end

	// STAGE SQ -- square the pre-rounded operand (clean reg -> DSP -> reg)
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			hs_sq_valid <= 1'b0;
			Vh_20			<= '0;
			h2_q241 <= '0;
			sq_is_y <= 1'b0;
		end else begin
			if (hs_sq_load) begin
				hs_sq_valid <= 1'b1;
				h2_q241 <= mul_pre_q131_q131_to_q241(h_p18, h_p25);
				sq_is_y <= sqp_is_y;
				Vh_20		<= Vh_2p;
			end else if (hs_sub_load) begin
				hs_sq_valid <= 1'b0;
			end
		end
	end

	// STAGE SUB -- x^2 + y^2, saturated to UQ0.32
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn == 0) begin
			hs_sub_valid        <= 1'b0;
			lensq_sub_reg       <= '0;
			x2_hold             <= '0;
			Vh_21a_reg          <= '0;
		end else begin
			if (hs_sub_load) begin
				// The x beat is only held; the y beat completes the Command.
				hs_sub_valid        <= sq_is_y;
				if (!sq_is_y) x2_hold <= h2_q241;
				lensq_sub_reg       <= (sum_q241[42] | sum_q241[41]) ? ONE_Q0 : sum_q241[40:9];
				Vh_21a_reg          <= Vh_20;
			end else if (hs_clamp_load) begin
				hs_sub_valid <= 1'b0;
			end
		end
	end

	// STAGE CLAMP -- clamp to the inverse-sqrt's minimum argument
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn == 0) begin
			hs_clamp_valid   <= 1'b0;
			lensq_xy_reg     <= '0;
			lensq_branch_reg <= 1'b0;
			Vh_21_reg        <= '0;
		end else begin
			if (hs_clamp_load) begin
				hs_clamp_valid   <= 1'b1;
				lensq_xy_reg     <= clamp_uq032_min(lensq_sub_reg);
				lensq_branch_reg <= lensq_sub_reg < UQ0_32_MIN;
				Vh_21_reg        <= Vh_21a_reg;
			end else if (hs_clamp_valid && inv_in_ready) begin
				hs_clamp_valid <= 1'b0;
			end
		end
	end

	wire lensq_branch = lensq_branch_reg;
	wire [31:0] lensq_xy = lensq_xy_reg;
	wire [95:0] Vh_21 = Vh_21_reg;
 
	wire [31:0] delayed_Vh_x, delayed_Vh_y, delayed_Vh_z;
	wire [3:0] delayed_shift;
	wire [95:0] delayed_Vh = {delayed_Vh_z, delayed_Vh_y, delayed_Vh_x};
	wire use_inv_sqrt = ~delayed_shift[0];
 
	/// STAGE 3: 1 / SQRT(LENSQ). event_basis is once-per-burst, so use the FOLDED
	/// (sequential) inv_sqrt: bit-identical to the pipelined _nodsp but ~75x fewer
	/// FFs and no scattered sideband delay lines -- the dominant route-bound
	/// congestion in this block. inv_in_ready is the head of the hs_* elastic
	/// chain above, so the folded engine's busy-stall backpressures cleanly all
	/// the way to norm3's output handshake.
	axis_fixed_inv_sqrt_folded # (
    .FRAC_BITS(FRAC_BITS),
    .ADDR_BITS(14)
  ) u_inv_sqrt (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b0),
    .s00_axis_tvalid(hs_clamp_valid),
    .s00_axis_tdata(lensq_xy),
    .s00_axis_tstrb('1),
    .s00_axis_tready(inv_in_ready),
    
    .s00_axis_user_x(Vh_21[31:0]),
    .s00_axis_user_y(Vh_21[63:32]),
    .s00_axis_user_z(Vh_21[95:64]),
    .s00_axis_user_shift({3'b0, lensq_branch}),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tlast(),
    .m00_axis_tvalid(inv_out_valid),
    .m00_axis_tdata(inv_len_q7_25),
    .m00_axis_tstrb(),
    .m00_axis_tready(pipe_en),
    
    .m00_axis_user_x(delayed_Vh_x),
    .m00_axis_user_y(delayed_Vh_y),
    .m00_axis_user_z(delayed_Vh_z),
    .m00_axis_user_shift(delayed_shift)
  );

	/// STAGE 3R: pre-round the stage-4a multiply operands (from the inv_sqrt
	/// output) into registers, so 4a's DSP multiply is a clean reg -> DSP path.
	/// Adds one pipeline cycle; Vh and use_inv_sqrt ride through it so everything
	/// downstream stays aligned.
	logic s3r_valid;
	logic use_inv_sqrt_3r;
	logic [95:0] Vh_3r;
	// (* keep *): stage 3P below is the register the t1a DSPs absorb; these are the
	// fabric capture that has to survive it. Same argument as 0R above.
	(* keep = "true" *) logic signed [17:0] vhy_r18_3r, vhx_r18_3r;
	(* keep = "true" *) logic signed [24:0] invlen_r25_3r;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s3r_valid <= 1'b0;
			use_inv_sqrt_3r <= 1'b0;
			Vh_3r <= '0;
			vhy_r18_3r <= '0; vhx_r18_3r <= '0; invlen_r25_3r <= '0;
		end else if (pipe_en) begin
			s3r_valid <= inv_out_valid;
			if (inv_out_valid) begin
				use_inv_sqrt_3r <= use_inv_sqrt;
				Vh_3r <= delayed_Vh;
				vhy_r18_3r    <= rnd_s18($signed(delayed_Vh[63:32]));
				vhx_r18_3r    <= rnd_s18($signed(delayed_Vh[31:0]));
				invlen_r25_3r <= rnd_u25(inv_len_q7_25);
			end
		end
	end

	/// STAGE 3P (#34): the operand register the two t1a DSPs absorb as AREG/BREG.
	///
	/// Routed, `mul_pre_q131_q725_to_q8560_return0__0` read `AREG=0 BREG=0 MREG=0
	/// PREG=1` and carried 6 failing endpoints (4 on A, 2 on B, worst -0.115, all
	/// at ZERO logic levels -- the whole 18x25 array in the operand route's cycle).
	/// Its sibling `_return0` already had AREG=1 BREG=1 and is NOT this defect: its
	/// 3 inbound endpoints run 8 logic levels out of the inv_sqrt output and belong
	/// to #36. This stage is for the sibling that has nothing to absorb.
	logic s3p_valid;
	logic use_inv_sqrt_3p;
	logic [95:0] Vh_3p;
	logic signed [17:0] vhy_p18, vhx_p18;
	logic signed [24:0] invlen_p25;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s3p_valid <= 1'b0;
			use_inv_sqrt_3p <= 1'b0;
			Vh_3p <= '0;
			vhy_p18 <= '0; vhx_p18 <= '0; invlen_p25 <= '0;
		end else if (pipe_en) begin
			s3p_valid <= s3r_valid;
			if (s3r_valid) begin
				use_inv_sqrt_3p <= use_inv_sqrt_3r;
				Vh_3p           <= Vh_3r;
				vhy_p18         <= vhy_r18_3r;
				vhx_p18         <= vhx_r18_3r;
				invlen_p25      <= invlen_r25_3r;
			end
		end
	end

	/// STAGE 4: FORM T1
	logic s4a_valid, s4an_valid, s4b_valid, s4c_valid;
	logic use_inv_sqrt_40, use_inv_sqrt_4an, use_inv_sqrt_41, use_inv_sqrt_42;
	logic signed [63:0] t1a_x, t1a_y;
	// STAGE 4AN (issue #36): the negate gets its own cycle.
	//
	// T1B used to be `round_shift_right_signed(-t1a_x, 23)` -- a 64-bit negate
	// chained into a 64-bit rounding increment, two carry chains out of the DSP's
	// PREG in one cycle. Routed at `7c63be7` that was 12 CARRY4 / 13 logic levels
	// at 64.6% logic, the design's WNS holder at -0.341, and 10 of the 12 failing
	// endpoints in the whole design were `t1b_x_shift_reg[*]`. The y lane runs the
	// same function without the negate and had ZERO failing endpoints, which is
	// as direct as this evidence gets.
	//
	// 4AN negates; 4B rounds from a register. Same trade as stage 4D (#17) one
	// stage later. u_basis is per-burst and joined to its neighbours by AXI-Stream
	// handshake, so the extra cycle costs no per-sample throughput and there is no
	// latency function in ggx_latency_pkg to update -- but Vh_4* and
	// use_inv_sqrt_4* are carried stage by stage, so both extend by one here.
	logic signed [63:0] t1an_x, t1an_y;
	logic signed [63:0] t1b_x_shift, t1b_y_shift;
	logic signed [31:0] t1c_x, t1c_y;
	// Pre-rounded, pre-narrowed operands for the stage-5a DSP multiplies, rounded
	// in 4d and HELD IN FABRIC.
	//
	// These used to carry no `keep`, deliberately: with no 4E stage they were the
	// only register the t2a DSPs had to absorb, and pinning them in fabric would
	// have left the operand port with nothing. That reasoning was right, and the
	// answer to it is the 4E stage below rather than the absorption -- because
	// what the DSPs actually absorbed them as is the PRE-ADDER register
	// (USE_DPORT=1 ADREG=1 AREG=0), whose pin setup is 1.756 ns. That put rnd_s25
	// back on the reg -> DSP path the 4d split exists to keep it off, and routed
	// at `4255c2f` it held WNS and every remaining endpoint in the design:
	//   t1c_y_reg[6]/C  -> t2a_x_reg/D[0]    -0.215 (WNS), 2 levels, 78.1% route
	//   t1c_y_reg[6]/C  -> t2a_z0_reg/A[0]   -0.195
	//   t1c_x_reg[15]/C -> t2b_z_r_reg/D[0]  -0.026
	//   t1c_x_reg[15]/C -> t2b_y_r_reg/A[0]  -0.006
	// Same defect, same fix as `keep` + A0P on reproject's a-side and B0R + B0P
	// on its b-side.
	(* keep = "true" *) logic signed [24:0] t1c_x_r25, t1c_y_r25;
	logic signed [17:0] vh42_z_r18, vh42_x_r18, vh42_y_r18;
	logic [95:0] Vh_40, Vh_4an, Vh_41, Vh_42;
	// STAGE 4D (issue #17): splits satq131 from rnd_s25. Both used to run in 4c
	// on the same cycle -- a 64-bit saturating compare feeding a 25-bit rounding
	// increment, then straight into the DSP A port (Vivado absorbs t1c_*_r25 as
	// the DSP's AREG). That is two carry chains and the DSP setup in one cycle,
	// and it was the block's WNS holder at -2.139. Now 4c registers the
	// saturated value and 4d rounds it from a 32-bit register.
	// event_basis is PER-BURST, so the extra cycle costs nothing.
	logic s4d_valid;
	logic use_inv_sqrt_43;
	logic [95:0] Vh_43;
	logic signed [31:0] t1c_x_d, t1c_y_d;
	logic signed [17:0] vh43_z_r18, vh43_x_r18, vh43_y_r18;

	// STAGE 4E: one fanout-1 operand pair per stage-5a multiply, for the DSP to
	// absorb as a real AREG/BREG instead of eating t1c_*_r25 into its pre-adder.
	//
	// #34 built this stage at `fa7ce38`, measured it, and took it OUT on cost:
	// together with a "4A2" product register it cost ~490 flops (+388 FF / +320
	// LUT) to close three endpoints worth -0.004, -0.004 and -0.009, and the
	// per-sample blocks lost 0.3 ns to the resulting placement. That was the right
	// call on those numbers. It is reinstated here on different numbers, and 4A2
	// is NOT: after the reproject b-side fix (B0R), these four ports held ALL FIVE
	// of the design's remaining failing endpoints and 0.215 ns of WNS, so the cost
	// per endpoint that ruled the stage out has inverted. Watch the area anyway --
	// #34's trap is about this exact stage.
	//
	// Only the 'b' operand needs the split (t1c_*_r25 is what the pre-adder ate);
	// the 'a' operand is carried alongside so each multiply gets a dedicated,
	// fanout-1 pair, which is what makes the pair absorbable at all.
	logic s4e_valid;
	logic use_inv_sqrt_4e;
	logic [95:0] Vh_4e;
	logic signed [31:0] t1c_x_e, t1c_y_e;
	logic signed [17:0] t2a_x_a18, t2a_y_a18, t2a_z0_a18, t2a_z1_a18;
	logic signed [24:0] t2a_x_b25, t2a_y_b25, t2a_z0_b25, t2a_z1_b25;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s4a_valid <= 1'b0;
			s4an_valid <= 1'b0;
			s4b_valid <= 1'b0;
			s4c_valid <= 1'b0;
			use_inv_sqrt_40 <= 1'b0;
			use_inv_sqrt_4an <= 1'b0;
			use_inv_sqrt_41 <= 1'b0;
			use_inv_sqrt_42 <= 1'b0;
			t1a_x <= '0; t1a_y <= '0;
			t1an_x <= '0; t1an_y <= '0;
			t1b_x_shift <= '0; t1b_y_shift <= '0;
			t1c_x <= '0; t1c_y <= '0;
			t1c_x_r25 <= '0; t1c_y_r25 <= '0;
			vh42_z_r18 <= '0; vh42_x_r18 <= '0; vh42_y_r18 <= '0;
			Vh_40 <= '0; Vh_4an <= '0; Vh_41 <= '0; Vh_42 <= '0;
			s4d_valid <= 1'b0;
			use_inv_sqrt_43 <= 1'b0;
			Vh_43 <= '0;
			t1c_x_d <= '0; t1c_y_d <= '0;
			vh43_z_r18 <= '0; vh43_x_r18 <= '0; vh43_y_r18 <= '0;
			s4e_valid <= 1'b0;
			use_inv_sqrt_4e <= 1'b0;
			Vh_4e <= '0;
			t1c_x_e <= '0; t1c_y_e <= '0;
			t2a_x_a18 <= '0; t2a_y_a18 <= '0; t2a_z0_a18 <= '0; t2a_z1_a18 <= '0;
			t2a_x_b25 <= '0; t2a_y_b25 <= '0; t2a_z0_b25 <= '0; t2a_z1_b25 <= '0;
		end else if (pipe_en) begin
			s4a_valid <= s3p_valid;
			if (s3p_valid) begin
				use_inv_sqrt_40 <= use_inv_sqrt_3p;
				Vh_40 <= Vh_3p;
				if (use_inv_sqrt_3p) begin
					// Plain product: t1a_x/t1a_y ARE the DSPs' PREG. Nothing may sit
					// between the multiply array and these registers (#36).
					t1a_x <= mul_pre_q131_q725_to_q856(vhy_p18, invlen_p25);
					t1a_y <= mul_pre_q131_q725_to_q856(vhx_p18, invlen_p25);
				end
			end

			// STAGE 4AN: the negate, alone, straight off the DSPs' PREG. The y
			// lane is carried through unchanged so both lanes stay in step.
			s4an_valid <= s4a_valid;
			if (s4a_valid) begin
				use_inv_sqrt_4an <= use_inv_sqrt_40;
				Vh_4an <= Vh_40;
				if (use_inv_sqrt_40) begin
					t1an_x <= -t1a_x;
					t1an_y <=  t1a_y;
				end
			end

			s4b_valid <= s4an_valid;
			if (s4an_valid) begin
				use_inv_sqrt_41 <= use_inv_sqrt_4an;
				Vh_41 <= Vh_4an;
				if (use_inv_sqrt_4an) begin
					// The rounding add ONLY -- one carry chain, from a register.
					t1b_x_shift <= round_shift_right_signed(t1an_x,23);
					t1b_y_shift <= round_shift_right_signed(t1an_y,23);
				end
			end

			s4c_valid <= s4b_valid;
			if (s4b_valid) begin
				use_inv_sqrt_42 <= use_inv_sqrt_41;
				Vh_42 <= Vh_41;
				// Round Vh_41's three components into the 18-bit DSP operands here,
				// off the 5a reg -> DSP path (Vh_42 <= Vh_41, so round Vh_41).
				vh42_z_r18 <= rnd_s18($signed(Vh_41[95:64]));
				vh42_x_r18 <= rnd_s18($signed(Vh_41[31:0]));
				vh42_y_r18 <= rnd_s18($signed(Vh_41[63:32]));
				if (use_inv_sqrt_41) begin
					// Saturate only. The rounding that used to sit here, on the same
					// cycle and on the same 64-bit value, is now stage 4d.
					t1c_x <= satq131(t1b_x_shift);
					t1c_y <= satq131(t1b_y_shift);
				end
			end

			// STAGE 4D: round the SATURATED, registered 32-bit value into the
			// 25-bit DSP operand. Everything 5a consumes is carried one more
			// stage so it stays aligned.
			s4d_valid <= s4c_valid;
			if (s4c_valid) begin
				use_inv_sqrt_43 <= use_inv_sqrt_42;
				Vh_43 <= Vh_42;
				vh43_z_r18 <= vh42_z_r18;
				vh43_x_r18 <= vh42_x_r18;
				vh43_y_r18 <= vh42_y_r18;
				if (use_inv_sqrt_42) begin
					t1c_x_d <= t1c_x;
					t1c_y_d <= t1c_y;
					t1c_x_r25 <= rnd_s25(t1c_x);
					t1c_y_r25 <= rnd_s25(t1c_y);
				end
			end

			// STAGE 4E: one fanout-1 operand pair per 5a multiply. Plain copies --
			// no arithmetic here, that is all in 4d. This is the register the t2a
			// DSPs absorb, which is what keeps rnd_s25 off the reg -> DSP path.
			s4e_valid <= s4d_valid;
			if (s4d_valid) begin
				use_inv_sqrt_4e <= use_inv_sqrt_43;
				Vh_4e <= Vh_43;
				if (use_inv_sqrt_43) begin
					t1c_x_e <= t1c_x_d;
					t1c_y_e <= t1c_y_d;
					t2a_x_a18  <= vh43_z_r18;  t2a_x_b25  <= t1c_y_r25;
					t2a_y_a18  <= vh43_z_r18;  t2a_y_b25  <= t1c_x_r25;
					t2a_z0_a18 <= vh43_x_r18;  t2a_z0_b25 <= t1c_y_r25;
					t2a_z1_a18 <= vh43_y_r18;  t2a_z1_b25 <= t1c_x_r25;
				end
			end
		end
	end

	/// STAGE 5: FORM T2
	// 5a: DSP multiplies (t2a_*)
	// 5b: register negation/subtraction (breaks 16-CARRY4 chain from DSP PREG)
	// 5c: sat_shift31 (fast 2-bit decode, ~9 CARRY4)
	logic s5a_valid, s5b_valid, s5c_valid;
	logic use_inv_sqrt_50, use_inv_sqrt_5b;
	logic [95:0] T1_out0, T1_out_5b, T1_out_final;
	logic signed [42:0] t2a_x, t2a_y, t2a_z0, t2a_z1;          // Q2.41 (was Q2.62)
	logic signed [43:0] t2b_x_r, t2b_y_r, t2b_z_r; // Q2.41 + 1 guard bit (subtraction can't wrap)
	logic signed [31:0] t2b_x, t2b_y, t2b_z;
	logic [95:0] Vh_50, Vh_5b, Vh_51;
	// STAGE 5D (issue #17): the saturate, split off the rounding add above.
	logic s5d_valid;
	logic use_inv_sqrt_5c;
	logic signed [33:0] t2b_x_s, t2b_y_s, t2b_z_s;
	logic [95:0] Vh_52;
	logic [95:0] T1_out_final2;
	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			s5a_valid <= 1'b0;
			s5b_valid <= 1'b0;
			s5c_valid <= 1'b0;
			use_inv_sqrt_50 <= 1'b0;
			use_inv_sqrt_5b <= 1'b0;
			T1_out0 <= '0; T1_out_5b <= '0; T1_out_final <= '0;
			t2a_x <= '0; t2a_y <= '0;
			t2a_z0 <= '0; t2a_z1 <= '0;
			t2b_x_r <= '0; t2b_y_r <= '0; t2b_z_r <= '0;
			t2b_x <= '0; t2b_y <= '0; t2b_z <= '0;
			Vh_50 <= '0; Vh_5b <= '0; Vh_51 <= '0;
			s5d_valid <= 1'b0; use_inv_sqrt_5c <= 1'b0;
			t2b_x_s <= '0; t2b_y_s <= '0; t2b_z_s <= '0;
			Vh_52 <= '0; T1_out_final2 <= '0;
		end else if (pipe_en) begin
			// Stage 5a: DSP multiplies
			s5a_valid <= s4e_valid;
			if (s4e_valid) begin
				Vh_50 <= Vh_4e;
				use_inv_sqrt_50 <= use_inv_sqrt_4e;
				if (use_inv_sqrt_4e) begin
					// Every operand here is a fanout-1 4E register, so each pair is
					// absorbable as its DSP's AREG/BREG.
					t2a_x  <= mul_pre_q131_q131_to_q241(t2a_x_a18,  t2a_x_b25);
					t2a_y  <= mul_pre_q131_q131_to_q241(t2a_y_a18,  t2a_y_b25);
					t2a_z0 <= mul_pre_q131_q131_to_q241(t2a_z0_a18, t2a_z0_b25);
					t2a_z1 <= mul_pre_q131_q131_to_q241(t2a_z1_a18, t2a_z1_b25);
					T1_out0 <= {32'b0, t1c_y_e, t1c_x_e};
				end else begin
					T1_out0 <= {32'b0, 32'b0, ONE_Q1};
				end
			end

			// Stage 5b: register negation/subtraction (breaks CARRY4 chain from DSP PREG)
			s5b_valid <= s5a_valid;
			if (s5a_valid) begin
				Vh_5b <= Vh_50;
				T1_out_5b <= T1_out0;
				use_inv_sqrt_5b <= use_inv_sqrt_50;
				if (use_inv_sqrt_50) begin
					// Sign-extend the Q2.41 products to 44 bits before negate/subtract so
					// the results cannot overflow (t2a_z0 - t2a_z1 can reach the Q2.41 edge).
					t2b_x_r <= -$signed({t2a_x[42], t2a_x});
					t2b_y_r <=  $signed({t2a_y[42], t2a_y});
					t2b_z_r <=  $signed({t2a_z0[42], t2a_z0}) - $signed({t2a_z1[42], t2a_z1});
				end
			end

			// Stage 5c: the 34-bit rounding add only.
			s5c_valid <= s5b_valid;
			if (s5b_valid) begin
				Vh_51 <= Vh_5b;
				T1_out_final <= T1_out_5b;
				use_inv_sqrt_5c <= use_inv_sqrt_5b;
				t2b_x_s <= rnd_shift31_q241(t2b_x_r);
				t2b_y_s <= rnd_shift31_q241(t2b_y_r);
				t2b_z_s <= rnd_shift31_q241(t2b_z_r);
			end

			// Stage 5d: the saturating compares, off the adder's carry chain.
			s5d_valid <= s5c_valid;
			if (s5c_valid) begin
				Vh_52 <= Vh_51;
				T1_out_final2 <= T1_out_final;
				if (use_inv_sqrt_5c) begin
					t2b_x <= sat34_to_q131(t2b_x_s);
					t2b_y <= sat34_to_q131(t2b_y_s);
					t2b_z <= sat34_to_q131(t2b_z_s);
				end else begin
					t2b_x <= '0;
					t2b_y <= ONE_Q1;
					t2b_z <= '0;
				end
			end
		end
	end

	assign m00_axis_tvalid = s5d_valid;
	assign m00_axis_tdata  = Vh_52;
	assign T1							 = T1_out_final2;
	assign T2							 = {t2b_z, t2b_y, t2b_x};
	assign m00_axis_tstrb  = '1;
	assign m00_axis_tlast  = 1'b0;


endmodule

`default_nettype wire
