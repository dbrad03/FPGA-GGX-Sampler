`timescale 1ns / 1ps
`default_nettype none

module axis_hash_combine_2d #
  (
		parameter integer C_S00_AXIS_TDATA_WIDTH	= 64,
		parameter integer C_M00_AXIS_TDATA_WIDTH	= 64,
		parameter integer DIMENSION								= 0
	)
	(
		// Ports of Axi Slave Bus Interface S00_AXIS
		input wire  s00_axis_aclk, s00_axis_aresetn,
		input wire  s00_axis_tlast, s00_axis_tvalid,
		input wire [C_S00_AXIS_TDATA_WIDTH-1 : 0] s00_axis_tdata, // {pass, seed_base}
		input wire [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] s00_axis_tstrb,
		output logic  s00_axis_tready,

		// Ports of Axi Master Bus Interface M00_AXIS
		input wire  m00_axis_aclk, m00_axis_aresetn,
		input wire  m00_axis_tready,
		output logic  m00_axis_tvalid, m00_axis_tlast,
		output logic [C_M00_AXIS_TDATA_WIDTH-1 : 0] m00_axis_tdata, // {pass, seed}
		output logic [(C_M00_AXIS_TDATA_WIDTH/8)-1: 0] m00_axis_tstrb
	);

	localparam H0 	= 32'h9747b28c;
	localparam MIX0 = 32'hcc9e2d51;
	localparam MIX1 = 32'h1b873593;
	localparam MIX2 = 32'he6546b64;
	localparam F0		= 32'h85ebca6b;
	localparam F1		= 32'hc2b2ae35;
	localparam [31:0] SECOND_MIX0 = DIMENSION * MIX0;
	localparam [31:0] SECOND_MIX1 = rotl32(SECOND_MIX0, 32'd15);
	localparam [31:0] SECOND_MIX2 = SECOND_MIX1 * MIX1;

	function automatic [31:0] rotl32(
		input [31:0] x,
		input [31:0] r
	);
		begin
			rotl32 = (x<<r) | (x>>(32'd32 - r));
		end
	endfunction

	// Bit-exact 32x32 constant multiply, split into 16-bit halves so that every
	// partial product is a single 16x16 DSP with no cascade. A full 32x32 needs a
	// 4-DSP cascade whose A->PCOUT delay is 4.21 ns at zero logic levels, which no
	// amount of pipelining can shorten. Truncating operands is NOT an option here:
	// a hash depends on every input bit reaching every output bit.
	//
	//   x*C = x_lo*C_lo + ((x_lo*C_hi + x_hi*C_lo) << 16)   (mod 2^32)
	//
	// MurmurHash is mod 2^32, so the x_hi*C_hi term is dropped -- it only affects
	// bits >= 32 -- and the middle terms need just their low 16 bits.
	// cmul_pp feeds an existing multiplier register slot and cmul_sum the stage
	// after it, so the 2-cycle multiply latency is unchanged.
	function automatic [63:0] cmul_pp(input [31:0] x, input [31:0] c);
		logic [31:0] p_ll, p_lh, p_hl;
		begin
			p_ll = x[15:0]  * c[15:0];   // full 32 bits used
			p_lh = x[15:0]  * c[31:16];  // low 16 bits used
			p_hl = x[31:16] * c[15:0];   // low 16 bits used
			cmul_pp = {p_hl[15:0], p_lh[15:0], p_ll};
		end
	endfunction

	// The two middle partial products only ever affect bits [31:16], so this is a
	// single ternary 16-bit add (one carry chain), not a 16-bit add feeding a
	// 32-bit add. Bits [15:0] pass straight through from p_ll.
	function automatic [31:0] cmul_sum(input [63:0] pp);
		begin
			cmul_sum = {pp[31:16] + pp[47:32] + pp[63:48], pp[15:0]};
		end
	endfunction

	logic stall, advance;
  always_comb begin
    stall  = m00_axis_tvalid && !m00_axis_tready;
    advance    = !stall;
    s00_axis_tready = !stall;
  end

	// Sideband depth from the package, so this block's latency and every
	// consumer's view of it are one number. The data path was once one register
	// shorter than this pipeline, which leaked the next Burst's seed on each
	// Burst's last beat. See docs/adr/0002-latency-package-is-law.md.
	localparam int SIDEBAND_DEPTH = ggx_latency_pkg::HASH_LATENCY;
	logic [SIDEBAND_DEPTH-1:0] valid_pipeline;
	logic [SIDEBAND_DEPTH-1:0] last_pipeline;

	// Registers the TDATA path actually passes through, by segment:
	localparam int DATA_PATH_DEPTH =
	      1   // tdata_reg
	    + 7   // block mix:  m0, [0], [1], m2, [2], [3], [4]
	    + 2   // final mix:  [0], [1]
	    + 7   // fmix32:     xor2, m2, [2], xor3, m3, [3], [4]
	    + 1;  // alignment reg [5]

	// Skew guard. TDATA once ran one register SHORT of TVALID here, which leaked
	// the next Burst's seed on each Burst's last beat and was invisible to
	// test_ggx_control. Turning that into a build failure is the whole point of
	// the package. See docs/adr/0002-latency-package-is-law.md.
	initial begin
		if (DATA_PATH_DEPTH != SIDEBAND_DEPTH)
			$fatal(1, "axis_hash_combine_2d: SKEW -- data path is %0d registers deep but the valid/last sideband is %0d. TDATA and TVALID must be aligned.",
			       DATA_PATH_DEPTH, SIDEBAND_DEPTH);
	end

	// Deliberately bare. Do NOT add `keep` or `dont_touch` here expecting #24's
	// result: both were measured in-context and BOTH ARE IGNORED on an unpacked
	// array. first_mix_pipe[0]/[1] stay absorbed in cmul_pp8's AREG=2 (192 of
	// 320 flops in fabric) and ggx_0 held at -0.478 with the path byte-identical
	// to no attribute at all. #24's `keep` worked because those were scalars.
	// Splitting [0]/[1] into scalar signals is the untried option. See handoff.
	logic [31:0] first_mix_pipe  [0:4];
	logic [31:0] second_mix_pipe [0:4];
	(* keep = "true" *) logic [31:0] final_mix_pipe  [0:5];
	logic [31:0] final_mix_pipe_xor2;
	logic [31:0] final_mix_pipe_xor3;

	// Intermediate multiplier registers for 2-cycle pipelined multipliers
	logic [31:0] tdata_reg;
	logic [63:0] first_mix_pipe_m0;  // packed partial products {p_hl[15:0], p_lh[15:0], p_ll[31:0]}
	logic [63:0] first_mix_pipe_m2;
	logic [63:0] final_mix_pipe_m2;
	logic [63:0] final_mix_pipe_m3;

	always_ff @(posedge s00_axis_aclk) begin
		if (s00_axis_aresetn==0) begin
			tdata_reg <= '0;
			for (integer i = 0; i < 5; i = i + 1) begin
				first_mix_pipe[i]  <= '0;
				second_mix_pipe[i] <= '0;
			end
			for (integer i = 0; i < 6; i = i + 1) final_mix_pipe[i] <= '0;
			final_mix_pipe_xor2 <= '0;
			final_mix_pipe_xor3 <= '0;
			first_mix_pipe_m0   <= '0;
			first_mix_pipe_m2   <= '0;
			final_mix_pipe_m2   <= '0;
			final_mix_pipe_m3   <= '0;
			for (integer i = 0; i <= 17; i = i + 1) begin
				valid_pipeline[i] <= 1'b0;
				last_pipeline[i]  <= 1'b0;
			end
		end else begin
			if (advance) begin
				valid_pipeline[0] <= s00_axis_tvalid;
				last_pipeline[0]  <= s00_axis_tlast;

				for (integer i = 0; i < 17; i = i + 1) begin
					valid_pipeline[i+1] <= valid_pipeline[i];
					last_pipeline[i+1]  <= last_pipeline[i];
				end

				// MurmurHash3 32-bit block mix
				tdata_reg          <= s00_axis_tdata[31:0];
				first_mix_pipe_m0  <= cmul_pp(tdata_reg, MIX0);
				first_mix_pipe[0]  <= cmul_sum(first_mix_pipe_m0);
				second_mix_pipe[0] <= SECOND_MIX0;

				first_mix_pipe[1]  <= rotl32(first_mix_pipe[0], 32'd15);
				second_mix_pipe[1] <= SECOND_MIX1;

				first_mix_pipe_m2  <= cmul_pp(first_mix_pipe[1], MIX1);
				first_mix_pipe[2]  <= cmul_sum(first_mix_pipe_m2);
				second_mix_pipe[2] <= SECOND_MIX2;

				first_mix_pipe[3]  <= rotl32(first_mix_pipe[2] ^ H0, 32'd13);
				second_mix_pipe[3] <= second_mix_pipe[2];

				first_mix_pipe[4]  <= (first_mix_pipe[3] + (first_mix_pipe[3] << 2)) + MIX2; // x*5 = x + x<<2
				second_mix_pipe[4] <= second_mix_pipe[3];

				final_mix_pipe[0] <= rotl32(second_mix_pipe[4] ^ first_mix_pipe[4], 32'd13);
				final_mix_pipe[1] <= (final_mix_pipe[0] + (final_mix_pipe[0] << 2)) + MIX2; // x*5 = x + x<<2

				// FMIX32 Pipelined
				final_mix_pipe_xor2 <= final_mix_pipe[1] ^ (final_mix_pipe[1] >> 16);
				final_mix_pipe_m2   <= cmul_pp(final_mix_pipe_xor2, F0);
				final_mix_pipe[2]   <= cmul_sum(final_mix_pipe_m2);
				
				final_mix_pipe_xor3 <= final_mix_pipe[2] ^ (final_mix_pipe[2] >> 13);
				final_mix_pipe_m3   <= cmul_pp(final_mix_pipe_xor3, F1);
				final_mix_pipe[3]   <= cmul_sum(final_mix_pipe_m3);
				
				final_mix_pipe[4]   <= final_mix_pipe[3] ^ (final_mix_pipe[3] >> 16);
				// Alignment reg: brings the data path to 18 regs, matching the
				// 18-deep valid/last pipeline (TDATA and TVALID aligned, as on main).
				final_mix_pipe[5]   <= final_mix_pipe[4];
			end
		end
	end

	always_comb begin
		m00_axis_tdata 	= {32'b0, final_mix_pipe[5]};
		m00_axis_tvalid = valid_pipeline[17];
		m00_axis_tlast 	= last_pipeline[17];
		m00_axis_tstrb 	= '1;
	end

endmodule

`default_nettype wire
