`timescale 1ns / 1ps
`default_nettype none

// -----------------------------------------------------------------------------
// The GGX unstretch, applied to the basis instead of to every Sample.
//
// Heitz's sampler draws a normal Nh in the space where the view was stretched by
// alpha, and ends by mapping it back: h = normalize(alpha*Nh.x, alpha*Nh.y, Nh.z).
// The normalize is already gone (Oct32 ignores length, ADR-0001). The scale is
// not optional: without it the Lane emits Nh, whose spread hardly depends on
// alpha, and polished metal renders like chalk. It was dropped in cca519d.
//
// The scale is linear and Nh is a sum over the basis, so with D = diag(a, a, 1)
//
//     D (t1 T1 + t2 T2 + t3 Vh)  =  t1 (D T1) + t2 (D T2) + t3 (D Vh)
//
// and scaling six basis components once per Command does the work of two
// multiplies per Sample. Nothing on the per-sample path changes.
//
// No DSP: a Command has 84 cycles to spare, so each product is 32 shift-adds, one
// alpha bit per clock, LSB first. The bits shifted out are final, so the result
// is the exact product rounded down to Q1.31.
//
// z needs no max(0, .): Nh.z is non-negative by construction and rounding was
// measured to reach -3e-7 at worst, below one Oct32 step.
// -----------------------------------------------------------------------------
module axis_ggx_basis_unstretch
  (
    input  wire         clk,
    input  wire         resetn,

    input  wire         s_axis_tvalid,
    output wire         s_axis_tready,      // flops only
    input  wire [95:0]  s_vh, s_t1, s_t2,   // {z, y, x} Q1.31
    input  wire [31:0]  s_alpha,            // UQ0.32

    output logic        m_axis_tvalid,
    input  wire         m_axis_tready,
    output wire [95:0]  m_vh, m_t1, m_t2    // stable while m_axis_tvalid
  );

  localparam int WORDS = 6;   // t1.x t1.y t2.x t2.y vh.x vh.y
  localparam int BITS  = 32;

  logic signed [31:0] w   [0:WORDS-1];
  logic signed [31:0] acc [0:WORDS-1];
  logic [31:0] vh_z, t1_z, t2_z;
  logic [31:0] alpha_sr;
  logic [$clog2(BITS)-1:0] step;
  logic busy;

  assign s_axis_tready = !busy && !m_axis_tvalid;

  always_ff @(posedge clk) begin
    if (!resetn) begin
      busy          <= 1'b0;
      m_axis_tvalid <= 1'b0;
      step          <= '0;
    end else begin
      if (s_axis_tvalid && s_axis_tready) begin
        busy <= 1'b1;
        step <= '0;
      end else if (busy) begin
        step <= step + 1'b1;
        if (step == BITS-1) begin
          busy          <= 1'b0;
          m_axis_tvalid <= 1'b1;
        end
      end else if (m_axis_tvalid && m_axis_tready) begin
        m_axis_tvalid <= 1'b0;
      end
    end
  end

  // 33 bits: neither addend exceeds 32, so the sum cannot wrap, and halving it
  // brings it back to 32.
  logic signed [32:0] sum [0:WORDS-1];
  always_comb begin
    for (int i = 0; i < WORDS; i++)
      sum[i] = {acc[i][31], acc[i]} + (alpha_sr[0] ? {w[i][31], w[i]} : 33'd0);
  end

  always_ff @(posedge clk) begin
    if (s_axis_tready) begin
      w[0] <= s_t1[31:0];   w[1] <= s_t1[63:32];
      w[2] <= s_t2[31:0];   w[3] <= s_t2[63:32];
      w[4] <= s_vh[31:0];   w[5] <= s_vh[63:32];
      t1_z <= s_t1[95:64];  t2_z <= s_t2[95:64];  vh_z <= s_vh[95:64];
      alpha_sr <= s_alpha;
      for (int i = 0; i < WORDS; i++) acc[i] <= '0;
    end else if (busy) begin
      alpha_sr <= alpha_sr >> 1;
      for (int i = 0; i < WORDS; i++) acc[i] <= sum[i][32:1];
    end
  end

  assign m_t1 = {t1_z, acc[1], acc[0]};
  assign m_t2 = {t2_z, acc[3], acc[2]};
  assign m_vh = {vh_z, acc[5], acc[4]};

endmodule
`default_nettype wire
