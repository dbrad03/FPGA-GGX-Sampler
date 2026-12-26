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
// No DSP: a Command has 31 cycles, so each product is 16 shift-adds, two alpha bits
// a clock, LSB first, after one clock that prepares 3w. The bits shifted out are
// final, so the result is the exact product rounded down to Q1.31. One Command every
// 19 clocks.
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
  localparam int STEPS = 16;

  logic signed [31:0] w   [0:WORDS-1];
  logic signed [33:0] w3  [0:WORDS-1];   // 3w
  logic signed [31:0] acc [0:WORDS-1];
  logic [31:0] vh_z, t1_z, t2_z;
  logic [31:0] alpha_sr;
  logic [$clog2(STEPS)-1:0] step;
  logic busy, ready3;                    // ready3: w3 is there, steps may run

  assign s_axis_tready = !busy && !m_axis_tvalid;

  always_ff @(posedge clk) begin
    if (!resetn) begin
      busy          <= 1'b0;
      m_axis_tvalid <= 1'b0;
      step          <= '0;
      ready3        <= 1'b0;
    end else begin
      ready3 <= busy;
      if (s_axis_tvalid && s_axis_tready) begin
        busy <= 1'b1;
        step <= '0;
      end else if (busy && ready3) begin
        step <= step + 1'b1;
        if (step == STEPS-1) begin
          busy          <= 1'b0;
          ready3        <= 1'b0;
          m_axis_tvalid <= 1'b1;
        end
      end else if (m_axis_tvalid && m_axis_tready) begin
        m_axis_tvalid <= 1'b0;
      end
    end
  end

  // 34 bits: |acc| <= |w| and the multiple is at most 3w, so the sum stays within 4w,
  // and dropping two bits brings it back to 32. One LUT a bit, plus the carry.
  logic signed [33:0] sum [0:WORDS-1];
  always_comb begin
    for (int i = 0; i < WORDS; i++)
      case (alpha_sr[1:0])
        2'd0:    sum[i] = 34'(acc[i]);
        2'd1:    sum[i] = 34'(acc[i]) + 34'(w[i]);
        2'd2:    sum[i] = 34'(acc[i]) + $signed({w[i][31], w[i], 1'b0});
        default: sum[i] = 34'(acc[i]) + w3[i];
      endcase
  end

  always_ff @(posedge clk) begin
    if (s_axis_tready) begin
      w[0] <= s_t1[31:0];   w[1] <= s_t1[63:32];
      w[2] <= s_t2[31:0];   w[3] <= s_t2[63:32];
      w[4] <= s_vh[31:0];   w[5] <= s_vh[63:32];
      t1_z <= s_t1[95:64];  t2_z <= s_t2[95:64];  vh_z <= s_vh[95:64];
      alpha_sr <= s_alpha;
      for (int i = 0; i < WORDS; i++) acc[i] <= '0;
    end else if (busy && ready3) begin
      alpha_sr <= alpha_sr >> 2;
      for (int i = 0; i < WORDS; i++) acc[i] <= sum[i][33:2];
    end
    for (int i = 0; i < WORDS; i++) w3[i] <= $signed({w[i][31], w[i], 1'b0}) + 34'(w[i]);
  end

  assign m_t1 = {t1_z, acc[1], acc[0]};
  assign m_t2 = {t2_z, acc[3], acc[2]};
  assign m_vh = {vh_z, acc[5], acc[4]};

endmodule
`default_nettype wire
