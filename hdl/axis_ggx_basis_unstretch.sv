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
// multiplies per Sample. Nothing on the per-sample path changes. One DSP, Folded.
//
// z needs no max(0, .): Nh.z is non-negative by construction and rounding was
// measured to reach -3e-7 at worst, below one Oct32 step.
//
// projected_area's Vh.z must be the UNSCALED one. It is: z is what D leaves alone.
// -----------------------------------------------------------------------------
module axis_ggx_basis_unstretch
  (
    input  wire         clk,
    input  wire         resetn,

    input  wire         s_axis_tvalid,
    output logic        s_axis_tready,
    input  wire [95:0]  s_vh, s_t1, s_t2,   // {z, y, x} Q1.31
    input  wire [31:0]  s_alpha,            // UQ0.32

    output logic        m_axis_tvalid,
    input  wire         m_axis_tready,
    output wire [95:0]  m_vh, m_t1, m_t2    // stable while m_axis_tvalid
  );

  // The six x/y components sit in a ring that turns once per clock. A word leaves
  // from w[0], spends OP_STAGES in the multiplier and re-enters at w[5], so after
  // 6 + OP_STAGES - 1 turns the ring holds the products in the original order.
  localparam int WORDS     = 6;
  localparam int OP_STAGES = 5;   // rounded operand, AREG, MREG, PREG, back into w[5]
  localparam int TURNS     = WORDS + OP_STAGES - 1;

  logic signed [31:0] w [0:WORDS-1];
  logic [31:0] vh_z, t1_z, t2_z;
  logic [31:0] alpha_r;
  logic [$clog2(TURNS+1)-1:0] turn;
  logic busy;

  // Same round-half-up narrowing as every other multiply here; see event_basis.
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

  // Held in fabric so the rounding carry stays off the DSP's operand port.
  (* keep = "true" *) logic signed [17:0] op_a;
  (* keep = "true" *) logic signed [24:0] op_b;
  logic signed [17:0] dsp_a;
  logic signed [24:0] dsp_b;
  logic signed [42:0] dsp_m, dsp_p;   // Q1.17 x UQ0.24 = Q1.41

  always_ff @(posedge clk) begin
    op_a  <= rnd_s18(w[0]);
    op_b  <= rnd_u25(alpha_r);
    dsp_a <= op_a;
    dsp_b <= op_b;
    dsp_m <= dsp_a * dsp_b;
    dsp_p <= dsp_m + 43'sh200;        // round-half-up, on the DSP's post-adder
  end

  wire signed [31:0] product = dsp_p[41:10];   // Q1.41 -> Q1.31

  assign s_axis_tready = !busy && !m_axis_tvalid;

  always_ff @(posedge clk) begin
    if (!resetn) begin
      busy          <= 1'b0;
      m_axis_tvalid <= 1'b0;
      turn          <= '0;
    end else begin
      if (s_axis_tvalid && s_axis_tready) begin
        busy <= 1'b1;
        turn <= '0;
      end else if (busy) begin
        turn <= turn + 1'b1;
        if (turn == TURNS-1) begin
          busy          <= 1'b0;
          m_axis_tvalid <= 1'b1;
        end
      end else if (m_axis_tvalid && m_axis_tready) begin
        m_axis_tvalid <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (s_axis_tready) begin
      w[0] <= s_t1[31:0];   w[1] <= s_t1[63:32];
      w[2] <= s_t2[31:0];   w[3] <= s_t2[63:32];
      w[4] <= s_vh[31:0];   w[5] <= s_vh[63:32];
      t1_z <= s_t1[95:64];  t2_z <= s_t2[95:64];  vh_z <= s_vh[95:64];
      alpha_r <= s_alpha;
    end else if (busy) begin
      for (int i = 0; i < WORDS-1; i++) w[i] <= w[i+1];
      w[WORDS-1] <= product;
    end
  end

  assign m_t1 = {t1_z, w[1], w[0]};
  assign m_t2 = {t2_z, w[3], w[2]};
  assign m_vh = {vh_z, w[5], w[4]};

endmodule
`default_nettype wire
