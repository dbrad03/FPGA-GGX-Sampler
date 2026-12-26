`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// axis_bvh_tri -- ray-triangle test, one a clock, up to but not including the
// divide. Moller-Trumbore in the scene's own grid:
//
//   s = o - v0     p = d x e2     q = s x e1        24 multiplies, 24 DSP48E1
//   det = e1.p     u = s.p        v = d.q     tn = e2.q
//
// A test that passes comes out with det, tn, u and v made positive;
// axis_bvh_tri_div turns those into a distance and barycentrics. About one test in
// eighteen passes on the robot, so that divider can be small and serial.
//
// The model is pt/tri.hpp (tri_edges), its Python twin sim/tri_model.py, and
// sim/test_bvh_tri.py holds this block to the twin bit for bit. The widths, and the
// limit on edge length that makes them sufficient, are explained in tri.hpp.
//
// NOTHING IN THE PIPELINE STALLS. Results land in a queue, and an input is accepted
// only when a place is reserved for its result, so the handshake is flops on both
// sides and no enable reaches the DSPs.
// ============================================================================
module axis_bvh_tri #
  (
    parameter integer TAG_W = 16,       // carried through untouched

    // Fixed by the DSP48E1's 25 x 18 ports and by tri.hpp; not choosable.
    localparam int X_W   = 18,          // coordinates and directions, 17 fractional
    localparam int PQ_W  = 25,          // p and q, 25 fractional
    localparam int ACC_W = 43,          // the four sums, 42 fractional, signed
    localparam int MAG_W = ACC_W - 1,
    localparam int S_W   = ((TAG_W + 15*X_W + 7) / 8) * 8,
    localparam int M_W   = ((TAG_W + 1 + 4*MAG_W + 7) / 8) * 8
  )
  (
    input  wire             aclk, aresetn,
    // {tag, e2 zyx, e1 zyx, v0 zyx, d zyx, o zyx}
    input  wire             s_axis_tvalid,
    input  wire [S_W-1:0]   s_axis_tdata,
    output logic            s_axis_tready,
    // {tag, hit, v, u, tn, det}; without hit the four numbers mean nothing
    output logic            m_axis_tvalid,
    output logic [M_W-1:0]  m_axis_tdata,
    input  wire             m_axis_tready
  );

  // Accept to result queue. Only this file depends on it.
  localparam int LATENCY = 15;
  localparam int DEPTH   = 32;
  localparam int AW      = $clog2(DEPTH);
  localparam int R_W     = TAG_W + 1 + 4*MAG_W;

  wire take = s_axis_tvalid && s_axis_tready;
  logic pop;

  // --------------------------------------------------------------------------
  // Clock 1: capture. Clock 2: s.
  // --------------------------------------------------------------------------
  logic signed [X_W-1:0] o1 [0:2], d1 [0:2], v01 [0:2], e11 [0:2], e21 [0:2];
  logic signed [X_W-1:0] s2 [0:2], d2 [0:2], e12 [0:2], e22 [0:2];
  integer i;
  always_ff @(posedge aclk) begin
    for (i = 0; i < 3; i = i + 1) begin
      o1[i]  <= s_axis_tdata[(i     )*X_W +: X_W];
      d1[i]  <= s_axis_tdata[(i +  3)*X_W +: X_W];
      v01[i] <= s_axis_tdata[(i +  6)*X_W +: X_W];
      e11[i] <= s_axis_tdata[(i +  9)*X_W +: X_W];
      e21[i] <= s_axis_tdata[(i + 12)*X_W +: X_W];
      s2[i]  <= o1[i] - v01[i];
      d2[i]  <= d1[i]; e12[i] <= e11[i]; e22[i] <= e21[i];
    end
  end

  // --------------------------------------------------------------------------
  // Clocks 3-6: p and q. Clocks 7-11: the four dot products.
  // --------------------------------------------------------------------------
  wire signed [PQ_W-1:0] p6 [0:2], q6 [0:2];
  wire signed [X_W-1:0]  s6 [0:2], d6 [0:2], e16 [0:2], e26 [0:2];
  wire signed [ACC_W-1:0] det11, u11, v11, tn11;
  genvar g;
  generate
    for (g = 0; g < 3; g = g + 1) begin : g_axis
      bvh_tri_cross u_p (.clk(aclk), .a(d2[(g+1)%3]), .b(e22[(g+2)%3]),
                         .c(d2[(g+2)%3]), .d(e22[(g+1)%3]), .y(p6[g]));
      bvh_tri_cross u_q (.clk(aclk), .a(s2[(g+1)%3]), .b(e12[(g+2)%3]),
                         .c(s2[(g+2)%3]), .d(e12[(g+1)%3]), .y(q6[g]));
      delay_line #(.W(4*X_W), .N(4)) u_wait (.clk(aclk),
        .d({s2[g], d2[g], e12[g], e22[g]}), .q({s6[g], d6[g], e16[g], e26[g]}));
    end
  endgenerate
  bvh_tri_dot u_det (.clk(aclk), .a0(p6[0]), .a1(p6[1]), .a2(p6[2]), .b0(e16[0]), .b1(e16[1]), .b2(e16[2]), .y(det11));
  bvh_tri_dot u_u   (.clk(aclk), .a0(p6[0]), .a1(p6[1]), .a2(p6[2]), .b0(s6[0]),  .b1(s6[1]),  .b2(s6[2]),  .y(u11));
  bvh_tri_dot u_v   (.clk(aclk), .a0(q6[0]), .a1(q6[1]), .a2(q6[2]), .b0(d6[0]),  .b1(d6[1]),  .b2(d6[2]),  .y(v11));
  bvh_tri_dot u_tn  (.clk(aclk), .a0(q6[0]), .a1(q6[1]), .a2(q6[2]), .b0(e26[0]), .b1(e26[1]), .b2(e26[2]), .y(tn11));

  // --------------------------------------------------------------------------
  // The edge tolerance: half an ULP of p or q per unit of the other factor, the
  // most that rounding them can have moved u or v.
  // --------------------------------------------------------------------------
  function automatic [X_W-1:0] mag(input signed [X_W-1:0] x);
    mag = x[X_W-1] ? -x : x;
  endfunction
  logic [X_W-1:0] as3 [0:2], ad3 [0:2];
  logic [X_W+1:0] ts4, td4;
  logic [X_W:0]   eu5, ev5;
  logic [X_W+1:0] eb6;
  always_ff @(posedge aclk) begin
    for (i = 0; i < 3; i = i + 1) begin as3[i] <= mag(s2[i]); ad3[i] <= mag(d2[i]); end
    ts4 <= (X_W+2)'(as3[0]) + (X_W+2)'(as3[1]) + (X_W+2)'(as3[2]);
    td4 <= (X_W+2)'(ad3[0]) + (X_W+2)'(ad3[1]) + (X_W+2)'(ad3[2]);
    eu5 <= ts4[X_W+1:1];
    ev5 <= td4[X_W+1:1];
    eb6 <= (X_W+2)'(eu5) + (X_W+2)'(ev5);
  end
  wire [X_W:0]   eu12, ev12;
  wire [X_W+1:0] eb12;
  delay_line #(.W(2*(X_W+1)), .N(7)) u_tol  (.clk(aclk), .d({eu5, ev5}), .q({eu12, ev12}));
  delay_line #(.W(X_W+2),     .N(6)) u_tolb (.clk(aclk), .d(eb6), .q(eb12));

  // --------------------------------------------------------------------------
  // Clock 12: make det positive. 13: the sums. 14: the comparisons. 15: hit.
  // --------------------------------------------------------------------------
  function automatic signed [ACC_W-1:0] flip(input signed [ACC_W-1:0] x, input n);
    flip = (x ^ {ACC_W{n}}) + ACC_W'(n);
  endfunction
  logic signed [ACC_W-1:0] det12, u12, v12, tn12, det13, u13, v13, tn13, ue13, ve13, sum13, lim13;
  logic [MAG_W-1:0] det14, u14, v14, tn14, det15, u15, v15, tn15;
  logic in_u14, in_v14, in_w14, ahead14, flat14, hit15;
  always_ff @(posedge aclk) begin
    det12 <= flip(det11, det11[ACC_W-1]);
    u12   <= flip(u11,   det11[ACC_W-1]);
    v12   <= flip(v11,   det11[ACC_W-1]);
    tn12  <= flip(tn11,  det11[ACC_W-1]);

    ue13  <= u12 + $signed({1'b0, eu12});
    ve13  <= v12 + $signed({1'b0, ev12});
    sum13 <= u12 + v12;
    lim13 <= det12 + $signed({1'b0, eb12});
    det13 <= det12; u13 <= u12; v13 <= v12; tn13 <= tn12;

    in_u14  <= !ue13[ACC_W-1];
    in_v14  <= !ve13[ACC_W-1];
    in_w14  <= sum13 <= lim13;
    ahead14 <= tn13 > 0;
    flat14  <= det13 == 0;
    det14 <= det13[MAG_W-1:0];
    tn14  <= tn13[MAG_W-1:0];
    u14   <= u13[ACC_W-1] ? '0 : u13[MAG_W-1:0];
    v14   <= v13[ACC_W-1] ? '0 : v13[MAG_W-1:0];

    hit15 <= in_u14 && in_v14 && in_w14 && ahead14 && !flat14;
    det15 <= det14; tn15 <= tn14; u15 <= u14; v15 <= v14;
  end

  wire [TAG_W-1:0] tag15;
  delay_line #(.W(TAG_W), .N(LATENCY)) u_tag (.clk(aclk), .d(s_axis_tdata[15*X_W +: TAG_W]), .q(tag15));
  logic [LATENCY-1:0] busy;
  always_ff @(posedge aclk) busy <= !aresetn ? '0 : {busy[LATENCY-2:0], take};
  wire push = busy[LATENCY-1];

  // --------------------------------------------------------------------------
  // Result queue. `held` counts a result from the clock its input is accepted.
  // tready is a flop, so it stops one short of full.
  // --------------------------------------------------------------------------
  (* ram_style = "distributed" *) logic [R_W-1:0] q [0:DEPTH-1];
  logic [AW-1:0] wr, rd;
  logic [AW:0]   held, here;
  assign pop = here != 0 && (!m_axis_tvalid || m_axis_tready);
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      wr <= '0; rd <= '0; held <= '0; here <= '0;
      s_axis_tready <= 1'b0; m_axis_tvalid <= 1'b0;
    end else begin
      wr   <= wr + AW'(push);
      rd   <= rd + AW'(pop);
      held <= held + (AW+1)'(take) - (AW+1)'(pop);
      here <= here + (AW+1)'(push) - (AW+1)'(pop);
      s_axis_tready <= held + (AW+1)'(take) < (AW+1)'(DEPTH);
      if (pop) m_axis_tvalid <= 1'b1;
      else if (m_axis_tready) m_axis_tvalid <= 1'b0;
    end
    if (push) q[wr] <= {tag15, hit15, v15, u15, tn15, det15};
    if (pop)  m_axis_tdata <= M_W'(q[rd]);
  end

endmodule

// ----------------------------------------------------------------------------
// round((a*b - c*d) / 2^9), 4 clocks, two DSPs joined by the cascade. The rounding
// constant goes in the first one's C port.
// ----------------------------------------------------------------------------
module bvh_tri_cross
  (
    input  wire                clk,
    input  wire signed [17:0]  a, b, c, d,
    output wire signed [24:0]  y
  );

  localparam int SHIFT = 9;     // 34 fractional bits down to 25
  (* use_dsp = "yes" *) logic signed [47:0] p1, p2;
  logic signed [17:0] a1, a2, b1, b2, c1, d1;
  logic signed [35:0] m1, m2;
  always_ff @(posedge clk) begin
    c1 <= c; d1 <= d; a1 <= a; b1 <= b;
    m1 <= c1 * d1; a2 <= a1; b2 <= b1;
    p1 <= 48'sd256 - m1; m2 <= a2 * b2;
    p2 <= p1 + m2;
  end
  assign y = p2[SHIFT +: 25];

endmodule

// ----------------------------------------------------------------------------
// a0*b0 + a1*b1 + a2*b2, 5 clocks, three DSPs in a cascade.
// ----------------------------------------------------------------------------
module bvh_tri_dot
  (
    input  wire                clk,
    input  wire signed [24:0]  a0, a1, a2,
    input  wire signed [17:0]  b0, b1, b2,
    output wire signed [42:0]  y
  );

  (* use_dsp = "yes" *) logic signed [47:0] p0, p1, p2;
  logic signed [24:0] a0r, a1r, a1s, a2r, a2s, a2t;
  logic signed [17:0] b0r, b1r, b1s, b2r, b2s, b2t;
  logic signed [42:0] m0, m1, m2;
  always_ff @(posedge clk) begin
    a0r <= a0; a1r <= a1; a1s <= a1r; a2r <= a2; a2s <= a2r; a2t <= a2s;
    b0r <= b0; b1r <= b1; b1s <= b1r; b2r <= b2; b2s <= b2r; b2t <= b2s;
    m0 <= a0r * b0r;
    p0 <= m0;      m1 <= a1s * b1s;
    p1 <= p0 + m1; m2 <= a2t * b2t;
    p2 <= p1 + m2;
  end
  assign y = p2[42:0];

endmodule
`default_nettype wire
