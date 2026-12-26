`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// axis_bvh_tri_div -- distance and barycentrics of a triangle test that passed.
//
//   t = tn / det  (22 fractional bits, below 8)    u, v = u / det, v / det  (12)
//
// Long division, one bit a clock: three remainders share det, no DSP. 27 clocks a
// hit. The model is tri_divide in pt/tri.hpp and sim/tri_model.py.
//
// The next hit may be offered while a result waits; it is taken once that leaves.
// ============================================================================
module axis_bvh_tri_div #
  (
    parameter integer TAG_W = 16,
    localparam int MAG_W  = 42,
    localparam int T_INT  = 3,
    localparam int T_W    = T_INT + 22,
    localparam int UV_W   = 12,
    localparam int S_W = ((TAG_W + 1 + 4*MAG_W + 7) / 8) * 8,        // axis_bvh_tri's output
    localparam int M_W = ((TAG_W + 1 + T_W + 2*(UV_W+1) + 7) / 8) * 8
  )
  (
    input  wire             aclk, aresetn,
    // {tag, hit, v, u, tn, det}. A beat without hit is answered without hit.
    input  wire             s_axis_tvalid,
    input  wire [S_W-1:0]   s_axis_tdata,
    output logic            s_axis_tready,
    // {tag, hit, v, u, t}; no hit if t would reach 8
    output logic            m_axis_tvalid,
    output logic [M_W-1:0]  m_axis_tdata,
    input  wire             m_axis_tready
  );

  logic [TAG_W-1:0] tag;
  logic             hit, first;
  logic [MAG_W-1:0] det, rt, ru, rv;      // a remainder is below det
  logic [T_INT-1:0] low;                  // tn's bits not yet brought down
  logic [T_W-1:0]   t;
  logic [UV_W:0]    u, v;
  logic [4:0]       left;                 // quotient bits still to come
  logic             busy;

  wire [MAG_W-1:0] in_tn = s_axis_tdata[MAG_W +: MAG_W];

  wire [MAG_W:0] nt = {rt, low[T_INT-1]}, nu = {ru, 1'b0}, nv = {rv, 1'b0};
  wire [MAG_W+1:0] dt = {1'b0, nt} - {2'b0, det};
  wire [MAG_W+1:0] du = {1'b0, nu} - {2'b0, det};
  wire [MAG_W+1:0] dv = {1'b0, nv} - {2'b0, det};

  assign s_axis_tready = !busy && !m_axis_tvalid;
  assign m_axis_tdata  = M_W'({tag, hit, v, u, t});

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      busy <= 1'b0; m_axis_tvalid <= 1'b0; first <= 1'b0; left <= '0;
    end else begin
      if (m_axis_tvalid && m_axis_tready) m_axis_tvalid <= 1'b0;
      if (s_axis_tvalid && s_axis_tready) begin
        busy <= 1'b1; first <= 1'b1; left <= 5'(T_W);
      end else if (busy) begin
        first <= 1'b0;
        left  <= left - 1'b1;
        if (left == 5'd1) begin busy <= 1'b0; m_axis_tvalid <= 1'b1; end
      end
    end

    if (s_axis_tvalid && s_axis_tready) begin
      det <= s_axis_tdata[0 +: MAG_W];
      rt  <= in_tn >> T_INT;
      low <= in_tn[T_INT-1:0];
      ru  <= s_axis_tdata[2*MAG_W +: MAG_W];
      rv  <= s_axis_tdata[3*MAG_W +: MAG_W];
      hit <= s_axis_tdata[4*MAG_W];
      tag <= s_axis_tdata[4*MAG_W + 1 +: TAG_W];
      t <= '0; u <= '0; v <= '0;
    end else if (busy) begin
      if (first && rt >= det) hit <= 1'b0;                 // 8 or more
      rt  <= dt[MAG_W+1] ? nt[MAG_W-1:0] : dt[MAG_W-1:0];
      t   <= {t[T_W-2:0], !dt[MAG_W+1]};
      low <= low << 1;
      // The edge tolerance lets u or v reach det or just past it: that is 1.0. The
      // top bit of u and v marks it and holds the rest at zero.
      if (left > 5'(T_W - UV_W)) begin
        if (u[UV_W] || (first && ru >= det)) u <= {1'b1, {UV_W{1'b0}}};
        else begin
          ru <= du[MAG_W+1] ? nu[MAG_W-1:0] : du[MAG_W-1:0];
          u  <= {1'b0, u[UV_W-2:0], !du[MAG_W+1]};
        end
        if (v[UV_W] || (first && rv >= det)) v <= {1'b1, {UV_W{1'b0}}};
        else begin
          rv <= dv[MAG_W+1] ? nv[MAG_W-1:0] : dv[MAG_W-1:0];
          v  <= {1'b0, v[UV_W-2:0], !dv[MAG_W+1]};
        end
      end
    end
  end

endmodule
`default_nettype wire
