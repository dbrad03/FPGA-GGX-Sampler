`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// pt_ray_setup -- what axis_bvh_traverse needs to know about a ray: q::setup and
// q::box_ray of pt/shade_q.hpp, bit for bit.
//
//   1/d       table, one small multiply, a shift
//   clip      a ray from outside the scene box starts where it has passed every
//             plane it was outside of; if that point is not in the box, it misses
//   eps       the box test's margin, two shifts of 1/d
//
// One lane takes the axes in turn, so a ray enters every 3 clocks and costs four
// multipliers. Nothing inside stalls: a ray is taken only when its place in the
// output queue is free. 25 clocks from in to out.
//
// The host holds box_lo and box_hi (17 fractional bits, inside [0, 1)) still.
// ============================================================================
module pt_ray_setup #
  (
    parameter integer TAG_W = 8,
    localparam int P_W    = 24,          // a position, 17 fractional bits
    localparam int X_W    = 18,          // a direction, or a position in the box
    localparam int INVD_W = 25,
    localparam int EPS_W  = 10,
    localparam int S_W    = TAG_W + 3*X_W + 3*P_W,
    localparam int M_W    = TAG_W + 1 + 3*EPS_W + 3 + 3*INVD_W + 6*X_W
  )
  (
    input  wire              aclk, aresetn,
    input  wire [3*X_W-1:0]  box_lo, box_hi,

    // {tag, d zyx, o zyx}
    input  wire              s_axis_tvalid,
    input  wire [S_W-1:0]    s_axis_tdata,
    output wire              s_axis_tready,

    // {tag, in, eps zyx, flat zyx, 1/d zyx, d zyx, o zyx}. Without `in` the ray misses
    // the scene box and o means nothing; the floor still wants 1/d.
    output wire              m_axis_tvalid,
    output wire [M_W-1:0]    m_axis_tdata,
    input  wire              m_axis_tready
  );

  localparam int BACK  = 16;             // start this far short of the box
  localparam int SLACK = 32;             // and allow the point this far outside it

  // --------------------------------------------------------------------------
  // Take a ray, hand out its axes
  // --------------------------------------------------------------------------
  localparam int PLACES = 16;
  logic [4:0]       held;                // rays inside, the queue included
  logic [1:0]       left;                // axes still to hand out
  logic [3*P_W-1:0] o_sr;
  logic [3*X_W-1:0] d_sr, lo_sr, hi_sr;
  logic [TAG_W-1:0] tag_r;
  logic             can_take;
  wire take = s_axis_tvalid && s_axis_tready;
  wire give = m_axis_tvalid && m_axis_tready;
  assign s_axis_tready = can_take && left <= 2'd1;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      held <= '0; left <= '0; can_take <= 1'b0;
    end else begin
      held     <= held + 5'(take) - 5'(give);
      can_take <= held + 5'(take) < 5'(PLACES);
      if (take) left <= 2'd3;
      else if (left != 0) left <= left - 1'b1;
    end
    if (take) begin
      o_sr  <= s_axis_tdata[0 +: 3*P_W];
      d_sr  <= s_axis_tdata[3*P_W +: 3*X_W];
      tag_r <= s_axis_tdata[3*P_W + 3*X_W +: TAG_W];
      lo_sr <= box_lo; hi_sr <= box_hi;
    end else begin
      o_sr <= o_sr >> P_W; d_sr <= d_sr >> X_W; lo_sr <= lo_sr >> X_W; hi_sr <= hi_sr >> X_W;
    end
  end

  // Names end in the clock on which a value is there; an axis is on clock 1 here.
  localparam int LAST = 21;
  logic [LAST:2] v_q;
  wire  [LAST:1] v = {v_q, left != 0};
  always_ff @(posedge aclk) v_q <= aresetn ? v[LAST-1:1] : '0;
  wire first1 = left == 2'd3, last1 = left == 2'd1;

  wire signed [P_W-1:0] o1  = o_sr[P_W-1:0];
  wire signed [X_W-1:0] d1  = d_sr[X_W-1:0];
  wire signed [X_W-1:0] lo1 = lo_sr[X_W-1:0], hi1 = hi_sr[X_W-1:0];

  // --------------------------------------------------------------------------
  // 1/|d|: clocks 2 to 10
  // --------------------------------------------------------------------------
  logic               neg2, neg3, flat3, flat4;
  logic [X_W-2:0]     mag2, mag3, m4;
  logic [3:0]         up3, up4;          // how far to shift |d| so its top bit is bit 16
  wire  [23:0]        base6;
  wire  [13:0]        slope6;
  wire  [5:0]         frac6;
  logic [23:0]        base7, m8, inv10;
  logic [19:0]        prod7;
  logic [24:0]        sum9;
  wire  [3:0]         up7;
  logic [3:0]         down8, down9;      // 9 - up
  logic               flat8, flat9;
  wire                flat7;

  always_ff @(posedge aclk) begin
    neg2 <= d1[X_W-1];
    mag2 <= d1[X_W-1] ? (X_W-1)'(-d1) : (X_W-1)'(d1);
    neg3 <= neg2; mag3 <= mag2;
    flat3 <= mag2 <= (X_W-1)'(256);      // |1/d| would pass 512
    up3 <= '0;
    for (int i = 8; i < 17; i++) if (mag2[i]) up3 <= 4'(16 - i);
    m4 <= mag3 << up3; up4 <= up3; flat4 <= flat3;
  end
  curve_rom #(.ROOT(0)) u_recip (
    .clk(aclk), .a_seg(m4[15:6]), .a_base(base6), .a_slope(slope6),
    .b_seg('0), .b_base(), .b_slope());
  delay_line #(.W(6), .N(2)) u_frac (.clk(aclk), .d(m4[5:0]), .q(frac6));
  delay_line #(.W(5), .N(3)) u_up   (.clk(aclk), .d({flat4, up4}), .q({flat7, up7}));
  always_ff @(posedge aclk) begin
    prod7 <= slope6 * frac6;
    base7 <= base6;
    m8    <= base7 - 24'(prod7[19:6]);
    down8 <= 4'd8 - up7;                 // |d| in [2^n, 2^(n+1)): shift right by n - 8
    flat8 <= flat7;
    sum9  <= 25'(m8) + ((25'd1 << down8) >> 1);
    down9 <= down8; flat9 <= flat8;
    inv10 <= flat9 ? '0 : 24'(sum9 >> down9);         // no carry out: down9 = 0 rounds nothing
  end

  // --------------------------------------------------------------------------
  // How far outside the box this axis starts: clocks 2 and 3
  // --------------------------------------------------------------------------
  logic signed [P_W:0] below2, above2;
  logic [P_W-1:0]      gap3;
  logic                miss3;
  wire                 under2 = !below2[P_W] && below2 != 0;    // o < lo
  wire                 over2  = above2[P_W];                    // o > hi
  always_ff @(posedge aclk) begin
    below2 <= (P_W+1)'(lo1) - (P_W+1)'(o1);
    above2 <= (P_W+1)'(hi1) - (P_W+1)'(o1);
    gap3   <= under2 ? P_W'(below2) : over2 ? P_W'(-above2) : '0;
    miss3  <= (under2 && neg2) || (over2 && !neg2) || ((under2 || over2) && mag2 <= (X_W-1)'(256));
  end

  // --------------------------------------------------------------------------
  // Distance to its plane, 24 x 24 bits: clocks 11 to 14. At 128 scene lengths it
  // wraps, which needs no flag: |d| is over 256 there, so the point falls 128 x 257
  // steps or more short of the plane and the last compare drops the ray.
  // --------------------------------------------------------------------------
  wire  [P_W-1:0]  gap10;
  wire             miss13, first14, last14;
  logic [P_W-1:0]  gap11;
  logic [16:0]     lo11;
  logic [6:0]      hi11;
  logic [40:0]     pl12;
  logic [30:0]     ph12;
  logic [47:0]     p13;
  logic [23:0]     t14;
  logic            miss14;
  delay_line #(.W(P_W), .N(7))  u_gap  (.clk(aclk), .d(gap3), .q(gap10));
  delay_line #(.W(1),   .N(10)) u_miss (.clk(aclk), .d(miss3), .q(miss13));
  delay_line #(.W(2),   .N(13)) u_ends (.clk(aclk), .d({first1, last1}), .q({first14, last14}));
  always_ff @(posedge aclk) begin
    gap11 <= gap10; lo11 <= inv10[16:0]; hi11 <= inv10[23:17];
    pl12  <= gap11 * lo11;
    ph12  <= gap11 * hi11;
    p13   <= {ph12, 17'd0} + 48'(pl12);
    t14   <= p13[38:15];
    miss14 <= miss13;
  end

  // The farthest plane decides. t17 holds for the three clocks its axes come past.
  logic [23:0] t15, t16;
  logic        miss15, miss16, last15;
  always_ff @(posedge aclk) begin
    if (v[14]) begin
      t15    <= (first14 || t14 > t15) ? t14 : t15;
      miss15 <= miss14 || (miss15 && !first14);
    end
    last15 <= v[14] && last14;
    if (last15) begin
      t16    <= t15 > 24'(BACK) ? t15 - 24'(BACK) : '0;
      miss16 <= miss15;
    end
  end

  // --------------------------------------------------------------------------
  // Move there: the first axis is on clock 18 when t16 is ready. Clocks 19 to 21.
  // --------------------------------------------------------------------------
  wire signed [P_W-1:0] o18, o19;
  wire signed [X_W-1:0] d18, lo20, hi20;
  wire                  first20;
  logic signed [42:0]   move19;
  logic signed [P_W:0]  at20;
  logic                 out21, miss21;
  logic [X_W-1:0]       at21;
  delay_line #(.W(P_W + X_W), .N(17)) u_od (.clk(aclk), .d({o1, d1}), .q({o18, d18}));
  delay_line #(.W(P_W), .N(1)) u_o (.clk(aclk), .d(o18), .q(o19));
  delay_line #(.W(2*X_W + 1), .N(19)) u_box (.clk(aclk), .d({lo1, hi1, first1}), .q({lo20, hi20, first20}));
  always_ff @(posedge aclk) begin
    move19 <= $signed({1'b0, t16}) * d18;
    at20   <= (P_W+1)'(o19) + (P_W+1)'((move19 + 43'sd65536) >>> 17);
    at21   <= at20[X_W-1:0];
    out21  <= at20 < (P_W+1)'(lo20) - (P_W+1)'(SLACK) || at20 > (P_W+1)'(hi20) + (P_W+1)'(SLACK);
  end
  // miss16 belongs to the ray whose axes are on clocks 18 to 20.
  wire miss20;
  delay_line #(.W(1), .N(2)) u_m (.clk(aclk), .d(miss16), .q(miss20));
  always_ff @(posedge aclk) miss21 <= miss20;

  // --------------------------------------------------------------------------
  // Put the axes back together: clock 22, then the queue
  // --------------------------------------------------------------------------
  wire               neg21, flat21, last21, first21;
  wire [23:0]        inv21;
  wire [X_W-1:0]     d21;
  wire [TAG_W-1:0]   tag21;
  delay_line #(.W(2), .N(18)) u_nf (.clk(aclk), .d({neg3, flat3}), .q({neg21, flat21}));
  delay_line #(.W(24), .N(11)) u_inv (.clk(aclk), .d(inv10), .q(inv21));
  delay_line #(.W(X_W), .N(3)) u_d (.clk(aclk), .d(d18), .q(d21));
  delay_line #(.W(TAG_W + 2), .N(20)) u_tag (.clk(aclk), .d({tag_r, first1, last1}), .q({tag21, first21, last21}));

  logic [3*X_W-1:0]    o22, d22;
  logic [3*INVD_W-1:0] inv22;
  logic [2:0]          flat22;
  logic [3*EPS_W-1:0]  eps22;
  logic                in22, done22;
  logic [TAG_W-1:0]    tag22;
  always_ff @(posedge aclk) begin
    done22 <= aresetn && v[21] && last21;
    tag22  <= tag21;
    if (v[21]) begin
      o22    <= {at21, o22[3*X_W-1:X_W]};
      d22    <= {d21, d22[3*X_W-1:X_W]};
      inv22  <= {neg21 ? -INVD_W'(inv21) : INVD_W'(inv21), inv22[3*INVD_W-1:INVD_W]};
      flat22 <= {flat21, flat22[2:1]};
      eps22  <= {EPS_W'(inv21[23:16]) + EPS_W'(inv21[23:20]) + EPS_W'(3), eps22[3*EPS_W-1:EPS_W]};
      in22   <= (first21 || in22) && !out21 && !miss21;
    end
  end

  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn),
    .push(done22), .d({tag22, in22, eps22, flat22, inv22, d22, o22}), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
