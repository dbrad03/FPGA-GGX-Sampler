// Written by hdl/gen/shade.py. Change that, not this.
// A pixel and how many paths it has had to the ray for its next one. Camera::ray_q of
// pt/preview.cpp, bit for bit. The offset in the pixel is the R2 sequence. cam_w has 22
// fractional bits, cam_r and cam_u, a pixel's step along either, 26.
//
// An event every 8 clocks, 42 clocks from in to out; 3 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_camera #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 39,
    localparam int M_W = TAG_W + 93
  )
  (
    input  wire            aclk, aresetn,
    input  wire signed [10:0] cam_width,      // held still
    input  wire signed [10:0] cam_height,      // held still
    input  wire signed [23:0] cam_w0,      // held still
    input  wire signed [23:0] cam_w1,      // held still
    input  wire signed [23:0] cam_w2,      // held still
    input  wire signed [17:0] cam_r0,      // held still
    input  wire signed [17:0] cam_r1,      // held still
    input  wire signed [17:0] cam_r2,      // held still
    input  wire signed [17:0] cam_u0,      // held still
    input  wire signed [17:0] cam_u1,      // held still
    input  wire signed [17:0] cam_u2,      // held still
    // {tag, index:17, j:11, i:11}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, index:17, j:11, i:11, d2:18, d1:18, d0:18}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 8, twice over, and which events are where
  localparam int II = 8, LAST = 5, PLACES = 16;
  (* max_fanout = 64 *) logic [II-1:0] ph;
  logic [2:0]                phn;
  logic [LAST:0]             v;
  logic [TAG_W-1:0]          tag [0:LAST];
  logic [$clog2(PLACES):0]   held;
  logic                      can_take;
  assign s_axis_tready = ph[II-1] && can_take;
  wire take = s_axis_tvalid && s_axis_tready;
  wire give = m_axis_tvalid && m_axis_tready;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ph <= II'(1); phn <= '0; v <= '0; held <= '0; can_take <= 1'b0;
    end else begin
      ph  <= {ph[II-2:0], ph[II-1]};
      phn <= ph[II-1] ? '0 : phn + 1'b1;
      if (ph[II-1]) v <= (LAST+1)'({v, take});
      held     <= held + ($clog2(PLACES)+1)'(take) - ($clog2(PLACES)+1)'(give);
      can_take <= held < ($clog2(PLACES)+1)'(PLACES);
    end
    if (ph[II-1]) begin
      tag[0] <= s_axis_tdata[39 +: TAG_W];
      for (int i = 1; i <= LAST; i++) tag[i] <= tag[i-1];
    end
  end

  logic signed [24:0] mul_a0;
  logic signed [17:0] mul_b0;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m0;
  logic signed [42:0] mul_p0;
  always_ff @(posedge aclk) begin mul_m0 <= mul_a0 * mul_b0; mul_p0 <= mul_m0; end
  logic signed [24:0] mul_a1;
  logic signed [17:0] mul_b1;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m1;
  logic signed [42:0] mul_p1;
  always_ff @(posedge aclk) begin mul_m1 <= mul_a1 * mul_b1; mul_p1 <= mul_m1; end
  logic signed [24:0] mul_a2;
  logic signed [17:0] mul_b2;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m2;
  logic signed [42:0] mul_p2;
  always_ff @(posedge aclk) begin mul_m2 <= mul_a2 * mul_b2; mul_p2 <= mul_m2; end
  logic [9:0] root_a0;
  wire  [37:0] root_q0;
  curve_rom #(.ROOT(1)) u_root (.clk(aclk), .a_seg(root_a0), .a_base(root_q0[37:14]), .a_slope(root_q0[13:0]),
    .b_seg('0), .b_base(), .b_slope());

  // Every step, and on its right the clock it is there
  logic signed [10:0] i_i_r0, i_i_r1, i_i_r2, i_i_r3, i_i_r4, i_i_r5;
  logic signed [10:0] i_j_r0, i_j_r1, i_j_r2, i_j_r3, i_j_r4, i_j_r5;
  logic signed [16:0] i_index_r0, i_index_r1, i_index_r2, i_index_r3, i_index_r4, i_index_r5;
  logic signed [18:0] e2_r0;
  logic signed [33:0] e7_r0;
  logic signed [8:0] e9_r0;
  logic signed [18:0] e13_r0;
  logic signed [28:0] e14_r0;
  logic signed [33:0] e18_r0;
  logic signed [8:0] e20_r0;
  logic signed [34:0] e23_r0;
  logic signed [35:0] e26_r0;
  logic signed [23:0] e28_r0;
  logic signed [34:0] e30_r0;
  logic signed [35:0] e32_r0;
  logic signed [23:0] e34_r0;
  logic signed [34:0] e36_r0;
  logic signed [35:0] e38_r0;
  logic signed [23:0] e40_r0;
  logic signed [23:0] e42_r0;
  logic signed [23:0] e43_r0;
  logic signed [23:0] e44_r0;
  logic signed [24:0] e45_r0;
  logic signed [24:0] e46_r0;
  logic signed [24:0] e48_r0;
  logic signed [24:0] e49_r0;
  logic signed [24:0] e51_r0;
  logic signed [3:0] e53_r0;
  logic signed [23:0] e54_r0;
  logic signed [23:0] e59_r0;
  logic signed [18:0] e62_r0;
  logic signed [17:0] e63_r0, e63_r1;
  logic signed [23:0] e64_r0;
  logic signed [23:0] e66_r0;
  logic signed [18:0] e69_r0;
  logic signed [17:0] e70_r0, e70_r1;
  logic signed [23:0] e71_r0;
  logic signed [23:0] e73_r0;
  logic signed [18:0] e76_r0;
  logic signed [17:0] e77_r0, e77_r1, e77_r2;
  logic signed [35:0] e80_r0;
  logic signed [34:0] e81_r0;
  logic signed [36:0] e83_r0;
  logic signed [2:0] e86_r0;
  logic signed [10:0] e91_r0;
  logic signed [10:0] e93_r0;
  logic signed [24:0] e95_r0;
  logic signed [14:0] e97_r0;
  logic signed [6:0] e102_r0;
  logic signed [24:0] e103_r0;
  logic signed [2:0] e108_r0, e108_r1;
  logic signed [2:0] e110_r0, e110_r1;
  logic signed [1:0] e112_r0, e112_r1;
  logic signed [41:0] e113_r0;
  logic signed [18:0] e116_r0;
  logic signed [17:0] e117_r0;
  logic signed [41:0] e122_r0;
  logic signed [18:0] e125_r0;
  logic signed [17:0] e126_r0;
  logic signed [41:0] e131_r0;
  logic signed [18:0] e134_r0;
  logic signed [17:0] e135_r0;
  wire signed [10:0] i_i = s_axis_tdata[0 +: 11];
  wire signed [10:0] i_j = s_axis_tdata[11 +: 11];
  wire signed [16:0] i_index = s_axis_tdata[22 +: 17];
  wire signed [11:0] e0 = i_i_r0 <<< 1;  // 0
  wire signed [11:0] e1 = e0 - cam_width;  // 0
  wire signed [18:0] e2 = e1 <<< 7;  // 0
  wire signed [32:0] e3 = 33'(mul_p0);  // 3
  wire signed [32:0] e4 = 33'(mul_p1);  // 3
  wire signed [16:0] e5 = $signed({1'b0, 16'(e4 >>> 0)});  // 3
  wire signed [32:0] e6 = e5 <<< 16;  // 3
  wire signed [33:0] e7 = e3 + e6;  // 3
  wire signed [34:0] e8 = e7_r0 + 33'sd2147483648;  // 4
  wire signed [8:0] e9 = $signed({1'b0, 8'(e8 >>> 24)});  // 4
  wire signed [18:0] e10 = e2_r0 + e9_r0;  // 5
  wire signed [11:0] e11 = i_j_r0 <<< 1;  // 0
  wire signed [11:0] e12 = cam_height - e11;  // 0
  wire signed [18:0] e13 = e12 <<< 7;  // 0
  wire signed [28:0] e14 = 29'(mul_p2);  // 3
  wire signed [32:0] e15 = 33'(mul_p0);  // 4
  wire signed [16:0] e16 = $signed({1'b0, 16'(e15 >>> 0)});  // 4
  wire signed [32:0] e17 = e16 <<< 16;  // 4
  wire signed [33:0] e18 = e14_r0 + e17;  // 4
  wire signed [33:0] e19 = e18_r0 + 33'sd2147483648;  // 5
  wire signed [8:0] e20 = $signed({1'b0, 8'(e19 >>> 24)});  // 5
  wire signed [18:0] e21 = e13_r0 - e20_r0;  // 6
  wire signed [17:0] e22 = 18'(e10);  // 5
  wire signed [34:0] e23 = 35'(mul_p0);  // 8
  wire signed [17:0] e24 = 18'(e21);  // 6
  wire signed [34:0] e25 = 35'(mul_p0);  // 9
  wire signed [35:0] e26 = e23_r0 + e25;  // 9
  wire signed [35:0] e27 = e26_r0 + 13'sd2048;  // 10
  wire signed [23:0] e28 = e27 >>> 12;  // 10
  wire signed [24:0] e29 = cam_w0 + e28_r0;  // 11
  wire signed [34:0] e30 = 35'(mul_p1);  // 8
  wire signed [34:0] e31 = 35'(mul_p1);  // 9
  wire signed [35:0] e32 = e30_r0 + e31;  // 9
  wire signed [35:0] e33 = e32_r0 + 13'sd2048;  // 10
  wire signed [23:0] e34 = e33 >>> 12;  // 10
  wire signed [24:0] e35 = cam_w1 + e34_r0;  // 11
  wire signed [34:0] e36 = 35'(mul_p2);  // 8
  wire signed [34:0] e37 = 35'(mul_p2);  // 9
  wire signed [35:0] e38 = e36_r0 + e37;  // 9
  wire signed [35:0] e39 = e38_r0 + 13'sd2048;  // 10
  wire signed [23:0] e40 = e39 >>> 12;  // 10
  wire signed [24:0] e41 = cam_w2 + e40_r0;  // 11
  wire signed [23:0] e42 = 24'(e29);  // 11
  wire signed [23:0] e43 = 24'(e35);  // 11
  wire signed [23:0] e44 = 24'(e41);  // 11
  wire signed [24:0] e45 = e42_r0 < 0 ? -e42_r0 : e42_r0;  // 12
  wire signed [24:0] e46 = e43_r0 < 0 ? -e43_r0 : e43_r0;  // 12
  wire signed [1:0] e47 = $signed({1'b0, e45_r0 > e46_r0});  // 13
  wire signed [24:0] e48 = e47[0] ? e45_r0 : e46_r0;  // 13
  wire signed [24:0] e49 = e44_r0 < 0 ? -e44_r0 : e44_r0;  // 12
  wire signed [1:0] e50 = $signed({1'b0, e48_r0 > e49_r0});  // 14
  wire signed [24:0] e51 = e50[0] ? e48_r0 : e49_r0;  // 14
  wire signed [5:0] e52 = e51_r0[22] ? 22 : e51_r0[21] ? 21 : 20;  // 15
  wire signed [3:0] e53 = e52 - 6'sd16;  // 15
  wire signed [23:0] e54 = e42 <<< 0;  // 11
  wire signed [3:0] e55 = e53_r0 + -2'sd1;  // 16
  wire signed [2:0] e56 = $signed({1'b0, 2'(e55 >>> 0)});  // 16
  wire signed [23:0] e57 = e56[1] ? (e56[0] ? e54_r0 >>> 3 : e54_r0 >>> 2) : (e56[0] ? e54_r0 >>> 1 : e54_r0);  // 16
  wire signed [1:0] e58 = $signed({1'b0, 1'(e55 >>> 2)});  // 16
  wire signed [23:0] e59 = e58[0] ? e57 >>> 4 : e57;  // 16
  wire signed [24:0] e60 = e59_r0 + 2'sd1;  // 17
  wire signed [23:0] e61 = e60 >>> 1;  // 17
  wire signed [18:0] e62 = 19'(e61);  // 17
  wire signed [17:0] e63 = e62_r0 < -19'sd131071 ? -19'sd131071 : e62_r0 > 18'sd131071 ? 18'sd131071 : e62_r0;  // 18
  wire signed [23:0] e64 = e43 <<< 0;  // 11
  wire signed [23:0] e65 = e56[1] ? (e56[0] ? e64_r0 >>> 3 : e64_r0 >>> 2) : (e56[0] ? e64_r0 >>> 1 : e64_r0);  // 16
  wire signed [23:0] e66 = e58[0] ? e65 >>> 4 : e65;  // 16
  wire signed [24:0] e67 = e66_r0 + 2'sd1;  // 17
  wire signed [23:0] e68 = e67 >>> 1;  // 17
  wire signed [18:0] e69 = 19'(e68);  // 17
  wire signed [17:0] e70 = e69_r0 < -19'sd131071 ? -19'sd131071 : e69_r0 > 18'sd131071 ? 18'sd131071 : e69_r0;  // 18
  wire signed [23:0] e71 = e44 <<< 0;  // 11
  wire signed [23:0] e72 = e56[1] ? (e56[0] ? e71_r0 >>> 3 : e71_r0 >>> 2) : (e56[0] ? e71_r0 >>> 1 : e71_r0);  // 16
  wire signed [23:0] e73 = e58[0] ? e72 >>> 4 : e72;  // 16
  wire signed [24:0] e74 = e73_r0 + 2'sd1;  // 17
  wire signed [23:0] e75 = e74 >>> 1;  // 17
  wire signed [18:0] e76 = 19'(e75);  // 17
  wire signed [17:0] e77 = e76_r0 < -19'sd131071 ? -19'sd131071 : e76_r0 > 18'sd131071 ? 18'sd131071 : e76_r0;  // 18
  wire signed [34:0] e78 = 35'(mul_p0);  // 21
  wire signed [34:0] e79 = 35'(mul_p1);  // 21
  wire signed [35:0] e80 = e78 + e79;  // 21
  wire signed [34:0] e81 = 35'(mul_p2);  // 21
  wire signed [36:0] e82 = e80_r0 + e81_r0;  // 22
  wire signed [36:0] e83 = 37'(e82);  // 22
  wire signed [6:0] e84 = e83_r0[35] ? 35 : e83_r0[34] ? 34 : e83_r0[33] ? 33 : 32;  // 23
  wire signed [2:0] e85 = 7'sd35 - e84;  // 23
  wire signed [2:0] e86 = $signed({1'b0, 2'(e85 >>> 0)});  // 23
  wire signed [36:0] e87 = e86_r0[1] ? (e86_r0[0] ? e83_r0 <<< 3 : e83_r0 <<< 2) : (e86_r0[0] ? e83_r0 <<< 1 : e83_r0);  // 24
  wire signed [24:0] e88 = e87 >>> 12;  // 24
  wire signed [24:0] e89 = 25'(e88);  // 24
  wire signed [1:0] e90 = $signed({1'b0, 1'(e84 >>> 0)});  // 23
  wire signed [10:0] e91 = e90 <<< 9;  // 23
  wire signed [9:0] e92 = $signed({1'b0, 9'(e89 >>> 14)});  // 24
  wire signed [10:0] e93 = e91_r0 + e92;  // 24
  wire signed [38:0] e94 = $signed({1'b0, root_q0});  // 28
  wire signed [24:0] e95 = $signed({1'b0, 24'(e94 >>> 14)});  // 28
  wire signed [14:0] e96 = $signed({1'b0, 14'(e94 >>> 0)});  // 28
  wire signed [14:0] e97 = $signed({1'b0, 14'(e89 >>> 0)});  // 24
  wire signed [28:0] e98 = 29'(mul_p0);  // 31
  wire signed [14:0] e99 = e98 >>> 14;  // 31
  wire signed [24:0] e100 = e95_r0 - e99;  // 31
  wire signed [5:0] e101 = e84 >>> 1;  // 23
  wire signed [6:0] e102 = e101 + 6'sd24;  // 23
  wire signed [24:0] e103 = 25'(e100);  // 31
  wire signed [41:0] e104 = 42'(mul_p1);  // 36
  wire signed [5:0] e105 = e102_r0 - 6'sd17;  // 24
  wire signed [41:0] e106 = e104 <<< 0;  // 36
  wire signed [5:0] e107 = e105 + -2'sd1;  // 24
  wire signed [2:0] e108 = $signed({1'b0, 2'(e107 >>> 0)});  // 24
  wire signed [41:0] e109 = e108_r1[1] ? (e108_r1[0] ? e106 >>> 3 : e106 >>> 2) : (e108_r1[0] ? e106 >>> 1 : e106);  // 36
  wire signed [2:0] e110 = $signed({1'b0, 2'(e107 >>> 2)});  // 24
  wire signed [41:0] e111 = e110_r1[1] ? (e110_r1[0] ? e109 >>> 12 : e109 >>> 8) : (e110_r1[0] ? e109 >>> 4 : e109);  // 36
  wire signed [1:0] e112 = $signed({1'b0, 1'(e107 >>> 4)});  // 24
  wire signed [41:0] e113 = e112_r1[0] ? e111 >>> 16 : e111;  // 36
  wire signed [41:0] e114 = e113_r0 + 2'sd1;  // 37
  wire signed [40:0] e115 = e114 >>> 1;  // 37
  wire signed [18:0] e116 = 19'(e115);  // 37
  wire signed [17:0] e117 = e116_r0 < -19'sd131071 ? -19'sd131071 : e116_r0 > 18'sd131071 ? 18'sd131071 : e116_r0;  // 38
  wire signed [41:0] e118 = 42'(mul_p2);  // 36
  wire signed [41:0] e119 = e118 <<< 0;  // 36
  wire signed [41:0] e120 = e108_r1[1] ? (e108_r1[0] ? e119 >>> 3 : e119 >>> 2) : (e108_r1[0] ? e119 >>> 1 : e119);  // 36
  wire signed [41:0] e121 = e110_r1[1] ? (e110_r1[0] ? e120 >>> 12 : e120 >>> 8) : (e110_r1[0] ? e120 >>> 4 : e120);  // 36
  wire signed [41:0] e122 = e112_r1[0] ? e121 >>> 16 : e121;  // 36
  wire signed [41:0] e123 = e122_r0 + 2'sd1;  // 37
  wire signed [40:0] e124 = e123 >>> 1;  // 37
  wire signed [18:0] e125 = 19'(e124);  // 37
  wire signed [17:0] e126 = e125_r0 < -19'sd131071 ? -19'sd131071 : e125_r0 > 18'sd131071 ? 18'sd131071 : e125_r0;  // 38
  wire signed [41:0] e127 = 42'(mul_p0);  // 38
  wire signed [41:0] e128 = e127 <<< 0;  // 38
  wire signed [41:0] e129 = e108_r1[1] ? (e108_r1[0] ? e128 >>> 3 : e128 >>> 2) : (e108_r1[0] ? e128 >>> 1 : e128);  // 38
  wire signed [41:0] e130 = e110_r1[1] ? (e110_r1[0] ? e129 >>> 12 : e129 >>> 8) : (e110_r1[0] ? e129 >>> 4 : e129);  // 38
  wire signed [41:0] e131 = e112_r1[0] ? e130 >>> 16 : e130;  // 38
  wire signed [41:0] e132 = e131_r0 + 2'sd1;  // 39
  wire signed [40:0] e133 = e132 >>> 1;  // 39
  wire signed [18:0] e134 = 19'(e133);  // 39
  wire signed [17:0] e135 = e134_r0 < -19'sd131071 ? -19'sd131071 : e134_r0 > 18'sd131071 ? 18'sd131071 : e134_r0;  // 40

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e2_r0 <= e2;
      e13_r0 <= e13;
      e23_r0 <= e23;
      e30_r0 <= e30;
      e36_r0 <= e36;
      e59_r0 <= e59;
      e66_r0 <= e66;
      e73_r0 <= e73;
      e93_r0 <= e93;
      e97_r0 <= e97;
      e108_r0 <= e108; e108_r1 <= e108_r0;
      e110_r0 <= e110; e110_r1 <= e110_r0;
      e112_r0 <= e112; e112_r1 <= e112_r0;
      e135_r0 <= e135;
    end
    if (ph[1]) begin
      e26_r0 <= e26;
      e32_r0 <= e32;
      e38_r0 <= e38;
      e62_r0 <= e62;
      e69_r0 <= e69;
      e76_r0 <= e76;
    end
    if (ph[2]) begin
      e28_r0 <= e28;
      e34_r0 <= e34;
      e40_r0 <= e40;
      e63_r0 <= e63; e63_r1 <= e63_r0;
      e70_r0 <= e70; e70_r1 <= e70_r0;
      e77_r0 <= e77; e77_r1 <= e77_r0; e77_r2 <= e77_r1;
    end
    if (ph[3]) begin
      e7_r0 <= e7;
      e14_r0 <= e14;
      e42_r0 <= e42;
      e43_r0 <= e43;
      e44_r0 <= e44;
      e54_r0 <= e54;
      e64_r0 <= e64;
      e71_r0 <= e71;
    end
    if (ph[4]) begin
      e9_r0 <= e9;
      e18_r0 <= e18;
      e45_r0 <= e45;
      e46_r0 <= e46;
      e49_r0 <= e49;
      e95_r0 <= e95;
      e113_r0 <= e113;
      e122_r0 <= e122;
    end
    if (ph[5]) begin
      e20_r0 <= e20;
      e48_r0 <= e48;
      e80_r0 <= e80;
      e81_r0 <= e81;
      e116_r0 <= e116;
      e125_r0 <= e125;
    end
    if (ph[6]) begin
      e51_r0 <= e51;
      e83_r0 <= e83;
      e117_r0 <= e117;
      e126_r0 <= e126;
      e131_r0 <= e131;
    end
    if (ph[7]) begin
      i_i_r0 <= i_i; i_i_r1 <= i_i_r0; i_i_r2 <= i_i_r1; i_i_r3 <= i_i_r2; i_i_r4 <= i_i_r3; i_i_r5 <= i_i_r4;
      i_j_r0 <= i_j; i_j_r1 <= i_j_r0; i_j_r2 <= i_j_r1; i_j_r3 <= i_j_r2; i_j_r4 <= i_j_r3; i_j_r5 <= i_j_r4;
      i_index_r0 <= i_index; i_index_r1 <= i_index_r0; i_index_r2 <= i_index_r1; i_index_r3 <= i_index_r2; i_index_r4 <= i_index_r3; i_index_r5 <= i_index_r4;
      e53_r0 <= e53;
      e86_r0 <= e86;
      e91_r0 <= e91;
      e102_r0 <= e102;
      e103_r0 <= e103;
      e134_r0 <= e134;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      0: begin mul_a0 <= 25'(i_index_r0); mul_b0 <= 18'(17'sd43433); end
      1: begin mul_a0 <= 25'(i_index_r0); mul_b0 <= 18'(17'sd37345); end
      2: begin mul_a0 <= 25'(e63); mul_b0 <= 18'(e63); end
      3: begin mul_a0 <= 25'(e103_r0); mul_b0 <= 18'(e77_r2); end
      4: begin mul_a0 <= 25'(e96); mul_b0 <= 18'(e97_r0); end
      5: begin mul_a0 <= 25'(cam_r0); mul_b0 <= 18'(e22); end
      6: begin mul_a0 <= 25'(cam_u0); mul_b0 <= 18'(e24); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(i_index_r0); mul_b1 <= 18'(17'sd49471); end
      1: begin mul_a1 <= 25'(e103_r0); mul_b1 <= 18'(e63_r1); end
      2: begin mul_a1 <= 25'(e70); mul_b1 <= 18'(e70); end
      5: begin mul_a1 <= 25'(cam_r1); mul_b1 <= 18'(e22); end
      6: begin mul_a1 <= 25'(cam_u1); mul_b1 <= 18'(e24); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a2 <= 25'(i_index_r0); mul_b2 <= 18'(13'sd3494); end
      1: begin mul_a2 <= 25'(e103_r0); mul_b2 <= 18'(e70_r1); end
      2: begin mul_a2 <= 25'(e77); mul_b2 <= 18'(e77); end
      5: begin mul_a2 <= 25'(cam_r2); mul_b2 <= 18'(e22); end
      6: begin mul_a2 <= 25'(cam_u2); mul_b2 <= 18'(e24); end
      default: begin mul_a2 <= 'x; mul_b2 <= 'x; end
    endcase
    case (phn)
      1: root_a0 <= 10'(e93_r0);
      default: root_a0 <= 'x;
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[1] && v[5];
    res  <= {tag[5],
             17'(i_index_r5),
             11'(i_j_r5),
             11'(i_i_r5),
             18'(e135_r0),
             18'(e126_r0),
             18'(e117_r0)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
