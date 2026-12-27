// Written by hdl/gen/shade.py. Change that, not this.
// The frame around a normal, the way back along the ray in it, which is what the
// Command carries, and the point the next ray starts from. q::basis, q::to_view and
// q::leave of pt/shade_q.hpp, bit for bit. Then the rest of the Command: turn_of of
// pt/preview.cpp, where key is {row, column, bounce} and `two` a surface with both lobes.
//
// An event every 10 clocks, 26 clocks from in to out; 3 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_aim #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 262,
    localparam int M_W = TAG_W + 286
  )
  (
    input  wire            aclk, aresetn,
    input  wire signed [17:0] lift,      // held still
    // {tag, two:2, index:17, key:24, d2:18, d1:18, d0:18, ng2:13, ng1:13, ng0:13, n2:18, n1:18, n0:18, p2:24, p1:24, p0:24}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, matte:2, start:17, seed:33, o2:24, o1:24, o0:24, wo2:18, wo1:18, wo0:18, y2:18, y1:18, y0:18, x2:18, x1:18, x0:18}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 10, twice over, and which events are where
  localparam int II = 10, LAST = 2, PLACES = 8;
  (* max_fanout = 64 *) logic [II-1:0] ph;
  logic [3:0]                phn;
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
      tag[0] <= s_axis_tdata[262 +: TAG_W];
      for (int i = 1; i <= LAST; i++) tag[i] <= tag[i-1];
    end
  end

  logic [9:0] recip_a0;
  wire  [37:0] recip_q0;
  curve_rom #(.ROOT(0)) u_recip (.clk(aclk), .a_seg(recip_a0), .a_base(recip_q0[37:14]), .a_slope(recip_q0[13:0]),
    .b_seg('0), .b_base(), .b_slope());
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

  // Every step, and on its right the clock it is there
  logic signed [23:0] i_p0_r0;
  logic signed [23:0] i_p1_r0;
  logic signed [23:0] i_p2_r0;
  logic signed [17:0] i_n0_r0, i_n0_r1;
  logic signed [17:0] i_n1_r0, i_n1_r1;
  logic signed [17:0] i_n2_r0;
  logic signed [12:0] i_ng0_r0;
  logic signed [12:0] i_ng1_r0;
  logic signed [12:0] i_ng2_r0;
  logic signed [17:0] i_d0_r0, i_d0_r1;
  logic signed [17:0] i_d1_r0, i_d1_r1;
  logic signed [17:0] i_d2_r0;
  logic signed [23:0] i_key_r0;
  logic signed [16:0] i_index_r0;
  logic signed [1:0] i_two_r0, i_two_r1;
  logic signed [1:0] e0_r0, e0_r1;
  logic signed [17:0] e1_r0;
  logic signed [24:0] e8_r0;
  logic signed [13:0] e10_r0;
  logic signed [24:0] e14_r0;
  logic signed [17:0] e18_r0;
  logic signed [17:0] e22_r0;
  logic signed [17:0] e26_r0;
  logic signed [17:0] e30_r0;
  logic signed [17:0] e34_r0;
  logic signed [18:0] e35_r0;
  logic signed [18:0] e43_r0;
  logic signed [17:0] e46_r0;
  logic signed [17:0] e47_r0;
  logic signed [17:0] e48_r0, e48_r1, e48_r2;
  logic signed [17:0] e49_r0;
  logic signed [17:0] e50_r0;
  logic signed [17:0] e51_r0, e51_r1, e51_r2;
  logic signed [34:0] e53_r0;
  logic signed [35:0] e54_r0;
  logic signed [34:0] e55_r0, e55_r1;
  logic signed [36:0] e56_r0;
  logic signed [19:0] e58_r0;
  logic signed [19:0] e59_r0;
  logic signed [17:0] e60_r0;
  logic signed [35:0] e63_r0;
  logic signed [34:0] e64_r0, e64_r1;
  logic signed [36:0] e65_r0;
  logic signed [19:0] e67_r0;
  logic signed [19:0] e68_r0;
  logic signed [17:0] e69_r0;
  logic signed [35:0] e72_r0;
  logic signed [36:0] e74_r0;
  logic signed [19:0] e76_r0;
  logic signed [19:0] e77_r0;
  logic signed [17:0] e78_r0, e78_r1;
  logic signed [17:0] e81_r0;
  logic signed [23:0] e83_r0, e83_r1;
  logic signed [17:0] e86_r0;
  logic signed [23:0] e88_r0, e88_r1;
  logic signed [17:0] e91_r0;
  logic signed [23:0] e93_r0, e93_r1;
  logic signed [32:0] e98_r0;
  logic signed [32:0] e103_r0;
  logic signed [16:0] e108_r0;
  logic signed [16:0] e109_r0;
  logic signed [32:0] e110_r0;
  logic signed [32:0] e115_r0;
  logic signed [32:0] e119_r0;
  logic signed [1:0] e120_r0;
  logic signed [1:0] e122_r0;
  logic signed [1:0] e123_r0, e123_r1;
  logic signed [32:0] e125_r0, e125_r1;
  logic signed [16:0] e127_r0, e127_r1, e127_r2;
  wire signed [23:0] i_p0 = s_axis_tdata[0 +: 24];
  wire signed [23:0] i_p1 = s_axis_tdata[24 +: 24];
  wire signed [23:0] i_p2 = s_axis_tdata[48 +: 24];
  wire signed [17:0] i_n0 = s_axis_tdata[72 +: 18];
  wire signed [17:0] i_n1 = s_axis_tdata[90 +: 18];
  wire signed [17:0] i_n2 = s_axis_tdata[108 +: 18];
  wire signed [12:0] i_ng0 = s_axis_tdata[126 +: 13];
  wire signed [12:0] i_ng1 = s_axis_tdata[139 +: 13];
  wire signed [12:0] i_ng2 = s_axis_tdata[152 +: 13];
  wire signed [17:0] i_d0 = s_axis_tdata[165 +: 18];
  wire signed [17:0] i_d1 = s_axis_tdata[183 +: 18];
  wire signed [17:0] i_d2 = s_axis_tdata[201 +: 18];
  wire signed [23:0] i_key = s_axis_tdata[219 +: 24];
  wire signed [16:0] i_index = s_axis_tdata[243 +: 17];
  wire signed [1:0] i_two = s_axis_tdata[260 +: 2];
  wire signed [1:0] e0 = $signed({1'b0, i_n2_r0 < 1'sd0});  // 0
  wire signed [17:0] e1 = i_n2_r0 < 0 ? -i_n2_r0 : i_n2_r0;  // 0
  wire signed [18:0] e2 = e1_r0 + 19'sd131072;  // 1
  wire signed [18:0] e3 = 19'(e2);  // 1
  wire signed [24:0] e4 = e3 <<< 6;  // 1
  wire signed [24:0] e5 = 25'(e4);  // 1
  wire signed [10:0] e6 = $signed({1'b0, 10'(e5 >>> 13)});  // 1
  wire signed [38:0] e7 = $signed({1'b0, recip_q0});  // 4
  wire signed [24:0] e8 = $signed({1'b0, 24'(e7 >>> 14)});  // 4
  wire signed [14:0] e9 = $signed({1'b0, 14'(e7 >>> 0)});  // 4
  wire signed [13:0] e10 = $signed({1'b0, 13'(e5 >>> 0)});  // 1
  wire signed [27:0] e11 = 28'(mul_p0);  // 7
  wire signed [14:0] e12 = e11 >>> 13;  // 7
  wire signed [24:0] e13 = e8_r0 - e12;  // 7
  wire signed [24:0] e14 = 25'(e13);  // 7
  wire signed [41:0] e15 = 42'(mul_p1);  // 11
  wire signed [41:0] e16 = e15 + 25'sd8388608;  // 11
  wire signed [17:0] e17 = e16 >>> 24;  // 11
  wire signed [17:0] e18 = 18'(e17);  // 11
  wire signed [41:0] e19 = 42'(mul_p0);  // 11
  wire signed [41:0] e20 = e19 + 25'sd8388608;  // 11
  wire signed [17:0] e21 = e20 >>> 24;  // 11
  wire signed [17:0] e22 = 18'(e21);  // 11
  wire signed [34:0] e23 = 35'(mul_p1);  // 15
  wire signed [34:0] e24 = e23 + 18'sd65536;  // 15
  wire signed [17:0] e25 = e24 >>> 17;  // 15
  wire signed [17:0] e26 = 18'(e25);  // 15
  wire signed [34:0] e27 = 35'(mul_p2);  // 15
  wire signed [34:0] e28 = e27 + 18'sd65536;  // 15
  wire signed [17:0] e29 = e28 >>> 17;  // 15
  wire signed [17:0] e30 = 18'(e29);  // 15
  wire signed [34:0] e31 = 35'(mul_p0);  // 15
  wire signed [34:0] e32 = e31 + 18'sd65536;  // 15
  wire signed [17:0] e33 = e32 >>> 17;  // 15
  wire signed [17:0] e34 = 18'(e33);  // 15
  wire signed [18:0] e35 = 19'sd131072 - e26_r0;  // 16
  wire signed [17:0] e36 = e35_r0 < -19'sd131071 ? -19'sd131071 : e35_r0 > 18'sd131071 ? 18'sd131071 : e35_r0;  // 17
  wire signed [17:0] e37 = 1'sd0 - e30_r0;  // 16
  wire signed [17:0] e38 = 1'sd0 - i_n0_r0;  // 0
  wire signed [17:0] e39 = e0[0] ? i_n0_r0 : e38;  // 0
  wire signed [17:0] e40 = e0_r1[0] ? e30_r0 : e37;  // 16
  wire signed [18:0] e41 = e34_r0 - 19'sd131072;  // 16
  wire signed [18:0] e42 = 19'sd131072 - e34_r0;  // 16
  wire signed [18:0] e43 = e0_r1[0] ? e41 : e42;  // 16
  wire signed [17:0] e44 = e43_r0 < -19'sd131071 ? -19'sd131071 : e43_r0 > 18'sd131071 ? 18'sd131071 : e43_r0;  // 17
  wire signed [17:0] e45 = 1'sd0 - i_n1_r0;  // 0
  wire signed [17:0] e46 = 18'(e36);  // 17
  wire signed [17:0] e47 = 18'(e37);  // 16
  wire signed [17:0] e48 = 18'(e39);  // 0
  wire signed [17:0] e49 = 18'(e40);  // 16
  wire signed [17:0] e50 = 18'(e44);  // 17
  wire signed [17:0] e51 = 18'(e45);  // 0
  wire signed [34:0] e52 = 35'(mul_p0);  // 20
  wire signed [34:0] e53 = 35'(mul_p0);  // 19
  wire signed [35:0] e54 = e52 + e53_r0;  // 20
  wire signed [34:0] e55 = 35'(mul_p2);  // 4
  wire signed [36:0] e56 = e54_r0 + e55_r1;  // 21
  wire signed [36:0] e57 = e56_r0 + 18'sd65536;  // 22
  wire signed [19:0] e58 = e57 >>> 17;  // 22
  wire signed [19:0] e59 = 1'sd0 - e58_r0;  // 23
  wire signed [17:0] e60 = e59_r0 < -19'sd131071 ? -19'sd131071 : e59_r0 > 18'sd131071 ? 18'sd131071 : e59_r0;  // 24
  wire signed [34:0] e61 = 35'(mul_p1);  // 20
  wire signed [34:0] e62 = 35'(mul_p2);  // 20
  wire signed [35:0] e63 = e61 + e62;  // 20
  wire signed [34:0] e64 = 35'(mul_p0);  // 6
  wire signed [36:0] e65 = e63_r0 + e64_r1;  // 21
  wire signed [36:0] e66 = e65_r0 + 18'sd65536;  // 22
  wire signed [19:0] e67 = e66 >>> 17;  // 22
  wire signed [19:0] e68 = 1'sd0 - e67_r0;  // 23
  wire signed [17:0] e69 = e68_r0 < -19'sd131071 ? -19'sd131071 : e68_r0 > 18'sd131071 ? 18'sd131071 : e68_r0;  // 24
  wire signed [34:0] e70 = 35'(mul_p0);  // 4
  wire signed [34:0] e71 = 35'(mul_p1);  // 4
  wire signed [35:0] e72 = e70 + e71;  // 4
  wire signed [34:0] e73 = 35'(mul_p1);  // 6
  wire signed [36:0] e74 = e72_r0 + e73;  // 6
  wire signed [36:0] e75 = e74_r0 + 18'sd65536;  // 7
  wire signed [19:0] e76 = e75 >>> 17;  // 7
  wire signed [19:0] e77 = 1'sd0 - e76_r0;  // 8
  wire signed [17:0] e78 = e77_r0 < -19'sd131071 ? -19'sd131071 : e77_r0 > 18'sd131071 ? 18'sd131071 : e77_r0;  // 9
  wire signed [28:0] e79 = 29'(mul_p2);  // 6
  wire signed [28:0] e80 = e79 + 12'sd1024;  // 6
  wire signed [17:0] e81 = e80 >>> 11;  // 6
  wire signed [24:0] e82 = i_p0_r0 + e81_r0;  // 7
  wire signed [23:0] e83 = 24'(e82);  // 7
  wire signed [28:0] e84 = 29'(mul_p1);  // 7
  wire signed [28:0] e85 = e84 + 12'sd1024;  // 7
  wire signed [17:0] e86 = e85 >>> 11;  // 7
  wire signed [24:0] e87 = i_p1_r0 + e86_r0;  // 8
  wire signed [23:0] e88 = 24'(e87);  // 8
  wire signed [28:0] e89 = 29'(mul_p2);  // 7
  wire signed [28:0] e90 = e89 + 12'sd1024;  // 7
  wire signed [17:0] e91 = e90 >>> 11;  // 7
  wire signed [24:0] e92 = i_p2_r0 + e91_r0;  // 8
  wire signed [23:0] e93 = 24'(e92);  // 8
  wire signed [7:0] e94 = i_key_r0 >>> 16;  // 0
  wire signed [23:0] e95 = i_key_r0 ^ e94;  // 0
  wire signed [16:0] e96 = $signed({1'b0, 16'(e95 >>> 0)});  // 0
  wire signed [16:0] e97 = $signed({1'b0, 16'(e95 >>> 16)});  // 0
  wire signed [32:0] e98 = 33'(mul_p2);  // 3
  wire signed [32:0] e99 = 33'(mul_p0);  // 3
  wire signed [32:0] e100 = 33'(mul_p1);  // 3
  wire signed [33:0] e101 = e99 + e100;  // 3
  wire signed [16:0] e102 = $signed({1'b0, 16'(e101 >>> 0)});  // 3
  wire signed [32:0] e103 = e102 <<< 16;  // 3
  wire signed [33:0] e104 = e98_r0 + e103_r0;  // 4
  wire signed [32:0] e105 = $signed({1'b0, 32'(e104 >>> 0)});  // 4
  wire signed [19:0] e106 = e105 >>> 13;  // 4
  wire signed [32:0] e107 = e105 ^ e106;  // 4
  wire signed [16:0] e108 = $signed({1'b0, 16'(e107 >>> 0)});  // 4
  wire signed [16:0] e109 = $signed({1'b0, 16'(e107 >>> 16)});  // 4
  wire signed [32:0] e110 = 33'(mul_p2);  // 8
  wire signed [32:0] e111 = 33'(mul_p0);  // 8
  wire signed [32:0] e112 = 33'(mul_p1);  // 8
  wire signed [33:0] e113 = e111 + e112;  // 8
  wire signed [16:0] e114 = $signed({1'b0, 16'(e113 >>> 0)});  // 8
  wire signed [32:0] e115 = e114 <<< 16;  // 8
  wire signed [33:0] e116 = e110_r0 + e115_r0;  // 9
  wire signed [32:0] e117 = $signed({1'b0, 32'(e116 >>> 0)});  // 9
  wire signed [16:0] e118 = e117 >>> 16;  // 9
  wire signed [32:0] e119 = e117 ^ e118;  // 9
  wire signed [1:0] e120 = $signed({1'b0, 1'(i_index_r0 >>> 0)});  // 0
  wire signed [1:0] e121 = $signed({1'b0, 1'(e119 >>> 0)});  // 9
  wire signed [1:0] e122 = e120_r0 ^ e121;  // 9
  wire signed [1:0] e123 = i_two_r1 & e122_r0;  // 10
  wire signed [32:0] e124 = e123 <<< 31;  // 10
  wire signed [32:0] e125 = e119_r0 ^ e124;  // 10
  wire signed [15:0] e126 = i_index_r0 >>> 1;  // 0
  wire signed [16:0] e127 = i_two_r0[0] ? e126 : i_index_r0;  // 0

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e0_r0 <= e0; e0_r1 <= e0_r0;
      e1_r0 <= e1;
      e48_r0 <= e48; e48_r1 <= e48_r0; e48_r2 <= e48_r1;
      e51_r0 <= e51; e51_r1 <= e51_r0; e51_r2 <= e51_r1;
      e54_r0 <= e54;
      e63_r0 <= e63;
      e120_r0 <= e120;
      e123_r0 <= e123; e123_r1 <= e123_r0;
      e125_r0 <= e125; e125_r1 <= e125_r0;
      e127_r0 <= e127; e127_r1 <= e127_r0; e127_r2 <= e127_r1;
    end
    if (ph[1]) begin
      e10_r0 <= e10;
      e18_r0 <= e18;
      e22_r0 <= e22;
      e56_r0 <= e56;
      e65_r0 <= e65;
    end
    if (ph[2]) begin
      e58_r0 <= e58;
      e67_r0 <= e67;
    end
    if (ph[3]) begin
      e59_r0 <= e59;
      e68_r0 <= e68;
      e98_r0 <= e98;
      e103_r0 <= e103;
    end
    if (ph[4]) begin
      e8_r0 <= e8;
      e55_r0 <= e55; e55_r1 <= e55_r0;
      e60_r0 <= e60;
      e69_r0 <= e69;
      e72_r0 <= e72;
      e108_r0 <= e108;
      e109_r0 <= e109;
    end
    if (ph[5]) begin
      e26_r0 <= e26;
      e30_r0 <= e30;
      e34_r0 <= e34;
    end
    if (ph[6]) begin
      e35_r0 <= e35;
      e43_r0 <= e43;
      e47_r0 <= e47;
      e49_r0 <= e49;
      e64_r0 <= e64; e64_r1 <= e64_r0;
      e74_r0 <= e74;
      e81_r0 <= e81;
    end
    if (ph[7]) begin
      e14_r0 <= e14;
      e46_r0 <= e46;
      e50_r0 <= e50;
      e76_r0 <= e76;
      e83_r0 <= e83; e83_r1 <= e83_r0;
      e86_r0 <= e86;
      e91_r0 <= e91;
    end
    if (ph[8]) begin
      e77_r0 <= e77;
      e88_r0 <= e88; e88_r1 <= e88_r0;
      e93_r0 <= e93; e93_r1 <= e93_r0;
      e110_r0 <= e110;
      e115_r0 <= e115;
    end
    if (ph[9]) begin
      i_p0_r0 <= i_p0;
      i_p1_r0 <= i_p1;
      i_p2_r0 <= i_p2;
      i_n0_r0 <= i_n0; i_n0_r1 <= i_n0_r0;
      i_n1_r0 <= i_n1; i_n1_r1 <= i_n1_r0;
      i_n2_r0 <= i_n2;
      i_ng0_r0 <= i_ng0;
      i_ng1_r0 <= i_ng1;
      i_ng2_r0 <= i_ng2;
      i_d0_r0 <= i_d0; i_d0_r1 <= i_d0_r0;
      i_d1_r0 <= i_d1; i_d1_r1 <= i_d1_r0;
      i_d2_r0 <= i_d2;
      i_key_r0 <= i_key;
      i_index_r0 <= i_index;
      i_two_r0 <= i_two; i_two_r1 <= i_two_r0;
      e53_r0 <= e53;
      e78_r0 <= e78; e78_r1 <= e78_r0;
      e119_r0 <= e119;
      e122_r0 <= e122;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      1: recip_a0 <= 10'(e6);
      default: recip_a0 <= 'x;
    endcase
    case (phn)
      0: begin mul_a0 <= 25'(e97); mul_b0 <= 18'(17'sd51819); end
      1: begin mul_a0 <= 25'(i_d0_r0); mul_b0 <= 18'(i_n0_r0); end
      2: begin mul_a0 <= 25'(i_n1_r1); mul_b0 <= 18'(e22_r0); end
      3: begin mul_a0 <= 25'(i_d2_r0); mul_b0 <= 18'(e51_r0); end
      4: begin mul_a0 <= 25'(e9); mul_b0 <= 18'(e10_r0); end
      5: begin mul_a0 <= 25'(e109_r0); mul_b0 <= 18'(17'sd44597); end
      6: begin mul_a0 <= 25'(i_d1_r1); mul_b0 <= 18'(e47); end
      7: begin mul_a0 <= 25'(i_d0_r1); mul_b0 <= 18'(e46); end
      8: begin mul_a0 <= 25'(e14_r0); mul_b0 <= 18'(i_n1_r0); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(e96); mul_b1 <= 18'(17'sd34283); end
      1: begin mul_a1 <= 25'(i_d1_r0); mul_b1 <= 18'(i_n1_r0); end
      2: begin mul_a1 <= 25'(i_n0_r1); mul_b1 <= 18'(e18_r0); end
      3: begin mul_a1 <= 25'(i_d2_r0); mul_b1 <= 18'(i_n2_r0); end
      4: begin mul_a1 <= 25'(lift); mul_b1 <= 18'(i_ng1_r0); end
      5: begin mul_a1 <= 25'(e108_r0); mul_b1 <= 18'(17'sd49842); end
      7: begin mul_a1 <= 25'(i_d0_r1); mul_b1 <= 18'(e49_r0); end
      8: begin mul_a1 <= 25'(e14_r0); mul_b1 <= 18'(i_n0_r0); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a2 <= 25'(e96); mul_b2 <= 18'(17'sd51819); end
      1: begin mul_a2 <= 25'(i_d2_r0); mul_b2 <= 18'(e48_r0); end
      2: begin mul_a2 <= 25'(i_n0_r1); mul_b2 <= 18'(e22_r0); end
      3: begin mul_a2 <= 25'(lift); mul_b2 <= 18'(i_ng0_r0); end
      4: begin mul_a2 <= 25'(lift); mul_b2 <= 18'(i_ng2_r0); end
      5: begin mul_a2 <= 25'(e108_r0); mul_b2 <= 18'(17'sd44597); end
      7: begin mul_a2 <= 25'(i_d1_r1); mul_b2 <= 18'(e50); end
      default: begin mul_a2 <= 'x; mul_b2 <= 'x; end
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[5] && v[2];
    res  <= {tag[2],
             2'(e123_r1),
             17'(e127_r2),
             33'(e125_r1),
             24'(e93_r1),
             24'(e88_r1),
             24'(e83_r1),
             18'(e78_r1),
             18'(e69_r0),
             18'(e60_r0),
             18'(e51_r2),
             18'(e50_r0),
             18'(e49_r0),
             18'(e48_r2),
             18'(e47_r0),
             18'(e46_r0)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
