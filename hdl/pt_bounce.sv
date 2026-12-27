// Written by hdl/gen/shade.py. Change that, not this.
// The Lane's Sample to the next direction and what the surface takes from the path.
// q::bounce of pt/shade_q.hpp, bit for bit. Without `live` the path ends here.
//
// An event every 10 clocks, 86 clocks from in to out; 5 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_bounce #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 473,
    localparam int M_W = TAG_W + 110
  )
  (
    input  wire            aclk, aresetn,
    // {tag, matte:2, two:2, a2:18, f02:18, f01:18, f00:18, base2:18, base1:18, base0:18, thr2:18, thr1:18, thr0:18, wo2:18, wo1:18, wo0:18, ng2:13, ng1:13, ng0:13, n2:18, n1:18, n0:18, y2:18, y1:18, y0:18, x2:18, x1:18, x0:18, w1:17, w0:17}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, live:2, d2:18, d1:18, d0:18, thr2:18, thr1:18, thr0:18}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 10, twice over, and which events are where
  localparam int II = 10, LAST = 8, PLACES = 16;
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
      tag[0] <= s_axis_tdata[473 +: TAG_W];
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
  logic signed [24:0] mul_a3;
  logic signed [17:0] mul_b3;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m3;
  logic signed [42:0] mul_p3;
  always_ff @(posedge aclk) begin mul_m3 <= mul_a3 * mul_b3; mul_p3 <= mul_m3; end
  logic signed [24:0] mul_a4;
  logic signed [17:0] mul_b4;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m4;
  logic signed [42:0] mul_p4;
  always_ff @(posedge aclk) begin mul_m4 <= mul_a4 * mul_b4; mul_p4 <= mul_m4; end
  logic [9:0] root_a0;
  wire  [37:0] root_q0;
  curve_rom #(.ROOT(1)) u_root (.clk(aclk), .a_seg(root_a0), .a_base(root_q0[37:14]), .a_slope(root_q0[13:0]),
    .b_seg('0), .b_base(), .b_slope());
  logic [9:0] recip_a0;
  wire  [37:0] recip_q0;
  curve_rom #(.ROOT(0)) u_recip (.clk(aclk), .a_seg(recip_a0), .a_base(recip_q0[37:14]), .a_slope(recip_q0[13:0]),
    .b_seg('0), .b_base(), .b_slope());

  // Every step, and on its right the clock it is there
  logic signed [16:0] i_w0_r0;
  logic signed [16:0] i_w1_r0;
  logic signed [17:0] i_x0_r0, i_x0_r1, i_x0_r2, i_x0_r3;
  logic signed [17:0] i_x1_r0, i_x1_r1, i_x1_r2, i_x1_r3;
  logic signed [17:0] i_x2_r0, i_x2_r1, i_x2_r2, i_x2_r3;
  logic signed [17:0] i_y0_r0, i_y0_r1, i_y0_r2, i_y0_r3;
  logic signed [17:0] i_y1_r0, i_y1_r1, i_y1_r2, i_y1_r3;
  logic signed [17:0] i_y2_r0, i_y2_r1, i_y2_r2, i_y2_r3;
  logic signed [17:0] i_n0_r0, i_n0_r1, i_n0_r2, i_n0_r3;
  logic signed [17:0] i_n1_r0, i_n1_r1, i_n1_r2, i_n1_r3, i_n1_r4;
  logic signed [17:0] i_n2_r0, i_n2_r1, i_n2_r2, i_n2_r3, i_n2_r4;
  logic signed [12:0] i_ng0_r0, i_ng0_r1, i_ng0_r2, i_ng0_r3, i_ng0_r4;
  logic signed [12:0] i_ng1_r0, i_ng1_r1, i_ng1_r2, i_ng1_r3, i_ng1_r4;
  logic signed [12:0] i_ng2_r0, i_ng2_r1, i_ng2_r2, i_ng2_r3, i_ng2_r4;
  logic signed [17:0] i_wo0_r0, i_wo0_r1, i_wo0_r2, i_wo0_r3;
  logic signed [17:0] i_wo1_r0, i_wo1_r1, i_wo1_r2, i_wo1_r3;
  logic signed [17:0] i_wo2_r0, i_wo2_r1, i_wo2_r2, i_wo2_r3;
  logic signed [17:0] i_thr0_r0, i_thr0_r1, i_thr0_r2, i_thr0_r3, i_thr0_r4, i_thr0_r5, i_thr0_r6, i_thr0_r7, i_thr0_r8;
  logic signed [17:0] i_thr1_r0, i_thr1_r1, i_thr1_r2, i_thr1_r3, i_thr1_r4, i_thr1_r5, i_thr1_r6, i_thr1_r7, i_thr1_r8;
  logic signed [17:0] i_thr2_r0, i_thr2_r1, i_thr2_r2, i_thr2_r3, i_thr2_r4, i_thr2_r5, i_thr2_r6, i_thr2_r7, i_thr2_r8;
  logic signed [17:0] i_base0_r0, i_base0_r1, i_base0_r2, i_base0_r3, i_base0_r4, i_base0_r5, i_base0_r6, i_base0_r7;
  logic signed [17:0] i_base1_r0, i_base1_r1, i_base1_r2, i_base1_r3, i_base1_r4, i_base1_r5, i_base1_r6, i_base1_r7;
  logic signed [17:0] i_base2_r0, i_base2_r1, i_base2_r2, i_base2_r3, i_base2_r4, i_base2_r5, i_base2_r6, i_base2_r7;
  logic signed [17:0] i_f00_r0, i_f00_r1, i_f00_r2, i_f00_r3, i_f00_r4, i_f00_r5;
  logic signed [17:0] i_f01_r0, i_f01_r1, i_f01_r2, i_f01_r3, i_f01_r4, i_f01_r5;
  logic signed [17:0] i_f02_r0, i_f02_r1, i_f02_r2, i_f02_r3, i_f02_r4, i_f02_r5;
  logic signed [17:0] i_a2_r0;
  logic signed [1:0] i_two_r0;
  logic signed [1:0] i_matte_r0, i_matte_r1, i_matte_r2, i_matte_r3, i_matte_r4, i_matte_r5, i_matte_r6, i_matte_r7;
  logic signed [16:0] e1_r0;
  logic signed [16:0] e3_r0;
  logic signed [16:0] e4_r0;
  logic signed [16:0] e5_r0;
  logic signed [17:0] e6_r0;
  logic signed [17:0] e8_r0;
  logic signed [17:0] e9_r0;
  logic signed [1:0] e11_r0;
  logic signed [16:0] e12_r0;
  logic signed [17:0] e14_r0;
  logic signed [1:0] e15_r0;
  logic signed [16:0] e16_r0;
  logic signed [17:0] e18_r0;
  logic signed [17:0] e19_r0;
  logic signed [17:0] e20_r0;
  logic signed [1:0] e21_r0;
  logic signed [17:0] e23_r0;
  logic signed [17:0] e25_r0;
  logic signed [2:0] e28_r0;
  logic signed [17:0] e30_r0, e30_r1;
  logic signed [17:0] e32_r0, e32_r1;
  logic signed [17:0] e34_r0, e34_r1;
  logic signed [35:0] e37_r0;
  logic signed [34:0] e38_r0;
  logic signed [36:0] e40_r0;
  logic signed [2:0] e43_r0;
  logic signed [10:0] e48_r0;
  logic signed [10:0] e50_r0;
  logic signed [24:0] e52_r0;
  logic signed [14:0] e54_r0;
  logic signed [6:0] e59_r0;
  logic signed [24:0] e60_r0;
  logic signed [2:0] e65_r0, e65_r1;
  logic signed [2:0] e67_r0, e67_r1;
  logic signed [1:0] e69_r0, e69_r1;
  logic signed [41:0] e70_r0;
  logic signed [18:0] e73_r0;
  logic signed [17:0] e74_r0, e74_r1;
  logic signed [41:0] e79_r0;
  logic signed [18:0] e82_r0;
  logic signed [17:0] e83_r0, e83_r1;
  logic signed [41:0] e88_r0;
  logic signed [18:0] e91_r0;
  logic signed [17:0] e92_r0, e92_r1;
  logic signed [35:0] e95_r0;
  logic signed [34:0] e96_r0;
  logic signed [36:0] e97_r0;
  logic signed [19:0] e99_r0;
  logic signed [17:0] e100_r0;
  logic signed [18:0] e103_r0;
  logic signed [19:0] e104_r0;
  logic signed [18:0] e108_r0;
  logic signed [19:0] e109_r0;
  logic signed [18:0] e113_r0;
  logic signed [19:0] e114_r0;
  logic signed [1:0] e116_r0;
  logic signed [18:0] e117_r0;
  logic signed [17:0] e118_r0;
  logic signed [17:0] e121_r0;
  logic signed [17:0] e125_r0;
  logic signed [17:0] e129_r0;
  logic signed [17:0] e130_r0, e130_r1, e130_r2, e130_r3;
  logic signed [34:0] e131_r0, e131_r1, e131_r2, e131_r3, e131_r4;
  logic signed [18:0] e132_r0, e132_r1, e132_r2, e132_r3, e132_r4;
  logic signed [17:0] e136_r0;
  logic signed [35:0] e139_r0;
  logic signed [6:0] e140_r0;
  logic signed [35:0] e145_r0;
  logic signed [1:0] e146_r0;
  logic signed [10:0] e151_r0;
  logic signed [10:0] e153_r0;
  logic signed [24:0] e155_r0;
  logic signed [14:0] e157_r0;
  logic signed [5:0] e161_r0;
  logic signed [24:0] e163_r0, e163_r1;
  logic signed [17:0] e164_r0;
  logic signed [5:0] e166_r0;
  logic signed [2:0] e169_r0, e169_r1;
  logic signed [2:0] e171_r0, e171_r1;
  logic signed [1:0] e173_r0, e173_r1;
  logic signed [40:0] e174_r0;
  logic signed [18:0] e177_r0;
  logic signed [19:0] e178_r0;
  logic signed [5:0] e179_r0;
  logic signed [2:0] e181_r0;
  logic signed [2:0] e183_r0;
  logic signed [24:0] e189_r0;
  logic signed [13:0] e191_r0;
  logic signed [24:0] e196_r0;
  logic signed [6:0] e198_r0;
  logic signed [2:0] e202_r0;
  logic signed [2:0] e204_r0;
  logic signed [1:0] e206_r0;
  logic signed [41:0] e207_r0;
  logic signed [18:0] e210_r0;
  logic signed [18:0] e212_r0, e212_r1, e212_r2, e212_r3, e212_r4;
  logic signed [17:0] e215_r0;
  logic signed [18:0] e216_r0;
  logic signed [17:0] e217_r0, e217_r1, e217_r2;
  logic signed [18:0] e218_r0, e218_r1, e218_r2, e218_r3, e218_r4;
  logic signed [17:0] e221_r0;
  logic signed [18:0] e222_r0;
  logic signed [17:0] e223_r0, e223_r1, e223_r2;
  logic signed [18:0] e224_r0, e224_r1, e224_r2, e224_r3, e224_r4;
  logic signed [17:0] e227_r0;
  logic signed [18:0] e228_r0;
  logic signed [17:0] e229_r0, e229_r1, e229_r2;
  logic signed [17:0] e234_r0;
  logic signed [17:0] e239_r0;
  logic signed [17:0] e244_r0;
  logic signed [1:0] e245_r0, e245_r1, e245_r2, e245_r3, e245_r4, e245_r5, e245_r6, e245_r7, e245_r8;
  logic signed [18:0] e252_r0;
  logic signed [17:0] e253_r0;
  logic signed [18:0] e257_r0;
  logic signed [17:0] e258_r0;
  logic signed [18:0] e262_r0;
  logic signed [17:0] e263_r0;
  logic signed [17:0] e264_r0;
  logic signed [17:0] e265_r0;
  logic signed [17:0] e266_r0;
  logic signed [35:0] e269_r0;
  logic signed [36:0] e271_r0;
  logic signed [19:0] e273_r0;
  logic signed [17:0] e274_r0, e274_r1, e274_r2, e274_r3, e274_r4;
  logic signed [34:0] e275_r0;
  logic signed [35:0] e277_r0;
  logic signed [36:0] e279_r0;
  logic signed [19:0] e281_r0;
  logic signed [17:0] e282_r0, e282_r1, e282_r2, e282_r3;
  logic signed [35:0] e285_r0;
  logic signed [36:0] e287_r0;
  logic signed [19:0] e289_r0;
  logic signed [17:0] e290_r0, e290_r1, e290_r2, e290_r3;
  logic signed [1:0] e291_r0, e291_r1;
  logic signed [28:0] e292_r0;
  logic signed [29:0] e294_r0;
  logic signed [28:0] e295_r0;
  logic signed [30:0] e296_r0;
  logic signed [1:0] e298_r0, e298_r1, e298_r2, e298_r3;
  wire signed [16:0] i_w0 = s_axis_tdata[0 +: 17];
  wire signed [16:0] i_w1 = s_axis_tdata[17 +: 17];
  wire signed [17:0] i_x0 = s_axis_tdata[34 +: 18];
  wire signed [17:0] i_x1 = s_axis_tdata[52 +: 18];
  wire signed [17:0] i_x2 = s_axis_tdata[70 +: 18];
  wire signed [17:0] i_y0 = s_axis_tdata[88 +: 18];
  wire signed [17:0] i_y1 = s_axis_tdata[106 +: 18];
  wire signed [17:0] i_y2 = s_axis_tdata[124 +: 18];
  wire signed [17:0] i_n0 = s_axis_tdata[142 +: 18];
  wire signed [17:0] i_n1 = s_axis_tdata[160 +: 18];
  wire signed [17:0] i_n2 = s_axis_tdata[178 +: 18];
  wire signed [12:0] i_ng0 = s_axis_tdata[196 +: 13];
  wire signed [12:0] i_ng1 = s_axis_tdata[209 +: 13];
  wire signed [12:0] i_ng2 = s_axis_tdata[222 +: 13];
  wire signed [17:0] i_wo0 = s_axis_tdata[235 +: 18];
  wire signed [17:0] i_wo1 = s_axis_tdata[253 +: 18];
  wire signed [17:0] i_wo2 = s_axis_tdata[271 +: 18];
  wire signed [17:0] i_thr0 = s_axis_tdata[289 +: 18];
  wire signed [17:0] i_thr1 = s_axis_tdata[307 +: 18];
  wire signed [17:0] i_thr2 = s_axis_tdata[325 +: 18];
  wire signed [17:0] i_base0 = s_axis_tdata[343 +: 18];
  wire signed [17:0] i_base1 = s_axis_tdata[361 +: 18];
  wire signed [17:0] i_base2 = s_axis_tdata[379 +: 18];
  wire signed [17:0] i_f00 = s_axis_tdata[397 +: 18];
  wire signed [17:0] i_f01 = s_axis_tdata[415 +: 18];
  wire signed [17:0] i_f02 = s_axis_tdata[433 +: 18];
  wire signed [17:0] i_a2 = s_axis_tdata[451 +: 18];
  wire signed [1:0] i_two = s_axis_tdata[469 +: 2];
  wire signed [1:0] i_matte = s_axis_tdata[471 +: 2];
  wire signed [17:0] e0 = i_w0_r0 <<< 1;  // 0
  wire signed [16:0] e1 = e0 + -18'sd65535;  // 0
  wire signed [17:0] e2 = i_w1_r0 <<< 1;  // 0
  wire signed [16:0] e3 = e2 + -18'sd65535;  // 0
  wire signed [16:0] e4 = e1_r0 < 0 ? -e1_r0 : e1_r0;  // 1
  wire signed [16:0] e5 = e3_r0 < 0 ? -e3_r0 : e3_r0;  // 1
  wire signed [17:0] e6 = 18'sd65536 - e4_r0;  // 2
  wire signed [17:0] e7 = e6_r0 - e5_r0;  // 3
  wire signed [17:0] e8 = 18'(e7);  // 3
  wire signed [17:0] e9 = 18'sd65536 - e5_r0;  // 2
  wire signed [1:0] e10 = $signed({1'b0, e8 < 1'sd0});  // 3
  wire signed [1:0] e11 = $signed({1'b0, e1 < 1'sd0});  // 0
  wire signed [16:0] e12 = 1'sd0 - e9;  // 2
  wire signed [17:0] e13 = e11_r0[0] ? e12_r0 : e9_r0;  // 3
  wire signed [17:0] e14 = e10[0] ? e13 : e1_r0;  // 3
  wire signed [1:0] e15 = $signed({1'b0, e3 < 1'sd0});  // 0
  wire signed [16:0] e16 = 1'sd0 - e6;  // 2
  wire signed [17:0] e17 = e15_r0[0] ? e16_r0 : e6_r0;  // 3
  wire signed [17:0] e18 = e10[0] ? e17 : e3_r0;  // 3
  wire signed [17:0] e19 = e14_r0 < 0 ? -e14_r0 : e14_r0;  // 4
  wire signed [17:0] e20 = e18_r0 < 0 ? -e18_r0 : e18_r0;  // 4
  wire signed [1:0] e21 = $signed({1'b0, e19 > e20});  // 4
  wire signed [17:0] e22 = e21_r0[0] ? e19_r0 : e20_r0;  // 5
  wire signed [17:0] e23 = e8_r0 < 0 ? -e8_r0 : e8_r0;  // 4
  wire signed [1:0] e24 = $signed({1'b0, e22 > e23_r0});  // 5
  wire signed [17:0] e25 = e24[0] ? e22 : e23_r0;  // 5
  wire signed [5:0] e26 = e25_r0[16] ? 16 : e25_r0[15] ? 15 : 14;  // 6
  wire signed [2:0] e27 = 6'sd16 - e26;  // 6
  wire signed [2:0] e28 = $signed({1'b0, 2'(e27 >>> 0)});  // 6
  wire signed [17:0] e29 = e28_r0[1] ? (e28_r0[0] ? e14_r0 <<< 3 : e14_r0 <<< 2) : (e28_r0[0] ? e14_r0 <<< 1 : e14_r0);  // 7
  wire signed [17:0] e30 = 18'(e29);  // 7
  wire signed [17:0] e31 = e28_r0[1] ? (e28_r0[0] ? e18_r0 <<< 3 : e18_r0 <<< 2) : (e28_r0[0] ? e18_r0 <<< 1 : e18_r0);  // 7
  wire signed [17:0] e32 = 18'(e31);  // 7
  wire signed [17:0] e33 = e28_r0[1] ? (e28_r0[0] ? e8_r0 <<< 3 : e8_r0 <<< 2) : (e28_r0[0] ? e8_r0 <<< 1 : e8_r0);  // 7
  wire signed [17:0] e34 = 18'(e33);  // 7
  wire signed [34:0] e35 = 35'(mul_p0);  // 10
  wire signed [34:0] e36 = 35'(mul_p1);  // 10
  wire signed [35:0] e37 = e35 + e36;  // 10
  wire signed [34:0] e38 = 35'(mul_p2);  // 10
  wire signed [36:0] e39 = e37_r0 + e38_r0;  // 11
  wire signed [36:0] e40 = 37'(e39);  // 11
  wire signed [6:0] e41 = e40_r0[35] ? 35 : e40_r0[34] ? 34 : e40_r0[33] ? 33 : 32;  // 12
  wire signed [2:0] e42 = 7'sd35 - e41;  // 12
  wire signed [2:0] e43 = $signed({1'b0, 2'(e42 >>> 0)});  // 12
  wire signed [36:0] e44 = e43_r0[1] ? (e43_r0[0] ? e40_r0 <<< 3 : e40_r0 <<< 2) : (e43_r0[0] ? e40_r0 <<< 1 : e40_r0);  // 13
  wire signed [24:0] e45 = e44 >>> 12;  // 13
  wire signed [24:0] e46 = 25'(e45);  // 13
  wire signed [1:0] e47 = $signed({1'b0, 1'(e41 >>> 0)});  // 12
  wire signed [10:0] e48 = e47 <<< 9;  // 12
  wire signed [9:0] e49 = $signed({1'b0, 9'(e46 >>> 14)});  // 13
  wire signed [10:0] e50 = e48_r0 + e49;  // 13
  wire signed [38:0] e51 = $signed({1'b0, root_q0});  // 17
  wire signed [24:0] e52 = $signed({1'b0, 24'(e51 >>> 14)});  // 17
  wire signed [14:0] e53 = $signed({1'b0, 14'(e51 >>> 0)});  // 17
  wire signed [14:0] e54 = $signed({1'b0, 14'(e46 >>> 0)});  // 13
  wire signed [28:0] e55 = 29'(mul_p3);  // 20
  wire signed [14:0] e56 = e55 >>> 14;  // 20
  wire signed [24:0] e57 = e52_r0 - e56;  // 20
  wire signed [5:0] e58 = e41 >>> 1;  // 12
  wire signed [6:0] e59 = e58 + 6'sd24;  // 12
  wire signed [24:0] e60 = 25'(e57);  // 20
  wire signed [41:0] e61 = 42'(mul_p0);  // 24
  wire signed [5:0] e62 = e59_r0 - 6'sd17;  // 13
  wire signed [41:0] e63 = e61 <<< 0;  // 24
  wire signed [5:0] e64 = e62 + -2'sd1;  // 13
  wire signed [2:0] e65 = $signed({1'b0, 2'(e64 >>> 0)});  // 13
  wire signed [41:0] e66 = e65_r1[1] ? (e65_r1[0] ? e63 >>> 3 : e63 >>> 2) : (e65_r1[0] ? e63 >>> 1 : e63);  // 24
  wire signed [2:0] e67 = $signed({1'b0, 2'(e64 >>> 2)});  // 13
  wire signed [41:0] e68 = e67_r1[1] ? (e67_r1[0] ? e66 >>> 12 : e66 >>> 8) : (e67_r1[0] ? e66 >>> 4 : e66);  // 24
  wire signed [1:0] e69 = $signed({1'b0, 1'(e64 >>> 4)});  // 13
  wire signed [41:0] e70 = e69_r1[0] ? e68 >>> 16 : e68;  // 24
  wire signed [41:0] e71 = e70_r0 + 2'sd1;  // 25
  wire signed [40:0] e72 = e71 >>> 1;  // 25
  wire signed [18:0] e73 = 19'(e72);  // 25
  wire signed [17:0] e74 = e73_r0 < -19'sd131071 ? -19'sd131071 : e73_r0 > 18'sd131071 ? 18'sd131071 : e73_r0;  // 26
  wire signed [41:0] e75 = 42'(mul_p1);  // 24
  wire signed [41:0] e76 = e75 <<< 0;  // 24
  wire signed [41:0] e77 = e65_r1[1] ? (e65_r1[0] ? e76 >>> 3 : e76 >>> 2) : (e65_r1[0] ? e76 >>> 1 : e76);  // 24
  wire signed [41:0] e78 = e67_r1[1] ? (e67_r1[0] ? e77 >>> 12 : e77 >>> 8) : (e67_r1[0] ? e77 >>> 4 : e77);  // 24
  wire signed [41:0] e79 = e69_r1[0] ? e78 >>> 16 : e78;  // 24
  wire signed [41:0] e80 = e79_r0 + 2'sd1;  // 25
  wire signed [40:0] e81 = e80 >>> 1;  // 25
  wire signed [18:0] e82 = 19'(e81);  // 25
  wire signed [17:0] e83 = e82_r0 < -19'sd131071 ? -19'sd131071 : e82_r0 > 18'sd131071 ? 18'sd131071 : e82_r0;  // 26
  wire signed [41:0] e84 = 42'(mul_p2);  // 24
  wire signed [41:0] e85 = e84 <<< 0;  // 24
  wire signed [41:0] e86 = e65_r1[1] ? (e65_r1[0] ? e85 >>> 3 : e85 >>> 2) : (e65_r1[0] ? e85 >>> 1 : e85);  // 24
  wire signed [41:0] e87 = e67_r1[1] ? (e67_r1[0] ? e86 >>> 12 : e86 >>> 8) : (e67_r1[0] ? e86 >>> 4 : e86);  // 24
  wire signed [41:0] e88 = e69_r1[0] ? e87 >>> 16 : e87;  // 24
  wire signed [41:0] e89 = e88_r0 + 2'sd1;  // 25
  wire signed [40:0] e90 = e89 >>> 1;  // 25
  wire signed [18:0] e91 = 19'(e90);  // 25
  wire signed [17:0] e92 = e91_r0 < -19'sd131071 ? -19'sd131071 : e91_r0 > 18'sd131071 ? 18'sd131071 : e91_r0;  // 26
  wire signed [34:0] e93 = 35'(mul_p0);  // 29
  wire signed [34:0] e94 = 35'(mul_p1);  // 29
  wire signed [35:0] e95 = e93 + e94;  // 29
  wire signed [34:0] e96 = 35'(mul_p2);  // 29
  wire signed [36:0] e97 = e95_r0 + e96_r0;  // 30
  wire signed [36:0] e98 = e97_r0 + 18'sd65536;  // 31
  wire signed [19:0] e99 = e98 >>> 17;  // 31
  wire signed [17:0] e100 = e99_r0 < 1'sd0 ? 1'sd0 : e99_r0 > 18'sd131071 ? 18'sd131071 : e99_r0;  // 32
  wire signed [34:0] e101 = 35'(mul_p2);  // 35
  wire signed [34:0] e102 = e101 + 17'sd32768;  // 35
  wire signed [18:0] e103 = e102 >>> 16;  // 35
  wire signed [19:0] e104 = e103_r0 - i_wo0_r3;  // 36
  wire signed [17:0] e105 = e104_r0 < -19'sd131071 ? -19'sd131071 : e104_r0 > 18'sd131071 ? 18'sd131071 : e104_r0;  // 37
  wire signed [34:0] e106 = 35'(mul_p3);  // 35
  wire signed [34:0] e107 = e106 + 17'sd32768;  // 35
  wire signed [18:0] e108 = e107 >>> 16;  // 35
  wire signed [19:0] e109 = e108_r0 - i_wo1_r3;  // 36
  wire signed [17:0] e110 = e109_r0 < -19'sd131071 ? -19'sd131071 : e109_r0 > 18'sd131071 ? 18'sd131071 : e109_r0;  // 37
  wire signed [34:0] e111 = 35'(mul_p0);  // 35
  wire signed [34:0] e112 = e111 + 17'sd32768;  // 35
  wire signed [18:0] e113 = e112 >>> 16;  // 35
  wire signed [19:0] e114 = e113_r0 - i_wo2_r3;  // 36
  wire signed [17:0] e115 = e114_r0 < -19'sd131071 ? -19'sd131071 : e114_r0 > 18'sd131071 ? 18'sd131071 : e114_r0;  // 37
  wire signed [1:0] e116 = $signed({1'b0, e115 > 1'sd0});  // 37
  wire signed [18:0] e117 = 19'sd131072 - e100_r0;  // 33
  wire signed [17:0] e118 = e117_r0 < 1'sd0 ? 1'sd0 : e117_r0 > 18'sd131071 ? 18'sd131071 : e117_r0;  // 34
  wire signed [34:0] e119 = 35'(mul_p0);  // 37
  wire signed [34:0] e120 = e119 + 18'sd65536;  // 37
  wire signed [17:0] e121 = e120 >>> 17;  // 37
  wire signed [34:0] e122 = 35'(mul_p0);  // 41
  wire signed [34:0] e123 = e122 + 18'sd65536;  // 41
  wire signed [17:0] e124 = e123 >>> 17;  // 41
  wire signed [17:0] e125 = 18'(e124);  // 41
  wire signed [34:0] e126 = 35'(mul_p1);  // 45
  wire signed [34:0] e127 = e126 + 18'sd65536;  // 45
  wire signed [17:0] e128 = e127 >>> 17;  // 45
  wire signed [17:0] e129 = 18'(e128);  // 45
  wire signed [17:0] e130 = $signed({1'b0, 17'(e115 >>> 0)});  // 37
  wire signed [34:0] e131 = i_a2_r0 <<< 17;  // 0
  wire signed [18:0] e132 = 19'sd131072 - i_a2_r0;  // 0
  wire signed [34:0] e133 = 35'(mul_p4);  // 40
  wire signed [34:0] e134 = e133 + 18'sd65536;  // 40
  wire signed [17:0] e135 = e134 >>> 17;  // 40
  wire signed [17:0] e136 = 18'(e135);  // 40
  wire signed [34:0] e137 = 35'(mul_p3);  // 44
  wire signed [35:0] e138 = e131_r4 + e137;  // 44
  wire signed [35:0] e139 = 36'(e138);  // 44
  wire signed [6:0] e140 = e139_r0[34] ? 34 : e139_r0[33] ? 33 : e139_r0[32] ? 32 : e139_r0[31] ? 31 : e139_r0[30] ? 30 : e139_r0[29] ? 29 : e139_r0[28] ? 28 : e139_r0[27] ? 27 : e139_r0[26] ? 26 : e139_r0[25] ? 25 : e139_r0[24] ? 24 : e139_r0[23] ? 23 : e139_r0[22] ? 22 : e139_r0[21] ? 21 : e139_r0[20] ? 20 : e139_r0[19] ? 19 : e139_r0[18] ? 18 : 17;  // 45
  wire signed [5:0] e141 = 7'sd34 - e140_r0;  // 46
  wire signed [2:0] e142 = $signed({1'b0, 2'(e141 >>> 0)});  // 46
  wire signed [35:0] e143 = e142[1] ? (e142[0] ? e139_r0 <<< 3 : e139_r0 <<< 2) : (e142[0] ? e139_r0 <<< 1 : e139_r0);  // 46
  wire signed [2:0] e144 = $signed({1'b0, 2'(e141 >>> 2)});  // 46
  wire signed [35:0] e145 = e144[1] ? (e144[0] ? e143 <<< 12 : e143 <<< 8) : (e144[0] ? e143 <<< 4 : e143);  // 46
  wire signed [1:0] e146 = $signed({1'b0, 1'(e141 >>> 4)});  // 46
  wire signed [35:0] e147 = e146_r0[0] ? e145_r0 <<< 16 : e145_r0;  // 47
  wire signed [24:0] e148 = e147 >>> 11;  // 47
  wire signed [24:0] e149 = 25'(e148);  // 47
  wire signed [1:0] e150 = $signed({1'b0, 1'(e140 >>> 0)});  // 45
  wire signed [10:0] e151 = e150 <<< 9;  // 45
  wire signed [9:0] e152 = $signed({1'b0, 9'(e149 >>> 14)});  // 47
  wire signed [10:0] e153 = e151_r0 + e152;  // 47
  wire signed [38:0] e154 = $signed({1'b0, root_q0});  // 51
  wire signed [24:0] e155 = $signed({1'b0, 24'(e154 >>> 14)});  // 51
  wire signed [14:0] e156 = $signed({1'b0, 14'(e154 >>> 0)});  // 51
  wire signed [14:0] e157 = $signed({1'b0, 14'(e149 >>> 0)});  // 47
  wire signed [28:0] e158 = 29'(mul_p4);  // 54
  wire signed [14:0] e159 = e158 >>> 14;  // 54
  wire signed [24:0] e160 = e155_r0 - e159;  // 54
  wire signed [5:0] e161 = e140 >>> 1;  // 45
  wire signed [6:0] e162 = e161_r0 + 6'sd24;  // 46
  wire signed [24:0] e163 = e139 >>> 11;  // 44
  wire signed [17:0] e164 = $signed({1'b0, 17'(e160 >>> 7)});  // 54
  wire signed [40:0] e165 = 41'(mul_p0);  // 58
  wire signed [5:0] e166 = e162 - 6'sd18;  // 46
  wire signed [40:0] e167 = e165 <<< 0;  // 58
  wire signed [5:0] e168 = e166_r0 + -2'sd1;  // 47
  wire signed [2:0] e169 = $signed({1'b0, 2'(e168 >>> 0)});  // 47
  wire signed [40:0] e170 = e169_r1[1] ? (e169_r1[0] ? e167 >>> 3 : e167 >>> 2) : (e169_r1[0] ? e167 >>> 1 : e167);  // 58
  wire signed [2:0] e171 = $signed({1'b0, 2'(e168 >>> 2)});  // 47
  wire signed [40:0] e172 = e171_r1[1] ? (e171_r1[0] ? e170 >>> 12 : e170 >>> 8) : (e171_r1[0] ? e170 >>> 4 : e170);  // 58
  wire signed [1:0] e173 = $signed({1'b0, 1'(e168 >>> 4)});  // 47
  wire signed [40:0] e174 = e173_r1[0] ? e172 >>> 16 : e172;  // 58
  wire signed [40:0] e175 = e174_r0 + 2'sd1;  // 59
  wire signed [39:0] e176 = e175 >>> 1;  // 59
  wire signed [18:0] e177 = 19'(e176);  // 59
  wire signed [19:0] e178 = e130_r2 + e177_r0;  // 60
  wire signed [5:0] e179 = e178_r0[18] ? 18 : e178_r0[17] ? 17 : e178_r0[16] ? 16 : e178_r0[15] ? 15 : e178_r0[14] ? 14 : e178_r0[13] ? 13 : e178_r0[12] ? 12 : e178_r0[11] ? 11 : e178_r0[10] ? 10 : e178_r0[9] ? 9 : 8;  // 61
  wire signed [4:0] e180 = 6'sd18 - e179;  // 61
  wire signed [2:0] e181 = $signed({1'b0, 2'(e180 >>> 0)});  // 61
  wire signed [19:0] e182 = e181_r0[1] ? (e181_r0[0] ? e178_r0 <<< 3 : e178_r0 <<< 2) : (e181_r0[0] ? e178_r0 <<< 1 : e178_r0);  // 62
  wire signed [2:0] e183 = $signed({1'b0, 2'(e180 >>> 2)});  // 61
  wire signed [19:0] e184 = e183_r0[1] ? (e183_r0[0] ? e182 <<< 12 : e182 <<< 8) : (e183_r0[0] ? e182 <<< 4 : e182);  // 62
  wire signed [24:0] e185 = e184 <<< 5;  // 62
  wire signed [24:0] e186 = 25'(e185);  // 62
  wire signed [10:0] e187 = $signed({1'b0, 10'(e186 >>> 13)});  // 62
  wire signed [38:0] e188 = $signed({1'b0, recip_q0});  // 65
  wire signed [24:0] e189 = $signed({1'b0, 24'(e188 >>> 14)});  // 65
  wire signed [14:0] e190 = $signed({1'b0, 14'(e188 >>> 0)});  // 65
  wire signed [13:0] e191 = $signed({1'b0, 13'(e186 >>> 0)});  // 62
  wire signed [27:0] e192 = 28'(mul_p1);  // 68
  wire signed [14:0] e193 = e192 >>> 13;  // 68
  wire signed [24:0] e194 = e189_r0 - e193;  // 68
  wire signed [6:0] e195 = e179_r0 + 6'sd24;  // 62
  wire signed [24:0] e196 = 25'(e194);  // 68
  wire signed [41:0] e197 = 42'(mul_p0);  // 72
  wire signed [6:0] e198 = e195 - 2'sd1;  // 62
  wire signed [5:0] e199 = e198_r0 - 6'sd17;  // 63
  wire signed [41:0] e200 = e197 <<< 0;  // 72
  wire signed [5:0] e201 = e199 + -2'sd1;  // 63
  wire signed [2:0] e202 = $signed({1'b0, 2'(e201 >>> 0)});  // 63
  wire signed [41:0] e203 = e202_r0[1] ? (e202_r0[0] ? e200 >>> 3 : e200 >>> 2) : (e202_r0[0] ? e200 >>> 1 : e200);  // 72
  wire signed [2:0] e204 = $signed({1'b0, 2'(e201 >>> 2)});  // 63
  wire signed [41:0] e205 = e204_r0[1] ? (e204_r0[0] ? e203 >>> 12 : e203 >>> 8) : (e204_r0[0] ? e203 >>> 4 : e203);  // 72
  wire signed [1:0] e206 = $signed({1'b0, 1'(e201 >>> 4)});  // 63
  wire signed [41:0] e207 = e206_r0[0] ? e205 >>> 16 : e205;  // 72
  wire signed [41:0] e208 = e207_r0 + 2'sd1;  // 73
  wire signed [40:0] e209 = e208 >>> 1;  // 73
  wire signed [18:0] e210 = 19'(e209);  // 73
  wire signed [18:0] e211 = e210_r0 < 1'sd0 ? 1'sd0 : e210_r0 > 19'sd131072 ? 19'sd131072 : e210_r0;  // 74
  wire signed [18:0] e212 = 19'sd131072 - i_f00_r0;  // 0
  wire signed [34:0] e213 = 35'(mul_p3);  // 49
  wire signed [34:0] e214 = e213 + 18'sd65536;  // 49
  wire signed [17:0] e215 = e214 >>> 17;  // 49
  wire signed [18:0] e216 = i_f00_r5 + e215_r0;  // 50
  wire signed [17:0] e217 = e216_r0 < -19'sd131071 ? -19'sd131071 : e216_r0 > 18'sd131071 ? 18'sd131071 : e216_r0;  // 51
  wire signed [18:0] e218 = 19'sd131072 - i_f01_r0;  // 0
  wire signed [34:0] e219 = 35'(mul_p4);  // 49
  wire signed [34:0] e220 = e219 + 18'sd65536;  // 49
  wire signed [17:0] e221 = e220 >>> 17;  // 49
  wire signed [18:0] e222 = i_f01_r5 + e221_r0;  // 50
  wire signed [17:0] e223 = e222_r0 < -19'sd131071 ? -19'sd131071 : e222_r0 > 18'sd131071 ? 18'sd131071 : e222_r0;  // 51
  wire signed [18:0] e224 = 19'sd131072 - i_f02_r0;  // 0
  wire signed [34:0] e225 = 35'(mul_p1);  // 51
  wire signed [34:0] e226 = e225 + 18'sd65536;  // 51
  wire signed [17:0] e227 = e226 >>> 17;  // 51
  wire signed [18:0] e228 = i_f02_r5 + e227_r0;  // 52
  wire signed [17:0] e229 = e228_r0 < -19'sd131071 ? -19'sd131071 : e228_r0 > 18'sd131071 ? 18'sd131071 : e228_r0;  // 53
  wire signed [34:0] e230 = 35'(mul_p1);  // 77
  wire signed [34:0] e231 = e230 + 18'sd65536;  // 77
  wire signed [17:0] e232 = e231 >>> 17;  // 77
  wire signed [17:0] e233 = 18'(e232);  // 77
  wire signed [17:0] e234 = i_matte_r7[0] ? i_base0_r7 : e233;  // 77
  wire signed [34:0] e235 = 35'(mul_p2);  // 77
  wire signed [34:0] e236 = e235 + 18'sd65536;  // 77
  wire signed [17:0] e237 = e236 >>> 17;  // 77
  wire signed [17:0] e238 = 18'(e237);  // 77
  wire signed [17:0] e239 = i_matte_r7[0] ? i_base1_r7 : e238;  // 77
  wire signed [34:0] e240 = 35'(mul_p3);  // 77
  wire signed [34:0] e241 = e240 + 18'sd65536;  // 77
  wire signed [17:0] e242 = e241 >>> 17;  // 77
  wire signed [17:0] e243 = 18'(e242);  // 77
  wire signed [17:0] e244 = i_matte_r7[0] ? i_base2_r7 : e243;  // 77
  wire signed [1:0] e245 = i_two_r0 | i_matte_r0;  // 0
  wire signed [34:0] e246 = 35'(mul_p2);  // 83
  wire signed [34:0] e247 = 35'(mul_p3);  // 83
  wire signed [34:0] e248 = 35'(mul_p4);  // 83
  wire signed [35:0] e249 = e246 <<< 1;  // 83
  wire signed [35:0] e250 = e245_r8[0] ? e249 : e246;  // 83
  wire signed [35:0] e251 = e250 + 18'sd65536;  // 83
  wire signed [18:0] e252 = e251 >>> 17;  // 83
  wire signed [17:0] e253 = e252_r0 < 1'sd0 ? 1'sd0 : e252_r0 > 18'sd131071 ? 18'sd131071 : e252_r0;  // 84
  wire signed [35:0] e254 = e247 <<< 1;  // 83
  wire signed [35:0] e255 = e245_r8[0] ? e254 : e247;  // 83
  wire signed [35:0] e256 = e255 + 18'sd65536;  // 83
  wire signed [18:0] e257 = e256 >>> 17;  // 83
  wire signed [17:0] e258 = e257_r0 < 1'sd0 ? 1'sd0 : e257_r0 > 18'sd131071 ? 18'sd131071 : e257_r0;  // 84
  wire signed [35:0] e259 = e248 <<< 1;  // 83
  wire signed [35:0] e260 = e245_r8[0] ? e259 : e248;  // 83
  wire signed [35:0] e261 = e260 + 18'sd65536;  // 83
  wire signed [18:0] e262 = e261 >>> 17;  // 83
  wire signed [17:0] e263 = e262_r0 < 1'sd0 ? 1'sd0 : e262_r0 > 18'sd131071 ? 18'sd131071 : e262_r0;  // 84
  wire signed [17:0] e264 = i_matte_r3[0] ? e74_r1 : e105;  // 37
  wire signed [17:0] e265 = i_matte_r3[0] ? e83_r1 : e110;  // 37
  wire signed [17:0] e266 = i_matte_r3[0] ? e92_r1 : e115;  // 37
  wire signed [34:0] e267 = 35'(mul_p2);  // 41
  wire signed [34:0] e268 = 35'(mul_p3);  // 41
  wire signed [35:0] e269 = e267 + e268;  // 41
  wire signed [34:0] e270 = 35'(mul_p4);  // 42
  wire signed [36:0] e271 = e269_r0 + e270;  // 42
  wire signed [36:0] e272 = e271_r0 + 18'sd65536;  // 43
  wire signed [19:0] e273 = e272 >>> 17;  // 43
  wire signed [17:0] e274 = e273_r0 < -19'sd131071 ? -19'sd131071 : e273_r0 > 18'sd131071 ? 18'sd131071 : e273_r0;  // 44
  wire signed [34:0] e275 = 35'(mul_p4);  // 41
  wire signed [34:0] e276 = 35'(mul_p1);  // 42
  wire signed [35:0] e277 = e275_r0 + e276;  // 42
  wire signed [34:0] e278 = 35'(mul_p0);  // 43
  wire signed [36:0] e279 = e277_r0 + e278;  // 43
  wire signed [36:0] e280 = e279_r0 + 18'sd65536;  // 44
  wire signed [19:0] e281 = e280 >>> 17;  // 44
  wire signed [17:0] e282 = e281_r0 < -19'sd131071 ? -19'sd131071 : e281_r0 > 18'sd131071 ? 18'sd131071 : e281_r0;  // 45
  wire signed [34:0] e283 = 35'(mul_p2);  // 42
  wire signed [34:0] e284 = 35'(mul_p3);  // 42
  wire signed [35:0] e285 = e283 + e284;  // 42
  wire signed [34:0] e286 = 35'(mul_p1);  // 43
  wire signed [36:0] e287 = e285_r0 + e286;  // 43
  wire signed [36:0] e288 = e287_r0 + 18'sd65536;  // 44
  wire signed [19:0] e289 = e288 >>> 17;  // 44
  wire signed [17:0] e290 = e289_r0 < -19'sd131071 ? -19'sd131071 : e289_r0 > 18'sd131071 ? 18'sd131071 : e289_r0;  // 45
  wire signed [1:0] e291 = e116_r0 | i_matte_r3;  // 38
  wire signed [28:0] e292 = 29'(mul_p4);  // 47
  wire signed [28:0] e293 = 29'(mul_p2);  // 48
  wire signed [29:0] e294 = e292_r0 + e293;  // 48
  wire signed [28:0] e295 = 29'(mul_p3);  // 48
  wire signed [30:0] e296 = e294_r0 + e295_r0;  // 49
  wire signed [1:0] e297 = $signed({1'b0, e296_r0 > 1'sd0});  // 50
  wire signed [1:0] e298 = e291_r1 & e297;  // 50

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e1_r0 <= e1;
      e3_r0 <= e3;
      e11_r0 <= e11;
      e15_r0 <= e15;
      e37_r0 <= e37;
      e38_r0 <= e38;
      e60_r0 <= e60;
      e97_r0 <= e97;
      e131_r0 <= e131; e131_r1 <= e131_r0; e131_r2 <= e131_r1; e131_r3 <= e131_r2; e131_r4 <= e131_r3;
      e132_r0 <= e132; e132_r1 <= e132_r0; e132_r2 <= e132_r1; e132_r3 <= e132_r2; e132_r4 <= e132_r3;
      e136_r0 <= e136;
      e178_r0 <= e178;
      e212_r0 <= e212; e212_r1 <= e212_r0; e212_r2 <= e212_r1; e212_r3 <= e212_r2; e212_r4 <= e212_r3;
      e216_r0 <= e216;
      e218_r0 <= e218; e218_r1 <= e218_r0; e218_r2 <= e218_r1; e218_r3 <= e218_r2; e218_r4 <= e218_r3;
      e222_r0 <= e222;
      e224_r0 <= e224; e224_r1 <= e224_r0; e224_r2 <= e224_r1; e224_r3 <= e224_r2; e224_r4 <= e224_r3;
      e245_r0 <= e245; e245_r1 <= e245_r0; e245_r2 <= e245_r1; e245_r3 <= e245_r2; e245_r4 <= e245_r3; e245_r5 <= e245_r4; e245_r6 <= e245_r5; e245_r7 <= e245_r6; e245_r8 <= e245_r7;
      e298_r0 <= e298; e298_r1 <= e298_r0; e298_r2 <= e298_r1; e298_r3 <= e298_r2;
    end
    if (ph[1]) begin
      e4_r0 <= e4;
      e5_r0 <= e5;
      e40_r0 <= e40;
      e99_r0 <= e99;
      e125_r0 <= e125;
      e155_r0 <= e155;
      e179_r0 <= e179;
      e181_r0 <= e181;
      e183_r0 <= e183;
      e217_r0 <= e217; e217_r1 <= e217_r0; e217_r2 <= e217_r1;
      e223_r0 <= e223; e223_r1 <= e223_r0; e223_r2 <= e223_r1;
      e227_r0 <= e227;
      e269_r0 <= e269;
      e275_r0 <= e275;
    end
    if (ph[2]) begin
      e6_r0 <= e6;
      e9_r0 <= e9;
      e12_r0 <= e12;
      e16_r0 <= e16;
      e43_r0 <= e43;
      e48_r0 <= e48;
      e59_r0 <= e59;
      e100_r0 <= e100;
      e191_r0 <= e191;
      e198_r0 <= e198;
      e207_r0 <= e207;
      e228_r0 <= e228;
      e271_r0 <= e271;
      e277_r0 <= e277;
      e285_r0 <= e285;
    end
    if (ph[3]) begin
      e8_r0 <= e8;
      e14_r0 <= e14;
      e18_r0 <= e18;
      e50_r0 <= e50;
      e54_r0 <= e54;
      e65_r0 <= e65; e65_r1 <= e65_r0;
      e67_r0 <= e67; e67_r1 <= e67_r0;
      e69_r0 <= e69; e69_r1 <= e69_r0;
      e117_r0 <= e117;
      e202_r0 <= e202;
      e204_r0 <= e204;
      e206_r0 <= e206;
      e210_r0 <= e210;
      e229_r0 <= e229; e229_r1 <= e229_r0; e229_r2 <= e229_r1;
      e252_r0 <= e252;
      e257_r0 <= e257;
      e262_r0 <= e262;
      e273_r0 <= e273;
      e279_r0 <= e279;
      e287_r0 <= e287;
    end
    if (ph[4]) begin
      e19_r0 <= e19;
      e20_r0 <= e20;
      e21_r0 <= e21;
      e23_r0 <= e23;
      e70_r0 <= e70;
      e79_r0 <= e79;
      e88_r0 <= e88;
      e118_r0 <= e118;
      e139_r0 <= e139;
      e163_r0 <= e163; e163_r1 <= e163_r0;
      e164_r0 <= e164;
      e253_r0 <= e253;
      e258_r0 <= e258;
      e263_r0 <= e263;
      e274_r0 <= e274; e274_r1 <= e274_r0; e274_r2 <= e274_r1; e274_r3 <= e274_r2; e274_r4 <= e274_r3;
      e281_r0 <= e281;
      e289_r0 <= e289;
    end
    if (ph[5]) begin
      e25_r0 <= e25;
      e73_r0 <= e73;
      e82_r0 <= e82;
      e91_r0 <= e91;
      e103_r0 <= e103;
      e108_r0 <= e108;
      e113_r0 <= e113;
      e129_r0 <= e129;
      e140_r0 <= e140;
      e151_r0 <= e151;
      e161_r0 <= e161;
      e189_r0 <= e189;
      e282_r0 <= e282; e282_r1 <= e282_r0; e282_r2 <= e282_r1; e282_r3 <= e282_r2;
      e290_r0 <= e290; e290_r1 <= e290_r0; e290_r2 <= e290_r1; e290_r3 <= e290_r2;
    end
    if (ph[6]) begin
      e28_r0 <= e28;
      e74_r0 <= e74; e74_r1 <= e74_r0;
      e83_r0 <= e83; e83_r1 <= e83_r0;
      e92_r0 <= e92; e92_r1 <= e92_r0;
      e104_r0 <= e104;
      e109_r0 <= e109;
      e114_r0 <= e114;
      e145_r0 <= e145;
      e146_r0 <= e146;
      e166_r0 <= e166;
    end
    if (ph[7]) begin
      e30_r0 <= e30; e30_r1 <= e30_r0;
      e32_r0 <= e32; e32_r1 <= e32_r0;
      e34_r0 <= e34; e34_r1 <= e34_r0;
      e52_r0 <= e52;
      e116_r0 <= e116;
      e121_r0 <= e121;
      e130_r0 <= e130; e130_r1 <= e130_r0; e130_r2 <= e130_r1; e130_r3 <= e130_r2;
      e153_r0 <= e153;
      e157_r0 <= e157;
      e169_r0 <= e169; e169_r1 <= e169_r0;
      e171_r0 <= e171; e171_r1 <= e171_r0;
      e173_r0 <= e173; e173_r1 <= e173_r0;
      e234_r0 <= e234;
      e239_r0 <= e239;
      e244_r0 <= e244;
      e264_r0 <= e264;
      e265_r0 <= e265;
      e266_r0 <= e266;
      e292_r0 <= e292;
    end
    if (ph[8]) begin
      e174_r0 <= e174;
      e196_r0 <= e196;
      e291_r0 <= e291; e291_r1 <= e291_r0;
      e294_r0 <= e294;
      e295_r0 <= e295;
    end
    if (ph[9]) begin
      i_w0_r0 <= i_w0;
      i_w1_r0 <= i_w1;
      i_x0_r0 <= i_x0; i_x0_r1 <= i_x0_r0; i_x0_r2 <= i_x0_r1; i_x0_r3 <= i_x0_r2;
      i_x1_r0 <= i_x1; i_x1_r1 <= i_x1_r0; i_x1_r2 <= i_x1_r1; i_x1_r3 <= i_x1_r2;
      i_x2_r0 <= i_x2; i_x2_r1 <= i_x2_r0; i_x2_r2 <= i_x2_r1; i_x2_r3 <= i_x2_r2;
      i_y0_r0 <= i_y0; i_y0_r1 <= i_y0_r0; i_y0_r2 <= i_y0_r1; i_y0_r3 <= i_y0_r2;
      i_y1_r0 <= i_y1; i_y1_r1 <= i_y1_r0; i_y1_r2 <= i_y1_r1; i_y1_r3 <= i_y1_r2;
      i_y2_r0 <= i_y2; i_y2_r1 <= i_y2_r0; i_y2_r2 <= i_y2_r1; i_y2_r3 <= i_y2_r2;
      i_n0_r0 <= i_n0; i_n0_r1 <= i_n0_r0; i_n0_r2 <= i_n0_r1; i_n0_r3 <= i_n0_r2;
      i_n1_r0 <= i_n1; i_n1_r1 <= i_n1_r0; i_n1_r2 <= i_n1_r1; i_n1_r3 <= i_n1_r2; i_n1_r4 <= i_n1_r3;
      i_n2_r0 <= i_n2; i_n2_r1 <= i_n2_r0; i_n2_r2 <= i_n2_r1; i_n2_r3 <= i_n2_r2; i_n2_r4 <= i_n2_r3;
      i_ng0_r0 <= i_ng0; i_ng0_r1 <= i_ng0_r0; i_ng0_r2 <= i_ng0_r1; i_ng0_r3 <= i_ng0_r2; i_ng0_r4 <= i_ng0_r3;
      i_ng1_r0 <= i_ng1; i_ng1_r1 <= i_ng1_r0; i_ng1_r2 <= i_ng1_r1; i_ng1_r3 <= i_ng1_r2; i_ng1_r4 <= i_ng1_r3;
      i_ng2_r0 <= i_ng2; i_ng2_r1 <= i_ng2_r0; i_ng2_r2 <= i_ng2_r1; i_ng2_r3 <= i_ng2_r2; i_ng2_r4 <= i_ng2_r3;
      i_wo0_r0 <= i_wo0; i_wo0_r1 <= i_wo0_r0; i_wo0_r2 <= i_wo0_r1; i_wo0_r3 <= i_wo0_r2;
      i_wo1_r0 <= i_wo1; i_wo1_r1 <= i_wo1_r0; i_wo1_r2 <= i_wo1_r1; i_wo1_r3 <= i_wo1_r2;
      i_wo2_r0 <= i_wo2; i_wo2_r1 <= i_wo2_r0; i_wo2_r2 <= i_wo2_r1; i_wo2_r3 <= i_wo2_r2;
      i_thr0_r0 <= i_thr0; i_thr0_r1 <= i_thr0_r0; i_thr0_r2 <= i_thr0_r1; i_thr0_r3 <= i_thr0_r2; i_thr0_r4 <= i_thr0_r3; i_thr0_r5 <= i_thr0_r4; i_thr0_r6 <= i_thr0_r5; i_thr0_r7 <= i_thr0_r6; i_thr0_r8 <= i_thr0_r7;
      i_thr1_r0 <= i_thr1; i_thr1_r1 <= i_thr1_r0; i_thr1_r2 <= i_thr1_r1; i_thr1_r3 <= i_thr1_r2; i_thr1_r4 <= i_thr1_r3; i_thr1_r5 <= i_thr1_r4; i_thr1_r6 <= i_thr1_r5; i_thr1_r7 <= i_thr1_r6; i_thr1_r8 <= i_thr1_r7;
      i_thr2_r0 <= i_thr2; i_thr2_r1 <= i_thr2_r0; i_thr2_r2 <= i_thr2_r1; i_thr2_r3 <= i_thr2_r2; i_thr2_r4 <= i_thr2_r3; i_thr2_r5 <= i_thr2_r4; i_thr2_r6 <= i_thr2_r5; i_thr2_r7 <= i_thr2_r6; i_thr2_r8 <= i_thr2_r7;
      i_base0_r0 <= i_base0; i_base0_r1 <= i_base0_r0; i_base0_r2 <= i_base0_r1; i_base0_r3 <= i_base0_r2; i_base0_r4 <= i_base0_r3; i_base0_r5 <= i_base0_r4; i_base0_r6 <= i_base0_r5; i_base0_r7 <= i_base0_r6;
      i_base1_r0 <= i_base1; i_base1_r1 <= i_base1_r0; i_base1_r2 <= i_base1_r1; i_base1_r3 <= i_base1_r2; i_base1_r4 <= i_base1_r3; i_base1_r5 <= i_base1_r4; i_base1_r6 <= i_base1_r5; i_base1_r7 <= i_base1_r6;
      i_base2_r0 <= i_base2; i_base2_r1 <= i_base2_r0; i_base2_r2 <= i_base2_r1; i_base2_r3 <= i_base2_r2; i_base2_r4 <= i_base2_r3; i_base2_r5 <= i_base2_r4; i_base2_r6 <= i_base2_r5; i_base2_r7 <= i_base2_r6;
      i_f00_r0 <= i_f00; i_f00_r1 <= i_f00_r0; i_f00_r2 <= i_f00_r1; i_f00_r3 <= i_f00_r2; i_f00_r4 <= i_f00_r3; i_f00_r5 <= i_f00_r4;
      i_f01_r0 <= i_f01; i_f01_r1 <= i_f01_r0; i_f01_r2 <= i_f01_r1; i_f01_r3 <= i_f01_r2; i_f01_r4 <= i_f01_r3; i_f01_r5 <= i_f01_r4;
      i_f02_r0 <= i_f02; i_f02_r1 <= i_f02_r0; i_f02_r2 <= i_f02_r1; i_f02_r3 <= i_f02_r2; i_f02_r4 <= i_f02_r3; i_f02_r5 <= i_f02_r4;
      i_a2_r0 <= i_a2;
      i_two_r0 <= i_two;
      i_matte_r0 <= i_matte; i_matte_r1 <= i_matte_r0; i_matte_r2 <= i_matte_r1; i_matte_r3 <= i_matte_r2; i_matte_r4 <= i_matte_r3; i_matte_r5 <= i_matte_r4; i_matte_r6 <= i_matte_r5; i_matte_r7 <= i_matte_r6;
      e95_r0 <= e95;
      e96_r0 <= e96;
      e177_r0 <= e177;
      e215_r0 <= e215;
      e221_r0 <= e221;
      e296_r0 <= e296;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      0: begin mul_a0 <= 25'(i_n1_r4); mul_b0 <= 18'(e266_r0); end
      1: begin mul_a0 <= 25'(e60_r0); mul_b0 <= 18'(e30_r1); end
      2: begin mul_a0 <= 25'(e92_r0); mul_b0 <= 18'(e100); end
      4: begin mul_a0 <= 25'(e118); mul_b0 <= 18'(e118); end
      5: begin mul_a0 <= 25'(e163_r1); mul_b0 <= 18'(e164_r0); end
      6: begin mul_a0 <= 25'(i_wo0_r2); mul_b0 <= 18'(e74); end
      7: begin mul_a0 <= 25'(e30); mul_b0 <= 18'(e30); end
      8: begin mul_a0 <= 25'(e121_r0); mul_b0 <= 18'(e121_r0); end
      9: begin mul_a0 <= 25'(e196_r0); mul_b0 <= 18'(e130_r3); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(i_n2_r4); mul_b1 <= 18'(e266_r0); end
      1: begin mul_a1 <= 25'(e60_r0); mul_b1 <= 18'(e32_r1); end
      2: begin mul_a1 <= 25'(e125_r0); mul_b1 <= 18'(e118_r0); end
      4: begin mul_a1 <= 25'(e211); mul_b1 <= 18'(e217_r2); end
      5: begin mul_a1 <= 25'(e190); mul_b1 <= 18'(e191_r0); end
      6: begin mul_a1 <= 25'(i_wo1_r2); mul_b1 <= 18'(e83); end
      7: begin mul_a1 <= 25'(e32); mul_b1 <= 18'(e32); end
      8: begin mul_a1 <= 25'(e224_r4); mul_b1 <= 18'(e129_r0); end
      9: begin mul_a1 <= 25'(i_y1_r3); mul_b1 <= 18'(e265_r0); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a2 <= 25'(e234_r0); mul_b2 <= 18'(i_thr0_r8); end
      1: begin mul_a2 <= 25'(e60_r0); mul_b2 <= 18'(e34_r1); end
      2: begin mul_a2 <= 25'(e74_r0); mul_b2 <= 18'(e100); end
      4: begin mul_a2 <= 25'(e211); mul_b2 <= 18'(e223_r2); end
      5: begin mul_a2 <= 25'(e282); mul_b2 <= 18'(i_ng1_r4); end
      6: begin mul_a2 <= 25'(i_wo2_r2); mul_b2 <= 18'(e92); end
      7: begin mul_a2 <= 25'(e34); mul_b2 <= 18'(e34); end
      8: begin mul_a2 <= 25'(i_x0_r3); mul_b2 <= 18'(e264_r0); end
      9: begin mul_a2 <= 25'(i_x2_r3); mul_b2 <= 18'(e264_r0); end
      default: begin mul_a2 <= 'x; mul_b2 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a3 <= 25'(e239_r0); mul_b3 <= 18'(i_thr1_r8); end
      1: begin mul_a3 <= 25'(e132_r4); mul_b3 <= 18'(e136_r0); end
      2: begin mul_a3 <= 25'(e83_r0); mul_b3 <= 18'(e100); end
      4: begin mul_a3 <= 25'(e211); mul_b3 <= 18'(e229_r2); end
      5: begin mul_a3 <= 25'(e290); mul_b3 <= 18'(i_ng2_r4); end
      6: begin mul_a3 <= 25'(e212_r4); mul_b3 <= 18'(e129_r0); end
      7: begin mul_a3 <= 25'(e53); mul_b3 <= 18'(e54_r0); end
      8: begin mul_a3 <= 25'(i_y0_r3); mul_b3 <= 18'(e265_r0); end
      9: begin mul_a3 <= 25'(i_y2_r3); mul_b3 <= 18'(e265_r0); end
      default: begin mul_a3 <= 'x; mul_b3 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a4 <= 25'(e244_r0); mul_b4 <= 18'(i_thr2_r8); end
      1: begin mul_a4 <= 25'(e156); mul_b4 <= 18'(e157_r0); end
      4: begin mul_a4 <= 25'(e274); mul_b4 <= 18'(i_ng0_r4); end
      6: begin mul_a4 <= 25'(e218_r4); mul_b4 <= 18'(e129_r0); end
      7: begin mul_a4 <= 25'(e130); mul_b4 <= 18'(e130); end
      8: begin mul_a4 <= 25'(i_x1_r3); mul_b4 <= 18'(e264_r0); end
      9: begin mul_a4 <= 25'(i_n0_r3); mul_b4 <= 18'(e266_r0); end
      default: begin mul_a4 <= 'x; mul_b4 <= 'x; end
    endcase
    case (phn)
      4: root_a0 <= 10'(e50_r0);
      8: root_a0 <= 10'(e153_r0);
      default: root_a0 <= 'x;
    endcase
    case (phn)
      2: recip_a0 <= 10'(e187);
      default: recip_a0 <= 'x;
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[5] && v[8];
    res  <= {tag[8],
             2'(e298_r3),
             18'(e290_r3),
             18'(e282_r3),
             18'(e274_r4),
             18'(e263_r0),
             18'(e258_r0),
             18'(e253_r0)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
