// Written by hdl/gen/shade.py. Change that, not this.
// What a pixel keeps after a frame, and its colour on the screen. q::blend and
// q::tone_cell of pt/shade_q.hpp, bit for bit. The mean has 24 fractional bits; `got` is
// the sum of `paths` new ones, 20.
//
// An event every 8 clocks, 28 clocks from in to out; 2 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_blend #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 192,
    localparam int M_W = TAG_W + 127
  )
  (
    input  wire            aclk, aresetn,
    input  wire signed [12:0] history,      // held still
    input  wire            tone_we,
    input  wire [9:0]     mem_addr,
    input  wire [7:0]     mem_data,
    // {tag, paths:5, n:13, got2:29, got1:29, got0:29, mean2:29, mean1:29, mean0:29}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, rgb2:9, rgb1:9, rgb0:9, n:13, mean2:29, mean1:29, mean0:29}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 8, twice over, and which events are where
  localparam int II = 8, LAST = 3, PLACES = 8;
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
      tag[0] <= s_axis_tdata[192 +: TAG_W];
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
  logic [9:0] tone_a0;
  wire  [7:0] tone_q0;
  ram_2clk #(.W(8), .AW(10)) u_tone (.clk(aclk), .we(tone_we), .waddr(mem_addr[9:0]), .d(mem_data[7:0]),
    .raddr(tone_a0), .q(tone_q0));

  // Every step, and on its right the clock it is there
  logic signed [28:0] i_mean0_r0, i_mean0_r1, i_mean0_r2;
  logic signed [28:0] i_mean1_r0, i_mean1_r1, i_mean1_r2;
  logic signed [28:0] i_mean2_r0, i_mean2_r1, i_mean2_r2;
  logic signed [28:0] i_got0_r0;
  logic signed [28:0] i_got1_r0;
  logic signed [28:0] i_got2_r0;
  logic signed [12:0] i_n_r0;
  logic signed [4:0] i_paths_r0;
  logic signed [12:0] e1_r0;
  logic signed [12:0] e3_r0, e3_r1, e3_r2, e3_r3;
  logic signed [1:0] e4_r0;
  logic signed [12:0] e6_r0;
  logic signed [4:0] e7_r0;
  logic signed [10:0] e15_r0;
  logic signed [24:0] e17_r0;
  logic signed [13:0] e19_r0;
  logic signed [17:0] e24_r0;
  logic signed [32:0] e25_r0;
  logic signed [32:0] e31_r0;
  logic signed [32:0] e33_r0;
  logic signed [24:0] e35_r0;
  logic signed [5:0] e37_r0;
  logic signed [2:0] e40_r0, e40_r1;
  logic signed [2:0] e42_r0, e42_r1;
  logic signed [1:0] e44_r0, e44_r1;
  logic signed [41:0] e45_r0;
  logic signed [40:0] e47_r0;
  logic signed [40:0] e48_r0;
  logic signed [28:0] e49_r0, e49_r1;
  logic signed [32:0] e50_r0;
  logic signed [14:0] e51_r0;
  logic signed [14:0] e54_r0;
  logic signed [32:0] e56_r0;
  logic signed [32:0] e58_r0;
  logic signed [24:0] e60_r0;
  logic signed [41:0] e65_r0;
  logic signed [40:0] e67_r0;
  logic signed [40:0] e68_r0;
  logic signed [28:0] e69_r0, e69_r1;
  logic signed [32:0] e70_r0;
  logic signed [14:0] e71_r0;
  logic signed [14:0] e74_r0;
  logic signed [32:0] e76_r0;
  logic signed [32:0] e78_r0;
  logic signed [24:0] e80_r0;
  logic signed [41:0] e85_r0;
  logic signed [40:0] e87_r0;
  logic signed [40:0] e88_r0;
  logic signed [28:0] e89_r0, e89_r1;
  logic signed [5:0] e90_r0;
  logic signed [1:0] e91_r0;
  logic signed [28:0] e95_r0;
  logic signed [2:0] e96_r0;
  logic signed [1:0] e98_r0;
  logic signed [10:0] e102_r0;
  logic signed [10:0] e103_r0;
  logic signed [8:0] e104_r0;
  logic signed [5:0] e105_r0;
  logic signed [1:0] e106_r0;
  logic signed [28:0] e110_r0;
  logic signed [2:0] e111_r0;
  logic signed [1:0] e113_r0;
  logic signed [10:0] e117_r0;
  logic signed [10:0] e118_r0;
  logic signed [8:0] e119_r0;
  logic signed [5:0] e120_r0;
  logic signed [1:0] e121_r0;
  logic signed [28:0] e125_r0;
  logic signed [2:0] e126_r0;
  logic signed [1:0] e128_r0;
  logic signed [10:0] e132_r0;
  logic signed [10:0] e133_r0;
  logic signed [8:0] e134_r0;
  wire signed [28:0] i_mean0 = s_axis_tdata[0 +: 29];
  wire signed [28:0] i_mean1 = s_axis_tdata[29 +: 29];
  wire signed [28:0] i_mean2 = s_axis_tdata[58 +: 29];
  wire signed [28:0] i_got0 = s_axis_tdata[87 +: 29];
  wire signed [28:0] i_got1 = s_axis_tdata[116 +: 29];
  wire signed [28:0] i_got2 = s_axis_tdata[145 +: 29];
  wire signed [12:0] i_n = s_axis_tdata[174 +: 13];
  wire signed [4:0] i_paths = s_axis_tdata[187 +: 5];
  wire signed [1:0] e0 = $signed({1'b0, i_n_r0 > history});  // 0
  wire signed [12:0] e1 = e0[0] ? history : i_n_r0;  // 0
  wire signed [13:0] e2 = e1_r0 + i_paths_r0;  // 1
  wire signed [12:0] e3 = 13'(e2);  // 1
  wire signed [1:0] e4 = $signed({1'b0, e3 == 1'sd0});  // 1
  wire signed [12:0] e5 = e4_r0[0] ? 2'sd1 : e3_r0;  // 2
  wire signed [12:0] e6 = 13'(e5);  // 2
  wire signed [4:0] e7 = e6[11] ? 11 : e6[10] ? 10 : e6[9] ? 9 : e6[8] ? 8 : e6[7] ? 7 : e6[6] ? 6 : e6[5] ? 5 : e6[4] ? 4 : e6[3] ? 3 : e6[2] ? 2 : e6[1] ? 1 : 0;  // 2
  wire signed [4:0] e8 = 5'sd11 - e7_r0;  // 3
  wire signed [2:0] e9 = $signed({1'b0, 2'(e8 >>> 0)});  // 3
  wire signed [12:0] e10 = e9[1] ? (e9[0] ? e6_r0 <<< 3 : e6_r0 <<< 2) : (e9[0] ? e6_r0 <<< 1 : e6_r0);  // 3
  wire signed [2:0] e11 = $signed({1'b0, 2'(e8 >>> 2)});  // 3
  wire signed [12:0] e12 = e11[1] ? (e11[0] ? e10 <<< 12 : e10 <<< 8) : (e11[0] ? e10 <<< 4 : e10);  // 3
  wire signed [24:0] e13 = e12 <<< 12;  // 3
  wire signed [24:0] e14 = 25'(e13);  // 3
  wire signed [10:0] e15 = $signed({1'b0, 10'(e14 >>> 13)});  // 3
  wire signed [38:0] e16 = $signed({1'b0, recip_q0});  // 7
  wire signed [24:0] e17 = $signed({1'b0, 24'(e16 >>> 14)});  // 7
  wire signed [14:0] e18 = $signed({1'b0, 14'(e16 >>> 0)});  // 7
  wire signed [13:0] e19 = $signed({1'b0, 13'(e14 >>> 0)});  // 3
  wire signed [27:0] e20 = 28'(mul_p0);  // 10
  wire signed [14:0] e21 = e20 >>> 13;  // 10
  wire signed [24:0] e22 = e17_r0 - e21;  // 10
  wire signed [6:0] e23 = e7_r0 + 6'sd24;  // 3
  wire signed [17:0] e24 = $signed({1'b0, 17'(e22 >>> 7)});  // 10
  wire signed [32:0] e25 = i_got0_r0 <<< 4;  // 0
  wire signed [14:0] e26 = i_mean0_r0 >>> 14;  // 0
  wire signed [18:0] e27 = 19'(mul_p0);  // 3
  wire signed [32:0] e28 = e27 <<< 14;  // 3
  wire signed [14:0] e29 = $signed({1'b0, 14'(i_mean0_r0 >>> 0)});  // 0
  wire signed [18:0] e30 = 19'(mul_p1);  // 3
  wire signed [32:0] e31 = e28 + e30;  // 3
  wire signed [32:0] e32 = e25_r0 - e31_r0;  // 4
  wire signed [32:0] e33 = 33'(e32);  // 4
  wire signed [32:0] e34 = e33_r0 + 9'sd128;  // 5
  wire signed [24:0] e35 = e34 >>> 8;  // 5
  wire signed [41:0] e36 = 42'(mul_p0);  // 14
  wire signed [5:0] e37 = e23 - 5'sd15;  // 3
  wire signed [41:0] e38 = e36 <<< 0;  // 14
  wire signed [5:0] e39 = e37_r0 + -2'sd1;  // 4
  wire signed [2:0] e40 = $signed({1'b0, 2'(e39 >>> 0)});  // 4
  wire signed [41:0] e41 = e40_r1[1] ? (e40_r1[0] ? e38 >>> 3 : e38 >>> 2) : (e40_r1[0] ? e38 >>> 1 : e38);  // 14
  wire signed [2:0] e42 = $signed({1'b0, 2'(e39 >>> 2)});  // 4
  wire signed [41:0] e43 = e42_r1[1] ? (e42_r1[0] ? e41 >>> 12 : e41 >>> 8) : (e42_r1[0] ? e41 >>> 4 : e41);  // 14
  wire signed [1:0] e44 = $signed({1'b0, 1'(e39 >>> 4)});  // 4
  wire signed [41:0] e45 = e44_r1[0] ? e43 >>> 16 : e43;  // 14
  wire signed [41:0] e46 = e45_r0 + 2'sd1;  // 15
  wire signed [40:0] e47 = e46 >>> 1;  // 15
  wire signed [40:0] e48 = i_mean0_r2 + e47_r0;  // 16
  wire signed [28:0] e49 = e48_r0 < 1'sd0 ? 1'sd0 : e48_r0 > 29'sd268435455 ? 29'sd268435455 : e48_r0;  // 17
  wire signed [32:0] e50 = i_got1_r0 <<< 4;  // 0
  wire signed [14:0] e51 = i_mean1_r0 >>> 14;  // 0
  wire signed [18:0] e52 = 19'(mul_p0);  // 4
  wire signed [32:0] e53 = e52 <<< 14;  // 4
  wire signed [14:0] e54 = $signed({1'b0, 14'(i_mean1_r0 >>> 0)});  // 0
  wire signed [18:0] e55 = 19'(mul_p1);  // 4
  wire signed [32:0] e56 = e53 + e55;  // 4
  wire signed [32:0] e57 = e50_r0 - e56_r0;  // 5
  wire signed [32:0] e58 = 33'(e57);  // 5
  wire signed [32:0] e59 = e58_r0 + 9'sd128;  // 6
  wire signed [24:0] e60 = e59 >>> 8;  // 6
  wire signed [41:0] e61 = 42'(mul_p1);  // 14
  wire signed [41:0] e62 = e61 <<< 0;  // 14
  wire signed [41:0] e63 = e40_r1[1] ? (e40_r1[0] ? e62 >>> 3 : e62 >>> 2) : (e40_r1[0] ? e62 >>> 1 : e62);  // 14
  wire signed [41:0] e64 = e42_r1[1] ? (e42_r1[0] ? e63 >>> 12 : e63 >>> 8) : (e42_r1[0] ? e63 >>> 4 : e63);  // 14
  wire signed [41:0] e65 = e44_r1[0] ? e64 >>> 16 : e64;  // 14
  wire signed [41:0] e66 = e65_r0 + 2'sd1;  // 15
  wire signed [40:0] e67 = e66 >>> 1;  // 15
  wire signed [40:0] e68 = i_mean1_r2 + e67_r0;  // 16
  wire signed [28:0] e69 = e68_r0 < 1'sd0 ? 1'sd0 : e68_r0 > 29'sd268435455 ? 29'sd268435455 : e68_r0;  // 17
  wire signed [32:0] e70 = i_got2_r0 <<< 4;  // 0
  wire signed [14:0] e71 = i_mean2_r0 >>> 14;  // 0
  wire signed [18:0] e72 = 19'(mul_p0);  // 5
  wire signed [32:0] e73 = e72 <<< 14;  // 5
  wire signed [14:0] e74 = $signed({1'b0, 14'(i_mean2_r0 >>> 0)});  // 0
  wire signed [18:0] e75 = 19'(mul_p1);  // 5
  wire signed [32:0] e76 = e73 + e75;  // 5
  wire signed [32:0] e77 = e70_r0 - e76_r0;  // 6
  wire signed [32:0] e78 = 33'(e77);  // 6
  wire signed [32:0] e79 = e78_r0 + 9'sd128;  // 7
  wire signed [24:0] e80 = e79 >>> 8;  // 7
  wire signed [41:0] e81 = 42'(mul_p0);  // 15
  wire signed [41:0] e82 = e81 <<< 0;  // 15
  wire signed [41:0] e83 = e40_r1[1] ? (e40_r1[0] ? e82 >>> 3 : e82 >>> 2) : (e40_r1[0] ? e82 >>> 1 : e82);  // 15
  wire signed [41:0] e84 = e42_r1[1] ? (e42_r1[0] ? e83 >>> 12 : e83 >>> 8) : (e42_r1[0] ? e83 >>> 4 : e83);  // 15
  wire signed [41:0] e85 = e44_r1[0] ? e84 >>> 16 : e84;  // 15
  wire signed [41:0] e86 = e85_r0 + 2'sd1;  // 16
  wire signed [40:0] e87 = e86 >>> 1;  // 16
  wire signed [40:0] e88 = i_mean2_r2 + e87_r0;  // 17
  wire signed [28:0] e89 = e88_r0 < 1'sd0 ? 1'sd0 : e88_r0 > 29'sd268435455 ? 29'sd268435455 : e88_r0;  // 18
  wire signed [5:0] e90 = e49_r0[27] ? 27 : e49_r0[26] ? 26 : e49_r0[25] ? 25 : e49_r0[24] ? 24 : e49_r0[23] ? 23 : e49_r0[22] ? 22 : e49_r0[21] ? 21 : e49_r0[20] ? 20 : e49_r0[19] ? 19 : e49_r0[18] ? 18 : e49_r0[17] ? 17 : e49_r0[16] ? 16 : e49_r0[15] ? 15 : e49_r0[14] ? 14 : e49_r0[13] ? 13 : 12;  // 18
  wire signed [1:0] e91 = $signed({1'b0, e90 < 5'sd13});  // 18
  wire signed [5:0] e92 = e91_r0[0] ? 5'sd13 : e90_r0;  // 19
  wire signed [5:0] e93 = e92 - 4'sd6;  // 19
  wire signed [2:0] e94 = $signed({1'b0, 2'(e93 >>> 0)});  // 19
  wire signed [28:0] e95 = e94[1] ? (e94[0] ? e49_r0 >>> 3 : e49_r0 >>> 2) : (e94[0] ? e49_r0 >>> 1 : e49_r0);  // 19
  wire signed [2:0] e96 = $signed({1'b0, 2'(e93 >>> 2)});  // 19
  wire signed [28:0] e97 = e96_r0[1] ? (e96_r0[0] ? e95_r0 >>> 12 : e95_r0 >>> 8) : (e96_r0[0] ? e95_r0 >>> 4 : e95_r0);  // 20
  wire signed [1:0] e98 = $signed({1'b0, 1'(e93 >>> 4)});  // 19
  wire signed [28:0] e99 = e98_r0[0] ? e97 >>> 16 : e97;  // 20
  wire signed [6:0] e100 = $signed({1'b0, 6'(e99 >>> 0)});  // 20
  wire signed [4:0] e101 = e90_r0 - 5'sd12;  // 19
  wire signed [10:0] e102 = e101 <<< 6;  // 19
  wire signed [10:0] e103 = e102_r0 + e100;  // 20
  wire signed [8:0] e104 = $signed({1'b0, tone_q0});  // 24
  wire signed [5:0] e105 = e69_r0[27] ? 27 : e69_r0[26] ? 26 : e69_r0[25] ? 25 : e69_r0[24] ? 24 : e69_r0[23] ? 23 : e69_r0[22] ? 22 : e69_r0[21] ? 21 : e69_r0[20] ? 20 : e69_r0[19] ? 19 : e69_r0[18] ? 18 : e69_r0[17] ? 17 : e69_r0[16] ? 16 : e69_r0[15] ? 15 : e69_r0[14] ? 14 : e69_r0[13] ? 13 : 12;  // 18
  wire signed [1:0] e106 = $signed({1'b0, e105 < 5'sd13});  // 18
  wire signed [5:0] e107 = e106_r0[0] ? 5'sd13 : e105_r0;  // 19
  wire signed [5:0] e108 = e107 - 4'sd6;  // 19
  wire signed [2:0] e109 = $signed({1'b0, 2'(e108 >>> 0)});  // 19
  wire signed [28:0] e110 = e109[1] ? (e109[0] ? e69_r0 >>> 3 : e69_r0 >>> 2) : (e109[0] ? e69_r0 >>> 1 : e69_r0);  // 19
  wire signed [2:0] e111 = $signed({1'b0, 2'(e108 >>> 2)});  // 19
  wire signed [28:0] e112 = e111_r0[1] ? (e111_r0[0] ? e110_r0 >>> 12 : e110_r0 >>> 8) : (e111_r0[0] ? e110_r0 >>> 4 : e110_r0);  // 20
  wire signed [1:0] e113 = $signed({1'b0, 1'(e108 >>> 4)});  // 19
  wire signed [28:0] e114 = e113_r0[0] ? e112 >>> 16 : e112;  // 20
  wire signed [6:0] e115 = $signed({1'b0, 6'(e114 >>> 0)});  // 20
  wire signed [4:0] e116 = e105_r0 - 5'sd12;  // 19
  wire signed [10:0] e117 = e116 <<< 6;  // 19
  wire signed [10:0] e118 = e117_r0 + e115;  // 20
  wire signed [8:0] e119 = $signed({1'b0, tone_q0});  // 25
  wire signed [5:0] e120 = e89_r0[27] ? 27 : e89_r0[26] ? 26 : e89_r0[25] ? 25 : e89_r0[24] ? 24 : e89_r0[23] ? 23 : e89_r0[22] ? 22 : e89_r0[21] ? 21 : e89_r0[20] ? 20 : e89_r0[19] ? 19 : e89_r0[18] ? 18 : e89_r0[17] ? 17 : e89_r0[16] ? 16 : e89_r0[15] ? 15 : e89_r0[14] ? 14 : e89_r0[13] ? 13 : 12;  // 19
  wire signed [1:0] e121 = $signed({1'b0, e120 < 5'sd13});  // 19
  wire signed [5:0] e122 = e121_r0[0] ? 5'sd13 : e120_r0;  // 20
  wire signed [5:0] e123 = e122 - 4'sd6;  // 20
  wire signed [2:0] e124 = $signed({1'b0, 2'(e123 >>> 0)});  // 20
  wire signed [28:0] e125 = e124[1] ? (e124[0] ? e89_r0 >>> 3 : e89_r0 >>> 2) : (e124[0] ? e89_r0 >>> 1 : e89_r0);  // 20
  wire signed [2:0] e126 = $signed({1'b0, 2'(e123 >>> 2)});  // 20
  wire signed [28:0] e127 = e126_r0[1] ? (e126_r0[0] ? e125_r0 >>> 12 : e125_r0 >>> 8) : (e126_r0[0] ? e125_r0 >>> 4 : e125_r0);  // 21
  wire signed [1:0] e128 = $signed({1'b0, 1'(e123 >>> 4)});  // 20
  wire signed [28:0] e129 = e128_r0[0] ? e127 >>> 16 : e127;  // 21
  wire signed [6:0] e130 = $signed({1'b0, 6'(e129 >>> 0)});  // 21
  wire signed [4:0] e131 = e120_r0 - 5'sd12;  // 20
  wire signed [10:0] e132 = e131 <<< 6;  // 20
  wire signed [10:0] e133 = e132_r0 + e130;  // 21
  wire signed [8:0] e134 = $signed({1'b0, tone_q0});  // 26

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e1_r0 <= e1;
      e25_r0 <= e25;
      e48_r0 <= e48;
      e50_r0 <= e50;
      e51_r0 <= e51;
      e54_r0 <= e54;
      e68_r0 <= e68;
      e70_r0 <= e70;
      e71_r0 <= e71;
      e74_r0 <= e74;
      e87_r0 <= e87;
      e104_r0 <= e104;
    end
    if (ph[1]) begin
      e3_r0 <= e3; e3_r1 <= e3_r0; e3_r2 <= e3_r1; e3_r3 <= e3_r2;
      e4_r0 <= e4;
      e49_r0 <= e49; e49_r1 <= e49_r0;
      e69_r0 <= e69; e69_r1 <= e69_r0;
      e88_r0 <= e88;
      e119_r0 <= e119;
    end
    if (ph[2]) begin
      e6_r0 <= e6;
      e7_r0 <= e7;
      e24_r0 <= e24;
      e89_r0 <= e89; e89_r1 <= e89_r0;
      e90_r0 <= e90;
      e91_r0 <= e91;
      e105_r0 <= e105;
      e106_r0 <= e106;
      e134_r0 <= e134;
    end
    if (ph[3]) begin
      e15_r0 <= e15;
      e19_r0 <= e19;
      e31_r0 <= e31;
      e37_r0 <= e37;
      e95_r0 <= e95;
      e96_r0 <= e96;
      e98_r0 <= e98;
      e102_r0 <= e102;
      e110_r0 <= e110;
      e111_r0 <= e111;
      e113_r0 <= e113;
      e117_r0 <= e117;
      e120_r0 <= e120;
      e121_r0 <= e121;
    end
    if (ph[4]) begin
      e33_r0 <= e33;
      e40_r0 <= e40; e40_r1 <= e40_r0;
      e42_r0 <= e42; e42_r1 <= e42_r0;
      e44_r0 <= e44; e44_r1 <= e44_r0;
      e56_r0 <= e56;
      e103_r0 <= e103;
      e118_r0 <= e118;
      e125_r0 <= e125;
      e126_r0 <= e126;
      e128_r0 <= e128;
      e132_r0 <= e132;
    end
    if (ph[5]) begin
      e35_r0 <= e35;
      e58_r0 <= e58;
      e76_r0 <= e76;
      e133_r0 <= e133;
    end
    if (ph[6]) begin
      e45_r0 <= e45;
      e60_r0 <= e60;
      e65_r0 <= e65;
      e78_r0 <= e78;
    end
    if (ph[7]) begin
      i_mean0_r0 <= i_mean0; i_mean0_r1 <= i_mean0_r0; i_mean0_r2 <= i_mean0_r1;
      i_mean1_r0 <= i_mean1; i_mean1_r1 <= i_mean1_r0; i_mean1_r2 <= i_mean1_r1;
      i_mean2_r0 <= i_mean2; i_mean2_r1 <= i_mean2_r0; i_mean2_r2 <= i_mean2_r1;
      i_got0_r0 <= i_got0;
      i_got1_r0 <= i_got1;
      i_got2_r0 <= i_got2;
      i_n_r0 <= i_n;
      i_paths_r0 <= i_paths;
      e17_r0 <= e17;
      e47_r0 <= e47;
      e67_r0 <= e67;
      e80_r0 <= e80;
      e85_r0 <= e85;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      4: recip_a0 <= 10'(e15_r0);
      default: recip_a0 <= 'x;
    endcase
    case (phn)
      0: begin mul_a0 <= 25'(e26); mul_b0 <= 18'(i_paths_r0); end
      1: begin mul_a0 <= 25'(e51_r0); mul_b0 <= 18'(i_paths_r0); end
      2: begin mul_a0 <= 25'(e71_r0); mul_b0 <= 18'(i_paths_r0); end
      3: begin mul_a0 <= 25'(e35_r0); mul_b0 <= 18'(e24_r0); end
      4: begin mul_a0 <= 25'(e80_r0); mul_b0 <= 18'(e24_r0); end
      7: begin mul_a0 <= 25'(e18); mul_b0 <= 18'(e19_r0); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(e29); mul_b1 <= 18'(i_paths_r0); end
      1: begin mul_a1 <= 25'(e54_r0); mul_b1 <= 18'(i_paths_r0); end
      2: begin mul_a1 <= 25'(e74_r0); mul_b1 <= 18'(i_paths_r0); end
      3: begin mul_a1 <= 25'(e60_r0); mul_b1 <= 18'(e24_r0); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      5: tone_a0 <= 10'(e103_r0);
      6: tone_a0 <= 10'(e118_r0);
      7: tone_a0 <= 10'(e133_r0);
      default: tone_a0 <= 'x;
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[3] && v[3];
    res  <= {tag[3],
             9'(e134_r0),
             9'(e119_r0),
             9'(e104_r0),
             13'(e3_r3),
             29'(e89_r1),
             29'(e69_r1),
             29'(e49_r1)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
