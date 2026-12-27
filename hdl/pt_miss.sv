// Written by hdl/gen/shade.py. Change that, not this.
// A ray that met no triangle: the sky, or the floor through fog. q::miss of
// pt/shade_q.hpp, bit for bit. Without `live` the path ends and only L counts.
// alpha has 18 fractional bits.
//
// An event every 5 clocks, 51 clocks from in to out; 7 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_miss #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 284,
    localparam int M_W = TAG_W + 241
  )
  (
    input  wire            aclk, aresetn,
    input  wire signed [23:0] floor_y,      // held still
    input  wire signed [17:0] kx,      // held still
    input  wire signed [32:0] cx,      // held still
    input  wire signed [17:0] kz,      // held still
    input  wire signed [32:0] cz,      // held still
    input  wire signed [24:0] floor_last0,      // held still
    input  wire signed [24:0] floor_last1,      // held still
    input  wire signed [24:0] floor_last2,      // held still
    input  wire            sky_we,
    input  wire            fog_we,
    input  wire            ripple_we,
    input  wire            gloss_we,
    input  wire [13:0]     mem_addr,
    input  wire [35:0]     mem_data,
    // {tag, L2:25, L1:25, L0:25, thr2:18, thr1:18, thr0:18, last:2, flat:2, invd:25, d2:18, d1:18, d0:18, o2:24, o1:24, o0:24}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, a2:19, alpha:19, p2:24, p1:24, p0:24, thr2:18, thr1:18, thr0:18, L2:25, L1:25, L0:25, live:2}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 5, twice over, and which events are where
  localparam int II = 5, LAST = 10, PLACES = 16;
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
      tag[0] <= s_axis_tdata[284 +: TAG_W];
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
  logic signed [24:0] mul_a5;
  logic signed [17:0] mul_b5;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m5;
  logic signed [42:0] mul_p5;
  always_ff @(posedge aclk) begin mul_m5 <= mul_a5 * mul_b5; mul_p5 <= mul_m5; end
  logic signed [24:0] mul_a6;
  logic signed [17:0] mul_b6;
  (* use_dsp = "yes" *) logic signed [42:0] mul_m6;
  logic signed [42:0] mul_p6;
  always_ff @(posedge aclk) begin mul_m6 <= mul_a6 * mul_b6; mul_p6 <= mul_m6; end
  logic [13:0] sky_a0;
  wire  [30:0] sky_q0;
  logic [9:0] fog_a0;
  wire  [17:0] fog_q0;
  logic [9:0] ripple_a0;
  wire  [17:0] ripple_q0;
  logic [9:0] gloss_a0;
  wire  [35:0] gloss_q0;
  ram_2clk #(.W(31), .AW(14)) u_sky (.clk(aclk), .we(sky_we), .waddr(mem_addr[13:0]), .d(mem_data[30:0]),
    .raddr(sky_a0), .q(sky_q0));
  ram_2clk #(.W(18), .AW(10)) u_fog (.clk(aclk), .we(fog_we), .waddr(mem_addr[9:0]), .d(mem_data[17:0]),
    .raddr(fog_a0), .q(fog_q0));
  ram_2clk #(.W(18), .AW(10)) u_ripple (.clk(aclk), .we(ripple_we), .waddr(mem_addr[9:0]), .d(mem_data[17:0]),
    .raddr(ripple_a0), .q(ripple_q0));
  ram_2clk #(.W(36), .AW(10)) u_gloss (.clk(aclk), .we(gloss_we), .waddr(mem_addr[9:0]), .d(mem_data[35:0]),
    .raddr(gloss_a0), .q(gloss_q0));

  // Every step, and on its right the clock it is there
  logic signed [23:0] i_o0_r0, i_o0_r1;
  logic signed [23:0] i_o1_r0;
  logic signed [23:0] i_o2_r0, i_o2_r1;
  logic signed [17:0] i_d0_r0, i_d0_r1;
  logic signed [17:0] i_d1_r0;
  logic signed [17:0] i_d2_r0;
  logic signed [24:0] i_invd_r0;
  logic signed [1:0] i_flat_r0;
  logic signed [1:0] i_last_r0, i_last_r1;
  logic signed [17:0] i_thr0_r0, i_thr0_r1, i_thr0_r2, i_thr0_r3, i_thr0_r4, i_thr0_r5, i_thr0_r6, i_thr0_r7, i_thr0_r8;
  logic signed [17:0] i_thr1_r0, i_thr1_r1, i_thr1_r2, i_thr1_r3, i_thr1_r4, i_thr1_r5, i_thr1_r6, i_thr1_r7, i_thr1_r8;
  logic signed [17:0] i_thr2_r0, i_thr2_r1, i_thr2_r2, i_thr2_r3, i_thr2_r4, i_thr2_r5, i_thr2_r6, i_thr2_r7, i_thr2_r8;
  logic signed [24:0] i_L0_r0, i_L0_r1, i_L0_r2, i_L0_r3, i_L0_r4, i_L0_r5, i_L0_r6, i_L0_r7, i_L0_r8, i_L0_r9;
  logic signed [24:0] i_L1_r0, i_L1_r1, i_L1_r2, i_L1_r3, i_L1_r4, i_L1_r5, i_L1_r6, i_L1_r7, i_L1_r8, i_L1_r9;
  logic signed [24:0] i_L2_r0, i_L2_r1, i_L2_r2, i_L2_r3, i_L2_r4, i_L2_r5, i_L2_r6, i_L2_r7, i_L2_r8, i_L2_r9;
  logic signed [17:0] e2_r0, e2_r1;
  logic signed [17:0] e3_r0, e3_r1;
  logic signed [17:0] e4_r0;
  logic signed [18:0] e5_r0;
  logic signed [18:0] e7_r0;
  logic signed [2:0] e10_r0;
  logic signed [1:0] e12_r0;
  logic signed [24:0] e18_r0;
  logic signed [13:0] e20_r0;
  logic signed [6:0] e24_r0;
  logic signed [2:0] e30_r0, e30_r1;
  logic signed [2:0] e32_r0, e32_r1;
  logic signed [1:0] e34_r0, e34_r1;
  logic signed [41:0] e35_r0;
  logic signed [18:0] e38_r0;
  logic signed [18:0] e39_r0;
  logic signed [41:0] e44_r0;
  logic signed [18:0] e47_r0;
  logic signed [18:0] e48_r0;
  logic signed [1:0] e49_r0, e49_r1, e49_r2, e49_r3;
  logic signed [18:0] e51_r0;
  logic signed [18:0] e53_r0;
  logic signed [1:0] e54_r0, e54_r1, e54_r2, e54_r3;
  logic signed [18:0] e56_r0;
  logic signed [1:0] e57_r0, e57_r1, e57_r2, e57_r3;
  logic signed [18:0] e59_r0;
  logic signed [16:0] e61_r0;
  logic signed [16:0] e64_r0;
  logic signed [7:0] e66_r0;
  logic signed [7:0] e67_r0;
  logic signed [8:0] e68_r0, e68_r1;
  logic signed [8:0] e69_r0, e69_r1, e69_r2;
  logic signed [1:0] e70_r0;
  logic signed [1:0] e71_r0;
  logic signed [7:0] e73_r0;
  logic signed [8:0] e74_r0;
  logic signed [1:0] e78_r0;
  logic signed [7:0] e81_r0;
  logic signed [14:0] e82_r0;
  logic signed [24:0] e90_r0, e90_r1;
  logic signed [24:0] e93_r0, e93_r1;
  logic signed [24:0] e96_r0, e96_r1;
  logic signed [8:0] e97_r0;
  logic signed [1:0] e98_r0;
  logic signed [7:0] e101_r0;
  logic signed [8:0] e102_r0;
  logic signed [1:0] e103_r0;
  logic signed [7:0] e108_r0;
  logic signed [14:0] e109_r0;
  logic signed [14:0] e110_r0;
  logic signed [24:0] e117_r0;
  logic signed [24:0] e120_r0;
  logic signed [24:0] e123_r0;
  logic signed [8:0] e124_r0;
  logic signed [8:0] e126_r0;
  logic signed [1:0] e127_r0;
  logic signed [7:0] e131_r0;
  logic signed [14:0] e132_r0;
  logic signed [14:0] e133_r0;
  logic signed [24:0] e140_r0, e140_r1;
  logic signed [24:0] e143_r0, e143_r1;
  logic signed [24:0] e146_r0, e146_r1;
  logic signed [8:0] e147_r0;
  logic signed [1:0] e148_r0;
  logic signed [7:0] e152_r0;
  logic signed [14:0] e153_r0;
  logic signed [14:0] e154_r0;
  logic signed [24:0] e161_r0;
  logic signed [24:0] e164_r0;
  logic signed [24:0] e167_r0;
  logic signed [24:0] e171_r0;
  logic signed [24:0] e176_r0;
  logic signed [24:0] e178_r0, e178_r1;
  logic signed [24:0] e179_r0;
  logic signed [24:0] e183_r0;
  logic signed [24:0] e185_r0;
  logic signed [24:0] e189_r0;
  logic signed [24:0] e194_r0;
  logic signed [24:0] e196_r0, e196_r1;
  logic signed [24:0] e197_r0;
  logic signed [24:0] e201_r0;
  logic signed [24:0] e203_r0;
  logic signed [24:0] e207_r0;
  logic signed [24:0] e212_r0;
  logic signed [24:0] e214_r0, e214_r1;
  logic signed [24:0] e215_r0;
  logic signed [24:0] e219_r0;
  logic signed [24:0] e221_r0;
  logic signed [34:0] e230_r0;
  logic signed [1:0] e231_r0;
  logic signed [1:0] e233_r0, e233_r1, e233_r2, e233_r3, e233_r4, e233_r5, e233_r6, e233_r7;
  logic signed [22:0] e234_r0;
  logic signed [9:0] e235_r0;
  logic signed [18:0] e236_r0, e236_r1;
  logic signed [10:0] e237_r0;
  logic signed [18:0] e239_r0;
  logic signed [13:0] e240_r0, e240_r1;
  logic signed [18:0] e243_r0;
  logic signed [17:0] e245_r0, e245_r1, e245_r2, e245_r3, e245_r4;
  logic signed [24:0] e250_r0;
  logic signed [24:0] e255_r0;
  logic signed [24:0] e260_r0;
  logic signed [26:0] e263_r0;
  logic signed [27:0] e264_r0;
  logic signed [24:0] e265_r0;
  logic signed [26:0] e268_r0;
  logic signed [27:0] e269_r0;
  logic signed [24:0] e270_r0;
  logic signed [26:0] e273_r0;
  logic signed [27:0] e274_r0;
  logic signed [24:0] e275_r0;
  logic signed [18:0] e276_r0;
  logic signed [17:0] e280_r0, e280_r1, e280_r2, e280_r3, e280_r4, e280_r5, e280_r6;
  logic signed [17:0] e284_r0, e284_r1, e284_r2, e284_r3, e284_r4, e284_r5, e284_r6;
  logic signed [17:0] e288_r0, e288_r1, e288_r2, e288_r3, e288_r4, e288_r5, e288_r6;
  logic signed [26:0] e291_r0, e291_r1, e291_r2, e291_r3, e291_r4;
  logic signed [27:0] e292_r0;
  logic signed [26:0] e296_r0, e296_r1, e296_r2, e296_r3, e296_r4;
  logic signed [27:0] e297_r0;
  logic signed [26:0] e301_r0, e301_r1, e301_r2, e301_r3, e301_r4;
  logic signed [27:0] e302_r0;
  logic signed [1:0] e304_r0;
  logic signed [1:0] e305_r0, e305_r1, e305_r2, e305_r3, e305_r4, e305_r5, e305_r6, e305_r7, e305_r8;
  logic signed [1:0] e306_r0;
  logic signed [1:0] e307_r0, e307_r1, e307_r2, e307_r3, e307_r4, e307_r5, e307_r6, e307_r7, e307_r8;
  logic signed [24:0] e308_r0;
  logic signed [24:0] e309_r0;
  logic signed [24:0] e310_r0;
  logic signed [22:0] e313_r0;
  logic signed [23:0] e315_r0, e315_r1, e315_r2, e315_r3, e315_r4, e315_r5, e315_r6, e315_r7, e315_r8;
  logic signed [22:0] e318_r0;
  logic signed [23:0] e320_r0, e320_r1, e320_r2, e320_r3, e320_r4, e320_r5, e320_r6, e320_r7, e320_r8;
  logic signed [10:0] e323_r0;
  logic signed [41:0] e325_r0;
  logic signed [10:0] e329_r0;
  logic signed [18:0] e331_r0, e331_r1, e331_r2, e331_r3, e331_r4, e331_r5, e331_r6;
  logic signed [18:0] e332_r0, e332_r1, e332_r2, e332_r3, e332_r4, e332_r5, e332_r6;
  wire signed [23:0] i_o0 = s_axis_tdata[0 +: 24];
  wire signed [23:0] i_o1 = s_axis_tdata[24 +: 24];
  wire signed [23:0] i_o2 = s_axis_tdata[48 +: 24];
  wire signed [17:0] i_d0 = s_axis_tdata[72 +: 18];
  wire signed [17:0] i_d1 = s_axis_tdata[90 +: 18];
  wire signed [17:0] i_d2 = s_axis_tdata[108 +: 18];
  wire signed [24:0] i_invd = s_axis_tdata[126 +: 25];
  wire signed [1:0] i_flat = s_axis_tdata[151 +: 2];
  wire signed [1:0] i_last = s_axis_tdata[153 +: 2];
  wire signed [17:0] i_thr0 = s_axis_tdata[155 +: 18];
  wire signed [17:0] i_thr1 = s_axis_tdata[173 +: 18];
  wire signed [17:0] i_thr2 = s_axis_tdata[191 +: 18];
  wire signed [24:0] i_L0 = s_axis_tdata[209 +: 25];
  wire signed [24:0] i_L1 = s_axis_tdata[234 +: 25];
  wire signed [24:0] i_L2 = s_axis_tdata[259 +: 25];
  wire signed [1:0] e0 = $signed({1'b0, i_d1_r0 >= 1'sd0});  // 0
  wire signed [17:0] e1 = e0[0] ? i_d1_r0 : 13'sd2621;  // 0
  wire signed [17:0] e2 = i_d0_r0 < 0 ? -i_d0_r0 : i_d0_r0;  // 0
  wire signed [17:0] e3 = e1 < 0 ? -e1 : e1;  // 0
  wire signed [17:0] e4 = i_d2_r0 < 0 ? -i_d2_r0 : i_d2_r0;  // 0
  wire signed [18:0] e5 = e2_r0 + e3_r0;  // 1
  wire signed [19:0] e6 = e5_r0 + e4_r0;  // 2
  wire signed [18:0] e7 = 19'(e6);  // 2
  wire signed [5:0] e8 = e7_r0[17] ? 17 : e7_r0[16] ? 16 : e7_r0[15] ? 15 : e7_r0[14] ? 14 : e7_r0[13] ? 13 : e7_r0[12] ? 12 : 11;  // 3
  wire signed [3:0] e9 = 6'sd17 - e8;  // 3
  wire signed [2:0] e10 = $signed({1'b0, 2'(e9 >>> 0)});  // 3
  wire signed [18:0] e11 = e10_r0[1] ? (e10_r0[0] ? e7_r0 <<< 3 : e7_r0 <<< 2) : (e10_r0[0] ? e7_r0 <<< 1 : e7_r0);  // 4
  wire signed [1:0] e12 = $signed({1'b0, 1'(e9 >>> 2)});  // 3
  wire signed [18:0] e13 = e12_r0[0] ? e11 <<< 4 : e11;  // 4
  wire signed [24:0] e14 = e13 <<< 6;  // 4
  wire signed [24:0] e15 = 25'(e14);  // 4
  wire signed [10:0] e16 = $signed({1'b0, 10'(e15 >>> 13)});  // 4
  wire signed [38:0] e17 = $signed({1'b0, recip_q0});  // 7
  wire signed [24:0] e18 = $signed({1'b0, 24'(e17 >>> 14)});  // 7
  wire signed [14:0] e19 = $signed({1'b0, 14'(e17 >>> 0)});  // 7
  wire signed [13:0] e20 = $signed({1'b0, 13'(e15 >>> 0)});  // 4
  wire signed [27:0] e21 = 28'(mul_p0);  // 10
  wire signed [14:0] e22 = e21 >>> 13;  // 10
  wire signed [24:0] e23 = e18_r0 - e22;  // 10
  wire signed [6:0] e24 = e8 + 6'sd24;  // 3
  wire signed [24:0] e25 = 25'(e23);  // 10
  wire signed [41:0] e26 = 42'(mul_p1);  // 13
  wire signed [5:0] e27 = e24_r0 - 6'sd17;  // 4
  wire signed [41:0] e28 = e26 <<< 0;  // 13
  wire signed [5:0] e29 = e27 + -2'sd1;  // 4
  wire signed [2:0] e30 = $signed({1'b0, 2'(e29 >>> 0)});  // 4
  wire signed [41:0] e31 = e30_r1[1] ? (e30_r1[0] ? e28 >>> 3 : e28 >>> 2) : (e30_r1[0] ? e28 >>> 1 : e28);  // 13
  wire signed [2:0] e32 = $signed({1'b0, 2'(e29 >>> 2)});  // 4
  wire signed [41:0] e33 = e32_r1[1] ? (e32_r1[0] ? e31 >>> 12 : e31 >>> 8) : (e32_r1[0] ? e31 >>> 4 : e31);  // 13
  wire signed [1:0] e34 = $signed({1'b0, 1'(e29 >>> 4)});  // 4
  wire signed [41:0] e35 = e34_r1[0] ? e33 >>> 16 : e33;  // 13
  wire signed [41:0] e36 = e35_r0 + 2'sd1;  // 14
  wire signed [40:0] e37 = e36 >>> 1;  // 14
  wire signed [18:0] e38 = 19'(e37);  // 14
  wire signed [18:0] e39 = e38_r0 < 1'sd0 ? 1'sd0 : e38_r0 > 19'sd131072 ? 19'sd131072 : e38_r0;  // 15
  wire signed [41:0] e40 = 42'(mul_p0);  // 13
  wire signed [41:0] e41 = e40 <<< 0;  // 13
  wire signed [41:0] e42 = e30_r1[1] ? (e30_r1[0] ? e41 >>> 3 : e41 >>> 2) : (e30_r1[0] ? e41 >>> 1 : e41);  // 13
  wire signed [41:0] e43 = e32_r1[1] ? (e32_r1[0] ? e42 >>> 12 : e42 >>> 8) : (e32_r1[0] ? e42 >>> 4 : e42);  // 13
  wire signed [41:0] e44 = e34_r1[0] ? e43 >>> 16 : e43;  // 13
  wire signed [41:0] e45 = e44_r0 + 2'sd1;  // 14
  wire signed [40:0] e46 = e45 >>> 1;  // 14
  wire signed [18:0] e47 = 19'(e46);  // 14
  wire signed [18:0] e48 = e47_r0 < 1'sd0 ? 1'sd0 : e47_r0 > 19'sd131072 ? 19'sd131072 : e47_r0;  // 15
  wire signed [1:0] e49 = $signed({1'b0, i_d2_r0 < 1'sd0});  // 0
  wire signed [18:0] e50 = 19'sd131072 - e48_r0;  // 16
  wire signed [18:0] e51 = e49_r3[0] ? e50 : e39_r0;  // 16
  wire signed [18:0] e52 = 19'sd131072 - e39_r0;  // 16
  wire signed [18:0] e53 = e49_r3[0] ? e52 : e48_r0;  // 16
  wire signed [1:0] e54 = $signed({1'b0, i_d0_r0 < 1'sd0});  // 0
  wire signed [17:0] e55 = 1'sd0 - e51_r0;  // 17
  wire signed [18:0] e56 = e54_r3[0] ? e55 : e51_r0;  // 17
  wire signed [1:0] e57 = $signed({1'b0, e1 < 1'sd0});  // 0
  wire signed [17:0] e58 = 1'sd0 - e53_r0;  // 17
  wire signed [18:0] e59 = e57_r3[0] ? e58 : e53_r0;  // 17
  wire signed [19:0] e60 = e56_r0 + 19'sd131072;  // 18
  wire signed [16:0] e61 = e60 >>> 3;  // 18
  wire signed [15:0] e62 = e61_r0 - 9'sd128;  // 19
  wire signed [19:0] e63 = e59_r0 + 19'sd131072;  // 18
  wire signed [16:0] e64 = e63 >>> 3;  // 18
  wire signed [15:0] e65 = e64_r0 - 9'sd128;  // 19
  wire signed [7:0] e66 = e62 >>> 8;  // 19
  wire signed [7:0] e67 = e65 >>> 8;  // 19
  wire signed [8:0] e68 = $signed({1'b0, 8'(e62 >>> 0)});  // 19
  wire signed [8:0] e69 = $signed({1'b0, 8'(e65 >>> 0)});  // 19
  wire signed [1:0] e70 = $signed({1'b0, e66 < 1'sd0});  // 19
  wire signed [1:0] e71 = $signed({1'b0, e66 > 8'sd127});  // 19
  wire signed [1:0] e72 = e70_r0 | e71_r0;  // 20
  wire signed [7:0] e73 = e66_r0 < 1'sd0 ? 1'sd0 : e66_r0 > 8'sd127 ? 8'sd127 : e66_r0;  // 20
  wire signed [8:0] e74 = 8'sd127 - e67;  // 19
  wire signed [8:0] e75 = e72[0] ? e74_r0 : e67_r0;  // 20
  wire signed [1:0] e76 = $signed({1'b0, e75 < 1'sd0});  // 20
  wire signed [1:0] e77 = $signed({1'b0, e75 > 8'sd127});  // 20
  wire signed [1:0] e78 = e76 | e77;  // 20
  wire signed [7:0] e79 = e75 < 1'sd0 ? 1'sd0 : e75 > 8'sd127 ? 8'sd127 : e75;  // 20
  wire signed [7:0] e80 = 8'sd127 - e73_r0;  // 21
  wire signed [7:0] e81 = e78_r0[0] ? e80 : e73_r0;  // 21
  wire signed [14:0] e82 = e79 <<< 7;  // 20
  wire signed [14:0] e83 = e82_r0 + e81_r0;  // 22
  wire signed [31:0] e84 = $signed({1'b0, sky_q0});  // 25
  wire signed [9:0] e85 = $signed({1'b0, 9'(e84 >>> 0)});  // 25
  wire signed [4:0] e86 = $signed({1'b0, 4'(e84 >>> 27)});  // 25
  wire signed [2:0] e87 = $signed({1'b0, 2'(e86 >>> 0)});  // 25
  wire signed [12:0] e88 = e87[1] ? (e87[0] ? e85 <<< 3 : e85 <<< 2) : (e87[0] ? e85 <<< 1 : e85);  // 25
  wire signed [2:0] e89 = $signed({1'b0, 2'(e86 >>> 2)});  // 25
  wire signed [24:0] e90 = e89[1] ? (e89[0] ? e88 <<< 12 : e88 <<< 8) : (e89[0] ? e88 <<< 4 : e88);  // 25
  wire signed [9:0] e91 = $signed({1'b0, 9'(e84 >>> 9)});  // 25
  wire signed [12:0] e92 = e87[1] ? (e87[0] ? e91 <<< 3 : e91 <<< 2) : (e87[0] ? e91 <<< 1 : e91);  // 25
  wire signed [24:0] e93 = e89[1] ? (e89[0] ? e92 <<< 12 : e92 <<< 8) : (e89[0] ? e92 <<< 4 : e92);  // 25
  wire signed [9:0] e94 = $signed({1'b0, 9'(e84 >>> 18)});  // 25
  wire signed [12:0] e95 = e87[1] ? (e87[0] ? e94 <<< 3 : e94 <<< 2) : (e87[0] ? e94 <<< 1 : e94);  // 25
  wire signed [24:0] e96 = e89[1] ? (e89[0] ? e95 <<< 12 : e95 <<< 8) : (e89[0] ? e95 <<< 4 : e95);  // 25
  wire signed [8:0] e97 = e66 + 2'sd1;  // 19
  wire signed [1:0] e98 = $signed({1'b0, e97 < 1'sd0});  // 19
  wire signed [1:0] e99 = $signed({1'b0, e97_r0 > 8'sd127});  // 20
  wire signed [1:0] e100 = e98_r0 | e99;  // 20
  wire signed [7:0] e101 = e97_r0 < 1'sd0 ? 1'sd0 : e97_r0 > 8'sd127 ? 8'sd127 : e97_r0;  // 20
  wire signed [8:0] e102 = e100[0] ? e74_r0 : e67_r0;  // 20
  wire signed [1:0] e103 = $signed({1'b0, e102 < 1'sd0});  // 20
  wire signed [1:0] e104 = $signed({1'b0, e102_r0 > 8'sd127});  // 21
  wire signed [1:0] e105 = e103_r0 | e104;  // 21
  wire signed [7:0] e106 = e102_r0 < 1'sd0 ? 1'sd0 : e102_r0 > 8'sd127 ? 8'sd127 : e102_r0;  // 21
  wire signed [7:0] e107 = 8'sd127 - e101_r0;  // 21
  wire signed [7:0] e108 = e105[0] ? e107 : e101_r0;  // 21
  wire signed [14:0] e109 = e106 <<< 7;  // 21
  wire signed [14:0] e110 = e109_r0 + e108_r0;  // 22
  wire signed [31:0] e111 = $signed({1'b0, sky_q0});  // 26
  wire signed [9:0] e112 = $signed({1'b0, 9'(e111 >>> 0)});  // 26
  wire signed [4:0] e113 = $signed({1'b0, 4'(e111 >>> 27)});  // 26
  wire signed [2:0] e114 = $signed({1'b0, 2'(e113 >>> 0)});  // 26
  wire signed [12:0] e115 = e114[1] ? (e114[0] ? e112 <<< 3 : e112 <<< 2) : (e114[0] ? e112 <<< 1 : e112);  // 26
  wire signed [2:0] e116 = $signed({1'b0, 2'(e113 >>> 2)});  // 26
  wire signed [24:0] e117 = e116[1] ? (e116[0] ? e115 <<< 12 : e115 <<< 8) : (e116[0] ? e115 <<< 4 : e115);  // 26
  wire signed [9:0] e118 = $signed({1'b0, 9'(e111 >>> 9)});  // 26
  wire signed [12:0] e119 = e114[1] ? (e114[0] ? e118 <<< 3 : e118 <<< 2) : (e114[0] ? e118 <<< 1 : e118);  // 26
  wire signed [24:0] e120 = e116[1] ? (e116[0] ? e119 <<< 12 : e119 <<< 8) : (e116[0] ? e119 <<< 4 : e119);  // 26
  wire signed [9:0] e121 = $signed({1'b0, 9'(e111 >>> 18)});  // 26
  wire signed [12:0] e122 = e114[1] ? (e114[0] ? e121 <<< 3 : e121 <<< 2) : (e114[0] ? e121 <<< 1 : e121);  // 26
  wire signed [24:0] e123 = e116[1] ? (e116[0] ? e122 <<< 12 : e122 <<< 8) : (e116[0] ? e122 <<< 4 : e122);  // 26
  wire signed [8:0] e124 = e67 + 2'sd1;  // 19
  wire signed [7:0] e125 = 8'sd127 - e124_r0;  // 20
  wire signed [8:0] e126 = e72[0] ? e125 : e124_r0;  // 20
  wire signed [1:0] e127 = $signed({1'b0, e126 < 1'sd0});  // 20
  wire signed [1:0] e128 = $signed({1'b0, e126_r0 > 8'sd127});  // 21
  wire signed [1:0] e129 = e127_r0 | e128;  // 21
  wire signed [7:0] e130 = e126_r0 < 1'sd0 ? 1'sd0 : e126_r0 > 8'sd127 ? 8'sd127 : e126_r0;  // 21
  wire signed [7:0] e131 = e129[0] ? e80 : e73_r0;  // 21
  wire signed [14:0] e132 = e130 <<< 7;  // 21
  wire signed [14:0] e133 = e132_r0 + e131_r0;  // 22
  wire signed [31:0] e134 = $signed({1'b0, sky_q0});  // 27
  wire signed [9:0] e135 = $signed({1'b0, 9'(e134 >>> 0)});  // 27
  wire signed [4:0] e136 = $signed({1'b0, 4'(e134 >>> 27)});  // 27
  wire signed [2:0] e137 = $signed({1'b0, 2'(e136 >>> 0)});  // 27
  wire signed [12:0] e138 = e137[1] ? (e137[0] ? e135 <<< 3 : e135 <<< 2) : (e137[0] ? e135 <<< 1 : e135);  // 27
  wire signed [2:0] e139 = $signed({1'b0, 2'(e136 >>> 2)});  // 27
  wire signed [24:0] e140 = e139[1] ? (e139[0] ? e138 <<< 12 : e138 <<< 8) : (e139[0] ? e138 <<< 4 : e138);  // 27
  wire signed [9:0] e141 = $signed({1'b0, 9'(e134 >>> 9)});  // 27
  wire signed [12:0] e142 = e137[1] ? (e137[0] ? e141 <<< 3 : e141 <<< 2) : (e137[0] ? e141 <<< 1 : e141);  // 27
  wire signed [24:0] e143 = e139[1] ? (e139[0] ? e142 <<< 12 : e142 <<< 8) : (e139[0] ? e142 <<< 4 : e142);  // 27
  wire signed [9:0] e144 = $signed({1'b0, 9'(e134 >>> 18)});  // 27
  wire signed [12:0] e145 = e137[1] ? (e137[0] ? e144 <<< 3 : e144 <<< 2) : (e137[0] ? e144 <<< 1 : e144);  // 27
  wire signed [24:0] e146 = e139[1] ? (e139[0] ? e145 <<< 12 : e145 <<< 8) : (e139[0] ? e145 <<< 4 : e145);  // 27
  wire signed [8:0] e147 = e100[0] ? e125 : e124_r0;  // 20
  wire signed [1:0] e148 = $signed({1'b0, e147 < 1'sd0});  // 20
  wire signed [1:0] e149 = $signed({1'b0, e147_r0 > 8'sd127});  // 21
  wire signed [1:0] e150 = e148_r0 | e149;  // 21
  wire signed [7:0] e151 = e147_r0 < 1'sd0 ? 1'sd0 : e147_r0 > 8'sd127 ? 8'sd127 : e147_r0;  // 21
  wire signed [7:0] e152 = e150[0] ? e107 : e101_r0;  // 21
  wire signed [14:0] e153 = e151 <<< 7;  // 21
  wire signed [14:0] e154 = e153_r0 + e152_r0;  // 22
  wire signed [31:0] e155 = $signed({1'b0, sky_q0});  // 28
  wire signed [9:0] e156 = $signed({1'b0, 9'(e155 >>> 0)});  // 28
  wire signed [4:0] e157 = $signed({1'b0, 4'(e155 >>> 27)});  // 28
  wire signed [2:0] e158 = $signed({1'b0, 2'(e157 >>> 0)});  // 28
  wire signed [12:0] e159 = e158[1] ? (e158[0] ? e156 <<< 3 : e156 <<< 2) : (e158[0] ? e156 <<< 1 : e156);  // 28
  wire signed [2:0] e160 = $signed({1'b0, 2'(e157 >>> 2)});  // 28
  wire signed [24:0] e161 = e160[1] ? (e160[0] ? e159 <<< 12 : e159 <<< 8) : (e160[0] ? e159 <<< 4 : e159);  // 28
  wire signed [9:0] e162 = $signed({1'b0, 9'(e155 >>> 9)});  // 28
  wire signed [12:0] e163 = e158[1] ? (e158[0] ? e162 <<< 3 : e162 <<< 2) : (e158[0] ? e162 <<< 1 : e162);  // 28
  wire signed [24:0] e164 = e160[1] ? (e160[0] ? e163 <<< 12 : e163 <<< 8) : (e160[0] ? e163 <<< 4 : e163);  // 28
  wire signed [9:0] e165 = $signed({1'b0, 9'(e155 >>> 18)});  // 28
  wire signed [12:0] e166 = e158[1] ? (e158[0] ? e165 <<< 3 : e165 <<< 2) : (e158[0] ? e165 <<< 1 : e165);  // 28
  wire signed [24:0] e167 = e160[1] ? (e160[0] ? e166 <<< 12 : e166 <<< 8) : (e160[0] ? e166 <<< 4 : e166);  // 28
  wire signed [24:0] e168 = e117_r0 - e90_r0;  // 27
  wire signed [32:0] e169 = 33'(mul_p1);  // 30
  wire signed [32:0] e170 = e169 + 9'sd128;  // 30
  wire signed [24:0] e171 = e170 >>> 8;  // 30
  wire signed [25:0] e172 = e90_r1 + e171_r0;  // 31
  wire signed [24:0] e173 = e161_r0 - e140_r0;  // 29
  wire signed [32:0] e174 = 33'(mul_p0);  // 32
  wire signed [32:0] e175 = e174 + 9'sd128;  // 32
  wire signed [24:0] e176 = e175 >>> 8;  // 32
  wire signed [25:0] e177 = e140_r1 + e176_r0;  // 33
  wire signed [24:0] e178 = 25'(e172);  // 31
  wire signed [24:0] e179 = 25'(e177);  // 33
  wire signed [24:0] e180 = e179_r0 - e178_r0;  // 34
  wire signed [32:0] e181 = 33'(mul_p4);  // 37
  wire signed [32:0] e182 = e181 + 9'sd128;  // 37
  wire signed [24:0] e183 = e182 >>> 8;  // 37
  wire signed [25:0] e184 = e178_r1 + e183_r0;  // 38
  wire signed [24:0] e185 = 25'(e184);  // 38
  wire signed [24:0] e186 = e120_r0 - e93_r0;  // 27
  wire signed [32:0] e187 = 33'(mul_p2);  // 30
  wire signed [32:0] e188 = e187 + 9'sd128;  // 30
  wire signed [24:0] e189 = e188 >>> 8;  // 30
  wire signed [25:0] e190 = e93_r1 + e189_r0;  // 31
  wire signed [24:0] e191 = e164_r0 - e143_r0;  // 29
  wire signed [32:0] e192 = 33'(mul_p1);  // 32
  wire signed [32:0] e193 = e192 + 9'sd128;  // 32
  wire signed [24:0] e194 = e193 >>> 8;  // 32
  wire signed [25:0] e195 = e143_r1 + e194_r0;  // 33
  wire signed [24:0] e196 = 25'(e190);  // 31
  wire signed [24:0] e197 = 25'(e195);  // 33
  wire signed [24:0] e198 = e197_r0 - e196_r0;  // 34
  wire signed [32:0] e199 = 33'(mul_p5);  // 37
  wire signed [32:0] e200 = e199 + 9'sd128;  // 37
  wire signed [24:0] e201 = e200 >>> 8;  // 37
  wire signed [25:0] e202 = e196_r1 + e201_r0;  // 38
  wire signed [24:0] e203 = 25'(e202);  // 38
  wire signed [24:0] e204 = e123_r0 - e96_r0;  // 27
  wire signed [32:0] e205 = 33'(mul_p3);  // 30
  wire signed [32:0] e206 = e205 + 9'sd128;  // 30
  wire signed [24:0] e207 = e206 >>> 8;  // 30
  wire signed [25:0] e208 = e96_r1 + e207_r0;  // 31
  wire signed [24:0] e209 = e167_r0 - e146_r0;  // 29
  wire signed [32:0] e210 = 33'(mul_p2);  // 32
  wire signed [32:0] e211 = e210 + 9'sd128;  // 32
  wire signed [24:0] e212 = e211 >>> 8;  // 32
  wire signed [25:0] e213 = e146_r1 + e212_r0;  // 33
  wire signed [24:0] e214 = 25'(e208);  // 31
  wire signed [24:0] e215 = 25'(e213);  // 33
  wire signed [24:0] e216 = e215_r0 - e214_r0;  // 34
  wire signed [32:0] e217 = 33'(mul_p6);  // 37
  wire signed [32:0] e218 = e217 + 9'sd128;  // 37
  wire signed [24:0] e219 = e218 >>> 8;  // 37
  wire signed [25:0] e220 = e214_r1 + e219_r0;  // 38
  wire signed [24:0] e221 = 25'(e220);  // 38
  wire signed [24:0] e222 = floor_y - i_o1_r0;  // 0
  wire signed [24:0] e223 = 25'(e222);  // 0
  wire signed [7:0] e224 = i_invd_r0 >>> 17;  // 0
  wire signed [31:0] e225 = 32'(mul_p2);  // 3
  wire signed [48:0] e226 = e225 <<< 17;  // 3
  wire signed [17:0] e227 = $signed({1'b0, 17'(i_invd_r0 >>> 0)});  // 0
  wire signed [41:0] e228 = 42'(mul_p3);  // 3
  wire signed [49:0] e229 = e226 + e228;  // 3
  wire signed [34:0] e230 = e229 >>> 15;  // 3
  wire signed [1:0] e231 = e0 | i_flat_r0;  // 0
  wire signed [1:0] e232 = $signed({1'b0, e230_r0 >= 24'sd4194304});  // 4
  wire signed [1:0] e233 = e231_r0 | e232;  // 4
  wire signed [22:0] e234 = $signed({1'b0, 22'(e230 >>> 0)});  // 3
  wire signed [9:0] e235 = $signed({1'b0, 9'(e234 >>> 13)});  // 3
  wire signed [18:0] e236 = $signed({1'b0, fog_q0});  // 7
  wire signed [10:0] e237 = e235_r0 + 2'sd1;  // 4
  wire signed [18:0] e238 = $signed({1'b0, fog_q0});  // 8
  wire signed [18:0] e239 = e238 - e236_r0;  // 8
  wire signed [13:0] e240 = $signed({1'b0, 13'(e234 >>> 0)});  // 3
  wire signed [31:0] e241 = 32'(mul_p4);  // 13
  wire signed [31:0] e242 = e241 + 14'sd4096;  // 13
  wire signed [18:0] e243 = e242 >>> 13;  // 13
  wire signed [19:0] e244 = e236_r1 + e243_r0;  // 14
  wire signed [17:0] e245 = 18'(e244);  // 14
  wire signed [41:0] e246 = 42'(mul_p1);  // 41
  wire signed [41:0] e247 = e246 + 18'sd65536;  // 41
  wire signed [24:0] e248 = e247 >>> 17;  // 41
  wire signed [24:0] e249 = e233_r7[0] ? e185_r0 : e248;  // 41
  wire signed [24:0] e250 = 25'(e249);  // 41
  wire signed [41:0] e251 = 42'(mul_p2);  // 41
  wire signed [41:0] e252 = e251 + 18'sd65536;  // 41
  wire signed [24:0] e253 = e252 >>> 17;  // 41
  wire signed [24:0] e254 = e233_r7[0] ? e203_r0 : e253;  // 41
  wire signed [24:0] e255 = 25'(e254);  // 41
  wire signed [41:0] e256 = 42'(mul_p3);  // 41
  wire signed [41:0] e257 = e256 + 18'sd65536;  // 41
  wire signed [24:0] e258 = e257 >>> 17;  // 41
  wire signed [24:0] e259 = e233_r7[0] ? e221_r0 : e258;  // 41
  wire signed [24:0] e260 = 25'(e259);  // 41
  wire signed [41:0] e261 = 42'(mul_p4);  // 45
  wire signed [41:0] e262 = e261 + 16'sd16384;  // 45
  wire signed [26:0] e263 = e262 >>> 15;  // 45
  wire signed [27:0] e264 = i_L0_r9 + e263_r0;  // 46
  wire signed [24:0] e265 = e264_r0 < 1'sd0 ? 1'sd0 : e264_r0 > 25'sd16777215 ? 25'sd16777215 : e264_r0;  // 47
  wire signed [41:0] e266 = 42'(mul_p5);  // 45
  wire signed [41:0] e267 = e266 + 16'sd16384;  // 45
  wire signed [26:0] e268 = e267 >>> 15;  // 45
  wire signed [27:0] e269 = i_L1_r9 + e268_r0;  // 46
  wire signed [24:0] e270 = e269_r0 < 1'sd0 ? 1'sd0 : e269_r0 > 25'sd16777215 ? 25'sd16777215 : e269_r0;  // 47
  wire signed [41:0] e271 = 42'(mul_p6);  // 45
  wire signed [41:0] e272 = e271 + 16'sd16384;  // 45
  wire signed [26:0] e273 = e272 >>> 15;  // 45
  wire signed [27:0] e274 = i_L2_r9 + e273_r0;  // 46
  wire signed [24:0] e275 = e274_r0 < 1'sd0 ? 1'sd0 : e274_r0 > 25'sd16777215 ? 25'sd16777215 : e274_r0;  // 47
  wire signed [18:0] e276 = 19'sd131072 - e245_r0;  // 15
  wire signed [34:0] e277 = 35'(mul_p6);  // 18
  wire signed [34:0] e278 = e277 + 18'sd65536;  // 18
  wire signed [17:0] e279 = e278 >>> 17;  // 18
  wire signed [17:0] e280 = 18'(e279);  // 18
  wire signed [34:0] e281 = 35'(mul_p0);  // 19
  wire signed [34:0] e282 = e281 + 18'sd65536;  // 19
  wire signed [17:0] e283 = e282 >>> 17;  // 19
  wire signed [17:0] e284 = 18'(e283);  // 19
  wire signed [34:0] e285 = 35'(mul_p1);  // 19
  wire signed [34:0] e286 = e285 + 18'sd65536;  // 19
  wire signed [17:0] e287 = e286 >>> 17;  // 19
  wire signed [17:0] e288 = 18'(e287);  // 19
  wire signed [41:0] e289 = 42'(mul_p3);  // 24
  wire signed [41:0] e290 = e289 + 16'sd16384;  // 24
  wire signed [26:0] e291 = e290 >>> 15;  // 24
  wire signed [27:0] e292 = e265_r0 + e291_r4;  // 48
  wire signed [24:0] e293 = e292_r0 < 1'sd0 ? 1'sd0 : e292_r0 > 25'sd16777215 ? 25'sd16777215 : e292_r0;  // 49
  wire signed [41:0] e294 = 42'(mul_p4);  // 24
  wire signed [41:0] e295 = e294 + 16'sd16384;  // 24
  wire signed [26:0] e296 = e295 >>> 15;  // 24
  wire signed [27:0] e297 = e270_r0 + e296_r4;  // 48
  wire signed [24:0] e298 = e297_r0 < 1'sd0 ? 1'sd0 : e297_r0 > 25'sd16777215 ? 25'sd16777215 : e297_r0;  // 49
  wire signed [41:0] e299 = 42'(mul_p5);  // 24
  wire signed [41:0] e300 = e299 + 16'sd16384;  // 24
  wire signed [26:0] e301 = e300 >>> 15;  // 24
  wire signed [27:0] e302 = e275_r0 + e301_r4;  // 48
  wire signed [24:0] e303 = e302_r0 < 1'sd0 ? 1'sd0 : e302_r0 > 25'sd16777215 ? 25'sd16777215 : e302_r0;  // 49
  wire signed [1:0] e304 = e233 | i_last_r0;  // 4
  wire signed [1:0] e305 = $signed({1'b0, e304_r0 == 1'sd0});  // 5
  wire signed [1:0] e306 = $signed({1'b0, e233 == 1'sd0});  // 4
  wire signed [1:0] e307 = e306_r0 & i_last_r1;  // 5
  wire signed [24:0] e308 = e307_r8[0] ? e293 : e265_r0;  // 49
  wire signed [24:0] e309 = e307_r8[0] ? e298 : e270_r0;  // 49
  wire signed [24:0] e310 = e307_r8[0] ? e303 : e275_r0;  // 49
  wire signed [39:0] e311 = 40'(mul_p5);  // 8
  wire signed [39:0] e312 = e311 + 18'sd65536;  // 8
  wire signed [22:0] e313 = e312 >>> 17;  // 8
  wire signed [24:0] e314 = i_o0_r1 + e313_r0;  // 9
  wire signed [23:0] e315 = 24'(e314);  // 9
  wire signed [39:0] e316 = 40'(mul_p3);  // 7
  wire signed [39:0] e317 = e316 + 18'sd65536;  // 7
  wire signed [22:0] e318 = e317 >>> 17;  // 7
  wire signed [24:0] e319 = i_o2_r1 + e318_r0;  // 8
  wire signed [23:0] e320 = 24'(e319);  // 8
  wire signed [40:0] e321 = 41'(mul_p0);  // 11
  wire signed [41:0] e322 = e321 + cz;  // 11
  wire signed [10:0] e323 = $signed({1'b0, 10'(e322 >>> 22)});  // 11
  wire signed [40:0] e324 = 41'(mul_p2);  // 14
  wire signed [41:0] e325 = e324 + cx;  // 14
  wire signed [18:0] e326 = $signed({1'b0, ripple_q0});  // 15
  wire signed [32:0] e327 = e326 <<< 14;  // 15
  wire signed [41:0] e328 = e325_r0 + e327;  // 15
  wire signed [10:0] e329 = $signed({1'b0, 10'(e328 >>> 22)});  // 15
  wire signed [36:0] e330 = $signed({1'b0, gloss_q0});  // 19
  wire signed [18:0] e331 = $signed({1'b0, 18'(e330 >>> 18)});  // 19
  wire signed [18:0] e332 = $signed({1'b0, 18'(e330 >>> 0)});  // 19

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e2_r0 <= e2; e2_r1 <= e2_r0;
      e3_r0 <= e3; e3_r1 <= e3_r0;
      e4_r0 <= e4;
      e39_r0 <= e39;
      e48_r0 <= e48;
      e49_r0 <= e49; e49_r1 <= e49_r0; e49_r2 <= e49_r1; e49_r3 <= e49_r2;
      e54_r0 <= e54; e54_r1 <= e54_r0; e54_r2 <= e54_r1; e54_r3 <= e54_r2;
      e57_r0 <= e57; e57_r1 <= e57_r0; e57_r2 <= e57_r1; e57_r3 <= e57_r2;
      e73_r0 <= e73;
      e78_r0 <= e78;
      e82_r0 <= e82;
      e90_r0 <= e90; e90_r1 <= e90_r0;
      e93_r0 <= e93; e93_r1 <= e93_r0;
      e96_r0 <= e96; e96_r1 <= e96_r0;
      e101_r0 <= e101;
      e102_r0 <= e102;
      e103_r0 <= e103;
      e126_r0 <= e126;
      e127_r0 <= e127;
      e147_r0 <= e147;
      e148_r0 <= e148;
      e171_r0 <= e171;
      e189_r0 <= e189;
      e207_r0 <= e207;
      e231_r0 <= e231;
      e263_r0 <= e263;
      e268_r0 <= e268;
      e273_r0 <= e273;
      e276_r0 <= e276;
      e305_r0 <= e305; e305_r1 <= e305_r0; e305_r2 <= e305_r1; e305_r3 <= e305_r2; e305_r4 <= e305_r3; e305_r5 <= e305_r4; e305_r6 <= e305_r5; e305_r7 <= e305_r6; e305_r8 <= e305_r7;
      e307_r0 <= e307; e307_r1 <= e307_r0; e307_r2 <= e307_r1; e307_r3 <= e307_r2; e307_r4 <= e307_r3; e307_r5 <= e307_r4; e307_r6 <= e307_r5; e307_r7 <= e307_r6; e307_r8 <= e307_r7;
      e329_r0 <= e329;
    end
    if (ph[1]) begin
      e5_r0 <= e5;
      e51_r0 <= e51;
      e53_r0 <= e53;
      e81_r0 <= e81;
      e108_r0 <= e108;
      e109_r0 <= e109;
      e117_r0 <= e117;
      e120_r0 <= e120;
      e123_r0 <= e123;
      e131_r0 <= e131;
      e132_r0 <= e132;
      e152_r0 <= e152;
      e153_r0 <= e153;
      e178_r0 <= e178; e178_r1 <= e178_r0;
      e196_r0 <= e196; e196_r1 <= e196_r0;
      e214_r0 <= e214; e214_r1 <= e214_r0;
      e250_r0 <= e250;
      e255_r0 <= e255;
      e260_r0 <= e260;
      e264_r0 <= e264;
      e269_r0 <= e269;
      e274_r0 <= e274;
      e323_r0 <= e323;
    end
    if (ph[2]) begin
      e7_r0 <= e7;
      e18_r0 <= e18;
      e56_r0 <= e56;
      e59_r0 <= e59;
      e110_r0 <= e110;
      e133_r0 <= e133;
      e140_r0 <= e140; e140_r1 <= e140_r0;
      e143_r0 <= e143; e143_r1 <= e143_r0;
      e146_r0 <= e146; e146_r1 <= e146_r0;
      e154_r0 <= e154;
      e176_r0 <= e176;
      e183_r0 <= e183;
      e194_r0 <= e194;
      e201_r0 <= e201;
      e212_r0 <= e212;
      e219_r0 <= e219;
      e236_r0 <= e236; e236_r1 <= e236_r0;
      e265_r0 <= e265;
      e270_r0 <= e270;
      e275_r0 <= e275;
      e318_r0 <= e318;
    end
    if (ph[3]) begin
      e10_r0 <= e10;
      e12_r0 <= e12;
      e24_r0 <= e24;
      e35_r0 <= e35;
      e44_r0 <= e44;
      e61_r0 <= e61;
      e64_r0 <= e64;
      e161_r0 <= e161;
      e164_r0 <= e164;
      e167_r0 <= e167;
      e179_r0 <= e179;
      e185_r0 <= e185;
      e197_r0 <= e197;
      e203_r0 <= e203;
      e215_r0 <= e215;
      e221_r0 <= e221;
      e230_r0 <= e230;
      e234_r0 <= e234;
      e235_r0 <= e235;
      e239_r0 <= e239;
      e240_r0 <= e240; e240_r1 <= e240_r0;
      e243_r0 <= e243;
      e280_r0 <= e280; e280_r1 <= e280_r0; e280_r2 <= e280_r1; e280_r3 <= e280_r2; e280_r4 <= e280_r3; e280_r5 <= e280_r4; e280_r6 <= e280_r5;
      e292_r0 <= e292;
      e297_r0 <= e297;
      e302_r0 <= e302;
      e313_r0 <= e313;
      e320_r0 <= e320; e320_r1 <= e320_r0; e320_r2 <= e320_r1; e320_r3 <= e320_r2; e320_r4 <= e320_r3; e320_r5 <= e320_r4; e320_r6 <= e320_r5; e320_r7 <= e320_r6; e320_r8 <= e320_r7;
    end
    if (ph[4]) begin
      i_o0_r0 <= i_o0; i_o0_r1 <= i_o0_r0;
      i_o1_r0 <= i_o1;
      i_o2_r0 <= i_o2; i_o2_r1 <= i_o2_r0;
      i_d0_r0 <= i_d0; i_d0_r1 <= i_d0_r0;
      i_d1_r0 <= i_d1;
      i_d2_r0 <= i_d2;
      i_invd_r0 <= i_invd;
      i_flat_r0 <= i_flat;
      i_last_r0 <= i_last; i_last_r1 <= i_last_r0;
      i_thr0_r0 <= i_thr0; i_thr0_r1 <= i_thr0_r0; i_thr0_r2 <= i_thr0_r1; i_thr0_r3 <= i_thr0_r2; i_thr0_r4 <= i_thr0_r3; i_thr0_r5 <= i_thr0_r4; i_thr0_r6 <= i_thr0_r5; i_thr0_r7 <= i_thr0_r6; i_thr0_r8 <= i_thr0_r7;
      i_thr1_r0 <= i_thr1; i_thr1_r1 <= i_thr1_r0; i_thr1_r2 <= i_thr1_r1; i_thr1_r3 <= i_thr1_r2; i_thr1_r4 <= i_thr1_r3; i_thr1_r5 <= i_thr1_r4; i_thr1_r6 <= i_thr1_r5; i_thr1_r7 <= i_thr1_r6; i_thr1_r8 <= i_thr1_r7;
      i_thr2_r0 <= i_thr2; i_thr2_r1 <= i_thr2_r0; i_thr2_r2 <= i_thr2_r1; i_thr2_r3 <= i_thr2_r2; i_thr2_r4 <= i_thr2_r3; i_thr2_r5 <= i_thr2_r4; i_thr2_r6 <= i_thr2_r5; i_thr2_r7 <= i_thr2_r6; i_thr2_r8 <= i_thr2_r7;
      i_L0_r0 <= i_L0; i_L0_r1 <= i_L0_r0; i_L0_r2 <= i_L0_r1; i_L0_r3 <= i_L0_r2; i_L0_r4 <= i_L0_r3; i_L0_r5 <= i_L0_r4; i_L0_r6 <= i_L0_r5; i_L0_r7 <= i_L0_r6; i_L0_r8 <= i_L0_r7; i_L0_r9 <= i_L0_r8;
      i_L1_r0 <= i_L1; i_L1_r1 <= i_L1_r0; i_L1_r2 <= i_L1_r1; i_L1_r3 <= i_L1_r2; i_L1_r4 <= i_L1_r3; i_L1_r5 <= i_L1_r4; i_L1_r6 <= i_L1_r5; i_L1_r7 <= i_L1_r6; i_L1_r8 <= i_L1_r7; i_L1_r9 <= i_L1_r8;
      i_L2_r0 <= i_L2; i_L2_r1 <= i_L2_r0; i_L2_r2 <= i_L2_r1; i_L2_r3 <= i_L2_r2; i_L2_r4 <= i_L2_r3; i_L2_r5 <= i_L2_r4; i_L2_r6 <= i_L2_r5; i_L2_r7 <= i_L2_r6; i_L2_r8 <= i_L2_r7; i_L2_r9 <= i_L2_r8;
      e20_r0 <= e20;
      e30_r0 <= e30; e30_r1 <= e30_r0;
      e32_r0 <= e32; e32_r1 <= e32_r0;
      e34_r0 <= e34; e34_r1 <= e34_r0;
      e38_r0 <= e38;
      e47_r0 <= e47;
      e66_r0 <= e66;
      e67_r0 <= e67;
      e68_r0 <= e68; e68_r1 <= e68_r0;
      e69_r0 <= e69; e69_r1 <= e69_r0; e69_r2 <= e69_r1;
      e70_r0 <= e70;
      e71_r0 <= e71;
      e74_r0 <= e74;
      e97_r0 <= e97;
      e98_r0 <= e98;
      e124_r0 <= e124;
      e233_r0 <= e233; e233_r1 <= e233_r0; e233_r2 <= e233_r1; e233_r3 <= e233_r2; e233_r4 <= e233_r3; e233_r5 <= e233_r4; e233_r6 <= e233_r5; e233_r7 <= e233_r6;
      e237_r0 <= e237;
      e245_r0 <= e245; e245_r1 <= e245_r0; e245_r2 <= e245_r1; e245_r3 <= e245_r2; e245_r4 <= e245_r3;
      e284_r0 <= e284; e284_r1 <= e284_r0; e284_r2 <= e284_r1; e284_r3 <= e284_r2; e284_r4 <= e284_r3; e284_r5 <= e284_r4; e284_r6 <= e284_r5;
      e288_r0 <= e288; e288_r1 <= e288_r0; e288_r2 <= e288_r1; e288_r3 <= e288_r2; e288_r4 <= e288_r3; e288_r5 <= e288_r4; e288_r6 <= e288_r5;
      e291_r0 <= e291; e291_r1 <= e291_r0; e291_r2 <= e291_r1; e291_r3 <= e291_r2; e291_r4 <= e291_r3;
      e296_r0 <= e296; e296_r1 <= e296_r0; e296_r2 <= e296_r1; e296_r3 <= e296_r2; e296_r4 <= e296_r3;
      e301_r0 <= e301; e301_r1 <= e301_r0; e301_r2 <= e301_r1; e301_r3 <= e301_r2; e301_r4 <= e301_r3;
      e304_r0 <= e304;
      e306_r0 <= e306;
      e308_r0 <= e308;
      e309_r0 <= e309;
      e310_r0 <= e310;
      e315_r0 <= e315; e315_r1 <= e315_r0; e315_r2 <= e315_r1; e315_r3 <= e315_r2; e315_r4 <= e315_r3; e315_r5 <= e315_r4; e315_r6 <= e315_r5; e315_r7 <= e315_r6; e315_r8 <= e315_r7;
      e325_r0 <= e325;
      e331_r0 <= e331; e331_r1 <= e331_r0; e331_r2 <= e331_r1; e331_r3 <= e331_r2; e331_r4 <= e331_r3; e331_r5 <= e331_r4; e331_r6 <= e331_r5;
      e332_r0 <= e332; e332_r1 <= e332_r0; e332_r2 <= e332_r1; e332_r3 <= e332_r2; e332_r4 <= e332_r3; e332_r5 <= e332_r4; e332_r6 <= e332_r5;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      4: recip_a0 <= 10'(e16);
      default: recip_a0 <= 'x;
    endcase
    case (phn)
      0: begin mul_a0 <= 25'(e25); mul_b0 <= 18'(e3_r1); end
      1: begin mul_a0 <= 25'(e276_r0); mul_b0 <= 18'(i_thr1_r3); end
      2: begin mul_a0 <= 25'(e19); mul_b0 <= 18'(e20_r0); end
      3: begin mul_a0 <= 25'(e320); mul_b0 <= 18'(kz); end
      4: begin mul_a0 <= 25'(e173); mul_b0 <= 18'(e68_r1); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(e25); mul_b1 <= 18'(e2_r1); end
      1: begin mul_a1 <= 25'(e276_r0); mul_b1 <= 18'(i_thr2_r3); end
      2: begin mul_a1 <= 25'(e168); mul_b1 <= 18'(e68_r1); end
      3: begin mul_a1 <= 25'(e185); mul_b1 <= 18'(e245_r4); end
      4: begin mul_a1 <= 25'(e191); mul_b1 <= 18'(e68_r1); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a2 <= 25'(e223); mul_b2 <= 18'(e224); end
      1: begin mul_a2 <= 25'(e315_r0); mul_b2 <= 18'(kx); end
      2: begin mul_a2 <= 25'(e186); mul_b2 <= 18'(e68_r1); end
      3: begin mul_a2 <= 25'(e203); mul_b2 <= 18'(e245_r4); end
      4: begin mul_a2 <= 25'(e209); mul_b2 <= 18'(e68_r1); end
      default: begin mul_a2 <= 'x; mul_b2 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a3 <= 25'(e223); mul_b3 <= 18'(e227); end
      1: begin mul_a3 <= 25'(floor_last0); mul_b3 <= 18'(e280_r0); end
      2: begin mul_a3 <= 25'(e204); mul_b3 <= 18'(e68_r1); end
      3: begin mul_a3 <= 25'(e221); mul_b3 <= 18'(e245_r4); end
      4: begin mul_a3 <= 25'(e234_r0); mul_b3 <= 18'(i_d2_r0); end
      default: begin mul_a3 <= 'x; mul_b3 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a4 <= 25'(e239_r0); mul_b4 <= 18'(e240_r1); end
      1: begin mul_a4 <= 25'(floor_last1); mul_b4 <= 18'(e284_r0); end
      2: begin mul_a4 <= 25'(e250_r0); mul_b4 <= 18'(i_thr0_r8); end
      4: begin mul_a4 <= 25'(e180); mul_b4 <= 18'(e69_r2); end
      default: begin mul_a4 <= 'x; mul_b4 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a5 <= 25'(e234_r0); mul_b5 <= 18'(i_d0_r1); end
      1: begin mul_a5 <= 25'(floor_last2); mul_b5 <= 18'(e288_r0); end
      2: begin mul_a5 <= 25'(e255_r0); mul_b5 <= 18'(i_thr1_r8); end
      4: begin mul_a5 <= 25'(e198); mul_b5 <= 18'(e69_r2); end
      default: begin mul_a5 <= 'x; mul_b5 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a6 <= 25'(e276); mul_b6 <= 18'(i_thr0_r3); end
      2: begin mul_a6 <= 25'(e260_r0); mul_b6 <= 18'(i_thr2_r8); end
      4: begin mul_a6 <= 25'(e216); mul_b6 <= 18'(e69_r2); end
      default: begin mul_a6 <= 'x; mul_b6 <= 'x; end
    endcase
    case (phn)
      0: sky_a0 <= 14'(e154_r0);
      2: sky_a0 <= 14'(e83);
      3: sky_a0 <= 14'(e110_r0);
      4: sky_a0 <= 14'(e133_r0);
      default: sky_a0 <= 'x;
    endcase
    case (phn)
      0: fog_a0 <= 10'(e237_r0);
      4: fog_a0 <= 10'(e235_r0);
      default: fog_a0 <= 'x;
    endcase
    case (phn)
      2: ripple_a0 <= 10'(e323_r0);
      default: ripple_a0 <= 'x;
    endcase
    case (phn)
      1: gloss_a0 <= 10'(e329_r0);
      default: gloss_a0 <= 'x;
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[0] && v[10];
    res  <= {tag[10],
             19'(e332_r6),
             19'(e331_r6),
             24'(e320_r8),
             24'(floor_y),
             24'(e315_r8),
             18'(e288_r6),
             18'(e284_r6),
             18'(e280_r6),
             25'(e310_r0),
             25'(e309_r0),
             25'(e308_r0),
             2'(e305_r8)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
