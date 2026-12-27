// Written by hdl/gen/shade.py. Change that, not this.
// Where a ray met a triangle: the point, both normals facing the ray, and the light
// the surface gives off. q::at_triangle and q::add_light of pt/shade_q.hpp, bit for
// bit. `c` is the material's emission, or its `last` on the last bounce.
//
// An event every 12 clocks, 50 clocks from in to out; 3 multipliers.
`timescale 1ns / 1ps
`default_nettype none

module pt_hit #
  (
    parameter integer TAG_W = 8,
    localparam int S_W = TAG_W + 461,
    localparam int M_W = TAG_W + 231
  )
  (
    input  wire            aclk, aresetn,
    // {tag, L2:25, L1:25, L0:25, thr2:18, thr1:18, thr0:18, c2:25, c1:25, c0:25, ng_b:12, ng_a:12, n2b:12, n2a:12, n1b:12, n1a:12, n0b:12, n0a:12, v:14, u:14, t:25, d2:18, d1:18, d0:18, at2:18, at1:18, at0:18}, all signed
    input  wire            s_axis_tvalid,
    input  wire [S_W-1:0]  s_axis_tdata,
    output wire            s_axis_tready,
    // {tag, L2:25, L1:25, L0:25, ng2:13, ng1:13, ng0:13, n2:18, n1:18, n0:18, p2:21, p1:21, p0:21}, all signed
    output wire            m_axis_tvalid,
    output wire [M_W-1:0]  m_axis_tdata,
    input  wire            m_axis_tready
  );

  // The clock within the 12, twice over, and which events are where
  localparam int II = 12, LAST = 4, PLACES = 8;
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
      tag[0] <= s_axis_tdata[461 +: TAG_W];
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
  logic signed [17:0] i_at0_r0;
  logic signed [17:0] i_at1_r0;
  logic signed [17:0] i_at2_r0;
  logic signed [17:0] i_d0_r0, i_d0_r1, i_d0_r2, i_d0_r3;
  logic signed [17:0] i_d1_r0, i_d1_r1, i_d1_r2, i_d1_r3;
  logic signed [17:0] i_d2_r0, i_d2_r1, i_d2_r2, i_d2_r3;
  logic signed [24:0] i_t_r0;
  logic signed [13:0] i_u_r0;
  logic signed [13:0] i_v_r0;
  logic signed [11:0] i_n0a_r0;
  logic signed [11:0] i_n0b_r0;
  logic signed [11:0] i_n1a_r0;
  logic signed [11:0] i_n1b_r0;
  logic signed [11:0] i_n2a_r0;
  logic signed [11:0] i_n2b_r0;
  logic signed [11:0] i_ng_a_r0;
  logic signed [11:0] i_ng_b_r0;
  logic signed [24:0] i_c0_r0;
  logic signed [24:0] i_c1_r0;
  logic signed [24:0] i_c2_r0;
  logic signed [17:0] i_thr0_r0;
  logic signed [17:0] i_thr1_r0;
  logic signed [17:0] i_thr2_r0;
  logic signed [24:0] i_L0_r0;
  logic signed [24:0] i_L1_r0;
  logic signed [24:0] i_L2_r0;
  logic signed [19:0] e2_r0;
  logic signed [20:0] e4_r0, e4_r1, e4_r2, e4_r3;
  logic signed [19:0] e7_r0;
  logic signed [20:0] e9_r0, e9_r1, e9_r2, e9_r3;
  logic signed [19:0] e12_r0;
  logic signed [20:0] e14_r0, e14_r1, e14_r2, e14_r3;
  logic signed [11:0] e16_r0;
  logic signed [11:0] e18_r0;
  logic signed [11:0] e19_r0;
  logic signed [11:0] e20_r0;
  logic signed [12:0] e21_r0;
  logic signed [12:0] e23_r0;
  logic signed [12:0] e24_r0;
  logic signed [1:0] e25_r0;
  logic signed [1:0] e26_r0;
  logic signed [11:0] e27_r0;
  logic signed [1:0] e30_r0;
  logic signed [11:0] e31_r0;
  logic signed [11:0] e35_r0;
  logic signed [11:0] e37_r0;
  logic signed [11:0] e38_r0;
  logic signed [11:0] e39_r0;
  logic signed [12:0] e40_r0;
  logic signed [12:0] e42_r0;
  logic signed [12:0] e43_r0;
  logic signed [1:0] e44_r0;
  logic signed [1:0] e45_r0;
  logic signed [11:0] e46_r0;
  logic signed [1:0] e49_r0;
  logic signed [11:0] e50_r0;
  logic signed [11:0] e54_r0;
  logic signed [11:0] e56_r0;
  logic signed [11:0] e57_r0;
  logic signed [11:0] e58_r0;
  logic signed [12:0] e59_r0;
  logic signed [12:0] e61_r0;
  logic signed [12:0] e62_r0;
  logic signed [1:0] e63_r0;
  logic signed [1:0] e64_r0;
  logic signed [11:0] e65_r0;
  logic signed [1:0] e68_r0;
  logic signed [11:0] e69_r0;
  logic signed [24:0] e72_r0;
  logic signed [13:0] e73_r0;
  logic signed [13:0] e75_r0;
  logic signed [26:0] e77_r0;
  logic signed [26:0] e78_r0;
  logic signed [24:0] e79_r0;
  logic signed [13:0] e80_r0;
  logic signed [25:0] e81_r0;
  logic signed [13:0] e82_r0;
  logic signed [26:0] e84_r0;
  logic signed [26:0] e85_r0;
  logic signed [24:0] e86_r0;
  logic signed [12:0] e87_r0;
  logic signed [12:0] e89_r0;
  logic signed [25:0] e91_r0;
  logic signed [26:0] e92_r0;
  logic signed [17:0] e95_r0;
  logic signed [17:0] e98_r0;
  logic signed [17:0] e101_r0;
  logic signed [11:0] e103_r0;
  logic signed [11:0] e105_r0;
  logic signed [11:0] e106_r0;
  logic signed [11:0] e107_r0;
  logic signed [12:0] e108_r0;
  logic signed [12:0] e110_r0;
  logic signed [12:0] e111_r0;
  logic signed [1:0] e112_r0;
  logic signed [1:0] e113_r0;
  logic signed [11:0] e114_r0;
  logic signed [12:0] e116_r0;
  logic signed [1:0] e117_r0;
  logic signed [11:0] e118_r0;
  logic signed [12:0] e120_r0;
  logic signed [29:0] e123_r0;
  logic signed [28:0] e124_r0;
  logic signed [30:0] e125_r0;
  logic signed [12:0] e127_r0;
  logic signed [12:0] e128_r0;
  logic signed [11:0] e129_r0;
  logic signed [12:0] e130_r0, e130_r1, e130_r2, e130_r3;
  logic signed [12:0] e131_r0, e131_r1, e131_r2, e131_r3;
  logic signed [12:0] e132_r0, e132_r1, e132_r2, e132_r3;
  logic signed [28:0] e133_r0;
  logic signed [29:0] e135_r0;
  logic signed [28:0] e136_r0;
  logic signed [17:0] e139_r0;
  logic signed [17:0] e140_r0;
  logic signed [17:0] e141_r0;
  logic signed [17:0] e142_r0;
  logic signed [17:0] e143_r0;
  logic signed [17:0] e144_r0;
  logic signed [17:0] e145_r0;
  logic signed [17:0] e146_r0;
  logic signed [1:0] e147_r0;
  logic signed [17:0] e149_r0;
  logic signed [17:0] e151_r0;
  logic signed [5:0] e152_r0;
  logic signed [17:0] e157_r0;
  logic signed [1:0] e158_r0;
  logic signed [17:0] e160_r0, e160_r1;
  logic signed [17:0] e162_r0;
  logic signed [17:0] e164_r0, e164_r1;
  logic signed [17:0] e166_r0;
  logic signed [17:0] e168_r0, e168_r1;
  logic signed [35:0] e171_r0;
  logic signed [34:0] e172_r0;
  logic signed [36:0] e174_r0;
  logic signed [2:0] e177_r0;
  logic signed [10:0] e182_r0;
  logic signed [10:0] e184_r0;
  logic signed [24:0] e186_r0;
  logic signed [14:0] e187_r0;
  logic signed [14:0] e188_r0;
  logic signed [6:0] e193_r0;
  logic signed [24:0] e194_r0;
  logic signed [2:0] e199_r0, e199_r1;
  logic signed [2:0] e201_r0, e201_r1;
  logic signed [1:0] e203_r0, e203_r1;
  logic signed [41:0] e204_r0;
  logic signed [18:0] e207_r0;
  logic signed [41:0] e213_r0;
  logic signed [18:0] e216_r0;
  logic signed [41:0] e222_r0;
  logic signed [18:0] e225_r0;
  logic signed [1:0] e227_r0, e227_r1;
  logic signed [17:0] e228_r0;
  logic signed [17:0] e229_r0;
  logic signed [17:0] e230_r0;
  logic signed [35:0] e233_r0;
  logic signed [36:0] e235_r0;
  logic signed [12:0] e237_r0;
  logic signed [12:0] e238_r0;
  logic signed [1:0] e239_r0;
  logic signed [12:0] e241_r0;
  logic signed [12:0] e243_r0;
  logic signed [2:0] e246_r0;
  logic signed [1:0] e248_r0;
  logic signed [17:0] e250_r0, e250_r1;
  logic signed [17:0] e253_r0, e253_r1;
  logic signed [17:0] e256_r0, e256_r1;
  logic signed [35:0] e259_r0;
  logic signed [34:0] e260_r0;
  logic signed [36:0] e262_r0;
  logic signed [2:0] e265_r0;
  logic signed [10:0] e270_r0;
  logic signed [10:0] e272_r0;
  logic signed [24:0] e274_r0;
  logic signed [14:0] e275_r0;
  logic signed [14:0] e276_r0;
  logic signed [6:0] e281_r0;
  logic signed [24:0] e282_r0;
  logic signed [2:0] e287_r0, e287_r1;
  logic signed [2:0] e289_r0, e289_r1;
  logic signed [1:0] e291_r0, e291_r1;
  logic signed [41:0] e292_r0;
  logic signed [18:0] e295_r0;
  logic signed [17:0] e296_r0, e296_r1;
  logic signed [41:0] e301_r0;
  logic signed [18:0] e304_r0;
  logic signed [17:0] e305_r0, e305_r1;
  logic signed [41:0] e310_r0;
  logic signed [18:0] e313_r0;
  logic signed [17:0] e314_r0;
  logic signed [17:0] e315_r0;
  logic signed [17:0] e316_r0;
  logic signed [17:0] e317_r0;
  logic signed [26:0] e320_r0;
  logic signed [27:0] e321_r0;
  logic signed [24:0] e322_r0, e322_r1, e322_r2, e322_r3;
  logic signed [26:0] e325_r0;
  logic signed [27:0] e326_r0;
  logic signed [24:0] e327_r0, e327_r1, e327_r2, e327_r3;
  logic signed [26:0] e330_r0;
  logic signed [27:0] e331_r0;
  logic signed [24:0] e332_r0, e332_r1, e332_r2, e332_r3;
  wire signed [17:0] i_at0 = s_axis_tdata[0 +: 18];
  wire signed [17:0] i_at1 = s_axis_tdata[18 +: 18];
  wire signed [17:0] i_at2 = s_axis_tdata[36 +: 18];
  wire signed [17:0] i_d0 = s_axis_tdata[54 +: 18];
  wire signed [17:0] i_d1 = s_axis_tdata[72 +: 18];
  wire signed [17:0] i_d2 = s_axis_tdata[90 +: 18];
  wire signed [24:0] i_t = s_axis_tdata[108 +: 25];
  wire signed [13:0] i_u = s_axis_tdata[133 +: 14];
  wire signed [13:0] i_v = s_axis_tdata[147 +: 14];
  wire signed [11:0] i_n0a = s_axis_tdata[161 +: 12];
  wire signed [11:0] i_n0b = s_axis_tdata[173 +: 12];
  wire signed [11:0] i_n1a = s_axis_tdata[185 +: 12];
  wire signed [11:0] i_n1b = s_axis_tdata[197 +: 12];
  wire signed [11:0] i_n2a = s_axis_tdata[209 +: 12];
  wire signed [11:0] i_n2b = s_axis_tdata[221 +: 12];
  wire signed [11:0] i_ng_a = s_axis_tdata[233 +: 12];
  wire signed [11:0] i_ng_b = s_axis_tdata[245 +: 12];
  wire signed [24:0] i_c0 = s_axis_tdata[257 +: 25];
  wire signed [24:0] i_c1 = s_axis_tdata[282 +: 25];
  wire signed [24:0] i_c2 = s_axis_tdata[307 +: 25];
  wire signed [17:0] i_thr0 = s_axis_tdata[332 +: 18];
  wire signed [17:0] i_thr1 = s_axis_tdata[350 +: 18];
  wire signed [17:0] i_thr2 = s_axis_tdata[368 +: 18];
  wire signed [24:0] i_L0 = s_axis_tdata[386 +: 25];
  wire signed [24:0] i_L1 = s_axis_tdata[411 +: 25];
  wire signed [24:0] i_L2 = s_axis_tdata[436 +: 25];
  wire signed [41:0] e0 = 42'(mul_p0);  // 4
  wire signed [41:0] e1 = e0 + 23'sd2097152;  // 4
  wire signed [19:0] e2 = e1 >>> 22;  // 4
  wire signed [20:0] e3 = i_at0_r0 + e2_r0;  // 5
  wire signed [20:0] e4 = 21'(e3);  // 5
  wire signed [41:0] e5 = 42'(mul_p1);  // 4
  wire signed [41:0] e6 = e5 + 23'sd2097152;  // 4
  wire signed [19:0] e7 = e6 >>> 22;  // 4
  wire signed [20:0] e8 = i_at1_r0 + e7_r0;  // 5
  wire signed [20:0] e9 = 21'(e8);  // 5
  wire signed [41:0] e10 = 42'(mul_p2);  // 4
  wire signed [41:0] e11 = e10 + 23'sd2097152;  // 4
  wire signed [19:0] e12 = e11 >>> 22;  // 4
  wire signed [20:0] e13 = i_at2_r0 + e12_r0;  // 5
  wire signed [20:0] e14 = 21'(e13);  // 5
  wire signed [12:0] e15 = i_n0a_r0 <<< 1;  // 0
  wire signed [11:0] e16 = e15 + -13'sd2047;  // 0
  wire signed [12:0] e17 = i_n0b_r0 <<< 1;  // 0
  wire signed [11:0] e18 = e17 + -13'sd2047;  // 0
  wire signed [11:0] e19 = e16 < 0 ? -e16 : e16;  // 0
  wire signed [11:0] e20 = e18 < 0 ? -e18 : e18;  // 0
  wire signed [12:0] e21 = 13'sd2048 - e19_r0;  // 1
  wire signed [12:0] e22 = e21 - e20_r0;  // 1
  wire signed [12:0] e23 = 13'(e22);  // 1
  wire signed [12:0] e24 = 13'sd2048 - e20_r0;  // 1
  wire signed [1:0] e25 = $signed({1'b0, e23 < 1'sd0});  // 1
  wire signed [1:0] e26 = $signed({1'b0, e16 < 1'sd0});  // 0
  wire signed [11:0] e27 = 1'sd0 - e24;  // 1
  wire signed [12:0] e28 = e26_r0[0] ? e27_r0 : e24_r0;  // 2
  wire signed [12:0] e29 = e25_r0[0] ? e28 : e16_r0;  // 2
  wire signed [1:0] e30 = $signed({1'b0, e18 < 1'sd0});  // 0
  wire signed [11:0] e31 = 1'sd0 - e21;  // 1
  wire signed [12:0] e32 = e30_r0[0] ? e31_r0 : e21_r0;  // 2
  wire signed [12:0] e33 = e25_r0[0] ? e32 : e18_r0;  // 2
  wire signed [12:0] e34 = i_n1a_r0 <<< 1;  // 0
  wire signed [11:0] e35 = e34 + -13'sd2047;  // 0
  wire signed [12:0] e36 = i_n1b_r0 <<< 1;  // 0
  wire signed [11:0] e37 = e36 + -13'sd2047;  // 0
  wire signed [11:0] e38 = e35 < 0 ? -e35 : e35;  // 0
  wire signed [11:0] e39 = e37 < 0 ? -e37 : e37;  // 0
  wire signed [12:0] e40 = 13'sd2048 - e38_r0;  // 1
  wire signed [12:0] e41 = e40 - e39_r0;  // 1
  wire signed [12:0] e42 = 13'(e41);  // 1
  wire signed [12:0] e43 = 13'sd2048 - e39_r0;  // 1
  wire signed [1:0] e44 = $signed({1'b0, e42 < 1'sd0});  // 1
  wire signed [1:0] e45 = $signed({1'b0, e35 < 1'sd0});  // 0
  wire signed [11:0] e46 = 1'sd0 - e43;  // 1
  wire signed [12:0] e47 = e45_r0[0] ? e46_r0 : e43_r0;  // 2
  wire signed [12:0] e48 = e44_r0[0] ? e47 : e35_r0;  // 2
  wire signed [1:0] e49 = $signed({1'b0, e37 < 1'sd0});  // 0
  wire signed [11:0] e50 = 1'sd0 - e40;  // 1
  wire signed [12:0] e51 = e49_r0[0] ? e50_r0 : e40_r0;  // 2
  wire signed [12:0] e52 = e44_r0[0] ? e51 : e37_r0;  // 2
  wire signed [12:0] e53 = i_n2a_r0 <<< 1;  // 0
  wire signed [11:0] e54 = e53 + -13'sd2047;  // 0
  wire signed [12:0] e55 = i_n2b_r0 <<< 1;  // 0
  wire signed [11:0] e56 = e55 + -13'sd2047;  // 0
  wire signed [11:0] e57 = e54 < 0 ? -e54 : e54;  // 0
  wire signed [11:0] e58 = e56 < 0 ? -e56 : e56;  // 0
  wire signed [12:0] e59 = 13'sd2048 - e57_r0;  // 1
  wire signed [12:0] e60 = e59 - e58_r0;  // 1
  wire signed [12:0] e61 = 13'(e60);  // 1
  wire signed [12:0] e62 = 13'sd2048 - e58_r0;  // 1
  wire signed [1:0] e63 = $signed({1'b0, e61 < 1'sd0});  // 1
  wire signed [1:0] e64 = $signed({1'b0, e54 < 1'sd0});  // 0
  wire signed [11:0] e65 = 1'sd0 - e62;  // 1
  wire signed [12:0] e66 = e64_r0[0] ? e65_r0 : e62_r0;  // 2
  wire signed [12:0] e67 = e63_r0[0] ? e66 : e54_r0;  // 2
  wire signed [1:0] e68 = $signed({1'b0, e56 < 1'sd0});  // 0
  wire signed [11:0] e69 = 1'sd0 - e59;  // 1
  wire signed [12:0] e70 = e68_r0[0] ? e69_r0 : e59_r0;  // 2
  wire signed [12:0] e71 = e63_r0[0] ? e70 : e56_r0;  // 2
  wire signed [24:0] e72 = e29 <<< 12;  // 2
  wire signed [13:0] e73 = e48 - e29;  // 2
  wire signed [25:0] e74 = 26'(mul_p0);  // 6
  wire signed [13:0] e75 = e67 - e29;  // 2
  wire signed [25:0] e76 = 26'(mul_p1);  // 6
  wire signed [26:0] e77 = e74 + e76;  // 6
  wire signed [26:0] e78 = e72_r0 + e77_r0;  // 7
  wire signed [24:0] e79 = e33 <<< 12;  // 2
  wire signed [13:0] e80 = e52 - e33;  // 2
  wire signed [25:0] e81 = 26'(mul_p2);  // 6
  wire signed [13:0] e82 = e71 - e33;  // 2
  wire signed [25:0] e83 = 26'(mul_p0);  // 7
  wire signed [26:0] e84 = e81_r0 + e83;  // 7
  wire signed [26:0] e85 = e79_r0 + e84_r0;  // 8
  wire signed [24:0] e86 = e23 <<< 12;  // 1
  wire signed [12:0] e87 = e42_r0 - e23_r0;  // 2
  wire signed [24:0] e88 = 25'(mul_p1);  // 7
  wire signed [12:0] e89 = e61_r0 - e23_r0;  // 2
  wire signed [24:0] e90 = 25'(mul_p2);  // 7
  wire signed [25:0] e91 = e88 + e90;  // 7
  wire signed [26:0] e92 = e86_r0 + e91_r0;  // 8
  wire signed [26:0] e93 = e78_r0 + 8'sd64;  // 8
  wire signed [19:0] e94 = e93 >>> 7;  // 8
  wire signed [17:0] e95 = 18'(e94);  // 8
  wire signed [26:0] e96 = e85_r0 + 8'sd64;  // 9
  wire signed [19:0] e97 = e96 >>> 7;  // 9
  wire signed [17:0] e98 = 18'(e97);  // 9
  wire signed [26:0] e99 = e92_r0 + 8'sd64;  // 9
  wire signed [19:0] e100 = e99 >>> 7;  // 9
  wire signed [17:0] e101 = 18'(e100);  // 9
  wire signed [12:0] e102 = i_ng_a_r0 <<< 1;  // 0
  wire signed [11:0] e103 = e102 + -13'sd2047;  // 0
  wire signed [12:0] e104 = i_ng_b_r0 <<< 1;  // 0
  wire signed [11:0] e105 = e104 + -13'sd2047;  // 0
  wire signed [11:0] e106 = e103 < 0 ? -e103 : e103;  // 0
  wire signed [11:0] e107 = e105 < 0 ? -e105 : e105;  // 0
  wire signed [12:0] e108 = 13'sd2048 - e106_r0;  // 1
  wire signed [12:0] e109 = e108 - e107_r0;  // 1
  wire signed [12:0] e110 = 13'(e109);  // 1
  wire signed [12:0] e111 = 13'sd2048 - e107_r0;  // 1
  wire signed [1:0] e112 = $signed({1'b0, e110 < 1'sd0});  // 1
  wire signed [1:0] e113 = $signed({1'b0, e103 < 1'sd0});  // 0
  wire signed [11:0] e114 = 1'sd0 - e111;  // 1
  wire signed [12:0] e115 = e113_r0[0] ? e114_r0 : e111_r0;  // 2
  wire signed [12:0] e116 = e112_r0[0] ? e115 : e103_r0;  // 2
  wire signed [1:0] e117 = $signed({1'b0, e105 < 1'sd0});  // 0
  wire signed [11:0] e118 = 1'sd0 - e108;  // 1
  wire signed [12:0] e119 = e117_r0[0] ? e118_r0 : e108_r0;  // 2
  wire signed [12:0] e120 = e112_r0[0] ? e119 : e105_r0;  // 2
  wire signed [28:0] e121 = 29'(mul_p0);  // 5
  wire signed [28:0] e122 = 29'(mul_p1);  // 5
  wire signed [29:0] e123 = e121 + e122;  // 5
  wire signed [28:0] e124 = 29'(mul_p2);  // 5
  wire signed [30:0] e125 = e123_r0 + e124_r0;  // 6
  wire signed [1:0] e126 = $signed({1'b0, e125_r0 > 1'sd0});  // 7
  wire signed [12:0] e127 = 1'sd0 - e116;  // 2
  wire signed [12:0] e128 = 1'sd0 - e120;  // 2
  wire signed [11:0] e129 = 1'sd0 - e110_r0;  // 2
  wire signed [12:0] e130 = e126[0] ? e127_r0 : e116_r0;  // 7
  wire signed [12:0] e131 = e126[0] ? e128_r0 : e120_r0;  // 7
  wire signed [12:0] e132 = e126[0] ? e129_r0 : e110_r0;  // 7
  wire signed [28:0] e133 = 29'(mul_p0);  // 11
  wire signed [28:0] e134 = 29'(mul_p0);  // 12
  wire signed [29:0] e135 = e133_r0 + e134;  // 12
  wire signed [28:0] e136 = 29'(mul_p1);  // 12
  wire signed [29:0] e137 = e135_r0 + e136_r0;  // 13
  wire signed [1:0] e138 = $signed({1'b0, e137 < 1'sd0});  // 13
  wire signed [17:0] e139 = 1'sd0 - e95_r0;  // 9
  wire signed [17:0] e140 = 1'sd0 - e98_r0;  // 10
  wire signed [17:0] e141 = 1'sd0 - e101_r0;  // 10
  wire signed [17:0] e142 = e138[0] ? e139_r0 : e95_r0;  // 13
  wire signed [17:0] e143 = e138[0] ? e140_r0 : e98_r0;  // 13
  wire signed [17:0] e144 = e138[0] ? e141_r0 : e101_r0;  // 13
  wire signed [17:0] e145 = e142_r0 < 0 ? -e142_r0 : e142_r0;  // 14
  wire signed [17:0] e146 = e143_r0 < 0 ? -e143_r0 : e143_r0;  // 14
  wire signed [1:0] e147 = $signed({1'b0, e145 > e146});  // 14
  wire signed [17:0] e148 = e147_r0[0] ? e145_r0 : e146_r0;  // 15
  wire signed [17:0] e149 = e144_r0 < 0 ? -e144_r0 : e144_r0;  // 14
  wire signed [1:0] e150 = $signed({1'b0, e148 > e149_r0});  // 15
  wire signed [17:0] e151 = e150[0] ? e148 : e149_r0;  // 15
  wire signed [5:0] e152 = e151_r0[16] ? 16 : e151_r0[15] ? 15 : e151_r0[14] ? 14 : e151_r0[13] ? 13 : e151_r0[12] ? 12 : e151_r0[11] ? 11 : e151_r0[10] ? 10 : e151_r0[9] ? 9 : e151_r0[8] ? 8 : e151_r0[7] ? 7 : e151_r0[6] ? 6 : e151_r0[5] ? 5 : e151_r0[4] ? 4 : e151_r0[3] ? 3 : e151_r0[2] ? 2 : e151_r0[1] ? 1 : 0;  // 16
  wire signed [5:0] e153 = 6'sd16 - e152_r0;  // 17
  wire signed [2:0] e154 = $signed({1'b0, 2'(e153 >>> 0)});  // 17
  wire signed [17:0] e155 = e154[1] ? (e154[0] ? e142_r0 <<< 3 : e142_r0 <<< 2) : (e154[0] ? e142_r0 <<< 1 : e142_r0);  // 17
  wire signed [2:0] e156 = $signed({1'b0, 2'(e153 >>> 2)});  // 17
  wire signed [17:0] e157 = e156[1] ? (e156[0] ? e155 <<< 12 : e155 <<< 8) : (e156[0] ? e155 <<< 4 : e155);  // 17
  wire signed [1:0] e158 = $signed({1'b0, 1'(e153 >>> 4)});  // 17
  wire signed [17:0] e159 = e158_r0[0] ? e157_r0 <<< 16 : e157_r0;  // 18
  wire signed [17:0] e160 = 18'(e159);  // 18
  wire signed [17:0] e161 = e154[1] ? (e154[0] ? e143_r0 <<< 3 : e143_r0 <<< 2) : (e154[0] ? e143_r0 <<< 1 : e143_r0);  // 17
  wire signed [17:0] e162 = e156[1] ? (e156[0] ? e161 <<< 12 : e161 <<< 8) : (e156[0] ? e161 <<< 4 : e161);  // 17
  wire signed [17:0] e163 = e158_r0[0] ? e162_r0 <<< 16 : e162_r0;  // 18
  wire signed [17:0] e164 = 18'(e163);  // 18
  wire signed [17:0] e165 = e154[1] ? (e154[0] ? e144_r0 <<< 3 : e144_r0 <<< 2) : (e154[0] ? e144_r0 <<< 1 : e144_r0);  // 17
  wire signed [17:0] e166 = e156[1] ? (e156[0] ? e165 <<< 12 : e165 <<< 8) : (e156[0] ? e165 <<< 4 : e165);  // 17
  wire signed [17:0] e167 = e158_r0[0] ? e166_r0 <<< 16 : e166_r0;  // 18
  wire signed [17:0] e168 = 18'(e167);  // 18
  wire signed [34:0] e169 = 35'(mul_p0);  // 21
  wire signed [34:0] e170 = 35'(mul_p1);  // 21
  wire signed [35:0] e171 = e169 + e170;  // 21
  wire signed [34:0] e172 = 35'(mul_p2);  // 21
  wire signed [36:0] e173 = e171_r0 + e172_r0;  // 22
  wire signed [36:0] e174 = 37'(e173);  // 22
  wire signed [6:0] e175 = e174_r0[35] ? 35 : e174_r0[34] ? 34 : e174_r0[33] ? 33 : 32;  // 23
  wire signed [2:0] e176 = 7'sd35 - e175;  // 23
  wire signed [2:0] e177 = $signed({1'b0, 2'(e176 >>> 0)});  // 23
  wire signed [36:0] e178 = e177_r0[1] ? (e177_r0[0] ? e174_r0 <<< 3 : e174_r0 <<< 2) : (e177_r0[0] ? e174_r0 <<< 1 : e174_r0);  // 24
  wire signed [24:0] e179 = e178 >>> 12;  // 24
  wire signed [24:0] e180 = 25'(e179);  // 24
  wire signed [1:0] e181 = $signed({1'b0, 1'(e175 >>> 0)});  // 23
  wire signed [10:0] e182 = e181 <<< 9;  // 23
  wire signed [9:0] e183 = $signed({1'b0, 9'(e180 >>> 14)});  // 24
  wire signed [10:0] e184 = e182_r0 + e183;  // 24
  wire signed [38:0] e185 = $signed({1'b0, root_q0});  // 28
  wire signed [24:0] e186 = $signed({1'b0, 24'(e185 >>> 14)});  // 28
  wire signed [14:0] e187 = $signed({1'b0, 14'(e185 >>> 0)});  // 28
  wire signed [14:0] e188 = $signed({1'b0, 14'(e180 >>> 0)});  // 24
  wire signed [28:0] e189 = 29'(mul_p0);  // 32
  wire signed [14:0] e190 = e189 >>> 14;  // 32
  wire signed [24:0] e191 = e186_r0 - e190;  // 32
  wire signed [5:0] e192 = e175 >>> 1;  // 23
  wire signed [6:0] e193 = e192 + 6'sd24;  // 23
  wire signed [24:0] e194 = 25'(e191);  // 32
  wire signed [41:0] e195 = 42'(mul_p2);  // 36
  wire signed [5:0] e196 = e193_r0 - 6'sd17;  // 24
  wire signed [41:0] e197 = e195 <<< 0;  // 36
  wire signed [5:0] e198 = e196 + -2'sd1;  // 24
  wire signed [2:0] e199 = $signed({1'b0, 2'(e198 >>> 0)});  // 24
  wire signed [41:0] e200 = e199_r0[1] ? (e199_r0[0] ? e197 >>> 3 : e197 >>> 2) : (e199_r0[0] ? e197 >>> 1 : e197);  // 36
  wire signed [2:0] e201 = $signed({1'b0, 2'(e198 >>> 2)});  // 24
  wire signed [41:0] e202 = e201_r0[1] ? (e201_r0[0] ? e200 >>> 12 : e200 >>> 8) : (e201_r0[0] ? e200 >>> 4 : e200);  // 36
  wire signed [1:0] e203 = $signed({1'b0, 1'(e198 >>> 4)});  // 24
  wire signed [41:0] e204 = e203_r0[0] ? e202 >>> 16 : e202;  // 36
  wire signed [41:0] e205 = e204_r0 + 2'sd1;  // 37
  wire signed [40:0] e206 = e205 >>> 1;  // 37
  wire signed [18:0] e207 = 19'(e206);  // 37
  wire signed [17:0] e208 = e207_r0 < -19'sd131071 ? -19'sd131071 : e207_r0 > 18'sd131071 ? 18'sd131071 : e207_r0;  // 38
  wire signed [41:0] e209 = 42'(mul_p0);  // 37
  wire signed [41:0] e210 = e209 <<< 0;  // 37
  wire signed [41:0] e211 = e199_r1[1] ? (e199_r1[0] ? e210 >>> 3 : e210 >>> 2) : (e199_r1[0] ? e210 >>> 1 : e210);  // 37
  wire signed [41:0] e212 = e201_r1[1] ? (e201_r1[0] ? e211 >>> 12 : e211 >>> 8) : (e201_r1[0] ? e211 >>> 4 : e211);  // 37
  wire signed [41:0] e213 = e203_r1[0] ? e212 >>> 16 : e212;  // 37
  wire signed [41:0] e214 = e213_r0 + 2'sd1;  // 38
  wire signed [40:0] e215 = e214 >>> 1;  // 38
  wire signed [18:0] e216 = 19'(e215);  // 38
  wire signed [17:0] e217 = e216_r0 < -19'sd131071 ? -19'sd131071 : e216_r0 > 18'sd131071 ? 18'sd131071 : e216_r0;  // 39
  wire signed [41:0] e218 = 42'(mul_p1);  // 37
  wire signed [41:0] e219 = e218 <<< 0;  // 37
  wire signed [41:0] e220 = e199_r1[1] ? (e199_r1[0] ? e219 >>> 3 : e219 >>> 2) : (e199_r1[0] ? e219 >>> 1 : e219);  // 37
  wire signed [41:0] e221 = e201_r1[1] ? (e201_r1[0] ? e220 >>> 12 : e220 >>> 8) : (e201_r1[0] ? e220 >>> 4 : e220);  // 37
  wire signed [41:0] e222 = e203_r1[0] ? e221 >>> 16 : e221;  // 37
  wire signed [41:0] e223 = e222_r0 + 2'sd1;  // 38
  wire signed [40:0] e224 = e223 >>> 1;  // 38
  wire signed [18:0] e225 = 19'(e224);  // 38
  wire signed [17:0] e226 = e225_r0 < -19'sd131071 ? -19'sd131071 : e225_r0 > 18'sd131071 ? 18'sd131071 : e225_r0;  // 39
  wire signed [1:0] e227 = $signed({1'b0, e151_r0 == 1'sd0});  // 16
  wire signed [17:0] e228 = e227_r1[0] ? 1'sd0 : e208;  // 38
  wire signed [17:0] e229 = e227_r1[0] ? 18'sd131071 : e217;  // 39
  wire signed [17:0] e230 = e227_r1[0] ? 1'sd0 : e226;  // 39
  wire signed [34:0] e231 = 35'(mul_p1);  // 46
  wire signed [34:0] e232 = 35'(mul_p2);  // 46
  wire signed [35:0] e233 = e231 + e232;  // 46
  wire signed [34:0] e234 = 35'(mul_p1);  // 47
  wire signed [36:0] e235 = e233_r0 + e234;  // 47
  wire signed [1:0] e236 = $signed({1'b0, e235_r0 > -31'sd343597384});  // 48
  wire signed [12:0] e237 = e130_r0 < 0 ? -e130_r0 : e130_r0;  // 8
  wire signed [12:0] e238 = e131_r0 < 0 ? -e131_r0 : e131_r0;  // 8
  wire signed [1:0] e239 = $signed({1'b0, e237 > e238});  // 8
  wire signed [12:0] e240 = e239_r0[0] ? e237_r0 : e238_r0;  // 9
  wire signed [12:0] e241 = e132_r0 < 0 ? -e132_r0 : e132_r0;  // 8
  wire signed [1:0] e242 = $signed({1'b0, e240 > e241_r0});  // 9
  wire signed [12:0] e243 = e242[0] ? e240 : e241_r0;  // 9
  wire signed [4:0] e244 = e243_r0[11] ? 11 : e243_r0[10] ? 10 : 9;  // 10
  wire signed [3:0] e245 = 6'sd16 - e244;  // 10
  wire signed [2:0] e246 = $signed({1'b0, 2'(e245 >>> 0)});  // 10
  wire signed [15:0] e247 = e246_r0[1] ? (e246_r0[0] ? e130_r0 <<< 3 : e130_r0 <<< 2) : (e246_r0[0] ? e130_r0 <<< 1 : e130_r0);  // 11
  wire signed [1:0] e248 = $signed({1'b0, 1'(e245 >>> 2)});  // 10
  wire signed [17:0] e249 = e248_r0[0] ? e247 <<< 4 : e247;  // 11
  wire signed [17:0] e250 = 18'(e249);  // 11
  wire signed [15:0] e251 = e246_r0[1] ? (e246_r0[0] ? e131_r0 <<< 3 : e131_r0 <<< 2) : (e246_r0[0] ? e131_r0 <<< 1 : e131_r0);  // 11
  wire signed [17:0] e252 = e248_r0[0] ? e251 <<< 4 : e251;  // 11
  wire signed [17:0] e253 = 18'(e252);  // 11
  wire signed [15:0] e254 = e246_r0[1] ? (e246_r0[0] ? e132_r0 <<< 3 : e132_r0 <<< 2) : (e246_r0[0] ? e132_r0 <<< 1 : e132_r0);  // 11
  wire signed [17:0] e255 = e248_r0[0] ? e254 <<< 4 : e254;  // 11
  wire signed [17:0] e256 = 18'(e255);  // 11
  wire signed [34:0] e257 = 35'(mul_p0);  // 14
  wire signed [34:0] e258 = 35'(mul_p1);  // 14
  wire signed [35:0] e259 = e257 + e258;  // 14
  wire signed [34:0] e260 = 35'(mul_p2);  // 14
  wire signed [36:0] e261 = e259_r0 + e260_r0;  // 15
  wire signed [36:0] e262 = 37'(e261);  // 15
  wire signed [6:0] e263 = e262_r0[35] ? 35 : e262_r0[34] ? 34 : e262_r0[33] ? 33 : 32;  // 16
  wire signed [2:0] e264 = 7'sd35 - e263;  // 16
  wire signed [2:0] e265 = $signed({1'b0, 2'(e264 >>> 0)});  // 16
  wire signed [36:0] e266 = e265_r0[1] ? (e265_r0[0] ? e262_r0 <<< 3 : e262_r0 <<< 2) : (e265_r0[0] ? e262_r0 <<< 1 : e262_r0);  // 17
  wire signed [24:0] e267 = e266 >>> 12;  // 17
  wire signed [24:0] e268 = 25'(e267);  // 17
  wire signed [1:0] e269 = $signed({1'b0, 1'(e263 >>> 0)});  // 16
  wire signed [10:0] e270 = e269 <<< 9;  // 16
  wire signed [9:0] e271 = $signed({1'b0, 9'(e268 >>> 14)});  // 17
  wire signed [10:0] e272 = e270_r0 + e271;  // 17
  wire signed [38:0] e273 = $signed({1'b0, root_q0});  // 21
  wire signed [24:0] e274 = $signed({1'b0, 24'(e273 >>> 14)});  // 21
  wire signed [14:0] e275 = $signed({1'b0, 14'(e273 >>> 0)});  // 21
  wire signed [14:0] e276 = $signed({1'b0, 14'(e268 >>> 0)});  // 17
  wire signed [28:0] e277 = 29'(mul_p2);  // 25
  wire signed [14:0] e278 = e277 >>> 14;  // 25
  wire signed [24:0] e279 = e274_r0 - e278;  // 25
  wire signed [5:0] e280 = e263 >>> 1;  // 16
  wire signed [6:0] e281 = e280 + 6'sd24;  // 16
  wire signed [24:0] e282 = 25'(e279);  // 25
  wire signed [41:0] e283 = 42'(mul_p1);  // 32
  wire signed [5:0] e284 = e281_r0 - 6'sd17;  // 17
  wire signed [41:0] e285 = e283 <<< 0;  // 32
  wire signed [5:0] e286 = e284 + -2'sd1;  // 17
  wire signed [2:0] e287 = $signed({1'b0, 2'(e286 >>> 0)});  // 17
  wire signed [41:0] e288 = e287_r1[1] ? (e287_r1[0] ? e285 >>> 3 : e285 >>> 2) : (e287_r1[0] ? e285 >>> 1 : e285);  // 32
  wire signed [2:0] e289 = $signed({1'b0, 2'(e286 >>> 2)});  // 17
  wire signed [41:0] e290 = e289_r1[1] ? (e289_r1[0] ? e288 >>> 12 : e288 >>> 8) : (e289_r1[0] ? e288 >>> 4 : e288);  // 32
  wire signed [1:0] e291 = $signed({1'b0, 1'(e286 >>> 4)});  // 17
  wire signed [41:0] e292 = e291_r1[0] ? e290 >>> 16 : e290;  // 32
  wire signed [41:0] e293 = e292_r0 + 2'sd1;  // 33
  wire signed [40:0] e294 = e293 >>> 1;  // 33
  wire signed [18:0] e295 = 19'(e294);  // 33
  wire signed [17:0] e296 = e295_r0 < -19'sd131071 ? -19'sd131071 : e295_r0 > 18'sd131071 ? 18'sd131071 : e295_r0;  // 34
  wire signed [41:0] e297 = 42'(mul_p2);  // 32
  wire signed [41:0] e298 = e297 <<< 0;  // 32
  wire signed [41:0] e299 = e287_r1[1] ? (e287_r1[0] ? e298 >>> 3 : e298 >>> 2) : (e287_r1[0] ? e298 >>> 1 : e298);  // 32
  wire signed [41:0] e300 = e289_r1[1] ? (e289_r1[0] ? e299 >>> 12 : e299 >>> 8) : (e289_r1[0] ? e299 >>> 4 : e299);  // 32
  wire signed [41:0] e301 = e291_r1[0] ? e300 >>> 16 : e300;  // 32
  wire signed [41:0] e302 = e301_r0 + 2'sd1;  // 33
  wire signed [40:0] e303 = e302 >>> 1;  // 33
  wire signed [18:0] e304 = 19'(e303);  // 33
  wire signed [17:0] e305 = e304_r0 < -19'sd131071 ? -19'sd131071 : e304_r0 > 18'sd131071 ? 18'sd131071 : e304_r0;  // 34
  wire signed [41:0] e306 = 42'(mul_p0);  // 34
  wire signed [41:0] e307 = e306 <<< 0;  // 34
  wire signed [41:0] e308 = e287_r1[1] ? (e287_r1[0] ? e307 >>> 3 : e307 >>> 2) : (e287_r1[0] ? e307 >>> 1 : e307);  // 34
  wire signed [41:0] e309 = e289_r1[1] ? (e289_r1[0] ? e308 >>> 12 : e308 >>> 8) : (e289_r1[0] ? e308 >>> 4 : e308);  // 34
  wire signed [41:0] e310 = e291_r1[0] ? e309 >>> 16 : e309;  // 34
  wire signed [41:0] e311 = e310_r0 + 2'sd1;  // 35
  wire signed [40:0] e312 = e311 >>> 1;  // 35
  wire signed [18:0] e313 = 19'(e312);  // 35
  wire signed [17:0] e314 = e313_r0 < -19'sd131071 ? -19'sd131071 : e313_r0 > 18'sd131071 ? 18'sd131071 : e313_r0;  // 36
  wire signed [17:0] e315 = e236[0] ? e296_r1 : e228_r0;  // 48
  wire signed [17:0] e316 = e236[0] ? e305_r1 : e229_r0;  // 48
  wire signed [17:0] e317 = e236[0] ? e314_r0 : e230_r0;  // 48
  wire signed [41:0] e318 = 42'(mul_p0);  // 3
  wire signed [41:0] e319 = e318 + 16'sd16384;  // 3
  wire signed [26:0] e320 = e319 >>> 15;  // 3
  wire signed [27:0] e321 = i_L0_r0 + e320_r0;  // 4
  wire signed [24:0] e322 = e321_r0 < 1'sd0 ? 1'sd0 : e321_r0 > 25'sd16777215 ? 25'sd16777215 : e321_r0;  // 5
  wire signed [41:0] e323 = 42'(mul_p1);  // 3
  wire signed [41:0] e324 = e323 + 16'sd16384;  // 3
  wire signed [26:0] e325 = e324 >>> 15;  // 3
  wire signed [27:0] e326 = i_L1_r0 + e325_r0;  // 4
  wire signed [24:0] e327 = e326_r0 < 1'sd0 ? 1'sd0 : e326_r0 > 25'sd16777215 ? 25'sd16777215 : e326_r0;  // 5
  wire signed [41:0] e328 = 42'(mul_p2);  // 3
  wire signed [41:0] e329 = e328 + 16'sd16384;  // 3
  wire signed [26:0] e330 = e329 >>> 15;  // 3
  wire signed [27:0] e331 = i_L2_r0 + e330_r0;  // 4
  wire signed [24:0] e332 = e331_r0 < 1'sd0 ? 1'sd0 : e331_r0 > 25'sd16777215 ? 25'sd16777215 : e331_r0;  // 5

  // Held values, by the phase they are made in
  always_ff @(posedge aclk) begin
    if (ph[0]) begin
      e16_r0 <= e16;
      e18_r0 <= e18;
      e19_r0 <= e19;
      e20_r0 <= e20;
      e26_r0 <= e26;
      e30_r0 <= e30;
      e35_r0 <= e35;
      e37_r0 <= e37;
      e38_r0 <= e38;
      e39_r0 <= e39;
      e45_r0 <= e45;
      e49_r0 <= e49;
      e54_r0 <= e54;
      e56_r0 <= e56;
      e57_r0 <= e57;
      e58_r0 <= e58;
      e64_r0 <= e64;
      e68_r0 <= e68;
      e103_r0 <= e103;
      e105_r0 <= e105;
      e106_r0 <= e106;
      e107_r0 <= e107;
      e113_r0 <= e113;
      e117_r0 <= e117;
      e135_r0 <= e135;
      e136_r0 <= e136;
      e184_r0 <= e184;
      e188_r0 <= e188;
      e199_r0 <= e199; e199_r1 <= e199_r0;
      e201_r0 <= e201; e201_r1 <= e201_r0;
      e203_r0 <= e203; e203_r1 <= e203_r0;
      e204_r0 <= e204;
      e314_r0 <= e314;
      e315_r0 <= e315;
      e316_r0 <= e316;
      e317_r0 <= e317;
    end
    if (ph[1]) begin
      e21_r0 <= e21;
      e23_r0 <= e23;
      e24_r0 <= e24;
      e25_r0 <= e25;
      e27_r0 <= e27;
      e31_r0 <= e31;
      e40_r0 <= e40;
      e42_r0 <= e42;
      e43_r0 <= e43;
      e44_r0 <= e44;
      e46_r0 <= e46;
      e50_r0 <= e50;
      e59_r0 <= e59;
      e61_r0 <= e61;
      e62_r0 <= e62;
      e63_r0 <= e63;
      e65_r0 <= e65;
      e69_r0 <= e69;
      e86_r0 <= e86;
      e108_r0 <= e108;
      e110_r0 <= e110;
      e111_r0 <= e111;
      e112_r0 <= e112;
      e114_r0 <= e114;
      e118_r0 <= e118;
      e142_r0 <= e142;
      e143_r0 <= e143;
      e144_r0 <= e144;
      e207_r0 <= e207;
      e213_r0 <= e213;
      e222_r0 <= e222;
      e282_r0 <= e282;
    end
    if (ph[2]) begin
      e72_r0 <= e72;
      e73_r0 <= e73;
      e75_r0 <= e75;
      e79_r0 <= e79;
      e80_r0 <= e80;
      e82_r0 <= e82;
      e87_r0 <= e87;
      e89_r0 <= e89;
      e116_r0 <= e116;
      e120_r0 <= e120;
      e127_r0 <= e127;
      e128_r0 <= e128;
      e129_r0 <= e129;
      e145_r0 <= e145;
      e146_r0 <= e146;
      e147_r0 <= e147;
      e149_r0 <= e149;
      e216_r0 <= e216;
      e225_r0 <= e225;
      e228_r0 <= e228;
      e259_r0 <= e259;
      e260_r0 <= e260;
    end
    if (ph[3]) begin
      e151_r0 <= e151;
      e229_r0 <= e229;
      e230_r0 <= e230;
      e262_r0 <= e262;
      e320_r0 <= e320;
      e325_r0 <= e325;
      e330_r0 <= e330;
    end
    if (ph[4]) begin
      e2_r0 <= e2;
      e7_r0 <= e7;
      e12_r0 <= e12;
      e152_r0 <= e152;
      e186_r0 <= e186;
      e187_r0 <= e187;
      e227_r0 <= e227; e227_r1 <= e227_r0;
      e265_r0 <= e265;
      e270_r0 <= e270;
      e281_r0 <= e281;
      e321_r0 <= e321;
      e326_r0 <= e326;
      e331_r0 <= e331;
    end
    if (ph[5]) begin
      e4_r0 <= e4; e4_r1 <= e4_r0; e4_r2 <= e4_r1; e4_r3 <= e4_r2;
      e9_r0 <= e9; e9_r1 <= e9_r0; e9_r2 <= e9_r1; e9_r3 <= e9_r2;
      e14_r0 <= e14; e14_r1 <= e14_r0; e14_r2 <= e14_r1; e14_r3 <= e14_r2;
      e123_r0 <= e123;
      e124_r0 <= e124;
      e157_r0 <= e157;
      e158_r0 <= e158;
      e162_r0 <= e162;
      e166_r0 <= e166;
      e272_r0 <= e272;
      e276_r0 <= e276;
      e287_r0 <= e287; e287_r1 <= e287_r0;
      e289_r0 <= e289; e289_r1 <= e289_r0;
      e291_r0 <= e291; e291_r1 <= e291_r0;
      e322_r0 <= e322; e322_r1 <= e322_r0; e322_r2 <= e322_r1; e322_r3 <= e322_r2;
      e327_r0 <= e327; e327_r1 <= e327_r0; e327_r2 <= e327_r1; e327_r3 <= e327_r2;
      e332_r0 <= e332; e332_r1 <= e332_r0; e332_r2 <= e332_r1; e332_r3 <= e332_r2;
    end
    if (ph[6]) begin
      e77_r0 <= e77;
      e81_r0 <= e81;
      e125_r0 <= e125;
      e160_r0 <= e160; e160_r1 <= e160_r0;
      e164_r0 <= e164; e164_r1 <= e164_r0;
      e168_r0 <= e168; e168_r1 <= e168_r0;
    end
    if (ph[7]) begin
      e78_r0 <= e78;
      e84_r0 <= e84;
      e91_r0 <= e91;
      e130_r0 <= e130; e130_r1 <= e130_r0; e130_r2 <= e130_r1; e130_r3 <= e130_r2;
      e131_r0 <= e131; e131_r1 <= e131_r0; e131_r2 <= e131_r1; e131_r3 <= e131_r2;
      e132_r0 <= e132; e132_r1 <= e132_r0; e132_r2 <= e132_r1; e132_r3 <= e132_r2;
    end
    if (ph[8]) begin
      e85_r0 <= e85;
      e92_r0 <= e92;
      e95_r0 <= e95;
      e194_r0 <= e194;
      e237_r0 <= e237;
      e238_r0 <= e238;
      e239_r0 <= e239;
      e241_r0 <= e241;
      e292_r0 <= e292;
      e301_r0 <= e301;
    end
    if (ph[9]) begin
      e98_r0 <= e98;
      e101_r0 <= e101;
      e139_r0 <= e139;
      e171_r0 <= e171;
      e172_r0 <= e172;
      e243_r0 <= e243;
      e274_r0 <= e274;
      e275_r0 <= e275;
      e295_r0 <= e295;
      e304_r0 <= e304;
    end
    if (ph[10]) begin
      e140_r0 <= e140;
      e141_r0 <= e141;
      e174_r0 <= e174;
      e233_r0 <= e233;
      e246_r0 <= e246;
      e248_r0 <= e248;
      e296_r0 <= e296; e296_r1 <= e296_r0;
      e305_r0 <= e305; e305_r1 <= e305_r0;
      e310_r0 <= e310;
    end
    if (ph[11]) begin
      i_at0_r0 <= i_at0;
      i_at1_r0 <= i_at1;
      i_at2_r0 <= i_at2;
      i_d0_r0 <= i_d0; i_d0_r1 <= i_d0_r0; i_d0_r2 <= i_d0_r1; i_d0_r3 <= i_d0_r2;
      i_d1_r0 <= i_d1; i_d1_r1 <= i_d1_r0; i_d1_r2 <= i_d1_r1; i_d1_r3 <= i_d1_r2;
      i_d2_r0 <= i_d2; i_d2_r1 <= i_d2_r0; i_d2_r2 <= i_d2_r1; i_d2_r3 <= i_d2_r2;
      i_t_r0 <= i_t;
      i_u_r0 <= i_u;
      i_v_r0 <= i_v;
      i_n0a_r0 <= i_n0a;
      i_n0b_r0 <= i_n0b;
      i_n1a_r0 <= i_n1a;
      i_n1b_r0 <= i_n1b;
      i_n2a_r0 <= i_n2a;
      i_n2b_r0 <= i_n2b;
      i_ng_a_r0 <= i_ng_a;
      i_ng_b_r0 <= i_ng_b;
      i_c0_r0 <= i_c0;
      i_c1_r0 <= i_c1;
      i_c2_r0 <= i_c2;
      i_thr0_r0 <= i_thr0;
      i_thr1_r0 <= i_thr1;
      i_thr2_r0 <= i_thr2;
      i_L0_r0 <= i_L0;
      i_L1_r0 <= i_L1;
      i_L2_r0 <= i_L2;
      e133_r0 <= e133;
      e177_r0 <= e177;
      e182_r0 <= e182;
      e193_r0 <= e193;
      e235_r0 <= e235;
      e250_r0 <= e250; e250_r1 <= e250_r0;
      e253_r0 <= e253; e253_r1 <= e253_r0;
      e256_r0 <= e256; e256_r1 <= e256_r0;
      e313_r0 <= e313;
    end
  end

  // What the shared units are asked in each phase
  always_ff @(posedge aclk) begin
    case (phn)
      0: begin mul_a0 <= 25'(i_c0_r0); mul_b0 <= 18'(i_thr0_r0); end
      1: begin mul_a0 <= 25'(i_t_r0); mul_b0 <= 18'(i_d0_r0); end
      2: begin mul_a0 <= 25'(i_d0_r0); mul_b0 <= 18'(e116); end
      3: begin mul_a0 <= 25'(e73_r0); mul_b0 <= 18'(i_u_r0); end
      4: begin mul_a0 <= 25'(e82_r0); mul_b0 <= 18'(i_v_r0); end
      5: begin mul_a0 <= 25'(e187_r0); mul_b0 <= 18'(e188_r0); end
      6: begin mul_a0 <= 25'(e160); mul_b0 <= 18'(e160); end
      7: begin mul_a0 <= 25'(e282_r0); mul_b0 <= 18'(e256_r1); end
      8: begin mul_a0 <= 25'(e95); mul_b0 <= 18'(e130_r0); end
      9: begin mul_a0 <= 25'(e98); mul_b0 <= 18'(e131_r0); end
      10: begin mul_a0 <= 25'(e194_r0); mul_b0 <= 18'(e164_r1); end
      11: begin mul_a0 <= 25'(e250); mul_b0 <= 18'(e250); end
      default: begin mul_a0 <= 'x; mul_b0 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a1 <= 25'(i_c1_r0); mul_b1 <= 18'(i_thr1_r0); end
      1: begin mul_a1 <= 25'(i_t_r0); mul_b1 <= 18'(i_d1_r0); end
      2: begin mul_a1 <= 25'(i_d1_r0); mul_b1 <= 18'(e120); end
      3: begin mul_a1 <= 25'(e75_r0); mul_b1 <= 18'(i_v_r0); end
      4: begin mul_a1 <= 25'(i_u_r0); mul_b1 <= 18'(e87_r0); end
      5: begin mul_a1 <= 25'(e282_r0); mul_b1 <= 18'(e250_r1); end
      6: begin mul_a1 <= 25'(e164); mul_b1 <= 18'(e164); end
      7: begin mul_a1 <= 25'(e228_r0); mul_b1 <= 18'(i_d0_r3); end
      8: begin mul_a1 <= 25'(e230_r0); mul_b1 <= 18'(i_d2_r3); end
      9: begin mul_a1 <= 25'(e101); mul_b1 <= 18'(e132_r0); end
      10: begin mul_a1 <= 25'(e194_r0); mul_b1 <= 18'(e168_r1); end
      11: begin mul_a1 <= 25'(e253); mul_b1 <= 18'(e253); end
      default: begin mul_a1 <= 'x; mul_b1 <= 'x; end
    endcase
    case (phn)
      0: begin mul_a2 <= 25'(i_c2_r0); mul_b2 <= 18'(i_thr2_r0); end
      1: begin mul_a2 <= 25'(i_t_r0); mul_b2 <= 18'(i_d2_r0); end
      2: begin mul_a2 <= 25'(i_d2_r0); mul_b2 <= 18'(e110_r0); end
      3: begin mul_a2 <= 25'(e80_r0); mul_b2 <= 18'(i_u_r0); end
      4: begin mul_a2 <= 25'(i_v_r0); mul_b2 <= 18'(e89_r0); end
      5: begin mul_a2 <= 25'(e282_r0); mul_b2 <= 18'(e253_r1); end
      6: begin mul_a2 <= 25'(e168); mul_b2 <= 18'(e168); end
      7: begin mul_a2 <= 25'(e229_r0); mul_b2 <= 18'(i_d1_r3); end
      9: begin mul_a2 <= 25'(e194_r0); mul_b2 <= 18'(e160_r1); end
      10: begin mul_a2 <= 25'(e275_r0); mul_b2 <= 18'(e276_r0); end
      11: begin mul_a2 <= 25'(e256); mul_b2 <= 18'(e256); end
      default: begin mul_a2 <= 'x; mul_b2 <= 'x; end
    endcase
    case (phn)
      1: root_a0 <= 10'(e184_r0);
      6: root_a0 <= 10'(e272_r0);
      default: root_a0 <= 'x;
    endcase
  end

  logic [M_W-1:0] res;
  logic           done;
  always_ff @(posedge aclk) begin
    done <= aresetn && ph[1] && v[4];
    res  <= {tag[4],
             25'(e332_r3),
             25'(e327_r3),
             25'(e322_r3),
             13'(e132_r3),
             13'(e131_r3),
             13'(e130_r3),
             18'(e317_r0),
             18'(e316_r0),
             18'(e315_r0),
             21'(e14_r3),
             21'(e9_r3),
             21'(e4_r3)};
  end
  fifo_lutram #(.W(M_W), .D(PLACES)) u_out (
    .clk(aclk), .resetn(aresetn), .push(done), .d(res), .full(),
    .valid(m_axis_tvalid), .q(m_axis_tdata), .pop(give));

endmodule
`default_nettype wire
