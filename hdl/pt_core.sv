`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// pt_core -- the path tracer: pixels in, the light of one path each out, in any order.
// path_q of pt/preview.cpp, bit for bit.
//
//   camera -> setup -> traverse -> hit  -> aim -> Lane -> bounce --+
//               |  ^       |                ^                      |
//               |  |       +-> miss --------+ floor                |
//               |  +-------------------------------- next ray -----+
//               +----------> miss -> sky: done
//
// A path is a tag. What it owns lies in LUT RAMs addressed by the tag, each written by
// one stage and copied for each stage that reads it. The stages pass tags.
//
// It cannot lock up: the queue in front of setup has a place for every path, so what
// comes round the loop is always taken, and nothing else runs in a circle. The same
// goes for the queue in front of miss.
//
// The scene, tables, materials and settings come through the host port, before the
// first pixel or while nothing is inside. See the localparams for who gets what.
// ============================================================================
module pt_core
  import pt_ports_pkg::*;
  #(
    parameter integer PATHS   = 128,     // power of two
    parameter integer RAYS    = 64,      // of them inside the traversal unit
    parameter integer NODE_AW = 11,
    parameter integer TRI_AW  = 13,
    parameter integer USER_W  = 10       // comes back with the path
  )
  (
    input  wire          aclk, aresetn,

    input  wire          host_we,
    input  wire  [3:0]   host_sel,
    input  wire  [13:0]  host_addr,
    input  wire  [211:0] host_data,

    // {user, paths this pixel has had, row, column}
    input  wire          s_axis_tvalid,
    input  wire  [35+USER_W:0]  s_axis_tdata,
    output wire          s_axis_tready,

    // {user, what it met first, light zyx, row, column}. Light has 20 fractional bits. The
    // first is a material, FLOOR or SKY.
    output wire          m_axis_tvalid,
    output wire  [97+USER_W:0]  m_axis_tdata,
    input  wire          m_axis_tready
  );

  localparam logic [3:0] AT_NODE = 0, AT_TRI = 1, AT_SHADE = 2, AT_SKY = 3, AT_FOG = 4, AT_RIPPLE = 5,
                         AT_GLOSS = 6, AT_LIGHT = 7, AT_SURFACE = 8, AT_SETTING = 9;
  localparam logic [5:0] FLOOR = 6'd63, SKY = 6'd62;

  localparam int TW = $clog2(PATHS), KW = 3;
  typedef logic [TW-1:0] tag_t;
  typedef logic [KW-1:0] k_t;
  typedef logic [2:0][16:0] thr_t;       // 15 fractional bits
  typedef logic [2:0][23:0] rad_t;       // 20
  typedef logic [2:0][23:0] pos_t;
  typedef logic [2:0][17:0] unit_t;
  localparam thr_t WHOLE = {3{17'h08000}};

  // --------------------------------------------------------------------------
  // The host's side
  // --------------------------------------------------------------------------
  logic         h_we;
  logic [3:0]   h_sel;
  logic [13:0]  h_addr;
  logic [211:0] h_data;
  always_ff @(posedge aclk) begin
    h_we <= host_we && aresetn; h_sel <= host_sel; h_addr <= host_addr; h_data <= host_data;
  end

  logic [71:0] setting [0:11];
  always_ff @(posedge aclk) if (h_we && h_sel == AT_SETTING) setting[h_addr[3:0]] <= h_data[71:0];
  wire [53:0] box_lo = setting[0][53:0], box_hi = setting[1][53:0];
  wire pos_t  eye    = setting[2];
  wire pos_t  cam_w  = setting[3];
  wire unit_t cam_r  = setting[4][53:0];
  wire unit_t cam_u  = setting[5][53:0];
  wire [9:0]  cam_width = setting[6][9:0], cam_height = setting[6][19:10];
  wire k_t    bounces = setting[7][KW-1:0];
  wire [16:0] lift    = setting[7][KW +: 17];
  wire [23:0] floor_y = setting[8][23:0];
  wire [17:0] kx = setting[9][17:0],  kz = setting[10][17:0];
  wire [31:0] cx = setting[9][49:18], cz = setting[10][49:18];
  wire rad_t  floor_last = setting[11];

  // --------------------------------------------------------------------------
  // Camera, and a tag for the path
  // --------------------------------------------------------------------------
  pt_camera_in_t  cam_in;
  pt_camera_out_t cam;
  logic           cam_v;
  wire [USER_W-1:0] cam_user;
  wire            cam_ready;
  always_comb begin
    cam_in.i = {1'b0, s_axis_tdata[9:0]}; cam_in.j = {1'b0, s_axis_tdata[19:10]}; cam_in.index = {1'b0, s_axis_tdata[35:20]};
  end
  pt_camera #(.TAG_W(USER_W)) u_camera (
    .aclk(aclk), .aresetn(aresetn),
    .cam_width({1'b0, cam_width}), .cam_height({1'b0, cam_height}),
    .cam_w0(cam_w[0]), .cam_w1(cam_w[1]), .cam_w2(cam_w[2]), .cam_r0(cam_r[0]), .cam_r1(cam_r[1]), .cam_r2(cam_r[2]),
    .cam_u0(cam_u[0]), .cam_u1(cam_u[1]), .cam_u2(cam_u[2]),
    .s_axis_tvalid(s_axis_tvalid), .s_axis_tdata({s_axis_tdata[36 +: USER_W], cam_in}), .s_axis_tready(s_axis_tready),
    .m_axis_tvalid(cam_v), .m_axis_tdata({cam_user, cam}), .m_axis_tready(cam_ready));

  logic [TW:0] fresh;                    // tags never used yet, then those handed back
  wire         back_v, done, freed_v;
  tag_t        freed, done_tag;
  wire         free_v   = !fresh[TW] || freed_v;
  wire tag_t   free_tag = fresh[TW] ? freed : fresh[TW-1:0];
  assign cam_ready = free_v && !back_v;
  wire start = cam_v && cam_ready;
  always_ff @(posedge aclk)
    if (!aresetn) fresh <= '0;
    else if (start && !fresh[TW]) fresh <= fresh + 1'b1;
  fifo_lutram #(.W(TW), .D(PATHS)) u_free (.clk(aclk), .resetn(aresetn), .push(done), .d(done_tag), .full(),
    .valid(freed_v), .q(freed), .pop(start && fresh[TW]));

  wire [35:0] pix_new = {cam.index[15:0], cam.j[9:0], cam.i[9:0]};

  // --------------------------------------------------------------------------
  // The ray to trace next: a new path's, or one that bounced. Then setup.
  // --------------------------------------------------------------------------
  tag_t  back_tag;
  k_t    back_k;
  pos_t  back_o;
  unit_t back_d;
  // A clock of its own: four wide memories hang on it.
  logic        ray_we, pix_we;
  tag_t        ray_tag;
  k_t          ray_k;
  pos_t        ray_o;
  unit_t       ray_d;
  logic [35:0] ray_pix;
  logic [USER_W-1:0] ray_user;
  always_ff @(posedge aclk) begin
    ray_we  <= aresetn && (start || back_v);
    pix_we  <= aresetn && start;
    ray_tag <= back_v ? back_tag : free_tag;
    ray_k   <= back_v ? back_k + 1'b1 : '0;
    ray_o   <= back_v ? back_o : eye;
    ray_d   <= back_v ? back_d : cam.d;
    ray_pix <= pix_new;
    ray_user <= cam_user;
  end

  wire  rayq_v, sr_v, sr_ready, rayq_pop;
  tag_t rayq_tag, sr_tag;
  fifo_lutram #(.W(TW), .D(PATHS)) u_rayq (.clk(aclk), .resetn(aresetn), .push(ray_we), .d(ray_tag), .full(),
    .valid(rayq_v), .q(rayq_tag), .pop(rayq_v && rayq_pop));
  slot #(.W(TW)) u_sr (.clk(aclk), .resetn(aresetn), .s_valid(rayq_v), .s_data(rayq_tag), .s_ready(rayq_pop),
    .m_valid(sr_v), .m_data(sr_tag), .m_ready(sr_ready));
  wire [125:0] sr_ray;
  lutram #(.W(126), .D(PATHS)) u_ray_setup (.clk(aclk), .we(ray_we), .wa(ray_tag), .d({ray_d, ray_o}), .ra(sr_tag), .q(sr_ray));

  localparam int SU_W = TW + 1 + 30 + 3 + 75 + 108;
  wire            sq_v, sq_ready, su_v, su_ready;
  wire [SU_W-1:0] sq, su;
  pt_ray_setup #(.TAG_W(TW)) u_setup (
    .aclk(aclk), .aresetn(aresetn), .box_lo(box_lo), .box_hi(box_hi),
    .s_axis_tvalid(sr_v), .s_axis_tdata({sr_tag, sr_ray}), .s_axis_tready(sr_ready),
    .m_axis_tvalid(sq_v), .m_axis_tdata(sq), .m_axis_tready(sq_ready));
  slot #(.W(SU_W)) u_su (.clk(aclk), .resetn(aresetn), .s_valid(sq_v), .s_data(sq), .s_ready(sq_ready),
    .m_valid(su_v), .m_data(su), .m_ready(su_ready));
  wire tag_t       su_tag = su[SU_W-1 -: TW];
  wire             su_in  = su[SU_W-1-TW];
  wire unit_t      su_at  = su[53:0];
  wire [24:0]      su_inv = su[108 + 25 +: 25];          // 1/d down, and whether it is flat
  wire             su_flat = su[108 + 75 + 1];

  // --------------------------------------------------------------------------
  // Traversal
  // --------------------------------------------------------------------------
  localparam int TS_W = ((TW + 216 + 7) / 8) * 8, TM_W = ((TW + 65 + 7) / 8) * 8;
  wire            tr_s_ready, tr_v, tr_ready;
  wire [TM_W-1:0] tr;
  axis_bvh_traverse #(.RAYS(RAYS), .NODE_AW(NODE_AW), .TRI_AW(TRI_AW), .TAG_W(TW)) u_traverse (
    .aclk(aclk), .aresetn(aresetn),
    .node_we(h_we && h_sel == AT_NODE), .tri_we(h_we && h_sel == AT_TRI), .mem_addr(h_addr[12:0]), .mem_data(h_data),
    .s_axis_tvalid(su_v && su_in), .s_axis_tdata(TS_W'({su_tag, su[SU_W-TW-2:0]})), .s_axis_tready(tr_s_ready),
    .m_axis_tvalid(tr_v), .m_axis_tdata(tr), .m_axis_tready(tr_ready));
  wire       tr_hit = tr[64];
  wire tag_t tr_tag = tr[65 +: TW];

  // What met nothing, from either; the traversal's first
  wire  tr_miss = tr_v && !tr_hit;
  wire  su_miss = su_v && !su_in && !tr_miss;
  wire  missq_v, missq_pop, sm_v, sm_ready, hitq_full, hitq_some, hitq_next, hitq_v, hitq_pop;
  tag_t missq_tag, sm_tag;
  assign su_ready = su_in ? tr_s_ready : !tr_miss;
  assign tr_ready = !tr_hit || !hitq_full;
  fifo_lutram #(.W(TW), .D(PATHS)) u_missq (.clk(aclk), .resetn(aresetn), .push(tr_miss || su_miss), .d(tr_miss ? tr_tag : su_tag), .full(),
    .valid(missq_v), .q(missq_tag), .pop(missq_v && missq_pop));
  slot #(.W(TW)) u_sm (.clk(aclk), .resetn(aresetn), .s_valid(missq_v), .s_data(missq_tag), .s_ready(missq_pop),
    .m_valid(sm_v), .m_data(sm_tag), .m_ready(sm_ready));

  localparam int HQ_W = TW + 64;
  wire [HQ_W-1:0] hq_head, hq;
  fifo_lutram #(.W(HQ_W), .D(16)) u_hitq (.clk(aclk), .resetn(aresetn), .push(tr_v && tr_hit && !hitq_full), .d({tr_tag, tr[63:0]}), .full(hitq_full),
    .valid(hitq_some), .q(hq_head), .pop(hitq_some && hitq_next));
  slot #(.W(HQ_W)) u_hq (.clk(aclk), .resetn(aresetn), .s_valid(hitq_some), .s_data(hq_head), .s_ready(hitq_next),
    .m_valid(hitq_v), .m_data(hq), .m_ready(hitq_pop));

  // --------------------------------------------------------------------------
  // Miss
  // --------------------------------------------------------------------------
  // Written further down: thr by the bounce, L where the last surface was joined.
  wire   thr_we, surf_we;
  tag_t  jn_tag;
  thr_t  back_thr;
  rad_t  jn_L;

  k_t     sm_k;
  pos_t   sm_o;
  unit_t  sm_d;
  thr_t   sm_thr;
  rad_t   sm_L;
  wire [24:0] sm_inv;
  wire        sm_flat;
  lutram #(.W(KW + 126), .D(PATHS)) u_ray_miss (.clk(aclk), .we(ray_we), .wa(ray_tag), .d({ray_k, ray_d, ray_o}), .ra(sm_tag), .q({sm_k, sm_d, sm_o}));
  lutram #(.W(26), .D(PATHS)) u_inv (.clk(aclk), .we(su_v), .wa(su_tag), .d({su_flat, su_inv}), .ra(sm_tag), .q({sm_flat, sm_inv}));
  lutram #(.W(51), .D(PATHS)) u_thr_miss (.clk(aclk), .we(thr_we), .wa(back_tag), .d(back_thr), .ra(sm_tag), .q(sm_thr));
  lutram #(.W(72), .D(PATHS)) u_L_miss (.clk(aclk), .we(surf_we), .wa(jn_tag), .d(jn_L), .ra(sm_tag), .q(sm_L));

  pt_miss_in_t  miss_in;
  pt_miss_out_t miss;
  wire          miss_v, miss_ready, miss_down;
  k_t           miss_k;
  tag_t         miss_tag;
  always_comb begin
    miss_in = '0;
    miss_in.o = sm_o; miss_in.d = sm_d; miss_in.invd = sm_inv;
    miss_in.flat = {1'b0, sm_flat}; miss_in.last = {1'b0, sm_k == bounces};
    for (int a = 0; a < 3; a++) begin
      miss_in.thr[a] = {1'b0, sm_k == 0 ? WHOLE[a] : sm_thr[a]};
      miss_in.L[a]   = {1'b0, sm_k == 0 ? 24'd0 : sm_L[a]};
    end
  end
  pt_miss #(.TAG_W(1 + KW + TW)) u_miss (
    .aclk(aclk), .aresetn(aresetn),
    .floor_y(floor_y), .kx(kx), .cx({1'b0, cx}), .kz(kz), .cz({1'b0, cz}),
    .floor_last0({1'b0, floor_last[0]}), .floor_last1({1'b0, floor_last[1]}), .floor_last2({1'b0, floor_last[2]}),
    .sky_we(h_we && h_sel == AT_SKY), .fog_we(h_we && h_sel == AT_FOG), .ripple_we(h_we && h_sel == AT_RIPPLE), .gloss_we(h_we && h_sel == AT_GLOSS),
    .mem_addr(h_addr), .mem_data(h_data[35:0]),
    .s_axis_tvalid(sm_v), .s_axis_tdata({sm_d[1][17], sm_k, sm_tag, miss_in}), .s_axis_tready(sm_ready),
    .m_axis_tvalid(miss_v), .m_axis_tdata({miss_down, miss_k, miss_tag, miss}), .m_axis_tready(miss_ready));

  // --------------------------------------------------------------------------
  // Hit. The next one stands still in u_hq while its shading word is read: seven
  // clocks at most of the twelve that pt_hit takes.
  // --------------------------------------------------------------------------
  wire tag_t   hq_tag = hq[64 +: TW];
  wire [12:0]  hq_tri = hq[25 +: 13];
  wire [93:0]  record;                   // {material, ng, n of corners 2, 1, 0}, each {b, a} of 11 bits
  wire [5:0]   hq_mat = record[93:88];
  k_t          hq_k;
  unit_t       hq_d, hq_at;
  thr_t        hq_thr;
  rad_t        hq_L, mat_emit, mat_last;
  ram_2clk #(.W(94), .AW(TRI_AW)) u_record (.clk(aclk), .we(h_we && h_sel == AT_SHADE), .waddr(h_addr[TRI_AW-1:0]), .d(h_data[93:0]),
    .raddr(hq_tri[TRI_AW-1:0]), .q(record));
  lutram #(.W(144), .D(64)) u_mat_light (.clk(aclk), .we(h_we && h_sel == AT_LIGHT), .wa(h_addr[5:0]), .d(h_data[143:0]), .ra(hq_mat), .q({mat_last, mat_emit}));
  lutram #(.W(KW + 54), .D(PATHS)) u_ray_hit (.clk(aclk), .we(ray_we), .wa(ray_tag), .d({ray_k, ray_d}), .ra(hq_tag), .q({hq_k, hq_d}));
  lutram #(.W(54), .D(PATHS)) u_at (.clk(aclk), .we(su_v), .wa(su_tag), .d(su_at), .ra(hq_tag), .q(hq_at));
  lutram #(.W(51), .D(PATHS)) u_thr_hit (.clk(aclk), .we(thr_we), .wa(back_tag), .d(back_thr), .ra(hq_tag), .q(hq_thr));
  lutram #(.W(72), .D(PATHS)) u_L_hit (.clk(aclk), .we(surf_we), .wa(jn_tag), .d(jn_L), .ra(hq_tag), .q(hq_L));

  typedef struct packed { logic last; thr_t thr; logic [5:0] mat; k_t k; tag_t tag; } hit_tag_t;
  pt_hit_in_t  hit_next, hit_in;
  pt_hit_out_t hit;
  hit_tag_t    hit_next_tag, hit_in_tag, hit_tag;
  logic [2:0]  hq_age;
  wire         hit_s_ready, hit_v, hit_ready;
  wire         hit_s_valid = hq_age == 3'd4;
  assign hitq_pop = hit_s_valid && hit_s_ready;
  always_comb begin
    hit_next_tag = '{last: hq_k == bounces, thr: hq_k == 0 ? WHOLE : hq_thr, mat: hq_mat, k: hq_k, tag: hq_tag};
    hit_next = '0;
    hit_next.at = hq_at; hit_next.d = hq_d;
    hit_next.t = $bits(hit_next.t)'(hq[24:0]); hit_next.u = $bits(hit_next.u)'(hq[38 +: 13]); hit_next.v = $bits(hit_next.v)'(hq[51 +: 13]);
    hit_next.n0a = {1'b0, record[0 +: 11]};  hit_next.n0b = {1'b0, record[11 +: 11]};
    hit_next.n1a = {1'b0, record[22 +: 11]}; hit_next.n1b = {1'b0, record[33 +: 11]};
    hit_next.n2a = {1'b0, record[44 +: 11]}; hit_next.n2b = {1'b0, record[55 +: 11]};
    hit_next.ng_a = {1'b0, record[66 +: 11]}; hit_next.ng_b = {1'b0, record[77 +: 11]};
    for (int a = 0; a < 3; a++) begin
      hit_next.c[a]   = {1'b0, hq_k == bounces ? mat_last[a] : mat_emit[a]};
      hit_next.thr[a] = {1'b0, hit_next_tag.thr[a]};
      hit_next.L[a]   = {1'b0, hq_k == 0 ? 24'd0 : hq_L[a]};
    end
  end
  always_ff @(posedge aclk) begin
    if (!aresetn || !hitq_v || hitq_pop) hq_age <= '0;
    else if (hq_age != 3'd4)             hq_age <= hq_age + 1'b1;
    if (hq_age == 3'd3) begin hit_in <= hit_next; hit_in_tag <= hit_next_tag; end
  end
  pt_hit #(.TAG_W($bits(hit_tag_t))) u_hit (
    .aclk(aclk), .aresetn(aresetn),
    .s_axis_tvalid(hit_s_valid), .s_axis_tdata({hit_in_tag, hit_in}), .s_axis_tready(hit_s_ready),
    .m_axis_tvalid(hit_v), .m_axis_tdata({hit_tag, hit}), .m_axis_tready(hit_ready));

  // --------------------------------------------------------------------------
  // The surface, from either; hits first. Then aim.
  // --------------------------------------------------------------------------
  typedef struct packed {
    logic [17:0] alpha; logic [16:0] a2;                 // the floor's own; a material's are looked up
    rad_t L; thr_t thr; logic [2:0][12:0] ng; unit_t n; pos_t p; logic [5:0] mat; k_t k; tag_t tag;
  } surface_t;
  surface_t from_hit, from_miss, jn;
  wire hit_on  = hit_v && !hit_tag.last, miss_on = miss_v && miss.live[0];
  wire join_ready, jn_v, aim_s_ready;
  always_comb begin
    from_hit  = '{alpha: '0, a2: '0, L: '0, thr: hit_tag.thr, ng: hit.ng, n: hit.n, p: '0, mat: hit_tag.mat, k: hit_tag.k, tag: hit_tag.tag};
    from_miss = '{alpha: miss.alpha[17:0], a2: miss.a2[16:0], L: '0, thr: '0, ng: {13'd0, 13'd2048, 13'd0}, n: {18'd0, 18'h1ffff, 18'd0},
                  p: miss.p, mat: FLOOR, k: miss_k, tag: miss_tag};
    for (int a = 0; a < 3; a++) begin
      from_hit.p[a] = 24'($signed(hit.p[a]));
      from_hit.L[a] = hit.L[a][23:0]; from_miss.L[a] = miss.L[a][23:0]; from_miss.thr[a] = miss.thr[a][16:0];
    end
  end
  slot #(.W($bits(surface_t))) u_join (.clk(aclk), .resetn(aresetn), .s_valid(hit_on || miss_on), .s_data(hit_on ? from_hit : from_miss), .s_ready(join_ready),
    .m_valid(jn_v), .m_data(jn), .m_ready(aim_s_ready));
  assign surf_we = jn_v;                 // more than once does no harm
  assign jn_tag = jn.tag;
  assign jn_L = jn.L;

  unit_t       jn_d;
  wire [35:0]  jn_pix;
  wire         mat_two;
  wire [31:0]  mat_alpha;
  wire [16:0]  mat_a2;
  lutram #(.W(54), .D(PATHS)) u_ray_aim (.clk(aclk), .we(ray_we), .wa(ray_tag), .d(ray_d), .ra(jn.tag), .q(jn_d));
  lutram #(.W(36), .D(PATHS)) u_pix_aim (.clk(aclk), .we(pix_we), .wa(ray_tag), .d(ray_pix), .ra(jn.tag), .q(jn_pix));
  lutram #(.W(50), .D(64)) u_mat_gloss (.clk(aclk), .we(h_we && h_sel == AT_SURFACE), .wa(h_addr[5:0]), .d(h_data[151:102]), .ra(jn.mat), .q({mat_two, mat_alpha, mat_a2}));
  wire         jn_floor = jn.mat == FLOOR;
  wire [31:0]  jn_alpha = jn_floor ? {jn.alpha, 14'd0} : mat_alpha;
  wire [16:0]  jn_a2    = jn_floor ? jn.a2 : mat_a2;

  typedef struct packed { logic [31:0] alpha; tag_t tag; } aim_tag_t;
  pt_aim_in_t  aim_in;
  pt_aim_out_t aim;
  aim_tag_t    aim_tag;
  wire         aim_v, aim_ready;
  always_comb begin
    aim_in = '0;
    aim_in.p = jn.p; aim_in.n = jn.n; aim_in.ng = jn.ng; aim_in.d = jn_d;
    aim_in.key = {1'b0, jn_pix[19:0], jn.k}; aim_in.index = {1'b0, jn_pix[35:20]}; aim_in.two = {1'b0, mat_two};
  end
  pt_aim #(.TAG_W($bits(aim_tag_t))) u_aim (
    .aclk(aclk), .aresetn(aresetn), .lift({1'b0, lift}),
    .s_axis_tvalid(jn_v), .s_axis_tdata({jn_alpha, jn.tag, aim_in}), .s_axis_tready(aim_s_ready),
    .m_axis_tvalid(aim_v), .m_axis_tdata({aim_tag, aim}), .m_axis_tready(aim_ready));

  // --------------------------------------------------------------------------
  // The Command, one Sample each, and the tags of those in the Lane
  // --------------------------------------------------------------------------
  logic [1:0]  beat;
  logic [63:0] cmd;
  wire         cmd_ready, cmdq_full, cmdq_v, lane_v, lane_ready, lane_last;
  wire         cmd_v    = aim_v && !cmdq_full;
  wire         cmd_last = aim.matte[0] || beat == 2'd2;
  wire [31:0]  lane_word;
  tag_t        cmdq_tag;
  assign aim_ready = cmd_v && cmd_ready && cmd_last;
  always_comb
    case (beat)
      2'd0:    cmd = {aim.start[15:0], 16'd0, aim.seed[31:0]};     // 0 Samples after the first
      2'd1:    cmd = {aim.wo[1], 14'd0, aim.wo[0], 14'd0};
      default: cmd = {aim_tag.alpha, aim.wo[2], 14'd0};
    endcase
  always_ff @(posedge aclk)
    if (!aresetn) beat <= '0;
    else if (cmd_v && cmd_ready) beat <= cmd_last ? 2'd0 : beat + 1'b1;
  axis_ggx_control u_lane (
    .s00_axis_aclk(aclk), .s00_axis_aresetn(aresetn), .s00_axis_tvalid(cmd_v), .s00_axis_tdata(cmd), .s00_axis_tstrb('1),
    .s00_axis_tlast(cmd_last), .s00_axis_tready(cmd_ready),
    .m00_axis_aclk(aclk), .m00_axis_aresetn(aresetn), .m00_axis_tvalid(lane_v), .m00_axis_tdata(lane_word), .m00_axis_tstrb(),
    .m00_axis_tlast(lane_last), .m00_axis_tready(lane_ready));
  fifo_lutram #(.W(TW), .D(PATHS)) u_cmdq (.clk(aclk), .resetn(aresetn), .push(aim_ready), .d(aim_tag.tag), .full(cmdq_full),
    .valid(cmdq_v), .q(cmdq_tag), .pop(lane_v && lane_ready));

  // --------------------------------------------------------------------------
  // Bounce. The Sample waits a clock for its material to be read by way of the path.
  // --------------------------------------------------------------------------
  wire         sb_v, sb_ready, bn_s_ready;
  tag_t        sb_tag;
  wire [31:0]  sb_word;
  logic        sb_seen;
  slot #(.W(TW + 32)) u_sb (.clk(aclk), .resetn(aresetn), .s_valid(lane_v), .s_data({cmdq_tag, lane_word}), .s_ready(lane_ready),
    .m_valid(sb_v), .m_data({sb_tag, sb_word}), .m_ready(sb_ready));
  assign sb_ready = sb_seen && bn_s_ready;
  always_ff @(posedge aclk) sb_seen <= aresetn && sb_v && !sb_ready;

  unit_t            sb_n, sb_x, sb_y, sb_wo;
  logic [2:0][12:0] sb_ng;
  thr_t             sb_thr, sb_base, sb_f0, mat_base, mat_f0;
  logic [16:0]      sb_a2;
  logic [5:0]       sb_mat;
  logic             sb_two, sb_matte, two_of_mat;
  lutram #(.W(54 + 39 + 51 + 17 + 6), .D(PATHS)) u_surface (.clk(aclk), .we(jn_v), .wa(jn.tag), .d({jn.n, jn.ng, jn.thr, jn_a2, jn.mat}),
    .ra(sb_tag), .q({sb_n, sb_ng, sb_thr, sb_a2, sb_mat}));
  lutram #(.W(1 + 3*54), .D(PATHS)) u_frame (.clk(aclk), .we(aim_v), .wa(aim_tag.tag), .d({aim.matte[0], aim.x, aim.y, aim.wo}),
    .ra(sb_tag), .q({sb_matte, sb_x, sb_y, sb_wo}));
  lutram #(.W(103), .D(64)) u_mat_color (.clk(aclk), .we(h_we && h_sel == AT_SURFACE), .wa(h_addr[5:0]), .d({h_data[151], h_data[101:0]}),
    .ra(sb_mat), .q({two_of_mat, mat_f0, mat_base}));
  always_ff @(posedge aclk) begin sb_two <= two_of_mat; sb_f0 <= mat_f0; sb_base <= mat_base; end

  pt_bounce_in_t  bn_in;
  pt_bounce_out_t bn;
  wire            bn_v, bn_ready;
  tag_t           bn_tag;
  always_comb begin
    bn_in = '0;
    bn_in.w0 = {1'b0, sb_word[15:0]}; bn_in.w1 = {1'b0, sb_word[31:16]};
    bn_in.x = sb_x; bn_in.y = sb_y; bn_in.n = sb_n; bn_in.ng = sb_ng; bn_in.wo = sb_wo;
    bn_in.a2 = {1'b0, sb_a2}; bn_in.two = {1'b0, sb_two}; bn_in.matte = {1'b0, sb_matte};
    for (int a = 0; a < 3; a++) begin
      bn_in.thr[a] = {1'b0, sb_thr[a]}; bn_in.base[a] = {1'b0, sb_base[a]}; bn_in.f0[a] = {1'b0, sb_f0[a]};
    end
  end
  pt_bounce #(.TAG_W(TW)) u_bounce (
    .aclk(aclk), .aresetn(aresetn),
    .s_axis_tvalid(sb_v && sb_seen), .s_axis_tdata({sb_tag, bn_in}), .s_axis_tready(bn_s_ready),
    .m_axis_tvalid(bn_v), .m_axis_tdata({bn_tag, bn}), .m_axis_tready(bn_ready));

  // Back round, or done
  wire   bk_v, bk_live, bk_done_ready;
  thr_t  bn_thr;
  rad_t  bk_L;
  always_comb for (int a = 0; a < 3; a++) bn_thr[a] = bn.thr[a][16:0];
  slot #(.W(TW + 1 + 51 + 54)) u_back (.clk(aclk), .resetn(aresetn), .s_valid(bn_v), .s_data({bn_tag, bn.live[0], bn_thr, bn.d}), .s_ready(bn_ready),
    .m_valid(bk_v), .m_data({back_tag, bk_live, back_thr, back_d}), .m_ready(bk_live || bk_done_ready));
  assign back_v = bk_v && bk_live;
  assign thr_we = back_v;
  lutram #(.W(72), .D(PATHS)) u_o_back (.clk(aclk), .we(aim_v), .wa(aim_tag.tag), .d(aim.o), .ra(back_tag), .q(back_o));
  lutram #(.W(KW), .D(PATHS)) u_k_back (.clk(aclk), .we(jn_v), .wa(jn.tag), .d(jn.k), .ra(back_tag), .q(back_k));
  lutram #(.W(72), .D(PATHS)) u_L_back (.clk(aclk), .we(surf_we), .wa(jn_tag), .d(jn_L), .ra(back_tag), .q(bk_L));

  // --------------------------------------------------------------------------
  // Done, from any of three
  // --------------------------------------------------------------------------
  wire  bk_end = bk_v && !bk_live, hit_end = hit_v && hit_tag.last, miss_end = miss_v && !miss.live[0];
  wire  end_ready;
  rad_t hit_L, miss_L, end_L, dn_L;
  tag_t end_tag;
  logic end_first, dn_first, dn_down;
  logic [5:0]  dn_part;
  wire  [19:0] dn_pix;
  wire  [USER_W-1:0] dn_user;
  always_comb begin
    for (int a = 0; a < 3; a++) begin hit_L[a] = hit.L[a][23:0]; miss_L[a] = miss.L[a][23:0]; end
    end_tag   = bk_end ? back_tag : hit_end ? hit_tag.tag : miss_tag;
    end_L     = bk_end ? bk_L : hit_end ? hit_L : miss_L;
    end_first = !bk_end && !hit_end && miss_k == 0;      // nothing met before the sky
  end
  assign bk_done_ready = end_ready;
  assign hit_ready  = hit_tag.last ? end_ready && !bk_end : join_ready;
  assign miss_ready = miss.live[0] ? join_ready && !hit_on : end_ready && !bk_end && !hit_end;
  slot #(.W(TW + 74)) u_done (.clk(aclk), .resetn(aresetn), .s_valid(bk_end || hit_end || miss_end), .s_data({end_tag, end_L, end_first, miss_down}), .s_ready(end_ready),
    .m_valid(m_axis_tvalid), .m_data({done_tag, dn_L, dn_first, dn_down}), .m_ready(m_axis_tready));
  lutram #(.W(6), .D(PATHS)) u_part (.clk(aclk), .we(jn_v && jn.k == 0), .wa(jn.tag), .d(jn.mat), .ra(done_tag), .q(dn_part));
  lutram #(.W(20 + USER_W), .D(PATHS)) u_pix_done (.clk(aclk), .we(pix_we), .wa(ray_tag), .d({ray_user, ray_pix[19:0]}), .ra(done_tag), .q({dn_user, dn_pix}));
  assign m_axis_tdata = {dn_user, dn_first ? (dn_down ? FLOOR : SKY) : dn_part, dn_L, dn_pix};
  assign done = m_axis_tvalid && m_axis_tready;

  // synthesis translate_off
  always @(posedge aclk) if (aresetn) begin
    if (lane_v && lane_ready && !cmdq_v)    $fatal(1, "pt_core: a Sample nobody asked for");
    if (lane_v && lane_ready && !lane_last) $fatal(1, "pt_core: a Burst longer than one Sample");
  end
  // synthesis translate_on

endmodule
`default_nettype wire
