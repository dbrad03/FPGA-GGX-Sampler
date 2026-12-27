`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// axis_bvh_traverse -- nearest hit of each ray in a scene held on chip.
//
// Up to RAYS rays are inside at once, and answers leave in whatever order they
// finish; the tag says whose each one is. A ray is a token {ray, stack depth, ...}
// that sits in exactly one queue or pipeline at a time:
//
//        new ray                    +--------------------------------------+
//           |                       |  a child was hit                     |
//           v                       v                                      |
//        [ box queues ] --> node memory --> two-box test --> route --------+
//                                                             |   |  leaf
//                                                     neither |   v
//     +--> [ pop queues ] <----------------------------------- + [ leaf queues ]
//     |         |                                                   |
//     |    stack memory --> cull --> box or leaf queue, or done     v
//     |                                                      triangle memory
//     +------ last test of the leaf answered <-- divide <-- triangle test
//
// ONE PLACE AT A TIME is what the design rests on. Every queue holds RAYS tokens, so
// none can fill and the box and pop pipelines never stall. And per-ray state needs
// no locking: nothing else can touch a ray's best hit while its token is elsewhere.
//
// The result is that of trace_hw in pt/preview.cpp, bit for bit: the same order of
// children, the same culling, and the first of equal distances kept.
//
// A child reference is {leaf, count - 1 [1:0], index [12:0]}: the first triangle of
// a leaf, or a node pair. Pair 0 is the root's children. The host loads both
// memories through the write port while no ray is inside.
// ============================================================================
module axis_bvh_traverse #
  (
    parameter integer RAYS     = 64,     // power of two
    parameter integer NODE_AW  = 11,     // node pairs, log2
    parameter integer TRI_AW   = 13,     // triangles, log2; at most 13
    parameter integer TAG_W    = 8,
    parameter integer DIVIDERS = 2,

    localparam int RAY_W  = $clog2(RAYS),
    localparam int SP_W   = 5,           // up to 16 waiting children
    localparam int REF_W  = 16,
    localparam int IDX_W  = 13,
    localparam int NODE_W = 12*15 + 2*REF_W,      // {ref1, ref0, hi x6, lo x6}
    localparam int TRI_W  = 9*17,                 // {e2, e1, v0}, each zyx
    localparam int X_W    = 18,
    localparam int INVD_W = 25,
    localparam int EPS_W  = 10,
    localparam int T_W    = 25,
    localparam int UV_W   = 13,
    localparam int BT_W   = 19,          // the box test's t
    localparam int S_W    = ((TAG_W + 6*X_W + 3*INVD_W + 3 + 3*EPS_W + 7) / 8) * 8,
    localparam int M_W    = ((TAG_W + 1 + 2*UV_W + IDX_W + T_W + 7) / 8) * 8
  )
  (
    input  wire               aclk, aresetn,

    input  wire               node_we, tri_we,
    input  wire [IDX_W-1:0]   mem_addr,
    input  wire [NODE_W-1:0]  mem_data,           // a triangle uses the low TRI_W bits

    // {tag, eps zyx, degenerate zyx, inverse direction zyx, d zyx, o zyx}
    input  wire               s_axis_tvalid,
    input  wire [S_W-1:0]     s_axis_tdata,
    output wire               s_axis_tready,

    // {tag, hit, v, u, triangle, t}; zeros without a hit
    output logic              m_axis_tvalid,
    output logic [M_W-1:0]    m_axis_tdata,
    input  wire               m_axis_tready
  );

  localparam int TOK_W  = RAY_W + SP_W;           // {ray, sp}
  localparam int BTOK_W = TOK_W + IDX_W;          // {ray, sp, pair}
  localparam int LTOK_W = TOK_W + REF_W;          // {ray, sp, leaf ref}
  localparam int TT_W   = 1 + TOK_W + IDX_W;      // {last, ray, sp, triangle}

  // --------------------------------------------------------------------------
  // Memories
  // --------------------------------------------------------------------------
  (* ram_style = "block" *) logic [NODE_W-1:0] node_mem [0:(1<<NODE_AW)-1];
  (* ram_style = "block" *) logic [TRI_W-1:0]  tri_mem  [0:(1<<TRI_AW)-1];
  (* ram_style = "block" *) logic [REF_W+BT_W-1:0] stack_mem [0:16*RAYS-1];

  // Per ray, written once when it enters.
  localparam int BCTX_W = 3*17 + 3*INVD_W + 3 + 3*EPS_W;
  (* ram_style = "distributed" *) logic [BCTX_W-1:0]  bctx_mem [0:RAYS-1];
  (* ram_style = "distributed" *) logic [6*X_W-1:0]   tctx_mem [0:RAYS-1];
  (* ram_style = "distributed" *) logic [TAG_W-1:0]   tag_mem  [0:RAYS-1];

  // Per ray, the nearest hit so far. Four readers, so four copies of t.
  (* ram_style = "distributed" *) logic [BT_W-1:0] best_box [0:RAYS-1];
  (* ram_style = "distributed" *) logic [BT_W-1:0] best_pop [0:RAYS-1];
  (* ram_style = "distributed" *) logic [T_W-1:0] best_tri [0:RAYS-1];
  (* ram_style = "distributed" *) logic [T_W-1:0] best_out [0:RAYS-1];
  (* ram_style = "distributed" *) logic [2*UV_W+IDX_W-1:0] where_mem [0:RAYS-1];
  logic [RAYS-1:0] has;

  // The box test's cull distance: t rounded up to 15 fractional bits. Rounded
  // when a hit is stored, a clock after `has` says so: the ray's token leaves with that
  // hit and is three clocks from the first read.
  localparam logic [BT_W-1:0] BT_MAX = {1'b0, {(BT_W-1){1'b1}}};
  function automatic logic [BT_W-1:0] cull_t(input logic [T_W-1:0] t);
    logic [BT_W-1:0] r;
    r = BT_W'(t[T_W-1:7]) + BT_W'(|t[6:0]);
    return (r > BT_MAX) ? BT_MAX : r;
  endfunction

  // --------------------------------------------------------------------------
  // Queues. Two or three writers can finish in one clock, so each has its own.
  // --------------------------------------------------------------------------
  logic              boxa_push, boxb_push, leafa_push, leafb_push, popa_push, popb_push, popc_push, done_push;
  logic [BTOK_W-1:0] boxa_d, boxb_d;
  logic [LTOK_W-1:0] leafa_d, leafb_d;
  logic [TOK_W-1:0]  popa_d, popb_d, popc_d;
  logic [RAY_W-1:0]  done_d;
  wire               boxa_v, boxb_v, leafa_v, leafb_v, popa_v, popb_v, popc_v, done_v;
  wire [BTOK_W-1:0]  boxa_q, boxb_q;
  wire [LTOK_W-1:0]  leafa_q, leafb_q;
  wire [TOK_W-1:0]   popa_q, popb_q, popc_q;
  wire [RAY_W-1:0]   done_q, free_q;
  wire               leaf_take, done_take, free_v, enter;

  fifo_lutram #(.W(BTOK_W), .D(RAYS)) q_boxa  (.clk(aclk), .resetn(aresetn), .push(boxa_push),  .d(boxa_d),  .valid(boxa_v),  .q(boxa_q),  .pop(boxa_v));
  fifo_lutram #(.W(BTOK_W), .D(RAYS)) q_boxb  (.clk(aclk), .resetn(aresetn), .push(boxb_push),  .d(boxb_d),  .valid(boxb_v),  .q(boxb_q),  .pop(boxb_v && !boxa_v));
  fifo_lutram #(.W(LTOK_W), .D(RAYS)) q_leafa (.clk(aclk), .resetn(aresetn), .push(leafa_push), .d(leafa_d), .valid(leafa_v), .q(leafa_q), .pop(leaf_take && leafa_v));
  fifo_lutram #(.W(LTOK_W), .D(RAYS)) q_leafb (.clk(aclk), .resetn(aresetn), .push(leafb_push), .d(leafb_d), .valid(leafb_v), .q(leafb_q), .pop(leaf_take && leafb_v && !leafa_v));
  fifo_lutram #(.W(TOK_W),  .D(RAYS)) q_popa  (.clk(aclk), .resetn(aresetn), .push(popa_push),  .d(popa_d),  .valid(popa_v),  .q(popa_q),  .pop(popa_v));
  fifo_lutram #(.W(TOK_W),  .D(RAYS)) q_popb  (.clk(aclk), .resetn(aresetn), .push(popb_push),  .d(popb_d),  .valid(popb_v),  .q(popb_q),  .pop(popb_v && !popa_v));
  fifo_lutram #(.W(TOK_W),  .D(RAYS)) q_popc  (.clk(aclk), .resetn(aresetn), .push(popc_push),  .d(popc_d),  .valid(popc_v),  .q(popc_q),  .pop(popc_v && !popa_v && !popb_v));
  fifo_lutram #(.W(RAY_W),  .D(RAYS)) q_done  (.clk(aclk), .resetn(aresetn), .push(done_push),  .d(done_d),  .valid(done_v),  .q(done_q),  .pop(done_take));

  // --------------------------------------------------------------------------
  // Rays in. Slot numbers are handed out in order once, then recycled.
  // --------------------------------------------------------------------------
  logic [RAY_W:0] fresh;
  wire            use_fresh = !fresh[RAY_W];
  wire [RAY_W-1:0] slot = use_fresh ? fresh[RAY_W-1:0] : free_q;
  logic           pop3_v;
  fifo_lutram #(.W(RAY_W), .D(RAYS)) q_free (.clk(aclk), .resetn(aresetn), .push(done_take), .d(done_q), .valid(free_v), .q(free_q), .pop(enter && !use_fresh));

  // A new ray shares a box queue with the pop pipeline, and gives way to it.
  assign s_axis_tready = (use_fresh || free_v) && !pop3_v;
  assign enter = s_axis_tvalid && s_axis_tready;

  wire [3*17-1:0] in_bo;
  genvar g;
  generate
    for (g = 0; g < 3; g = g + 1) begin : g_in
      // The box test's origin is the same one, rounded to 15 fractional bits.
      wire signed [X_W:0] up = $signed(s_axis_tdata[g*X_W +: X_W]) + (X_W+1)'(2);
      assign in_bo[g*17 +: 17] = up[X_W:2];
    end
  endgenerate
  always_ff @(posedge aclk) begin
    if (!aresetn) fresh <= '0;
    else if (enter && use_fresh) fresh <= fresh + 1'b1;
    if (enter) begin
      tctx_mem[slot] <= s_axis_tdata[0 +: 6*X_W];
      bctx_mem[slot] <= {s_axis_tdata[6*X_W +: 3*INVD_W + 3 + 3*EPS_W], in_bo};
      tag_mem[slot]  <= s_axis_tdata[6*X_W + 3*INVD_W + 3 + 3*EPS_W +: TAG_W];
    end
  end

  // --------------------------------------------------------------------------
  // Box pipeline: node and context (2 clocks), two-box test (7), route (1).
  // --------------------------------------------------------------------------
  logic              b1_v, b2_v;
  logic [BTOK_W-1:0] b1;
  logic [TOK_W-1:0]  b2_tok;
  logic [NODE_W-1:0] node1, node2;
  logic [BCTX_W-1:0] bctx2;
  logic [BT_W-1:0]   bmax2;
  wire [BTOK_W-1:0]  bpick = boxa_v ? boxa_q : boxb_q;
  wire [RAY_W-1:0]   b1_ray = b1[BTOK_W-1 -: RAY_W];
  always_ff @(posedge aclk) begin
    if (node_we) node_mem[mem_addr[NODE_AW-1:0]] <= mem_data;
    node1  <= node_mem[bpick[NODE_AW-1:0]];
    b1     <= bpick;
    node2  <= node1;
    b2_tok <= b1[BTOK_W-1 -: TOK_W];
    bctx2  <= bctx_mem[b1_ray];
    bmax2  <= has[b1_ray] ? best_box[b1_ray] : BT_MAX;
    b1_v   <= aresetn && (boxa_v || boxb_v);
    b2_v   <= aresetn && b1_v;
  end

  localparam int SB_W = ((12*16 + BT_W + 7) / 8) * 8;
  localparam int SR_W = ((3*17 + 3*INVD_W + 3 + 3*BT_W + 7) / 8) * 8;
  logic [SB_W-1:0] slab_box;
  logic [SR_W-1:0] slab_ray;
  always_comb begin
    slab_box = '0;
    for (int i = 0; i < 12; i++) slab_box[16*i +: 16] = {1'b0, node2[15*i +: 15]};
    slab_box[12*16 +: BT_W] = bmax2;
    slab_ray = '0;
    slab_ray[0 +: 3*17 + 3*INVD_W + 3] = bctx2[0 +: 3*17 + 3*INVD_W + 3];
    for (int i = 0; i < 3; i++)
      slab_ray[3*17 + 3*INVD_W + 3 + i*BT_W +: BT_W] = BT_W'(bctx2[3*17 + 3*INVD_W + 3 + i*EPS_W +: EPS_W]);
  end

  wire        r_v;
  wire [47:0] r;                                 // {near_is_1, hit1, t1, hit0, t0}, padded to bytes
  axis_bvh_slab2 #(.RAY_PER_BEAT(1)) u_box (
    .s00_axis_aclk(aclk), .s00_axis_aresetn(aresetn),
    .s00_axis_tlast(1'b0), .s00_axis_tvalid(b2_v), .s00_axis_tdata(slab_box), .s00_axis_tstrb('1),
    .s00_axis_tready(),
    .s_ray_tvalid(1'b0), .s_ray_tdata(slab_ray), .s_ray_tready(),
    .m00_axis_aclk(aclk), .m00_axis_aresetn(aresetn),
    .m00_axis_tready(1'b1), .m00_axis_tvalid(r_v), .m00_axis_tlast(), .m00_axis_tdata(r), .m00_axis_tstrb()
  );
  wire [TOK_W-1:0] r_tok;
  wire [REF_W-1:0] r_ref0, r_ref1;
  delay_line #(.W(TOK_W + 2*REF_W), .N(ggx_latency_pkg::BVH_SLAB2_LATENCY)) u_box_wait
    (.clk(aclk), .d({b2_tok, node2[12*15 +: 2*REF_W]}), .q({r_tok, r_ref1, r_ref0}));

  wire             r_hit0 = r[BT_W], r_hit1 = r[2*BT_W+1], r_one = r[2*BT_W+2];
  wire [REF_W-1:0] r_near = r_one ? r_ref1 : r_ref0;
  wire [RAY_W-1:0] r_ray = r_tok[SP_W +: RAY_W];
  wire [SP_W-1:0]  r_sp = r_tok[SP_W-1:0];

  logic            st_we;
  logic [RAY_W+3:0] st_wa;
  logic [REF_W+BT_W-1:0] st_wd;
  always_ff @(posedge aclk) begin
    boxa_push  <= aresetn && r_v && (r_hit0 || r_hit1) && !r_near[REF_W-1];
    leafa_push <= aresetn && r_v && (r_hit0 || r_hit1) &&  r_near[REF_W-1];
    popb_push  <= aresetn && r_v && !r_hit0 && !r_hit1;
    boxa_d     <= {r_ray, r_sp + SP_W'(r_hit0 && r_hit1), r_near[IDX_W-1:0]};
    leafa_d    <= {r_ray, r_sp + SP_W'(r_hit0 && r_hit1), r_near};
    popb_d     <= r_tok;
    st_we      <= aresetn && r_v && r_hit0 && r_hit1;
    st_wa      <= {r_ray, r_sp[3:0]};
    st_wd      <= r_one ? {r_ref0, r[0 +: BT_W]} : {r_ref1, r[BT_W+1 +: BT_W]};
    if (st_we) stack_mem[st_wa] <= st_wd;
  end
  // synthesis translate_off
  always @(posedge aclk) if (aresetn && r_v && r_hit0 && r_hit1 && r_sp == 5'd16)
    $fatal(1, "axis_bvh_traverse: a ray needs more than 16 stack entries");
  // synthesis translate_on

  // --------------------------------------------------------------------------
  // Pop pipeline: read the top of the ray's stack (2 clocks), cull, route.
  // --------------------------------------------------------------------------
  logic                  p1_v, p2_v;
  logic [TOK_W-1:0]      p1, p2, p3;
  logic [REF_W+BT_W-1:0] top1, top2;
  logic [REF_W-1:0]      p3_ref;
  logic [BT_W-1:0]       pmax2;
  logic                  p3_near;
  wire [TOK_W-1:0]       ppick = popa_v ? popa_q : popb_v ? popb_q : popc_q;
  wire [RAY_W-1:0]       p1_ray = p1[SP_W +: RAY_W];
  wire [3:0]             ptop = ppick[3:0] - 4'd1;
  always_ff @(posedge aclk) begin
    top1  <= stack_mem[{ppick[SP_W +: RAY_W], ptop}];
    p1    <= ppick;
    top2  <= top1;
    p2    <= p1;
    pmax2 <= has[p1_ray] ? best_pop[p1_ray] : BT_MAX;
    p3      <= p2;
    p3_ref  <= top2[BT_W +: REF_W];
    p3_near <= top2[0 +: BT_W] < pmax2;
    p1_v   <= aresetn && (popa_v || popb_v || popc_v);
    p2_v   <= aresetn && p1_v;
    pop3_v <= aresetn && p2_v;
  end
  wire [SP_W-1:0]  p3_sp   = p3[SP_W-1:0];
  wire [TOK_W-1:0] p3_less = {p3[SP_W +: RAY_W], p3_sp - 1'b1};
  wire             p3_some = p3_sp != 0;
  always_comb begin
    done_push  = pop3_v && !p3_some;
    done_d     = p3[SP_W +: RAY_W];
    popc_push  = pop3_v && p3_some && !p3_near;
    popc_d     = p3_less;
    leafb_push = pop3_v && p3_some && p3_near && p3_ref[REF_W-1];
    leafb_d    = {p3_less, p3_ref};
    boxb_push  = enter || (pop3_v && p3_some && p3_near && !p3_ref[REF_W-1]);
    boxb_d     = pop3_v ? {p3_less, p3_ref[IDX_W-1:0]} : {slot, {(SP_W+IDX_W){1'b0}}};
  end

  // --------------------------------------------------------------------------
  // Leaves: a triangle a clock into the test. This pipeline can wait, for a place
  // in the test's result queue.
  // --------------------------------------------------------------------------
  logic             l_v;
  logic [TOK_W-1:0] l_tok;
  logic [IDX_W-1:0] l_tri;
  logic [1:0]       l_left;
  logic             l1_v, l2_v;
  logic [TT_W-1:0]  l1, l2;
  logic [TRI_W-1:0] tword1, tword2;
  logic [6*X_W-1:0] tctx2;
  wire              t_ready;
  wire              l_en   = !l2_v || t_ready;
  wire              l_last = l_left == 0;
  assign leaf_take = !l_v || (l_en && l_last);
  wire [LTOK_W-1:0] lpick = leafa_v ? leafa_q : leafb_q;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      l_v <= 1'b0; l1_v <= 1'b0; l2_v <= 1'b0;
    end else begin
      if (leaf_take) l_v <= leafa_v || leafb_v;
      if (l_en) begin l1_v <= l_v; l2_v <= l1_v; end
    end
    if (leaf_take) begin
      l_tok  <= lpick[REF_W +: TOK_W];
      l_left <= lpick[IDX_W +: 2];
      l_tri  <= lpick[0 +: IDX_W];
    end else if (l_en) begin
      l_left <= l_left - 1'b1;
      l_tri  <= l_tri + 1'b1;
    end
    if (tri_we) tri_mem[mem_addr[TRI_AW-1:0]] <= mem_data[TRI_W-1:0];
    if (l_en) begin
      tword1  <= tri_mem[l_tri[TRI_AW-1:0]];
      l1    <= {l_last, l_tok, l_tri};
      tword2  <= tword1;
      l2    <= l1;
      tctx2 <= tctx_mem[l1[IDX_W+SP_W +: RAY_W]];
    end
  end

  localparam int TS_W = ((TT_W + 15*X_W + 7) / 8) * 8;
  localparam int TM_W = ((TT_W + 1 + 4*42 + 7) / 8) * 8;
  logic [TS_W-1:0] t_in;
  always_comb begin
    t_in = '0;
    t_in[0 +: 6*X_W] = tctx2;
    for (int i = 0; i < 3; i++) t_in[(6+i)*X_W +: X_W] = {1'b0, tword2[17*i +: 17]};
    for (int i = 3; i < 9; i++) t_in[(6+i)*X_W +: X_W] = {tword2[17*i + 16], tword2[17*i +: 17]};
    t_in[15*X_W +: TT_W] = l2;
  end
  wire            h_v;
  wire [TM_W-1:0] h;
  logic           h_take;
  axis_bvh_tri #(.TAG_W(TT_W)) u_tri (
    .aclk(aclk), .aresetn(aresetn),
    .s_axis_tvalid(l2_v), .s_axis_tdata(t_in), .s_axis_tready(t_ready),
    .m_axis_tvalid(h_v), .m_axis_tdata(h), .m_axis_tready(h_take));

  // --------------------------------------------------------------------------
  // Answers to the tests, in order. One that passed goes to a divider. A miss ends
  // here, unless it was its leaf's last: then it waits as long as a divide takes.
  // Every divide takes the same time, so whatever starts first finishes first. That
  // keeps equal distances in order and a leaf's end behind its hits, without
  // comparing rays, and means at most one of them finishes in a clock.
  // --------------------------------------------------------------------------
  localparam int DM_W  = ((TT_W + 1 + T_W + 2*UV_W + 7) / 8) * 8;
  localparam int DIV_N = T_W + 1;                // from taken to answered
  wire             h_hit  = h[4*42];
  wire [TT_W-1:0]  h_tag  = h[4*42+1 +: TT_W];

  logic [DIVIDERS-1:0] dv_busy, dv_go, dv_done, dv_ready;
  logic [DM_W-1:0]     dv_out [0:DIVIDERS-1];
  logic                just_went;
  assign h_take = !h_hit || (dv_busy != '1 && !just_went);
  assign dv_go  = (h_v && h_hit && !just_went) ? (~dv_busy & (dv_busy + 1'b1)) : '0;  // the lowest free

  logic [DIV_N-1:0] end_v;
  wire  [TOK_W-1:0] end_tok;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      end_v <= '0; just_went <= 1'b0;
    end else begin
      end_v     <= {end_v[DIV_N-2:0], h_v && !h_hit && h_tag[TT_W-1]};
      // Hits are two clocks apart, so that one is compared after the last is written.
      just_went <= dv_go != 0;
    end
  end
  delay_line #(.W(TOK_W), .N(DIV_N)) u_end (.clk(aclk), .d(h_tag[IDX_W +: TOK_W]), .q(end_tok));
  wire end_now = end_v[DIV_N-1];

  generate
    for (g = 0; g < DIVIDERS; g = g + 1) begin : g_div
      wire [DM_W-1:0] y;
      axis_bvh_tri_div #(.TAG_W(TT_W)) u_div (
        .aclk(aclk), .aresetn(aresetn),
        .s_axis_tvalid(dv_go[g]), .s_axis_tdata(h), .s_axis_tready(dv_ready[g]),
        .m_axis_tvalid(dv_done[g]), .m_axis_tdata(y), .m_axis_tready(1'b1));
      assign dv_out[g] = y;
      always_ff @(posedge aclk) begin
        if (!aresetn)        dv_busy[g] <= 1'b0;
        else if (dv_go[g])   dv_busy[g] <= 1'b1;
        else if (dv_done[g]) dv_busy[g] <= 1'b0;
      end
      // synthesis translate_off
      always @(posedge aclk) if (aresetn && dv_go[g] && !dv_ready[g]) $fatal(1, "axis_bvh_traverse: divider was not free");
      // synthesis translate_on
    end
  endgenerate
  // synthesis translate_off
  always @(posedge aclk) if (aresetn && $countones({dv_done, end_now}) > 1)
    $fatal(1, "axis_bvh_traverse: two answers in one clock");
  // synthesis translate_on

  // One answer a clock updates its ray: compare, then write.
  logic [DM_W-1:0] c_mux, c1;
  logic            c1_v, c1_any;
  logic [T_W-1:0]  c1_best;
  always_comb begin
    c_mux = '0;
    for (int i = 0; i < DIVIDERS; i++) if (dv_done[i]) c_mux |= dv_out[i];
    // no hit, only the tag
    if (end_now) c_mux[T_W + 2*UV_W + 1 +: TT_W] |= {1'b1, end_tok, {IDX_W{1'b0}}};
  end
  wire [TT_W-1:0]  c1_tag = c1[T_W + 2*UV_W + 1 +: TT_W];
  wire [RAY_W-1:0] c1_ray = c1_tag[IDX_W+SP_W +: RAY_W];
  wire [RAY_W-1:0] c0_ray = c_mux[T_W + 2*UV_W + 1 + IDX_W + SP_W +: RAY_W];
  logic             c2_set;
  logic [RAY_W-1:0] c2_ray;
  logic [BT_W-1:0]  c2_cull;
  wire             c1_set = c1_v && c1[T_W + 2*UV_W] && (!c1_any || c1[0 +: T_W] < c1_best);
  always_ff @(posedge aclk) begin
    c1_v    <= aresetn && (dv_done != 0 || end_now);
    c1      <= c_mux;
    c1_any  <= has[c0_ray];
    c1_best <= best_tri[c0_ray];
    popa_push <= aresetn && c1_v && c1_tag[TT_W-1];
    popa_d    <= c1_tag[IDX_W +: TOK_W];
    if (c1_set) begin
      best_tri[c1_ray] <= c1[0 +: T_W];
      best_out[c1_ray] <= c1[0 +: T_W];
      where_mem[c1_ray] <= {c1[T_W +: 2*UV_W], c1_tag[0 +: IDX_W]};
      has[c1_ray] <= 1'b1;
    end
    c2_set  <= c1_set;
    c2_ray  <= c1_ray;
    c2_cull <= cull_t(c1[0 +: T_W]);
    if (c2_set) begin best_box[c2_ray] <= c2_cull; best_pop[c2_ray] <= c2_cull; end
    if (enter) has[slot] <= 1'b0;       // never the same ray as above
  end

  // synthesis translate_off
  always @(posedge aclk) if (aresetn && c2_set)
    if ((b1_v && b1_ray == c2_ray) || (p1_v && p1_ray == c2_ray)) $fatal(1, "a cull distance read as it is written");
  // synthesis translate_on

  // --------------------------------------------------------------------------
  // Answers out
  // --------------------------------------------------------------------------
  assign done_take = done_v && (!m_axis_tvalid || m_axis_tready);
  always_ff @(posedge aclk) begin
    if (!aresetn) m_axis_tvalid <= 1'b0;
    else if (done_take) m_axis_tvalid <= 1'b1;
    else if (m_axis_tready) m_axis_tvalid <= 1'b0;
    if (done_take)
      m_axis_tdata <= M_W'({tag_mem[done_q], has[done_q],
                            has[done_q] ? {where_mem[done_q], best_out[done_q]} : {(2*UV_W+IDX_W+T_W){1'b0}}});
  end

endmodule
`default_nettype wire
