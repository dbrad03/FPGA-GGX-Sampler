`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// axis_bvh_slab2 -- ray-box slab test, both children of an interior node per
// beat.
//
// This block exists to replace a number. docs/BVH_SCOPING.md S2 costs a
// traversal unit at ~38 DSP / ~6,200 LUT from arithmetic rather than
// measurement and flags its own LUT column as a guess; every frame-rate verdict
// in docs/BVH_CACHE_STUDY.md turns on how many of those units fit. S2 costs
// THIS piece at 12 DSP / ~1,500 LUT, and its "2 boxes in parallel" assumption
// is what the cache study's cycle model rests on:
//
//     cycles/ray = interior_visits + tri_tests
//
// One beat here is one interior visit. If two boxes did not fit in one beat,
// every throughput figure in that study would halve.
//
// ----------------------------------------------------------------------------
// The arithmetic, and where it comes from
// ----------------------------------------------------------------------------
//
// Per box, per axis a:
//
//     n_a = (lo_a - o_a) * invd_a        f_a = (hi_a - o_a) * invd_a
//     t0  = max(t0, n_a)                 t1  = min(t1, f_a)
//     hit = t0 <= t1
//
// in a fixed-point format chosen by measurement, not assumption:
// sim/bvh_quant_study.py swept it over real Sponza primary and bounce rays
// against a double-precision reference and wrote sim/results/bvh_quant.csv.
// The model is bvh/quant.hpp, its Python twin is sim/slab_model.py, and
// sim/test_bvh_slab2.py checks this module against that twin. Do not change a
// width here without re-running the sweep -- the widths are load-bearing in
// both directions, and the reasons are recorded in those files.
//
// A false HIT costs one wasted node visit. A false MISS deletes geometry from
// the image. So four rules make the test conservative, and each costs visits:
//
//   1. Box coordinates were rounded OUTWARD when the host quantized the tree,
//      so a stored box contains the true box.
//   2. The near distance rounds toward -inf and the far toward +inf. An
//      arithmetic right shift already floors, so the near side is free; the far
//      side is the same shift with (2^s - 1) added first.
//   3. A per-axis EPS, computed at ray setup, absorbs what cannot be rounded
//      outward -- chiefly the ray ORIGIN's half-ULP error amplified by
//      |inv_dir|, which reaches tens of ULPs of t on a grazing axis. A constant
//      EPS does not cover that.
//   4. An axis past the inv_dir clamp is NEARLY parallel, not exactly parallel,
//      so its slab is widened by DRIFT -- how far the ray can still travel
//      along that axis within t_max. Omitting this term is not a rounding
//      shortfall, it is a wrong answer: it cost 1.1% of Sponza's primaries a
//      farther surface, and the tell was that the rate did not move with either
//      the coordinate width or EPS.
//
// Measured price of all four, on Sponza bounce rays at the widths below:
// cycles/ray 70.1 -> 74.5, a factor of 1.063. Zero false misses on both scenes
// and both ray classes.
//
// ----------------------------------------------------------------------------
// Why the widths are what they are
// ----------------------------------------------------------------------------
//
// The layout targets the DSP48E1's asymmetric 25x18 multiplier, because "one
// multiply, one DSP" is exactly what S2's DSP column assumes:
//
//     diff = box_coord - origin   -> the 18-bit B port
//     inv_dir                     -> the 25-bit A port
//
// That assignment and not the other one is what the precision demands. inv_dir
// needs INVD_INT integer bits for its range, leaving 24-INVD_INT fractional
// bits; on the 18-bit port instead it would have ~12, and the resulting t error
// would be coarser than the coordinate grid at any COORD_W above 11.
//
// The consequence is a hard cap: diff spans [-2, 3) in normalized units, so it
// needs COORD_W+3 bits, and COORD_W <= 15 is what keeps one multiply on one
// DSP. The sweep ran past that point deliberately -- COORD_W 18 buys 1.4% of
// cycles over COORD_W 15 and costs the one-DSP property. 15 it is.
//
// INVD_INT has a genuine optimum and it is at neither end: below it rule 4's
// drift unconstrains a nearly-parallel axis, above it the fractional bits lost
// off the same 25-bit port inflate rule 3's EPS.
//
// ----------------------------------------------------------------------------
// Interface
// ----------------------------------------------------------------------------
//
// The ray context (origin, inv_dir, the degenerate flags, the per-axis EPS)
// loads ONCE per ray on its own port. Box pairs then stream on S00 carrying
// t_max, which the traversal FSM refreshes as the closest hit shortens. That
// split is how the FSM would drive it, and it keeps the per-beat register cost
// honest: a design that re-presented the whole ray every beat would measure
// wider than the real thing.
//
// DRIFT is derived here from t_max by a constant shift rather than taken as a
// port, so a caller cannot present a t_max and a drift that disagree.
// ============================================================================

module axis_bvh_slab2 #
  (
    // Fractional bits in a box coordinate, the scene normalized so its longest
    // axis spans 1.0. 15 is the measured choice; see the header.
    parameter integer COORD_W  = 15,
    // Integer bits of inv_dir, i.e. the clamp: an axis with |d_a| < 2^-INVD_INT
    // is flagged degenerate by ray setup and takes rule 4's path.
    parameter integer INVD_INT = 9,
    // Fractional bits in t. t is a distance in the same normalized units as a
    // coordinate, so this matches COORD_W.
    parameter integer T_FRAC   = 15,
    // Integer bits of t INCLUDING sign. t reaches sqrt(3) crossing the unit
    // cube and further from an origin outside it.
    parameter integer T_INT    = 4,
    // 0: the ray context is loaded once and held, one ray at a time.
    // 1: s_ray_tdata travels with every box beat, so each beat may be another ray.
    //    s_ray_tvalid is then unused.
    parameter integer RAY_PER_BEAT = 0,

    // ------------------------------------------------------------------------
    // Derived. NOT independently choosable -- every one is a consequence of the
    // four above. They are localparams in the parameter list only because the
    // port widths need them; overriding one is not possible and would not mean
    // anything if it were.
    // ------------------------------------------------------------------------

    // A coordinate is in [0, 2^COORD_W] -- the endpoint is reachable because
    // the host rounds hi OUTWARD -- so it needs one bit more than COORD_W.
    localparam int BOX_W   = COORD_W + 1,
    // The origin is in [-2, 2) normalized: sign + 1 integer bit + COORD_W.
    localparam int O_W     = COORD_W + 2,
    // inv_dir on the DSP48E1's 25-bit A port.
    localparam int INVD_W  = 25,
    localparam int INVD_FRAC = INVD_W - 1 - INVD_INT,
    // diff on the DSP's 18-bit B port. THIS is the width that caps COORD_W.
    localparam int DIFF_W  = COORD_W + 3,
    localparam int T_W     = T_INT + T_FRAC,
    // The product carries COORD_W+INVD_FRAC fractional bits, t carries T_FRAC.
    localparam int T_SHIFT = COORD_W + INVD_FRAC - T_FRAC,
    localparam int PROD_W  = DIFF_W + INVD_W,
    // Wide enough to hold the shifted product before it is saturated into t.
    // Saturating first would defeat the point of saturating.
    localparam int SHIFT_W = PROD_W - T_SHIFT,
    // EPS is in ULPs of t, so it cannot sensibly exceed the t range.
    localparam int EPS_W   = T_W,
    // EPS and the ceil constant, pre-scaled to the product's fractional bits so
    // the DSP48E1's post-adder can apply them. Sign plus EPS_W shifted up by
    // T_SHIFT. See the STAGE mul comment for why this is where they live.
    localparam int C_W     = EPS_W + T_SHIFT + 1,
    // Rule 4: drift = t_max >> (T_FRAC + INVD_INT - COORD_W), rounded up.
    localparam int DRIFT_SH = T_FRAC + INVD_INT - COORD_W,

    // Packed port widths, padded to byte multiples so the AXIS tstrb widths are
    // legal. The padding is not read.
    localparam int S00_BITS = 12*BOX_W + T_W,
    localparam int RAY_BITS = 3*O_W + 3*INVD_W + 3 + 3*EPS_W,
    localparam int M00_BITS = 2*(1 + T_W) + 1,
    localparam int S00_W = ((S00_BITS + 7) / 8) * 8,
    localparam int RAY_W = ((RAY_BITS + 7) / 8) * 8,
    localparam int M00_W = ((M00_BITS + 7) / 8) * 8
  )
  (
    // Ports of AXI Slave Bus Interface S00_AXIS -- one interior node's two
    // child boxes, plus the current cull distance.
    input  wire  s00_axis_aclk, s00_axis_aresetn,
    input  wire  s00_axis_tlast, s00_axis_tvalid,
    input  wire [S00_W-1 : 0] s00_axis_tdata,
    input  wire [(S00_W/8)-1 : 0] s00_axis_tstrb,
    output logic s00_axis_tready,

    // Ray context. Loaded once per ray; held until the next load.
    input  wire  s_ray_tvalid,
    input  wire [RAY_W-1 : 0] s_ray_tdata,
    output logic s_ray_tready,

    // Ports of AXI Master Bus Interface M00_AXIS
    input  wire  m00_axis_aclk, m00_axis_aresetn,
    input  wire  m00_axis_tready,
    output logic m00_axis_tvalid, m00_axis_tlast,
    output logic [M00_W-1 : 0] m00_axis_tdata,
    output logic [(M00_W/8)-1 : 0] m00_axis_tstrb
  );

  localparam logic signed [T_W-1:0] T_MAX_Q =  (1 <<< (T_W-1)) - 1;
  localparam logic signed [T_W-1:0] T_MIN_Q = -(1 <<< (T_W-1));

  // This core runs single-clock in this project; keep the other AXIS
  // sideband/clock ports referenced so synthesis does not emit no-load
  // warnings. The tdata padding is deliberately included: it is not read, and
  // this is what says so.
  wire _unused_s00_tlast = s00_axis_tlast;
  wire _unused_s00_tstrb = ^s00_axis_tstrb;
  wire _unused_m00_aclk = m00_axis_aclk;
  wire _unused_m00_aresetn = m00_axis_aresetn;
  wire _unused_pad = ^{1'b0, s00_axis_tdata[S00_W-1 -: (S00_W-S00_BITS)+1],
                             s_ray_tdata[RAY_W-1 -: (RAY_W-RAY_BITS)+1]};

  // The package defines this block's depth. It has a fixed structural depth so
  // it cannot size itself from the package the way sqrt and div do; it checks
  // against it instead. See docs/adr/0002-latency-package-is-law.md.
  localparam int DATA_PATH_DEPTH = 8;
  initial begin
    if (DATA_PATH_DEPTH != ggx_latency_pkg::BVH_SLAB2_LATENCY)
      $fatal(1, "axis_bvh_slab2: this block is %0d register stages deep but \
ggx_latency_pkg::BVH_SLAB2_LATENCY says %0d.", DATA_PATH_DEPTH,
             ggx_latency_pkg::BVH_SLAB2_LATENCY);
    if (DIFF_W > 18)
      $display("axis_bvh_slab2: NOTE diff is %0d bits, past the DSP48E1's 18-bit \
B port -- each multiply will take more than one DSP. COORD_W <= 15 keeps it to one.",
               DIFF_W);
    if (T_SHIFT < 0)
      $fatal(1, "axis_bvh_slab2: T_FRAC %0d exceeds the product's %0d fractional \
bits; the directed rounding has nothing to round.", T_FRAC, COORD_W + INVD_FRAC);
  end

  // --------------------------------------------------------------------------
  // Pipeline control
  // --------------------------------------------------------------------------
  logic pipe_en;
  assign pipe_en = m00_axis_tready || !m00_axis_tvalid;
  assign s00_axis_tready = pipe_en;
  assign m00_axis_tlast = 1'b0;
  assign m00_axis_tstrb = '1;

  // The ray context is a register load, not a pipeline beat: it is always
  // ready, and it takes effect for every box beat accepted after it. The
  // traversal FSM must not present a new ray while boxes from the old one are
  // still in flight -- there is one context, not a per-beat one, and that is
  // the whole reason the per-beat cost is as low as it is.
  assign s_ray_tready = 1'b1;

  // --------------------------------------------------------------------------
  // Ray context registers
  // --------------------------------------------------------------------------
  logic signed [O_W-1:0]    ray_o    [0:2];
  logic signed [INVD_W-1:0] ray_invd [0:2];
  logic                     ray_degen[0:2];
  // EPS itself is deliberately NOT registered: nothing downstream reads it any
  // more. It is consumed here, once, into the two post-adder constants below.
  // The two post-adder constants, derived from EPS once per ray. Both of the
  // shifts and adds that build them are OFF the per-box path entirely: a ray
  // context lasts for a whole traversal, so this arithmetic happens once per
  // ray rather than once per node.
  logic signed [C_W-1:0]    ray_cnear[0:2];
  logic signed [C_W-1:0]    ray_cfar [0:2];

  // Unpack, in the order sim/slab_model.py and bvh/quant write them.
  wire signed [O_W-1:0]    ray_o_in    [0:2];
  wire signed [INVD_W-1:0] ray_invd_in [0:2];
  wire                     ray_degen_in[0:2];
  wire        [EPS_W-1:0]  ray_eps_in  [0:2];
  genvar gi;
  generate
    for (gi = 0; gi < 3; gi = gi + 1) begin : g_ray_unpack
      assign ray_o_in[gi]     = s_ray_tdata[gi*O_W +: O_W];
      assign ray_invd_in[gi]  = s_ray_tdata[3*O_W + gi*INVD_W +: INVD_W];
      assign ray_degen_in[gi] = s_ray_tdata[3*O_W + 3*INVD_W + gi];
      assign ray_eps_in[gi]   = s_ray_tdata[3*O_W + 3*INVD_W + 3 + gi*EPS_W +: EPS_W];
    end
  endgenerate

  integer r;
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      for (r = 0; r < 3; r = r + 1) begin
        ray_o[r]     <= '0;
        ray_invd[r]  <= '0;
        ray_degen[r] <= 1'b0;
      end
    end else if (s_ray_tvalid) begin
      for (r = 0; r < 3; r = r + 1) begin
        ray_o[r]     <= ray_o_in[r];
        ray_invd[r]  <= ray_invd_in[r];
        ray_degen[r] <= ray_degen_in[r];
        // Rule 3's EPS and rule 2's round-up constant, scaled into the
        // product's fractional bits so the DSP post-adder can apply both for
        // nothing. Exact in both directions, because the shift that follows is
        // by exactly T_SHIFT:
        //   floor((x - k*2^s)/2^s)           == floor(x/2^s) - k
        //   floor((x + k*2^s + 2^s-1)/2^s)   == ceil (x/2^s) + k
        ray_cnear[r] <= -C_W'({ray_eps_in[r], {T_SHIFT{1'b0}}});
        ray_cfar[r]  <=  C_W'({ray_eps_in[r], {T_SHIFT{1'b1}}});
      end
    end
  end

  // --------------------------------------------------------------------------
  // The context as each stage sees it: held registers, or a copy that moves with
  // the beat.
  // --------------------------------------------------------------------------
  wire                      c0_neg  [0:2];
  wire signed [O_W-1:0]     c1_o    [0:2];
  wire signed [INVD_W-1:0]  c2_invd [0:2];
  wire                      c2_degen[0:2];
  wire signed [C_W-1:0]     c2_cnear[0:2];
  wire signed [C_W-1:0]     c2_cfar [0:2];
  generate
    for (gi = 0; gi < 3; gi = gi + 1) begin : g_ctx
      if (RAY_PER_BEAT) begin : g_moving
        logic signed [O_W-1:0]    o_a;
        logic signed [INVD_W-1:0] invd_a, invd_b;
        logic                     degen_a, degen_b;
        logic [EPS_W-1:0]         eps_a;
        logic signed [C_W-1:0]    cnear_b, cfar_b;
        always_ff @(posedge s00_axis_aclk) if (pipe_en) begin
          o_a <= ray_o_in[gi]; invd_a <= ray_invd_in[gi]; degen_a <= ray_degen_in[gi]; eps_a <= ray_eps_in[gi];
          invd_b <= invd_a; degen_b <= degen_a;
          cnear_b <= -C_W'({eps_a, {T_SHIFT{1'b0}}});
          cfar_b  <=  C_W'({eps_a, {T_SHIFT{1'b1}}});
        end
        assign c0_neg[gi] = ray_invd_in[gi][INVD_W-1];
        assign c1_o[gi] = o_a;
        assign c2_invd[gi] = invd_b;   assign c2_degen[gi] = degen_b;
        assign c2_cnear[gi] = cnear_b; assign c2_cfar[gi] = cfar_b;
      end else begin : g_held
        assign c0_neg[gi] = ray_invd[gi][INVD_W-1];
        assign c1_o[gi] = ray_o[gi];
        assign c2_invd[gi] = ray_invd[gi];   assign c2_degen[gi] = ray_degen[gi];
        assign c2_cnear[gi] = ray_cnear[gi]; assign c2_cfar[gi] = ray_cfar[gi];
      end
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Input unpack
  // --------------------------------------------------------------------------
  // Six slabs per beat: box b, axis a, indexed [b*3+a].
  localparam int NSLAB = 6;

  wire [BOX_W-1:0] box_lo_in [0:NSLAB-1];
  wire [BOX_W-1:0] box_hi_in [0:NSLAB-1];
  wire signed [T_W-1:0] t_max_in = s00_axis_tdata[12*BOX_W +: T_W];

  generate
    for (gi = 0; gi < NSLAB; gi = gi + 1) begin : g_box_unpack
      assign box_lo_in[gi] = s00_axis_tdata[gi*BOX_W +: BOX_W];
      assign box_hi_in[gi] = s00_axis_tdata[NSLAB*BOX_W + gi*BOX_W +: BOX_W];
    end
  endgenerate

  // --------------------------------------------------------------------------
  // STAGE 00a -- capture, near/far swap, drift
  // --------------------------------------------------------------------------
  // The near/far swap happens HERE, on 16-bit coordinates, rather than after
  // the multiply on 43-bit products. It is the same selection either way and
  // the results are bit-identical -- a negative inv_dir means the ray enters
  // through the hi face -- but 12 muxes of BOX_W cost less than half of 12
  // muxes of PROD_W, and this way nothing sits between the operand register
  // and the DSP.
  //
  // Rule 4's drift is a constant shift of t_max, rounded UP. It is derived here
  // rather than taken as a port so a caller cannot present a t_max and a drift
  // that disagree.
  logic                  s0_valid;
  logic [BOX_W-1:0]      s0_near [0:NSLAB-1];  // the face entered first
  logic [BOX_W-1:0]      s0_far  [0:NSLAB-1];
  logic signed [T_W-1:0] s0_t_max;
  logic signed [DIFF_W-1:0] s0_drift;

  // t_max reaches 2^(T_W-1)-1, so the round-up constant overflows T_W. Widened
  // explicitly: this was previously correct only because an unsized literal
  // dragged the whole expression to 32-bit signed, which is the right answer
  // for a reason that would not survive someone changing DRIFT_SH.
  wire signed [T_W:0] drift_ceil =
      ((T_W+1)'(t_max_in) + (T_W+1)'((1 <<< DRIFT_SH) - 1)) >>> DRIFT_SH;

  integer i;
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s0_valid <= 1'b0;
      s0_t_max <= '0;
      s0_drift <= '0;
      for (i = 0; i < NSLAB; i = i + 1) begin
        s0_near[i] <= '0;
        s0_far[i]  <= '0;
      end
    end else if (pipe_en) begin
      s0_valid <= s00_axis_tvalid;
      if (s00_axis_tvalid) begin
        s0_t_max <= t_max_in;
        s0_drift <= DIFF_W'(drift_ceil);
        for (i = 0; i < NSLAB; i = i + 1) begin
          // i % 3 is the axis; inv_dir's sign is a ray constant.
          if (c0_neg[i % 3]) begin
            s0_near[i] <= box_hi_in[i];
            s0_far[i]  <= box_lo_in[i];
          end else begin
            s0_near[i] <= box_lo_in[i];
            s0_far[i]  <= box_hi_in[i];
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE 00d -- the twelve subtracts
  // --------------------------------------------------------------------------
  // Six near and six far differences, each BOX_W minus O_W into DIFF_W. This is
  // its own stage so that stage 00p below can be a plain register copy: the
  // subtract must be BEFORE the operand register, or the carry chain ends up on
  // the register-to-DSP path.
  logic                     s1_valid;
  logic signed [DIFF_W-1:0] s1_near [0:NSLAB-1];
  logic signed [DIFF_W-1:0] s1_far  [0:NSLAB-1];
  logic signed [T_W-1:0]    s1_t_max;
  logic signed [DIFF_W-1:0] s1_drift;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s1_valid <= 1'b0;
      s1_t_max <= '0;
      s1_drift <= '0;
      for (i = 0; i < NSLAB; i = i + 1) begin
        s1_near[i] <= '0;
        s1_far[i]  <= '0;
      end
    end else if (pipe_en) begin
      s1_valid <= s0_valid;
      if (s0_valid) begin
        s1_t_max <= s0_t_max;
        s1_drift <= s0_drift;
        for (i = 0; i < NSLAB; i = i + 1) begin
          s1_near[i] <= DIFF_W'($signed({1'b0, s0_near[i]})) - DIFF_W'(c1_o[i % 3]);
          s1_far[i]  <= DIFF_W'($signed({1'b0, s0_far[i]}))  - DIFF_W'(c1_o[i % 3]);
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE 00p -- operand registers the DSPs absorb as AREG/BREG
  // --------------------------------------------------------------------------
  // Declared at exactly the DSP48E1's port widths and marked keep. Without the
  // keep Vivado absorbs BOTH this and stage 00d as AREG=2, leaving nothing in
  // fabric and putting the subtract's carry chain back on the path into the
  // multiplier array -- the axis_fixed_norm3 lesson, where the routed netlist
  // read AREG=0 BREG=0 MREG=0 PREG=1 and the operand route plus the whole array
  // sat in one cycle against a 3.7 ns Setup_dsp48e1_CLK_A arc. The added stage
  // has to be an EXTRA register, not a moved one.
  (* keep = "true" *) logic signed [DIFF_W-1:0] s2_near [0:NSLAB-1];
  (* keep = "true" *) logic signed [DIFF_W-1:0] s2_far  [0:NSLAB-1];
  (* keep = "true" *) logic signed [INVD_W-1:0] s2_invd [0:NSLAB-1];
  (* keep = "true" *) logic signed [C_W-1:0] s2_cnear [0:NSLAB-1];
  (* keep = "true" *) logic signed [C_W-1:0] s2_cfar  [0:NSLAB-1];
  logic                     s2_valid;
  logic signed [T_W-1:0]    s2_t_max;
  logic signed [DIFF_W-1:0] s2_drift;
  logic                     s2_degen [0:NSLAB-1];

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s2_valid <= 1'b0;
      s2_t_max <= '0;
      s2_drift <= '0;
      for (i = 0; i < NSLAB; i = i + 1) begin
        s2_near[i]  <= '0;
        s2_far[i]   <= '0;
        s2_invd[i]  <= '0;
        s2_degen[i] <= 1'b0;
        s2_cnear[i] <= '0;
        s2_cfar[i]  <= '0;
      end
    end else if (pipe_en) begin
      s2_valid <= s1_valid;
      if (s1_valid) begin
        s2_t_max <= s1_t_max;
        s2_drift <= s1_drift;
        for (i = 0; i < NSLAB; i = i + 1) begin
          s2_near[i]  <= s1_near[i];
          s2_far[i]   <= s1_far[i];
          s2_invd[i]  <= c2_invd[i % 3];
          s2_degen[i] <= c2_degen[i % 3];
          s2_cnear[i] <= c2_cnear[i % 3];
          s2_cfar[i]  <= c2_cfar[i % 3];
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE mul -- twelve products, and the degenerate compares beside them
  // --------------------------------------------------------------------------
  // Plain `*` on registered, port-width operands: DIFF_W x INVD_W is 18x25,
  // which is one DSP48E1 with no fabric cascade. No use_dsp attribute -- the
  // one appearance of that in this tree is a commented-out record of forcing
  // multiplies OUT of DSPs and losing 2.4 ns of WNS for it.
  //
  // The `+ C` is the DSP48E1's post-adder, and it is why this block closes as
  // well as it does. Written the obvious way instead --
  //
  //     far = ((p + (2^T_SHIFT - 1)) >>> T_SHIFT) + eps
  //
  // -- the discarded low bits let Vivado build it as a 29-bit fabric add rather
  // than a 43-bit one, but 29 bits is still 8 CARRY4 in an 11-level path
  // hanging off a DSP output, and that path WAS this block's critical path at
  // -1.198 ns. Both terms are ray constants, so folding them into C moves the
  // whole carry chain out of the fabric and leaves the shift (pure wiring) and
  // the saturation compare.
  //
  // Worth stating that this is the opposite of what issue #36 found: moving a
  // negate INTO the post-adder cost 1.5 ns there against giving it its own
  // cycle. The C path into a DSP is not free. It wins here because what it
  // removes is a carry chain and not a negate.
  //
  // Rule 4's compare runs in parallel with the multiply rather than after it.
  // For a degenerate axis inv_dir is zero, so no swap happened at stage 00a and
  // s2_near/s2_far still hold the lo/hi differences the rule is written in.
  logic                     s3_valid;
  logic signed [PROD_W-1:0] s3_pnear [0:NSLAB-1];
  logic signed [PROD_W-1:0] s3_pfar  [0:NSLAB-1];
  logic                     s3_degen [0:NSLAB-1];
  logic                     s3_degen_ok [0:NSLAB-1];
  logic signed [T_W-1:0]    s3_t_max;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s3_valid <= 1'b0;
      s3_t_max <= '0;
      for (i = 0; i < NSLAB; i = i + 1) begin
        s3_pnear[i]    <= '0;
        s3_pfar[i]     <= '0;
        s3_degen[i]    <= 1'b0;
        s3_degen_ok[i] <= 1'b0;
      end
    end else if (pipe_en) begin
      s3_valid <= s2_valid;
      if (s2_valid) begin
        s3_t_max <= s2_t_max;
        for (i = 0; i < NSLAB; i = i + 1) begin
          s3_pnear[i] <= s2_near[i] * s2_invd[i] + s2_cnear[i];
          s3_pfar[i]  <= s2_far[i]  * s2_invd[i] + s2_cfar[i];
          s3_degen[i] <= s2_degen[i];
          // "the origin is inside this slab, widened by how far the ray can
          // still drift along the axis": d_lo <= drift && d_hi >= -drift.
          s3_degen_ok[i] <= (s2_near[i] <= s2_drift) && (s2_far[i] >= -s2_drift);
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE sat -- directed shift, per-axis EPS, saturate
  // --------------------------------------------------------------------------
  // Nothing but a shift and a saturate: rules 2 and 3 were both applied by the
  // DSP's post-adder one stage back, so what is left here is wiring and a
  // compare. The shift is arithmetic, which floors -- the far side already had
  // its round-up constant added, so flooring it IS the ceil.
  //
  // A degenerate axis that passes rule 4's test contributes no constraint, so
  // its near goes to the floor of the range and its far to the ceiling. One
  // that fails contributes the opposite, which forces the miss through the same
  // comparison as everything else -- there is no separate early-out path.
  logic                  s4_valid;
  logic signed [T_W-1:0] s4_near [0:NSLAB-1];
  logic signed [T_W-1:0] s4_far  [0:NSLAB-1];
  logic signed [T_W-1:0] s4_t_max;

  function automatic logic signed [T_W-1:0] sat_t(input logic signed [SHIFT_W-1:0] v);
    if (v > SHIFT_W'(T_MAX_Q))      return T_MAX_Q;
    else if (v < SHIFT_W'(T_MIN_Q)) return T_MIN_Q;
    else                            return v[T_W-1:0];
  endfunction

  logic signed [SHIFT_W-1:0] near_wide [0:NSLAB-1];
  logic signed [SHIFT_W-1:0] far_wide  [0:NSLAB-1];

  always_comb begin
    for (int k = 0; k < NSLAB; k = k + 1) begin
      near_wide[k] = SHIFT_W'(s3_pnear[k] >>> T_SHIFT);
      far_wide[k]  = SHIFT_W'(s3_pfar[k]  >>> T_SHIFT);
    end
  end

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s4_valid <= 1'b0;
      s4_t_max <= '0;
      for (i = 0; i < NSLAB; i = i + 1) begin
        s4_near[i] <= '0;
        s4_far[i]  <= '0;
      end
    end else if (pipe_en) begin
      s4_valid <= s3_valid;
      if (s3_valid) begin
        s4_t_max <= s3_t_max;
        for (i = 0; i < NSLAB; i = i + 1) begin
          if (s3_degen[i]) begin
            s4_near[i] <= s3_degen_ok[i] ? T_MIN_Q : T_MAX_Q;
            s4_far[i]  <= s3_degen_ok[i] ? T_MAX_Q : T_MIN_Q;
          end else begin
            s4_near[i] <= sat_t(near_wide[i]);
            s4_far[i]  <= sat_t(far_wide[i]);
          end
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE red -- reduce across the three axes
  // --------------------------------------------------------------------------
  // t0 starts at 0 because a ray starts at its origin; t1 starts at the cull
  // distance. Two 4-way reductions per box, at T_W, in two stages: as one stage they
  // were this block's critical path however they were written, -0.947 ns at 5 ns and
  // the traversal unit's only miss at 6 ns.
  logic                  s5_valid, s6_valid;
  logic signed [T_W-1:0] s5_t0a [0:1], s5_t0b [0:1], s6_t0 [0:1];
  logic signed [T_W-1:0] s5_t1a [0:1], s5_t1b [0:1], s6_t1 [0:1];

  function automatic logic signed [T_W-1:0] max2(input logic signed [T_W-1:0] a, input logic signed [T_W-1:0] b);
    return a > b ? a : b;
  endfunction
  function automatic logic signed [T_W-1:0] min2(input logic signed [T_W-1:0] a, input logic signed [T_W-1:0] b);
    return a < b ? a : b;
  endfunction

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      s5_valid <= 1'b0;
      s6_valid <= 1'b0;
      for (i = 0; i < 2; i = i + 1) begin
        s5_t0a[i] <= '0; s5_t0b[i] <= '0; s6_t0[i] <= '0;
        s5_t1a[i] <= '0; s5_t1b[i] <= '0; s6_t1[i] <= '0;
      end
    end else if (pipe_en) begin
      s5_valid <= s4_valid;
      s6_valid <= s5_valid;
      for (i = 0; i < 2; i = i + 1) begin
        s5_t0a[i] <= max2(s4_near[i*3+0], T_W'(0));
        s5_t0b[i] <= max2(s4_near[i*3+1], s4_near[i*3+2]);
        s5_t1a[i] <= min2(s4_far[i*3+0], s4_t_max);
        s5_t1b[i] <= min2(s4_far[i*3+1], s4_far[i*3+2]);
        s6_t0[i]  <= max2(s5_t0a[i], s5_t0b[i]);
        s6_t1[i]  <= min2(s5_t1a[i], s5_t1b[i]);
      end
    end
  end

  // --------------------------------------------------------------------------
  // STAGE m00 -- hit, ordering, output register
  // --------------------------------------------------------------------------
  // near_is_1 is the front-to-back ordering bit the traversal FSM consumes: a
  // miss never wins, and a tie keeps box 0, so this and sim/slab_model.py agree
  // on an arbitrary but fixed choice.
  //
  // t0 is forced to zero on a miss. The FSM never reads it in that case, but
  // the model returns zero there and a block that returned stale reduction
  // state instead would be bit-exact only on the cases anyone bothered to look
  // at.
  wire hit0 = s6_t0[0] <= s6_t1[0];
  wire hit1 = s6_t0[1] <= s6_t1[1];
  wire near_is_1 = hit1 && (!hit0 || (s6_t0[1] < s6_t0[0]));

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn == 0) begin
      m00_axis_tvalid <= 1'b0;
      m00_axis_tdata  <= '0;
    end else if (pipe_en) begin
      m00_axis_tvalid <= s6_valid;
      if (s6_valid) begin
        m00_axis_tdata <= M00_W'({near_is_1,
                                  hit1, hit1 ? s6_t0[1] : T_W'(0),
                                  hit0, hit0 ? s6_t0[0] : T_W'(0)});
      end
    end
  end

endmodule
`default_nettype wire
