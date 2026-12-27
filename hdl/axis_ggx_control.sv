`timescale 1ns / 1ps
`default_nettype none

module axis_ggx_control #
  (
		parameter integer C_S00_AXIS_TDATA_WIDTH	= 64,
		parameter integer C_M00_AXIS_TDATA_WIDTH	= 32,   // Oct32: {w_field, u_field}
    parameter integer FRAC_BITS               = 32
	)
  (
  		// Ports of Axi Slave Bus Interface S00_AXIS
		input wire  s00_axis_aclk, s00_axis_aresetn,
		input wire  s00_axis_tlast, s00_axis_tvalid,
    // Input data comes in as 3-beat 64-bit packets
    // Beat0: {start_index, burst_len, seed_base}, Beat1: {view_y, view_x}, Beat2: {alpha, view_z}
    // TLAST=1 on the third beat (Beat2, 0-indexed), or on Beat0 for a matte Command
		input wire [C_S00_AXIS_TDATA_WIDTH-1 : 0] s00_axis_tdata,
		input wire [(C_S00_AXIS_TDATA_WIDTH/8)-1: 0] s00_axis_tstrb,
		output logic  s00_axis_tready,

		// Ports of Axi Master Bus Interface M00_AXIS
		input wire  m00_axis_aclk, m00_axis_aresetn,
		input wire  m00_axis_tready,
		output logic  m00_axis_tvalid, m00_axis_tlast, // TLAST=1 on last sample of burst
		output logic [C_M00_AXIS_TDATA_WIDTH-1 : 0] m00_axis_tdata, // Oct32 {w_field, u_field}
		output logic [(C_M00_AXIS_TDATA_WIDTH/8)-1: 0] m00_axis_tstrb
	);

  // ---------------------------------------------------------------------------
  // Command parsing (3 beats):
  // Beat0: {start_index[15:0], burst_len[15:0], seed_base[31:0]}
  // Beat1: {view_y(Q1.31), view_x(Q1.31)}
  // Beat2: {alpha(UQ0.32), view_z(Q1.31)}
  //
  // start_index is where in the Sobol sequence the Burst begins, so a pixel that
  // asks for one Sample per frame can carry on its own sequence.
  //
  // A MATTE Command is Beat0 alone, with TLAST. It means view = the normal and
  // alpha = 1, whose Samples are cosine distributed, and gives the same words as
  // spelling that out in three beats. Its basis is a constant, so it never enters
  // u_basis and can follow the last Command by 2 cycles instead of 17.
  // ---------------------------------------------------------------------------
  // COMMANDS OVERLAP. The FSM only parses and dispatches; it does not follow a
  // Burst through the Lane. It used to, from B0 to the Burst's last output beat,
  // which made every Command cost ~440 cycles + N: ~200 of basis and ~240 of
  // pipeline drain, both spent with the per-sample path idle. Now a Command is
  // handed to the basis and to the sampler in one cycle and the next is parsed
  // behind it, so the cost is max(N + 1, 17) -- 17 being how
  // often the folded inverse-sqrts inside u_basis take a value.
  //
  // Order is what keeps this correct, and nothing else does: u_basis, u_sampler
  // and every per-sample block are FIFOs, so the k-th basis out belongs to the
  // k-th Burst. TLAST is the only thing that advances a basis (see below), so a
  // lost or spurious TLAST would mis-pair every Burst after it.
  typedef enum logic [1:0] {
    ST_WAIT_B0  = 2'd0,
    ST_WAIT_B1  = 2'd1,
    ST_WAIT_B2  = 2'd2,
    ST_DISPATCH = 2'd3
  } state_t;

  state_t state;

  logic [15:0] burst_len_reg;
  logic [15:0] start_index_reg;
  logic        matte_reg;
  logic [31:0] seed_base_reg;
  logic [31:0] alpha_reg;
  logic signed [31:0] view_x_reg, view_y_reg, view_z_reg;

  // The basis is consumed at two points ~67 cycles apart -- Vh.z entering
  // projected_area, all of it entering reproject -- so near a Burst boundary the
  // two points are working on different Commands. Each gets its own current copy
  // and advances on ITS OWN last beat. The next one waits in vhz_next and in
  // u_basis_wait, or is the matte constant; matte_q says which.
  //   vhz_*   : for projected_area
  //   basis_* : for reproject
  logic vhz_valid_reg, vhz_next_valid;
  logic signed [31:0] vhz_reg, vhz_next;
  logic basis_valid_reg;
  logic signed [95:0] basis_vh_reg;
  logic signed [95:0] basis_t1_reg;
  logic signed [95:0] basis_t2_reg;

  // ---------------------------------------------------------------------------
  // Event-basis stage (once per Command, several Commands in flight)
  // ---------------------------------------------------------------------------
  wire basis_in_ready;
  wire scmd_in_ready;
  logic alpha_full;
  // Dispatch hands one Command to both consumers in the same cycle or to
  // neither, so each valid waits on the OTHER consumer's ready.
  logic matte_full;
  wire dispatching    = (state == ST_DISPATCH) && !matte_full && (matte_reg || !alpha_full);
  wire basis_in_valid = dispatching && !matte_reg && scmd_in_ready;
  wire scmd_in_valid  = dispatching && (matte_reg || basis_in_ready);
  wire dispatch_fire  = scmd_in_valid && scmd_in_ready;
  wire dispatch_basis = dispatch_fire && !matte_reg;
  wire basis_out_valid;
  // Flops only: this is the enable of u_basis's whole back half, so no per-sample
  // handshake may reach it combinationally.
  wire unst_in_ready;
  wire basis_out_ready = !vhz_next_valid && unst_in_ready;
  wire basis_out_fire = basis_out_valid && basis_out_ready;
  wire signed [95:0] basis_out_vh;
  wire signed [95:0] basis_out_t1;
  wire signed [95:0] basis_out_t2;

  wire [127:0] basis_in_data = {
    alpha_reg,
    view_z_reg,
    view_y_reg,
    view_x_reg
  };

  axis_ggx_event_basis u_basis (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b0),
    .s00_axis_tvalid(basis_in_valid),
    .s00_axis_tdata(basis_in_data),
    .s00_axis_tstrb('1),
    .s00_axis_tready(basis_in_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(basis_out_ready),
    .m00_axis_tvalid(basis_out_valid),
    .m00_axis_tlast(),
    .m00_axis_tdata(basis_out_vh),
    .m00_axis_tstrb(),
    .T1(basis_out_t1),
    .T2(basis_out_t2)
  );

  // ---------------------------------------------------------------------------
  // Unstretch: fold alpha into the basis, once per Command.
  //
  // u_basis does not carry alpha through, so it queues here from dispatch. The
  // depth bounds the Commands inside u_basis; dispatch waits when it is full.
  //
  // Vh.z is what the unstretch leaves alone, and projected_area wants it ~67
  // cycles before reproject wants the basis, so it is taken from u_basis directly
  // and this step's 17 cycles never reach the first Sample.
  // ---------------------------------------------------------------------------
  localparam int ALPHA_DEPTH = 32;
  // LUTRAM, not the block RAM Vivado picks by itself: that one's clock-to-out
  // held WNS at -0.869.
  (* ram_style = "distributed" *) logic [31:0] alpha_q [0:ALPHA_DEPTH-1];
  logic [$clog2(ALPHA_DEPTH)-1:0] alpha_wr, alpha_rd;
  logic [$clog2(ALPHA_DEPTH):0]   alpha_count;
  assign alpha_full = alpha_count[$clog2(ALPHA_DEPTH)];

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      alpha_wr <= '0; alpha_rd <= '0; alpha_count <= '0;
    end else begin
      if (dispatch_basis) alpha_wr <= alpha_wr + 1'b1;
      if (basis_out_fire) alpha_rd <= alpha_rd + 1'b1;
      alpha_count <= alpha_count + dispatch_basis - basis_out_fire;
    end
    if (dispatch_basis) alpha_q[alpha_wr] <= alpha_reg;
  end

  // ---------------------------------------------------------------------------
  // Which Commands are matte, in order, for the two basis consumers.
  //
  // One memory, two read pointers: each consumer reads its own next Command. The
  // slower one, reproject, sets the occupancy. A matte Command can follow another
  // by 2 cycles and takes ~110 to get from here to reproject, hence 64.
  // ---------------------------------------------------------------------------
  localparam int MATTE_DEPTH = 64;
  localparam int MATTE_AW    = $clog2(MATTE_DEPTH);
  (* ram_style = "distributed" *) logic matte_q [0:MATTE_DEPTH-1];
  logic [MATTE_AW:0] matte_wr, matte_rd_vhz, matte_rd_basis;   // one wrap bit
  wire vhz_queued   = matte_wr != matte_rd_vhz;
  wire basis_queued = matte_wr != matte_rd_basis;
  wire vhz_matte    = matte_q[matte_rd_vhz[MATTE_AW-1:0]];
  wire basis_matte  = matte_q[matte_rd_basis[MATTE_AW-1:0]];
  wire vhz_take, basis_take;

  // Registered, and one entry early, so a pop never reaches dispatch in the same
  // cycle. Pushes are at least 2 cycles apart, so one entry is enough.
  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      matte_wr <= '0; matte_rd_vhz <= '0; matte_rd_basis <= '0; matte_full <= 1'b0;
    end else begin
      if (dispatch_fire) matte_wr       <= matte_wr + 1'b1;
      if (vhz_take)      matte_rd_vhz   <= matte_rd_vhz + 1'b1;
      if (basis_take)    matte_rd_basis <= matte_rd_basis + 1'b1;
      matte_full <= (matte_wr - matte_rd_basis) >= (MATTE_AW+1)'(MATTE_DEPTH-1);
    end
    if (dispatch_fire) matte_q[matte_wr[MATTE_AW-1:0]] <= matte_reg;
  end

  wire unst_m_valid, unst_m_ready;
  wire signed [95:0] unst_m_vh, unst_m_t1, unst_m_t2;

  axis_ggx_basis_unstretch u_unstretch (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .s_axis_tvalid(basis_out_fire),
    .s_axis_tready(unst_in_ready),
    .s_vh(basis_out_vh),
    .s_t1(basis_out_t1),
    .s_t2(basis_out_t2),
    .s_alpha(alpha_q[alpha_rd]),
    .m_axis_tvalid(unst_m_valid),
    .m_axis_tready(unst_m_ready),
    .m_vh(unst_m_vh),
    .m_t1(unst_m_t1),
    .m_t2(unst_m_t2)
  );

  // Bases waiting for their first Sample. It reaches reproject ~67 cycles after
  // Vh.z was handed out, four Commands later at one every 17 cycles. Without places
  // for them the wait backs up through u_unstretch and stalls u_basis.
  wire unst_valid, unst_ready;
  wire signed [95:0] unst_vh, unst_t1, unst_t2;
  wire unst_full;
  assign unst_m_ready = !unst_full;
  fifo_lutram #(
    .W(288), .D(8)
  ) u_basis_wait (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .push(unst_m_valid && unst_m_ready),
    .d({unst_m_t2, unst_m_t1, unst_m_vh}),
    .full(unst_full),
    .valid(unst_valid),
    .q({unst_t2, unst_t1, unst_vh}),
    .pop(unst_valid && unst_ready)
  );

  // ---------------------------------------------------------------------------
  // Per-sample u generation (u2,u1)
  // ---------------------------------------------------------------------------
  // The sampler needs nothing from the basis, so it starts as soon as it is free
  // and its first Sample waits at projected_area for Vh.z. The queue has to cover the
  // Commands inside u_basis, or bursts of about 15 Samples fill the sampler, block
  // dispatch and let u_basis run dry.
  wire sampler_cmd_valid;
  wire sampler_cmd_ready;
  wire [63:0] sampler_cmd_data;

  wire scmd_full;
  assign scmd_in_ready = !scmd_full;
  fifo_lutram #(
    .W(64), .D(16)
  ) u_sampler_cmd_fifo (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .push(scmd_in_valid && scmd_in_ready),
    .d({start_index_reg, burst_len_reg, seed_base_reg}),
    .full(scmd_full),
    .valid(sampler_cmd_valid),
    .q(sampler_cmd_data),
    .pop(sampler_cmd_valid && sampler_cmd_ready)
  );

  wire sampler_out_valid;
  wire sampler_out_ready;
  wire sampler_out_last;
  wire [63:0] sampler_out_data; // {u2, u1} = {dim1, dim0}

  axis_pre_ggx_sampler u_sampler (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(1'b1),
    .s00_axis_tvalid(sampler_cmd_valid),
    .s00_axis_tdata(sampler_cmd_data),
    .s00_axis_tstrb('1),
    .s00_axis_tready(sampler_cmd_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(sampler_out_ready),
    .m00_axis_tvalid(sampler_out_valid),
    .m00_axis_tlast(sampler_out_last),
    .m00_axis_tdata(sampler_out_data),
    .m00_axis_tstrb()
  );

  // ---------------------------------------------------------------------------
  // Projected-area parameterization stage:
  // input  {Vh.z, u2, u1}
  // output {t2, t1}
  // ---------------------------------------------------------------------------
  wire proj_in_valid = vhz_valid_reg && sampler_out_valid;
  wire proj_in_ready;
  wire proj_out_valid;
  wire proj_out_last;
  wire signed [63:0] proj_out_t2_t1;

  wire reproj_in_valid;
  wire reproj_in_ready;
  wire reproj_out_valid;
  wire reproj_out_last;
  wire [31:0] reproj_out_h;   // Oct32 fields

  wire [95:0] proj_in_data = {
    vhz_reg,                 // Vh.z (Q1.31)
    sampler_out_data[63:32], // u2 (UQ0.32)
    sampler_out_data[31:0]   // u1 (UQ0.32)
  };

  assign sampler_out_ready = vhz_valid_reg && proj_in_ready;

  wire proj_to_skid_ready;
  wire [63:0] skid_proj_out_t2_t1;
  wire skid_proj_out_valid;
  wire skid_proj_out_last;
  wire skid_to_reproj_ready;
  // No gate on basis_valid_reg here, and none is needed. Both leave u_basis
  // in the same cycle (a matte Command's are constants, there from dispatch), so a Sample that got past the vhz gate already
  // has its basis one hand-over away, and that hand-over is the previous Burst's
  // last beat leaving this very port. The check below holds the design to it.
  // synthesis translate_off
  always @(posedge s00_axis_aclk)
    if (s00_axis_aresetn && skid_proj_out_valid && !basis_valid_reg)
      $fatal(1, "axis_ggx_control: a Sample reached reproject before its basis");
  // synthesis translate_on

  axis_fifo_2deep #(
    .DATA_WIDTH(64)
  ) u_skid_proj (
    .clk(s00_axis_aclk),
    .resetn(s00_axis_aresetn),
    .s_axis_tvalid(proj_out_valid),
    .s_axis_tready(proj_to_skid_ready),
    .s_axis_tdata(proj_out_t2_t1),
    .s_axis_tlast(proj_out_last),
    .m_axis_tvalid(skid_proj_out_valid),
    .m_axis_tready(skid_to_reproj_ready),
    .m_axis_tdata(skid_proj_out_t2_t1),
    .m_axis_tlast(skid_proj_out_last)
  );

  axis_ggx_projected_area u_projected_area (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(sampler_out_last),
    .s00_axis_tvalid(proj_in_valid),
    .s00_axis_tdata(proj_in_data),
    .s00_axis_tstrb('1),
    .s00_axis_tready(proj_in_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(proj_to_skid_ready),
    .m00_axis_tvalid(proj_out_valid),
    .m00_axis_tlast(proj_out_last),
    .m00_axis_tdata(proj_out_t2_t1),
    .m00_axis_tstrb()
  );

  // ---------------------------------------------------------------------------
  // Reprojection + normalization stage:
  // input  {Vh, T2, T1, {t2,t1}}
  // output {hz, hy, hx}
  // ---------------------------------------------------------------------------
  wire [351:0] reproj_in_data = {
    basis_vh_reg,
    basis_t2_reg,
    basis_t1_reg,
    skid_proj_out_t2_t1
  };

  axis_ggx_reproject_normalize u_reproject_normalize (
    .s00_axis_aclk(s00_axis_aclk),
    .s00_axis_aresetn(s00_axis_aresetn),
    .s00_axis_tlast(skid_proj_out_last),
    .s00_axis_tvalid(skid_proj_out_valid),
    .s00_axis_tdata(reproj_in_data),
    .s00_axis_tstrb('1),
    .s00_axis_tready(skid_to_reproj_ready),

    .m00_axis_aclk(s00_axis_aclk),
    .m00_axis_aresetn(s00_axis_aresetn),
    .m00_axis_tready(m00_axis_tready),
    .m00_axis_tvalid(reproj_out_valid),
    .m00_axis_tlast(reproj_out_last),
    .m00_axis_tdata(reproj_out_h),
    .m00_axis_tstrb()
  );
  assign reproj_in_valid = skid_proj_out_valid;
  assign reproj_in_ready = skid_to_reproj_ready;

  // ---------------------------------------------------------------------------
  // Control FSM
  // ---------------------------------------------------------------------------
  wire cmd_fire = s00_axis_tvalid && s00_axis_tready;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      state <= ST_WAIT_B0;
      burst_len_reg <= '0;
      start_index_reg <= '0;
      matte_reg <= 1'b0;
      seed_base_reg <= '0;
      alpha_reg <= '0;
      view_x_reg <= '0;
      view_y_reg <= '0;
      view_z_reg <= '0;
    end else begin
      case (state)
        ST_WAIT_B0: begin
          if (cmd_fire) begin
            seed_base_reg   <= s00_axis_tdata[31:0];
            burst_len_reg   <= s00_axis_tdata[47:32];
            start_index_reg <= s00_axis_tdata[63:48];
            matte_reg       <= s00_axis_tlast;
            if (s00_axis_tlast) state <= ST_DISPATCH;
            else                state <= ST_WAIT_B1;
          end
        end

        ST_WAIT_B1: begin
          if (cmd_fire) begin
            if (s00_axis_tlast) begin
              state <= ST_WAIT_B0;
            end else begin
              view_x_reg <= $signed(s00_axis_tdata[31:0]);
              view_y_reg <= $signed(s00_axis_tdata[63:32]);
              state <= ST_WAIT_B2;
            end
          end
        end

        ST_WAIT_B2: begin
          if (cmd_fire) begin
            if (!s00_axis_tlast) begin
              state <= ST_WAIT_B0;
            end else begin
              view_z_reg <= $signed(s00_axis_tdata[31:0]);
              alpha_reg <= s00_axis_tdata[63:32];
              state <= ST_DISPATCH;
            end
          end
        end

        ST_DISPATCH: begin
          if (dispatch_fire) begin
            state <= ST_WAIT_B0;
          end
        end

        default: state <= ST_WAIT_B0;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Basis hand-over. Each consumer refills when its current copy is empty or its
  // Burst's last beat is leaving, so a basis that is ready in time costs no bubble.
  // ---------------------------------------------------------------------------
  wire vhz_done   = proj_in_valid && proj_in_ready && sampler_out_last;
  wire vhz_load   = !vhz_valid_reg || vhz_done;
  wire basis_done = skid_proj_out_valid && skid_to_reproj_ready && skid_proj_out_last;
  wire basis_load = !basis_valid_reg || basis_done;

  // The next Command's basis is there if it is matte or if u_basis has delivered.
  assign vhz_take   = vhz_load   && vhz_queued   && (vhz_matte   || vhz_next_valid);
  assign basis_take = basis_load && basis_queued && (basis_matte || unst_valid);
  assign unst_ready = basis_load && basis_queued && !basis_matte;

  // What u_basis and u_unstretch give for view = (0, 0, 0x7FFFFFFF), alpha =
  // 0xFFFFFFFF, to the bit. test_command_overlap.py holds the two together.
  localparam logic [31:0] MATTE_VHZ = 32'h7FFF_C000;
  localparam logic [31:0] MATTE_ONE = 32'h7FFF_FFFE;

  always_ff @(posedge s00_axis_aclk) begin
    if (s00_axis_aresetn==0) begin
      vhz_valid_reg   <= 1'b0;
      vhz_next_valid  <= 1'b0;
      basis_valid_reg <= 1'b0;
      vhz_reg      <= '0;
      vhz_next     <= '0;
      basis_vh_reg <= '0;
      basis_t1_reg <= '0;
      basis_t2_reg <= '0;
    end else begin
      if (vhz_load) begin
        vhz_valid_reg <= vhz_take;
        vhz_reg       <= vhz_matte ? MATTE_VHZ : vhz_next;
        if (vhz_take && !vhz_matte) vhz_next_valid <= 1'b0;
      end
      // Exclusive with the clear above: this needs vhz_next_valid low.
      if (basis_out_fire) begin
        vhz_next_valid <= 1'b1;
        vhz_next       <= basis_out_vh[95:64];
      end
      if (basis_load) begin
        basis_valid_reg <= basis_take;
        basis_vh_reg    <= basis_matte ? {MATTE_VHZ, 64'b0}        : unst_vh;
        basis_t1_reg    <= basis_matte ? {64'b0, MATTE_ONE}        : unst_t1;
        basis_t2_reg    <= basis_matte ? {32'b0, MATTE_ONE, 32'b0} : unst_t2;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Top-level AXIS mapping
  // Oct32 of the GGX half-vector, unstretched (see u_unstretch).
  // ---------------------------------------------------------------------------
  wire cmd_parse_state = (state == ST_WAIT_B0) ||
                         (state == ST_WAIT_B1) ||
                         (state == ST_WAIT_B2);

  assign s00_axis_tready = cmd_parse_state;

  assign m00_axis_tvalid = reproj_out_valid;
  assign m00_axis_tlast  = reproj_out_last;
  assign m00_axis_tdata  = reproj_out_h;
  assign m00_axis_tstrb  = '1;

endmodule
`default_nettype wire
