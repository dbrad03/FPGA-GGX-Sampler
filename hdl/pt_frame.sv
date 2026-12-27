`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// pt_frame -- a frame of the live picture: who gets paths, and what the pixels keep.
// live() of pt/preview.cpp, bit for bit.
//
// What a pixel remembers lies in DDR in the order the pixels are taken, 16 in a row at a
// time from all over the picture, so a frame is one stream in and one out:
//
//   state in -> choose -> window -> pt_core -> window -> blend -> state out, picture out
//
//   choose   the pixel's part gives a weight; one accumulator, a path per `limit`
//   window   1,024 pixels, for paths come back in any order. A chunk of 16 leaves, in
//            order, once all its paths are back.
//
// The host may write everything but the scene at any time: it counts from the next
// frame. `start` begins one, `busy` falls when its last pixel has left.
// ============================================================================
module pt_frame
  import pt_ports_pkg::*;
  (
    input  wire          aclk, aresetn,

    // As pt_core's, and 10 weights, 11 tone curve, 12 the frame's own settings
    input  wire          host_we,
    input  wire  [3:0]   host_sel,
    input  wire  [13:0]  host_addr,
    input  wire  [211:0] host_data,

    input  wire          start,
    output logic         busy,
    output logic [31:0]  cycles,         // of the frame, running while busy
    output logic [31:0]  paths,

    // {10'b0, mean zyx 28 bits each, part, n, paths ever}, a pixel a beat
    input  wire          s_axis_tvalid,
    input  wire  [127:0] s_axis_tdata,
    output wire          s_axis_tready,
    output wire          m_axis_tvalid,
    output wire  [127:0] m_axis_tdata,
    output wire          m_axis_tlast,
    input  wire          m_axis_tready,

    // Two pixels a beat, {8'b0, blue, green, red} each, the first one low
    output logic         pic_tvalid,
    output logic [63:0]  pic_tdata,
    output logic         pic_tlast,
    input  wire          pic_tready
  );

  localparam logic [3:0] AT_SETTING = 9, AT_WEIGHT = 10, AT_TONE = 11, AT_FRAME = 12;
  localparam int WAW = 10, CAW = WAW - 4;            // the window: pixels, chunks

  // --------------------------------------------------------------------------
  // Settings. The core's wait here until a frame starts.
  // --------------------------------------------------------------------------
  logic         h_we;
  logic [3:0]   h_sel;
  logic [13:0]  h_addr;
  logic [211:0] h_data;
  always_ff @(posedge aclk) begin
    h_we <= host_we && aresetn; h_sel <= host_sel; h_addr <= host_addr; h_data <= host_data;
  end

  typedef struct packed {
    logic [6:0]  step_across;            // from chunk to chunk
    logic [9:0]  step_down;
    logic [9:0]  down;                   // the picture's size: rows, chunks in a row
    logic [6:0]  across;
    logic [9:0]  top, left;
    logic [15:0] acc;                    // where the accumulator starts
    logic [15:0] limit;
    logic [11:0] history;
    logic        even;                   // one path each, whatever the weights
  } frame_t;
  frame_t next_f, f;
  always_ff @(posedge aclk) if (h_we && h_sel == AT_FRAME) next_f <= h_data[$bits(frame_t)-1:0];

  typedef enum logic [1:0] {SWEEP, IDLE, COPY, RUN} state_t;
  state_t state;
  logic [WAW-1:0] sweep;                 // clears the window after a reset; counts settings
  wire  [71:0]    kept;
  lutram #(.W(72), .D(16)) u_kept (.clk(aclk), .we(h_we && h_sel == AT_SETTING), .wa(h_addr[3:0]), .d(h_data[71:0]), .ra(sweep[3:0]), .q(kept));

  logic         c_we;
  logic [3:0]   c_sel;
  logic [13:0]  c_addr;
  logic [211:0] c_data;
  always_ff @(posedge aclk) begin
    c_we   <= aresetn && ((state == COPY && sweep[3:0] < 4'd12) || (h_we && h_sel < AT_SETTING));
    c_sel  <= state == COPY ? AT_SETTING : h_sel;
    c_addr <= state == COPY ? 14'(sweep[3:0]) : h_addr;
    c_data <= state == COPY ? 212'(kept) : h_data;
  end

  wire left_last;                        // the frame's last pixel leaves
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      state <= SWEEP; sweep <= '0; busy <= 1'b1;
    end else case (state)
      SWEEP: begin
        sweep <= sweep + 1'b1;
        if (&sweep) begin state <= IDLE; busy <= 1'b0; end
      end
      IDLE: begin
        sweep <= '0;
        if (start) begin state <= COPY; busy <= 1'b1; f <= next_f; end
      end
      COPY: begin
        sweep <= sweep + 1'b1;
        if (sweep[3:0] == 4'd15) state <= RUN;
      end
      default: if (left_last) begin state <= IDLE; busy <= 1'b0; end
    endcase
    if (state == COPY && sweep[3:0] == 0) cycles <= '0;
    else if (busy)                        cycles <= cycles + 1'b1;
  end
  wire begins = state == COPY;

  // --------------------------------------------------------------------------
  // Choose. A pixel takes four clocks and one more for each path.
  // --------------------------------------------------------------------------
  typedef struct packed {
    logic [9:0] spare; logic [2:0][27:0] mean; logic [5:0] part; logic [11:0] n; logic [15:0] seen;
  } pixel_t;
  typedef enum logic [1:0] {TAKE, WEIGH, ADD, GIVE} choose_t;
  choose_t        choose;
  logic [WAW:0]   wr, rd;                // pixels in and out of the window, one bit over
  logic [9:0]     chunk_row;
  logic [6:0]     chunk_col;
  logic           all_in;
  logic [15:0]    seen;
  logic [5:0]     part;
  logic [16:0]    acc;
  logic [3:0]     mine;                  // paths for this pixel
  logic [7:0]     asked;                 // and for this chunk
  wire  [7:0]     weight;
  logic [7:0]     weight_r;
  pixel_t         in;
  assign in = s_axis_tdata;
  lutram #(.W(8), .D(64)) u_weight (.clk(aclk), .we(h_we && h_sel == AT_WEIGHT), .wa(h_addr[5:0]), .d(h_data[7:0]), .ra(part), .q(weight));

  // A chunk short of full, so that the first and the last never share one.
  wire            room = wr - rd < (WAW+1)'((1 << WAW) - 16);
  assign s_axis_tready = state == RUN && choose == TAKE && !all_in && room;
  wire            take = s_axis_tvalid && s_axis_tready;

  logic           rq_v;
  logic [45:0]    rq;
  wire            rq_ready;
  wire            more  = acc >= {1'b0, f.limit};
  wire            hand  = choose == GIVE && more && (mine == 4'd15 || !rq_v || rq_ready);
  wire            leave = choose == GIVE && !more;

  // Where the next chunk is, a small step a clock: a chunk lasts 64 clocks at least, and
  // these need six. The walk is over when the next chunk would be the first again.
  logic [7:0]     col_sum, col_less;
  logic [10:0]    row_sum, row_less;
  logic [6:0]     col_next;
  logic [9:0]     row_next;
  logic           wraps, row_wraps, over;
  always_ff @(posedge aclk) begin
    col_sum   <= 8'(chunk_col) + 8'(f.step_across);
    wraps     <= col_sum >= 8'(f.across);
    col_less  <= col_sum - 8'(f.across);
    col_next  <= wraps ? col_less[6:0] : col_sum[6:0];
    row_sum   <= 11'(chunk_row) + 11'(f.step_down) + 11'(wraps);
    row_wraps <= row_sum >= 11'(f.down);
    row_less  <= row_sum - 11'(f.down);
    row_next  <= row_wraps ? row_less[9:0] : row_sum[9:0];
    over      <= col_next == 0 && row_next == 0;
  end
  always_ff @(posedge aclk) begin
    if (!aresetn || begins) begin
      choose <= TAKE; wr <= '0; all_in <= 1'b0; asked <= '0; paths <= '0;
      chunk_row <= '0; chunk_col <= '0; acc <= {1'b0, f.acc};
      if (!aresetn) rq_v <= 1'b0;
    end else begin
      if (rq_ready) rq_v <= 1'b0;
      case (choose)
        TAKE: if (take) begin
          seen <= in.seen; part <= in.part; mine <= '0;
          choose <= WEIGH;
        end
        WEIGH: begin weight_r <= weight; choose <= ADD; end
        ADD:   begin acc <= acc + (f.even ? {1'b0, f.limit} : {5'd0, weight_r, 4'd0}); choose <= GIVE; end
        GIVE: if (hand) begin
          acc <= acc - {1'b0, f.limit};
          if (mine != 4'd15) begin
            rq_v <= 1'b1;
            rq   <= {wr[WAW-1:0], seen, f.top + chunk_row, f.left + 10'({chunk_col[5:0], wr[3:0]})};
            seen <= seen + 1'b1; mine <= mine + 1'b1; asked <= asked + 1'b1; paths <= paths + 1'b1;
          end
        end else if (leave) begin
          choose <= TAKE;
          wr <= wr + 1'b1;
          if (&wr[3:0]) begin
            asked <= '0;
            chunk_col <= col_next;
            chunk_row <= row_next;
            all_in    <= over;
          end
        end
      endcase
    end
  end
  wire closes = choose == GIVE && leave && &wr[3:0];

  // --------------------------------------------------------------------------
  // The core
  // --------------------------------------------------------------------------
  wire         core_v, core_ready;
  wire [107:0] core_d;
  pt_core #(.USER_W(WAW)) u_core (
    .aclk(aclk), .aresetn(aresetn), .host_we(c_we), .host_sel(c_sel), .host_addr(c_addr), .host_data(c_data),
    .s_axis_tvalid(rq_v), .s_axis_tdata(rq), .s_axis_tready(rq_ready),
    .m_axis_tvalid(core_v), .m_axis_tdata(core_d), .m_axis_tready(core_ready));

  // --------------------------------------------------------------------------
  // The window. `got` sums what comes back: port A reads, adds and writes in four
  // clocks, port B hands a pixel to the blend and clears it.
  // --------------------------------------------------------------------------
  typedef struct packed { logic [5:0] part; logic [3:0] paths; logic [2:0][27:0] sum; } got_t;
  localparam logic [23:0] BRIGHTEST = 24'd12 << 20;
  logic [1:0]        back_at;            // which of the four clocks
  logic              bk_v;
  logic [WAW-1:0]    bk_addr;
  logic [5:0]        bk_part;
  logic [2:0][23:0]  bk_L;
  got_t              bk_old, bk_new, out_got;
  assign core_ready = !bk_v;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin bk_v <= 1'b0; back_at <= '0; end
    else if (!bk_v) begin bk_v <= core_v; back_at <= '0; end
    else begin back_at <= back_at + 1'b1; if (back_at == 2'd3) bk_v <= 1'b0; end
    if (!bk_v) begin
      bk_addr <= core_d[98 +: WAW]; bk_part <= core_d[97:92];
      for (int a = 0; a < 3; a++) bk_L[a] <= core_d[20 + 24*a +: 24] > BRIGHTEST ? BRIGHTEST : core_d[20 + 24*a +: 24];
    end
    bk_new.part  <= bk_old.paths == 0 || bk_part < bk_old.part ? bk_part : bk_old.part;    // whatever order they come in
    bk_new.paths <= bk_old.paths + 1'b1;
    for (int a = 0; a < 3; a++) bk_new.sum[a] <= bk_old.sum[a] + 28'(bk_L[a]);
  end
  wire bk_we = bk_v && back_at == 2'd3;

  logic [WAW-1:0] out_addr;
  logic           out_clear;
  pt_window_ram #(.W($bits(got_t)), .AW(WAW)) u_got (.clk(aclk),
    .a_we(bk_we), .a_addr(bk_addr), .a_d(bk_new), .a_q(bk_old),
    .b_we(out_clear || state == SWEEP), .b_addr(state == SWEEP ? sweep : out_addr), .b_q(out_got));

  pixel_t out_old;
  ram_2clk #(.W(118), .AW(WAW)) u_old (.clk(aclk), .we(take), .waddr(wr[WAW-1:0]), .d(s_axis_tdata[117:0]), .raddr(out_addr), .q(out_old[117:0]));
  assign out_old.spare = '0;

  // A chunk is done when as many came back as were asked for. Counting back is port A's
  // last clock; setting a chunk to zero waits for a clock without one.
  logic [CAW:0]   closed;                // chunks the chooser is through with
  wire  [CAW-1:0] head = rd[WAW-1:4];
  wire  [7:0]     n_asked, n_back, n_so_far;
  logic           n_clear;
  wire            back_we = bk_we || n_clear || state == SWEEP;
  wire  [CAW-1:0] back_wa = state == SWEEP ? sweep[CAW-1:0] : bk_we ? bk_addr[WAW-1:4] : head;
  wire  [7:0]     back_d  = state == SWEEP || !bk_we ? 8'd0 : n_so_far + 1'b1;
  lutram #(.W(8), .D(1 << CAW)) u_asked  (.clk(aclk), .we(closes), .wa(wr[WAW-1:4]), .d(asked), .ra(head), .q(n_asked));
  lutram #(.W(8), .D(1 << CAW)) u_back   (.clk(aclk), .we(back_we), .wa(back_wa), .d(back_d), .ra(head), .q(n_back));
  lutram #(.W(8), .D(1 << CAW)) u_so_far (.clk(aclk), .we(back_we), .wa(back_wa), .d(back_d), .ra(bk_addr[WAW-1:4]), .q(n_so_far));

  // --------------------------------------------------------------------------
  // Out: read, wait two clocks, blend, clear
  // --------------------------------------------------------------------------
  typedef enum logic [2:0] {LOOK, READ1, READ2, READ3, PASS, WIPE} leave_t;
  leave_t         out_state;
  pt_blend_in_t   bl_in;
  pt_blend_out_t  bl;
  wire            bl_ready, bl_v, bl_take, bl_last;
  wire [21:0]     bl_rest;               // {part, paths ever}
  logic           head_done;
  assign out_addr  = rd[WAW-1:0];
  assign out_clear = out_state == PASS && bl_ready;
  assign n_clear   = out_state == WIPE && !bk_we;
  wire last_out    = all_in && rd + 1'b1 == wr;
  always_ff @(posedge aclk) begin
    head_done <= out_state == LOOK && closed != rd[WAW:4] && n_asked == n_back;
    if (!aresetn || begins) begin
      out_state <= LOOK; rd <= '0; closed <= '0;
    end else begin
      if (closes) closed <= closed + 1'b1;
      case (out_state)
        LOOK:  if (head_done) out_state <= READ1;
        READ1: out_state <= READ2;
        READ2: out_state <= READ3;
        READ3: out_state <= PASS;
        PASS:  if (bl_ready) begin
          if (&rd[3:0]) out_state <= WIPE;
          else begin rd <= rd + 1'b1; out_state <= READ1; end
        end
        default: if (!bk_we) begin rd <= rd + 1'b1; out_state <= LOOK; end
      endcase
    end
  end

  logic [5:0]  bl_part;
  logic [15:0] bl_seen;
  logic        bl_end;
  always_ff @(posedge aclk) begin        // on READ3, for PASS
    for (int a = 0; a < 3; a++) begin bl_in.mean[a] <= {1'b0, out_old.mean[a]}; bl_in.got[a] <= {1'b0, out_got.sum[a]}; end
    bl_in.n <= {1'b0, out_old.n}; bl_in.paths <= {1'b0, out_got.paths};
    bl_part <= out_got.paths == 0 ? out_old.part : out_got.part;
    bl_seen <= out_old.seen + 16'(out_got.paths);
    bl_end  <= last_out;
  end
  pt_blend #(.TAG_W(23)) u_blend (
    .aclk(aclk), .aresetn(aresetn), .history({1'b0, f.history}),
    .tone_we(h_we && h_sel == AT_TONE), .mem_addr(h_addr[9:0]), .mem_data(h_data[7:0]),
    .s_axis_tvalid(out_state == PASS), .s_axis_tdata({bl_end, bl_part, bl_seen, bl_in}), .s_axis_tready(bl_ready),
    .m_axis_tvalid(bl_v), .m_axis_tdata({bl_last, bl_rest, bl}), .m_axis_tready(bl_take));

  // Both streams take a pixel together, each into a place of its own.
  wire         st_ready, pc_ready;
  wire         half_v;
  logic        odd;
  logic [23:0] half;
  wire  [23:0] rgb = {bl.rgb[2][7:0], bl.rgb[1][7:0], bl.rgb[0][7:0]};
  assign bl_take = st_ready && pc_ready;
  slot #(.W(129)) u_state_out (.clk(aclk), .resetn(aresetn), .s_valid(bl_v && pc_ready),
    .s_data({bl_last, 10'd0, bl.mean[2][27:0], bl.mean[1][27:0], bl.mean[0][27:0], bl_rest[21:16], bl.n[11:0], bl_rest[15:0]}), .s_ready(st_ready),
    .m_valid(m_axis_tvalid), .m_data({m_axis_tlast, m_axis_tdata}), .m_ready(m_axis_tready));
  assign pc_ready = !pic_tvalid;
  assign half_v = bl_v && bl_take;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin pic_tvalid <= 1'b0; odd <= 1'b0; end
    else begin
      if (pic_tvalid && pic_tready) pic_tvalid <= 1'b0;
      if (half_v) begin odd <= !odd; pic_tvalid <= odd; end
    end
    if (half_v && !odd) half <= rgb;
    if (half_v) begin pic_tdata <= {8'd0, rgb, 8'd0, half}; pic_tlast <= bl_last; end
  end
  logic went_state, went_pic;            // the last beat of each
  assign left_last = went_state && went_pic;
  always_ff @(posedge aclk)
    if (!aresetn || state != RUN) begin went_state <= 1'b0; went_pic <= 1'b0; end
    else begin
      if (m_axis_tvalid && m_axis_tready && m_axis_tlast) went_state <= 1'b1;
      if (pic_tvalid && pic_tready && pic_tlast)          went_pic   <= 1'b1;
    end

endmodule

// Two ports, two clocks from address to data; port B writes only zeros.
module pt_window_ram #
  (
    parameter integer W = 94,
    parameter integer AW = 10
  )
  (
    input  wire           clk,
    input  wire           a_we, b_we,
    input  wire  [AW-1:0] a_addr, b_addr,
    input  wire  [W-1:0]  a_d,
    output logic [W-1:0]  a_q, b_q
  );
  (* ram_style = "block" *) logic [W-1:0] mem [0:2**AW-1];
  logic [W-1:0] a0, b0;
  /* verilator lint_off MULTIDRIVEN */
  always @(posedge clk) begin
    if (a_we) mem[a_addr] <= a_d;
    a0 <= mem[a_addr]; a_q <= a0;
  end
  always @(posedge clk) begin
    if (b_we) mem[b_addr] <= '0;
    b0 <= mem[b_addr]; b_q <= b0;
  end
  /* verilator lint_on MULTIDRIVEN */
endmodule
`default_nettype wire
