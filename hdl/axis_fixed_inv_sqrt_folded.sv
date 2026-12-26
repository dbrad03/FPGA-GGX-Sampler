`timescale 1ns / 1ps
`default_nettype none
//
// FOLDED (sequential, resource-shared) inverse square root: S / sqrt(x).
//
// Drop-in replacement for axis_fixed_inv_sqrt_nodsp with an IDENTICAL port list,
// intended for PER-BURST use (event_basis) where latency is nearly free and
// throughput is irrelevant. The pipelined _nodsp variant fully UNROLLS the sqrt
// (26 stages) and the split divider (116 stages) and carries the x/y/z/shift
// sideband through two 100-bit delay lines -- ~28k FFs and cells smeared across
// the whole device, which is the design's dominant route-bound congestion.
//
// This variant runs the SAME two digit recurrences over a single small datapath (an
// FSM), two bits a cycle, so the sideband waits in one register, the delay lines
// vanish, and it takes ~75x fewer FFs per instance and places compactly.
//
// The arithmetic is that of axis_fixed_sqrt (SIG_BITS=24) and axis_fixed_div
// (WIDTH=32, FRAC_BITS=25), so the result is bit-identical to the pipelined
// variant. The division's first 25 of 57 steps are not run, because they cannot
// change anything: see DIV_SKIP.
//
// Accept to accept is 12 + 16 + 3 = 31 cycles; s00_axis_tready is low while busy.
// This sets how often the Lane can take a glossy Command.
//
module axis_fixed_inv_sqrt_folded #
  (
    parameter integer FRAC_BITS = 32,
    parameter integer ADDR_BITS = 14 // Unused; kept for interface compatibility
  )
  (
    input wire  s00_axis_aclk, s00_axis_aresetn,
    input wire  s00_axis_tlast, s00_axis_tvalid,
    input wire [FRAC_BITS-1 : 0] s00_axis_tdata,
    input wire [(FRAC_BITS/8)-1: 0] s00_axis_tstrb,
    output logic  s00_axis_tready,

    input wire [31:0] s00_axis_user_x,
    input wire [31:0] s00_axis_user_y,
    input wire [31:0] s00_axis_user_z,
    input wire [3:0]  s00_axis_user_shift,

    input wire  m00_axis_aclk, m00_axis_aresetn,
    input wire  m00_axis_tready,
    output logic  m00_axis_tvalid, m00_axis_tlast,
    output logic [FRAC_BITS-1 : 0] m00_axis_tdata,
    output logic [(FRAC_BITS/8)-1: 0] m00_axis_tstrb,

    output logic [31:0] m00_axis_user_x,
    output logic [31:0] m00_axis_user_y,
    output logic [31:0] m00_axis_user_z,
    output logic [3:0]  m00_axis_user_shift
  );

  // ---- Fixed-point constants (identical to axis_fixed_inv_sqrt_nodsp) --------
  localparam logic [31:0] X_MIN_UQ0_32     = 32'd131072;      // 2^-15 in UQ0.32
  localparam logic [31:0] DIVIDEND_S_UQ0_32 = 32'h4000_0000;  // S = 0.25 in UQ0.32

  // ---- sqrt recurrence params (mirror axis_fixed_sqrt) ----------------------
  // This engine is only bit-identical to the pipelined path while it runs the
  // SAME recurrences over the SAME widths, so it takes those widths from the
  // package rather than restating them. A re-parameterization that moved only
  // one of the two engines would silently break the bit-identical claim.
  // See docs/adr/0002-latency-package-is-law.md.
  localparam int SIG_BITS = ggx_latency_pkg::SQRT_SIG_BITS;
  localparam int RAD_W    = 2*SIG_BITS;   // 48
  localparam int ROOT_W   = SIG_BITS;     // 24
  localparam int REM_W    = SIG_BITS + 3; // 27
  localparam int SQRT_STEPS = SIG_BITS / 2;   // two root bits a cycle

  // ---- divider recurrence params (mirror axis_fixed_div) --------------------
  localparam int DWIDTH     = ggx_latency_pkg::DIV_WIDTH;
  localparam int DFRAC      = ggx_latency_pkg::DIV_FRAC_BITS;
  localparam int DIVIDEND_W = DWIDTH + DFRAC; // 57
  // The dividend is the constant S << DFRAC, a single one at bit LEAD, so after k
  // steps the remainder is just that bit, 2^(k - 1 - (DIVIDEND_W - 1 - LEAD)), for as
  // long as it stays below the divisor. The divisor is sqrt(x) >= sqrt(X_MIN), above
  // 2^(DWIDTH - 8). So the quotient's first DIV_SKIP bits are zero whatever x is, and
  // the division can start from the remainder they leave.
  localparam int LEAD       = 30 + DFRAC;                  // S = 2^30 in UQ0.32
  localparam int DIV_SKIP   = DIVIDEND_W - DWIDTH;         // 25: leaves the 32 bits kept
  localparam int DIV_STEPS  = DWIDTH / 2;                  // two quotient bits a cycle
  localparam logic [DWIDTH-1:0] DREM_START = DWIDTH'(1) << (LEAD - DWIDTH);
  // synthesis translate_off
  initial if (DIVIDEND_S_UQ0_32 != 32'h4000_0000 || X_MIN_UQ0_32 < 32'd65536 ||
              LEAD - DWIDTH > DWIDTH - 8 || SIG_BITS % 2 != 0 || DWIDTH % 2 != 0)
    $fatal(1, "axis_fixed_inv_sqrt_folded: DIV_SKIP or the two-bit steps no longer hold");
  // synthesis translate_on

  // Unused AXIS sideband/clock ports referenced to avoid no-load warnings.
  wire _unused_s00_tlast   = s00_axis_tlast;
  wire _unused_s00_tstrb   = ^s00_axis_tstrb;
  wire _unused_m00_aclk    = m00_axis_aclk;
  wire _unused_m00_aresetn = m00_axis_aresetn;

  // ---- FSM ------------------------------------------------------------------
  typedef enum logic [1:0] { S_IDLE, S_SQRT, S_DIV, S_EMIT } state_t;
  state_t state;

  // sqrt datapath registers
  logic [RAD_W-1:0]        rad;
  logic [ROOT_W-1:0]       root;
  logic signed [REM_W-1:0] rem;
  logic [$clog2(SQRT_STEPS+1)-1:0] sqrt_i;

  // divider datapath registers
  logic [DWIDTH-1:0]     divisor;
  logic [DWIDTH-1:0]     drem;
  logic [DWIDTH-1:0]     q;
  logic [$clog2(DIV_STEPS+1)-1:0] div_i;

  // sideband holding register
  logic [31:0] sb_x, sb_y, sb_z;
  logic [3:0]  sb_shift;

  // ---- one step of each recurrence, as in axis_fixed_sqrt and axis_fixed_div --
  function automatic logic [ROOT_W+REM_W-1:0] sqrt_step(input logic [ROOT_W-1:0] r,
                                                        input logic signed [REM_W-1:0] m,
                                                        input logic [1:0] in);
    logic signed [REM_W+1:0] shifted, trial, next;
    shifted = {m, in};
    trial   = {{(REM_W-ROOT_W){1'b0}}, r, m[REM_W-1], 1'b1};      // 4r + 3 or 4r + 1
    next    = m[REM_W-1] ? shifted + trial : shifted - trial;
    return {r[ROOT_W-2:0], !next[REM_W+1], next[REM_W-1:0]};
  endfunction

  // The dividend's bits below LEAD are zero, so only zeros are brought down.
  function automatic logic [DWIDTH:0] div_step(input logic [DWIDTH-1:0] m, input logic [DWIDTH-1:0] by);
    logic [DWIDTH:0] trial;
    trial = {m, 1'b0} - {1'b0, by};
    // m < by, so {m, 0} < 2 by: the borrow is the top bit of a DWIDTH+1 bit result.
    return trial[DWIDTH] ? {1'b0, m[DWIDTH-2:0], 1'b0} : {1'b1, trial[DWIDTH-1:0]};
  endfunction

  logic [ROOT_W-1:0]       root_a, root_b;
  logic signed [REM_W-1:0] rem_a, rem_b;
  logic [DWIDTH-1:0]       drem_a, drem_b;
  logic                    q_a, q_b;
  always_comb begin
    {root_a, rem_a} = sqrt_step(root,   rem,   rad[RAD_W-1 -: 2]);
    {root_b, rem_b} = sqrt_step(root_a, rem_a, rad[RAD_W-3 -: 2]);
    {q_a, drem_a}   = div_step(drem,   divisor);
    {q_b, drem_b}   = div_step(drem_a, divisor);
  end

  // input clamp (identical to _nodsp)
  wire [31:0] x_clamped = (s00_axis_tdata < X_MIN_UQ0_32) ? X_MIN_UQ0_32
                                                          : s00_axis_tdata[31:0];

  always_ff @(posedge s00_axis_aclk) begin
    if (!s00_axis_aresetn) begin
      state           <= S_IDLE;
      s00_axis_tready <= 1'b1;
      m00_axis_tvalid <= 1'b0;
      m00_axis_tdata  <= '0;
      rad <= '0; root <= '0; rem <= '0; sqrt_i <= '0;
      divisor <= '0; drem <= '0; q <= '0; div_i <= '0;
      sb_x <= '0; sb_y <= '0; sb_z <= '0; sb_shift <= '0;
      m00_axis_user_x <= '0; m00_axis_user_y <= '0;
      m00_axis_user_z <= '0; m00_axis_user_shift <= '0;
    end else begin
      case (state)
        S_IDLE: begin
          s00_axis_tready <= 1'b1;
          if (s00_axis_tvalid && s00_axis_tready) begin
            // load sqrt: rad = top RAD_W bits of {x,32'b0} = {x, 16'b0}
            rad    <= {x_clamped, {(RAD_W-32){1'b0}}};
            root   <= '0;
            rem    <= '0;
            sqrt_i <= '0;
            sb_x   <= s00_axis_user_x;
            sb_y   <= s00_axis_user_y;
            sb_z   <= s00_axis_user_z;
            sb_shift <= s00_axis_user_shift;
            s00_axis_tready <= 1'b0;
            state  <= S_SQRT;
          end
        end

        S_SQRT: begin
          rem  <= rem_b;
          root <= root_b;
          rad  <= rad << 4;
          if (sqrt_i == SQRT_STEPS-1) begin
            // last step: hand the just-computed root to the divider
            divisor  <= {root_b, {(DWIDTH-SIG_BITS){1'b0}}};
            drem     <= DREM_START;
            q        <= '0;
            div_i    <= '0;
            state    <= S_DIV;
          end else begin
            sqrt_i <= sqrt_i + 1'b1;
          end
        end

        S_DIV: begin
          drem <= drem_b;
          q    <= {q[DWIDTH-3:0], q_a, q_b};
          if (div_i == DIV_STEPS-1) begin
            state <= S_EMIT;
          end else begin
            div_i <= div_i + 1'b1;
          end
        end

        S_EMIT: begin
          m00_axis_tvalid     <= 1'b1;
          m00_axis_tdata      <= q;
          m00_axis_user_x     <= sb_x;
          m00_axis_user_y     <= sb_y;
          m00_axis_user_z     <= sb_z;
          m00_axis_user_shift <= sb_shift;
          if (m00_axis_tvalid && m00_axis_tready) begin
            m00_axis_tvalid <= 1'b0;
            s00_axis_tready <= 1'b1;
            state           <= S_IDLE;
          end
        end

        default: state <= S_IDLE;
      endcase
    end
  end

  assign m00_axis_tlast = 1'b0;
  assign m00_axis_tstrb = '1;

endmodule
`default_nettype wire
