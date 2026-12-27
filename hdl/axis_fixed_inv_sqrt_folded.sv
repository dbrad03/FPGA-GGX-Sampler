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
// This variant runs the SAME two digit recurrences on four small engines in a row,
// one bit a cycle each: 12 + 12 steps of the square root, then 16 + 16 of the
// division. The x/y/z/shift sideband waits in a small LUT RAM, so the delay lines
// vanish, and it takes far fewer FFs per instance and places compactly.
//
// The arithmetic is that of axis_fixed_sqrt (SIG_BITS=24) and axis_fixed_div
// (WIDTH=32, FRAC_BITS=25), so the result is bit-identical to the pipelined
// variant. The division's first 25 of 57 steps are not run, because they cannot
// change anything: see DIV_SKIP.
//
// An engine's last step writes straight into the next engine, once that one is empty.
// So a divide engine is taken for 16 steps and free for one cycle, and this accepts a
// value every 17 cycles; 56 cycles in to out. Every ready is a flop.
// This sets how often the Lane can take a glossy Command. (One engine doing two bits
// a cycle had the same adders, gave 31 cycles, and missed 6 ns by 0.8.)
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
  localparam int SQRT_STEPS = SIG_BITS / 2;   // in each of two engines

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
  localparam int DIV_STEPS  = DWIDTH / 2;                  // in each of two engines
  localparam logic [DWIDTH-1:0] DREM_START = DWIDTH'(1) << (LEAD - DWIDTH);
  // synthesis translate_off
  initial if (DIVIDEND_S_UQ0_32 != 32'h4000_0000 || X_MIN_UQ0_32 < 32'd65536 ||
              LEAD - DWIDTH > DWIDTH - 8 || SIG_BITS % 2 != 0 || DWIDTH % 2 != 0)
    $fatal(1, "axis_fixed_inv_sqrt_folded: DIV_SKIP or the split into engines no longer holds");
  // synthesis translate_on

  // Unused AXIS sideband/clock ports referenced to avoid no-load warnings.
  wire _unused_s00_tlast   = s00_axis_tlast;
  wire _unused_s00_tstrb   = ^s00_axis_tstrb;
  wire _unused_m00_aclk    = m00_axis_aclk;
  wire _unused_m00_aresetn = m00_axis_aresetn;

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

  // input clamp (identical to _nodsp)
  wire [31:0] x_clamped = (s00_axis_tdata < X_MIN_UQ0_32) ? X_MIN_UQ0_32
                                                          : s00_axis_tdata[31:0];

  // ---- The engines: 0 and 1 the square root, 2 and 3 the division -----------
  logic [3:0] v;                                  // engine holds a value
  logic [3:0] cnt [0:3];
  logic [3:0] last, step, pass;
  always_comb begin
    for (int k = 0; k < 4; k++) last[k] = cnt[k] == 4'((k < 2 ? SQRT_STEPS : DIV_STEPS) - 1);
    // The last step waits until there is somewhere to put its result.
    step = v & ~(last & {m00_axis_tvalid, v[3:1]});
    pass = step & last;
  end
  assign s00_axis_tready = !v[0];
  wire take = s00_axis_tvalid && s00_axis_tready;

  logic [RAD_W-1:0]        rad  [0:1];
  logic [ROOT_W-1:0]       root [0:1], root_n [0:1];
  logic signed [REM_W-1:0] rem  [0:1], rem_n  [0:1];
  logic [DWIDTH-1:0]       divisor [2:3], drem [2:3], drem_n [2:3], q [2:3], q_n [2:3];
  always_comb begin
    for (int k = 0; k < 2; k++)
      {root_n[k], rem_n[k]} = sqrt_step(root[k], rem[k], rad[k][RAD_W-1 -: 2]);
    for (int k = 2; k < 4; k++) begin
      q_n[k][DWIDTH-1:1] = q[k][DWIDTH-2:0];
      {q_n[k][0], drem_n[k]} = div_step(drem[k], divisor[k]);
    end
  end

  // At most five values are inside, the one at the output included.
  wire [99:0] side;
  fifo_lutram #(.W(100), .D(8)) u_side (
    .clk(s00_axis_aclk), .resetn(s00_axis_aresetn),
    .push(take), .d({s00_axis_user_shift, s00_axis_user_z, s00_axis_user_y, s00_axis_user_x}), .full(),
    .valid(), .q(side), .pop(pass[3]));

  always_ff @(posedge s00_axis_aclk) begin
    if (!s00_axis_aresetn) begin
      v <= '0;
      m00_axis_tvalid <= 1'b0;
      for (int k = 0; k < 4; k++) cnt[k] <= '0;
    end else begin
      v <= (v & ~pass) | {pass[2:0], take};
      for (int k = 0; k < 4; k++)
        if (pass[k])      cnt[k] <= '0;
        else if (step[k]) cnt[k] <= cnt[k] + 1'b1;
      if (pass[3])              m00_axis_tvalid <= 1'b1;
      else if (m00_axis_tready) m00_axis_tvalid <= 1'b0;
    end

    for (int k = 0; k < 2; k++) if (step[k]) begin
      root[k] <= root_n[k]; rem[k] <= rem_n[k]; rad[k] <= rad[k] << 2;
    end
    for (int k = 2; k < 4; k++) if (step[k]) begin
      drem[k] <= drem_n[k]; q[k] <= q_n[k];
    end
    if (take) begin
      // rad = top RAD_W bits of {x,32'b0} = {x, 16'b0}
      rad[0] <= {x_clamped, {(RAD_W-32){1'b0}}}; root[0] <= '0; rem[0] <= '0;
    end
    if (pass[0]) begin
      rad[1] <= rad[0] << 2; root[1] <= root_n[0]; rem[1] <= rem_n[0];
    end
    if (pass[1]) begin
      divisor[2] <= {root_n[1], {(DWIDTH-SIG_BITS){1'b0}}}; drem[2] <= DREM_START; q[2] <= '0;
    end
    if (pass[2]) begin
      divisor[3] <= divisor[2]; drem[3] <= drem_n[2]; q[3] <= q_n[2];
    end
    if (pass[3]) begin
      m00_axis_tdata <= q_n[3];
      {m00_axis_user_shift, m00_axis_user_z, m00_axis_user_y, m00_axis_user_x} <= side;
    end
  end

  assign m00_axis_tlast = 1'b0;
  assign m00_axis_tstrb = '1;

endmodule
`default_nettype wire
