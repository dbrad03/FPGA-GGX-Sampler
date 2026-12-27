`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// axi_read_stream, axi_write_stream -- a piece of memory as a stream, and back. AXI3, 64
// bits, bursts of 16 (128 bytes), for a processor's HP port with nothing in between.
// `addr` is a multiple of 128 and `bursts` at least 1; both are taken on `start`.
// ============================================================================
module axi_read_stream #
  (
    parameter integer DEPTH = 64          // beats held; as many may be on their way
  )
  (
    input  wire         aclk, aresetn,
    input  wire         start,
    input  wire  [31:0] addr,
    input  wire  [15:0] bursts,
    output logic        bad,              // an answer that was not OKAY, until the next start

    output logic        araddr_v,
    output logic [31:0] araddr,
    input  wire         arready,
    input  wire         rvalid,
    input  wire  [63:0] rdata,
    input  wire  [1:0]  rresp,
    output wire         rready,

    output wire         m_tvalid,
    output wire  [63:0] m_tdata,
    input  wire         m_tready
  );
  localparam int CW = $clog2(DEPTH) + 1;
  logic [15:0]   left;
  logic [CW-1:0] owed;                    // beats asked for and not yet handed on
  wire           hand = m_tvalid && m_tready;
  wire           ask  = !araddr_v && left != 0 && owed <= CW'(DEPTH - 16);
  assign rready = 1'b1;                   // room was kept for it
  fifo_lutram #(.W(64), .D(DEPTH)) u_fifo (.clk(aclk), .resetn(aresetn), .push(rvalid), .d(rdata), .full(), .valid(m_tvalid), .q(m_tdata), .pop(hand));
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      left <= '0; owed <= '0; araddr_v <= 1'b0; bad <= 1'b0;
    end else begin
      if (araddr_v && arready) araddr_v <= 1'b0;
      if (start) begin left <= bursts; bad <= 1'b0; end
      else begin
        if (ask) begin left <= left - 1'b1; araddr_v <= 1'b1; end
        if (rvalid && rresp != 2'b00) bad <= 1'b1;
      end
      owed <= owed + (ask ? CW'(16) : '0) - CW'(hand);
    end
    if (start) araddr <= addr;
    else if (araddr_v && arready) araddr <= araddr + 32'd128;
  end
endmodule

module axi_write_stream #
  (
    parameter integer DEPTH = 32
  )
  (
    input  wire         aclk, aresetn,
    input  wire         start,
    input  wire  [31:0] addr,
    input  wire  [15:0] bursts,
    output logic        busy,             // until memory has answered for the last burst
    output logic        bad,

    input  wire         s_tvalid,
    input  wire  [63:0] s_tdata,
    output wire         s_tready,

    output logic        awaddr_v,
    output logic [31:0] awaddr,
    input  wire         awready,
    output logic        wvalid,
    output logic [63:0] wdata,
    output logic        wlast,
    input  wire         wready,
    input  wire         bvalid,
    input  wire  [1:0]  bresp,
    output wire         bready
  );
  localparam int CW = $clog2(DEPTH) + 1;
  logic [15:0]   unasked, unanswered;
  logic [3:0]    beat;
  logic          bursting;                // its 16 beats are all here, so none waits inside
  logic [CW-1:0] count;
  wire           full, some;
  wire  [63:0]   q;
  wire           move = bursting && (!wvalid || wready);
  assign s_tready = !full;
  assign bready   = 1'b1;
  fifo_lutram #(.W(64), .D(DEPTH)) u_fifo (.clk(aclk), .resetn(aresetn), .push(s_tvalid && !full), .d(s_tdata), .full(full), .valid(some), .q(q), .pop(move));
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      unasked <= '0; unanswered <= '0; beat <= '0; bursting <= 1'b0; count <= '0; awaddr_v <= 1'b0; wvalid <= 1'b0; busy <= 1'b0; bad <= 1'b0;
    end else begin
      if (awaddr_v && awready) awaddr_v <= 1'b0;
      if (wready) wvalid <= 1'b0;
      count <= count + CW'(s_tvalid && !full) - CW'(move);
      if (start) begin unasked <= bursts; unanswered <= bursts; busy <= 1'b1; bad <= 1'b0; end
      else begin
        if (!bursting && !awaddr_v && unasked != 0 && count >= CW'(16)) begin
          bursting <= 1'b1; awaddr_v <= 1'b1; unasked <= unasked - 1'b1; beat <= '0;
        end
        if (move) begin wvalid <= 1'b1; beat <= beat + 1'b1; if (&beat) bursting <= 1'b0; end
        if (bvalid) begin unanswered <= unanswered - 1'b1; if (bresp != 2'b00) bad <= 1'b1; end
        if (unanswered == 0) busy <= 1'b0;
      end
    end
    if (move) begin wdata <= q; wlast <= &beat; end
    if (start) awaddr <= addr;
    else if (awaddr_v && awready) awaddr <= awaddr + 32'd128;
  end
endmodule
`default_nettype wire
