`timescale 1ns / 1ps
`default_nettype none

// A queue in LUT RAM, D a power of two. `valid` and `full` depend on flops only.
// Pushing when full is an error, so a user either watches `full` or, like the
// traversal unit, makes D the number of tokens that exist.
module fifo_lutram #
  (
    parameter integer W = 8,
    parameter integer D = 64
  )
  (
    input  wire          clk, resetn,
    input  wire          push,
    input  wire  [W-1:0] d,
    output wire          full,
    output wire          valid,
    output wire  [W-1:0] q,
    input  wire          pop
  );

  localparam int AW = $clog2(D);
  (* ram_style = "distributed" *) logic [W-1:0] mem [0:D-1];
  logic [AW-1:0] wr, rd;
  logic [AW:0]   count;
  assign valid = count != 0;
  assign full  = count[AW];
  assign q     = mem[rd];
  always_ff @(posedge clk) begin
    if (!resetn) begin
      wr <= '0; rd <= '0; count <= '0;
    end else begin
      wr    <= wr + AW'(push);
      rd    <= rd + AW'(pop);
      count <= count + (AW+1)'(push) - (AW+1)'(pop);
    end
    if (push) mem[wr] <= d;
  end
  // synthesis translate_off
  always @(posedge clk) if (resetn) begin
    if (push && count == (AW+1)'(D) && !pop) $fatal(1, "fifo_lutram overflow in %m");
    if (pop && !valid) $fatal(1, "fifo_lutram read while empty in %m");
  end
  // synthesis translate_on

endmodule
`default_nettype wire
