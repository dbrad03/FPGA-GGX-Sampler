`timescale 1ns / 1ps
`default_nettype none

// LUT RAM with one write port and one read port, read in the same clock.
module lutram #
  (
    parameter integer W = 8,
    parameter integer D = 64,
    localparam int AW = $clog2(D)
  )
  (
    input  wire          clk, we,
    input  wire [AW-1:0] wa, ra,
    input  wire [W-1:0]  d,
    output wire [W-1:0]  q
  );
  (* ram_style = "distributed" *) logic [W-1:0] mem [0:D-1];
  assign q = mem[ra];
  always_ff @(posedge clk) if (we) mem[wa] <= d;
endmodule
`default_nettype wire
