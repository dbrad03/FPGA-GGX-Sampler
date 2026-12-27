`timescale 1ns / 1ps
`default_nettype none

// One write port, one read port, two clocks from address to data.
module ram_2clk #
  (
    parameter integer W = 18,
    parameter integer AW = 10
  )
  (
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] waddr, raddr,
    input  wire  [W-1:0]  d,
    output logic [W-1:0]  q
  );

  (* ram_style = "block" *) logic [W-1:0] mem [0:2**AW-1];
  logic [W-1:0] q0;
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= d;
    q0 <= mem[raddr];
    q  <= q0;
  end

endmodule
`default_nettype wire
