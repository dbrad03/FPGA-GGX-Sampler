`timescale 1ns / 1ps
`default_nettype none

// N clocks of delay, no reset, so Vivado can use shift-register LUTs.
module delay_line #
  (
    parameter integer W = 1,
    parameter integer N = 1
  )
  (
    input  wire          clk,
    input  wire  [W-1:0] d,
    output logic [W-1:0] q
  );

  logic [W-1:0] r [0:N-1];
  integer i;
  always_ff @(posedge clk) begin
    r[0] <= d;
    for (i = 1; i < N; i = i + 1) r[i] <= r[i-1];
  end
  assign q = r[N-1];

endmodule
`default_nettype wire
