`timescale 1ns / 1ps
`default_nettype none

// The table behind every divide and square root of the tracer: pt/shade_q.hpp's
// Curve, 1,024 straight segments in one RAMB36, two read ports, two clocks.
//
//   ROOT = 0   1/x,       x in [1, 2)
//   ROOT = 1   1/sqrt(x), x in [1, 4), half the segments to each octave
//
// An entry is {base - 2^23 [22:0], slope / 2 [12:0]}, base with 24 fractional bits.
// The answer is base - slope * (position in the segment).
//
// The contents are worked out here and not read from a file, because Vivado takes a
// missing file as an empty memory and carries on.
module curve_rom #
  (
    parameter integer ROOT = 0
  )
  (
    input  wire         clk,
    input  wire  [9:0]  a_seg, b_seg,
    output logic [23:0] a_base, b_base,
    output logic [13:0] a_slope, b_slope
  );

  (* rom_style = "block" *) logic [35:0] rom [0:1023];

  function automatic logic [35:0] entry(input integer i);
    real a, b, ya, yb, mid, sag;
    integer base, half;
    begin
      if (ROOT != 0) begin
        a = (i < 512) ? 1.0 + i / 512.0 : 2.0 + (i - 512) / 256.0;
        b = a + ((i < 512) ? 1.0 / 512.0 : 1.0 / 256.0);
        ya = 1.0 / $sqrt(a); yb = 1.0 / $sqrt(b); mid = 1.0 / $sqrt((a + b) / 2.0);
      end else begin
        a = 1.0 + i / 1024.0;
        b = a + 1.0 / 1024.0;
        ya = 1.0 / a; yb = 1.0 / b; mid = 2.0 / (a + b);
      end
      sag  = ((ya + yb) / 2.0 - mid) / 2.0;                  // split the chord's error
      base = $rtoi((ya - sag) * 16777216.0 + 0.5);
      half = $rtoi((ya - yb) * 8388608.0 + 0.5);
      if (base > 16777215) base = 16777215;
      entry = {base[22:0], half[12:0]};
    end
  endfunction

  initial for (int i = 0; i < 1024; i++) rom[i] = entry(i);

  logic [35:0] a0, b0, a1, b1;
  always_ff @(posedge clk) begin
    a0 <= rom[a_seg]; a1 <= a0;
    b0 <= rom[b_seg]; b1 <= b0;
  end
  assign a_base = {1'b1, a1[35:13]};  assign a_slope = {a1[12:0], 1'b0};
  assign b_base = {1'b1, b1[35:13]};  assign b_slope = {b1[12:0], 1'b0};

endmodule
`default_nettype wire
