`timescale 1ns / 1ps
`default_nettype none

// One place to wait. Takes a word when empty, so at most one every two clocks, and
// neither ready nor valid passes through it.
module slot #
  (
    parameter integer W = 8
  )
  (
    input  wire          clk, resetn,
    input  wire          s_valid,
    input  wire  [W-1:0] s_data,
    output wire          s_ready,
    output logic         m_valid,
    output logic [W-1:0] m_data,
    input  wire          m_ready
  );
  assign s_ready = !m_valid;
  always_ff @(posedge clk) begin
    if (!resetn)      m_valid <= 1'b0;
    else if (m_valid) m_valid <= !m_ready;
    else              m_valid <= s_valid;
    if (!m_valid) m_data <= s_data;
  end
endmodule
`default_nettype wire
