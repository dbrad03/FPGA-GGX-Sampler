`timescale 1ns / 1ps
`default_nettype none

module axis_fifo_2deep #
  (
    parameter integer DATA_WIDTH = 64
  )
  (
    input wire                    clk,
    input wire                    resetn,

    // Slave Port
    input wire                    s_axis_tvalid,
    output logic                  s_axis_tready,
    input wire [DATA_WIDTH-1:0]   s_axis_tdata,
    input wire                    s_axis_tlast,

    // Master Port
    output logic                  m_axis_tvalid,
    input wire                    m_axis_tready,
    output logic [DATA_WIDTH-1:0] m_axis_tdata,
    output logic                  m_axis_tlast
  );

  // 2-deep FIFO storage.
  //
  // ram_style = "registers" is load-bearing, not a hint (issue #35). Left to
  // itself Vivado infers this two-entry array as distributed RAM, and then
  // m_axis_tdata below is a RAM read addressed by a registered pointer -- so
  // EVERY consumer of EVERY cut in the design starts its cycle behind one.
  // Measured on u_skid_proj at 9fceeb1, on the path into reproject's a-section:
  //
  //   rd_ptr_reg clock-to-out                0.456
  //   route to 68 RAM address pins           1.160
  //   RAMD32 read                            0.152
  //   route off m_axis_tdata                 0.969
  //   ---------------------------------------------
  //                                          2.737 ns before the consumer's
  //                                                first LUT, of a 5 ns budget
  //
  // Note where that goes: the RAM primitive is 0.152 ns of it and the routing
  // to and from a fanout-68 pointer is the other 2.585. "Distributed RAM is
  // cheap" is true of the primitive and false of the hop.
  //
  // With registers, the output is a flip-flop through a 2:1 mux the pointer
  // selects, which is what a two-entry FIFO should have been all along. Storage
  // is 2*DATA_WIDTH flops instead of DATA_WIDTH LUTRAMs -- a real area trade,
  // and the reason it is worth it is that it costs NO latency, where the
  // alternative (a capture stage in front of each consumer, which is what #35
  // did at reproject) costs a cycle per site on Per-sample blocks.
  //
  // Behaviour, handshake and latency are identical either way; this only
  // decides which primitive holds the two entries. See docs/handoff.md.
  (* ram_style = "registers" *) logic [DATA_WIDTH-1:0] mem [0:1];
  (* ram_style = "registers" *) logic                  mem_last [0:1];
  logic [1:0]            count;
  logic                  rd_ptr;
  logic                  wr_ptr;

  always_ff @(posedge clk) begin
    if (!resetn) begin
      count  <= 2'd0;
      rd_ptr <= 1'b0;
      wr_ptr <= 1'b0;
    end else begin
      case ({s_axis_tvalid && s_axis_tready, m_axis_tvalid && m_axis_tready})
        2'b10: count <= count + 1'b1;
        2'b01: count <= count - 1'b1;
        default: ;
      endcase

      if (s_axis_tvalid && s_axis_tready) begin
        mem[wr_ptr] <= s_axis_tdata;
        mem_last[wr_ptr] <= s_axis_tlast;
        wr_ptr <= wr_ptr + 1'b1;
      end

      if (m_axis_tvalid && m_axis_tready) begin
        rd_ptr <= rd_ptr + 1'b1;
      end
    end
  end

  assign m_axis_tdata  = mem[rd_ptr];
  assign m_axis_tlast  = mem_last[rd_ptr];
  assign m_axis_tvalid = (count > 0);

  always_ff @(posedge clk) begin
    if (!resetn) begin
      s_axis_tready <= 1'b1;
    end else begin
      case ({s_axis_tvalid && s_axis_tready, m_axis_tvalid && m_axis_tready})
        2'b10: s_axis_tready <= (count + 1'b1 < 2'd2);
        2'b01: s_axis_tready <= (count - 1'b1 < 2'd2);
        default: s_axis_tready <= (count < 2'd2);
      endcase
    end
  end

endmodule
`default_nettype wire
