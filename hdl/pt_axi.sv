`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// pt_axi -- pt_frame as the processor sees it: registers, and two memory ports.
//
//   0x00  write 1: start a frame. Read: {bad, busy}
//   0x04  cycles of the frame, running while busy, memory's last answer not included
//   0x08  paths of the frame
//   0x0C  where the state lies, 16 bytes a pixel, read and written back in place
//   0x10  where the picture goes, 4 bytes a pixel, in the order pixels are taken
//   0x14  pixels, a multiple of 32
//   0x18  "PT01"
//   0x20  to 0x38  a word for the host port, its low 32 bits first
//   0x3C  {select, address: 16}: writes that word there. See pt_frame and pt_core
//
// Both places are multiples of 128. They are taken at the start, so the next frame's may
// be written meanwhile. The memory ports are AXI3 for the HP ports of a Zynq-7000, on the
// tracer's own clock: port 0 the state, port 1 the picture.
// ============================================================================
module pt_axi
  (
    input  wire          aclk, aresetn,

    input  wire  [5:0]   s_axi_awaddr,
    input  wire          s_axi_awvalid,
    output wire          s_axi_awready,
    input  wire  [31:0]  s_axi_wdata,
    input  wire          s_axi_wvalid,
    output wire          s_axi_wready,
    output wire  [1:0]   s_axi_bresp,
    output logic         s_axi_bvalid,
    input  wire          s_axi_bready,
    input  wire  [5:0]   s_axi_araddr,
    input  wire          s_axi_arvalid,
    output wire          s_axi_arready,
    output logic [31:0]  s_axi_rdata,
    output wire  [1:0]   s_axi_rresp,
    output logic         s_axi_rvalid,
    input  wire          s_axi_rready,

    output wire  [31:0]  m0_araddr,
    output wire          m0_arvalid,
    input  wire          m0_arready,
    input  wire  [63:0]  m0_rdata,
    input  wire  [1:0]   m0_rresp,
    input  wire          m0_rvalid,
    output wire          m0_rready,
    output wire  [31:0]  m0_awaddr,
    output wire          m0_awvalid,
    input  wire          m0_awready,
    output wire  [63:0]  m0_wdata,
    output wire          m0_wlast,
    output wire          m0_wvalid,
    input  wire          m0_wready,
    input  wire  [1:0]   m0_bresp,
    input  wire          m0_bvalid,
    output wire          m0_bready,

    output wire  [31:0]  m1_awaddr,
    output wire          m1_awvalid,
    input  wire          m1_awready,
    output wire  [63:0]  m1_wdata,
    output wire          m1_wlast,
    output wire          m1_wvalid,
    input  wire          m1_wready,
    input  wire  [1:0]   m1_bresp,
    input  wire          m1_bvalid,
    output wire          m1_bready
  );

  // --------------------------------------------------------------------------
  // Registers. Address and data are taken together, one write at a time.
  // --------------------------------------------------------------------------
  logic [31:0]  state_at, pic_at;
  logic [19:0]  pixels;
  logic [6:0][31:0] word;
  wire  [223:0] word_flat = word;
  logic         host_we, start;
  logic [17:0]  host_to;
  logic         busy, bad;
  wire  [31:0]  cycles, paths;

  wire          wr = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
  assign s_axi_awready = wr;
  assign s_axi_wready  = wr;
  assign s_axi_bresp   = 2'b00;
  assign s_axi_rresp   = 2'b00;
  assign s_axi_arready = !s_axi_rvalid;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      s_axi_bvalid <= 1'b0; s_axi_rvalid <= 1'b0; host_we <= 1'b0; start <= 1'b0;
    end else begin
      if (wr) s_axi_bvalid <= 1'b1;
      else if (s_axi_bready) s_axi_bvalid <= 1'b0;
      if (s_axi_arvalid && s_axi_arready) s_axi_rvalid <= 1'b1;
      else if (s_axi_rready) s_axi_rvalid <= 1'b0;
      host_we <= wr && s_axi_awaddr[5:2] == 4'd15;
      start   <= wr && s_axi_awaddr[5:2] == 4'd0 && s_axi_wdata[0] && !busy;
    end
    if (wr) begin
      if (s_axi_awaddr[5]) begin
        if (s_axi_awaddr[4:2] != 3'd7) word[s_axi_awaddr[4:2]] <= s_axi_wdata;
        else host_to <= {s_axi_wdata[19:16], s_axi_wdata[13:0]};
      end else case (s_axi_awaddr[4:2])
        3'd3: state_at <= s_axi_wdata;
        3'd4: pic_at   <= s_axi_wdata;
        3'd5: pixels   <= s_axi_wdata[19:0];
        default: ;
      endcase
    end
    if (s_axi_arready) case (s_axi_araddr[5:2])
      4'd0: s_axi_rdata <= {30'd0, bad, busy};
      4'd1: s_axi_rdata <= cycles;
      4'd2: s_axi_rdata <= paths;
      4'd3: s_axi_rdata <= state_at;
      4'd4: s_axi_rdata <= pic_at;
      4'd5: s_axi_rdata <= {12'd0, pixels};
      default: s_axi_rdata <= "PT01";
    endcase
  end

  // --------------------------------------------------------------------------
  // The frame. 8 pixels of state to a burst, 32 of the picture.
  // --------------------------------------------------------------------------
  wire          f_busy, wr0_busy, wr1_busy, bad_r, bad_0, bad_1;
  logic         starting;
  always_ff @(posedge aclk) begin
    starting <= start && aresetn;
    busy <= !aresetn || start || starting || f_busy || wr0_busy || wr1_busy;
    bad  <= bad_r || bad_0 || bad_1;
  end

  wire          rd_v, rd_ready, st_v, st_ready, pic_v, pic_ready;
  wire  [63:0]  rd_d, pic_d;
  wire  [127:0] st_d;
  axi_read_stream u_read (.aclk, .aresetn, .start, .addr({state_at[31:7], 7'd0}), .bursts(16'(pixels[19:3])), .bad(bad_r),
    .araddr_v(m0_arvalid), .araddr(m0_araddr), .arready(m0_arready), .rvalid(m0_rvalid), .rdata(m0_rdata), .rresp(m0_rresp), .rready(m0_rready),
    .m_tvalid(rd_v), .m_tdata(rd_d), .m_tready(rd_ready));

  logic         in_v, in_half;           // two beats make a pixel
  logic [127:0] in_d;
  wire          in_ready;
  assign rd_ready = !in_v;
  always_ff @(posedge aclk) begin
    if (!aresetn) begin in_v <= 1'b0; in_half <= 1'b0; end
    else if (in_v) begin if (in_ready) in_v <= 1'b0; end
    else if (rd_v) begin in_half <= !in_half; in_v <= in_half; end
    if (rd_v && rd_ready) in_d <= {rd_d, in_d[127:64]};
  end

  pt_frame u_frame (.aclk, .aresetn, .host_we, .host_sel(host_to[17:14]), .host_addr(host_to[13:0]), .host_data(word_flat[211:0]),
    .start, .busy(f_busy), .cycles, .paths,
    .s_axis_tvalid(in_v), .s_axis_tdata(in_d), .s_axis_tready(in_ready),
    .m_axis_tvalid(st_v), .m_axis_tdata(st_d), .m_axis_tlast(), .m_axis_tready(st_ready),
    .pic_tvalid(pic_v), .pic_tdata(pic_d), .pic_tlast(), .pic_tready(pic_ready));

  logic         out_half;
  wire          w_ready;
  assign st_ready = w_ready && out_half;
  always_ff @(posedge aclk)
    if (!aresetn) out_half <= 1'b0;
    else if (st_v && w_ready) out_half <= !out_half;
  axi_write_stream u_state (.aclk, .aresetn, .start, .addr({state_at[31:7], 7'd0}), .bursts(16'(pixels[19:3])), .busy(wr0_busy), .bad(bad_0),
    .s_tvalid(st_v), .s_tdata(out_half ? st_d[127:64] : st_d[63:0]), .s_tready(w_ready),
    .awaddr_v(m0_awvalid), .awaddr(m0_awaddr), .awready(m0_awready), .wvalid(m0_wvalid), .wdata(m0_wdata), .wlast(m0_wlast), .wready(m0_wready),
    .bvalid(m0_bvalid), .bresp(m0_bresp), .bready(m0_bready));
  axi_write_stream u_picture (.aclk, .aresetn, .start, .addr({pic_at[31:7], 7'd0}), .bursts(16'(pixels[19:5])), .busy(wr1_busy), .bad(bad_1),
    .s_tvalid(pic_v), .s_tdata(pic_d), .s_tready(pic_ready),
    .awaddr_v(m1_awvalid), .awaddr(m1_awaddr), .awready(m1_awready), .wvalid(m1_wvalid), .wdata(m1_wdata), .wlast(m1_wlast), .wready(m1_wready),
    .bvalid(m1_bvalid), .bresp(m1_bresp), .bready(m1_bready));

endmodule
`default_nettype wire
