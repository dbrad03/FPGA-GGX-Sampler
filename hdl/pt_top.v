`timescale 1ns / 1ps
`default_nettype none

// pt_axi for a block design, which wants Verilog at the top and every AXI3 signal named.
// M0_AXI and M1_AXI go straight to S_AXI_HP0 and S_AXI_HP1. Writes are whole words.
module pt_top
(
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF S_AXI:M0_AXI:M1_AXI, ASSOCIATED_RESET aresetn" *)
  input  wire         aclk,
  (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
  (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
  input  wire         aresetn,

  input  wire [5:0]   s_axi_awaddr,
  input  wire         s_axi_awvalid,
  output wire         s_axi_awready,
  input  wire [31:0]  s_axi_wdata,
  input  wire [3:0]   s_axi_wstrb,
  input  wire         s_axi_wvalid,
  output wire         s_axi_wready,
  output wire [1:0]   s_axi_bresp,
  output wire         s_axi_bvalid,
  input  wire         s_axi_bready,
  input  wire [5:0]   s_axi_araddr,
  input  wire         s_axi_arvalid,
  output wire         s_axi_arready,
  output wire [31:0]  s_axi_rdata,
  output wire [1:0]   s_axi_rresp,
  output wire         s_axi_rvalid,
  input  wire         s_axi_rready,

  (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME M0_AXI, PROTOCOL AXI3, DATA_WIDTH 64, ADDR_WIDTH 32, ID_WIDTH 6, HAS_BURST 1, MAX_BURST_LENGTH 16, SUPPORTS_NARROW_BURST 0, NUM_READ_OUTSTANDING 4, NUM_WRITE_OUTSTANDING 8, READ_WRITE_MODE READ_WRITE" *)
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARID" *)
  output wire [5:0]   m0_axi_arid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARADDR" *)
  output wire [31:0]  m0_axi_araddr,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARLEN" *)
  output wire [3:0]   m0_axi_arlen,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARSIZE" *)
  output wire [2:0]   m0_axi_arsize,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARBURST" *)
  output wire [1:0]   m0_axi_arburst,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARLOCK" *)
  output wire [1:0]   m0_axi_arlock,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARCACHE" *)
  output wire [3:0]   m0_axi_arcache,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARPROT" *)
  output wire [2:0]   m0_axi_arprot,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARVALID" *)
  output wire         m0_axi_arvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI ARREADY" *)
  input  wire         m0_axi_arready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWID" *)
  output wire [5:0]   m0_axi_awid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWADDR" *)
  output wire [31:0]  m0_axi_awaddr,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWLEN" *)
  output wire [3:0]   m0_axi_awlen,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWSIZE" *)
  output wire [2:0]   m0_axi_awsize,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWBURST" *)
  output wire [1:0]   m0_axi_awburst,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWLOCK" *)
  output wire [1:0]   m0_axi_awlock,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWCACHE" *)
  output wire [3:0]   m0_axi_awcache,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWPROT" *)
  output wire [2:0]   m0_axi_awprot,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWVALID" *)
  output wire         m0_axi_awvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI AWREADY" *)
  input  wire         m0_axi_awready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RID" *)
  input  wire [5:0]   m0_axi_rid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RDATA" *)
  input  wire [63:0]  m0_axi_rdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RRESP" *)
  input  wire [1:0]   m0_axi_rresp,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RLAST" *)
  input  wire         m0_axi_rlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RVALID" *)
  input  wire         m0_axi_rvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI RREADY" *)
  output wire         m0_axi_rready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WID" *)
  output wire [5:0]   m0_axi_wid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WDATA" *)
  output wire [63:0]  m0_axi_wdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WSTRB" *)
  output wire [7:0]   m0_axi_wstrb,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WLAST" *)
  output wire         m0_axi_wlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WVALID" *)
  output wire         m0_axi_wvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI WREADY" *)
  input  wire         m0_axi_wready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI BID" *)
  input  wire [5:0]   m0_axi_bid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI BRESP" *)
  input  wire [1:0]   m0_axi_bresp,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI BVALID" *)
  input  wire         m0_axi_bvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M0_AXI BREADY" *)
  output wire         m0_axi_bready,

  (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME M1_AXI, PROTOCOL AXI3, DATA_WIDTH 64, ADDR_WIDTH 32, ID_WIDTH 6, HAS_BURST 1, MAX_BURST_LENGTH 16, SUPPORTS_NARROW_BURST 0, NUM_READ_OUTSTANDING 4, NUM_WRITE_OUTSTANDING 8, READ_WRITE_MODE WRITE_ONLY" *)
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWID" *)
  output wire [5:0]   m1_axi_awid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWADDR" *)
  output wire [31:0]  m1_axi_awaddr,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWLEN" *)
  output wire [3:0]   m1_axi_awlen,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWSIZE" *)
  output wire [2:0]   m1_axi_awsize,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWBURST" *)
  output wire [1:0]   m1_axi_awburst,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWLOCK" *)
  output wire [1:0]   m1_axi_awlock,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWCACHE" *)
  output wire [3:0]   m1_axi_awcache,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWPROT" *)
  output wire [2:0]   m1_axi_awprot,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWVALID" *)
  output wire         m1_axi_awvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI AWREADY" *)
  input  wire         m1_axi_awready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WID" *)
  output wire [5:0]   m1_axi_wid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WDATA" *)
  output wire [63:0]  m1_axi_wdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WSTRB" *)
  output wire [7:0]   m1_axi_wstrb,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WLAST" *)
  output wire         m1_axi_wlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WVALID" *)
  output wire         m1_axi_wvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI WREADY" *)
  input  wire         m1_axi_wready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI BID" *)
  input  wire [5:0]   m1_axi_bid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI BRESP" *)
  input  wire [1:0]   m1_axi_bresp,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI BVALID" *)
  input  wire         m1_axi_bvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M1_AXI BREADY" *)
  output wire         m1_axi_bready
);
  assign m0_axi_arid = 6'd0;
  assign m0_axi_arlen = 4'd15;          // 16 beats of 8 bytes, addresses rising
  assign m0_axi_arsize = 3'd3;
  assign m0_axi_arburst = 2'd1;
  assign m0_axi_arlock = 2'd0;
  assign m0_axi_arcache = 4'b0011;
  assign m0_axi_arprot = 3'd0;
  assign m0_axi_awid = 6'd0;
  assign m0_axi_awlen = 4'd15;          // 16 beats of 8 bytes, addresses rising
  assign m0_axi_awsize = 3'd3;
  assign m0_axi_awburst = 2'd1;
  assign m0_axi_awlock = 2'd0;
  assign m0_axi_awcache = 4'b0011;
  assign m0_axi_awprot = 3'd0;
  assign m1_axi_awid = 6'd0;
  assign m1_axi_awlen = 4'd15;          // 16 beats of 8 bytes, addresses rising
  assign m1_axi_awsize = 3'd3;
  assign m1_axi_awburst = 2'd1;
  assign m1_axi_awlock = 2'd0;
  assign m1_axi_awcache = 4'b0011;
  assign m1_axi_awprot = 3'd0;
  assign m0_axi_wid = 6'd0;
  assign m1_axi_wid = 6'd0;
  assign m0_axi_wstrb = 8'hff;
  assign m1_axi_wstrb = 8'hff;

  pt_axi u_axi (.aclk(aclk), .aresetn(aresetn),
    .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata), .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp), .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
    .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
    .m0_araddr(m0_axi_araddr), .m0_arvalid(m0_axi_arvalid), .m0_arready(m0_axi_arready), .m0_rdata(m0_axi_rdata), .m0_rresp(m0_axi_rresp), .m0_rvalid(m0_axi_rvalid), .m0_rready(m0_axi_rready),
    .m0_awaddr(m0_axi_awaddr), .m0_awvalid(m0_axi_awvalid), .m0_awready(m0_axi_awready), .m0_wdata(m0_axi_wdata), .m0_wlast(m0_axi_wlast), .m0_wvalid(m0_axi_wvalid), .m0_wready(m0_axi_wready), .m0_bresp(m0_axi_bresp), .m0_bvalid(m0_axi_bvalid), .m0_bready(m0_axi_bready),
    .m1_awaddr(m1_axi_awaddr), .m1_awvalid(m1_axi_awvalid), .m1_awready(m1_axi_awready), .m1_wdata(m1_axi_wdata), .m1_wlast(m1_axi_wlast), .m1_wvalid(m1_axi_wvalid), .m1_wready(m1_axi_wready), .m1_bresp(m1_axi_bresp), .m1_bvalid(m1_axi_bvalid), .m1_bready(m1_axi_bready));
endmodule
`default_nettype wire
