`timescale 1ns / 1ps
// Drives pt_axi from files, for sim/test_pt_frame.py --axi, as a processor would: registers
// over AXI4-Lite, state and picture in a memory that answers late and unevenly.
module pt_axi_tb;
  localparam logic [31:0] STATE = 32'h1000_0000, PIC = 32'h1800_0080;
  int frames, pixels, index, stall, words;
  string dir;
  bit clk = 0;
  always #3 clk = !clk;
  function bit go(); return $urandom % 100 >= stall; endfunction

  logic resetn = 0;
  logic [5:0] awaddr, araddr; logic [31:0] wdata; wire [31:0] rdata;
  logic awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0; wire awready, wready, bvalid, arready, rvalid;
  wire  [1:0] bresp, rresp;

  wire [31:0] ar, aw [2]; wire ar_v, r_ready; wire [1:0] aw_v, w_v, w_last, b_ready; wire [63:0] w [2];
  logic ar_ready = 0, r_v = 0; logic [63:0] r_d; logic [1:0] aw_ready = 0, w_ready = 0, b_v = 0;
  pt_axi dut (.aclk(clk), .aresetn(resetn),
    .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready), .s_axi_wdata(wdata), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
    .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready), .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
    .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
    .m0_araddr(ar), .m0_arvalid(ar_v), .m0_arready(ar_ready), .m0_rdata(r_d), .m0_rresp(2'b00), .m0_rvalid(r_v), .m0_rready(r_ready),
    .m0_awaddr(aw[0]), .m0_awvalid(aw_v[0]), .m0_awready(aw_ready[0]), .m0_wdata(w[0]), .m0_wlast(w_last[0]), .m0_wvalid(w_v[0]), .m0_wready(w_ready[0]),
    .m0_bresp(2'b00), .m0_bvalid(b_v[0]), .m0_bready(b_ready[0]),
    .m1_awaddr(aw[1]), .m1_awvalid(aw_v[1]), .m1_awready(aw_ready[1]), .m1_wdata(w[1]), .m1_wlast(w_last[1]), .m1_wvalid(w_v[1]), .m1_wready(w_ready[1]),
    .m1_bresp(2'b00), .m1_bvalid(b_v[1]), .m1_bready(b_ready[1]));

  // --------------------------------------------------------------------------
  // Memory: 0 the state, 1 the picture. All changes on the falling edge.
  // --------------------------------------------------------------------------
  logic [63:0] state [], pic [];
  longint now = 0;
  typedef struct { logic [31:0] at; longint due; } ask_t;
  ask_t        reads [$];
  logic [31:0] writes [2][$];
  logic [63:0] beats [2][$];
  longint      answers [2][$];
  int          r_beat = 0, w_beat [2] = '{0, 0};
  bit ar_go = 0, r_go = 0, aw_go [2] = '{0, 0}, w_go [2] = '{0, 0}, b_go [2] = '{0, 0};      // what the rising edge saw
  logic [31:0] ar_was, aw_was [2]; logic [63:0] w_was [2]; logic last_was [2];
  always @(posedge clk) begin
    now <= now + 1;
    ar_go = ar_v && ar_ready; ar_was = ar; r_go = r_v && r_ready;
    for (int i = 0; i < 2; i++) begin aw_go[i] = aw_v[i] && aw_ready[i]; aw_was[i] = aw[i]; w_go[i] = w_v[i] && w_ready[i]; w_was[i] = w[i]; last_was[i] = w_last[i]; b_go[i] = b_v[i] && b_ready[i]; end
    if (dut.u_frame.u_core.lane_v && dut.u_frame.u_core.lane_ready)
      $fwrite(words, "%0d %0d\n", {dut.u_frame.u_core.u_pix_aim.mem[dut.u_frame.u_core.cmdq_tag], dut.u_frame.u_core.u_k_back.mem[dut.u_frame.u_core.cmdq_tag]}, dut.u_frame.u_core.lane_word);
  end
  always @(negedge clk) begin
    if (ar_go) begin
      if (ar_was[6:0] != 0 || ar_was < STATE || ar_was - STATE >= 32'(pixels * 16)) $fatal(1, "read at %h", ar_was);
      reads.push_back('{ar_was, now + 30 + 64'($urandom % 60)});
    end
    if (r_go) begin r_beat = r_beat + 1; if (r_beat == 16) begin r_beat = 0; void'(reads.pop_front()); end end
    if (!r_v || r_go) r_v = reads.size() != 0 && now >= reads[0].due && go();
    r_d = r_v ? state[(reads[0].at - STATE) / 8 + 32'(r_beat)] : 64'hdead_dead_dead_dead;
    ar_ready = go() && reads.size() < 8;
    for (int i = 0; i < 2; i++) begin
      if (aw_go[i]) begin
        if (aw_was[i][6:0] != 0 || aw_was[i] < (i == 0 ? STATE : PIC) || aw_was[i] - (i == 0 ? STATE : PIC) >= 32'(pixels * (i == 0 ? 16 : 4))) $fatal(1, "port %0d writes at %h", i, aw_was[i]);
        writes[i].push_back(aw_was[i]);
      end
      if (w_go[i]) begin
        beats[i].push_back(w_was[i]); w_beat[i] = (w_beat[i] + 1) % 16;
        if (last_was[i] != (w_beat[i] == 0)) $fatal(1, "port %0d: wlast", i);
      end
      if (writes[i].size() != 0 && beats[i].size() >= 16) begin
        for (int k = 0; k < 16; k++) if (i == 0) state[(writes[0][0] - STATE) / 8 + k] = beats[0].pop_front(); else pic[(writes[1][0] - PIC) / 8 + k] = beats[1].pop_front();
        void'(writes[i].pop_front()); answers[i].push_back(now + 20 + 64'($urandom % 40));
      end
      if (b_go[i]) void'(answers[i].pop_front());
      if (!b_v[i] || b_go[i]) b_v[i] = answers[i].size() != 0 && now >= answers[i][0];
      aw_ready[i] = go(); w_ready[i] = go();
    end
  end

  // --------------------------------------------------------------------------
  // The processor
  // --------------------------------------------------------------------------
  task put(input logic [5:0] at, input logic [31:0] v);
    @(negedge clk); awaddr = at; wdata = v; awvalid = 1; wvalid = 1; bready = 1;
    do @(posedge clk); while (!(awready && wready));
    @(negedge clk); awvalid = 0; wvalid = 0;
    while (!bvalid) @(negedge clk);
    @(negedge clk); bready = 0;
  endtask
  task get(input logic [5:0] at, output logic [31:0] v);
    @(negedge clk); araddr = at; arvalid = 1;
    do @(posedge clk); while (!arready);
    @(negedge clk); arvalid = 0; rready = 1;
    while (!rvalid) @(negedge clk);
    v = rdata; @(negedge clk); rready = 0;
  endtask
  int f, sel, addr;
  logic [211:0] data; logic [223:0] wide;
  logic [31:0] v, paths, cycles;
  longint began;
  task host(string name);
    f = $fopen({dir, "/", name}, "r");
    if (f == 0) $fatal(1, "no %s", name);
    while ($fscanf(f, "%d %d %h", sel, addr, data) == 3) begin
      wide = 224'(data);
      for (int i = 0; i < 7; i++) if (i == 0 || wide[32*i +: 32] != dut.word_flat[32*i +: 32]) put(6'(32 + 4 * i), wide[32*i +: 32]);
      put(6'h3c, {12'd0, 4'(sel), 16'(addr)});
    end
    $fclose(f);
  endtask

  initial begin
    if (!$value$plusargs("dir=%s", dir) || !$value$plusargs("frames=%d", frames) || !$value$plusargs("pixels=%d", pixels)
     || !$value$plusargs("index=%d", index) || !$value$plusargs("stall=%d", stall)) $fatal(1, "arguments");
    state = new[pixels * 2]; pic = new[pixels / 2];
    foreach (state[i]) state[i] = i % 2 == 0 ? {48'd0, 16'(index)} : 64'd0;
    words = $fopen({dir, "/words.txt"}, "w");
    repeat (5) @(negedge clk);
    resetn = 1;
    do get(6'h00, v); while (v[0]);
    get(6'h18, v); if (v != "PT01") $fatal(1, "who is %h", v);
    host("host.txt");
    host("frame_0.txt");
    put(6'h0c, STATE); put(6'h10, PIC); put(6'h14, 32'(pixels));
    for (int n = 0; n < frames; n++) begin
      foreach (pic[i]) pic[i] = '1;
      began = now;
      put(6'h00, 1);
      if (n + 1 < frames) host($sformatf("frame_%0d.txt", n + 1));       // while this one runs
      do begin repeat (20) @(negedge clk); get(6'h00, v); if (now - began > 40000000) $fatal(1, "stuck"); end while (v[0]);
      if (v[1]) $fatal(1, "memory said no");
      get(6'h04, cycles); get(6'h08, paths);
      $display("frame %0d: %0d paths in %0d cycles", n, paths, cycles);
      f = $fopen({dir, $sformatf("/got_%0d.txt", n)}, "w");
      for (int i = 0; i < pixels; i++) begin
        wide = 224'({state[2*i+1], state[2*i]}); v = pic[i/2][32*(i%2) +: 32];
        $fwrite(f, "%0d %0d %0d %0d %0d %0d %0d %0d %0d\n", wide[15:0], wide[27:16], wide[33:28], wide[61:34], wide[89:62], wide[117:90], v[7:0], v[15:8], v[23:16]);
      end
      $fclose(f);
    end
    $fclose(words); $display("done"); $finish;
  end
endmodule
