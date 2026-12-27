`timescale 1ns / 1ps
// Drives pt_frame from files, for sim/test_pt_frame.py. The state lives in an array here,
// as it will in DDR: each frame reads it and writes it back.
module pt_frame_tb;
  int frames, pixels, index, stall;
  string dir;
  bit clk = 0;
  always #3 clk = !clk;

  logic resetn = 0, host_we = 0, start = 0, s_valid = 0, m_ready = 0, p_ready = 0;
  logic [3:0] host_sel; logic [13:0] host_addr; logic [211:0] host_data, data;
  logic [127:0] s_data;
  wire [127:0] m_data; wire [63:0] p_data; wire [31:0] cycles, paths;
  wire busy, s_ready, m_valid, m_last, p_valid, p_last;
  pt_frame dut (.aclk(clk), .aresetn(resetn), .host_we, .host_sel, .host_addr, .host_data, .start, .busy, .cycles, .paths,
    .s_axis_tvalid(s_valid), .s_axis_tdata(s_data), .s_axis_tready(s_ready),
    .m_axis_tvalid(m_valid), .m_axis_tdata(m_data), .m_axis_tlast(m_last), .m_axis_tready(m_ready),
    .pic_tvalid(p_valid), .pic_tdata(p_data), .pic_tlast(p_last), .pic_tready(p_ready));

  logic [127:0] ddr [], next_ddr [];
  logic [23:0]  pic [];
  int f, words, sel, addr, sent, got, shown;
  longint quiet = 0;
  bit accepted = 0;
  function bit go(); return stall == 0 || $urandom % 100 >= stall; endfunction

  task host(string name);
    f = $fopen({dir, "/", name}, "r");
    if (f == 0) $fatal(1, "no %s", name);
    while ($fscanf(f, "%d %d %h", sel, addr, data) == 3) begin
      @(negedge clk); host_we = 1; host_sel = 4'(sel); host_addr = 14'(addr); host_data = data;
    end
    @(negedge clk); host_we = 0; $fclose(f);
  endtask

  initial begin
    if (!$value$plusargs("dir=%s", dir) || !$value$plusargs("frames=%d", frames) || !$value$plusargs("pixels=%d", pixels)
     || !$value$plusargs("index=%d", index) || !$value$plusargs("stall=%d", stall)) $fatal(1, "arguments");
    ddr = new[pixels]; next_ddr = new[pixels]; pic = new[pixels];
    foreach (ddr[i]) ddr[i] = {112'd0, 16'(index)};
    words = $fopen({dir, "/words.txt"}, "w");
    repeat (5) @(negedge clk);
    resetn = 1;
    while (busy) @(negedge clk);
    host("host.txt");
    host("frame_0.txt");
    for (int n = 0; n < frames; n++) begin
      sent = 0; got = 0; shown = 0;
      @(negedge clk); start = 1; @(negedge clk); start = 0;
      if (n + 1 < frames) host($sformatf("frame_%0d.txt", n + 1));       // while this one runs
      while (busy) begin
        @(negedge clk);
        if (!s_valid || accepted) s_valid = sent < pixels && go();
        s_data = s_valid ? ddr[sent] : 'x;
        m_ready = go(); p_ready = go();
      end
      s_valid = 0;
      if (sent != pixels || got != pixels || shown != pixels) $fatal(1, "frame %0d: %0d in, %0d out, %0d shown", n, sent, got, shown);
      $display("frame %0d: %0d paths in %0d cycles", n, paths, cycles);
      ddr = next_ddr;
      f = $fopen({dir, $sformatf("/got_%0d.txt", n)}, "w");
      foreach (ddr[i]) $fwrite(f, "%0d %0d %0d %0d %0d %0d %0d %0d %0d\n", ddr[i][15:0], ddr[i][27:16], ddr[i][33:28],
        ddr[i][61:34], ddr[i][89:62], ddr[i][117:90], pic[i][7:0], pic[i][15:8], pic[i][23:16]);
      $fclose(f);
    end
    $fclose(words); $display("done"); $finish;
  end

  always @(posedge clk) begin
    accepted <= s_valid && s_ready;
    quiet <= (m_valid && m_ready) || !busy ? 0 : quiet + 1;
    if (quiet > 300000) $fatal(1, "stuck: %0d in, %0d out", sent, got);
    if (s_valid && s_ready) sent = sent + 1;
    if (m_valid && m_ready) begin
      if (m_last != (got == pixels - 1)) $fatal(1, "tlast at %0d", got);
      next_ddr[got] = m_data; got = got + 1;
    end
    if (p_valid && p_ready) begin
      if (p_last != (shown == pixels - 2)) $fatal(1, "the picture's tlast at %0d", shown);
      pic[shown] = p_data[23:0]; pic[shown + 1] = p_data[55:32]; shown = shown + 2;
    end
    if (dut.u_core.lane_v && dut.u_core.lane_ready)
      $fwrite(words, "%0d %0d\n", {dut.u_core.u_pix_aim.mem[dut.u_core.cmdq_tag], dut.u_core.u_k_back.mem[dut.u_core.cmdq_tag]}, dut.u_core.lane_word);
  end
endmodule
