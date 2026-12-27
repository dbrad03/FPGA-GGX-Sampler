`timescale 1ns / 1ps
// Drives pt_core from files, for sim/test_pt_core.py: the host's writes, then every pixel
// of a window of the picture once. Writes down each path's light and each Lane word.
module pt_core_tb #(parameter int PATHS = 128, RAYS = 64);
  int left, top, width, height, index, stall, chunk, stride;
  string dir;
  bit clk = 0;
  always #3 clk = !clk;

  logic resetn = 0, host_we = 0, s_valid = 0, m_ready = 0;
  logic [3:0] host_sel; logic [13:0] host_addr; logic [211:0] host_data;
  logic [35:0] s_data; wire s_ready, m_valid; wire [107:0] m_data;
  pt_core #(.PATHS(PATHS), .RAYS(RAYS)) dut (.aclk(clk), .aresetn(resetn), .host_we, .host_sel, .host_addr, .host_data,
    .s_axis_tvalid(s_valid), .s_axis_tdata({10'd0, s_data}), .s_axis_tready(s_ready),
    .m_axis_tvalid(m_valid), .m_axis_tdata(m_data), .m_axis_tready(m_ready));

  int f, light, words, n, sel, addr, sent = 0, got = 0;
  longint cycle = 0, first = 0, quiet = 0;
  longint busy [16];
  bit accepted = 0;
  int in_tr = 0;                         // rays in the traversal unit
  logic [211:0] data;
  string name [16] = '{"camera", "setup", "traverse in", "traverse out", "miss", "hit", "aim", "command beats", "Samples", "bounce", "bounced on", "box pairs", "triangle tests", "paths inside", "rays traversing", "Commands inside"};

  initial begin
    if (!$value$plusargs("dir=%s", dir) || !$value$plusargs("width=%d", width) || !$value$plusargs("height=%d", height)) $fatal(1, "arguments");
    if (!$value$plusargs("left=%d", left)) left = 0;
    if (!$value$plusargs("top=%d", top)) top = 0;
    if (!$value$plusargs("index=%d", index)) index = 0;
    if (!$value$plusargs("stall=%d", stall)) stall = 0;
    if (!$value$plusargs("chunk=%d", chunk)) chunk = width * height;      // pixels in a row, then a jump
    if (!$value$plusargs("stride=%d", stride)) stride = 1;                // of so many chunks
    light = $fopen({dir, "/light.txt"}, "w"); words = $fopen({dir, "/words.txt"}, "w");
    f = $fopen({dir, "/host.txt"}, "r");
    if (f == 0) $fatal(1, "no host.txt");
    repeat (5) @(negedge clk);
    resetn = 1;
    while ($fscanf(f, "%d %d %h", sel, addr, data) == 3) begin
      @(negedge clk); host_we = 1; host_sel = 4'(sel); host_addr = 14'(addr); host_data = data;
    end
    @(negedge clk); host_we = 0;
    repeat (5) @(negedge clk);
    first = cycle;
    while (got < width * height) begin
      @(negedge clk);
      if (!s_valid || accepted) s_valid = sent < width * height && (stall == 0 || $urandom % 100 >= stall);
      n = ((sent / chunk) * stride) % ((width * height) / chunk) * chunk + sent % chunk;
      s_data = {16'(index), 10'(top + n / width), 10'(left + n % width)};
      m_ready = stall == 0 || $urandom % 100 >= stall;
    end
    $display("%0d paths in %0d cycles", got, cycle - first);
    for (int i = 0; i < 16; i++) $display("  %-16s %0.3f a cycle", name[i], real'(busy[i]) / real'(cycle - first));
    $fclose(light); $fclose(words); $finish;
  end

  always @(posedge clk) begin
    cycle <= cycle + 1;
    accepted <= s_valid && s_ready;
    quiet <= m_valid && m_ready ? 0 : quiet + 1;
    if (s_valid && s_ready) sent = sent + 1;
    if (resetn && got > 0 && quiet > 200000) $fatal(1, "stuck: %0d in, %0d out", sent, got);
    if (m_valid && m_ready) begin
      got = got + 1;
      $fwrite(light, "%0d %0d %0d %0d %0d %0d\n", m_data[19:10], m_data[9:0], m_data[97:92], m_data[43:20], m_data[67:44], m_data[91:68]);
    end
    if (dut.lane_v && dut.lane_ready)
      $fwrite(words, "%0d %0d\n", {dut.u_pix_aim.mem[dut.cmdq_tag], dut.u_k_back.mem[dut.cmdq_tag]}, dut.lane_word);
    if (sent > 0) begin
      busy[0] += longint'(dut.start);                          busy[1] += longint'(dut.sr_v && dut.sr_ready);
      busy[2] += longint'(dut.su_v && dut.su_in && dut.tr_s_ready); busy[3] += longint'(dut.tr_v && dut.tr_ready);
      busy[4] += longint'(dut.sm_v && dut.sm_ready);           busy[5] += longint'(dut.hitq_pop);
      busy[6] += longint'(dut.jn_v && dut.aim_s_ready);        busy[7] += longint'(dut.cmd_v && dut.cmd_ready);
      busy[8] += longint'(dut.lane_v && dut.lane_ready);       busy[9] += longint'(dut.sb_v && dut.sb_ready);
      busy[10] += longint'(dut.back_v);
      busy[11] += longint'(dut.u_traverse.boxa_v || dut.u_traverse.boxb_v); busy[12] += longint'(dut.u_traverse.leafa_v || dut.u_traverse.leafb_v);
      busy[13] += longint'(sent - got);
      busy[14] += longint'(in_tr);                             busy[15] += longint'(dut.u_cmdq.count);
      if (dut.su_v && dut.su_in && dut.tr_s_ready) in_tr = in_tr + 1;
      if (dut.tr_v && dut.tr_ready) in_tr = in_tr - 1;
    end
  end
endmodule
