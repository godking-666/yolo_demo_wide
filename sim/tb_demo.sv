// 演示 SoC 仿真顶层:soc_demo + DDR 模型 + 串口解码(+ 可选 DVP 相机模型)
`timescale 1ns/1ps
module tb_demo;
  reg clk = 0, pclk = 0, resetn = 0, presetn = 0;
  reg urx = 1'b1;
  always #5.333 clk = ~clk;          // 93.75 MHz
  reg cpu_clk = 0; always #3.636 cpu_clk = ~cpu_clk;   // 137.5 MHz CPU 域(与位流相同)
  always #6.734 pclk = ~pclk;        // 74.25 MHz
  localparam integer BAUD_DIV = 16;
  wire tx; wire [1:0] ts; wire [7:0] led;
  wire [27:0] awaddr, araddr; wire [3:0] awlen, arlen, arid, awid, rid;
  wire awvalid, awready, wready, arvalid, arready, rvalid, rlast, init;
  wire [255:0] wdata, rdata; wire [31:0] wstrb;
  wire [23:0] rgb; wire de, hs, vs;
  // 相机(cam_model 驱动;未启用时全 0)
  wire cam_pclk, cam_vs, cam_href; wire [7:0] cam_d;
  reg  cam_en = 0;
  cam_model u_cam (.en(cam_en), .pclk(cam_pclk), .vsync(cam_vs), .href(cam_href), .d(cam_d));
  soc_demo #(.CLK_HZ(93_750_000), .CPU_CLK_HZ(137_500_000), .UART_BAUD(93_750_000/BAUD_DIV), .CAM_DROP_FRAMES(1),
             .INIT_EVEN("tcm_even.hex"), .INIT_ODD("tcm_odd.hex")) dut (
    .clk(clk), .resetn(resetn), .cpu_clk(cpu_clk), .cpu_resetn(resetn), .uart_rx(urx), .uart_tx(tx), .key(4'd0), .led(led), .test_status(ts),
    .camera_pclk(cam_pclk), .camera_vsync(cam_vs), .camera_href(cam_href), .camera_data(cam_d),
    .camera_scl_in(1'b1), .camera_sda_in(1'b1), .camera_scl_low(), .camera_sda_low(), .camera_resetn(),
    .pix_clk(pclk), .pix_resetn(presetn), .vid_rgb(rgb), .vid_de(de), .vid_hs(hs), .vid_vs(vs),
    .ddr_init_done(init),
    .axi_awaddr(awaddr), .axi_awuser_ap(), .axi_awuser_id(awid), .axi_awlen(awlen), .axi_awready(awready),
    .axi_awvalid(awvalid), .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wready(wready),
    .axi_araddr(araddr), .axi_aruser_ap(), .axi_aruser_id(arid), .axi_arlen(arlen), .axi_arready(arready),
    .axi_arvalid(arvalid), .axi_rdata(rdata), .axi_rvalid(rvalid), .axi_rlast(rlast), .axi_rid(rid));
  ddr_model_demo u_ddr (.clk(clk), .resetn(resetn), .init_done(init),
    .awaddr(awaddr), .awlen(awlen), .awvalid(awvalid), .awready(awready), .wdata(wdata), .wstrb(wstrb),
    .wready(wready), .araddr(araddr), .arlen(arlen), .arid(arid), .arvalid(arvalid), .arready(arready),
    .rdata(rdata), .rvalid(rvalid), .rlast(rlast), .rid(rid));
  // 串口接收
  integer bitc = 0, cnt = 0; reg [7:0] sh; reg busy = 0;
  integer ufd = 0; string ufn;                               // +UARTHEX=<文件>:每个串口字节一行十六进制(可还原二进制)
  initial if ($value$plusargs("UARTHEX=%s", ufn)) ufd = $fopen(ufn, "w");
  always @(posedge clk) begin
    if (!busy) begin
      if (!tx) begin busy <= 1; cnt <= BAUD_DIV + BAUD_DIV/2; bitc <= 0; end
    end else if (cnt == 0) begin
      if (bitc < 8) begin sh <= {tx, sh[7:1]}; bitc <= bitc + 1; cnt <= BAUD_DIV - 1; end
      else begin busy <= 0; $write("%c", sh); $fflush(); if (ufd != 0) $fdisplay(ufd, "%02x", sh); end
    end else cnt <= cnt - 1;
  end
  // 统计显示欠流 / 帧
  longint cycles = 0, max_cycles;
  // 串口发送(+UCMD=<字节值> +UCMD_AT=<周期>:在指定周期给固件发一个命令字节)
  integer ucmd = -1; longint ucmd_at = 0;
  initial begin
    if ($value$plusargs("UCMD=%d", ucmd) && $value$plusargs("UCMD_AT=%d", ucmd_at)) begin
      wait (cycles >= ucmd_at);
      @(posedge clk) urx <= 1'b0; repeat (BAUD_DIV) @(posedge clk);
      for (int k = 0; k < 8; k++) begin urx <= ucmd[k]; repeat (BAUD_DIV) @(posedge clk); end
      urx <= 1'b1; repeat (BAUD_DIV) @(posedge clk);
      $display("\n[tb] sent UART byte %0d at %0d", ucmd, cycles);
      // 可选的后续字节(+UCMD1= +UCMD2=):紧接着发,用于带参数的命令(如 'H' + HTS 低/高字节)
      for (int q = 1; q <= 2; q++) begin
        integer ub;
        if (q == 1 ? $value$plusargs("UCMD1=%d", ub) : $value$plusargs("UCMD2=%d", ub)) begin
          urx <= 1'b0; repeat (BAUD_DIV) @(posedge clk);
          for (int k = 0; k < 8; k++) begin urx <= ub[k]; repeat (BAUD_DIV) @(posedge clk); end
          urx <= 1'b1; repeat (BAUD_DIV) @(posedge clk);
          $display("[tb] sent UART byte %0d", ub);
        end
      end
    end
  end
  integer frames = 0;
  always @(posedge pclk) if (presetn && de === 1'bx) begin $display("X on video"); end
  always @(posedge clk) if (resetn && $test$plusargs("TRACE") && (cycles % 200000) == 0)
    $display("[%0d] pc=%h arb_r=%0d own=%0d arb_w=%0d wown=%0d ddr_ar=%b port_dst=%0d tpu_st=%h",
      cycles, dut.u_core.h0_pc, dut.u_arb.rst_r, dut.u_arb.rown, dut.u_arb.wst, dut.u_arb.wown, arvalid,
      dut.u_port.dst, dut.u_tpu.done);
  always @(posedge clk) if (resetn && $test$plusargs("TRACE") && (cycles % 200000) == 0)
    $display("   dc_st=%0d dm_valid=%b dm_we=%b port_busy=%b req_pend=%b dc_valid=%b o_valid=%b iobus_busy=%b",
      dut.u_dc.st, dut.dm_valid, dut.dm_we, dut.u_port.busy, dut.u_port.req_pend, dut.dc_valid, dut.o_valid, dut.u_iobus.busy);
  always @(posedge clk) if (resetn && $test$plusargs("TRACE") && (cycles % 200000) == 0)
    $display("   hdmi under=%0d frames=%0d ctrl=%h rd_left=%0d", dut.g_hdmi.u_disp.under, dut.g_hdmi.u_disp.frames,
      dut.g_hdmi.u_disp.ctrl, dut.g_hdmi.u_disp.rd_left);
  // +VIDDUMP:记录最近一整帧 HDMI 输出,结束时写 vid_last.ppm(看框 / 标签 / 文字)
  reg [23:0] vbuf [0:1280*720-1];
  integer vptr = 0, vfull = 0; reg vs_q = 0;
  always @(posedge pclk) begin
    vs_q <= vs;
    if (vs && !vs_q) begin if (vptr == 1280*720) vfull = 1; vptr = 0; end
    else if (de && vptr < 1280*720) begin vbuf[vptr] = rgb; vptr = vptr + 1; end
  end
  task dump_video;
    integer fdv, i;
    begin
      fdv = $fopen("vid_last.ppm", "w"); $fwrite(fdv, "P3\n1280 720\n255\n");
      for (i = 0; i < 1280*720; i = i + 1) $fwrite(fdv, "%0d %0d %0d\n", vbuf[i][23:16], vbuf[i][15:8], vbuf[i][7:0]);
      $fclose(fdv);
    end
  endtask
  reg [15:0] under_prev = 0;
  always @(posedge clk) if (resetn) begin
    under_prev <= dut.g_hdmi.u_disp.st_under_pix;
    if (dut.g_hdmi.u_disp.st_under_pix != under_prev && cycles > 100000)
      $display("UNDER %0d at cycle %0d: rown=%0d wown=%0d rst=%0d wst=%0d used=%0d inflight=%0d tpu_busy=%b pp_busy=%b",
        dut.g_hdmi.u_disp.st_under_pix, cycles, dut.u_arb.rown, dut.u_arb.wown, dut.u_arb.rst_r, dut.u_arb.wst,
        dut.g_hdmi.u_disp.used_c, dut.g_hdmi.u_disp.inflight, dut.u_tpu.tpu_busy, dut.u_pp.busy);
  end
  integer trace_n = 0;
  always @(posedge clk) if (resetn && $test$plusargs("TRACE2")) begin
    if (trace_n == 0 && (dut.u_core.h0_pc == 32'h40001630 || dut.u_core.h0_pc == 32'h40001634 || dut.u_core.h0_pc == 32'h40001638)) trace_n <= 1;
    if (trace_n > 0 && trace_n < 60) begin
      trace_n <= trace_n + 1;
      $display("t%0d pc=%h dv=%b we=%b a=%h rdy=%b rsp=%b cnt=%0d cur=%0d ov=%b ordy=%b orsp=%b iob=%b sel=%0d dvld=%b drsp=%b",
        trace_n, dut.u_core.h0_pc, dut.dreq_valid, dut.dreq_we, dut.dreq_addr, dut.dreq_ready, dut.drsp_valid,
        dut.u_dbus.cnt, dut.u_dbus.cur, dut.o_valid, dut.o_ready, dut.o_rsp_valid, dut.u_iobus.busy, dut.u_iobus.sel,
        dut.d_valid, dut.d_rsp_valid);
      $display("   L qv=%h qst=%h qr1=%h qblk=%h qad=%h r_v=%b a_v=%b qq_v=%b qqw=%b qqio=%b oq_n=%0d sq_n=%0d sq_nc=%0d robh=%0d qqrob=%0d hv=%b iohold=%b a_st=%b a_sa=%b mis=%b sqfull=%b",
        dut.u_core.u_lsu.qv, dut.u_core.u_lsu.qst, dut.u_core.u_lsu.qr1, dut.u_core.u_lsu.qblk, dut.u_core.u_lsu.qad,
        dut.u_core.u_lsu.r_v, dut.u_core.u_lsu.a_v, dut.u_core.u_lsu.qq_v, dut.u_core.u_lsu.qq_wait_r, dut.u_core.u_lsu.qq_io,
        dut.u_core.u_lsu.oq_n, dut.u_core.u_lsu.sq_n, dut.u_core.u_lsu.sq_nc, dut.u_core.u_lsu.rob_head, dut.u_core.u_lsu.qq_rob,
        dut.u_core.u_lsu.rob_head_valid, dut.u_core.u_lsu.io_hold, dut.u_core.u_lsu.a_st, dut.u_core.u_lsu.a_sa, dut.u_core.u_lsu.mis, dut.u_core.u_lsu.sq_full);
    end
  end
  always @(posedge clk) if (resetn) begin
    cycles <= cycles + 1;
    if (cycles > max_cycles) begin $display("\nTIMEOUT at %0d", cycles); $finish; end
    if (ts == 2'd2 || ts == 2'd3) begin
      repeat (BAUD_DIV * 400) @(posedge clk);
      $display("\nEND test_status=%0d cycles=%0d hdmi_stat=%h", ts, cycles, dut.g_hdmi.u_disp.st_under_pix);
      if ($test$plusargs("VIDDUMP")) dump_video();
      if ($test$plusargs("DUMPPP")) $writememh("pp_out.hex", u_ddr.mem, 32'h0200_0000 / 4, 32'h0200_0000 / 4 + 131072 / 4 - 1);
      $finish;
    end
  end
  initial begin
    if (!$value$plusargs("MAXCYC=%d", max_cycles)) max_cycles = 20000000;
    if ($test$plusargs("CAM")) cam_en = 1;
    repeat (10) @(posedge clk); resetn = 1; presetn = 1;
  end
endmodule

// OV5640 DVP 720p RGB565 行为模型:从 cam_frame.hex(1280x720 个 16 位像素)读图,逐帧重复.
// 每像素 2 拍:先高字节.行间/帧间留消隐.
module cam_model (input wire en, output reg pclk, output reg vsync, output reg href, output reg [7:0] d);
  reg [15:0] img [0:1280*720-1];
  integer x, y, b, f, gf, gl, xw;
  initial begin
    pclk = 0; vsync = 0; href = 0; d = 0; f = 0;
    if (!$value$plusargs("GLITCH_FRAME=%d", gf)) gf = -1;     // 第 gf 帧第 gl 行少 1 个像素(注入格式错误)
    if (!$value$plusargs("GLITCH_LINE=%d", gl)) gl = 100;
    if ($test$plusargs("CAM")) $readmemh("cam_frame.hex", img);
  end
  // +CAM96:按板上实测时序(PCLK 96 MHz,行 3000 PCLK,帧 740 行,约 43 fps);默认 50 MHz 旧模型
  real hp = 10.0; integer hbl = 40, vbl = 100;
  initial if ($test$plusargs("CAM96")) begin hp = 5.208; hbl = 439; vbl = 20*3000 - 400; end
  always #(hp) pclk = en ? ~pclk : 1'b0;
  initial begin
    wait (en);
    forever begin
      @(negedge pclk); vsync = 1; repeat (200) @(negedge pclk); vsync = 0; repeat (200) @(negedge pclk);
      for (y = 0; y < 720; y = y + 1) begin
        xw = (f == gf && y == gl) ? 1279 : 1280;
        for (x = 0; x < xw; x = x + 1) begin
          for (b = 0; b < 2; b = b + 1) begin
            @(negedge pclk); href = 1; d = b ? img[y*1280+x][7:0] : img[y*1280+x][15:8];
          end
        end
        @(negedge pclk); href = 0; d = 0; repeat (hbl) @(negedge pclk);
      end
      repeat (vbl) @(negedge pclk);
      if (f == gf) $display("[cam_model] injected short line in frame %0d line %0d", f, gl);
      f = f + 1;
    end
  end
endmodule
