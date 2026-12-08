`timescale 1ns/1ps
// 整网 TPU 仿真:tpu_mmio(含 DMA + 引擎)+ Pango 原生口风格的 DDR 模型.
// 按 desc.hex 逐层配 MMIO -> start -> 轮询 done -> 读性能计数;全部层跑完后把整个 DDR
// 写到 ddr_out.hex,由 check_net.py 对每层输出做逐字节比对(整数参考 tpu_ref.py).
//
// DDR 模型(保守):两条读口(激活/权重)轮转仲裁,同一时刻只有一个突发在飞;
//   AR 握手后等 RLAT 拍,再每拍回 1 个 256 位 beat(rlast 标最后一拍);
//   写口:AW 握手后下一拍给 wready 收 1 拍数据.
// 宏:BURST(默认 8)、RLAT(默认 24,与乱序核仿真的 ddr_model 一致)
`ifndef BURST
`define BURST 8
`endif
`ifndef RNDLAT
`define RNDLAT 1
`endif
`ifndef RGAP
`define RGAP 0
`endif
`ifndef WGAP
`define WGAP 0
`endif
`ifndef WSTALL
`define WSTALL 0
`endif
`ifndef WSTLEN
`define WSTLEN 64
`endif
`ifndef TMAXW
`define TMAXW 256
`endif
`ifndef TNCB
`define TNCB 8
`endif
`ifndef RLAT
`define RLAT 24
`endif
module tb_tpu_net;
    `include "params.vh"
    localparam P = 16, C = 8;

    reg clk = 0, resetn = 0;
    always #5 clk = ~clk;

    reg        req_valid = 0, req_write = 0;
    reg [1:0]  req_size = 2'd2;
    reg [31:0] req_addr = 0, req_wdata = 0;
    reg [3:0]  req_wstrb = 4'hf;
    wire       req_ready, rsp_valid, rsp_error;
    wire [31:0] rsp_rdata;

    wire [27:0]  araddr, awaddr, wt_araddr;
    wire [3:0]   arlen, wt_arlen;
    wire         arvalid, awvalid, wt_arvalid;
    wire [255:0] wdata;
    reg          arready, wt_arready, awready, wready;
    reg [15:0]   wst = 0;
    wire         awready_o = awready && (wst == 0);
    reg          rvalid, wt_rvalid, rlast_r;
    reg  [255:0] rdata;
    wire tpu_busy, tpu_done, tpu_pg_req;

    tpu_mmio #(.P(P), .C(C), .MAX_W(`TMAXW), .NCBMAX(`TNCB), .BURST(`BURST)) u_dut (
        .clk(clk), .resetn(resetn),
        .req_valid(req_valid), .req_write(req_write), .req_size(req_size),
        .req_addr(req_addr), .req_wdata(req_wdata), .req_wstrb(req_wstrb),
        .req_ready(req_ready), .rsp_valid(rsp_valid), .rsp_error(rsp_error),
        .rsp_rdata(rsp_rdata),
        .araddr(araddr), .arlen(arlen), .awaddr(awaddr),
        .arvalid(arvalid), .awvalid(awvalid), .wdata(wdata),
        .arready(arready), .rvalid(rvalid), .rlast(rlast_r),
        .awready(awready_o), .wready(wready),
        .arid(4'd0), .rdata(rdata), .read_protocol_error(1'b0),
        .wt_araddr(wt_araddr), .wt_arlen(wt_arlen), .wt_arvalid(wt_arvalid), .wt_arready(wt_arready),
        .wt_rvalid(wt_rvalid), .wt_rlast(rlast_r), .wt_rid(4'd0),
        .wt_rdata(rdata), .wt_read_protocol_error(1'b0),
        .tpu_busy(tpu_busy), .tpu_done(tpu_done), .tpu_pg_req(tpu_pg_req)
    );

    // ---------------- DDR 模型 ----------------
    reg [255:0] mem [0:DDR_BEATS-1];
    reg [31:0]  desc [0:NL*16-1];
    reg [31:0]  bias [0:NBIAS-1];
    integer     rd_wait, rd_left, rd_beat;
    reg         rd_busy, rd_owner, rr;
    integer     n_ar, n_rbeats, n_wbeats;
    reg         wr_armed;
    integer     wr_beat;

    always @(*) begin
        // 轮转:空闲时给"该轮到的那条口"arready
        arready    = !rd_busy && arvalid && (!wt_arvalid || !rr);
        wt_arready = !rd_busy && wt_arvalid && (!arvalid || rr);
    end
    always @(posedge clk) begin
        rvalid <= 1'b0; wt_rvalid <= 1'b0; rlast_r <= 1'b0;
        if (!resetn) begin
            rd_busy <= 0; rr <= 0; n_ar <= 0; n_rbeats <= 0;
        end else if (!rd_busy) begin
            if (arready) begin
                rd_busy <= 1; rd_owner <= 0; rd_beat <= araddr >> 3; rd_left <= arlen + 1;
                rd_wait <= `RLAT + ($urandom % `RNDLAT); rr <= 1; n_ar <= n_ar + 1;
            end else if (wt_arready) begin
                rd_busy <= 1; rd_owner <= 1; rd_beat <= wt_araddr >> 3; rd_left <= wt_arlen + 1;
                rd_wait <= `RLAT + ($urandom % `RNDLAT); rr <= 0; n_ar <= n_ar + 1;
            end
        end else if (rd_wait > 0) begin
            rd_wait <= rd_wait - 1;
        end else if (($urandom % 100) < `RGAP) begin
            // 随机空拍:真 DDR 的读数据不一定连续
        end else begin
            rdata <= mem[rd_beat];
            if (rd_owner) wt_rvalid <= 1'b1; else rvalid <= 1'b1;
            rlast_r <= (rd_left == 1);
            rd_beat <= rd_beat + 1;
            rd_left <= rd_left - 1;
            n_rbeats <= n_rbeats + 1;
            if (rd_left == 1) rd_busy <= 0;
        end
    end
    // WSTALL:每拍 WSTALL/1000 概率进入 1..WSTLEN 拍的长写停顿(模拟 HDMI/相机抢 DDR)
    always @(posedge clk)
        if (wst != 0) wst <= wst - 1;
        else if (($urandom % 1000) < `WSTALL) wst <= 1 + ($urandom % `WSTLEN);
    always @(posedge clk) begin
        if (!resetn) begin
            wr_armed <= 0; awready <= 1; wready <= 0; n_wbeats <= 0;
        end else begin
            wready <= 1'b0;
            if (awvalid && awready_o) begin
                wr_beat <= awaddr >> 3; wr_armed <= 1; awready <= 0;
                wready <= (($urandom % 100) >= `WGAP);
            end
            if (wr_armed && !wready && (($urandom % 100) >= `WGAP)) wready <= 1'b1;
            if (wr_armed && wready) begin
                mem[wr_beat] <= wdata; wr_armed <= 0; awready <= 1; n_wbeats <= n_wbeats + 1;
            end
        end
    end

    // ---------------- CPU BFM ----------------
    // 在下降沿驱动/采样,上升沿握手:req_ready 在两沿之间稳定
    reg [31:0] bfm_d;
    reg        bfm_e;
    task mmio_xfer(input wr, input [31:0] a, input [31:0] d);
        begin
            @(negedge clk);
            req_valid = 1'b1; req_write = wr; req_addr = a; req_wdata = d;
            while (!req_ready) @(negedge clk);
            @(posedge clk); #1;
            req_valid = 1'b0;
            @(negedge clk);
            while (!rsp_valid) @(negedge clk);
            bfm_d = rsp_rdata; bfm_e = rsp_error;
        end
    endtask
    task mmio_write(input [31:0] a, input [31:0] d);
        begin
            mmio_xfer(1'b1, a, d);
            if (bfm_e) begin $display("MMIO WRITE ERROR addr=%h", a); $finish; end
        end
    endtask
    task mmio_read(input [31:0] a, output [31:0] d);
        begin
            mmio_xfer(1'b0, a, 32'd0);
            d = bfm_d;
        end
    endtask

    integer L, co, polls, t0, t1, total_cyc, errors;
    reg [31:0] st, cyc, ptot, pcmp, pact, pstv, pout, pwld, pdrn, err;
    initial begin
        $readmemh("ddr_init.hex", mem);
        $readmemh("desc.hex", desc);
        $readmemh("bias.hex", bias);
        errors = 0; total_cyc = 0;
        repeat (5) @(posedge clk);
        resetn = 1;
        repeat (5) @(posedge clk);
        mmio_read(32'h00, st);
        if (st !== 32'h54505531) begin $display("BAD TPU ID %h", st); $finish; end
        for (L = 0; L < NL; L = L + 1) begin
            t0 = $time;
            mmio_write(32'h04, 32'd4);                                // clear
            mmio_write(32'h0C, {desc[L*16+0][15:0], desc[L*16+1][15:0]});  // H,W
            mmio_write(32'h10, {desc[L*16+2][15:0], desc[L*16+3][15:0]});  // cin,cout
            mmio_write(32'h14, desc[L*16+4]);                          // md
            for (co = 0; co < desc[L*16+3]; co = co + 1) begin
                mmio_write(32'h24, co);
                mmio_write(32'h20, bias[desc[L*16+13] + co]);
            end
            mmio_write(32'h40, desc[L*16+5]);
            mmio_write(32'h44, desc[L*16+6]);
            mmio_write(32'h48, desc[L*16+7]);
            mmio_write(32'h4C, desc[L*16+8]);
            mmio_write(32'h60, desc[L*16+9]);    // OUT_SEG
            mmio_write(32'h64, desc[L*16+10]);   // OUT_ROWJ
            mmio_write(32'h68, desc[L*16+11]);   // OUT_ROWS
            mmio_write(32'h50, desc[L*16+14]);   // DMA_CFG: dma_en | split<<1
            mmio_write(32'h58, desc[L*16+12]);   // WT_AB
            mmio_write(32'h5C, 32'd1);           // WT_CFG
            t1 = $time;
            mmio_write(32'h04, 32'd1);           // start
            polls = 0; st = 0;
            while (!st[1] && !st[2] && polls < 2000000) begin
                mmio_read(32'h08, st); polls = polls + 1;
            end
            mmio_read(32'h34, cyc); mmio_read(32'h38, err);
            mmio_read(32'h6C, ptot); mmio_read(32'h70, pcmp); mmio_read(32'h74, pact);
            mmio_read(32'h78, pstv); mmio_read(32'h7C, pout); mmio_read(32'h80, pwld);
            mmio_read(32'h84, pdrn);
            if (!st[1] || st[2] || err != 0) begin
                $display("L%0d FAIL status=%h err=%0d", L, st, err); errors = errors + 1;
            end
            total_cyc = total_cyc + ($time - t1) / 10;
            $display("PERF L%0d run=%0d cyc=%0d | total=%0d comp=%0d act=%0d starve=%0d out=%0d wload=%0d drain=%0d",
                     L, ($time - t1) / 10, cyc, ptot, pcmp, pact, pstv, pout, pwld, pdrn);
        end
        $display("PERF_TOTAL run_cycles=%0d ar=%0d rbeats=%0d wbeats=%0d BURST=%0d RLAT=%0d",
                 total_cyc, n_ar, n_rbeats, n_wbeats, `BURST, `RLAT);
        $writememh("ddr_out.hex", mem);
        if (errors == 0) $display("NET_RUN_DONE");
        else             $display("NET_RUN_ERRORS %0d", errors);
        $finish;
    end
endmodule
