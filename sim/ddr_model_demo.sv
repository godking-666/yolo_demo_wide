// Pango DDR3 IP 精简 AXI 用户口行为模型(演示 SoC 仿真用):64 MiB,突发 arlen/awlen,rlast/rid,
// 读延迟 RLAT 拍,可加随机反压.无 RREADY / 无 WVALID(与真 IP 相同).
module ddr_model_demo #(parameter integer WORDS = 1<<24, parameter integer RLAT = 24, parameter integer RND = 10) (
  input  wire clk, input wire resetn, output reg init_done,
  input  wire [27:0] awaddr, input wire [3:0] awlen, input wire awvalid, output reg awready,
  input  wire [255:0] wdata, input wire [31:0] wstrb, output reg wready,
  input  wire [27:0] araddr, input wire [3:0] arlen, input wire [3:0] arid, input wire arvalid, output reg arready,
  output reg [255:0] rdata, output reg rvalid, output reg rlast, output reg [3:0] rid
);
  reg [31:0] mem [0:WORDS-1];
  integer i, cnt = 0;
  initial begin
    if ($test$plusargs("DDRINIT")) begin
      string f; if ($value$plusargs("DDRINIT=%s", f)) $readmemh(f, mem);
    end
  end
  // 板上校准用(2026-11-10):+DDR_SER=1 读写事务串行(真控制器同一时刻只执行一条命令);
  // +DDR_WLAT=n 写事务从 AW 被接受到第一个 WREADY 的延迟;+DDR_RLAT=n 覆盖读延迟;+DDR_GAP=n 事务结束后的恢复拍数.
  integer ser = 0, wlat = 0, rlat = RLAT, gap = 0, wwait = 0, gcnt = 0;
  initial begin
    void'($value$plusargs("DDR_SER=%d", ser)); void'($value$plusargs("DDR_WLAT=%d", wlat));
    void'($value$plusargs("DDR_RLAT=%d", rlat)); void'($value$plusargs("DDR_GAP=%d", gap));
  end
  reg wact = 0; reg [27:0] wa; reg [3:0] wl, wb;
  reg ract = 0; reg [27:0] ra; reg [3:0] rl, rb, ri; integer rwait;
  always @(posedge clk) begin
    if (!resetn) begin
      init_done <= 0; cnt <= 0; awready <= 0; wready <= 0; arready <= 0; rvalid <= 0; rlast <= 0;
      wact <= 0; ract <= 0;
    end else begin
      cnt <= cnt + 1; if (cnt == 200) init_done <= 1;
      awready <= 0; arready <= 0; wready <= 0; rvalid <= 0; rlast <= 0;
      if (gcnt > 0) gcnt <= gcnt - 1;
      if (!wact && awvalid && !awready && init_done && ($urandom%100) >= RND && gcnt == 0 && !(ser != 0 && (ract || arready))) begin
        awready <= 1; wact <= 1; wa <= awaddr; wl <= awlen; wb <= 0; wwait <= wlat;
      end
      if (wact && wwait > 0) wwait <= wwait - 1;
      if (wact && awready === 1'b0 && wwait == 0 && ($urandom%100) >= RND) wready <= 1;
      if (wready) begin
        for (i = 0; i < 8; i++) if (wstrb[i*4]) mem[wa + wb*8 + i] <= wdata[i*32 +: 32];
        wb <= wb + 1;
        if (wb == wl) begin wact <= 0; wready <= 0; gcnt <= gap; end
      end
      if (!ract && arvalid && !arready && init_done && ($urandom%100) >= RND && gcnt == 0
          && !(ser != 0 && (wact || (awvalid && !awready && !wact)))) begin
        arready <= 1; ract <= 1; ra <= araddr; rl <= arlen; rb <= 0; ri <= arid; rwait <= rlat;
      end
      if (ract) begin
        if (rwait > 0) rwait <= rwait - 1;
        else if (($urandom%100) >= RND/2) begin
          rvalid <= 1; rid <= ri; rlast <= (rb == rl);
          for (i = 0; i < 8; i++) rdata[i*32 +: 32] <= mem[ra + rb*8 + i];
          rb <= rb + 1;
          if (rb == rl) begin ract <= 0; gcnt <= gap; end
        end
      end
    end
  end
endmodule
