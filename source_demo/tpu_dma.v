`timescale 1ns/1ps
// TPU DMA:DDR <-> tpu_conv_engine 的流式搬运(激活 / 输出 / 权重)
// ---------------------------------------------------------------------------
// 定位:tpu_mmio 只负责"CPU 逐 beat 搬",一个 32x32 特征图要几百次 MMIO
//       访问,功能通了但性能没法用.本模块把激活输入 / 卷积输出 / 权重
//       改成 DDR 直连.
//
// 传输单位(与 Pango native AXI 口一致):
//   - 地址宽 28 位,单位是 4 字节字,且必须 8 字(32 字节)对齐
//     => axi_addr = {byte_addr[29:5], 3'b000}
//   - 每次 AR/AW 固定传 32 字节(arlen/awlen 恒 0,仲裁器串行占用通道)
//
// 读侧(DDR -> 引擎激活口):
//   256 位 beat 进 FIFO,按 C 字节切片喂引擎.FIFO 解耦 AR 往返延迟与
//   引擎的 act_ready 背压,避免每 4 个 beat 就等一次 DDR 往返.
// 写侧(引擎输出 -> DDR):
//   P 字节的 out beat 攒满 32 字节后发一次 AW+W(当初 P=16 时 2 拍攒 1 次写;现在 P=32 每拍正好 32 字节),
//   与 arbiter 的 AW(1拍)+W(1拍) 恰好同速,不会憋死引擎.
//
// 权重侧(DDR -> 引擎权重口,wt_en=1 时启用):
//   **独占第二条 AXI 读口**,与激活口并行,在下游仲裁器处逐 beat 交错.
//   为什么值得独立:引擎的 fill_act = S_WLOAD || S_COMP -- 装载权重的
//   同时也在填行缓冲.共用一条口时权重优先会把激活完全饿死,装完权重进
//   S_COMP 后行缓冲是空的,还得再干等(实测 act=113).独立后两条流交错,
//   装载与填充重叠,实测 570 -> 490 拍.
//   一次装载 = 一个输出通道组(P 个 lane)的全部权重,字节布局约定:
//       [cout][cb][k]  每单元 C 字节
//     => 组内线性序 = lane p 外层,idx=cb*nk+k 内层,与引擎的
//        w_addr = p*WDEPTH + idx 完全对应,无需除法,用两个计数器即可.
//   灌完最后一个切片时拉高一拍 w_loaded,引擎据此置 wbank_ready 并推进.
//
// 约束:C 与 P 必须 <= 32 且能整除 32(当前演示位流 C=8、P=32,满足).
//
// v10 修改(2026-10-27):
//   [1] 输出"按通道块拆分"写回(out_split=1):把每个像素的 P 字节拆成 P/C 个 C 字节块,
//       按 [row][cb][col][C] 落 DDR -- 这正是引擎读激活的顺序(行 -> 通道块 -> 列).
//       旧的分段写 [row][pg][col][P] 只有 P==C 时才等于下一层输入,P≠C(如 P16/C8、P32/C8)下层间串联会错.
//       寄存器含义(split 模式): out_seg = W_out*C(每个通道块子行的字节数,须为 32 的倍数,
//       即 W_out 为 4 的倍数), out_rowj = W_out*cout(行跨度), out_rows = H_out.
//       两组 (P/C)x256bit 缓冲乒乓:一组攒 32/C 个像素,另一组写出,不拖慢引擎.
//   [2] 突发读(BURST>1):AR 一次读 len 拍(arlen=len-1),不跨 BURST*32 字节边界,
//       FIFO 余量 >= len 才发.BURST=1 与旧行为完全一致(旧测试台不用改).
//
// v11 修改(2026-11-10):拆分写回合并成突发写(WBURST>1).
//   板上实测 v10 的单拍写事务被限在约 37 周期/拍(DDR 控制器每个写事务有固定开销,且与相机写交替),
//   L0/L1/L8 被写回卡住(板上 342k/339k/21.5k 周期,仿真 84k/167k/6.4k).
//   现在每个通道块攒最多 WBURST 个像素组(同一子行内地址连续),一次 AW 写 awlen+1 拍.
//   缓冲由 2x(P/C)x256 位寄存器改成 P/C 个 (2*WBURST)x256 位分布式 RAM(乒乓两半);
//   wdata 由寄存器输出,下一拍数据在 WREADY 时从 RAM 预取.
//   一个突发在以下任一情况结束:攒满 WBURST 组 / 子行结束 / 下一组地址跨 WBURST*32 字节边界.
//   out_seg 不是 WBURST*32 的倍数时自动退回每组一次 AW(各通道块对齐不同,无法共用边界判断).
// ---------------------------------------------------------------------------
module tpu_dma #(
    parameter integer C          = 8,
    parameter integer P          = 16,
    parameter integer WDEPTH     = 512,     // 权重 bank 深度(须为 2 的幂)
    parameter integer FIFO_DEPTH = 4,       // 读 FIFO 的 256-bit beat 数(须 >= BURST)
    parameter integer BURST      = 1,       // 每次 AR 最多读几拍(2 的幂,<=16);1=旧行为
    parameter integer WBURST     = 1,       // 拆分写回每次 AW 最多写几拍(2 的幂,<=16);1=每拍一次 AW(v10 行为)
    // 权重读口模式:
    //   0 = 独占第二条 AXI 读口(默认,实测更快)
    //   1 = 与激活共用一条 AXI 读口,权重优先
    // 实测(4x4x8->32,两条口经同一仲裁器汇聚,同一 DDR 从设备):
    //   共用 570 拍(comp=288 act=113 starve=291 wload=152)
    //   独立 490 拍(comp=288 act=  1 starve=165 wload=185)
    // 直觉上"让权重尽快装完"应该更快,实测相反:权重独占期间激活一次都
    // 读不到,装完进 S_COMP 后行缓冲是空的,引擎得再干等 113 拍;交错虽然
    // 让 wload 多了 33 拍,但激活早已就位,净省 80 拍(-14%).
    parameter integer WT_SHARED_PORT = 0
) (
    input  wire        clk, resetn,

    // ---- 控制(来自 tpu_mmio)----
    input  wire        start,             // 1 拍启动脉冲,与引擎 start 同拍
    input  wire        dma_en,            // 本次运行走 DMA(0 则本模块完全静默)
    input  wire        act_hold,          // 1 = 暂缓喂激活(等首组权重 w_loaded)
    input  wire [31:0] act_addr,          // 激活源字节地址(需 32 字节对齐)
    input  wire [31:0] act_bytes,         // 激活总字节数(需为 C 的倍数)
    input  wire [15:0] act_rounds,        // 激活要重复喂几遍 = cout/P(输出通道组数)
    input  wire [31:0] out_addr,          // 输出目的字节地址(需 32 字节对齐)
    input  wire [31:0] out_bytes,         // 输出总字节数(需为 P 的倍数)
    // ---- 输出布局重塑(多层串联用)----
    // 引擎吐出的顺序是 [pg][row][col][P](pg 最外层).线性写回 DDR 的话下一层
    // 没法直接用:下一层按 [row][cb][col][C] 消费,cb 正是上一层的 pg.
    // out_seg != 0 时启用分段写,把同一份数据流写成 [row][pg][col][P],
    // 正好是下一层(cb=pg,C=P)期望的布局,于是多层可以直接串起来.
    //   out_seg  = W_out * P            每个 (pg,row) 行段的字节数,须为 32 的倍数
    //   out_rowj = (npg-1) * W_out * P  写完一个行段后调到同 pg 下一行的增量
    //   out_rows = H_out
    // out_seg == 0 -> 退回原来的线性连续写(单层 / 完全向后兼容).
    input  wire [31:0] out_seg,
    input  wire [31:0] out_rowj,
    input  wire [15:0] out_rows,
    input  wire        out_split,         // 1 = 按通道块拆分写回(层间串联用,见文件头 v10[1])
    output wire        busy,
    output wire        done,
    output wire [7:0]  error_code,

    // ---- 引擎 激活侧(本模块为主)----
    output wire            act_valid,
    input  wire            act_ready,
    output wire [C*8-1:0]  act_data,

    // ---- 引擎 输出侧(本模块为从)----
    input  wire            out_valid,
    output wire            out_ready,
    input  wire [P*8-1:0]  out_data,

    // ---- 引擎 权重侧(wt_en=1 时本模块为主)----
    input  wire            wt_en,             // 权重也走 DMA(0 = CPU 经 MMIO 搬)
    input  wire [31:0]     wt_addr,           // 权重区字节基址(需 32 字节对齐)
    input  wire [31:0]     wt_group_bytes,    // 每通道组的字节数 = P*ncb*nk*C
    input  wire [15:0]     wt_lane_slices,    // 每 lane 的切片数 = ncb*nk
    input  wire [15:0]     wt_group_slices,   // 每通道组的切片数 = P*ncb*nk
    input  wire            pg_load_req,       // 引擎:请把 load_pg 组灌进 load_bank
    input  wire [15:0]     load_pg,           // 引擎:待装载的组号
    output wire            w_valid,
    input  wire            w_ready,
    output wire [15:0]     w_addr,
    output wire [C*8-1:0]  w_data,
    output wire            w_loaded,          // 1 拍脉冲:本组已灌完

    // ---- AXI 读口 #1:激活(接 preprocess_ddr_read_arbiter 的 pp 侧)----
    output wire [27:0]  araddr,
    output wire [3:0]   arlen,            // 突发长度-1(BURST=1 时恒 0)
    output wire         arvalid,
    input  wire         arready,
    input  wire         rvalid, rlast,
    input  wire [3:0]   rid,
    input  wire [255:0] rdata,
    input  wire         read_error,       // 上游仲裁器 protocol_error

    // ---- AXI 读口 #2:权重(独立通道,见文件头"权重读口为什么要独立")----
    // 与激活口完全对等:各有自己的 AR/R 握手,互不阻塞.
    // 若系统只提供一条读通道,把两组口接到同一个 arbiter 的 pp 侧亦可
    // (等价于旧的权重优先模式),功能不变,只是退回串行.
    output wire [27:0]  wt_araddr,
    output wire [3:0]   wt_arlen,
    output wire         wt_arvalid,
    input  wire         wt_arready,
    input  wire         wt_rvalid, wt_rlast,
    input  wire [3:0]   wt_rid,
    input  wire [255:0] wt_rdata,
    input  wire         wt_read_error,    // 权重口所属仲裁器 protocol_error

    // ---- AXI 写(接 camera_ddr_write_arbiter 的 cam 侧)----
    output wire [27:0]  awaddr,
    output wire [3:0]   awlen,            // 突发长度-1(WBURST=1 或非拆分模式恒 0)
    output wire         awvalid,
    input  wire         awready,
    output wire [255:0] wdata,
    input  wire         wready
);
    // ---------------- 常量 ----------------
    localparam ACT_BPB = 32 / C;          // 每 256-bit beat 含多少个 act beat
    localparam OUT_BPW = 32 / P;          // 多少个 out beat 凑一次 32 字节写
    localparam IDXW    = (ACT_BPB > 1) ? $clog2(ACT_BPB)  : 1;
    localparam WCNTW   = (OUT_BPW > 1) ? $clog2(OUT_BPW)  : 1;
    localparam FAW     = (FIFO_DEPTH > 1) ? $clog2(FIFO_DEPTH) : 1;
    localparam KW      = (WDEPTH <= 2) ? 1 : $clog2(WDEPTH);   // 权重 bank 地址位宽

    localparam W_IDLE = 2'd0, W_AW = 2'd1, W_W = 2'd2;

    // ---------------- 激活读 FIFO ----------------
    reg [255:0] mem [0:FIFO_DEPTH-1];
    reg [FAW-1:0]  wptr, rptr;
    reg [FAW:0]    count;                 // 多一位以表示 "满"
    wire fifo_full  = (count == FIFO_DEPTH[FAW:0]);
    wire fifo_empty = (count == 0);
    wire [255:0] fifo_rd = mem[rptr];

    // ---------------- 权重读 FIFO ----------------
    reg [255:0] wmem [0:FIFO_DEPTH-1];
    reg [FAW-1:0]  wwptr, wrptr;
    reg [FAW:0]    wcount;
    wire wfifo_full  = (wcount == FIFO_DEPTH[FAW:0]);
    wire wfifo_empty = (wcount == 0);
    wire [255:0] wfifo_rd = wmem[wrptr];

    // ---------------- 激活读控制 ----------------
    reg         active, ar_sent;
    reg [31:0]  r_bytes_left;             // 还需从 DDR 读的字节数(32 对齐)
    reg [31:0]  a_beats_left;             // 还需喂给引擎的 act beat 数
    reg [31:0]  cur_ar_byte;              // 下一个 AR 的字节地址
    reg [IDXW-1:0] aidx;                  // 当前 beat 内的切片序号
    reg [15:0]  rounds_left;              // 激活还需重复喂的遍数

    // ---------------- 权重读控制 ----------------
    reg         wt_busy, wt_ar_sent, wt_loaded_r;
    reg [15:0]  wt_last_pg;               // 上一轮已装载的组号
    reg         wt_have_pg;                // 本轮是否已装载过至少一组
    reg [15:0]  wt_pg_r;                   // 本次装载锁存的组号
    reg [31:0]  wt_bytes_left;             // 本组还需从 DDR 读的字节数
    reg [31:0]  wt_cur_byte;
    reg [15:0]  wt_slices_left;            // 本组还需灌给引擎的切片数
    reg [15:0]  lane_p;                    // 当前 lane(0..P-1)
    reg [KW-1:0] widx;                     // 当前 lane 内的 idx(0..ncb*nk-1)
    reg [IDXW-1:0] waidx;                  // 权重 beat 内的切片序号
    reg         r_owner;                   // 共用模式:在飞的 AR 归属 1=权重
    reg [4:0]   ar_beats, wt_ar_beats;     // 在飞突发还剩几拍没回来

    // ---------------- 写控制 ----------------
    reg [1:0]    wstate;
    reg [31:0]   o_beats_left;            // 还需从引擎收的 out beat 数
    reg [31:0]   cur_aw_byte;
    reg [255:0]  wbuf;
    reg [WCNTW-1:0] wcnt;
    reg          wfull;                   // wbuf 已攒满,待写出

    // ---------------- 输出分段写控制(out_seg != 0 时生效)----------------
    reg [31:0]   seg_left;                // 当前行段还剩多少字节要写
    reg [15:0]   row_left;                 // 当前 pg 还剩多少行
    reg [31:0]   pgbase;                  // 当前 pg 段的首地址
    wire        seg_mode = (out_seg != 0) && !out_split;

    // ---------------- 通道块拆分写(out_split=1,v10[1])----------------
    localparam NH  = (P >= C) ? (P / C) : 1;     // 每个输出 beat 拆成 NH 个 C 字节块
    localparam PPB = 32 / C;                     // 一个 32 字节写拍容纳几个像素的同一块
    localparam PXW = (PPB > 1) ? $clog2(PPB) : 1;
    localparam NHW = (NH > 1) ? $clog2(NH) : 1;
    localparam WBW = (WBURST > 1) ? $clog2(WBURST) : 1;
    reg [NH*256-1:0] sasm;                       // 正在攒的这一组(每块一拍)
    reg [WBW-1:0] sg;                            // 攒的这半已有几组
    reg [WBW-1:0] s_len0, s_len1, sbeat;         // 两半各自的突发长度-1 / 正在写第几拍
    reg [255:0] wdata_r;                         // 写数据寄存器(从 RAM 预取)
    reg [1:0]   sfull;
    reg         sfill, sdrain;
    reg [PXW-1:0] spx;                           // 当前组已攒几个像素
    reg [NHW-1:0] sh;                            // 正在写第几块
    reg [31:0]  s_addr0, s_addr1, s_haddr;
    reg [1:0]   sstate;
    reg [31:0]  sp_xoff, sp_rowoff, sp_pgoff;    // 子行内偏移 / 行偏移 / 组偏移
    reg [15:0]  sp_y;
    wire        split       = out_split;
    wire [31:0] sp_run_addr = out_addr + sp_rowoff + sp_pgoff + sp_xoff;
    wire        sp_row_end  = ((sp_xoff + 32'd32) >= out_seg);
    wire        sp_last_row = (sp_y == out_rows - 16'd1);
    wire [WBW-1:0] s_len    = sdrain ? s_len1 : s_len0;
    // 突发可用:各通道块子行起点对 WBURST*32 字节的对齐相同
    wire        sburst_en   = (WBURST > 1) && (out_seg[5+WBW-1:0] == 0);
    wire        sp_bound    = (WBURST > 1) ? (&sp_run_addr[5+WBW-1:5]) : 1'b1;   // 下一组跨突发边界
    wire        sp_flush    = !sburst_en || (sg == WBURST - 1) || sp_row_end || sp_bound;
    wire        sgrp_done   = out_fire && split && (spx == PPB - 1);
    // 每个通道块一块 (2*WBURST) x 256 的分布式 RAM:写 = 攒满一组,读 = 预取下一拍
    wire        s_last_beat = (sbeat == s_len);
    wire [NHW-1:0] srd_h    = (sstate == W_IDLE) ? {NHW{1'b0}} : (s_last_beat ? sh + 1'b1 : sh);
    wire [WBW-1:0] srd_b    = (sstate == W_IDLE || s_last_beat) ? {WBW{1'b0}} : sbeat + 1'b1;
    wire [NH*256-1:0] srd_all;
    genvar gh;
    generate for (gh = 0; gh < NH; gh = gh + 1) begin : g_smem
        (* ram_style = "distributed" *) reg [255:0] mem [0:(2<<WBW)-1];
        reg [255:0] wword;
        always @* begin
            wword = sasm[gh*256 +: 256];
            wword[(PPB-1)*C*8 +: C*8] = out_data[gh*C*8 +: C*8];
        end
        always @(posedge clk) if (sgrp_done) mem[{sfill, sg}] <= wword;
        assign srd_all[gh*256 +: 256] = mem[{sdrain, srd_b}];
    end endgenerate
    wire [255:0] s_rdword   = srd_all[srd_h*256 +: 256];
    wire        s_beat_done = ((sstate == W_AW) && awready && wready) ||
                              ((sstate == W_W) && wready);

    // ---------------- 突发长度(v10[2])----------------
    // 不超过 BURST,不跨 BURST*32 字节边界(BURST<=16 -> 不跨 512B,自然不跨 4KB),不超过剩余量
    function [4:0] blen;
        input [31:0] byte_addr;
        input [31:0] bytes_left;
        reg   [31:0] rem, bnd;
        begin
            rem  = bytes_left >> 5;
            bnd  = BURST - ((byte_addr >> 5) & (BURST - 1));
            blen = (rem < bnd) ? rem[4:0] : bnd[4:0];
        end
    endfunction
    wire [4:0] act_len  = blen(cur_ar_byte, r_bytes_left);
    wire [4:0] wt_len   = blen(wt_cur_byte, wt_bytes_left);
    wire       act_room = ((32'd0 + count  + act_len) <= FIFO_DEPTH);
    wire       wt_room  = ((32'd0 + wcount + wt_len)  <= FIFO_DEPTH);

    // ---------------- 读口仲裁 ----------------
    wire act_want = active && !ar_sent && act_room && (r_bytes_left != 0);
    wire wt_want  = wt_busy && !wt_ar_sent && wt_room && (wt_bytes_left != 0);
    wire shared   = (WT_SHARED_PORT != 0);
    // 共用模式下权重优先:引擎等在权重上,激活晚一拍只是行缓冲填得慢.
    wire ar_fire  = (act_want || (shared && wt_want)) && arready;

    assign arvalid    = act_want || (shared && wt_want);
    assign araddr     = (shared && wt_want) ? {wt_cur_byte[29:5], 3'b000}
                                            : {cur_ar_byte[29:5], 3'b000};
    assign arlen      = (shared && wt_want) ? (wt_len[3:0] - 4'd1) : (act_len[3:0] - 4'd1);
    assign wt_arvalid = !shared && wt_want;
    assign wt_araddr  = {wt_cur_byte[29:5], 3'b000};
    assign wt_arlen   = wt_len[3:0] - 4'd1;

    assign awvalid = split ? (sstate == W_AW) : (wstate == W_AW);
    assign awaddr  = split ? {s_haddr[29:5], 3'b000} : {cur_aw_byte[29:5], 3'b000};
    assign wdata   = split ? wdata_r : wbuf;
    assign awlen   = split ? {{(4-WBW){1'b0}}, s_len} : 4'd0;

    // ---------------- 引擎侧握手 ----------------
    // act_hold 必须在模块内部生效:若只在外层把 act_valid 拉低,本模块仍会
    // 用自己的 act_valid 去递减 a_beats_left,计数会凭空跑飞.
    assign act_valid = active && !fifo_empty && (a_beats_left != 0) && !act_hold;
    assign act_data  = fifo_rd[aidx*C*8 +: C*8];
    // wbuf 满时必须反压:否则会丢 out beat(引擎无重发)
    assign out_ready = active && (o_beats_left != 0) && (split ? !sfull[sfill] : !wfull);

    // 权重口:引擎 w_ready 恒 1,但仍按标准握手写,便于以后加反压
    assign w_valid = wt_busy && !wfifo_empty && (wt_slices_left != 0);
    assign w_data  = wfifo_rd[waidx*C*8 +: C*8];
    // w_addr = lane_p * WDEPTH + widx;WDEPTH 是 2 的幂故用移位.
    // lane_p <= P-1 <= 31,KW <= 9 -> 31<<9 = 15872,不会溢出 16 位.
    assign w_addr  = (lane_p << KW) + {{(16-KW){1'b0}}, widx};
    assign w_loaded = wt_loaded_r;

    // ---------------- 分段写的下一地址 ----------------
    // 段内顺序推进 32 字节;段末换行跳 out_rowj;行末换 pg 回到 pgbase+out_seg.
    wire [31:0] aw_plus32    = cur_aw_byte + 32'd32;
    wire        seg_done     = seg_mode && (seg_left <= 32'd32);
    wire        row_last     = (row_left == 16'd1);
    wire [31:0] next_aw      = (!seg_mode || !seg_done) ? aw_plus32
                             : (!row_last)             ? (aw_plus32 + out_rowj)
                                                        : (pgbase + out_seg);
    wire [31:0] next_seg_left = !seg_done ? (seg_left - 32'd32) : out_seg;
    wire [15:0] next_row_left = !seg_done ? row_left
                              : (!row_last) ? (row_left - 16'd1) : out_rows;
    wire [31:0] next_pgbase   = (!seg_done || !row_last) ? pgbase
                                                         : (pgbase + out_seg);

    wire act_fire = act_valid && act_ready;
    wire out_fire = out_valid && out_ready;
    wire wt_fire  = w_valid && w_ready;
    wire act_push = active && ar_sent && rvalid && !(shared && r_owner);
    wire wt_push  = wt_busy && wt_ar_sent &&
                    (shared ? (rvalid && r_owner) : wt_rvalid);
    wire act_pop  = act_fire && (aidx == ACT_BPB - 1);         // 激活 FIFO 出队
    wire wt_pop   = wt_fire && (waidx == ACT_BPB - 1);         // 权重 FIFO 出队

    // ---------------- 完成判定 ----------------
    wire rd_done = active && (r_bytes_left == 0) && (a_beats_left == 0) &&
                   fifo_empty && (rounds_left == 0) && !ar_sent;
    wire wr_done = active && (o_beats_left == 0) &&
                   (split ? ((sfull == 2'b00) && (sstate == W_IDLE))
                          : (!wfull && (wstate == W_IDLE)));
    wire all_done = rd_done && wr_done && !wt_busy;

    reg done_r;
    reg [7:0] err_r;
    assign busy       = active || wt_busy;
    assign done       = done_r;
    assign error_code = err_r;

    // =======================================================================
    integer i;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            active <= 0; ar_sent <= 0; aidx <= 0;
            r_bytes_left <= 0; a_beats_left <= 0; cur_ar_byte <= 0;
            rounds_left <= 0;
            wstate <= W_IDLE; o_beats_left <= 0; cur_aw_byte <= 0;
            wbuf <= 0; wcnt <= 0; wfull <= 0;
            seg_left <= 0; row_left <= 0; pgbase <= 0;
            wptr <= 0; rptr <= 0; count <= 0;
            wwptr <= 0; wrptr <= 0; wcount <= 0;
            wt_busy <= 0; wt_ar_sent <= 0; wt_loaded_r <= 0;
            wt_have_pg <= 0; wt_last_pg <= 0;
            wt_pg_r <= 0; wt_bytes_left <= 0; wt_cur_byte <= 0;
            wt_slices_left <= 0; lane_p <= 0; widx <= 0; waidx <= 0;
            r_owner <= 0; ar_beats <= 0; wt_ar_beats <= 0;
            sasm <= 0; sg <= 0; s_len0 <= 0; s_len1 <= 0; sbeat <= 0; wdata_r <= 0; sfull <= 0; sfill <= 0; sdrain <= 0; spx <= 0; sh <= 0;
            s_addr0 <= 0; s_addr1 <= 0; s_haddr <= 0; sstate <= W_IDLE;
            sp_xoff <= 0; sp_rowoff <= 0; sp_pgoff <= 0; sp_y <= 0;
            done_r <= 0; err_r <= 0;
            for (i = 0; i < FIFO_DEPTH; i = i + 1) begin
                mem[i]  <= 0;
                wmem[i] <= 0;
            end
        end else begin
            done_r <= 0;
            wt_loaded_r <= 0;                       // w_loaded 只拉高一拍

            // ---- 启动 ----
            if (start && dma_en) begin
                active       <= 1'b1;
                ar_sent      <= 1'b0;
                aidx         <= 0;
                wptr         <= 0; rptr <= 0; count <= 0;
                // 读:向上取整到 32 字节,避免尾拍漏读
                r_bytes_left <= ((act_bytes + 31) >> 5) << 5;
                a_beats_left <= act_bytes / C;
                cur_ar_byte  <= act_addr;
                // 引擎循环是 pg 外层:每换一个输出通道组,行缓冲都要从头
                // 重填一遍,因此激活必须被喂 npg 遍(CPU 模式下是 CPU 重喂).
                rounds_left  <= (act_rounds > 16'd1) ? (act_rounds - 16'd1) : 16'd0;
                // 写
                o_beats_left <= out_bytes / P;
                cur_aw_byte  <= out_addr;
                wstate       <= W_IDLE;
                wcnt         <= 0;
                wfull        <= 1'b0;
                seg_left     <= out_seg;
                row_left     <= out_rows;
                pgbase       <= out_addr;
                done_r       <= 1'b0;
                err_r        <= 0;
                // 拆分写:子行字节数须为 32 的倍数(W_out 为 32/C 的倍数),否则报错 6
                sfull <= 2'b00; sfill <= 1'b0; sdrain <= 1'b0; spx <= 0; sh <= 0;
                sg <= 0; sbeat <= 0;
                sstate <= W_IDLE;
                sp_xoff <= 0; sp_rowoff <= 0; sp_pgoff <= 0; sp_y <= 0;
                if (out_split && ((out_seg == 0) || (out_seg[4:0] != 5'd0) || (P % C != 0)))
                    err_r <= 8'd6;
                // 权重:装载由 pg_load_req 的上升沿触发(首组也在内),
                // 这里只做清空,避免上一层的残留请求被误当成新请求.
                wt_busy      <= 1'b0;
                wt_ar_sent   <= 1'b0;
                wt_have_pg   <= 1'b0;
                wwptr <= 0; wrptr <= 0; wcount <= 0; waidx <= 0;
            end

            // ---- 激活:一遍喂完还有遍数 -> 回到 act_addr 重读 ----
            if (active && (a_beats_left == 0) && fifo_empty && !ar_sent &&
                (r_bytes_left == 0) && (rounds_left != 0)) begin
                a_beats_left  <= act_bytes / C;
                r_bytes_left  <= ((act_bytes + 31) >> 5) << 5;
                cur_ar_byte   <= act_addr;
                wptr <= 0; rptr <= 0; count <= 0;
                rounds_left   <= rounds_left - 16'd1;
            end

            // ---- 权重:新的一组请求 -> 启动装载 ----
            // 两个坑都踩过,这里一次说清:
            //  [1] 不能用 pg_load_req 的上升沿:引擎在算第 pg 组时就把 pg+1 的请求
            //     挂上了,本组装完请求仍是高,只认上升沿则第二组永远不装载.
            //  [2] 也不能只认电平:w_loaded 发出后,引擎要隔一拍才置 wbank_ready,
            //     这一拍里请求仍高且 load_pg 还没变,会把同一组重复装载一遍
            //     (实测表现为切片计数从 6 反弹回 116,并覆盖正在计算的 bank).
            //  因此判据是"请求有效 && 空闲 && 组号变了(或本轮还没装载过)".
            if (wt_en && !wt_busy && pg_load_req &&
                (!wt_have_pg || (load_pg != wt_last_pg))) begin
                wt_busy        <= 1'b1;
                wt_ar_sent     <= 1'b0;
                wt_pg_r        <= load_pg;
                wt_last_pg     <= load_pg;
                wt_have_pg     <= 1'b1;
                // 组基址 = wt_addr + load_pg * wt_group_bytes(装载瞬间算一次,
                // 结果锁存,不在关键路径上,综合器爱用 DSP 就用)
                wt_cur_byte    <= wt_addr + load_pg * wt_group_bytes;
                wt_bytes_left  <= wt_group_bytes;
                wt_slices_left <= wt_group_slices;
                lane_p         <= 0;
                widx           <= 0;
                waidx          <= 0;
                wwptr          <= 0; wrptr <= 0; wcount <= 0;
            end

            // ---- 读:发地址 ----
            // shared 模式下 AR 归属必须在发出的那一刻锁进 r_owner(AR 不可撤销);
            // 独立模式下两条口各握各的手,**绝不能**用激活口的 arready 去置
            // wt_ar_sent -- 否则权重会以为 AR 已发出而永远等不到自己的 rvalid.
            // v10:地址/剩余量在 AR 发出时按整段突发推进;数据回来只数拍数
            if (shared) begin
                if (ar_fire) begin
                    r_owner <= wt_want;
                    if (wt_want) begin
                        wt_ar_sent    <= 1'b1;
                        wt_ar_beats   <= wt_len;
                        wt_cur_byte   <= wt_cur_byte + {wt_len, 5'b0};
                        wt_bytes_left <= wt_bytes_left - {wt_len, 5'b0};
                    end else begin
                        ar_sent      <= 1'b1;
                        ar_beats     <= act_len;
                        cur_ar_byte  <= cur_ar_byte + {act_len, 5'b0};
                        r_bytes_left <= r_bytes_left - {act_len, 5'b0};
                    end
                end
            end else begin
                if (act_want && arready) begin
                    ar_sent      <= 1'b1;
                    ar_beats     <= act_len;
                    cur_ar_byte  <= cur_ar_byte + {act_len, 5'b0};
                    r_bytes_left <= r_bytes_left - {act_len, 5'b0};
                end
                if (wt_want && wt_arready) begin
                    wt_ar_sent    <= 1'b1;
                    wt_ar_beats   <= wt_len;
                    wt_cur_byte   <= wt_cur_byte + {wt_len, 5'b0};
                    wt_bytes_left <= wt_bytes_left - {wt_len, 5'b0};
                end
            end

            // ---- 读:收数据(按归属入各自的 FIFO)----
            if (act_push) begin
                mem[wptr]   <= rdata;
                wptr        <= (wptr == FIFO_DEPTH - 1) ? 0 : wptr + 1'b1;
                ar_beats    <= ar_beats - 5'd1;
                if (ar_beats == 5'd1) ar_sent <= 1'b0;   // 突发最后一拍到达
            end
            if (wt_push) begin
                wmem[wwptr]  <= wt_rdata;
                wwptr        <= (wwptr == FIFO_DEPTH - 1) ? 0 : wwptr + 1'b1;
                wt_ar_beats  <= wt_ar_beats - 5'd1;
                if (wt_ar_beats == 5'd1) wt_ar_sent <= 1'b0;
            end

            // count / wcount 必须单点赋值:同拍 push+pop 时若各写一次非阻塞
            // 赋值,两者都拿旧值计算,后写的会覆盖前者,计数凭空少 1.
            if (act_push || act_pop) count  <= count  + act_push - act_pop;
            if (wt_push  || wt_pop)  wcount <= wcount + wt_push  - wt_pop;

            // ---- 读:喂引擎激活 ----
            if (act_fire) begin
                a_beats_left <= a_beats_left - 1'b1;
                if (aidx == ACT_BPB - 1) begin
                    aidx  <= 0;
                    rptr  <= (rptr == FIFO_DEPTH - 1) ? 0 : rptr + 1'b1;
                end else begin
                    aidx <= aidx + 1'b1;
                end
            end

            // ---- 权重:灌引擎 ----
            if (wt_fire) begin
                wt_slices_left <= wt_slices_left - 1'b1;
                // idx 走到 lane 末尾 -> 换 lane;组内线性序 [p][idx] 与
                // w_addr = p*WDEPTH + idx 一一对应,所以不需要除法
                if (widx == wt_lane_slices[KW-1:0] - 1'b1) begin
                    widx   <= 0;
                    lane_p <= lane_p + 1'b1;
                end else begin
                    widx <= widx + 1'b1;
                end
                if (waidx == ACT_BPB - 1) begin
                    waidx <= 0;
                    wrptr <= (wrptr == FIFO_DEPTH - 1) ? 0 : wrptr + 1'b1;
                end else begin
                    waidx <= waidx + 1'b1;
                end
            end

            // ---- 权重:本组灌完 -> 拉 w_loaded ----
            if (wt_busy && (wt_slices_left == 0)) begin
                wt_busy     <= 1'b0;
                wt_loaded_r <= 1'b1;
            end

            // ---- 写:收引擎输出 ----
            // ---- 写:拆分模式收引擎输出(v10[1])----
            if (out_fire && split) begin
                for (i = 0; i < NH; i = i + 1)
                    sasm[i*256 + spx*C*8 +: C*8] <= out_data[i*C*8 +: C*8];
                o_beats_left <= o_beats_left - 1'b1;
                if (spx == PPB - 1) begin
                    spx          <= 0;
                    if (sg == 0) begin                   // 这半的第一组:记突发起始地址
                        if (sfill) s_addr1 <= sp_run_addr;
                        else       s_addr0 <= sp_run_addr;
                    end
                    if (sp_flush) begin
                        sfull[sfill] <= 1'b1;
                        if (sfill) s_len1 <= sg; else s_len0 <= sg;
                        sfill        <= ~sfill;
                        sg           <= 0;
                    end else begin
                        sg <= sg + 1'b1;
                    end
                    if (sp_row_end) begin
                        sp_xoff <= 0;
                        if (sp_last_row) begin
                            sp_y      <= 0;
                            sp_rowoff <= 0;
                            sp_pgoff  <= sp_pgoff + out_seg * NH;
                        end else begin
                            sp_y      <= sp_y + 16'd1;
                            sp_rowoff <= sp_rowoff + out_rowj;
                        end
                    end else begin
                        sp_xoff <= sp_xoff + 32'd32;
                    end
                end else begin
                    spx <= spx + 1'b1;
                end
            end

            // ---- 写:拆分模式推 DDR(每组 NH 拍,第 h 拍地址 = 组地址 + h*out_seg)----
            if (s_beat_done) begin
                wdata_r <= s_rdword;                     // 预取:本突发下一拍 / 下一块第 0 拍
                if (!s_last_beat) begin
                    sbeat  <= sbeat + 1'b1;
                    sstate <= W_W;
                end else begin
                    sbeat <= 0;
                    if (sh == NH - 1) begin
                        sfull[sdrain] <= 1'b0;
                        sdrain        <= ~sdrain;
                        sstate        <= W_IDLE;
                    end else begin
                        sh      <= sh + 1'b1;
                        s_haddr <= s_haddr + out_seg;
                        sstate  <= W_AW;
                    end
                end
            end else begin
                case (sstate)
                    W_IDLE: if (split && active && sfull[sdrain]) begin
                                s_haddr <= sdrain ? s_addr1 : s_addr0;
                                sh      <= 0;
                                sbeat   <= 0;
                                wdata_r <= s_rdword;     // 第 0 块第 0 拍
                                sstate  <= W_AW;
                            end
                    W_AW:   if (awready) sstate <= W_W;
                    default: ;
                endcase
            end

            if (out_fire && !split) begin
                wbuf         [wcnt*P*8 +: P*8] <= out_data;
                o_beats_left <= o_beats_left - 1'b1;
                if (wcnt == OUT_BPW - 1) begin
                    wcnt  <= 0;
                    wfull <= 1'b1;
                end else begin
                    wcnt <= wcnt + 1'b1;
                end
            end

            // ---- 写:推 DDR ----
            case (wstate)
                W_IDLE: if (wfull) wstate <= W_AW;
                W_AW:   if (awready) begin
                            if (wready) begin
                                wfull <= 0; wstate <= W_IDLE;
                                cur_aw_byte <= next_aw;
                                if (seg_mode) begin
                                    seg_left <= next_seg_left;
                                    row_left <= next_row_left;
                                    pgbase   <= next_pgbase;
                                end
                            end else begin
                                wstate <= W_W;
                            end
                        end
                W_W:    if (wready) begin
                            wfull <= 0; wstate <= W_IDLE;
                            cur_aw_byte <= next_aw;
                            if (seg_mode) begin
                                seg_left <= next_seg_left;
                                row_left <= next_row_left;
                                pgbase   <= next_pgbase;
                            end
                        end
                default: wstate <= W_IDLE;
            endcase

            // ---- 错误 ----
            if ((active || wt_busy) && (read_error || (!shared && wt_read_error)) && err_r == 0)
                err_r <= 8'd5;

            // ---- 收尾 ----
            if (all_done) begin
                active <= 1'b0;
                done_r <= 1'b1;
            end
        end
    end

    // 参数合法性(仅仿真期提示,综合期会被忽略)
    // synthesis translate_off
    initial begin
        if (C > 32 || (32 % C) != 0)
            $display("[tpu_dma] ERROR: C=%0d 必须 <=32 且整除 32", C);
        if (P > 32 || (32 % P) != 0)
            $display("[tpu_dma] ERROR: P=%0d 必须 <=32 且整除 32", P);
        if (WDEPTH != (1 << KW))
            $display("[tpu_dma] ERROR: WDEPTH=%0d 必须是 2 的幂（w_addr 用移位生成）", WDEPTH);
    end
    // synthesis translate_on

endmodule
