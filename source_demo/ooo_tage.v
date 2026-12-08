// ============================================================================
// ooo_tage  --  TAGE 条件分支方向预测器(覆盖 BTB 的快速预测)。
//
//  组织(每个取指包两个指令槽):
//    * 基础预测器 : 2 个 bank(槽 0 / 槽 1)x 1024 项 x 2 位计数器
//    * 带标签表   : 4 张表 x 2 个 bank x 512 项
//                   每项 = {有效, 标签[8:0], 计数器[2:0], 有用位 u[1:0]}
//                   历史长度依次为 4 / 10 / 24 / 64 位
//    * 全局历史   : 64 位「路径」历史,每次发生跳转的控制转移移入 1 位
//                   (分支 pc[2]^pc[3]^pc[5])。只记跳转的历史对同一取指包的两个槽
//                   是一样的,所以每个取指包查一次表就能同时服务两个槽。
//
//  时序:
//    F0(第 n 拍)  :用 {pc, 历史} 算索引 / 标签哈希 -> 块 RAM 端口 A
//    F1(第 n+1 拍):比较标签、选出提供者 -> d0 / d1(由前端打拍)。
//                   与 BTB 快速预测不一致时,前端以 TAGE 为准。
//  更新(块 RAM 端口 B),按程序顺序来自提交:
//    U0 :从更新 FIFO 取出一项,读取该取指包的历史快照,算哈希,读所有表
//    U1 :把表数据打拍(缩短块 RAM 输出路径)
//    U2 :算出提供者 / 备选 / 分配,写回
//    每三拍更新一次;8 项 FIFO 吸收突发(FIFO 满时丢弃这次更新:
//    只影响预测准确率,不影响正确性)。
//
//  历史快照:每个进入指令缓冲的取指包分配一个 6 位编号,预测时用的历史存在
//  一张 64 项的表里。指令带着这个编号,所以重定向(分支预测错、译码修正)
//  和提交时的更新都能找回当时的历史。
//
//  这里的一切都不影响体系结构正确性:历史错了或更新丢了,只会影响预测质量。
// ============================================================================
module ooo_tage (
    input  wire        clk,
    input  wire        resetn,
    // ---- 查表(F0):取指包 PC 和它之前的推测态历史
    input  wire [31:3] lk_pc,
    input  wire [63:0] lk_hist,
    // ---- 预测结果(F1,由块 RAM 输出组合得出)
    output wire        pr_d0,          // 槽 0 预测跳转
    output wire        pr_d1,          // 槽 1 预测跳转
    // ---- 历史快照表
    input  wire        sn_we,
    input  wire [5:0]  sn_id,
    input  wire [63:0] sn_hist,
    input  wire [5:0]  fx_id,          // 重定向用的异步读
    output wire [63:0] fx_hist,
    // ---- 来自提交的训练(每拍最多两条分支)
    input  wire        up0_v,
    input  wire [31:2] up0_pc,
    input  wire        up0_t,
    input  wire [5:0]  up0_id,
    input  wire        up1_v,
    input  wire [31:2] up1_pc,
    input  wire        up1_t,
    input  wire [5:0]  up1_id
);
    localparam integer NT = 4;                 // 带标签表的张数
    localparam integer IB = 9;                 // 索引位数(每 bank 512 项)
    localparam integer TB = 9;                 // 标签位数
    localparam integer EW = 1 + TB + 3 + 2;    // 表项宽度
    localparam integer BB = 10;                // 基础表索引位数

    // ------------------------------------------------------------ 历史快照
    (* syn_ramstyle = "select_ram" *) reg [63:0] snap [0:63];
`ifdef OOO_SIM
    integer si;
    initial for (si = 0; si < 64; si = si + 1) snap[si] = 64'd0;
`endif
    always @(posedge clk) if (sn_we) snap[sn_id] <= sn_hist;
    assign fx_hist = snap[fx_id];

    // ------------------------------------------------------------ 哈希
    // index_k = pc[11:3] ^ pc[20:12] ^ fold(hist[L_k-1:0], 9)
    // tag_k   = pc[11:3] ^ fold(hist, 9) ^ (fold(hist, 8) << 1)
    function [8:0] f9;                         // 把低 L 位折叠成 9 位
        input [63:0] h; input [6:0] L;
        integer i;
        begin
            f9 = 9'd0;
            for (i = 0; i < 64; i = i + 1) if (i < L) f9[i % 9] = f9[i % 9] ^ h[i];
        end
    endfunction
    function [7:0] f8;
        input [63:0] h; input [6:0] L;
        integer i;
        begin
            f8 = 8'd0;
            for (i = 0; i < 64; i = i + 1) if (i < L) f8[i % 8] = f8[i % 8] ^ h[i];
        end
    endfunction
    function [6:0] hlen;
        input integer k;
        begin
            case (k) 0: hlen = 4; 1: hlen = 10; 2: hlen = 24; default: hlen = 64; endcase
        end
    endfunction
    function [IB-1:0] hidx;
        input [31:3] pc; input [63:0] h; input integer k;
        begin hidx = pc[11:3] ^ pc[20:12] ^ f9(h, hlen(k)); end
    endfunction
    function [TB-1:0] htag;
        input [31:3] pc; input [63:0] h; input integer k;
        begin htag = pc[11:3] ^ f9(h, hlen(k)) ^ {f8(h, hlen(k)), 1'b0}; end
    endfunction

    // ------------------------------------------------------------ 更新 FIFO
    reg  [36:0] uq [0:7];                       // {id, t, pc[31:2]}
    reg  [2:0]  uq_wp, uq_rp;
    reg  [3:0]  uq_n;
    reg         ub_v;                           // U1 级忙(RAM 读在途)
    reg         uc_v;                           // U2 级忙(写回)
    wire        u_pop = (uq_n != 4'd0) && !ub_v && !uc_v;
    wire [36:0] uh = uq[uq_rp];
    wire [31:2] u_pc = uh[29:0];
    wire        u_t  = uh[30];
    wire [5:0]  u_id = uh[36:31];
    wire [63:0] u_hist = snap[u_id];
    // FIFO 满时丢弃更新(只影响准确率)
    wire        acc0 = up0_v && (uq_n < 4'd8);
    wire        acc1 = up1_v && ({1'b0, uq_n} + {4'd0, acc0} < 5'd8);
    always @(posedge clk) begin
        if (acc0) uq[uq_wp] <= {up0_id, up0_t, up0_pc};
        if (acc1) uq[acc0 ? uq_wp + 3'd1 : uq_wp] <= {up1_id, up1_t, up1_pc};
        if (!resetn) begin
            uq_wp <= 3'd0; uq_rp <= 3'd0; uq_n <= 4'd0;
        end else begin
            uq_wp <= uq_wp + {2'd0, acc0} + {2'd0, acc1};
            uq_rp <= uq_rp + {2'd0, u_pop};
            uq_n  <= uq_n + {3'd0, acc0} + {3'd0, acc1} - {3'd0, u_pop};
        end
    end

    // ------------------------------------------------------------ 预测表
    reg  [TB-1:0] la_tag [0:NT-1];              // 查表标签,打拍给 F1 用
    reg  [TB-1:0] ub_tag [0:NT-1];
    reg  [IB-1:0] ub_idx [0:NT-1];
    reg  [BB-1:0] ub_bidx;
    reg           ub_bank, ub_t;
    reg  [EW-1:0] uc_e [0:NT-1];                // U2:打拍后的表数据(已选 bank)
    reg  [1:0]    uc_b;
    wire [EW-1:0] ea0 [0:NT-1];                 // 端口 A 数据,bank 0 / bank 1
    wire [EW-1:0] ea1 [0:NT-1];
    wire [EW-1:0] eb0 [0:NT-1];                 // 端口 B 数据
    wire [EW-1:0] eb1 [0:NT-1];
    reg  [EW-1:0] wdat [0:NT-1];
    reg  [NT-1:0] wen;
    wire [1:0]    ba0, ba1, bb0, bb1;
    reg  [1:0]    bwdat;
    reg           bwen;

    genvar g;
    generate for (g = 0; g < NT; g = g + 1) begin : T
        wire [IB-1:0] ia = hidx(lk_pc, lk_hist, g);
        wire [IB-1:0] iu = hidx(u_pc[31:3], u_hist, g);
        always @(posedge clk) begin
            la_tag[g] <= htag(lk_pc, lk_hist, g);
            if (u_pop) begin
                ub_idx[g] <= iu;
                ub_tag[g] <= htag(u_pc[31:3], u_hist, g);
            end
        end
        ooo_tage_ram #(.AW(IB), .DW(EW)) u_b0 (.clk(clk),
            .a_addr(ia), .a_dout(ea0[g]),
            .b_addr(uc_v ? ub_idx[g] : iu), .b_we(wen[g] && !ub_bank), .b_din(wdat[g]), .b_dout(eb0[g]));
        ooo_tage_ram #(.AW(IB), .DW(EW)) u_b1 (.clk(clk),
            .a_addr(ia), .a_dout(ea1[g]),
            .b_addr(uc_v ? ub_idx[g] : iu), .b_we(wen[g] && ub_bank), .b_din(wdat[g]), .b_dout(eb1[g]));
        always @(posedge clk) if (ub_v) uc_e[g] <= ub_bank ? eb1[g] : eb0[g];
    end endgenerate
    ooo_tage_ram #(.AW(BB), .DW(2)) u_base0 (.clk(clk),
        .a_addr(lk_pc[12:3]), .a_dout(ba0),
        .b_addr(uc_v ? ub_bidx : u_pc[12:3]), .b_we(bwen && !ub_bank), .b_din(bwdat), .b_dout(bb0));
    ooo_tage_ram #(.AW(BB), .DW(2)) u_base1 (.clk(clk),
        .a_addr(lk_pc[12:3]), .a_dout(ba1),
        .b_addr(uc_v ? ub_bidx : u_pc[12:3]), .b_we(bwen && ub_bank), .b_din(bwdat), .b_dout(bb1));
    always @(posedge clk) if (ub_v) uc_b <= ub_bank ? bb1 : bb0;

    // 表项字段
    function        e_v;   input [EW-1:0] e; e_v   = e[EW-1];          endfunction
    function [TB-1:0] e_tag; input [EW-1:0] e; e_tag = e[EW-2 -: TB];   endfunction
    function [2:0]  e_ctr; input [EW-1:0] e; e_ctr = e[4:2];            endfunction
    function [1:0]  e_u;   input [EW-1:0] e; e_u   = e[1:0];            endfunction

    // ------------------------------------------------------------ F1 预测
    reg [NT-1:0] ha0, ha1;
    integer k;
    always @* for (k = 0; k < NT; k = k + 1) begin
        ha0[k] = e_v(ea0[k]) && (e_tag(ea0[k]) == la_tag[k]);
        ha1[k] = e_v(ea1[k]) && (e_tag(ea1[k]) == la_tag[k]);
    end
    function pick;                              // 命中的最长历史表,都不命中则用基础表
        input [NT-1:0] h; input [EW-1:0] e0, e1, e2, e3; input [1:0] b;
        begin
            if (h[3])      pick = e3[4];
            else if (h[2]) pick = e2[4];
            else if (h[1]) pick = e1[4];
            else if (h[0]) pick = e0[4];
            else           pick = b[1];
        end
    endfunction
    assign pr_d0 = pick(ha0, ea0[0], ea0[1], ea0[2], ea0[3], ba0);
    assign pr_d1 = pick(ha1, ea1[0], ea1[1], ea1[2], ea1[3], ba1);

    // ------------------------------------------------------------ U1 训练
    reg [15:0] lfsr;
    reg [EW-1:0] eb [0:NT-1];
    reg [NT-1:0] hb, prv, hb2, alt_oh, above, cand, c1, c2, aloc;
    reg [1:0]    bctr;
    reg [2:0]    pctr, actr;
    reg          has_p, has_a, pr, ap, mis;
    integer j;
    always @* begin
        for (j = 0; j < NT; j = j + 1) begin
            eb[j] = uc_e[j];
            hb[j] = e_v(eb[j]) && (e_tag(eb[j]) == ub_tag[j]);
        end
        bctr = uc_b;
        // 提供者 = 命中的最高表,备选 = 次高的命中表(独热码)
        prv    = {hb[3], hb[2] & ~hb[3], hb[1] & ~|hb[3:2], hb[0] & ~|hb[3:1]};
        hb2    = hb & ~prv;
        alt_oh = {hb2[3], hb2[2] & ~hb2[3], hb2[1] & ~|hb2[3:2], hb2[0] & ~|hb2[3:1]};
        has_p = |hb; has_a = |hb2;
        pctr = 3'd0; actr = 3'd0;
        for (j = 0; j < NT; j = j + 1) begin
            if (prv[j])    pctr = pctr | e_ctr(eb[j]);
            if (alt_oh[j]) actr = actr | e_ctr(eb[j]);
        end
        pr  = has_p ? pctr[2] : bctr[1];
        ap  = has_a ? actr[2] : bctr[1];
        mis = (pr != ub_t);
        // 提供者之上的表;u == 0 的才是分配候选
        above = {~hb[3], ~|hb[3:2], ~|hb[3:1], ~|hb[3:0]};
        for (j = 0; j < NT; j = j + 1) cand[j] = above[j] && (e_u(eb[j]) == 2'd0);
        c1 = cand & ~(cand - 4'd1);             // 最低的候选
        c2 = (cand & ~c1) & ~((cand & ~c1) - 4'd1);
        aloc = (c2 != 4'd0 && lfsr[1:0] == 2'd0) ? c2 : c1;
        // 写回
        wen = {NT{1'b0}}; bwen = 1'b0; bwdat = bctr;
        for (j = 0; j < NT; j = j + 1) begin
            wdat[j] = eb[j];
            if (uc_v && prv[j]) begin
                wen[j] = 1'b1;
                wdat[j][4:2] = ub_t ? ((e_ctr(eb[j]) == 3'd7) ? 3'd7 : e_ctr(eb[j]) + 3'd1)
                                    : ((e_ctr(eb[j]) == 3'd0) ? 3'd0 : e_ctr(eb[j]) - 3'd1);
                if (pr != ap)
                    wdat[j][1:0] = (pr == ub_t) ? ((e_u(eb[j]) == 2'd3) ? 2'd3 : e_u(eb[j]) + 2'd1)
                                                : ((e_u(eb[j]) == 2'd0) ? 2'd0 : e_u(eb[j]) - 2'd1);
            end
            if (uc_v && mis && !hb[3]) begin
                if (aloc[j]) begin
                    wen[j] = 1'b1;
                    wdat[j] = {1'b1, ub_tag[j], ub_t ? 3'd4 : 3'd3, 2'd0};
                end else if (cand == 4'd0 && above[j]) begin
                    wen[j] = 1'b1;
                    wdat[j][1:0] = (e_u(eb[j]) == 2'd0) ? 2'd0 : e_u(eb[j]) - 2'd1;
                end
            end
        end
        if (uc_v && !has_p) begin
            bwen = 1'b1;
            bwdat = ub_t ? ((bctr == 2'd3) ? 2'd3 : bctr + 2'd1)
                         : ((bctr == 2'd0) ? 2'd0 : bctr - 2'd1);
        end
    end
    always @(posedge clk) begin
        if (u_pop) begin
            ub_bank <= u_pc[2]; ub_t <= u_t; ub_bidx <= u_pc[12:3];
        end
        if (!resetn) begin
            ub_v <= 1'b0; uc_v <= 1'b0; lfsr <= 16'hACE1;
        end else begin
            ub_v <= u_pop; uc_v <= ub_v;
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        end
    end
endmodule

// ----------------------------------------------------------------------------
// ooo_tage_ram -- 真双端口块 RAM:端口 A 只读,端口 B 读写(先读后写)。
// 两个读都是同步的(1 拍延迟)。块 RAM 上电为 0,正好是预测器期望的
// 「无效项 / 弱不跳转」状态。
// 注意:模块端口表末尾的 syn_hier = "fixed" 综合属性保证 10 个 bank 不被合并
// (PDS 2025 合并后分支重定向暴增约 9 倍、CoreMark 掉到 636),不要删除。
// ----------------------------------------------------------------------------
module ooo_tage_ram #(
    parameter integer AW = 9,
    parameter integer DW = 15
) (
    input  wire          clk,
    input  wire [AW-1:0] a_addr,
    output reg  [DW-1:0] a_dout,
    input  wire [AW-1:0] b_addr,
    input  wire          b_we,
    input  wire [DW-1:0] b_din,
    output reg  [DW-1:0] b_dout
) /* synthesis syn_hier = "fixed" */;
    (* syn_ramstyle = "block_ram" *) reg [DW-1:0] mem [0:(1<<AW)-1];
`ifdef OOO_SIM
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = {DW{1'b0}};
`endif
    always @(posedge clk) a_dout <= mem[a_addr];
    always @(posedge clk) begin
        b_dout <= mem[b_addr];
        if (b_we) mem[b_addr] <= b_din;
    end
endmodule
