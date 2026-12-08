// ============================================================================
// ooo_frontend  --  双路取指,零气泡 BTB 预测 + RAS。
//
//  F0 :取指 PC 寄存器。每拍请求一个 64 位对齐的取指包(2 条指令);BTB(两个 bank:
//       偶数字 / 奇数字)和 RAS 用同一个 PC 查表,并在同一拍选出下一 PC,
//       所以预测正确的跳转分支没有气泡。
//  F1 :本取指包的 TAGE 方向预测(ooo_tage)就绪。
//  R  :指令存储器按序返回(延迟任意),返回数据打拍。epoch 过期的返回被丢弃。
//  R2 :打拍后的取指包写入 IBUF。对条件分支,用 TAGE 方向和译码出的目标替换
//       BTB 的快速猜测;若下一取指 PC 因此改变,就重定向前端(更年轻的请求通过
//       epoch 加一作废,产生 2 拍气泡,通常被 IBUF 掩盖)。
//  IBUF:16 项指令队列,每拍 2 写 / 2 读。
//
//  BTB 和 TAGE 在提交时训练(按序,错误路径上的指令永远不会参与训练)。
//  推测态路径历史在 F0 用快速预测更新,在 R2 覆盖预测时和后端重定向时修复
//  (修复用的是发出重定向的那条指令所在取指包的历史快照)。
// ============================================================================
`include "ooo_defs.vh"
module ooo_frontend #(
    parameter [31:0] RESET_PC  = 32'h4000_0000,
    parameter integer BTB_IB   = 6,           // 每个 bank 的索引位数(每 bank 64 项)
    parameter integer BTB_TB   = 10           // 部分标签位数
) (
    input  wire        clk,
    input  wire        resetn,
    // 重定向(核心已排好优先级)
    input  wire        redirect_valid,
    input  wire [31:0] redirect_pc,
    input  wire        ras_fix_valid,         // 随重定向恢复 RAS 指针
    input  wire [2:0]  ras_fix_ptr,
    input  wire        ras_fix_push,          // 发出重定向的指令是一次调用
    input  wire [31:0] ras_fix_push_addr,
    input  wire        hf_valid,              // 随重定向修复路径历史
    input  wire [5:0]  hf_id,                 //   发出重定向的指令所在取指包编号
    input  wire        hf_taken,              //   它是跳转的(移入它的历史位)
    input  wire        hf_hb,                 //   它的历史位
    // 指令存储器(64 位,按序返回)
    output wire        ireq_valid,
    output wire [31:0] ireq_addr,
    input  wire        ireq_ready,
    input  wire        irsp_valid,
    input  wire [63:0] irsp_data,
    input  wire        irsp_error,
    // 指令缓冲队头(两项)
    output wire [1:0]  ib_cnt,                // 可见的项数 0、1、2(饱和)
    output wire [31:0] ib0_inst, ib1_inst,
    output wire [31:0] ib0_pc,   ib1_pc,
    output wire        ib0_ptaken, ib1_ptaken,
    output wire [31:0] ib0_pnext, ib1_pnext,
    output wire        ib0_hit,  ib1_hit,
    output wire [1:0]  ib0_cnt,  ib1_cnt,
    output wire [2:0]  ib0_rasp, ib1_rasp,
    output wire        ib0_err,  ib1_err,
    output wire [7:0]  ib0_pd,   ib1_pd,      // 预译码分类位(见 ooo_predecode)
    output wire [5:0]  ib0_pid,  ib1_pid,     // 取指包编号(历史快照)
    input  wire [1:0]  ib_pop,                // 本拍取走的项数
    // 来自提交的 BTB 训练
    input  wire        upd_valid,
    input  wire [31:0] upd_pc,
    input  wire        upd_taken,
    input  wire [31:0] upd_target,
    input  wire [1:0]  upd_type,
    input  wire        upd_call,
    input  wire        upd_hit,
    input  wire [1:0]  upd_cnt,
    // 来自提交的 TAGE 训练(条件分支)
    input  wire        tu0_v,
    input  wire [31:0] tu0_pc,
    input  wire        tu0_t,
    input  wire [5:0]  tu0_id,
    input  wire        tu1_v,
    input  wire [31:0] tu1_pc,
    input  wire        tu1_t,
    input  wire [5:0]  tu1_id
);
    localparam integer NB = (1 << BTB_IB);

    // ------------------------------------------------------------------ BTB
    reg [NB-1:0]     b0_v, b1_v;
    reg [BTB_TB-1:0] b0_tag [0:NB-1];
    reg [BTB_TB-1:0] b1_tag [0:NB-1];
    reg [29:0]       b0_tgt [0:NB-1];
    reg [29:0]       b1_tgt [0:NB-1];
    reg [1:0]        b0_typ [0:NB-1];
    reg [1:0]        b1_typ [0:NB-1];
    reg              b0_call[0:NB-1];
    reg              b1_call[0:NB-1];
    reg [1:0]        b0_cnt [0:NB-1];
    reg [1:0]        b1_cnt [0:NB-1];

    // ------------------------------------------------------------------ RAS 返回地址栈
    reg [29:0] ras [0:7];
    reg [2:0]  ras_ptr;                        // 指向下一个空闲槽
    wire [29:0] ras_top = ras[ras_ptr - 3'd1];

    // ------------------------------------------------------------------ F0
    reg  [31:0] f_pc;
    reg  [2:0]  epoch;
    wire [BTB_IB-1:0] fidx = f_pc[3 +: BTB_IB];
    wire [BTB_TB-1:0] ftag = f_pc[3+BTB_IB +: BTB_TB];
    wire slot0_act = !f_pc[2];

    wire h0 = slot0_act && b0_v[fidx] && (b0_tag[fidx] == ftag);
    wire h1 = b1_v[fidx] && (b1_tag[fidx] == ftag);
    wire [1:0] ty0 = b0_typ[fidx], ty1 = b1_typ[fidx];
    wire [1:0] c0 = b0_cnt[fidx],  c1 = b1_cnt[fidx];
    wire t0 = h0 && (ty0 != `BT_COND || c0[1]);
    wire t1 = h1 && (ty1 != `BT_COND || c1[1]);
    wire [31:0] tg0 = (ty0 == `BT_RET) ? {ras_top, 2'b00} : {b0_tgt[fidx], 2'b00};
    wire [31:0] tg1 = (ty1 == `BT_RET) ? {ras_top, 2'b00} : {b1_tgt[fidx], 2'b00};
    wire [31:0] seq_pc = {f_pc[31:3] + 29'd1, 3'b000};
    wire [31:0] next_pc = t0 ? tg0 : (t1 ? tg1 : seq_pc);
    // 预测跳转的那个槽的 RAS 动作
    wire act_call = t0 ? b0_call[fidx] : (t1 ? b1_call[fidx] : 1'b0);
    wire act_ret  = t0 ? (ty0 == `BT_RET) : (t1 ? (ty1 == `BT_RET) : 1'b0);
    wire [31:0] call_ret_addr = t0 ? {f_pc[31:3], 3'b100} : seq_pc;

    // ------------------------------------------------------------------ 在途元数据 FIFO(4 项)
    reg  [2:0]  inflight;                      // 在途请求数
    reg  [1:0]  mq_wp, mq_rp;
    reg  [28:0] mq_pc   [0:3];
    reg         mq_s0   [0:3];                 // 槽 0 有效
    reg         mq_s1   [0:3];                 // 槽 1 有效
    reg  [2:0]  mq_ep   [0:3];
    reg         mq_t0   [0:3], mq_t1[0:3];
    reg  [31:0] mq_tg0  [0:3], mq_tg1[0:3];
    reg         mq_h0   [0:3], mq_h1[0:3];
    reg  [1:0]  mq_c0   [0:3], mq_c1[0:3];
    reg  [2:0]  mq_rp_s [0:3];
    reg  [63:0] mq_hist [0:3];                 // 本取指包之前的路径历史
    // 每个在途取指包的 TAGE 结果(请求后一拍写入)
    reg         tq_d0   [0:3], tq_d1[0:3];

    // ------------------------------------------------------------------ IBUF(16 项)
    reg  [31:0] q_inst  [0:15];
    reg  [29:0] q_pc    [0:15];
    reg         q_pt    [0:15];
    reg  [29:0] q_pn    [0:15];
    reg         q_hit   [0:15];
    reg  [1:0]  q_cnt   [0:15];
    reg  [2:0]  q_rasp  [0:15];
    reg         q_err   [0:15];
    reg  [7:0]  q_pd    [0:15];
    reg  [5:0]  q_pid   [0:15];
    reg  [3:0]  q_head, q_tail;
    reg  [4:0]  q_count;

    // 缓冲区能装下全部在途请求加上这个取指包时才发请求
    reg         rr_v;                          // R 寄存器里有一个取指包
    wire room = ({1'b0, q_count} + {2'b0, inflight, 1'b0} + {4'b0, rr_v, 1'b0} + 6'd2 <= 6'd16) &&
                (inflight < 3'd3);
    assign ireq_valid = resetn && room && !redirect_valid;
    assign ireq_addr  = {f_pc[31:3], 3'b000};
    wire req_fire = ireq_valid && ireq_ready;
    // 和 req_fire 相同但不含(晚到的)重定向项;用在重定向已有优先权的地方,
    // 或写入数据但不推进指针的地方
    wire req_go   = room && ireq_ready;

    // ------------------------------------------------------------------ 路径历史 / TAGE
    reg  [63:0] ghist;                         // 推测态路径历史
    reg         p_v;                           // F1:上一拍发出过一次查表
    reg  [1:0]  p_idx;                         //     对应这个元数据 FIFO 槽
    reg  [5:0]  pkt_id;                        // 下一个被接收的取指包的编号
    wire        tg_d0, tg_d1;
    wire [63:0] fx_hist;
    // pc 处跳转的控制转移指令的历史位
    function hbit; input [31:2] pc; hbit = pc[2] ^ pc[3] ^ pc[5]; endfunction

    // ------------------------------------------------------------------ R 级(返回寄存器)
    reg  [63:0] rr_data;
    reg         rr_err;
    reg  [1:0]  rr_idx;                        // 取指包所在的元数据 FIFO 槽
    reg  [2:0]  rr_ep;
    reg         rr_c0, rr_c1;                  // 该槽是条件分支
    reg  [31:0] rr_bt0, rr_bt1;                // 分支目标(pc + B 型立即数)
    reg         rr_eq0, rr_eq1;                // 译码出的目标 == BTB 目标
    reg         rr_cl0, rr_cl1, rr_rt0, rr_rt1;  // 该槽是调用 / 返回(覆盖预测时的 RAS 动作)
    function lnk; input [4:0] r; lnk = (r == 5'd1) || (r == 5'd5); endfunction
    function iscall; input [31:0] in;
        iscall = (in[6:0] == 7'b1101111 || (in[6:0] == 7'b1100111 && in[14:12] == 3'd0)) && lnk(in[11:7]);
    endfunction
    function isret; input [31:0] in;
        isret = in[6:0] == 7'b1100111 && in[14:12] == 3'd0 && lnk(in[19:15]) && in[11:7] == 5'd0 &&
                in[31:20] == 12'd0;
    endfunction
    function isbr; input [31:0] in; isbr = (in[6:0] == 7'b1100011); endfunction
    function [31:0] bimm; input [31:0] in; bimm = {{20{in[31]}}, in[7], in[30:25], in[11:8], 1'b0}; endfunction
    wire [31:0] cpc0 = {mq_pc[mq_rp], 3'b000};
    wire [31:0] cbt0 = cpc0 + bimm(irsp_data[31:0]);
    wire [31:0] cbt1 = {mq_pc[mq_rp], 3'b100} + bimm(irsp_data[63:32]);

    // ------------------------------------------------------------------ R2:最终预测
    wire [28:0] r_pc = mq_pc[rr_idx];
    wire [31:0] rpc0 = {r_pc, 3'b000};
    wire [31:0] rpc1 = {r_pc, 3'b100};
    wire [31:0] rseq = {r_pc + 29'd1, 3'b000};
    wire        r_s0  = mq_s0[rr_idx];
    wire        f_t0  = mq_t0[rr_idx];                     // 快速(BTB)判断
    wire        f_t1  = !f_t0 && mq_t1[rr_idx];
    // (凡是用 r_ok 的地方,同拍的后端重定向优先:它复位 IBUF 指针,
    //  并在 PC / 历史 / RAS 选择器里胜出)
    wire        r_ok  = rr_v && (rr_ep == epoch);
    wire        d0 = rr_c0 ? tq_d0[rr_idx] : f_t0;
    wire        d1 = rr_c1 ? tq_d1[rr_idx] : mq_t1[rr_idx];
    wire        fin0 = r_s0 && d0;
    wire        fin1 = !fin0 && d1;
    wire [31:0] tgt0 = rr_c0 ? rr_bt0 : mq_tg0[rr_idx];
    wire [31:0] tgt1 = rr_c1 ? rr_bt1 : mq_tg1[rr_idx];
    wire        ovr = r_ok && ((fin0 != f_t0) || (fin1 != f_t1) ||
                               (fin0 && rr_c0 && !rr_eq0) || (fin1 && rr_c1 && !rr_eq1));
    wire [31:0] ovr_pc = fin0 ? tgt0 : (fin1 ? tgt1 : rseq);
    wire [63:0] r_hist = mq_hist[rr_idx];
    wire [63:0] ovr_hist = (fin0 || fin1) ? {r_hist[62:0], fin0 ? hbit(rpc0[31:2]) : hbit(rpc1[31:2])} : r_hist;
    // 最终跳转槽的 RAS 动作(只有非条件分支槽会调用 / 返回)
    wire        o_call = fin0 ? rr_cl0 : (fin1 ? rr_cl1 : 1'b0);
    wire        o_ret  = fin0 ? rr_rt0 : (fin1 ? rr_rt1 : 1'b0);
    wire [2:0]  o_rp   = mq_rp_s[rr_idx];
    wire [31:0] o_raddr = fin0 ? rpc1 : rseq;
    wire w0 = r_ok && r_s0;
    wire w1 = r_ok && !fin0;

    // 队头输出。读指针做了复制(q_head 原来要驱动约 560 个负载):
    // A 组拷贝选译码关键字段,B 组拷贝选其余字段;
    // n 组拷贝存 q_head + 1,槽 1 就不需要加法器。
    (* syn_preserve = 1, syn_keep = 1 *) reg [3:0] q_hA, q_hB, q_nA, q_nB;
    assign ib_cnt     = (q_count >= 5'd2) ? 2'd2 : q_count[1:0];
    assign ib0_inst   = q_inst[q_hA];    assign ib1_inst  = q_inst[q_nA];
    assign ib0_err    = q_err[q_hA];     assign ib1_err   = q_err[q_nA];
    assign ib0_pd     = q_pd[q_hA];      assign ib1_pd    = q_pd[q_nA];
    assign ib0_pc     = {q_pc[q_hB], 2'b00}; assign ib1_pc = {q_pc[q_nB], 2'b00};
    assign ib0_ptaken = q_pt[q_hB];      assign ib1_ptaken = q_pt[q_nB];
    assign ib0_pnext  = {q_pn[q_hB], 2'b00}; assign ib1_pnext = {q_pn[q_nB], 2'b00};
    assign ib0_hit    = q_hit[q_hB];     assign ib1_hit   = q_hit[q_nB];
    assign ib0_cnt    = q_cnt[q_hB];     assign ib1_cnt   = q_cnt[q_nB];
    assign ib0_rasp   = q_rasp[q_hB];    assign ib1_rasp  = q_rasp[q_nB];
    assign ib0_pid    = q_pid[q_hB];     assign ib1_pid   = q_pid[q_nB];
    always @(posedge clk) begin
        if (!resetn || redirect_valid) begin
            q_hA <= 4'd0; q_hB <= 4'd0; q_nA <= 4'd1; q_nB <= 4'd1;
        end else begin
            q_hA <= q_hA + {2'd0, ib_pop}; q_hB <= q_hB + {2'd0, ib_pop};
            q_nA <= q_nA + {2'd0, ib_pop}; q_nB <= q_nB + {2'd0, ib_pop};
        end
    end
    wire [7:0] pd_lo, pd_hi;
    ooo_predecode u_pd0 (.inst(rr_data[31:0]),  .pd(pd_lo));
    ooo_predecode u_pd1 (.inst(rr_data[63:32]), .pd(pd_hi));

    ooo_tage u_tage (
        .clk(clk), .resetn(resetn),
        .lk_pc(f_pc[31:3]), .lk_hist(ghist), .pr_d0(tg_d0), .pr_d1(tg_d1),
        .sn_we(r_ok), .sn_id(pkt_id), .sn_hist(r_hist), .fx_id(hf_id), .fx_hist(fx_hist),
        .up0_v(tu0_v), .up0_pc(tu0_pc[31:2]), .up0_t(tu0_t), .up0_id(tu0_id),
        .up1_v(tu1_v), .up1_pc(tu1_pc[31:2]), .up1_t(tu1_t), .up1_id(tu1_id));

    // ------------------------------------------------------------------ 时序逻辑
    integer i;
    wire [3:0] wp0 = q_tail;
    wire [3:0] wp1 = q_tail + (w0 ? 4'd1 : 4'd0);
    always @(posedge clk) begin
        // ---- IBUF 数据写入(不需要复位)
        if (w0) begin
            q_inst[wp0] <= rr_data[31:0];    q_pc[wp0] <= rpc0[31:2];
            q_pt[wp0]   <= fin0;
            q_pn[wp0]   <= fin0 ? tgt0[31:2] : rpc1[31:2];
            q_hit[wp0]  <= mq_h0[rr_idx];    q_cnt[wp0] <= mq_c0[rr_idx];
            q_rasp[wp0] <= o_rp;             q_err[wp0] <= rr_err;   q_pd[wp0] <= pd_lo;
            q_pid[wp0]  <= pkt_id;
        end
        if (w1) begin
            q_inst[wp1] <= rr_data[63:32];   q_pc[wp1] <= rpc1[31:2];
            q_pt[wp1]   <= fin1;
            q_pn[wp1]   <= fin1 ? tgt1[31:2] : rseq[31:2];
            q_hit[wp1]  <= mq_h1[rr_idx];    q_cnt[wp1] <= mq_c1[rr_idx];
            q_rasp[wp1] <= o_rp;             q_err[wp1] <= rr_err;   q_pd[wp1] <= pd_hi;
            q_pid[wp1]  <= pkt_id;
        end
        // ---- R 寄存器(数据部分)
        if (irsp_valid) begin
            rr_data <= irsp_data; rr_err <= irsp_error; rr_idx <= mq_rp; rr_ep <= mq_ep[mq_rp];
            rr_c0 <= mq_s0[mq_rp] && !irsp_error && isbr(irsp_data[31:0]);
            rr_c1 <= !irsp_error && isbr(irsp_data[63:32]);
            rr_bt0 <= cbt0; rr_bt1 <= cbt1;
            rr_cl0 <= iscall(irsp_data[31:0]);  rr_cl1 <= iscall(irsp_data[63:32]);
            rr_rt0 <= isret(irsp_data[31:0]);   rr_rt1 <= isret(irsp_data[63:32]);
            rr_eq0 <= (cbt0[31:2] == mq_tg0[mq_rp][31:2]);
            rr_eq1 <= (cbt1[31:2] == mq_tg1[mq_rp][31:2]);
        end
        // ---- 上一拍请求的取指包的 TAGE 结果
        if (p_v) begin tq_d0[p_idx] <= tg_d0; tq_d1[p_idx] <= tg_d1; end
        p_idx <= mq_wp;
        // ---- 元数据 FIFO 写入(只写数据;指针在 req_fire 时前进)
        if (req_go) begin
            mq_pc[mq_wp] <= f_pc[31:3];
            mq_s0[mq_wp] <= slot0_act;
            mq_s1[mq_wp] <= !t0;
            mq_ep[mq_wp] <= epoch;
            mq_t0[mq_wp] <= t0;  mq_t1[mq_wp] <= t1;
            mq_tg0[mq_wp] <= tg0; mq_tg1[mq_wp] <= tg1;
            mq_h0[mq_wp] <= h0;  mq_h1[mq_wp] <= h1;
            mq_c0[mq_wp] <= c0;  mq_c1[mq_wp] <= c1;
            mq_rp_s[mq_wp] <= ras_ptr;
            mq_hist[mq_wp] <= ghist;
        end
        // ---- RAS 数据
        if (redirect_valid) begin
            if (ras_fix_valid && ras_fix_push) ras[ras_fix_ptr] <= ras_fix_push_addr[31:2];
        end else if (ovr) begin
            if (o_call) ras[o_rp] <= o_raddr[31:2];
        end else if (req_go && act_call) begin
            ras[ras_ptr] <= call_ret_addr[31:2];
        end
        // ---- BTB 训练(单写口,按 pc[2] 选 bank)
        if (upd_valid && (upd_taken || (upd_hit && upd_type == `BT_COND))) begin
            if (!upd_pc[2]) begin
                b0_tag[upd_pc[3 +: BTB_IB]] <= upd_pc[3+BTB_IB +: BTB_TB];
                b0_tgt[upd_pc[3 +: BTB_IB]] <= upd_target[31:2];
                b0_typ[upd_pc[3 +: BTB_IB]] <= upd_type;
                b0_call[upd_pc[3 +: BTB_IB]] <= upd_call;
                b0_cnt[upd_pc[3 +: BTB_IB]] <= btb_newcnt(upd_hit, upd_cnt, upd_taken);
            end else begin
                b1_tag[upd_pc[3 +: BTB_IB]] <= upd_pc[3+BTB_IB +: BTB_TB];
                b1_tgt[upd_pc[3 +: BTB_IB]] <= upd_target[31:2];
                b1_typ[upd_pc[3 +: BTB_IB]] <= upd_type;
                b1_call[upd_pc[3 +: BTB_IB]] <= upd_call;
                b1_cnt[upd_pc[3 +: BTB_IB]] <= btb_newcnt(upd_hit, upd_cnt, upd_taken);
            end
        end

        if (!resetn) begin
            f_pc <= RESET_PC; epoch <= 3'd0; inflight <= 3'd0; mq_wp <= 2'd0; mq_rp <= 2'd0;
            q_head <= 4'd0; q_tail <= 4'd0; q_count <= 5'd0; ras_ptr <= 3'd0;
            ghist <= 64'd0; p_v <= 1'b0; pkt_id <= 6'd0; rr_v <= 1'b0;
            b0_v <= {NB{1'b0}}; b1_v <= {NB{1'b0}};
        end else begin
            // 在途请求计数
            if (req_fire) mq_wp <= mq_wp + 2'd1;
            if (irsp_valid) mq_rp <= mq_rp + 2'd1;
            inflight <= inflight + (req_fire ? 3'd1 : 3'd0) - (irsp_valid ? 3'd1 : 3'd0);
            rr_v   <= irsp_valid && (mq_ep[mq_rp] == epoch) && !redirect_valid && !ovr;
            p_v    <= req_fire;
            if (r_ok) pkt_id <= pkt_id + 6'd1;
            // PC / epoch / RAS 指针 / 路径历史
            if (redirect_valid) begin
                f_pc  <= redirect_pc;
                epoch <= epoch + 3'd1;
                if (ras_fix_valid) ras_ptr <= ras_fix_ptr + (ras_fix_push ? 3'd1 : 3'd0);
                if (hf_valid) ghist <= hf_taken ? {fx_hist[62:0], hf_hb} : fx_hist;
            end else if (ovr) begin
                f_pc  <= ovr_pc;
                epoch <= epoch + 3'd1;
                ras_ptr <= o_rp + (o_call ? 3'd1 : 3'd0) - (o_ret ? 3'd1 : 3'd0);
                ghist <= ovr_hist;
            end else if (req_go) begin
                f_pc <= next_pc;
                if (act_call) ras_ptr <= ras_ptr + 3'd1;
                else if (act_ret) ras_ptr <= ras_ptr - 3'd1;
                if (t0 || t1) ghist <= {ghist[62:0], f_pc[3] ^ f_pc[5] ^ !t0};
            end
            // IBUF 指针
            if (redirect_valid) begin
                q_head <= 4'd0; q_tail <= 4'd0; q_count <= 5'd0;
            end else begin
                q_tail  <= q_tail + {3'd0, w0} + {3'd0, w1};
                q_head  <= q_head + {2'd0, ib_pop};
                q_count <= q_count + {4'd0, w0} + {4'd0, w1} - {3'd0, ib_pop};
            end
            // BTB 有效位
            if (upd_valid && (upd_taken || (upd_hit && upd_type == `BT_COND))) begin
                if (!upd_pc[2]) b0_v[upd_pc[3 +: BTB_IB]] <= 1'b1;
                else            b1_v[upd_pc[3 +: BTB_IB]] <= 1'b1;
            end
        end
    end

    function [1:0] btb_newcnt;
        input hit; input [1:0] c; input taken;
        begin
            if (!hit) btb_newcnt = 2'b10;
            else if (taken) btb_newcnt = (c == 2'b11) ? 2'b11 : c + 2'd1;
            else btb_newcnt = (c == 2'b00) ? 2'b00 : c - 2'd1;
        end
    endfunction
endmodule

// ----------------------------------------------------------------------------
// ooo_predecode -- 指令进入 IBUF 时就算好分类位,
// 使重命名级的派发判断不必等完整译码器。
//  [0] exc(非法指令 / 非法 CSR / ecall / ebreak)  [1] 串行化  [2] 控制转移  [3] 访存
//  [4] 乘法  [5] CSR  [6] 不发射(异常或非 CSR 系统指令)  [7] 普通 ALU
// ----------------------------------------------------------------------------
module ooo_predecode (input wire [31:0] inst, output wire [7:0] pd);
    wire [4:0] rs1, rs2, rd; wire use1, use2, wen, s1pc, s2imm, br, jal, jalr, call, ret;
    wire mul, ld, st, uns, csri, ill; wire [3:0] aop; wire [31:0] imm; wire [1:0] mop, msz, csrop;
    wire [2:0] sys;
    ooo_decode u_d (.inst(inst), .rs1(rs1), .rs2(rs2), .rd(rd), .use1(use1), .use2(use2), .wen(wen),
        .alu_op(aop), .src1_pc(s1pc), .src2_imm(s2imm), .imm(imm), .is_br(br), .is_jal(jal),
        .is_jalr(jalr), .is_call(call), .is_ret(ret), .is_mul(mul), .mul_op(mop), .is_load(ld),
        .is_store(st), .mem_size(msz), .mem_unsigned(uns), .sys_op(sys), .csr_op(csrop),
        .csr_imm(csri), .illegal(ill));
    reg csrbad;
    wire wi = (csrop == 2'd1) || (inst[19:15] != 5'd0);
    always @* begin
        case (inst[31:20])
        12'h300, 12'h301, 12'h304, 12'h305, 12'h310, 12'h340, 12'h341, 12'h342, 12'h343, 12'h344:
            csrbad = 1'b0;
        12'hf11, 12'hf12, 12'hf13, 12'hf14, 12'hf15: csrbad = wi;
        default: csrbad = 1'b1;
        endcase
    end
    wire exc = ill || (sys == `SYS_CSR && csrbad) || sys == `SYS_ECALL || sys == `SYS_EBREAK;
    wire ctrl = !exc && (br || jal || jalr);
    wire mem  = !exc && (ld || st);
    wire isml = !exc && mul;
    wire csr  = !exc && sys == `SYS_CSR;
    wire none = exc || (sys != `SYS_NONE && sys != `SYS_CSR);
    wire alu  = !none && !ctrl && !mem && !isml && !csr;
    assign pd = {alu, none, csr, isml, mem, ctrl, !exc && sys != `SYS_NONE, exc};
endmodule
