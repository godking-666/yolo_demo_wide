// ============================================================================
// ooo_iq  --  一条 ALU 流水的乱序发射队列。
//
//  * N 项,每拍最多插入 2 条、发射 1 条。
//  * 不捕获数据:队列项只存物理源寄存器标签 + 就绪位,发射后再从 PRF 读操作数。
//  * 用年龄矩阵选「最老的就绪项」(entry j 比 entry i 老时 older[i][j] = 1):
//    grant_i = req_i & ~|(req & older[i])。这样「选择 -> 唤醒」环路很短(没有比较器树)。
//  * 唤醒:4 路广播标签。标签 0/1 是两条 ALU 流水「本拍」选中的指令
//    (相关的 ALU 指令可以背靠背执行)。
// ============================================================================
module ooo_iq #(
    parameter integer N  = 8,
    parameter integer PW = 64
) (
    input  wire          clk,
    input  wire          resetn,
    input  wire          flush,
    // 插入口 0 / 1
    input  wire          i0_valid,
    input  wire [PW-1:0] i0_pay,
    input  wire [5:0]    i0_p1, i0_p2, i0_pdst,
    input  wire          i0_r1, i0_r2, i0_bc,
    input  wire          i1_valid,
    input  wire [PW-1:0] i1_pay,
    input  wire [5:0]    i1_p1, i1_p2, i1_pdst,
    input  wire          i1_r1, i1_r2, i1_bc,
    // 唤醒广播
    input  wire [3:0]    wk_v,
    input  wire [5:0]    wk_t0, wk_t1, wk_t2, wk_t3,
    // 发射
    output wire          s_valid,
    output reg  [PW-1:0] s_pay,           // 上一拍选中的指令的载荷(R 级)
    output reg  [5:0]    s_p1, s_p2, s_pdst,
    output reg           s_bc,            // 选中的指令现在广播它的 pdst
    output reg  [3:0]    count
);
    reg [N-1:0]  v, r1, r2, bc;
    reg [N-1:0]  older [0:N-1];
    reg [PW-1:0] pay [0:N-1];
    reg [5:0]    p1 [0:N-1];
    reg [5:0]    p2 [0:N-1];
    reg [5:0]    pd [0:N-1];

    // ---------------- 选择
    wire [N-1:0] req = v & r1 & r2;
    reg  [N-1:0] grant;
    integer i, j;
    always @* begin
        for (i = 0; i < N; i = i + 1)
            grant[i] = req[i] && !(|(req & older[i]));
    end
    assign s_valid = |req;
    always @* begin
        s_p1 = 6'd0; s_p2 = 6'd0; s_pdst = 6'd0; s_bc = 1'b0;
        for (i = 0; i < N; i = i + 1) if (grant[i]) begin
            s_p1 = s_p1 | p1[i]; s_p2 = s_p2 | p2[i];
            s_pdst = s_pdst | pd[i]; s_bc = s_bc | bc[i];
        end
    end
    // 宽载荷在下一拍才按打拍后的授权选择,所以选择逻辑只驱动标签。被授权的项在下一拍
    // 不会被改写:它的槽位在释放两拍后才会成为空闲槽(f0_oh/f1_oh)。
    (* syn_maxfan = 24 *) reg [N-1:0] gnt_r;
    always @(posedge clk) gnt_r <= grant;
    always @* begin
        s_pay = {PW{1'b0}};
        for (i = 0; i < N; i = i + 1) if (gnt_r[i]) s_pay = s_pay | pay[i];
    end

    // ---------------- 空闲槽位(前两个),打拍。
    // 由(有效 | 已插入)算出,不计本拍的发射,
    // 与重命名级的容量检查一致(那里也不计发射)。
    reg [N-1:0] f0_oh, f1_oh;
    reg [N-1:0] occ_n, nf0, nf1;
    reg found0, found1;
    always @* begin
        occ_n = v | ins0_oh | ins1_oh;
        nf0 = {N{1'b0}}; nf1 = {N{1'b0}}; found0 = 1'b0; found1 = 1'b0;
        for (i = 0; i < N; i = i + 1) begin
            if (!occ_n[i]) begin
                if (!found0) begin nf0[i] = 1'b1; found0 = 1'b1; end
                else if (!found1) begin nf1[i] = 1'b1; found1 = 1'b1; end
            end
        end
    end
    // 口 0 用第一个空闲槽;口 1 用下一个(口 0 空闲时用第一个)
    wire [N-1:0] ins0_oh = i0_valid ? f0_oh : {N{1'b0}};
    wire [N-1:0] ins1_oh = i1_valid ? (i0_valid ? f1_oh : f0_oh) : {N{1'b0}};

    // ---------------- 唤醒辅助逻辑
    function wk;
        input [5:0] t; input [3:0] wv;
        input [5:0] a, b, c, d;
        begin
            wk = (wv[0] && t == a) || (wv[1] && t == b) || (wv[2] && t == c) || (wv[3] && t == d);
        end
    endfunction

    // ---------------- 状态更新
    always @(posedge clk) begin
        // 载荷 / 标签:每拍都写进两个(打拍的)空闲槽(空闲槽内容无所谓),这样每项
        // 约 140 个写使能直接来自寄存器,不依赖派发判决。口 1 只和口 0 一起用,
        // 所以总是落在第二个空闲槽。
        for (i = 0; i < N; i = i + 1) begin
            if (f0_oh[i]) begin
                pay[i] <= i0_pay; p1[i] <= i0_p1; p2[i] <= i0_p2; pd[i] <= i0_pdst;
            end else if (f1_oh[i]) begin
                pay[i] <= i1_pay; p1[i] <= i1_p1; p2[i] <= i1_p2; pd[i] <= i1_pdst;
            end
        end
        if (!resetn || flush) begin
            f0_oh <= {{(N-1){1'b0}}, 1'b1}; f1_oh <= {{(N-2){1'b0}}, 2'b10};
        end else begin
            f0_oh <= nf0; f1_oh <= nf1;
        end
        if (!resetn || flush) begin
            v <= {N{1'b0}}; count <= 4'd0;
        end else begin
            for (i = 0; i < N; i = i + 1) begin
                if (ins0_oh[i]) begin
                    v[i] <= 1'b1; bc[i] <= i0_bc;
                    r1[i] <= i0_r1 || wk(i0_p1, wk_v, wk_t0, wk_t1, wk_t2, wk_t3);
                    r2[i] <= i0_r2 || wk(i0_p2, wk_v, wk_t0, wk_t1, wk_t2, wk_t3);
                    older[i] <= v & ~grant;              // 所有在队的项都更老
                end else if (ins1_oh[i]) begin
                    v[i] <= 1'b1; bc[i] <= i1_bc;
                    r1[i] <= i1_r1 || wk(i1_p1, wk_v, wk_t0, wk_t1, wk_t2, wk_t3);
                    r2[i] <= i1_r2 || wk(i1_p2, wk_v, wk_t0, wk_t1, wk_t2, wk_t3);
                    older[i] <= (v & ~grant) | ins0_oh;  // 口 0 的指令更老
                end else begin
                    if (grant[i]) v[i] <= 1'b0;
                    if (wk(p1[i], wk_v, wk_t0, wk_t1, wk_t2, wk_t3)) r1[i] <= 1'b1;
                    if (wk(p2[i], wk_v, wk_t0, wk_t1, wk_t2, wk_t3)) r2[i] <= 1'b1;
                    // 新插入的项比这一项更年轻
                    older[i] <= older[i] & ~ins0_oh & ~ins1_oh;
                end
            end
            count <= count + {3'd0, i0_valid} + {3'd0, i1_valid} - {3'd0, s_valid};
        end
    end
endmodule
