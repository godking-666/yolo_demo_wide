// ============================================================================
// ooo_lsu  --  访存流水:load 乱序发射、store 队列、store 到 load 前递。
//
//  IQM(16 项,每拍插入 2 条,年龄矩阵)-> R(读 PRF + 旁路选择)
//    -> A(算地址、检查不对齐、查 store 队列、发访存请求)
//    -> 返回(按序,延迟任意)-> 写 PRF + 唤醒。
//
//  发射顺序:每拍选最老的「可发射」项。
//    * load 可发射的条件:地址操作数已就绪,且所有更老的 store 都已发出地址。
//      load 可以越过更老的 load(单核下总是安全的),但不能越过地址还没进
//      store 队列的 store;
//    * store 只有在所有更老的项都已发射、且 store 队列有空位时才发出地址
//      (保证 store 队列里不会有比等待中的 load 更年轻的 store)。如果数据操作数
//      也已就绪,一次完成;否则以「数据无效」进入 store 队列,并留在发射队列里
//      等数据就绪,再走一次数据通路写入数据、在 ROB 里完成。
//      数据通路有自己的小流水(SD0 选择 -> SD1 读 PRF 第 7 读口 + 旁路检测
//      -> SD2 写 store 队列 + ROB 完成),与 R / A / Q 无关:在 Q 里等更老 store
//      数据的 load 永远不会挡住这份数据。
//  因此 store 队列里的每个 store 都比 A 级的 load 更老:不可能出现访存顺序
//  违例,前递也不需要比较年龄。若 load 与一个数据还没到的 store 重叠,就按
//  部分重叠处理,等更老的 store 全部排空。
//  「被更老的项阻塞」位是打拍的(由上一拍状态算出,只会更保守)。
//  store 写入 store 队列后就在 ROB 里完成,提交之后才真正写存储器。
//  访问 I/O 空间的 load 要等到自己成为最老指令且 store 队列为空。
//  若 load 的字节被最年轻的、有重叠的更老 store 完全覆盖,就直接取该 store 的数据;
//  部分重叠则等排空。
//
//  load 提前唤醒:非 I/O 的 load 在访存请求被接收的那一拍就唤醒依赖指令,
//  使它们赶上在返回后一拍读 PRF(load 到使用的延迟少一拍)。存储器通常在下一拍
//  返回(TCM、D$ 命中)。若那一拍没返回(D$ 缺失、总线忙),依赖指令可能读到了旧值:
//  这条 load 被标记为需要重放(rp_valid),它提交时冲刷所有更年轻的指令并重新取指。
//  I/O load,以及在这种 load 未返回期间发出的 load,都在返回时才唤醒。
//
//  I/O load 让位(2026-10-27 修复):load 乱序发射,所以更年轻的 I/O load 可能比更老的
//  load 先进入 Q。它在 Q 里等自己成为 ROB 队头,而这需要更老的 load 先提交,
//  更老的 load 又需要 Q:死锁(表现为 UART 轮询循环后接一次 DDR lbu 时卡死)。
//  解决办法:Q 里等待中的 I/O load 如果不是队头、又挡住了 A 级的 load,就让位:
//  在 ROB 里以自重放标志(ca_srp;它从未访问存储器)完成并离开 Q。提交时核心冲刷
//  并从它重新取指;此时它就是最老指令,不会再被阻塞。
//  若 A 级的 load 更老则立即让位,否则阻塞 63 拍后让位(更老的 load 也可能卡在 A 后面)。
// ============================================================================
module ooo_lsu #(
    parameter [31:0] ORD0_BASE = 32'h4000_0000, parameter [31:0] ORD0_MASK = 32'he000_0000,
    parameter [31:0] ORD1_BASE = 32'h0000_0000, parameter [31:0] ORD1_MASK = 32'hfff0_0000
) (
    input  wire        clk, resetn, flush,
    // 派发(2 个口)
    input  wire        m0_valid, m0_wen, m0_r1, m0_r2, m0_st, m0_uns,
    input  wire [4:0]  m0_rob,
    input  wire [5:0]  m0_pdst, m0_p1, m0_p2,
    input  wire [1:0]  m0_size,
    input  wire [31:0] m0_imm,
    input  wire        m1_valid, m1_wen, m1_r1, m1_r2, m1_st, m1_uns,
    input  wire [4:0]  m1_rob,
    input  wire [5:0]  m1_pdst, m1_p1, m1_p2,
    input  wire [1:0]  m1_size,
    input  wire [31:0] m1_imm,
    output reg  [4:0]  count,
    // store 数据通路:PRF 读口和 ROB 完成
    output wire [5:0]  rf_ra3,
    input  wire [31:0] rf_rd3,
    output reg         sd_valid,
    output reg  [4:0]  sd_rob,
    // 唤醒
    input  wire [3:0]  wk_v,
    input  wire [5:0]  wk_t0, wk_t1, wk_t2, wk_t3,
    // 读寄存器 / 旁路
    output wire [5:0]  rf_ra1, rf_ra2,
    input  wire [31:0] rf_rd1, rf_rd2,
    input  wire        x0_wv, x1_wv,          // 本拍末尾要写回的 ALU 流水
    input  wire [5:0]  x0_pdst, x1_pdst,
    input  wire [31:0] xr0, xr1,              // 上一拍打拍的 ALU 流水结果
    // 与 ROB 的交互
    input  wire        rob_head_valid,
    input  wire [4:0]  rob_head,
    input  wire [1:0]  st_commit,            // 本拍提交的 store
    // 完成口 A(store、不对齐的 load)
    output reg         ca_valid,
    output reg  [4:0]  ca_rob,
    output reg         ca_exc,
    output reg  [4:0]  ca_cause,
    output reg  [31:0] ca_tval,
    output reg         ca_srp,                // 自重放:提交时冲刷并从这条 load 重新取指
    // 完成口 R(load 返回)+ 写寄存器
    output reg         cr_valid,
    output reg  [4:0]  cr_rob,
    output reg         cr_exc,
    output reg  [31:0] cr_tval,
    output wire        wb_valid,              // 写 PRF + 唤醒(在返回那一拍)
    output wire        wb_v_q0, wb_v_q1,      // wb_valid 的拷贝,分别给两个 ALU 发射队列
    output wire [5:0]  wb_pdst,
    output wire        wk_any,                // load 唤醒广播(提前或在返回时)
    output wire [5:0]  wk_tag,
    output reg         rp_valid,              // load 需要在提交时做重放冲刷
    output reg  [4:0]  rp_rob,
    output wire [31:0] wb_data,
    // 存储器接口
    output reg         dreq_valid,
    output reg         dreq_we,
    output reg  [31:0] dreq_addr,
    output reg  [31:0] dreq_wdata,
    output reg  [3:0]  dreq_wstrb,
    output reg  [1:0]  dreq_size,
    input  wire        dreq_ready,
    input  wire        drsp_valid,
    input  wire [31:0] drsp_rdata,
    input  wire        drsp_error,
    // 状态
    output wire        sq_empty,
    output wire        mem_idle,               // 完全没有在途请求
    output wire        io_busy,                // 有一条 I/O load 在途
    input  wire        io_hold                 // 不要发起 I/O load(有中断待处理)
);
    integer i, k;
    // ------------------------------------------------------------------ IQM(年龄矩阵)
    localparam integer QN = 16;
    reg [QN-1:0] qv, qr1, qr2, qst, qblk;
    reg [1:0]    cnt_dec;              // 上一拍离开的项数
    reg [QN-1:0] qad;                  // store:地址已发出(等待数据通路)
    reg [QN-1:0] qsv;                  // store:store 队列序号已知(q_sqi 有效)
    reg [2:0]  q_sqi  [0:QN-1];
    reg [QN-1:0] qold [0:QN-1];        // qold[i][j]:项 j 比项 i 更老
    reg [4:0]  q_rob  [0:QN-1];
    reg [5:0]  q_pd   [0:QN-1];
    reg [5:0]  q_p1   [0:QN-1];
    reg [5:0]  q_p2   [0:QN-1];
    reg        q_wen  [0:QN-1];
    reg        q_uns  [0:QN-1];
    reg [1:0]  q_sz   [0:QN-1];
    reg [31:0] q_imm  [0:QN-1];

    // load 唤醒项用 wb_valid 的私有拷贝(wb_v_lsu,见下文)
    wire wb_v_lsu;
    function wk;
        input [5:0] t;
        begin
            wk = (wk_v[0] && t == wk_t0) || (wk_v[1] && t == wk_t1) ||
                 (wk_v[2] && t == wk_t2) || (wb_v_lsu && t == wk_tag);
        end
    endfunction

    // ---- 选择:最老的可发射项
    //  load:地址就绪、未被阻塞;store 地址通路:地址就绪、未被阻塞、
    //  store 队列有空位;store 数据通路:数据就绪
    wire          sq_room;
    wire [QN-1:0] el_ld = qv & ~qst & qr1 & ~qblk;
    wire [QN-1:0] el_sa = qv & qst & ~qad & qr1 & ~qblk & {QN{sq_room}};
    wire [QN-1:0] el_sd = qv & qst & qad & qsv & qr2;
    wire [QN-1:0] qel = el_ld | el_sa;
    // store 数据通路:任一就绪项(序号最小者)
    wire [QN-1:0] sd_oh = el_sd & ~(el_sd - 1'b1);
    wire          sd_go = |el_sd;
    reg  [5:0] sd_p2; reg [2:0] sd_sqi; reg [4:0] sd_rb; reg [1:0] sd_sz;
    always @* begin
        sd_p2 = 6'd0; sd_sqi = 3'd0; sd_rb = 5'd0; sd_sz = 2'd0;
        for (i = 0; i < QN; i = i + 1) if (sd_oh[i]) begin
            sd_p2 = sd_p2 | q_p2[i]; sd_sqi = sd_sqi | q_sqi[i]; sd_rb = sd_rb | q_rob[i]; sd_sz = sd_sz | q_sz[i];
        end
    end
    // SD1:读 PRF(第 7 读口)+ 旁路检测;  SD2:选数据、写 store 队列、完成
    reg        sd1_v, sd2_v;
    (* syn_maxfan = 40 *) reg [5:0] sd1_p2;
    reg [2:0]  sd1_sqi, sd2_sqi;
    reg [4:0]  sd1_rob, sd2_rob;
    reg [1:0]  sd1_sz, sd2_sz, sd2_b;
    reg [31:0] sd2_o;
    assign rf_ra3 = sd1_p2;
    wire [31:0] sd2_val = sd2_b[0] ? xr0 : (sd2_b[1] ? xr1 : sd2_o);
    wire [31:0] sd2_dat = (sd2_sz == 2'd0) ? {4{sd2_val[7:0]}} :
                          (sd2_sz == 2'd1) ? {2{sd2_val[15:0]}} : sd2_val;
    reg  [QN-1:0] qgnt;
    always @* for (i = 0; i < QN; i = i + 1) qgnt[i] = qel[i] && !(|(qel & qold[i]));
    wire head_rdy = |qel;
    // ---- 空闲槽位(前两个),打拍,与 ooo_iq 一样由(有效 | 已插入)算出
    reg  [QN-1:0] qf0, qf1, q_occ, q_nf0, q_nf1;
    reg  q_fd0, q_fd1;
    wire [QN-1:0] qins0 = m0_valid ? qf0 : {QN{1'b0}};
    wire [QN-1:0] qins1 = m1_valid ? qf1 : {QN{1'b0}};     // 口 1 只和口 0 一起用
    always @* begin
        q_occ = qv | qins0 | qins1;
        q_nf0 = {QN{1'b0}}; q_nf1 = {QN{1'b0}}; q_fd0 = 1'b0; q_fd1 = 1'b0;
        for (i = 0; i < QN; i = i + 1)
            if (!q_occ[i]) begin
                if (!q_fd0) begin q_nf0[i] = 1'b1; q_fd0 = 1'b1; end
                else if (!q_fd1) begin q_nf1[i] = 1'b1; q_fd1 = 1'b1; end
            end
    end
    // 被选中项的字段(独热码 与-或 选择)
    reg [4:0]  g_rob; reg [5:0] g_pd, g_p1, g_p2; reg g_wen, g_st, g_uns, g_ad, g_r2; reg [1:0] g_sz;
    reg [31:0] g_imm; reg [2:0] g_sqi; reg [3:0] g_qi;
    always @* begin
        g_rob = 5'd0; g_pd = 6'd0; g_p1 = 6'd0; g_p2 = 6'd0; g_wen = 1'b0; g_st = 1'b0; g_uns = 1'b0;
        g_sz = 2'd0; g_imm = 32'd0; g_ad = 1'b0; g_r2 = 1'b0; g_sqi = 3'd0; g_qi = 4'd0;
        for (i = 0; i < QN; i = i + 1) if (qgnt[i]) begin
            g_rob = g_rob | q_rob[i]; g_pd = g_pd | q_pd[i]; g_p1 = g_p1 | q_p1[i]; g_p2 = g_p2 | q_p2[i];
            g_wen = g_wen | q_wen[i]; g_st = g_st | qst[i]; g_uns = g_uns | q_uns[i];
            g_sz = g_sz | q_sz[i]; g_imm = g_imm | q_imm[i];
            g_ad = g_ad | qad[i]; g_r2 = g_r2 | qr2[i]; g_sqi = g_sqi | q_sqi[i]; g_qi = g_qi | i[3:0];
        end
    end
    // 被选中的是只发地址的 store(数据还没就绪):
    // 这一项留在队列里等数据通路
    wire g_sa = g_st && !g_r2;
    wire g_leave = !g_sa;
    // 打拍的「被更老的项阻塞」位(由当前状态算出;本拍正在离开的项仍然计入,
    // 所以这一位是保守的)
    wire [QN-1:0] q_vs = qv & qst & ~qad;        // 地址还没发出的 store
    wire [QN-1:0] q_vn = qv & ~(qst & qad);      // 还没发出(地址)的项

    // ------------------------------------------------------------------ R 级
    reg        r_v, r_wen, r_st, r_uns, r_sa;
    reg [3:0]  r_qi;
    reg [4:0]  r_rob;
    reg [5:0]  r_pd;
    (* syn_maxfan = 40 *) reg [5:0] r_p1, r_p2;     // PRF 读地址(见 ooo_core)
    reg [1:0]  r_sz;
    reg [31:0] r_imm;
    assign rf_ra1 = r_p1;
    assign rf_ra2 = r_p2;

    // ------------------------------------------------------------------ A 级
    reg        a_v, a_wen, a_st, a_uns, a_sa;
    reg [3:0]  a_qi;
    reg [4:0]  a_rob;
    reg [5:0]  a_pd;
    reg [1:0]  a_sz;
    reg [31:0] a_imm;
    reg [31:0] a_o1, a_o2;          // 操作数值(来自 PRF 或保持)
    reg [1:0]  a_b1, a_b2;          // 旁路选择 {流水 1, 流水 0}
    wire [31:0] op1 = a_b1[0] ? xr0 : (a_b1[1] ? xr1 : a_o1);
    wire [31:0] op2 = a_b2[0] ? xr0 : (a_b2[1] ? xr1 : a_o2);
    wire [31:0] addr = op1 + a_imm;
    wire mis = (a_sz == 2'd1 && addr[0]) || (a_sz == 2'd2 && addr[1:0] != 2'b00);
    wire is_io = !(((addr & ORD0_MASK) == ORD0_BASE) || ((addr & ORD1_MASK) == ORD1_BASE));
    wire [3:0] bmask = (a_sz == 2'd0) ? (4'b0001 << addr[1:0]) :
                       (a_sz == 2'd1) ? (addr[1] ? 4'b1100 : 4'b0011) : 4'b1111;
    wire [31:0] sdata = (a_sz == 2'd0) ? {4{op2[7:0]}} :
                        (a_sz == 2'd1) ? {2{op2[15:0]}} : op2;

    // ------------------------------------------------------------------ store 队列
    reg [29:0] sq_addr [0:7];
    reg [31:0] sq_data [0:7];
    reg [3:0]  sq_strb [0:7];
    reg        sq_io   [0:7];
    reg [7:0]  sq_dv;                // 数据有效
    reg [2:0]  sq_h, sq_c, sq_t;    // 头(最老)、第一个未提交、尾
    reg [3:0]  sq_n;                // 队列中的项数
    reg [3:0]  sq_nc;               // 已提交的项数
    wire sq_full = (sq_n == 4'd8);
    // 能否再放一个 store 地址:队列项数 + R / A 级中的地址通路
    assign sq_room = ({1'b0, sq_n} + {4'd0, r_v && r_st} + {4'd0, a_v && a_st}) < 5'd8;
    assign sq_empty = (sq_n == 4'd0);

    // 最年轻的、有重叠的更老 store
    reg        ov_any, ov_full;
    reg [31:0] ov_data;
    reg [2:0]  ovi;
    always @* begin
        ov_any = 1'b0; ov_full = 1'b0; ov_data = 32'd0;
        for (k = 0; k < 8; k = k + 1) begin
            ovi = sq_h + k[2:0];
            if (k < sq_n && sq_addr[ovi] == addr[31:2] && (sq_strb[ovi] & bmask) != 4'b0) begin
                ov_any  = 1'b1;
                ov_full = ((sq_strb[ovi] & bmask) == bmask) && !sq_io[ovi] && sq_dv[ovi];
                ov_data = sq_data[ovi];
            end
        end
    end

    // ------------------------------------------------------------------ 在途请求队列
    reg [3:0]  oq_v, oq_ld, oq_kill, oq_io, oq_fwd, oq_uns;
    reg [4:0]  oq_rob [0:3];
    reg [5:0]  oq_pd  [0:3];
    reg        oq_wen [0:3];
    reg [1:0]  oq_sz  [0:3];
    reg [31:0] oq_addr[0:3];
    reg [31:0] oq_fd  [0:3];
    reg [1:0]  oq_h, oq_t;
    reg [2:0]  oq_n;
    wire oq_full = (oq_n == 3'd4);
    assign mem_idle = (oq_n == 3'd0);
    // ------------------------------------------------------------------ Q 级(打拍的 load 请求)
    reg        qq_v, qq_wen, qq_io, qq_fwd, qq_uns, qq_conf;
    reg [3:0]  qq_older;          // 仍在 store 队列中的更老 store
    reg        qq_wait_r;         // qq_wait 的打拍拷贝(可能晚一拍)
    reg [4:0]  qq_rob;
    reg [5:0]  qq_pd;
    reg [1:0]  qq_sz;
    reg [31:0] qq_addr, qq_fd;
    // 只计已经发出的 I/O load;Q 里等待的 I/O load 在有中断待处理(io_hold)时
    // 不能发出,所以此时响应中断是安全的
    assign io_busy  = |(oq_v & oq_ld & oq_io & ~oq_kill);

    // ------------------------------------------------------------------ A 级判决
    wire a_ld = a_v && !a_st;
    // Q 级的等待条件(只用打拍后的状态):
    //  * 与更老 store 部分重叠:等更老的 store 排空
    //  * I/O load:等到它是最老指令、更老 store 已排空、
    //    没有在途请求、没有中断待处理
    wire q_io_ok = rob_head_valid && (rob_head == qq_rob) && (oq_n == 3'd0) && !io_hold;
    wire qq_wait = ((qq_conf || qq_io) && qq_older != 4'd0) || (qq_io && !q_io_ok);
    // 打拍的等待信号可能晚一拍:它说「可以走」时条件只会更好,
    // io_hold 和在途请求除外,这两项直接检查。
    wire ld_req  = qq_v && !qq_wait_r && !(qq_io && (io_hold || oq_n != 3'd0)) && !oq_full;
    wire ld_fire = ld_req && dreq_ready;
    wire q_free  = !qq_v || ld_fire;
    wire ld_mv   = a_ld && !mis && q_free;         // load 离开 A 进入 Q
    wire st_do   = a_v && a_st && (mis || !sq_full);
    wire sa_mis  = st_do && a_sa && mis;           // 只发地址的通路出错:该项离开
    wire a_go    = !a_v || st_do || (a_ld && (mis || q_free));   // A 级本拍空出
    // 没有就绪的 load 请求时排空 store(只排已提交的项)
    wire drain_req  = (!qq_v || qq_wait_r) && (sq_nc != 4'd0) && !oq_full;
    wire drain_fire = drain_req && dreq_ready;
    // I/O load 让位(见文件头):Q 里是一条不是最老指令的 I/O load,
    // 而 A 级有 load 在等 Q
    wire [4:0] a_age  = a_rob  - rob_head;
    wire [4:0] qq_age = qq_rob - rob_head;
    wire q_io_nh = qq_v && qq_io && !(rob_head_valid && rob_head == qq_rob);
    wire a_blkq  = a_v && !a_st && !mis && qq_v && !ld_fire;
    reg  [5:0] ykcnt;
    wire io_yield = q_io_nh && a_blkq && !flush && ((a_age < qq_age) || ykcnt == 6'd63);

    always @* begin
        dreq_valid = 1'b0; dreq_we = 1'b0; dreq_addr = 32'd0; dreq_wdata = 32'd0;
        dreq_wstrb = 4'd0; dreq_size = 2'd2;
        if (qq_v && !qq_wait_r) begin
            dreq_valid = ld_req; dreq_addr = qq_addr; dreq_size = qq_sz;
        end else if (drain_req) begin
            dreq_valid = 1'b1; dreq_we = 1'b1; dreq_addr = {sq_addr[sq_h], 2'b00};
            dreq_wdata = sq_data[sq_h]; dreq_wstrb = sq_strb[sq_h];
            dreq_size = (sq_strb[sq_h] == 4'b1111) ? 2'd2 :
                        (sq_strb[sq_h] == 4'b0011 || sq_strb[sq_h] == 4'b1100) ? 2'd1 : 2'd0;
            if (dreq_size == 2'd0)
                dreq_addr[1:0] = sq_strb[sq_h][1] ? 2'd1 : sq_strb[sq_h][2] ? 2'd2 :
                                 sq_strb[sq_h][3] ? 2'd3 : 2'd0;
            else if (dreq_size == 2'd1) dreq_addr[1:0] = sq_strb[sq_h][2] ? 2'd2 : 2'd0;
        end
    end

    // A 空出时 R 进入 A
    wire r_go = r_v && a_go;
    (* syn_maxfan = 16 *) wire s_go = head_rdy && (!r_v || r_go);   // R 级 load 使能(约 65 个触发器)
    wire [1:0] ins = {1'b0, m0_valid} + {1'b0, m1_valid};

    // ------------------------------------------------------------------ 返回
    wire [31:0] rsp_word = oq_fwd[oq_h] ? oq_fd[oq_h] : drsp_rdata;
    wire [1:0]  roff = oq_addr[oq_h][1:0];
    wire [31:0] rsh = rsp_word >> {roff, 3'b000};
    wire [31:0] lval = (oq_sz[oq_h] == 2'd0) ? {{24{rsh[7]  && !oq_uns[oq_h]}}, rsh[7:0]} :
                       (oq_sz[oq_h] == 2'd1) ? {{16{rsh[15] && !oq_uns[oq_h]}}, rsh[15:0]} : rsh;

    // load 返回的有效信号要扇出到全机所有唤醒比较器;
    // 它被复制成四份(逻辑相同、分开放置),每组使用者各有自己的驱动:
    // PRF / 重命名、IQ0、IQ1、LSU 队列。
    wire wb_pre = oq_ld[oq_h] && !oq_kill[oq_h] && oq_wen[oq_h] && !flush;
    (* syn_keep = 1 *) wire wb_c0 = drsp_valid && !drsp_error && wb_pre;
    (* syn_keep = 1 *) wire wb_c1 = drsp_valid && !drsp_error && wb_pre;
    (* syn_keep = 1 *) wire wb_c2 = drsp_valid && !drsp_error && wb_pre;
    (* syn_keep = 1 *) wire wb_c3 = drsp_valid && !drsp_error && wb_pre;
    assign wb_valid = wb_c0;                        // 写 PRF
    // 唤醒:提前唤醒(请求被接收时),或对没有提前唤醒的 load 在返回时唤醒。
    // 有这种 load 在途时提前唤醒会暂停,
    // 所以两者不会同时发生。
    // 不提前唤醒的 load(I/O)在返回后一拍唤醒
    // (rspw_r,打拍):这样存储器返回路径不会直达唤醒广播,
    // 唤醒广播只由寄存器和 dreq_ready 驱动。
    reg  [3:0] oq_nw;                               // 在途 load 在返回后唤醒
    reg        rspw_r;
    reg  [5:0] rsp_tag_r;
    wire pend_nw = |(oq_v & oq_nw & ~oq_kill) || rspw_r;
    wire spw  = ld_fire && qq_wen && !qq_io && !pend_nw && !flush;
    wire rspw = wb_pre && drsp_valid && !drsp_error && oq_nw[oq_h];
    (* syn_keep = 1, syn_maxfan = 32 *) wire wk_c1 = spw | rspw_r;
    (* syn_keep = 1, syn_maxfan = 32 *) wire wk_c2 = spw | rspw_r;
    (* syn_keep = 1, syn_maxfan = 32 *) wire wk_c3 = spw | rspw_r;
    (* syn_keep = 1, syn_maxfan = 32 *) wire wk_c4 = spw | rspw_r;
    assign wb_v_q0  = wk_c1;
    assign wb_v_q1  = wk_c2;
    assign wb_v_lsu = wk_c3;
    assign wk_any   = wk_c4;
    assign wk_tag   = rspw_r ? rsp_tag_r : qq_pd;
    assign wb_pdst  = oq_pd[oq_h];
    // 重放检查:提前唤醒的 load 必须在下一拍返回
    reg        sp_chk;
    reg [1:0]  sp_idx;
    reg [4:0]  sp_rob;
    assign wb_data  = lval;

    always @(posedge clk) begin
        // 默认脉冲
        ca_valid <= 1'b0; cr_valid <= 1'b0; ca_srp <= 1'b0;
        // ---- 数据通路写入(不复位)。只要尾部槽位空闲(只按打拍后的计数判断),
        // 不管本拍有没有插入指令都把载荷写进去:空闲槽位的载荷无所谓,
        // 这样写使能就不依赖晚到的派发信号。口 1 只和口 0 一起用。
        for (i = 0; i < QN; i = i + 1) begin
            if (qf0[i]) begin
                q_rob[i] <= m0_rob; q_pd[i] <= m0_pdst; q_p1[i] <= m0_p1; q_p2[i] <= m0_p2;
                q_wen[i] <= m0_wen; q_uns[i] <= m0_uns; q_sz[i] <= m0_size; q_imm[i] <= m0_imm;
            end else if (qf1[i]) begin
                q_rob[i] <= m1_rob; q_pd[i] <= m1_pdst; q_p1[i] <= m1_p1; q_p2[i] <= m1_p2;
                q_wen[i] <= m1_wen; q_uns[i] <= m1_uns; q_sz[i] <= m1_size; q_imm[i] <= m1_imm;
            end
        end
        if (s_go) begin
            r_rob <= g_rob; r_pd <= g_pd; r_p1 <= g_p1; r_p2 <= (g_st && !g_sa) ? g_p2 : 6'd0;
            r_wen <= g_wen; r_st <= g_st; r_uns <= g_uns; r_sz <= g_sz;
            r_imm <= g_imm; r_sa <= g_sa; r_qi <= g_qi;
        end
        if (r_go) begin
            a_rob <= r_rob; a_pd <= r_pd; a_wen <= r_wen; a_st <= r_st; a_uns <= r_uns;
            a_sz <= r_sz; a_imm <= r_imm; a_sa <= r_sa; a_qi <= r_qi;
            a_o1 <= rf_rd1; a_o2 <= rf_rd2;
            a_b1 <= {x1_wv && x1_pdst == r_p1 && r_p1 != 6'd0, x0_wv && x0_pdst == r_p1 && r_p1 != 6'd0};
            a_b2 <= {x1_wv && x1_pdst == r_p2 && r_p2 != 6'd0, x0_wv && x0_pdst == r_p2 && r_p2 != 6'd0};
        end else if (a_v) begin
            // A 级保持:冻结操作数值(旁路寄存器照常前进)
            a_o1 <= op1; a_o2 <= op2; a_b1 <= 2'b00; a_b2 <= 2'b00;
        end
        if (st_do && !mis) begin
            sq_addr[sq_t] <= addr[31:2]; sq_data[sq_t] <= sdata; sq_strb[sq_t] <= bmask;
            sq_io[sq_t] <= is_io;
        end
        // store 数据流水
        if (sd_go) begin
            sd1_p2 <= sd_p2; sd1_sqi <= sd_sqi; sd1_rob <= sd_rb; sd1_sz <= sd_sz;
        end
        sd2_sqi <= sd1_sqi; sd2_rob <= sd1_rob; sd2_sz <= sd1_sz; sd2_o <= rf_rd3;
        sd2_b <= {x1_wv && x1_pdst == sd1_p2 && sd1_p2 != 6'd0, x0_wv && x0_pdst == sd1_p2 && sd1_p2 != 6'd0};
        if (sd2_v && !flush) sq_data[sd2_sqi] <= sd2_dat;
        sd_valid <= sd2_v && !flush; sd_rob <= sd2_rob;
        if (ld_mv) begin
            qq_rob <= a_rob; qq_pd <= a_pd; qq_wen <= a_wen; qq_sz <= a_sz; qq_uns <= a_uns;
            qq_addr <= addr; qq_io <= is_io; qq_fwd <= ov_any && ov_full; qq_fd <= ov_data;
            qq_conf <= ov_any && !ov_full;
        end
        rsp_tag_r <= oq_pd[oq_h];
        rp_valid <= sp_chk && !flush && !(drsp_valid && oq_h == sp_idx);
        rp_rob   <= sp_rob;
        sp_chk   <= spw; sp_idx <= oq_t; sp_rob <= qq_rob;
        if (ld_fire || drain_fire) oq_nw[oq_t] <= ld_fire && qq_wen && !spw;
        if (ld_fire || drain_fire) begin
            oq_rob[oq_t] <= qq_rob; oq_pd[oq_t] <= qq_pd; oq_wen[oq_t] <= qq_wen;
            oq_sz[oq_t] <= qq_sz; oq_addr[oq_t] <= qq_addr; oq_fd[oq_t] <= qq_fd;
        end
        // 完成口 A
        if (!flush && a_v && ((st_do && (!a_sa || mis)) || (a_ld && mis))) begin
            ca_valid <= 1'b1; ca_rob <= a_rob; ca_exc <= mis;
            ca_cause <= a_st ? 5'd6 : 5'd4; ca_tval <= addr;
        end else if (io_yield) begin
            // (A 级保持着一条对齐的 load:本拍 A 完成口空闲)
            ca_valid <= 1'b1; ca_rob <= qq_rob; ca_exc <= 1'b0; ca_srp <= 1'b1;
            ca_cause <= 5'd4; ca_tval <= qq_addr;
        end
        // 返回
        if (drsp_valid && oq_ld[oq_h] && !oq_kill[oq_h] && !flush) begin
            cr_valid <= 1'b1; cr_rob <= oq_rob[oq_h]; cr_exc <= drsp_error;
            cr_tval <= oq_addr[oq_h];
        end

        // ---- 控制状态
        if (!resetn) begin
            qv <= {QN{1'b0}}; count <= 5'd0;
            qf0 <= {{(QN-1){1'b0}}, 1'b1}; qf1 <= {{(QN-2){1'b0}}, 2'b10};
            r_v <= 1'b0; a_v <= 1'b0; qq_v <= 1'b0; sd1_v <= 1'b0; sd2_v <= 1'b0; cnt_dec <= 2'd0;
            sp_chk <= 1'b0; rp_valid <= 1'b0; rspw_r <= 1'b0;
            sq_h <= 3'd0; sq_c <= 3'd0; sq_t <= 3'd0; sq_n <= 4'd0; sq_nc <= 4'd0;
            oq_v <= 4'd0; oq_h <= 2'd0; oq_t <= 2'd0; oq_n <= 3'd0;
        end else begin
            rspw_r <= rspw;
            // ---- 在途请求队列
            if (ld_fire || drain_fire) begin
                oq_v[oq_t] <= 1'b1; oq_ld[oq_t] <= ld_fire; oq_kill[oq_t] <= 1'b0;
                oq_io[oq_t] <= ld_fire && qq_io; oq_fwd[oq_t] <= ld_fire && qq_fwd;
                oq_uns[oq_t] <= qq_uns;
                oq_t <= oq_t + 2'd1;
            end
            if (drsp_valid) begin
                oq_v[oq_h] <= 1'b0;
                oq_h <= oq_h + 2'd1;
            end
            oq_n <= oq_n + ((ld_fire || drain_fire) ? 3'd1 : 3'd0) - (drsp_valid ? 3'd1 : 3'd0);
            if (flush) begin
                for (i = 0; i < 4; i = i + 1) oq_kill[i] <= 1'b1;
                if (ld_fire) oq_kill[oq_t] <= 1'b1;
            end
            // ---- store 队列
            if (drain_fire) sq_h <= sq_h + 3'd1;
            // 数据有效:完整 store 或数据通路置位,只发地址的通路清零
            if (st_do && !mis) sq_dv[sq_t] <= !a_sa;
            if (sd2_v && !flush) sq_dv[sd2_sqi] <= 1'b1;
            sd1_v <= sd_go && !flush; sd2_v <= sd1_v && !flush;
            sq_c <= sq_c + {1'b0, st_commit};
            sq_nc <= sq_nc + {2'b0, st_commit} - (drain_fire ? 4'd1 : 4'd0);
            if (flush) begin
                // 未提交的 store 被丢弃
                sq_t <= sq_c + {1'b0, st_commit};
                sq_n <= sq_nc + {2'b0, st_commit} - (drain_fire ? 4'd1 : 4'd0);
            end else begin
                if (st_do && !mis) sq_t <= sq_t + 3'd1;
                sq_n <= sq_n + ((st_do && !mis) ? 4'd1 : 4'd0) - (drain_fire ? 4'd1 : 4'd0);
            end
            // ---- 发射队列 / 流水
            // 新 load 需要时进入等待(I/O load 总要检查一次)
            if (ld_mv) qq_wait_r <= is_io || ((ov_any && !ov_full) && (sq_n - (drain_fire ? 4'd1 : 4'd0)) != 4'd0);
            else qq_wait_r <= qq_wait;
            if (ld_mv) qq_older <= sq_n - (drain_fire ? 4'd1 : 4'd0);
            else if (drain_fire && qq_older != 4'd0) qq_older <= qq_older - 4'd1;
            if (flush) qq_v <= 1'b0;
            else if (ld_mv) qq_v <= 1'b1;
            else if (ld_fire || io_yield) qq_v <= 1'b0;
            ykcnt <= (q_io_nh && a_blkq && !io_yield && ykcnt != 6'd63) ? ykcnt + 6'd1 :
                     (q_io_nh && a_blkq && !io_yield) ? ykcnt : 6'd0;
            if (flush) begin
                qv <= {QN{1'b0}}; count <= 5'd0; r_v <= 1'b0; a_v <= 1'b0; cnt_dec <= 2'd0;
                qf0 <= {{(QN-1){1'b0}}, 1'b1}; qf1 <= {{(QN-2){1'b0}}, 2'b10};
            end else begin
                qf0 <= q_nf0; qf1 <= q_nf1;
                for (i = 0; i < QN; i = i + 1) begin
                    if (qins0[i]) begin
                        qv[i] <= 1'b1; qst[i] <= m0_st; qad[i] <= 1'b0; qsv[i] <= 1'b0;
                        qr1[i] <= m0_r1 || wk(m0_p1); qr2[i] <= m0_r2 || wk(m0_p2);
                        qold[i] <= qv & ~(s_go ? qgnt : {QN{1'b0}});
                        qblk[i] <= m0_st ? (|q_vn) : (|q_vs);
                    end else if (qins1[i]) begin
                        qv[i] <= 1'b1; qst[i] <= m1_st; qad[i] <= 1'b0; qsv[i] <= 1'b0;
                        qr1[i] <= m1_r1 || wk(m1_p1); qr2[i] <= m1_r2 || wk(m1_p2);
                        qold[i] <= (qv & ~(s_go ? qgnt : {QN{1'b0}})) | qins0;
                        qblk[i] <= m1_st ? 1'b1 : ((|q_vs) || m0_st);
                    end else begin
                        if (s_go && qgnt[i]) begin
                            if (g_leave) qv[i] <= 1'b0; else qad[i] <= 1'b1;
                        end
                        if (sd_oh[i]) qv[i] <= 1'b0;                          // 数据通路
                        if (sa_mis && a_qi == i[3:0]) qv[i] <= 1'b0;          // 出错的地址通路
                        if (st_do && !mis && a_sa && a_qi == i[3:0]) begin
                            qsv[i] <= 1'b1; q_sqi[i] <= sq_t;
                        end
                        if (wk(q_p1[i])) qr1[i] <= 1'b1;
                        if (wk(q_p2[i])) qr2[i] <= 1'b1;
                        qold[i] <= qold[i] & ~qins0 & ~qins1;
                        qblk[i] <= qst[i] ? (|(qold[i] & q_vn)) : (|(qold[i] & q_vs));
                    end
                end
                // 离开的项晚一拍才减掉:这个计数(只用于派发容量检查)
                // 可能偏大,不会偏小
                cnt_dec <= {1'b0, s_go && g_leave} + {1'b0, sd_go} + {1'b0, sa_mis};
                count <= count + {3'b0, ins} - {3'b0, cnt_dec};
                if (s_go) r_v <= 1'b1; else if (r_go) r_v <= 1'b0;
                if (r_go) a_v <= 1'b1; else if (a_go) a_v <= 1'b0;
            end
        end
    end
endmodule
