// ============================================================================
// ooo_icache  --  2 路组相联指令 cache,64 位取指口
//
//  * 每行 LINE 字节(32/64/128),SETS 组,LRU 替换。
//  * 标签放分布式 RAM(在请求那一拍查),数据放块 RAM(每路一块 64 位宽的简单双口 RAM)。
//  * 命中延迟 1 拍,全流水(每拍一个取指包)。
//  * 缺失:阻塞式;整行通过行端口一次事务取回(DDR 上是一次突发),写入被替换的那一路,
//    缺失的请求直接由回填缓冲应答。
//  * inv_req:全部作废(FENCE.I);inv_done 在下一个空闲拍应答。
// ============================================================================
module ooo_icache #(
    parameter integer SETS = 128,
    parameter integer LINE = 64
) (
    input  wire               clk, resetn,
    input  wire               c_valid,
    input  wire [31:0]        c_addr,
    output wire               c_ready,
    output reg                c_rsp_valid,
    output reg  [63:0]        c_rsp_data,
    output reg                c_rsp_error,
    input  wire               inv_req,
    output wire               inv_done,
    // 行端口
    output reg                m_valid,
    output wire [31:0]        m_addr,
    input  wire               m_ready,
    input  wire               m_rsp_valid,
    input  wire [LINE*8-1:0]  m_rsp_data,
    input  wire               m_rsp_error
);
    localparam integer OB = $clog2(LINE);          // 行内偏移位数
    localparam integer IB = $clog2(SETS);          // 组索引位数
    localparam integer TB = 32 - OB - IB;          // 标签位数
    localparam integer WPL = LINE / 8;             // 每行的 64 位字数
    localparam integer WB = $clog2(WPL);

    reg  [TB-1:0] tag0 [0:SETS-1];
    reg  [TB-1:0] tag1 [0:SETS-1];
    reg  [SETS-1:0] v0, v1, lru;                   // lru:下次替换哪一路

    // ---------------- 在请求那一拍查表
    wire [IB-1:0] ci = c_addr[OB +: IB];
    wire [TB-1:0] ct = c_addr[OB+IB +: TB];
    wire hit0 = v0[ci] && tag0[ci] == ct;
    wire hit1 = v1[ci] && tag1[ci] == ct;

    localparam [1:0] S_RUN = 2'd0, S_MISS = 2'd1, S_FILL = 2'd2, S_RESP = 2'd3;
    reg  [1:0]  st;
    reg         s1_v, s1_h0, s1_h1;
    reg  [31:0] s1_a;
    wire s1_miss = s1_v && !s1_h0 && !s1_h1;
    assign c_ready = (st == S_RUN) && !s1_miss && !inv_req;
    wire acc = c_valid && c_ready;

    // ---------------- 数据 RAM
    wire [63:0] d0, d1;
    reg  [WB-1:0] fw;                              // 回填字计数器
    reg  [LINE*8-1:0] fbuf;
    reg         fway, ferr;
    wire        fill_we = (st == S_FILL);
    wire [IB+WB-1:0] raddr = c_addr[3 +: IB+WB];
    wire [IB+WB-1:0] waddr = {s1_a[OB +: IB], fw};
    wire [63:0] fdata = fbuf[fw*64 +: 64];
    ooo_sdp_ram #(.AW(IB+WB), .DW(64)) u_d0 (.clk(clk), .we({8{fill_we && !fway}}), .waddr(waddr),
        .din(fdata), .re(acc), .raddr(raddr), .dout(d0));
    ooo_sdp_ram #(.AW(IB+WB), .DW(64)) u_d1 (.clk(clk), .we({8{fill_we && fway}}), .waddr(waddr),
        .din(fdata), .re(acc), .raddr(raddr), .dout(d1));

    assign m_addr = {s1_a[31:OB], {OB{1'b0}}};
    assign inv_done = inv_req && (st == S_RUN) && !s1_v;

    always @* begin
        c_rsp_valid = 1'b0; c_rsp_data = s1_h1 ? d1 : d0; c_rsp_error = 1'b0;
        if (st == S_RUN && s1_v && (s1_h0 || s1_h1)) c_rsp_valid = 1'b1;
        if (st == S_RESP) begin
            c_rsp_valid = 1'b1; c_rsp_data = fbuf[s1_a[OB-1:3]*64 +: 64]; c_rsp_error = ferr;
        end
    end

    integer i;
    always @(posedge clk) begin
        if (m_rsp_valid && st == S_MISS) begin fbuf <= m_rsp_data; ferr <= m_rsp_error; end
        if (st == S_FILL && fw == WPL - 1 && !ferr) begin
            if (!fway) tag0[s1_a[OB +: IB]] <= s1_a[OB+IB +: TB];
            else       tag1[s1_a[OB +: IB]] <= s1_a[OB+IB +: TB];
        end
        if (!resetn) begin
            st <= S_RUN; s1_v <= 1'b0; m_valid <= 1'b0; fw <= 0;
            v0 <= {SETS{1'b0}}; v1 <= {SETS{1'b0}}; lru <= {SETS{1'b0}};
        end else begin
            case (st)
            S_RUN: begin
                if (inv_req && !s1_v) begin v0 <= {SETS{1'b0}}; v1 <= {SETS{1'b0}}; end
                if (s1_miss) begin
                    st <= S_MISS; m_valid <= 1'b1; fway <= lru[s1_a[OB +: IB]];
                end else begin
                    if (s1_v) lru[s1_a[OB +: IB]] <= s1_h0;        // 另一路成为 LRU
                    s1_v <= acc; s1_a <= c_addr; s1_h0 <= hit0; s1_h1 <= hit1;
                end
            end
            S_MISS: begin
                if (m_valid && m_ready) m_valid <= 1'b0;
                if (m_rsp_valid) begin st <= S_FILL; fw <= 0; end
            end
            S_FILL: begin
                fw <= fw + 1'b1;
                if (fw == WPL - 1) begin
                    st <= S_RESP;
                    if (!ferr) begin
                        if (!fway) v0[s1_a[OB +: IB]] <= 1'b1; else v1[s1_a[OB +: IB]] <= 1'b1;
                        lru[s1_a[OB +: IB]] <= !fway;
                    end
                end
            end
            S_RESP: begin
                st <= S_RUN; s1_v <= 1'b0;
            end
            endcase
        end
    end
endmodule
