// ============================================================================
// ooo_prf  --  64 x 32 physical register file, 7 read / 4 write ports.
//
// FPGA implementation: one distributed-RAM bank per write port (each bank is
// replicated per read port by synthesis) plus a Live-Value Table (LVT) that
// records which bank holds the newest value of every register.
// Reads are asynchronous; a write is visible to reads in the next cycle.
// Physical register 0 is the hard-wired zero (never written).
// ============================================================================
// 2026-11-11 重写读端口(功能不变):
//   PDS 2025.2 的综合把原来 generate 循环里的 b0[ra[k]](地址是"非压缩 wire 数组按 genvar 取下标")
//   错误地推断成只有一个读地址的分布式 RAM:7 个读端口全部读 ra0 的数据,CPU 一上电就取错寄存器值
//   (门级仿真确认:2025 网表 PRF 只有 44 个 GTP_RAM64X1X4,2022 网表是 896 个 GTP_RAM64X1DP).
//   现在每个读端口是一个独立的子模块实例,各自带 4 个 bank 的存储副本和唯一的读地址,
//   不再出现"数组的数组"下标,两个版本的 PDS 都只能按 7 份副本来实现.
module ooo_prf_port (
    input  wire        clk,
    input  wire [3:0]  we,
    input  wire [5:0]  wa0, wa1, wa2, wa3,
    input  wire [31:0] wd0, wd1, wd2, wd3,
    input  wire [5:0]  ra,
    input  wire [1:0]  sel,          // 该地址最后一次写入的 bank(LVT 查表结果)
    input  wire        z,            // ra == 0
    output wire [31:0] rd
);
    // Must be distributed RAM: reads are asynchronous and a value written at a
    // clock edge has to be visible to a read in the very next cycle.
    (* syn_ramstyle = "select_ram" *) reg [31:0] b0 [0:63];
    (* syn_ramstyle = "select_ram" *) reg [31:0] b1 [0:63];
    (* syn_ramstyle = "select_ram" *) reg [31:0] b2 [0:63];
    (* syn_ramstyle = "select_ram" *) reg [31:0] b3 [0:63];
`ifdef OOO_SIM
    integer i;
    initial for (i = 0; i < 64; i = i + 1) begin
        b0[i] = 32'd0; b1[i] = 32'd0; b2[i] = 32'd0; b3[i] = 32'd0;
    end
`endif
    always @(posedge clk) begin
        if (we[0]) b0[wa0] <= wd0;
        if (we[1]) b1[wa1] <= wd1;
        if (we[2]) b2[wa2] <= wd2;
        if (we[3]) b3[wa3] <= wd3;
    end
    wire [31:0] q0 = b0[ra];
    wire [31:0] q1 = b1[ra];
    wire [31:0] q2 = b2[ra];
    wire [31:0] q3 = b3[ra];
    assign rd = z ? 32'd0 : sel == 2'd0 ? q0 : sel == 2'd1 ? q1 : sel == 2'd2 ? q2 : q3;
endmodule

module ooo_prf (
    input  wire        clk,
    input  wire        resetn,
    input  wire [3:0]  we,
    input  wire [5:0]  wa0, wa1, wa2, wa3,
    input  wire [31:0] wd0, wd1, wd2, wd3,
    input  wire [5:0]  ra0, ra1, ra2, ra3, ra4, ra5, ra6,
    output wire [31:0] rd0, rd1, rd2, rd3, rd4, rd5, rd6
);
    reg [1:0]  lvt [0:63];
    integer i;
    always @(posedge clk) begin
        if (!resetn) begin
            for (i = 0; i < 64; i = i + 1) lvt[i] <= 2'd0;
        end else begin
            if (we[0]) lvt[wa0] <= 2'd0;
            if (we[1]) lvt[wa1] <= 2'd1;
            if (we[2]) lvt[wa2] <= 2'd2;
            if (we[3]) lvt[wa3] <= 2'd3;
        end
    end
    // Per read port: the 2-bit bank select (LVT lookup) steers 32 output muxes;
    // replicated so each copy drives a small group.
    (* syn_maxfan = 12 *) wire [1:0] sel0 = lvt[ra0];
    (* syn_maxfan = 12 *) wire [1:0] sel1 = lvt[ra1];
    (* syn_maxfan = 12 *) wire [1:0] sel2 = lvt[ra2];
    (* syn_maxfan = 12 *) wire [1:0] sel3 = lvt[ra3];
    (* syn_maxfan = 12 *) wire [1:0] sel4 = lvt[ra4];
    (* syn_maxfan = 12 *) wire [1:0] sel5 = lvt[ra5];
    (* syn_maxfan = 12 *) wire [1:0] sel6 = lvt[ra6];
    (* syn_maxfan = 12 *) wire z0 = (ra0 == 6'd0);
    (* syn_maxfan = 12 *) wire z1 = (ra1 == 6'd0);
    (* syn_maxfan = 12 *) wire z2 = (ra2 == 6'd0);
    (* syn_maxfan = 12 *) wire z3 = (ra3 == 6'd0);
    (* syn_maxfan = 12 *) wire z4 = (ra4 == 6'd0);
    (* syn_maxfan = 12 *) wire z5 = (ra5 == 6'd0);
    (* syn_maxfan = 12 *) wire z6 = (ra6 == 6'd0);
    ooo_prf_port u_p0 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra0), .sel(sel0), .z(z0), .rd(rd0));
    ooo_prf_port u_p1 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra1), .sel(sel1), .z(z1), .rd(rd1));
    ooo_prf_port u_p2 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra2), .sel(sel2), .z(z2), .rd(rd2));
    ooo_prf_port u_p3 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra3), .sel(sel3), .z(z3), .rd(rd3));
    ooo_prf_port u_p4 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra4), .sel(sel4), .z(z4), .rd(rd4));
    ooo_prf_port u_p5 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra5), .sel(sel5), .z(z5), .rd(rd5));
    ooo_prf_port u_p6 (.clk(clk), .we(we), .wa0(wa0), .wa1(wa1), .wa2(wa2), .wa3(wa3), .wd0(wd0), .wd1(wd1), .wd2(wd2), .wd3(wd3), .ra(ra6), .sel(sel6), .z(z6), .rd(rd6));
endmodule
