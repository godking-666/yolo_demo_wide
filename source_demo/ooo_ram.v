// ============================================================================
// ooo_ram  --  SoC 使用的块 RAM 原语(综合推断模板)。
// 设计中所有 RAM 都经过这两个模块,将来要换成厂商 DRM IP 时
// 不用改其余 RTL。
// ============================================================================

// 32 位真双端口 RAM:端口 A 只读,端口 B 读写(带字节使能)。
// 两个端口都是同步读、1 拍延迟、先读后写。
module ooo_tdp_ram32 #(
    parameter integer AW = 13,                 // 地址位数(按字)
    parameter         INIT_FILE = ""
) (
    input  wire          clk,
    input  wire          a_en,
    input  wire [AW-1:0] a_addr,
    output reg  [31:0]   a_dout,
    input  wire          b_en,
    input  wire [3:0]    b_we,
    input  wire [AW-1:0] b_addr,
    input  wire [31:0]   b_din,
    output reg  [31:0]   b_dout
);
    (* syn_ramstyle = "block_ram" *) reg [31:0] mem [0:(1<<AW)-1];
    integer i;
    // 程序镜像(hex,每行一个 32 位字)。块 RAM 上电为 0,所以显式清零只在仿真时有效
    // (16K 次的循环超过了综合工具的循环次数上限)。
    initial begin
`ifdef OOO_SIM
        for (i = 0; i < (1 << AW); i = i + 1) mem[i] = 32'd0;
`endif
        if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
    end
    always @(posedge clk) if (a_en) a_dout <= mem[a_addr];
    always @(posedge clk) if (b_en) begin
        b_dout <= mem[b_addr];
        if (b_we[0]) mem[b_addr][7:0]   <= b_din[7:0];
        if (b_we[1]) mem[b_addr][15:8]  <= b_din[15:8];
        if (b_we[2]) mem[b_addr][23:16] <= b_din[23:16];
        if (b_we[3]) mem[b_addr][31:24] <= b_din[31:24];
    end
endmodule

// 简单双端口 RAM:一个写口(带字节使能),一个读口。
// 2026-11-11:改成"每个字节一块独立的存储器",功能不变.
//   原来是一个 DW 位宽的数组加字节写使能.PDS 2022 把它拆成 8 块 8 位的 RAM(每块自己的写使能);
//   PDS 2025.2 却合成 36 位宽的真双口 DRM:写口 WE/CE 恒为 1,只靠 BWE 屏蔽字节.这样只要读地址等于
//   写地址(D-cache 的重放读、写后读同一个字时一直如此),读口就和一个"空写"撞在同一地址上,
//   没被写的字节也可能读错;D-cache 只转发被写的字节,其余字节必须从 RAM 读对.
//   按字节分开后,每块 RAM 只有在真的写这个字节时才有写操作,碰撞只发生在被转发的那个字节上.
module ooo_sdp_ram #(
    parameter integer AW = 8,
    parameter integer DW = 64
) (
    input  wire            clk,
    input  wire [DW/8-1:0] we,
    input  wire [AW-1:0]   waddr,
    input  wire [DW-1:0]   din,
    input  wire            re,
    input  wire [AW-1:0]   raddr,
    output wire [DW-1:0]   dout
);
    genvar g;
    generate for (g = 0; g < DW/8; g = g + 1) begin : g_lane
        ooo_sdp_ram8 #(.AW(AW)) u_b (.clk(clk), .we(we[g]), .waddr(waddr), .din(din[g*8 +: 8]),
                                     .re(re), .raddr(raddr), .dout(dout[g*8 +: 8]));
    end endgenerate
endmodule

// 单个字节通道:普通 8 位简单双端口 RAM,单个写使能。
module ooo_sdp_ram8 #(
    parameter integer AW = 8
) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [7:0]    din,
    input  wire          re,
    input  wire [AW-1:0] raddr,
    output reg  [7:0]    dout
);
    (* syn_ramstyle = "block_ram" *) reg [7:0] mem [0:(1<<AW)-1];
`ifdef OOO_SIM
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = 8'd0;
`endif
    always @(posedge clk) if (we) mem[waddr] <= din;
    always @(posedge clk) if (re) dout <= mem[raddr];
endmodule
