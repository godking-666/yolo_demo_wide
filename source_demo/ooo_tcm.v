// ============================================================================
// ooo_tcm  --  指令口和数据口共享的紧耦合存储器(TCM)。
// 两个 32 位 bank(偶数字 / 奇数字)。指令口同时读两个 bank(64 位取指包);
// 数据口读写其中一个 bank。两个口都是全流水,固定 1 拍延迟。
// 地址输入是局部字节偏移(已减去基地址)。
// ============================================================================
module ooo_tcm #(
    parameter integer BYTES = 65536,
    parameter         INIT_EVEN = "",
    parameter         INIT_ODD  = ""
) (
    input  wire        clk,
    input  wire        resetn,
    input  wire        i_valid,
    input  wire [31:0] i_addr,
    output reg         i_rsp_valid,
    output wire [63:0] i_rsp_data,
    input  wire        d_valid,
    input  wire        d_we,
    input  wire [31:0] d_addr,
    input  wire [31:0] d_wdata,
    input  wire [3:0]  d_wstrb,
    output reg         d_rsp_valid,
    output wire [31:0] d_rsp_rdata
);
    localparam integer AW = $clog2(BYTES / 8);
    wire [AW-1:0] ia = i_addr[AW+2:3];
    wire [AW-1:0] da = d_addr[AW+2:3];
    wire [31:0] ie, io, de, dob;
    reg d_odd;
    ooo_tdp_ram32 #(.AW(AW), .INIT_FILE(INIT_EVEN)) u_even (
        .clk(clk), .a_en(i_valid), .a_addr(ia), .a_dout(ie),
        .b_en(d_valid && !d_addr[2]), .b_we((d_we && !d_addr[2]) ? d_wstrb : 4'b0),
        .b_addr(da), .b_din(d_wdata), .b_dout(de));
    ooo_tdp_ram32 #(.AW(AW), .INIT_FILE(INIT_ODD)) u_odd (
        .clk(clk), .a_en(i_valid), .a_addr(ia), .a_dout(io),
        .b_en(d_valid && d_addr[2]), .b_we((d_we && d_addr[2]) ? d_wstrb : 4'b0),
        .b_addr(da), .b_din(d_wdata), .b_dout(dob));
    assign i_rsp_data  = {io, ie};
    assign d_rsp_rdata = d_odd ? dob : de;
    always @(posedge clk) begin
        if (!resetn) begin
            i_rsp_valid <= 1'b0; d_rsp_valid <= 1'b0;
        end else begin
            i_rsp_valid <= i_valid;
            d_rsp_valid <= d_valid;
        end
        if (d_valid) d_odd <= d_addr[2];
    end
endmodule
