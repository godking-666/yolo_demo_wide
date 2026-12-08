`timescale 1ns/1ps
// ============================================================================
// demo_iobus  --  演示 SoC 的 I/O 译码(0x1000_xxxx,每个外设 4 KiB)
//   0x1000_0xxx 系统寄存器(ooo_mmio)   0x1000_1000 UART
//   0x1000_2xxx 相机 camera_mmio       0x1000_3xxx 预处理 preprocess_mmio
//   0x1000_4xxx HDMI 叠加 hdmi_overlay  0x1000_5xxx GPIO
//   0x1000_6xxx TPU tpu_mmio
// 一次只处理一个请求;外设收到的是 12 位本地偏移(高位补 0).
// 外设统一协议:req_valid/req_ready 握手,之后 rsp_valid 一拍(带 rsp_rdata/rsp_error).
// ============================================================================
module demo_iobus (
    input  wire        clk, resetn,
    input  wire        m_valid, m_we,
    input  wire [31:0] m_addr,
    output wire        m_ready,
    output reg         m_rsp_valid,
    output reg  [31:0] m_rsp_rdata,
    output reg         m_rsp_error,
    // 设备 0..6(0 = 系统寄存器,无 ready、无 error)
    output wire [6:0]  d_valid,
    input  wire [6:0]  d_ready,
    input  wire [6:0]  d_rsp_valid,
    input  wire [7*32-1:0] d_rsp_rdata,
    input  wire [6:0]  d_rsp_error
);
    wire [3:0] page = m_addr[15:12];
    wire       hit_uart = (m_addr[15:4] == 12'h100);
    wire       known = (page == 4'h0) || hit_uart || (page >= 4'h2 && page <= 4'h6);
    wire [2:0] idx = (page == 4'h0) ? 3'd0 : hit_uart ? 3'd1 : page[2:0];
    reg  [2:0] sel;
    reg        busy, err_rsp, sel_err;
    assign m_ready = !busy && (!known || d_ready[idx]);
    wire fire = m_valid && m_ready;
    assign d_valid = (m_valid && !busy && known) ? (7'b1 << idx) : 7'b0;
    always @* begin
        if (sel_err) begin
            m_rsp_valid = err_rsp; m_rsp_rdata = 32'd0; m_rsp_error = 1'b1;
        end else begin
            m_rsp_valid = d_rsp_valid[sel];
            m_rsp_rdata = d_rsp_rdata[sel*32 +: 32];
            m_rsp_error = d_rsp_error[sel];
        end
        m_rsp_valid = m_rsp_valid && busy;
    end
    always @(posedge clk) begin
        if (!resetn) begin
            busy <= 1'b0; sel <= 3'd0; err_rsp <= 1'b0; sel_err <= 1'b0;
        end else begin
            err_rsp <= fire && !known;
            if (fire) begin busy <= 1'b1; sel <= idx; sel_err <= !known; end
            else if (m_rsp_valid) busy <= 1'b0;
        end
    end
endmodule
