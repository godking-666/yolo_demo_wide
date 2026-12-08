`timescale 1ns/1ps
// 只允许一个在途访问的类 SRAM MMIO 桥,CPU 时钟 -> 外设时钟。
//
// 请求 / 响应包都用闭环、数据保持型邮箱,只有翻转控制信号经过同步器。
// 请求包从 CPU 接收那一刻起保持稳定,直到完成信号回到 CPU;
// 响应包从外设完成那一刻起保持稳定,直到「下一次」完成。
// 两个数据包都要在约束里显式加 datapath max-delay。
//
// c_resetn 和 p_resetn 必须来自同一个异步置位源,各自在本时钟域同步释放。
// 不支持在事务进行中单侧复位;两侧同时复位会取消该事务。
//
// 请求在 valid && ready 时被接收一次。没有响应 ready:
// c_rsp_valid 是一个 CPU 周期宽的完成脉冲,无条件被消费。
module demo_mmio_cdc (
    input  wire        c_clk,
    input  wire        c_resetn,
    input  wire        c_valid,
    input  wire        c_write,
    input  wire [1:0]  c_size,
    input  wire [31:0] c_addr,
    input  wire [31:0] c_wdata,
    input  wire [3:0]  c_wstrb,
    output wire        c_ready,
    output reg         c_rsp_valid,
    (* syn_preserve = 1 *) output reg [31:0] c_rsp_rdata,
    (* syn_preserve = 1 *) output reg        c_rsp_error,

    input  wire        p_clk,
    input  wire        p_resetn,
    output wire        p_valid,
    output wire        p_write,
    output wire [1:0]  p_size,
    output wire [31:0] p_addr,
    output wire [31:0] p_wdata,
    output wire [3:0]  p_wstrb,
    input  wire        p_ready,
    input  wire        p_rsp_valid,
    input  wire [31:0] p_rsp_rdata,
    input  wire        p_rsp_error
);
    reg c_busy;
    (* syn_preserve = 1 *) reg        c_req_write;
    (* syn_preserve = 1 *) reg [1:0]  c_req_size;
    (* syn_preserve = 1 *) reg [31:0] c_req_addr;
    (* syn_preserve = 1 *) reg [31:0] c_req_wdata;
    (* syn_preserve = 1 *) reg [3:0]  c_req_wstrb;
    (* syn_preserve = 1 *) reg        c_req_tgl;
    (* syn_preserve = 1, async_reg = "true" *) reg [2:0] c_ack_sync;

    (* syn_preserve = 1 *) reg [31:0] p_rsp_data_hold;
    (* syn_preserve = 1 *) reg        p_rsp_error_hold;
    (* syn_preserve = 1 *) reg        p_ack_tgl;
    (* syn_preserve = 1, async_reg = "true" *) reg [2:0] p_req_sync;
    reg p_seen_tgl;

    (* syn_preserve = 1 *) reg        p_req_write;
    (* syn_preserve = 1 *) reg [1:0]  p_req_size;
    (* syn_preserve = 1 *) reg [31:0] p_req_addr;
    (* syn_preserve = 1 *) reg [31:0] p_req_wdata;
    (* syn_preserve = 1 *) reg [3:0]  p_req_wstrb;

    localparam [1:0] P_IDLE = 2'd0, P_SEND = 2'd1, P_WAIT = 2'd2;
    reg [1:0] p_state;

    // 完成和下一次接收之间保留一个完整的响应脉冲。
    assign c_ready = c_resetn && !c_busy && !c_rsp_valid;
    assign p_valid = p_resetn && (p_state == P_SEND);
    assign p_write = p_req_write;
    assign p_size  = p_req_size;
    assign p_addr  = p_req_addr;
    assign p_wdata = p_req_wdata;
    assign p_wstrb = p_req_wstrb;

    always @(posedge c_clk or negedge c_resetn) begin
        if (!c_resetn) begin
            c_busy <= 1'b0;
            c_req_write <= 1'b0;
            c_req_size <= 2'd0;
            c_req_addr <= 32'd0;
            c_req_wdata <= 32'd0;
            c_req_wstrb <= 4'd0;
            c_req_tgl <= 1'b0;
            c_ack_sync <= 3'b000;
            c_rsp_valid <= 1'b0;
            c_rsp_rdata <= 32'd0;
            c_rsp_error <= 1'b0;
        end else begin
            c_ack_sync <= {c_ack_sync[1:0], p_ack_tgl};
            c_rsp_valid <= 1'b0;
            if (c_valid && c_ready) begin
                c_busy <= 1'b1;
                c_req_write <= c_write;
                c_req_size <= c_size;
                c_req_addr <= c_addr;
                c_req_wdata <= c_wdata;
                c_req_wstrb <= c_wstrb;
                c_req_tgl <= !c_req_tgl;
            end else if (c_busy && (c_ack_sync[2] == c_req_tgl)) begin
                c_busy <= 1'b0;
                c_rsp_rdata <= p_rsp_data_hold;
                c_rsp_error <= p_rsp_error_hold;
                c_rsp_valid <= 1'b1;
            end
        end
    end

    always @(posedge p_clk or negedge p_resetn) begin
        if (!p_resetn) begin
            p_req_sync <= 3'b000;
            p_seen_tgl <= 1'b0;
            p_ack_tgl <= 1'b0;
            p_rsp_data_hold <= 32'd0;
            p_rsp_error_hold <= 1'b0;
            p_req_write <= 1'b0;
            p_req_size <= 2'd0;
            p_req_addr <= 32'd0;
            p_req_wdata <= 32'd0;
            p_req_wstrb <= 4'd0;
            p_state <= P_IDLE;
        end else begin
            p_req_sync <= {p_req_sync[1:0], c_req_tgl};
            case (p_state)
                P_IDLE: begin
                    if (p_req_sync[2] != p_seen_tgl) begin
                        p_seen_tgl <= p_req_sync[2];
                        p_req_write <= c_req_write;
                        p_req_size <= c_req_size;
                        p_req_addr <= c_req_addr;
                        p_req_wdata <= c_req_wdata;
                        p_req_wstrb <= c_req_wstrb;
                        p_state <= P_SEND;
                    end
                end
                P_SEND: begin
                    if (p_ready) begin
                        // 有些外设在接收那一拍就给出响应。
                        // 在这里直接消费这个响应,
                        // 免得转到 P_WAIT 时丢掉它的脉冲。
                        if (p_rsp_valid) begin
                            p_rsp_data_hold <= p_rsp_rdata;
                            p_rsp_error_hold <= p_rsp_error;
                            p_ack_tgl <= p_seen_tgl;
                            p_state <= P_IDLE;
                        end else begin
                            p_state <= P_WAIT;
                        end
                    end
                end
                P_WAIT: begin
                    if (p_rsp_valid) begin
                        p_rsp_data_hold <= p_rsp_rdata;
                        p_rsp_error_hold <= p_rsp_error;
                        p_ack_tgl <= p_seen_tgl;
                        p_state <= P_IDLE;
                    end
                end
                default: p_state <= P_IDLE;
            endcase
        end
    end
endmodule
