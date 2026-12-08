`timescale 1ns/1ps
// Single-outstanding SRAM-like MMIO bridge, CPU clock -> peripheral clock.
//
// Request/response bundles use closed-loop, held-data mailboxes. Only the
// toggle controls pass through synchronisers. The request bundle is stable
// from CPU acceptance until completion has returned to the CPU. The response
// bundle is stable from peripheral completion until the NEXT completion.
// Constrain both bundles with explicit datapath max-delay constraints.
//
// c_resetn and p_resetn MUST share their asynchronous assertion source. Release
// each reset synchronously in its own clock domain. Independent one-sided
// resets during a transaction are not supported. A common reset cancels it.
//
// A request is accepted once at valid && ready. There is no response-ready:
// c_rsp_valid is a one-CPU-cycle completion pulse, consumed unconditionally.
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

    // Keep a full response pulse between completion and the next acceptance.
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
                        // Some peripherals can respond on their acceptance
                        // edge. Consume that response here instead of losing
                        // its pulse while moving to P_WAIT.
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
