`timescale 1ns / 1ps

// 类 SRAM 的 MMIO:每个 req_valid && req_ready 沿产生一次副作用。
// 00 TX_DATA(写)、04 RX_DATA(读)、08 STATUS(读)、0c CONTROL(命令 / 读为 0)。
// CONTROL bit8 置 RX 中断使能,bit9 清除(清除优先);低位写 1 清零不变。
// TX 忙时写入返回总线错误。RX 读锁存队头,只弹出一次。
module uart_mmio #(
    parameter integer CLK_HZ = 93_750_000,
    parameter integer BAUD = 115_200,
    parameter integer RSP_DELAY_CYCLES = 0,
    parameter integer NET_ENABLE = 0
) (
    input wire clk, resetn,
    input wire req_valid, req_write,
    input wire [1:0] req_size,
    input wire [31:0] req_addr, req_wdata,
    input wire [3:0] req_wstrb,
    output wire req_ready, rsp_valid,
    output wire [31:0] rsp_rdata,
    output wire rsp_error,
    input wire uart_rx,
    output wire uart_tx,
    output wire uart_irq,
    input wire net_active,
    input wire [7:0] net_rx_data,
    input wire net_rx_valid,
    output wire net_rx_ready,
    output wire [7:0] net_tx_data,
    output wire net_tx_valid,
    input wire net_tx_ready
);
    localparam [1:0] TX_DATA = 2'd0, RX_DATA = 2'd1,
                     STATUS = 2'd2, CONTROL = 2'd3;
    reg pending;
    reg [31:0] response_data;
    reg response_error, frame_error_status, overflow_status;
    reg rx_irq_enable;
    wire tx_ready, tx_busy, serial_tx_ready, serial_tx_busy;
    wire [7:0] rx_data, fifo_data, serial_fifo_data;
    wire rx_valid, frame_error, fifo_empty, fifo_full, overflow;
    wire serial_fifo_empty, serial_fifo_full;
    wire req_fire, access_valid, tx_send, fifo_pop, clear_frame, clear_overflow;
    wire use_net = (NET_ENABLE != 0) && net_active;
    assign tx_ready = use_net ? net_tx_ready : serial_tx_ready;
    assign tx_busy = use_net ? !net_tx_ready : serial_tx_busy;
    assign fifo_data = use_net ? net_rx_data : serial_fifo_data;
    assign fifo_empty = use_net ? !net_rx_valid : serial_fifo_empty;
    assign fifo_full = use_net ? !net_rx_ready && net_rx_valid : serial_fifo_full;
    assign net_rx_ready = use_net && fifo_pop;
    assign net_tx_data = req_wdata[7:0];
    // 网口 HELLO 之前,把接收的 UART 字节同时镜像出去,不影响原有串口模式。
    // 一旦网口会话绑定,MMIO 由网口就绪信号控制,任何字节都不能丢。
    assign net_tx_valid = (NET_ENABLE != 0) && tx_send;
    wire [4:0] fifo_count;
    wire irq_control_write;
    wire [31:0] status_word;

    // HELLO 可能恰好发生在软件读 STATUS 和写 TX 之间,切换到网口。
    // 这时把这次写挂起,直到网口 FIFO 有空位;绝不能把合法的轮询 / 写入竞争
    // 变成 CPU 总线错误。原有的串口忙错误保持不变。
    wire net_tx_wait = use_net && req_valid && req_write && access_valid &&
                       req_addr[3:2] == TX_DATA && req_wstrb[0] && !net_tx_ready;
    assign req_ready = resetn && !pending && !net_tx_wait;
    assign req_fire = req_valid && req_ready;
    // 零延迟时仍通过 pending 在接收沿之后应答。不要在板上的响应路径
    // 推断出一个装常数的计数器 / 比较器。
    generate
        if (RSP_DELAY_CYCLES <= 0) begin : g_no_rsp_delay
            assign rsp_valid = pending;
        end else begin : g_rsp_delay
            // 把常数加法加宽,覆盖最大的有符号整数。
            localparam integer WAIT_WIDTH = (RSP_DELAY_CYCLES <= 1) ? 1 :
                                            $clog2(RSP_DELAY_CYCLES + 64'd1);
            localparam [WAIT_WIDTH-1:0] WAIT_INITIAL = RSP_DELAY_CYCLES;
            reg [WAIT_WIDTH-1:0] wait_count;
            assign rsp_valid = pending && (wait_count == 0);
            always @(posedge clk or negedge resetn) begin
                if (!resetn)
                    wait_count <= {WAIT_WIDTH{1'b0}};
                else if (req_fire)
                    wait_count <= WAIT_INITIAL;
                else if (pending && wait_count != 0)
                    wait_count <= wait_count - 1'b1;
            end
        end
    endgenerate
    assign rsp_rdata = response_data;
    assign rsp_error = rsp_valid && response_error;
    assign access_valid = (req_addr[31:4] == 0) && (req_size != 2'd3) &&
                          ((req_size == 2'd0) ||
                           (req_size == 2'd1 && !req_addr[0]) ||
                           (req_size == 2'd2 && req_addr[1:0] == 0));
    assign tx_send = req_fire && access_valid && req_write &&
                     req_addr[3:2] == TX_DATA && req_wstrb[0] && tx_ready;
    assign fifo_pop = req_fire && access_valid && !req_write &&
                      req_addr[3:2] == RX_DATA && req_addr[1:0] == 0 && !fifo_empty;
    assign clear_frame = req_fire && access_valid && req_write &&
                         req_addr[3:2] == CONTROL && req_wstrb[0] && req_wdata[0];
    assign clear_overflow = req_fire && access_valid && req_write &&
                            req_addr[3:2] == CONTROL && req_wstrb[0] && req_wdata[1];
    assign irq_control_write = req_fire && access_valid && req_write &&
                               req_addr[3:2] == CONTROL && req_wstrb[1];
    // 中断由 FIFO 占用数保持,直到软件读空;不要用 rx_valid。
    assign uart_irq = rx_irq_enable && !fifo_empty;
    assign status_word = {24'd0, uart_irq, rx_irq_enable, overflow_status, frame_error_status,
                          fifo_full, !fifo_empty, tx_busy, tx_ready};

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .resetn(resetn), .tx_data(req_wdata[7:0]),
        .tx_valid(tx_send && serial_tx_ready), .tx(uart_tx),
        .tx_busy(serial_tx_busy), .tx_ready(serial_tx_ready)
    );
    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_rx (
        .clk(clk), .resetn(resetn), .rx(uart_rx), .rx_data(rx_data),
        .rx_valid(rx_valid), .frame_error(frame_error), .rx_busy()
    );
    uart_rx_fifo u_fifo (
        .clk(clk), .resetn(resetn && !use_net), .wr_en(rx_valid && !use_net), .write_data(rx_data),
        .rd_en(fifo_pop && !use_net), .read_data(serial_fifo_data), .empty(serial_fifo_empty),
        .full(serial_fifo_full), .count(fifo_count), .overflow(overflow)
    );

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            pending <= 1'b0;
            response_data <= 32'd0;
            response_error <= 1'b0;
            frame_error_status <= 1'b0;
            overflow_status <= 1'b0;
            rx_irq_enable <= 1'b0;
        end else begin
            // 新事件优先于同时发生的软件写 1 清零。
            frame_error_status <= (frame_error && !use_net) || (frame_error_status && !clear_frame);
            overflow_status <= overflow || (overflow_status && !clear_overflow);
            if (irq_control_write) begin
                if (req_wdata[9]) rx_irq_enable <= 1'b0;
                else if (req_wdata[8]) rx_irq_enable <= 1'b1;
            end
            if (rsp_valid) pending <= 1'b0;
            if (req_fire) begin
                pending <= 1'b1;
                response_data <= 32'd0;
                response_error <= !access_valid;
                if (access_valid) begin
                    case (req_addr[3:2])
                        TX_DATA: response_error <= !req_write || (req_wstrb[0] && !tx_ready);
                        RX_DATA: begin
                            response_data <= {24'd0, fifo_data};
                            response_error <= req_write;
                        end
                        STATUS: begin
                            response_data <= status_word;
                            response_error <= req_write;
                        end
                        CONTROL: begin end // 命令见上;读回为 0
                    endcase
                end
            end
        end
    end
endmodule
