`timescale 1ns/1ps
// Firmware uses STATUS-ready followed by TX_DATA. HELLO can change the
// selected transport between those two MMIO instructions.
module tb_uart_active_transition;
    reg clk=0, resetn=0;
    always #5 clk=~clk;
    reg req_valid=0, req_write=0;
    reg [31:0] req_addr=0, req_wdata=0;
    wire req_ready, rsp_valid, rsp_error, net_tx_valid;
    wire [31:0] rsp_rdata;
    wire [7:0] net_tx_data;
    reg net_active=0, net_tx_ready=0;
    integer network_transfers=0;
    uart_mmio #(.CLK_HZ(1000), .BAUD(100), .NET_ENABLE(1)) dut (
        .clk(clk), .resetn(resetn), .req_valid(req_valid), .req_write(req_write),
        .req_size(2'd2), .req_addr(req_addr), .req_wdata(req_wdata), .req_wstrb(4'hf),
        .req_ready(req_ready), .rsp_valid(rsp_valid), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
        .uart_rx(1'b1), .uart_tx(), .uart_irq(), .net_active(net_active),
        .net_rx_data(8'd0), .net_rx_valid(1'b0), .net_rx_ready(),
        .net_tx_data(net_tx_data), .net_tx_valid(net_tx_valid), .net_tx_ready(net_tx_ready));
    always @(posedge clk) begin
        if (resetn && rsp_valid && rsp_error)
            $fatal(1, "STATUS-ready / HELLO / TX_DATA generated bus error");
        if (net_tx_valid && net_tx_ready) begin
            network_transfers=network_transfers+1;
            if (net_tx_data != 8'h42) $fatal(1, "wrong transition byte");
        end
    end
    initial begin
        repeat(3) @(negedge clk); resetn=1;
        @(negedge clk); req_valid=1; req_addr=8;
        @(negedge clk); req_valid=0;
        if (!rsp_valid || !rsp_rdata[0]) $fatal(1, "serial STATUS should be ready");
        @(negedge clk);
        // Exactly the state possible when inactive startup mirroring filled
        // the network FIFO, then a HELLO binds the session.
        net_active=1;
        req_valid=1; req_write=1; req_addr=0; req_wdata=8'h42;
        fork
            begin
                repeat(10) @(negedge clk); net_tx_ready=1;
            end
            begin
                @(posedge clk); while(!req_ready) @(posedge clk);
                @(negedge clk); req_valid=0;
                while(!rsp_valid) @(negedge clk);
                if (rsp_error) $fatal(1, "transition write returned error");
            end
        join
        repeat(3) @(negedge clk);
        if (network_transfers != 1) $fatal(1, "transition byte lost or duplicated");
        $display("PASS UART active transition preserves polled TX write");
        $finish;
    end
    initial begin #10000; $fatal(1, "timeout"); end
endmodule
