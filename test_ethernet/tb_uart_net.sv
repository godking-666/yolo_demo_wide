`timescale 1ns/1ps
module tb_uart_net;
    reg clk=0,resetn=0;
    always #5 clk=~clk;
    reg req_valid=0,req_write=0;
    reg [1:0] req_size=2;
    reg [31:0] req_addr=0,req_wdata=0;
    wire req_ready,rsp_valid,rsp_error,uart_tx,irq;
    wire [31:0] rsp_rdata;
    reg active=0,rxvalid=0,txready=0;
    reg [7:0] rxdata=8'h42;
    wire rxready,txvalid;
    wire [7:0] txdata;
    integer ntx=0,nrx=0;
    reg [7:0] last_tx;
    uart_mmio #(.CLK_HZ(1000),.BAUD(100),.NET_ENABLE(1)) dut (
        .clk(clk),.resetn(resetn),.req_valid(req_valid),.req_write(req_write),
        .req_size(req_size),.req_addr(req_addr),.req_wdata(req_wdata),.req_wstrb(4'hf),
        .req_ready(req_ready),.rsp_valid(rsp_valid),.rsp_rdata(rsp_rdata),.rsp_error(rsp_error),
        .uart_rx(1'b1),.uart_tx(uart_tx),.uart_irq(irq),.net_active(active),
        .net_rx_data(rxdata),.net_rx_valid(rxvalid),.net_rx_ready(rxready),
        .net_tx_data(txdata),.net_tx_valid(txvalid),.net_tx_ready(txready));
    always @(posedge clk) begin
        if(txvalid) begin ntx=ntx+1; last_tx=txdata; end
        if(rxready && rxvalid) nrx=nrx+1;
    end
    task access(input bit wr,input [31:0] addr,input [31:0] data,
                output [31:0] result,output bit err);
        begin
            @(negedge clk); while(!req_ready) @(negedge clk);
            req_valid=1; req_write=wr; req_addr=addr; req_wdata=data;
            @(negedge clk); req_valid=0;
            while(!rsp_valid) @(negedge clk);
            result=rsp_rdata; err=rsp_error;
            @(negedge clk);
        end
    endtask
    reg [31:0] result; reg err;
    initial begin
        #25; resetn=1;
        access(0,8,0,result,err);
        if(err || !result[0]) $fatal(1,"inactive UART must not wait for network");
        access(1,0,8'h55,result,err);
        if(err || ntx!=1 || last_tx!=8'h55) $fatal(1,"startup mirror missing");
        active=1;
        access(0,8,0,result,err);
        if(err || result[0]) $fatal(1,"network TX backpressure missing");
        @(negedge clk); req_valid=1; req_write=1; req_addr=0; req_wdata=8'h99;
        repeat(4) begin
            @(negedge clk);
            if(req_ready || rsp_valid || ntx!=1) $fatal(1,"blocked network write must wait");
        end
        req_valid=0;
        txready=1;
        access(1,0,8'h66,result,err);
        if(err || ntx!=2 || last_tx!=8'h66) $fatal(1,"network TX still UART throttled");
        access(1,0,8'h77,result,err);
        if(err || ntx!=3 || last_tx!=8'h77) $fatal(1,"second network TX missing");
        rxvalid=1;
        access(0,8,0,result,err);
        if(err || !result[2] || nrx!=0) $fatal(1,"status consumed RX byte");
        access(0,4,0,result,err);
        if(err || result!=8'h42 || nrx!=1) $fatal(1,"RX read must pop once");
        rxvalid=0;
        access(0,8,0,result,err);
        if(result[2]) $fatal(1,"empty RX status");
        resetn=0; #20; resetn=1; active=0;
        access(0,8,0,result,err);
        if(err || !result[0] || result[2]) $fatal(1,"reset did not restore serial mode");
        $display("PASS UART/network MMIO selection, readiness, bytes, reset"); $finish;
    end
    initial begin #100000; $fatal(1,"timeout"); end
endmodule
