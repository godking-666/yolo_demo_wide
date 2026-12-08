`timescale 1ns/1ps
module tb_eth_byte_fifo;
    reg wclk=0,rclk=0,rstn=0;
    always #3.7 wclk=~wclk;
    always #5.3 rclk=~rclk;
    reg wvalid=0,rready=0;
    reg [7:0] wdata=0;
    wire wready,rvalid;
    wire [7:0] rdata;
    eth_byte_fifo #(.AW(3)) dut(wclk,rstn,wdata,wvalid,wready,rclk,rstn,rdata,rvalid,rready);
    integer sent=0,got=0,round=0,cycles=0;
    reg run=0;
    always @(negedge wclk) begin
        wvalid=run && sent<2000 && ($urandom_range(0,4)!=0);
        wdata=sent[7:0];
    end
    always @(posedge wclk) if(rstn && wvalid && wready) sent=sent+1;
    always @(negedge rclk) rready=run && ($urandom_range(0,3)==0);
    always @(posedge rclk) if(rstn && rvalid && rready) begin
        if(rdata!==got[7:0]) $fatal(1,"FIFO data mismatch got=%h expected=%h",rdata,got[7:0]);
        got=got+1;
    end
    initial begin
        #40 rstn=1; run=1;
        wait(got==100); // reset with queued data, then start a fresh epoch
        @(negedge wclk); run=0; rstn=0;
        #70; sent=0; got=0; rstn=1; run=1;
        wait(got==2000);
        #100;
        if(rvalid) $fatal(1,"FIFO not empty");
        $display("PASS async FIFO ordering, stalls, wrap and reset"); $finish;
    end
    initial begin #1000000; $fatal(1,"timeout"); end
endmodule
