`timescale 1ns/1ps
module tb_eth_e2e;
    reg clk=0,rx_clk=0;
    always #4 clk=~clk;
    always #3.7 rx_clk=~rx_clk;
    reg resetn=0,link_resetn=0;
    wire core_resetn=resetn & link_resetn;
    reg [31:0] epoch=32'h01020304;
    reg [7:0] gmii_rxd=0;
    reg gmii_rx_dv=0,gmii_rx_er=0;
    wire [7:0] gmii_txd;
    wire gmii_tx_en;
    wire app_rx_valid,app_rx_last,app_rx_ready;
    wire [7:0] app_rx_data;
    wire [15:0] app_rx_length,app_rx_src_port;
    wire [47:0] app_rx_src_mac;
    wire [31:0] app_rx_src_ip;
    wire app_tx_valid,app_tx_last,app_tx_ready;
    wire [7:0] app_tx_data;
    wire [15:0] app_tx_length,app_tx_dst_port;
    wire [47:0] app_tx_dst_mac;
    wire [31:0] app_tx_dst_ip;
    wire to_cpu_valid,from_cpu_ready,session_active;
    wire [7:0] to_cpu_data;
    reg to_cpu_ready=1,from_cpu_valid=0;
    reg [7:0] from_cpu_data=0;
    eth_udp_core core(.clk(clk),.resetn(core_resetn),.rx_clk(rx_clk),.rx_resetn(core_resetn),
        .gmii_rxd(gmii_rxd),.gmii_rx_dv(gmii_rx_dv),.gmii_rx_er(gmii_rx_er),
        .gmii_txd(gmii_txd),.gmii_tx_en(gmii_tx_en),
        .app_rx_valid(app_rx_valid),.app_rx_data(app_rx_data),.app_rx_last(app_rx_last),
        .app_rx_length(app_rx_length),.app_rx_src_mac(app_rx_src_mac),.app_rx_src_ip(app_rx_src_ip),
        .app_rx_src_port(app_rx_src_port),.app_rx_ready(app_rx_ready),
        .app_tx_valid(app_tx_valid),.app_tx_data(app_tx_data),.app_tx_last(app_tx_last),
        .app_tx_length(app_tx_length),.app_tx_dst_mac(app_tx_dst_mac),.app_tx_dst_ip(app_tx_dst_ip),
        .app_tx_dst_port(app_tx_dst_port),.app_tx_ready(app_tx_ready));
    eth_stream_transport #(.FLUSH_CYCLES(64),.RETRY_CYCLES(8000)) transport(.*);
    reg [7:0] stimulus[0:65535];
    integer tx_file,cpu_file,cpu_count=0,tx_count=0,gap=100;
    reg tx_active=0;
    always @(posedge clk) begin
        if (to_cpu_valid && to_cpu_ready) begin
            $fwrite(cpu_file,"%02x",to_cpu_data); cpu_count=cpu_count+1;
        end
        #1;
        if (gmii_tx_en) begin
            if(!tx_active) begin
                if(gap<12) $fatal(1,"short IFG");
                tx_active=1; $fwrite(tx_file,"TX ");
            end
            gap=0; $fwrite(tx_file,"%02x",gmii_txd);
        end else if(tx_active) begin
            tx_active=0; gap=1; tx_count=tx_count+1; $fwrite(tx_file,"\n");
        end else gap=gap+1;
    end
    task wait_clocks(input integer count);
        begin repeat(count) @(negedge clk); end
    endtask
    task send_frame(input integer offset,input integer length);
        integer k;
        begin
            for(k=0;k<length;k=k+1) begin
                @(negedge rx_clk); gmii_rx_dv=1; gmii_rxd=stimulus[offset+k];
            end
            @(negedge rx_clk); gmii_rx_dv=0; gmii_rxd=0;
        end
    endtask
    task send_cpu(input integer offset,input integer length);
        integer k;
        begin
            for(k=0;k<length;k=k+1) begin
                @(negedge clk); while(!from_cpu_ready) @(negedge clk);
                from_cpu_valid=1; from_cpu_data=stimulus[offset+k];
                @(posedge clk); @(negedge clk); from_cpu_valid=0;
            end
        end
    endtask
    task check_cpu(input integer count);
        begin
            if(cpu_count!=count) $fatal(1,"CPU byte count %0d != %0d",cpu_count,count);
        end
    endtask
    initial begin
        tx_file=$fopen("e2e_tx.log","w"); cpu_file=$fopen("e2e_cpu.log","w");
        $readmemh("e2e_vectors.hex",stimulus,0,`E2E_VECTOR_LAST);
        wait_clocks(6); resetn=1; link_resetn=1; wait_clocks(10);
        `include "e2e_cases.vh"
        $fclose(tx_file); $fclose(cpu_file);
        $display("E2E_SIM_PASS CPU_BYTES=%0d TX_FRAMES=%0d",cpu_count,tx_count); $finish;
    end
    initial begin #20000000; $fatal(1,"E2E timeout"); end
endmodule
