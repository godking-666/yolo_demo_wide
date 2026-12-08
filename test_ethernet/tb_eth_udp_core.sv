`timescale 1ns/1ps
module tb_eth_udp_core;
    reg clk=0, rx_clk=0;
    always #4 clk=~clk;
    always #3.3 rx_clk=~rx_clk;
    reg resetn=0, rx_resetn=0;
    reg [7:0] gmii_rxd=0;
    reg gmii_rx_dv=0, gmii_rx_er=0;
    wire [7:0] gmii_txd;
    wire gmii_tx_en;
    wire app_rx_valid,app_rx_last;
    wire [7:0] app_rx_data;
    wire [15:0] app_rx_length,app_rx_src_port;
    wire [47:0] app_rx_src_mac;
    wire [31:0] app_rx_src_ip;
    reg app_rx_ready=1;
    reg app_tx_valid=0, app_tx_last=0;
    reg [7:0] app_tx_data=0;
    reg [15:0] app_tx_length=0,app_tx_dst_port=9001;
    reg [47:0] app_tx_dst_mac=48'h102030405060;
    reg [31:0] app_tx_dst_ip=32'hc0a80169;
    wire app_tx_ready;
    eth_udp_core dut(.*);
    reg [7:0] stimulus[0:65535];
    integer rx_file,tx_file,rx_packets=0,tx_packets=0,rx_count=0,tx_gap=100;
    reg tx_active=0;
    reg stalled=0;
    reg [7:0] stalled_data;
    reg stalled_last;
    always @(posedge clk) begin
        #1;
        if (!resetn && app_tx_ready !== 1'b0) $fatal(1,"TX ready during reset");
        if (gmii_tx_en) begin
            if (!tx_active) begin
                if(tx_gap<12) $fatal(1,"TX interframe gap too short: %0d",tx_gap);
                tx_active=1; $fwrite(tx_file,"TX ");
            end
            tx_gap=0;
            $fwrite(tx_file,"%02x",gmii_txd);
        end else if (tx_active) begin
            $fwrite(tx_file,"\n"); tx_active=0; tx_packets=tx_packets+1;
            tx_gap=1;
        end else tx_gap=tx_gap+1;
    end
    // Sample the application handshake before the clock edge updates state.
    always @(posedge clk) if (resetn && rx_resetn) begin
        if (stalled && app_rx_valid &&
            (app_rx_data !== stalled_data || app_rx_last !== stalled_last))
            $fatal(1,"RX changed while stalled");
        stalled = app_rx_valid && !app_rx_ready;
        stalled_data=app_rx_data; stalled_last=app_rx_last;
        if (app_rx_valid && app_rx_ready) begin
            if (rx_count==0)
                $fwrite(rx_file,"RX %012x %08x %04x %0d ",app_rx_src_mac,app_rx_src_ip,app_rx_src_port,app_rx_length);
            $fwrite(rx_file,"%02x",app_rx_data);
            rx_count=rx_count+1;
            if (app_rx_last) begin
                if (rx_count != app_rx_length) $fatal(1,"RX length/last mismatch");
                $fwrite(rx_file,"\n"); rx_packets=rx_packets+1; rx_count=0;
            end
        end
    end
    task send_frame(input integer offset,input integer length,input integer error_byte);
        integer k;
        begin
            for(k=0;k<length;k=k+1) begin
                @(negedge rx_clk); gmii_rx_dv=1; gmii_rxd=stimulus[offset+k];
                gmii_rx_er=(k==error_byte);
            end
            @(negedge rx_clk); gmii_rx_dv=0; gmii_rx_er=0; gmii_rxd=0;
        end
    endtask
    task wait_clocks(input integer count);
        begin repeat(count) @(negedge clk); end
    endtask
    task check_counts(input integer rx_expected,input integer tx_expected);
        begin
            wait_clocks(3200);
            if(rx_packets!=rx_expected || tx_packets!=tx_expected)
                $fatal(1,"counts RX=%0d expected=%0d TX=%0d expected=%0d",rx_packets,rx_expected,tx_packets,tx_expected);
        end
    endtask
    task send_app(input integer length,input integer actual,input integer seed,input integer gaps);
        integer k;
        begin
            for(k=0;k<actual;k=k+1) begin
                @(negedge clk);
                while (!app_tx_ready) @(negedge clk);
                app_tx_valid=1; app_tx_data=(seed+k)&255; app_tx_last=(k==actual-1);
                app_tx_length=length;
                // Metadata changes after byte zero must not affect a packet.
                app_tx_dst_mac=k==0 ? 48'h102030405060 : 48'hffffffffffff;
                app_tx_dst_ip=k==0 ? 32'hc0a80169 : 0;
                app_tx_dst_port=k==0 ? 16'd9001 : 0;
                @(posedge clk); #1;
                if (k!=actual-1 && gmii_tx_en) $fatal(1,"partial TX packet escaped");
                @(negedge clk); app_tx_valid=0;
                if(gaps) repeat((k%3)+1) @(negedge clk);
            end
            app_tx_last=0;
        end
    endtask
    initial begin
        rx_file=$fopen("core_rx.log","w"); tx_file=$fopen("core_tx.log","w");
        $readmemh("core_vectors.hex",stimulus,0,`CORE_VECTOR_LAST);
        wait_clocks(6); resetn=1; rx_resetn=1; wait_clocks(10);
        `include "core_cases.vh"
        $fclose(rx_file); $fclose(tx_file);
        $display("CORE_SIM_PASS RX=%0d TX=%0d",rx_packets,tx_packets); $finish;
    end
    initial begin #20000000; $fatal(1,"timeout"); end
endmodule
