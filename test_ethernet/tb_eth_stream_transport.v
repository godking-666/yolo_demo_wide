`timescale 1ns/1ps
module tb_eth_stream_transport;
    reg clk=0;
    always #4 clk=~clk;
    reg resetn=0;
    reg [31:0] epoch=32'h10203040;
    reg app_rx_valid=0, app_rx_last=0;
    reg [7:0] app_rx_data=0;
    reg [15:0] app_rx_length=0;
    reg [47:0] app_rx_src_mac=48'h020000000001;
    reg [31:0] app_rx_src_ip=32'hc0a80101;
    reg [15:0] app_rx_src_port=16'd49001;
    wire app_rx_ready, app_tx_valid, app_tx_last;
    wire [7:0] app_tx_data;
    wire [15:0] app_tx_length, app_tx_dst_port;
    wire [47:0] app_tx_dst_mac;
    wire [31:0] app_tx_dst_ip;
    reg app_tx_ready=0, tx_enable=1;
    wire to_cpu_valid, from_cpu_ready, session_active;
    wire [7:0] to_cpu_data;
    reg to_cpu_ready=0, from_cpu_valid=0;
    reg [7:0] from_cpu_data=0;
    localparam [47:0] PEER_MAC=48'h020000000001;
    localparam [31:0] PEER_IP=32'hc0a80101, SESSION=32'h11223344;
    localparam [15:0] PEER_PORT=16'd49001;
    eth_stream_transport #(.FLUSH_CYCLES(1200), .RETRY_CYCLES(2000)) dut (.*);

    reg [7:0] packet [0:1100];
    reg [7:0] captured [0:65535];
    reg [15:0] captured_len [0:63];
    reg [7:0] cpu_captured [0:8191];
    integer packets=0, tx_index=0, cpu_count=0, cycles=0;
    reg was_stalled=0;
    reg [7:0] stalled_data;
    reg stalled_last;
    reg [15:0] stalled_length;
    reg [47:0] stalled_mac;
    reg [31:0] stalled_ip;
    reg [15:0] stalled_port;

    task check;
        input condition;
        input [8*160-1:0] description;
        begin
            if (condition !== 1'b1) begin
                $display("FAIL %0s at cycle %0d", description, cycles);
                $fatal(1);
            end
        end
    endtask

    always @(negedge clk) begin
        app_tx_ready <= tx_enable && ((cycles % 3) != 0);
    end
    always @(posedge clk) begin
        cycles = cycles+1;
        if (cycles > 100000) $fatal(1, "global timeout");
        if (!resetn) begin
            was_stalled <= 0;
            tx_index = 0;
        end else begin
            if (was_stalled) begin
                check(app_tx_valid && app_tx_data == stalled_data && app_tx_last == stalled_last
                      && app_tx_length == stalled_length && app_tx_dst_mac == stalled_mac
                      && app_tx_dst_ip == stalled_ip && app_tx_dst_port == stalled_port,
                      "TX signals changed under backpressure");
            end
            was_stalled <= app_tx_valid && !app_tx_ready;
            stalled_data <= app_tx_data; stalled_last <= app_tx_last;
            stalled_length <= app_tx_length; stalled_mac <= app_tx_dst_mac;
            stalled_ip <= app_tx_dst_ip; stalled_port <= app_tx_dst_port;
            if (app_tx_valid && app_tx_ready) begin
                check(packets < 64 && tx_index < 1024, "TX capture overflow");
                check(app_tx_dst_mac == PEER_MAC && app_tx_dst_ip == PEER_IP && app_tx_dst_port == PEER_PORT,
                      "TX peer metadata mismatch");
                captured[packets*1024+tx_index] = app_tx_data;
                tx_index = tx_index+1;
                if (app_tx_last) begin
                    check(tx_index == app_tx_length, "TX length/last mismatch");
                    captured_len[packets] = tx_index;
                    packets = packets+1;
                    tx_index = 0;
                end
            end
            if (to_cpu_valid && to_cpu_ready) begin
                cpu_captured[cpu_count] = to_cpu_data;
                cpu_count = cpu_count+1;
            end
        end
    end

    function [31:0] word_at;
        input integer p;
        input integer index;
        begin word_at = {captured[p*1024+index], captured[p*1024+index+1],
                         captured[p*1024+index+2], captured[p*1024+index+3]}; end
    endfunction

    task make_packet;
        input [7:0] kind;
        input [31:0] sess, sequence_num, ack, ep;
        input integer length;
        integer k;
        begin
            packet[0]=8'h59; packet[1]=8'h4e; packet[2]=8'h45; packet[3]=8'h54;
            packet[4]=1; packet[5]=kind; packet[6]=length>>8; packet[7]=length;
            {packet[8],packet[9],packet[10],packet[11]}=sess;
            {packet[12],packet[13],packet[14],packet[15]}=sequence_num;
            {packet[16],packet[17],packet[18],packet[19]}=ack;
            {packet[20],packet[21],packet[22],packet[23]}=ep;
            for(k=0;k<length;k=k+1) packet[24+k]=(k^8'h5a);
        end
    endtask

    task send_packet;
        input integer actual_bytes, declared_bytes;
        input [47:0] mac;
        input [31:0] ip;
        input [15:0] port;
        integer k;
        begin
            for(k=0;k<actual_bytes;k=k+1) begin
                @(negedge clk);
                app_rx_valid=1; app_rx_data=packet[k]; app_rx_last=(k==actual_bytes-1);
                app_rx_length=declared_bytes;
                app_rx_src_mac=mac; app_rx_src_ip=ip; app_rx_src_port=port;
                @(posedge clk);
                while(!app_rx_ready) @(posedge clk);
            end
            @(negedge clk);
            app_rx_valid=0; app_rx_last=0;
            repeat(3) @(negedge clk);
        end
    endtask

    task send_normal;
        input integer n;
        begin send_packet(n,n,PEER_MAC,PEER_IP,PEER_PORT); end
    endtask

    task push_byte;
        input [7:0] value;
        begin
            @(negedge clk); from_cpu_valid=1; from_cpu_data=value;
            @(posedge clk); while(!from_cpu_ready) @(posedge clk);
            @(negedge clk); from_cpu_valid=0;
        end
    endtask

    task wait_packets;
        input integer count;
        integer timeout;
        begin
            timeout=0;
            while(packets<count && timeout<10000) begin @(negedge clk); timeout=timeout+1; end
            check(packets>=count, "waiting for outgoing packet");
        end
    endtask

    task wait_ready;
        integer timeout;
        begin
            timeout=0;
            while(!from_cpu_ready && timeout<5000) begin @(negedge clk); timeout=timeout+1; end
            check(from_cpu_ready, "waiting for outbound ACK release");
        end
    endtask

    integer p, first_boot, second_boot, before_packets, before_cpu, k, out_packet, timeout;
    initial begin
        repeat(5) @(negedge clk); resetn=1;
        push_byte("B"); push_byte("O"); push_byte("O"); push_byte("T");
        repeat(1250) @(negedge clk);
        check(!session_active && packets==0 && !from_cpu_ready, "inactive BOOT buffer");

        make_packet(1,SESSION,0,0,0,0); packet[4]=2; send_normal(24);
        check(!session_active, "wrong HELLO version accepted");
        make_packet(1,SESSION,0,0,0,0); send_packet(23,24,PEER_MAC,PEER_IP,PEER_PORT);
        check(!session_active, "truncated HELLO accepted");
        make_packet(1,SESSION,0,0,0,0); send_normal(24);
        wait_packets(2);
        check(session_active && captured[5]==4 && word_at(0,20)==epoch, "HELLO_ACK handshake");
        first_boot=1;
        check(captured[first_boot*1024+5]==2 && captured_len[first_boot]==28
              && word_at(first_boot,12)==0 && word_at(first_boot,8)==SESSION, "startup DATA header");
        check({captured[1048],captured[1049],captured[1050],captured[1051]}==32'h424f4f54,
              "startup BOOT bytes lost");
        wait_packets(3); second_boot=2;
        for(k=0;k<28;k=k+1)
            check(captured[first_boot*1024+k]==captured[second_boot*1024+k], "lost ACK retransmit mismatch");

        make_packet(3,SESSION,0,1,epoch,0); send_packet(24,24,PEER_MAC^1,PEER_IP,PEER_PORT);
        check(!from_cpu_ready, "wrong MAC ACK accepted");
        send_packet(24,24,PEER_MAC,PEER_IP^1,PEER_PORT);
        check(!from_cpu_ready, "wrong IP ACK accepted");
        send_packet(24,24,PEER_MAC,PEER_IP,PEER_PORT+1);
        check(!from_cpu_ready, "wrong port ACK accepted");
        make_packet(3,SESSION+1,0,1,epoch,0); send_normal(24);
        check(!from_cpu_ready, "wrong session ACK accepted");
        make_packet(3,SESSION,0,1,epoch+1,0); send_normal(24);
        check(!from_cpu_ready, "wrong epoch ACK accepted");
        make_packet(3,SESSION,0,9,epoch,0); send_normal(24);
        check(!from_cpu_ready, "future ACK accepted");
        make_packet(3,SESSION,0,1,epoch,0); send_normal(24); wait_ready;
        send_normal(24);
        check(dut.outbound_seq==1, "duplicate ACK advanced outbound sequence twice");

        before_packets=packets;
        make_packet(1,SESSION+1,0,0,0,0); send_normal(24);
        repeat(50) @(negedge clk);
        check(packets==before_packets && dut.session_id==SESSION, "different session took ownership");
        make_packet(1,SESSION,0,0,0,0); send_packet(24,24,PEER_MAC,PEER_IP,PEER_PORT+1);
        repeat(50) @(negedge clk);
        check(packets==before_packets, "same session wrong peer HELLO accepted");
        send_normal(24); wait_packets(before_packets+1);
        check(captured[before_packets*1024+5]==4 && dut.outbound_seq==1,
              "heartbeat HELLO resets state");

        make_packet(2,SESSION,0,1,epoch,3);
        packet[24]="a"; packet[25]="b"; packet[26]="c";
        send_normal(27);
        check(to_cpu_valid && cpu_count==0 && dut.expected_seq==0, "CPU backpressure not honored");
        before_packets=packets;
        send_normal(27); wait_packets(before_packets+1);
        check(captured[before_packets*1024+5]==3 && word_at(before_packets,16)==0,
              "in-flight duplicate wrongly acknowledged consumed");
        packet[24]="X"; packet[25]="Y"; packet[26]="Z";
        send_packet(27,27,PEER_MAC,PEER_IP,PEER_PORT+1);
        check(to_cpu_data=="a", "wrong peer overwrote retained receive buffer");
        before_packets=packets;
        @(negedge clk); to_cpu_ready=1;
        @(negedge clk); to_cpu_ready=0;
        repeat(11) @(negedge clk);
        check(cpu_count==1 && dut.expected_seq==0, "partial CPU consume advanced ACK");
        to_cpu_ready=1;
        repeat(5) @(negedge clk); to_cpu_ready=0;
        wait_packets(before_packets+1);
        check(cpu_count==3 && {cpu_captured[0],cpu_captured[1],cpu_captured[2]}==24'h616263,
              "retained payload corruption or duplicate delivery");
        check(word_at(before_packets,16)==1, "CPU completion ACK missing");
        before_packets=packets;
        make_packet(2,SESSION,0,1,epoch,3); send_normal(27);
        wait_packets(before_packets+1);
        check(word_at(before_packets,16)==1 && !to_cpu_valid && cpu_count==3,
              "completed duplicate delivered twice");
        before_packets=packets;
        make_packet(2,SESSION,5,1,epoch,3); send_normal(27);
        wait_packets(before_packets+1);
        check(word_at(before_packets,16)==1 && !to_cpu_valid, "future packet accepted");

        before_packets=packets;
        make_packet(2,SESSION,1,1,epoch,3); send_packet(26,27,PEER_MAC,PEER_IP,PEER_PORT);
        make_packet(2,SESSION,1,1,epoch,0); send_normal(24);
        make_packet(2,SESSION,1,1,epoch,3); packet[0]=0; send_normal(27);
        make_packet(2,SESSION,1,1,epoch,3); send_packet(27,28,PEER_MAC,PEER_IP,PEER_PORT);
        repeat(100) @(negedge clk);
        check(packets==before_packets && !to_cpu_valid, "malformed DATA was ACKed or delivered");

        push_byte(8'h55); repeat(1250) @(negedge clk);
        wait_packets(before_packets+1); out_packet=before_packets;
        check(captured[out_packet*1024+5]==2 && word_at(out_packet,12)==1,
              "next outbound sequence incorrect");
        make_packet(3,SESSION,0,2,epoch,0); packet[0]=0; send_normal(24);
        check(!from_cpu_ready, "malformed packet acknowledged outbound DATA");
        make_packet(2,SESSION,1,2,epoch,6); send_normal(30); wait_ready;
        check(to_cpu_valid && dut.outbound_seq==2, "DATA piggyback ACK not accepted");
        before_cpu=cpu_count;
        @(negedge clk); to_cpu_ready=1;
        repeat(8) @(negedge clk); to_cpu_ready=0;
        check(cpu_count==before_cpu+6 && dut.expected_seq==2, "second inbound payload missing");
        repeat(100) @(negedge clk);

        // Full 1000-byte frame. Push one byte per clock so the size limit,
        // rather than the flush timer, closes the packet.
        before_packets=packets;
        for(k=0;k<1000;k=k+1) begin
            @(negedge clk); from_cpu_valid=1; from_cpu_data=k^8'ha6;
            @(posedge clk); check(from_cpu_ready, "1000-byte fill stalled early");
        end
        @(negedge clk); from_cpu_valid=0;
        wait_packets(before_packets+1);
        check(captured_len[before_packets]==1024 && word_at(before_packets,12)==2,
              "maximum payload framing");
        for(k=0;k<1000;k=k+1)
            check(captured[before_packets*1024+24+k]==((k^8'ha6)&255), "maximum payload corruption");
        // Heartbeat cannot clear an outstanding DATA packet.
        make_packet(1,SESSION,0,0,0,0); send_normal(24);
        check(!from_cpu_ready && dut.outbound_pending, "HELLO discarded unacknowledged DATA");
        make_packet(3,SESSION,0,3,epoch,0); send_normal(24); wait_ready;

        // Validate the full inbound limit and reject a packet one byte over it.
        before_cpu=cpu_count;
        make_packet(2,SESSION,2,3,epoch,1001); send_normal(1025);
        check(!to_cpu_valid && dut.expected_seq==2, "oversize inbound DATA accepted");
        make_packet(2,SESSION,2,3,epoch,1000); send_normal(1024);
        check(to_cpu_valid && cpu_count==before_cpu, "maximum inbound payload was not buffered");
        @(negedge clk); to_cpu_ready=1;
        repeat(1001) @(negedge clk); to_cpu_ready=0;
        check(cpu_count==before_cpu+1000 && dut.expected_seq==3, "maximum inbound length");
        for(k=0;k<1000;k=k+1)
            check(cpu_captured[before_cpu+k]==((k^8'h5a)&255), "maximum inbound payload corruption");
        repeat(100) @(negedge clk);

        // Receive an ACK while an outgoing retry is stalled. Retained RAM must
        // not be reused until that retry finishes, even after ACK acceptance.
        before_packets=packets;
        push_byte(8'hc3); repeat(1250) @(negedge clk);
        wait_packets(before_packets+1);
        tx_enable=0;
        timeout=0;
        while(!(dut.send_active && dut.send_type==2) && timeout<3000) begin
            @(negedge clk); timeout=timeout+1;
        end
        check(dut.send_active && dut.send_type==2, "retry did not start");
        make_packet(3,SESSION,0,4,epoch,0); send_normal(24);
        check(dut.outbound_acked && !from_cpu_ready, "ACK during retry freed active TX RAM");
        repeat(20) @(negedge clk);
        tx_enable=1;
        wait_packets(before_packets+2); wait_ready;
        check(captured[(before_packets+1)*1024+24]==8'hc3 && dut.outbound_seq==4,
              "ACK during retry corrupted payload or sequence");

        // A reset discards the old session/sequence space. Old epoch packets
        // cannot activate it; the new HELLO gets the new epoch and saved BOOT.
        @(negedge clk); resetn=0;
        repeat(5) @(negedge clk); epoch=epoch+1; resetn=1;
        push_byte("N"); push_byte("E"); push_byte("W");
        make_packet(2,SESSION,0,0,epoch-1,3); send_normal(27);
        check(!session_active && !to_cpu_valid, "stale DATA activated reset session");
        before_packets=packets;
        make_packet(1,SESSION,0,0,0,0); send_normal(24);
        wait_packets(before_packets+1);
        check(captured[before_packets*1024+5]==4 && word_at(before_packets,20)==epoch
              && word_at(before_packets,16)==0, "post-reset HELLO epoch/ACK");
        wait_packets(before_packets+2);
        check(word_at(before_packets+1,12)==0 && captured_len[before_packets+1]==27
              && captured[(before_packets+1)*1024+24]=="N", "post-reset BOOT/sequence");
        make_packet(2,SESSION,0,1,epoch-1,3); send_normal(27);
        check(!to_cpu_valid && !from_cpu_ready, "old epoch affected new session");
        make_packet(3,SESSION,0,1,epoch,0); send_normal(24); wait_ready;
        $display("PASS eth_stream_transport: handshake, startup buffering, duplicate DATA/ACK, lost ACK retry, CPU/TX backpressure, peer/session/epoch binding, malformed lengths, maximum payload, reset recovery (%0d cycles)", cycles);
        $finish;
    end
endmodule
