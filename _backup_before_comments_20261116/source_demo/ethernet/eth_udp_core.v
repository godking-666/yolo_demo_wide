`timescale 1ns/1ps
// Small store-and-forward Ethernet/ARP/IPv4/UDP endpoint, 1 Gb/s GMII.
// RX RAM ownership: rx_clk writes only while req_toggle == ack_sync2.
// A complete frame publishes req_toggle; all RAM/length bits stay unchanged
// until clk finishes parsing/delivering and returns ack_toggle. The two-flop
// toggle synchronizers provide settling time before the other side uses RAM.
// Drop a whole arriving frame when busy; the application supplies retransmission.
// No VLAN, IP options, fragments, or zero-payload UDP. IPv4 UDP TX checksum = 0.
module eth_udp_core #(
    parameter [47:0] LOCAL_MAC = 48'h02_50_41_4e_47_55,
    parameter [31:0] LOCAL_IP = 32'hc0a8010b,
    parameter [15:0] LOCAL_PORT = 16'd8000,
    parameter integer MAX_PAYLOAD = 1024
) (
    input wire clk, resetn,
    input wire rx_clk, rx_resetn,
    input wire [7:0] gmii_rxd,
    input wire gmii_rx_dv, gmii_rx_er,
    output reg [7:0] gmii_txd,
    output reg gmii_tx_en,
    output wire app_rx_valid,
    output wire [7:0] app_rx_data,
    output wire app_rx_last,
    output reg [15:0] app_rx_length,
    output reg [47:0] app_rx_src_mac,
    output reg [31:0] app_rx_src_ip,
    output reg [15:0] app_rx_src_port,
    input wire app_rx_ready,
    input wire app_tx_valid,
    input wire [7:0] app_tx_data,
    input wire app_tx_last,
    input wire [15:0] app_tx_length,
    input wire [47:0] app_tx_dst_mac,
    input wire [31:0] app_tx_dst_ip,
    input wire [15:0] app_tx_dst_port,
    output wire app_tx_ready
) /* synthesis syn_hier = "fixed" */;
    localparam integer RX_CAPACITY = MAX_PAYLOAD + 64;
    localparam integer RX_AW = $clog2(RX_CAPACITY);
    localparam integer TX_AW = (MAX_PAYLOAD <= 1) ? 1 : $clog2(MAX_PAYLOAD);
    localparam integer TX_FRAME_AW = $clog2(MAX_PAYLOAD + 64);
    (* syn_ramstyle = "select_ram" *) reg [7:0] tx_mem [0:MAX_PAYLOAD-1];

    function [31:0] crc_byte;
        input [31:0] crc;
        input [7:0] data;
        reg [31:0] c;
        integer k;
        begin
            c = crc ^ {24'd0, data};
            for (k=0; k<8; k=k+1)
                c = c[0] ? ((c >> 1) ^ 32'hedb88320) : (c >> 1);
            crc_byte = c;
        end
    endfunction
    function [15:0] fold_sum;
        input [31:0] sum;
        reg [31:0] folded;
        begin
            folded = {16'd0,sum[15:0]} + {16'd0,sum[31:16]};
            folded = {16'd0,folded[15:0]} + {16'd0,folded[31:16]};
            fold_sum = folded[15:0];
        end
    endfunction

    // Integration contract: both resets assert from the same asynchronous
    // source, and each is independently synchronized on release in its domain.
    // Do not combine the already-synchronized resets between clock domains.
    (* syn_preserve = 1 *) reg rx_req_toggle, rx_ack_toggle;
    (* syn_preserve = 1, async_reg = "true" *) reg rx_ack_sync1, rx_ack_sync2;
    (* syn_preserve = 1, async_reg = "true" *) reg rx_req_sync1, rx_req_sync2;
    reg [15:0] rx_frame_bytes;
    reg [15:0] rx_write_count;
    reg [3:0] rx_preamble;
    reg [31:0] rx_crc;
    reg rx_active, rx_discard, rx_frame_error;
    wire rx_mailbox_busy = rx_req_toggle != rx_ack_sync2;

    always @(posedge rx_clk or negedge rx_resetn) begin
        if (!rx_resetn) begin
            rx_ack_sync1 <= 0; rx_ack_sync2 <= 0;
            rx_req_toggle <= 0; rx_frame_bytes <= 0;
            rx_write_count <= 0; rx_preamble <= 0;
            rx_crc <= 32'hffffffff;
            rx_active <= 0; rx_discard <= 0; rx_frame_error <= 0;
        end else begin
            rx_ack_sync1 <= rx_ack_toggle;
            rx_ack_sync2 <= rx_ack_sync1;
            if (!gmii_rx_dv) begin
                if (rx_active && !rx_discard && !rx_frame_error &&
                    rx_write_count >= 16'd64 && rx_crc == 32'hdebb20e3) begin
                    rx_frame_bytes <= rx_write_count;
                    rx_req_toggle <= ~rx_req_toggle;
                end
                rx_active <= 0; rx_discard <= 0; rx_preamble <= 0;
                rx_write_count <= 0; rx_crc <= 32'hffffffff;
                rx_frame_error <= 0;
            end else if (!rx_discard) begin
                if (!rx_active) begin
                    if (rx_mailbox_busy || gmii_rx_er) begin
                        rx_discard <= 1;
                    end else if (gmii_rxd == 8'h55) begin
                        if (rx_preamble < 7) rx_preamble <= rx_preamble + 1'b1;
                    end else if (gmii_rxd == 8'hd5 && rx_preamble == 7) begin
                        rx_active <= 1;
                    end else begin
                        rx_discard <= 1;
                    end
                end else begin
                    rx_frame_error <= rx_frame_error | gmii_rx_er;
                    if (rx_write_count < RX_CAPACITY) begin
                        rx_write_count <= rx_write_count + 1'b1;
                        rx_crc <= crc_byte(rx_crc, gmii_rxd);
                    end else begin
                        rx_discard <= 1;
                    end
                end
            end
        end
    end

    localparam R_IDLE=0, R_PARSE=1, R_CHECK=2, R_APP=3, R_ARP=4, R_RELEASE=5;
    reg [2:0] rstate;
    reg [15:0] parse_index, receive_size, app_index, ip_length;
    reg [335:0] header;
    reg [7:0] checksum_hi;
    reg [31:0] ip_sum, udp_sum;
    wire [15:0] rx_read_address = rstate == R_APP ? (16'd42 + app_index) : parse_index;
    // Keep a fixed RAM output boundary for the clock-qualified CDC bundle
    // constraint. Both parser and application paths traverse u_rx_ram/rdata.
    // Match the original write branch exactly: errored frames are still
    // captured here, then rejected by the completed-frame validation.
    wire rx_ram_write = rx_resetn && gmii_rx_dv && !rx_discard &&
                        rx_active && (rx_write_count < RX_CAPACITY);
    wire [7:0] rx_ram_data;
    eth_udp_rx_ram #(.DEPTH(RX_CAPACITY), .AW(RX_AW)) u_rx_ram (
        .wclk(rx_clk), .we(rx_ram_write),
        .waddr(rx_write_count[RX_AW-1:0]), .wdata(gmii_rxd),
        .raddr(rx_read_address[RX_AW-1:0]), .rdata(rx_ram_data));
    // Check the full logical index before narrowing the physical RAM address.
    wire [7:0] rx_byte;
    assign rx_byte = rx_read_address < RX_CAPACITY ?
        rx_ram_data : 8'd0;
    // header byte 0 occupies [335:328], byte 41 occupies [7:0].
    wire [47:0] h_dst_mac = header[335:288];
    wire [47:0] h_src_mac = header[287:240];
    wire [15:0] h_ethertype = header[239:224];
    wire [7:0] h_version_ihl = header[223:216];
    wire [15:0] h_fragment = header[175:160];
    wire [7:0] h_ttl = header[159:152];
    wire [7:0] h_protocol = header[151:144];
    wire [31:0] h_src_ip = header[127:96];
    wire [31:0] h_dst_ip = header[95:64];
    wire [15:0] h_src_port = header[63:48];
    wire [15:0] h_dst_port = header[47:32];
    wire [15:0] h_udp_length = header[31:16];
    wire [15:0] h_udp_checksum = header[15:0];
    wire [31:0] udp_complete_sum = udp_sum + {16'd0,h_src_ip[31:16]} +
        {16'd0,h_src_ip[15:0]} + {16'd0,h_dst_ip[31:16]} +
        {16'd0,h_dst_ip[15:0]} + 32'd17 + {16'd0,h_udp_length};
    reg arp_pending;
    reg [47:0] arp_peer_mac;
    reg [31:0] arp_peer_ip;
    wire arp_take;

    assign app_rx_valid = resetn && rstate == R_APP;
    assign app_rx_data = rx_byte;
    assign app_rx_last = app_index == app_rx_length - 1'b1;

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            rx_req_sync1 <= 0; rx_req_sync2 <= 0; rx_ack_toggle <= 0;
            rstate <= R_IDLE; parse_index <= 0; receive_size <= 0;
            app_index <= 0; ip_length <= 0; header <= 0;
            checksum_hi <= 0; ip_sum <= 0; udp_sum <= 0;
            app_rx_length <= 0; app_rx_src_mac <= 0;
            app_rx_src_ip <= 0; app_rx_src_port <= 0;
            arp_pending <= 0; arp_peer_mac <= 0; arp_peer_ip <= 0;
        end else begin
            rx_req_sync1 <= rx_req_toggle;
            rx_req_sync2 <= rx_req_sync1;
            if (arp_take) arp_pending <= 0;
            case (rstate)
                R_IDLE: if (rx_req_sync2 != rx_ack_toggle) begin
                    // Length is bundled with the stable, exclusively owned RAM.
                    receive_size <= rx_frame_bytes;
                    parse_index <= 0; header <= 0; ip_length <= 0;
                    ip_sum <= 0; udp_sum <= 0; checksum_hi <= 0;
                    rstate <= R_PARSE;
                end
                R_PARSE: begin
                    if (parse_index < 42) header <= {header[327:0],rx_byte};
                    if (parse_index == 16) ip_length[15:8] <= rx_byte;
                    if (parse_index == 17) ip_length[7:0] <= rx_byte;
                    if (!parse_index[0]) checksum_hi <= rx_byte;
                    if (parse_index >= 14 && parse_index < 34 && parse_index[0])
                        ip_sum <= ip_sum + {16'd0,checksum_hi,rx_byte};
                    if (parse_index >= 34 && parse_index < {1'b0,ip_length} + 17'd14) begin
                        if (parse_index[0])
                            udp_sum <= udp_sum + {16'd0,checksum_hi,rx_byte};
                        else if (parse_index == {1'b0,ip_length} + 17'd13)
                            udp_sum <= udp_sum + {16'd0,rx_byte,8'd0};
                    end
                    if (parse_index == receive_size - 16'd5) rstate <= R_CHECK;
                    else parse_index <= parse_index + 1'b1;
                end
                R_CHECK: begin
                    if (h_ethertype == 16'h0806 &&
                        (h_dst_mac == LOCAL_MAC || h_dst_mac == 48'hffffffffffff) &&
                        header[223:208] == 16'h0001 && // Ethernet hardware type
                        header[207:192] == 16'h0800 && // IPv4 protocol type
                        header[191:176] == 16'h0604 && // address sizes
                        header[175:160] == 16'h0001 && // ARP request
                        header[31:0] == LOCAL_IP) begin
                        rstate <= R_ARP;
                    end else if (h_ethertype == 16'h0800 && h_dst_mac == LOCAL_MAC &&
                        h_version_ihl == 8'h45 && (h_fragment & 16'hbfff) == 0 &&
                        h_ttl != 0 && h_protocol == 8'd17 && h_dst_ip == LOCAL_IP &&
                        h_dst_port == LOCAL_PORT && ip_length >= 29 &&
                        {1'b0,ip_length} + 17'd18 <= {1'b0,receive_size} &&
                        h_udp_length == ip_length - 16'd20 &&
                        h_udp_length >= 9 && h_udp_length <= MAX_PAYLOAD + 8 &&
                        fold_sum(ip_sum) == 16'hffff &&
                        (h_udp_checksum == 0 || fold_sum(udp_complete_sum) == 16'hffff)) begin
                        app_rx_length <= h_udp_length - 16'd8;
                        app_rx_src_mac <= h_src_mac;
                        app_rx_src_ip <= h_src_ip;
                        app_rx_src_port <= h_src_port;
                        app_index <= 0; rstate <= R_APP;
                    end else rstate <= R_RELEASE;
                end
                R_APP: if (app_rx_ready) begin
                    if (app_rx_last) rstate <= R_RELEASE;
                    else app_index <= app_index + 1'b1;
                end
                R_ARP: if (!arp_pending) begin
                    arp_peer_mac <= header[159:112]; // ARP sender hardware
                    arp_peer_ip <= header[111:80];   // ARP sender protocol
                    arp_pending <= 1; rstate <= R_RELEASE;
                end
                R_RELEASE: begin
                    rx_ack_toggle <= rx_req_sync2;
                    rstate <= R_IDLE;
                end
                default: rstate <= R_IDLE;
            endcase
        end
    end

    localparam T_IDLE=0, T_FILL=1, T_DROP=2, T_PRE=3, T_DATA=4, T_FCS=5, T_IFG=6;
    reg [2:0] tstate;
    reg [15:0] tx_length, tx_write_index, tx_frame_length, tx_ident;
    reg [TX_FRAME_AW-1:0] tx_index;
    reg [47:0] tx_peer_mac;
    reg [31:0] tx_peer_ip;
    reg [15:0] tx_peer_port;
    reg tx_arp;
    reg [3:0] tx_phase;
    reg [31:0] tx_crc, tx_fcs;
    reg [7:0] tx_byte;
    // Byte selection/RAM read and CRC are separate timing stages. The last
    // preamble cycle fills this stage, then DATA consumes/refills it every
    // cycle. This adds no gap to the on-wire frame or its FCS.
    (* syn_preserve = 1 *) reg [7:0] tx_byte_q;
    (* syn_preserve = 1 *) reg tx_byte_last_q;
    wire [15:0] tx_ip_length = tx_length + 16'd28;
    wire [15:0] tx_udp_length = tx_length + 16'd8;
    wire [15:0] tx_payload_read_address = tx_index - 16'd42;
    wire [31:0] tx_ip_sum = 32'h0000c511 + {16'd0,tx_ip_length} +
        {16'd0,tx_ident} + {16'd0,LOCAL_IP[31:16]} + {16'd0,LOCAL_IP[15:0]} +
        {16'd0,tx_peer_ip[31:16]} + {16'd0,tx_peer_ip[15:0]};
    wire [15:0] tx_ip_checksum = ~fold_sum(tx_ip_sum);
    wire [31:0] tx_crc_next = crc_byte(tx_crc,tx_byte_q);
    assign arp_take = tstate == T_IDLE && arp_pending;
    assign app_tx_ready = resetn &&
        ((tstate == T_IDLE && !arp_pending) || tstate == T_FILL || tstate == T_DROP);

    always @* begin
        tx_byte = 0;
        if (tx_index < 42) begin
            // Fixed field slices avoid wide variable barrel selectors driven
            // by the frame counter. Header decode only needs its low six bits.
            case (tx_index[5:0])
                 0: tx_byte=tx_peer_mac[47:40];
                 1: tx_byte=tx_peer_mac[39:32];
                 2: tx_byte=tx_peer_mac[31:24];
                 3: tx_byte=tx_peer_mac[23:16];
                 4: tx_byte=tx_peer_mac[15:8];
                 5: tx_byte=tx_peer_mac[7:0];
                 6: tx_byte=LOCAL_MAC[47:40];
                 7: tx_byte=LOCAL_MAC[39:32];
                 8: tx_byte=LOCAL_MAC[31:24];
                 9: tx_byte=LOCAL_MAC[23:16];
                10: tx_byte=LOCAL_MAC[15:8];
                11: tx_byte=LOCAL_MAC[7:0];
                12: tx_byte=8'h08;
                13: tx_byte=tx_arp ? 8'h06 : 8'h00;
                14: tx_byte=tx_arp ? 8'h00 : 8'h45;
                15: tx_byte=tx_arp ? 8'h01 : 8'h00;
                16: tx_byte=tx_arp ? 8'h08 : tx_ip_length[15:8];
                17: tx_byte=tx_arp ? 8'h00 : tx_ip_length[7:0];
                18: tx_byte=tx_arp ? 8'h06 : tx_ident[15:8];
                19: tx_byte=tx_arp ? 8'h04 : tx_ident[7:0];
                20: tx_byte=tx_arp ? 8'h00 : 8'h40;
                21: tx_byte=tx_arp ? 8'h02 : 8'h00;
                22: tx_byte=tx_arp ? LOCAL_MAC[47:40] : 8'd64;
                23: tx_byte=tx_arp ? LOCAL_MAC[39:32] : 8'd17;
                24: tx_byte=tx_arp ? LOCAL_MAC[31:24] : tx_ip_checksum[15:8];
                25: tx_byte=tx_arp ? LOCAL_MAC[23:16] : tx_ip_checksum[7:0];
                26: tx_byte=tx_arp ? LOCAL_MAC[15:8] : LOCAL_IP[31:24];
                27: tx_byte=tx_arp ? LOCAL_MAC[7:0] : LOCAL_IP[23:16];
                28: tx_byte=tx_arp ? LOCAL_IP[31:24] : LOCAL_IP[15:8];
                29: tx_byte=tx_arp ? LOCAL_IP[23:16] : LOCAL_IP[7:0];
                30: tx_byte=tx_arp ? LOCAL_IP[15:8] : tx_peer_ip[31:24];
                31: tx_byte=tx_arp ? LOCAL_IP[7:0] : tx_peer_ip[23:16];
                32: tx_byte=tx_arp ? tx_peer_mac[47:40] : tx_peer_ip[15:8];
                33: tx_byte=tx_arp ? tx_peer_mac[39:32] : tx_peer_ip[7:0];
                34: tx_byte=tx_arp ? tx_peer_mac[31:24] : LOCAL_PORT[15:8];
                35: tx_byte=tx_arp ? tx_peer_mac[23:16] : LOCAL_PORT[7:0];
                36: tx_byte=tx_arp ? tx_peer_mac[15:8] : tx_peer_port[15:8];
                37: tx_byte=tx_arp ? tx_peer_mac[7:0] : tx_peer_port[7:0];
                38: tx_byte=tx_arp ? tx_peer_ip[31:24] : tx_udp_length[15:8];
                39: tx_byte=tx_arp ? tx_peer_ip[23:16] : tx_udp_length[7:0];
                40: tx_byte=tx_arp ? tx_peer_ip[15:8] : 8'h00;
                41: tx_byte=tx_arp ? tx_peer_ip[7:0] : 8'h00;
                default: tx_byte=0;
            endcase
        end else if (!tx_arp && tx_payload_read_address<tx_length &&
                     tx_payload_read_address<MAX_PAYLOAD)
            tx_byte=tx_mem[tx_payload_read_address[TX_AW-1:0]];
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            tstate<=T_IDLE; tx_length<=0; tx_write_index<=0; tx_index<=0;
            tx_frame_length<=0; tx_ident<=0; tx_peer_mac<=0; tx_peer_ip<=0;
            tx_peer_port<=0; tx_arp<=0; tx_phase<=0;
            tx_crc<=32'hffffffff; tx_fcs<=0; gmii_txd<=0; gmii_tx_en<=0;
            tx_byte_q<=0; tx_byte_last_q<=0;
        end else begin
            gmii_tx_en <= 0; gmii_txd <= 0;
            case (tstate)
                T_IDLE: begin
                    tx_phase<=0; tx_index<=0; tx_crc<=32'hffffffff;
                    if (arp_pending) begin
                        tx_peer_mac<=arp_peer_mac; tx_peer_ip<=arp_peer_ip;
                        tx_arp<=1; tx_frame_length<=60; tstate<=T_PRE;
                    end else if (app_tx_valid) begin
                        if (app_tx_length == 0 || app_tx_length > MAX_PAYLOAD) begin
                            tstate <= app_tx_last ? T_IDLE : T_DROP;
                        end else begin
                            tx_mem[{TX_AW{1'b0}}]<=app_tx_data; tx_write_index<=1;
                            tx_length<=app_tx_length; tx_peer_mac<=app_tx_dst_mac;
                            tx_peer_ip<=app_tx_dst_ip; tx_peer_port<=app_tx_dst_port;
                            tx_frame_length <= app_tx_length < 18 ? 16'd60 : app_tx_length+16'd42;
                            tx_ident<=tx_ident+1'b1; tx_arp<=0;
                            if (app_tx_last)
                                tstate <= app_tx_length == 1 ? T_PRE : T_IDLE;
                            else tstate <= app_tx_length == 1 ? T_DROP : T_FILL;
                        end
                    end
                end
                T_FILL: if (app_tx_valid) begin
                    if (tx_write_index < MAX_PAYLOAD)
                        tx_mem[tx_write_index[TX_AW-1:0]]<=app_tx_data;
                    tx_write_index<=tx_write_index+1'b1;
                    if (app_tx_last)
                        tstate <= tx_write_index+1'b1 == tx_length ? T_PRE : T_IDLE;
                    else if (tx_write_index+1'b1 == tx_length) tstate<=T_DROP;
                end
                T_DROP: if (app_tx_valid && app_tx_last) tstate<=T_IDLE;
                T_PRE: begin
                    gmii_tx_en<=1;
                    gmii_txd<=tx_phase == 7 ? 8'hd5 : 8'h55;
                    if (tx_phase == 7) begin
                        tstate<=T_DATA; tx_phase<=0;
                        tx_byte_q<=tx_byte; tx_byte_last_q<=0; tx_index<=1;
                    end
                    else tx_phase<=tx_phase+1'b1;
                end
                T_DATA: begin
                    gmii_tx_en<=1; gmii_txd<=tx_byte_q;
                    tx_crc<=tx_crc_next;
                    if (tx_byte_last_q) begin
                        tx_fcs<=~tx_crc_next; tx_phase<=0; tstate<=T_FCS;
                    end else begin
                        tx_byte_q<=tx_byte;
                        tx_byte_last_q<=tx_index == tx_frame_length-1'b1;
                        tx_index<=tx_index+1'b1;
                    end
                end
                T_FCS: begin
                    gmii_tx_en<=1; gmii_txd<=tx_fcs[7:0]; tx_fcs<={8'd0,tx_fcs[31:8]};
                    if (tx_phase == 3) begin tstate<=T_IFG; tx_phase<=0; end
                    else tx_phase<=tx_phase+1'b1;
                end
                T_IFG: begin
                    if (tx_phase == 11) tstate<=T_IDLE;
                    else tx_phase<=tx_phase+1'b1;
                end
                default: tstate<=T_IDLE;
            endcase
        end
    end
endmodule

// Distributed packet RAM with a preserved hierarchy boundary. No read register
// is added: the parent owns the CDC handshake and complete-address range guard.
module eth_udp_rx_ram #(
    parameter integer DEPTH = 1088,
    parameter integer AW = $clog2(DEPTH)
) (
    input wire wclk, we,
    input wire [AW-1:0] waddr,
    input wire [7:0] wdata,
    input wire [AW-1:0] raddr,
    output wire [7:0] rdata
) /* synthesis syn_hier = "fixed" */;
    (* syn_ramstyle = "select_ram" *) reg [7:0] mem [0:DEPTH-1];
    always @(posedge wclk)
        if (we) mem[waddr] <= wdata;
    assign rdata = mem[raddr];
endmodule
