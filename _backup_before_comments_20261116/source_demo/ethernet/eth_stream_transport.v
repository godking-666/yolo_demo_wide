`timescale 1ns/1ps
// Reliable, full-duplex stop-and-wait byte stream carried in UDP payloads.
// See eth_stream_transport_protocol.txt. All interfaces use clk (125 MHz).
module eth_stream_transport #(
    parameter integer MAX_PAYLOAD = 1024,
    parameter integer FLUSH_CYCLES = 125000,
    parameter integer RETRY_CYCLES = 6250000
) (
    input  wire        clk,
    input  wire        resetn,
    input  wire [31:0] epoch,
    input  wire        app_rx_valid,
    input  wire [7:0]  app_rx_data,
    input  wire        app_rx_last,
    input  wire [15:0] app_rx_length,
    input  wire [47:0] app_rx_src_mac,
    input  wire [31:0] app_rx_src_ip,
    input  wire [15:0] app_rx_src_port,
    output wire        app_rx_ready,
    output wire        app_tx_valid,
    output reg  [7:0]  app_tx_data,
    output wire        app_tx_last,
    output wire [15:0] app_tx_length,
    output wire [47:0] app_tx_dst_mac,
    output wire [31:0] app_tx_dst_ip,
    output wire [15:0] app_tx_dst_port,
    input  wire        app_tx_ready,
    output wire        to_cpu_valid,
    output wire [7:0]  to_cpu_data,
    input  wire        to_cpu_ready,
    input  wire        from_cpu_valid,
    input  wire [7:0]  from_cpu_data,
    output wire        from_cpu_ready,
    (* syn_preserve = 1 *) output reg session_active
) /* synthesis syn_hier = "fixed" */;
    localparam integer BODY_BYTES = (MAX_PAYLOAD < 1024) ? MAX_PAYLOAD-24 : 1000;
    localparam integer RAM_AW = (BODY_BYTES > 1) ? $clog2(BODY_BYTES) : 1;
    localparam [RAM_AW-1:0] HEADER_OFFSET = 24;
    localparam [7:0] HELLO=8'd1, DATA=8'd2, ACK=8'd3, HELLO_ACK=8'd4;

    reg [31:0] session_id, expected_seq, outbound_seq;
    reg [47:0] peer_mac;
    reg [31:0] peer_ip;
    reg [15:0] peer_port;
    (* syn_ramstyle = "select_ram" *) reg [7:0] receive_mem [0:BODY_BYTES-1];
    (* syn_ramstyle = "select_ram" *) reg [7:0] transmit_mem [0:BODY_BYTES-1];

    // Receive framing/header state is separate from CPU delivery. A duplicate
    // can be checked while the retained packet is blocked at the CPU FIFO.
    reg rx_busy, rx_check, rx_bad, rx_can_store;
    reg [15:0] rx_index, rx_frame_bytes, rx_length, rx_body_length;
    reg [31:0] rx_magic, rx_session, rx_sequence, rx_ack, rx_epoch;
    reg [7:0] rx_version, rx_type;
    reg [47:0] rx_mac;
    reg [31:0] rx_ip;
    reg [15:0] rx_port;
    reg delivering;
    reg [15:0] deliver_index, deliver_length;

    reg [15:0] outbound_count;
    reg outbound_pending, outbound_sent, outbound_need_send, outbound_acked;
    reg [31:0] flush_timer, retry_timer;
    reg hello_pending, ack_pending;

    // Snapshot a complete header at launch: a stalled TX byte and all metadata
    // stay stable even if an RX ACK/HELLO or CPU-consume event occurs meanwhile.
    reg send_active;
    reg [7:0] send_type;
    reg [15:0] send_index, send_body_length;
    reg [31:0] send_session, send_sequence, send_ack, send_epoch;
    reg [47:0] send_mac;
    reg [31:0] send_ip;
    reg [15:0] send_port;

    // Buffer addresses are explicitly RAM-sized; framing and bounds checks
    // retain their full 16-bit lengths. Subtraction modulo 2^RAM_AW yields
    // index-24 for every in-range body byte, including parameterized buffers.
    wire [RAM_AW-1:0] receive_write_addr = rx_index[RAM_AW-1:0] - HEADER_OFFSET;
    wire [RAM_AW-1:0] transmit_read_addr = send_index[RAM_AW-1:0] - HEADER_OFFSET;

    wire same_peer = (rx_mac == peer_mac) && (rx_ip == peer_ip) && (rx_port == peer_port);
    wire header_valid = !rx_bad && (rx_magic == 32'h594e4554) && (rx_version == 8'd1)
                      && (rx_frame_bytes == rx_length) && (rx_length >= 16'd24)
                      && (rx_length <= MAX_PAYLOAD) && (rx_body_length <= BODY_BYTES)
                      && ({1'b0, rx_length} == (17'd24 + {1'b0, rx_body_length}));
    wire bound_packet = session_active && same_peer && (rx_session == session_id)
                      && (rx_epoch == epoch);
    wire data_or_ack = ((rx_type == DATA) && (rx_body_length != 0))
                    || ((rx_type == ACK) && (rx_body_length == 0));

    assign app_rx_ready = resetn && !rx_check;
    assign to_cpu_valid = resetn && delivering;
    assign to_cpu_data = receive_mem[deliver_index[RAM_AW-1:0]];
    assign from_cpu_ready = resetn && !outbound_pending && (outbound_count < BODY_BYTES);
    assign app_tx_valid = resetn && send_active;
    assign app_tx_length = 16'd24 + send_body_length;
    assign app_tx_last = send_active && (send_index == (app_tx_length - 16'd1));
    assign app_tx_dst_mac = send_mac;
    assign app_tx_dst_ip = send_ip;
    assign app_tx_dst_port = send_port;

    always @* begin
        case (send_index)
             0: app_tx_data = 8'h59;
             1: app_tx_data = 8'h4e;
             2: app_tx_data = 8'h45;
             3: app_tx_data = 8'h54;
             4: app_tx_data = 8'd1;
             5: app_tx_data = send_type;
             6: app_tx_data = send_body_length[15:8];
             7: app_tx_data = send_body_length[7:0];
             8: app_tx_data = send_session[31:24];
             9: app_tx_data = send_session[23:16];
            10: app_tx_data = send_session[15:8];
            11: app_tx_data = send_session[7:0];
            12: app_tx_data = send_sequence[31:24];
            13: app_tx_data = send_sequence[23:16];
            14: app_tx_data = send_sequence[15:8];
            15: app_tx_data = send_sequence[7:0];
            16: app_tx_data = send_ack[31:24];
            17: app_tx_data = send_ack[23:16];
            18: app_tx_data = send_ack[15:8];
            19: app_tx_data = send_ack[7:0];
            20: app_tx_data = send_epoch[31:24];
            21: app_tx_data = send_epoch[23:16];
            22: app_tx_data = send_epoch[15:8];
            23: app_tx_data = send_epoch[7:0];
            default: app_tx_data = (send_index < app_tx_length)
                                  ? transmit_mem[transmit_read_addr] : 8'd0;
        endcase
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            session_active <= 1'b0;
            session_id <= 0; expected_seq <= 0; outbound_seq <= 0;
            peer_mac <= 0; peer_ip <= 0; peer_port <= 0;
            rx_busy <= 0; rx_check <= 0; rx_bad <= 0; rx_can_store <= 0;
            rx_index <= 0; rx_frame_bytes <= 0; rx_length <= 0; rx_body_length <= 0;
            rx_magic <= 0; rx_session <= 0; rx_sequence <= 0; rx_ack <= 0; rx_epoch <= 0;
            rx_version <= 0; rx_type <= 0; rx_mac <= 0; rx_ip <= 0; rx_port <= 0;
            delivering <= 0; deliver_index <= 0; deliver_length <= 0;
            outbound_count <= 0; outbound_pending <= 0; outbound_sent <= 0;
            outbound_need_send <= 0; outbound_acked <= 0;
            flush_timer <= 0; retry_timer <= 0;
            hello_pending <= 0; ack_pending <= 0;
            send_active <= 0; send_type <= 0; send_index <= 0; send_body_length <= 0;
            send_session <= 0; send_sequence <= 0; send_ack <= 0; send_epoch <= 0;
            send_mac <= 0; send_ip <= 0; send_port <= 0;
        end else begin
            // Startup text can accumulate before HELLO; the first HELLO never
            // clears it. The integration may drop its inactive UART mirror
            // once this bounded buffer and the CDC FIFO fill.
            if (from_cpu_valid && from_cpu_ready) begin
                transmit_mem[outbound_count[RAM_AW-1:0]] <= from_cpu_data;
                outbound_count <= outbound_count + 16'd1;
                if (outbound_count == BODY_BYTES-1) begin
                    outbound_pending <= 1'b1;
                    outbound_need_send <= 1'b1;
                    flush_timer <= 0;
                end
            end
            if (!outbound_pending && (outbound_count != 0)) begin
                if (flush_timer >= FLUSH_CYCLES-1) begin
                    outbound_pending <= 1'b1;
                    outbound_need_send <= 1'b1;
                    flush_timer <= 0;
                end else begin
                    flush_timer <= flush_timer + 32'd1;
                end
            end else begin
                flush_timer <= 0;
            end
            if (outbound_pending && outbound_sent && !outbound_need_send && !outbound_acked) begin
                if (retry_timer >= RETRY_CYCLES-1) begin
                    outbound_need_send <= 1'b1;
                    retry_timer <= 0;
                end else begin
                    retry_timer <= retry_timer + 32'd1;
                end
            end else begin
                retry_timer <= 0;
            end

            // Do not recycle the data RAM while a retransmission is using it.
            if (outbound_acked && !(send_active && (send_type == DATA))) begin
                outbound_count <= 0;
                outbound_pending <= 0;
                outbound_sent <= 0;
                outbound_need_send <= 0;
                outbound_acked <= 0;
                outbound_seq <= outbound_seq + 32'd1;
                retry_timer <= 0;
            end

            if (send_active) begin
                if (app_tx_ready) begin
                    if (app_tx_last) begin
                        send_active <= 1'b0;
                        if (send_type == DATA) begin
                            outbound_sent <= 1'b1;
                            outbound_need_send <= 1'b0;
                            retry_timer <= 0;
                        end
                    end else begin
                        send_index <= send_index + 16'd1;
                    end
                end
            end else if (session_active) begin
                if (hello_pending || ack_pending ||
                    (outbound_pending && outbound_need_send && !outbound_acked)) begin
                    send_active <= 1'b1;
                    send_index <= 0;
                    send_session <= session_id;
                    send_ack <= expected_seq;
                    send_epoch <= epoch;
                    send_mac <= peer_mac; send_ip <= peer_ip; send_port <= peer_port;
                    if (hello_pending) begin
                        send_type <= HELLO_ACK; send_body_length <= 0; send_sequence <= 0;
                        hello_pending <= 1'b0;
                    end else if (ack_pending) begin
                        send_type <= ACK; send_body_length <= 0; send_sequence <= 0;
                        ack_pending <= 1'b0;
                    end else begin
                        send_type <= DATA; send_body_length <= outbound_count;
                        send_sequence <= outbound_seq;
                    end
                end
            end

            if (delivering && to_cpu_ready) begin
                if (deliver_index == deliver_length-16'd1) begin
                    delivering <= 1'b0;
                    expected_seq <= expected_seq + 32'd1;
                    ack_pending <= 1'b1;
                end else begin
                    deliver_index <= deliver_index + 16'd1;
                end
            end

            if (rx_check) begin
                rx_check <= 1'b0;
                if (header_valid) begin
                    if ((rx_type == HELLO) && (rx_body_length == 0) && (rx_epoch == 0)
                        && (rx_sequence == 0) && (rx_ack == 0)) begin
                        if (!session_active || (same_peer && (rx_session == session_id))) begin
                            if (!session_active) begin
                                session_active <= 1'b1;
                                session_id <= rx_session;
                                peer_mac <= rx_mac; peer_ip <= rx_ip; peer_port <= rx_port;
                            end
                            hello_pending <= 1'b1;
                        end
                    end else if (bound_packet && data_or_ack) begin
                        if (outbound_pending && outbound_sent && !outbound_acked &&
                            (rx_ack == outbound_seq+32'd1)) begin
                            outbound_acked <= 1'b1;
                        end
                        if (rx_type == DATA) begin
                            if ((rx_sequence == expected_seq) && !delivering && rx_can_store) begin
                                delivering <= 1'b1;
                                deliver_index <= 0;
                                deliver_length <= rx_body_length;
                            end else begin
                                // Current expected_seq is a cumulative ACK, never
                                // an acknowledgement of an unconsumed new packet.
                                ack_pending <= 1'b1;
                            end
                        end
                    end
                end
            end

            if (app_rx_valid && app_rx_ready) begin
                if (!rx_busy) begin
                    rx_busy <= !app_rx_last;
                    rx_check <= app_rx_last;
                    rx_index <= 16'd1;
                    rx_frame_bytes <= 16'd1;
                    rx_length <= app_rx_length;
                    rx_mac <= app_rx_src_mac; rx_ip <= app_rx_src_ip; rx_port <= app_rx_src_port;
                    rx_bad <= (app_rx_length < 24) || (app_rx_length > MAX_PAYLOAD);
                    rx_can_store <= !delivering;
                    rx_magic <= {app_rx_data, 24'd0};
                    rx_version <= 0; rx_type <= 0; rx_body_length <= 0;
                    rx_session <= 0; rx_sequence <= 0; rx_ack <= 0; rx_epoch <= 0;
                end else begin
                    if ((app_rx_length != rx_length) || (app_rx_src_mac != rx_mac)
                        || (app_rx_src_ip != rx_ip) || (app_rx_src_port != rx_port)
                        || (rx_index >= MAX_PAYLOAD) || (rx_index >= rx_length)) rx_bad <= 1'b1;
                    case (rx_index)
                         1: rx_magic[23:16] <= app_rx_data;
                         2: rx_magic[15:8] <= app_rx_data;
                         3: rx_magic[7:0] <= app_rx_data;
                         4: rx_version <= app_rx_data;
                         5: rx_type <= app_rx_data;
                         6: rx_body_length[15:8] <= app_rx_data;
                         7: rx_body_length[7:0] <= app_rx_data;
                         8: rx_session[31:24] <= app_rx_data;
                         9: rx_session[23:16] <= app_rx_data;
                        10: rx_session[15:8] <= app_rx_data;
                        11: rx_session[7:0] <= app_rx_data;
                        12: rx_sequence[31:24] <= app_rx_data;
                        13: rx_sequence[23:16] <= app_rx_data;
                        14: rx_sequence[15:8] <= app_rx_data;
                        15: rx_sequence[7:0] <= app_rx_data;
                        16: rx_ack[31:24] <= app_rx_data;
                        17: rx_ack[23:16] <= app_rx_data;
                        18: rx_ack[15:8] <= app_rx_data;
                        19: rx_ack[7:0] <= app_rx_data;
                        20: rx_epoch[31:24] <= app_rx_data;
                        21: rx_epoch[23:16] <= app_rx_data;
                        22: rx_epoch[15:8] <= app_rx_data;
                        23: rx_epoch[7:0] <= app_rx_data;
                        default: if (rx_can_store && (rx_index >= 24) && (rx_index < 24+BODY_BYTES))
                            receive_mem[receive_write_addr] <= app_rx_data;
                    endcase
                    if (rx_index != 16'hffff) rx_index <= rx_index + 16'd1;
                    else rx_bad <= 1'b1;
                    if (app_rx_last) begin
                        rx_busy <= 1'b0;
                        rx_check <= 1'b1;
                        rx_frame_bytes <= rx_index + 16'd1;
                    end
                end
            end
        end
    end
endmodule
