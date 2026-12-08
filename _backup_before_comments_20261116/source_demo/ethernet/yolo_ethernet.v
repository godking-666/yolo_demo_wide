`timescale 1ns/1ps
// Network transport for the unchanged YFW1/YPK1/F/YIMG/YBLB firmware protocol.
// PHY stays configured across KEY0. CPU reset cancels both byte FIFOs, UDP
// ownership and the stream session; a new epoch prevents old UDP retransmits
// from being appended to a fresh firmware/model upload.
module yolo_ethernet (
    input wire clk125, cpu_clk, cpu_resetn,
    output wire net_active,
    output wire [7:0] net_rx_data,
    output wire net_rx_valid,
    input wire net_rx_ready,
    input wire [7:0] net_tx_data,
    input wire net_tx_valid,
    output wire net_tx_ready,
    input wire rgmii_rxc, rgmii_rx_ctl,
    input wire [3:0] rgmii_rxd,
    output wire rgmii_txc, rgmii_tx_ctl,
    output wire [3:0] rgmii_txd,
    output wire phy_rstn, phy_mdc,
    inout wire phy_mdio
) /* synthesis syn_hier = "fixed" */;
    wire phy_ready, phy_link, phy_fault;
    eth_phy_init u_phy (.clk(clk125), .restart(1'b0),
        .phy_rstn(phy_rstn), .mdc(phy_mdc), .mdio(phy_mdio),
        .ready(phy_ready), .link_up(phy_link), .fault(phy_fault));

    (* syn_preserve = 1, async_reg = "true" *) reg [2:0] stream_rst_s;
    always @(posedge clk125 or negedge cpu_resetn)
        if (!cpu_resetn) stream_rst_s <= 0;
        else stream_rst_s <= {stream_rst_s[1:0], 1'b1};
    wire stream_resetn = stream_rst_s[2];
    reg [31:0] epoch = 0;
    reg reset_seen = 1;
    always @(posedge clk125) begin
        if (!stream_resetn) reset_seen <= 1;
        else if (reset_seen) begin
            epoch <= (epoch == 32'hffffffff) ? 32'd1 : epoch + 1'b1;
            reset_seen <= 0;
        end
    end

    wire rx_clk;
    wire mac_reset_requestn = cpu_resetn && phy_ready && phy_link;
    (* syn_preserve = 1, async_reg = "true" *) reg [2:0] tx_rst_s, rx_rst_s;
    always @(posedge clk125 or negedge mac_reset_requestn)
        if (!mac_reset_requestn) tx_rst_s <= 0;
        else tx_rst_s <= {tx_rst_s[1:0], 1'b1};
    always @(posedge rx_clk or negedge mac_reset_requestn)
        if (!mac_reset_requestn) rx_rst_s <= 0;
        else rx_rst_s <= {rx_rst_s[1:0], 1'b1};
    wire [7:0] gmii_txd, gmii_rxd;
    wire gmii_tx_en, gmii_rx_dv, gmii_rx_er;
    eth_rgmii_io u_io (.tx_clk(clk125), .tx_resetn(tx_rst_s[2]), .rx_resetn(rx_rst_s[2]),
        .gmii_txd(gmii_txd), .gmii_tx_en(gmii_tx_en), .gmii_tx_er(1'b0),
        .rx_clk(rx_clk), .gmii_rxd(gmii_rxd), .gmii_rx_dv(gmii_rx_dv), .gmii_rx_er(gmii_rx_er),
        .rgmii_rxc(rgmii_rxc), .rgmii_rx_ctl(rgmii_rx_ctl), .rgmii_rxd(rgmii_rxd),
        .rgmii_txc(rgmii_txc), .rgmii_tx_ctl(rgmii_tx_ctl), .rgmii_txd(rgmii_txd));

    wire app_rx_valid, app_rx_last, app_rx_ready, app_tx_valid, app_tx_last, app_tx_ready;
    wire [7:0] app_rx_data, app_tx_data;
    wire [15:0] app_rx_length, app_tx_length, app_rx_src_port, app_tx_dst_port;
    wire [31:0] app_rx_src_ip, app_tx_dst_ip;
    wire [47:0] app_rx_src_mac, app_tx_dst_mac;
    eth_udp_core u_udp (.clk(clk125), .resetn(tx_rst_s[2]), .rx_clk(rx_clk), .rx_resetn(rx_rst_s[2]),
        .gmii_rxd(gmii_rxd), .gmii_rx_dv(gmii_rx_dv), .gmii_rx_er(gmii_rx_er),
        .gmii_txd(gmii_txd), .gmii_tx_en(gmii_tx_en),
        .app_rx_valid(app_rx_valid), .app_rx_data(app_rx_data), .app_rx_last(app_rx_last),
        .app_rx_length(app_rx_length), .app_rx_src_mac(app_rx_src_mac),
        .app_rx_src_ip(app_rx_src_ip), .app_rx_src_port(app_rx_src_port), .app_rx_ready(app_rx_ready),
        .app_tx_valid(app_tx_valid), .app_tx_data(app_tx_data), .app_tx_last(app_tx_last),
        .app_tx_length(app_tx_length), .app_tx_dst_mac(app_tx_dst_mac),
        .app_tx_dst_ip(app_tx_dst_ip), .app_tx_dst_port(app_tx_dst_port), .app_tx_ready(app_tx_ready));

    wire to_cpu_valid, to_cpu_ready, from_cpu_valid, from_cpu_ready, session_active;
    wire [7:0] to_cpu_data;
    // Stable payload names for clock-qualified CDC max-delay constraints.
    // Keep only the net identity; FIFO ownership/handshake behavior is unchanged.
    (* syn_keep = 1 *) wire [7:0] cdc_to_cpu_payload;
    (* syn_keep = 1 *) wire [7:0] cdc_from_cpu_payload;
    assign net_rx_data = cdc_to_cpu_payload;
    eth_stream_transport u_transport (.clk(clk125), .resetn(stream_resetn), .epoch(epoch),
        .app_rx_valid(app_rx_valid), .app_rx_data(app_rx_data), .app_rx_last(app_rx_last),
        .app_rx_length(app_rx_length), .app_rx_src_mac(app_rx_src_mac),
        .app_rx_src_ip(app_rx_src_ip), .app_rx_src_port(app_rx_src_port), .app_rx_ready(app_rx_ready),
        .app_tx_valid(app_tx_valid), .app_tx_data(app_tx_data), .app_tx_last(app_tx_last),
        .app_tx_length(app_tx_length), .app_tx_dst_mac(app_tx_dst_mac),
        .app_tx_dst_ip(app_tx_dst_ip), .app_tx_dst_port(app_tx_dst_port), .app_tx_ready(app_tx_ready),
        .to_cpu_valid(to_cpu_valid), .to_cpu_data(to_cpu_data), .to_cpu_ready(to_cpu_ready),
        .from_cpu_valid(from_cpu_valid), .from_cpu_data(cdc_from_cpu_payload), .from_cpu_ready(from_cpu_ready),
        .session_active(session_active));
    eth_byte_fifo #(.AW(9)) u_to_cpu (
        .wclk(clk125), .wrstn(stream_resetn), .wdata(to_cpu_data), .wvalid(to_cpu_valid), .wready(to_cpu_ready),
        .rclk(cpu_clk), .rrstn(cpu_resetn), .rdata(cdc_to_cpu_payload), .rvalid(net_rx_valid), .rready(net_rx_ready));
    eth_byte_fifo #(.AW(11)) u_from_cpu (
        .wclk(cpu_clk), .wrstn(cpu_resetn), .wdata(net_tx_data), .wvalid(net_tx_valid), .wready(net_tx_ready),
        .rclk(clk125), .rrstn(stream_resetn), .rdata(cdc_from_cpu_payload), .rvalid(from_cpu_valid), .rready(from_cpu_ready));
    (* syn_preserve = 1, async_reg = "true" *) reg [1:0] active_sync;
    always @(posedge cpu_clk or negedge cpu_resetn)
        if (!cpu_resetn) active_sync <= 0;
        else active_sync <= {active_sync[0], session_active};
    assign net_active = active_sync[1];
endmodule
