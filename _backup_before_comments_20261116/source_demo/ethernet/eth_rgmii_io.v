`timescale 1ns/1ps
// RTL8211F RGMII-ID: both 2 ns delays are enabled and read back by eth_phy_init.
// TXC is edge-aligned with TXD here; no extra FPGA TX clock delay is inserted.
// RX uses a regional clock and 600ps of real input zero-hold compensation.
// Isolated PDS2025 BUFR/12mA/ZHOLD600ps post-route checks pass both corners
// with the unchanged PHY/PCB budgets (test_ethernet/phy_io_probe).
// Full-design placement must revalidate these paths. 1000BASE-T only.
module eth_rgmii_io (
    input wire tx_clk, tx_resetn, rx_resetn,
    input wire [7:0] gmii_txd,
    input wire gmii_tx_en, gmii_tx_er,
    output wire rx_clk,
    output wire [7:0] gmii_rxd,
    output wire gmii_rx_dv, gmii_rx_er,
    input wire rgmii_rxc, rgmii_rx_ctl,
    input wire [3:0] rgmii_rxd,
    output wire rgmii_txc, rgmii_tx_ctl,
    output wire [3:0] rgmii_txd
);
    wire rx_clk_ib;
    GTP_INBUF #(.IOSTANDARD("LVCMOS33")) u_rx_clk_ib
        (.I(rgmii_rxc), .O(rx_clk_ib));
    GTP_CLKBUFR u_rx_clk_bg (.CLKIN(rx_clk_ib), .CLKOUT(rx_clk));

    wire [4:0] rx_ib;
    wire [4:0] rx_hold;
    wire [4:0] rx_rise, rx_fall;
    genvar i;
    generate for (i=0; i<5; i=i+1) begin : g_rx
        GTP_INBUF #(.IOSTANDARD("LVCMOS33")) u_ib
            (.I(i == 4 ? rgmii_rx_ctl : rgmii_rxd[i%4]), .O(rx_ib[i]));
        // The original BUFG insertion caused slow hold -2.604ns in the full
        // build. BUFR reduced it to -0.348ns in the IO probe; the named 600ps
        // zero-hold element balances input setup/hold without altering the
        // external PHY delay assumptions or applying any timing exception.
        GTP_ZEROHOLDDELAY #(.ZHOLD_SET("600ps")) u_rx_hold
            (.DI(rx_ib[i]), .DO(rx_hold[i]));
        GTP_IDDR_E1 #(.GRS_EN("TRUE"), .IDDR_MODE("SAME_PIPELINED"),
                      .RS_TYPE("ASYNC_RESET")) u_iddr
            (.D(rx_hold[i]), .CLK(rx_clk), .CE(1'b1), .RS(~rx_resetn),
             .Q0(rx_rise[i]), .Q1(rx_fall[i]));
    end endgenerate
    assign gmii_rxd = {rx_fall[3:0], rx_rise[3:0]};
    assign gmii_rx_dv = rx_resetn && rx_rise[4];
    assign gmii_rx_er = rx_resetn && (rx_rise[4] ^ rx_fall[4]);

    wire [4:0] tx_ddr;
    wire [4:0] tx_d0 = {gmii_tx_en, gmii_txd[3:0]};
    wire [4:0] tx_d1 = {gmii_tx_en ^ gmii_tx_er, gmii_txd[7:4]};
    generate for (i=0; i<5; i=i+1) begin : g_tx
        GTP_ODDR_E1 #(.GRS_EN("TRUE"), .ODDR_MODE("SAME_EDGE"),
                      .RS_TYPE("ASYNC_RESET")) u_oddr
            (.D0(tx_d0[i]), .D1(tx_d1[i]), .CLK(tx_clk), .CE(1'b1),
             .RS(~tx_resetn), .Q(tx_ddr[i]));
        if (i == 4) begin : g_ctl
            GTP_OUTBUF #(.IOSTANDARD("LVCMOS33"), .SLEW_RATE("FAST"),
                         .DRIVE_STRENGTH("12")) u_ob
                (.I(tx_ddr[i]), .O(rgmii_tx_ctl));
        end else begin : g_data
            GTP_OUTBUF #(.IOSTANDARD("LVCMOS33"), .SLEW_RATE("FAST"),
                         .DRIVE_STRENGTH("12")) u_ob
                (.I(tx_ddr[i]), .O(rgmii_txd[i]));
        end
    end endgenerate

    // Keep the forwarded clock running during MAC/CPU reset and link loss.
    // PHY configuration and autonegotiation do not depend on this clock.
    wire txc_ddr;
    GTP_ODDR_E1 #(.GRS_EN("TRUE"), .ODDR_MODE("SAME_EDGE"),
                  .RS_TYPE("ASYNC_RESET")) u_txc_oddr
        (.D0(1'b1), .D1(1'b0), .CLK(tx_clk), .CE(1'b1), .RS(1'b0),
         .Q(txc_ddr));
    GTP_OUTBUF #(.IOSTANDARD("LVCMOS33"), .SLEW_RATE("FAST"),
                 .DRIVE_STRENGTH("12")) u_txc_ob
        (.I(txc_ddr), .O(rgmii_txc));
endmodule
