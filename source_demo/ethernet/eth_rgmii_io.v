`timescale 1ns/1ps
// RTL8211F RGMII-ID 模式:两个 2 ns 内部延迟都打开,并由 eth_phy_init 回读确认。
// 这里 TXC 与 TXD 边沿对齐;FPGA 不再额外插入 TX 时钟延迟。
// RX 用区域时钟,外加 600ps 的实际输入零保持补偿。
// 单独的 PDS2025 BUFR/12mA/ZHOLD600ps 布线后检查在两个工艺角都通过,
// PHY/PCB 延迟预算不变(见 test_ethernet/phy_io_probe)。
// 整机布局后必须重新验证这些路径。只支持 1000BASE-T。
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
        // 原来插 BUFG 的做法在整机里慢角 hold 为 -2.604ns。
        // IO 探针里改用 BUFR 后为 -0.348ns;命名的 600ps
        // 零保持元件平衡了输入建立 / 保持时间,既不改变
        // 外部 PHY 延迟假设,也不使用任何时序例外。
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

    // MAC/CPU 复位和断链期间保持转发时钟一直运行。
    // PHY 配置和自动协商不依赖这个时钟。
    wire txc_ddr;
    GTP_ODDR_E1 #(.GRS_EN("TRUE"), .ODDR_MODE("SAME_EDGE"),
                  .RS_TYPE("ASYNC_RESET")) u_txc_oddr
        (.D0(1'b1), .D1(1'b0), .CLK(tx_clk), .CE(1'b1), .RS(1'b0),
         .Q(txc_ddr));
    GTP_OUTBUF #(.IOSTANDARD("LVCMOS33"), .SLEW_RATE("FAST"),
                 .DRIVE_STRENGTH("12")) u_txc_ob
        (.I(txc_ddr), .O(rgmii_txc));
endmodule
