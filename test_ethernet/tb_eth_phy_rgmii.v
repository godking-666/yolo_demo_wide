`timescale 1ns/1ps
// Digital loopback with the actual PDS2025 GTP IDDR/ODDR/IOBUF models.
// The #2 clock delay models the PHY RXID configuration, not a board measurement.
module tb_eth_phy_rgmii;
    reg clk=0;
    always #4 clk=~clk;
    reg tx_resetn=0,rx_resetn=0;
    reg [7:0] txd=0;
    reg en=0,er=0;
    wire rx_clk,txc,tx_ctl;
    wire [3:0] tx_bus;
    wire [7:0] rxd;
    wire dv,rx_er;
    wire rxc;
    assign #2 rxc=txc;
    GTP_GRS GRS_INST(.GRS_N(1'b1));
    eth_rgmii_io dut(.tx_clk(clk),.tx_resetn(tx_resetn),.rx_resetn(rx_resetn),
        .gmii_txd(txd),.gmii_tx_en(en),.gmii_tx_er(er),.rx_clk(rx_clk),
        .gmii_rxd(rxd),.gmii_rx_dv(dv),.gmii_rx_er(rx_er),
        .rgmii_rxc(rxc),.rgmii_rx_ctl(tx_ctl),.rgmii_rxd(tx_bus),
        .rgmii_txc(txc),.rgmii_tx_ctl(tx_ctl),.rgmii_txd(tx_bus));
    integer sent=0,received=0,i;
    reg checking=0;
    reg [9:0] expected[0:1023];
    always @(posedge clk) if (checking) begin
        expected[sent]={er,en,txd};
        sent=sent+1;
    end
    // PDS's ODDR SAME_EDGE model has a whole-word pipeline, then IDDR
    // SAME_PIPELINED aligns the preceding rise/fall byte. Together these
    // produce two words of latency, while retaining one word per clock.
    always @(posedge rx_clk) begin
        #0.05;
        if (checking && sent>=3) begin
            if ({rx_er,dv,rxd}!==expected[sent-3])
                $fatal(1,"RGMII byte/error pairing got=%h expected=%h sent=%0d",
                       {rx_er,dv,rxd},expected[sent-3],sent);
            received=received+1;
        end
    end
    initial begin
        repeat(4) @(negedge clk);
        tx_resetn=1; rx_resetn=1;
        repeat(3) @(negedge clk);
        checking=1;
        for(i=0;i<512;i=i+1) begin
            txd=(i ^ (i>>3)); en=(i%7!=0); er=(i%11==0);
            @(negedge clk);
        end
        @(negedge clk); checking=0;
        if (received<510) $fatal(1,"too few back-to-back RX samples");
        tx_resetn=0;rx_resetn=0;
        #0.1;
        if (dv!==0 || rx_er!==0 || tx_ctl!==0) $fatal(1,"reset failed to suppress control");
        repeat(3) begin
            @(posedge clk); #0.1;
            if (txc!==1) $fatal(1,"TXC stopped during reset");
            @(negedge clk); #0.1;
            if (txc!==0) $fatal(1,"TXC stopped during reset");
        end
        $display("PHY_RGMII_TEST_PASS bytes=%0d (vendor models, both nibbles, DV/ER and reset)",received);
        $finish;
    end
    initial begin #20000; $fatal(1,"RGMII test timeout"); end
endmodule
