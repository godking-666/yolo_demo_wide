`timescale 1ns / 1ps
// ============================================================================
// board_top_yolo_demo  --  MINI-(200H) / PG2L200H-6 FBB676:AI 演示整机
//   OV5640(相机 1 接口) -> DDR3 -> 预处理 96x96 -> TPU(Tiny-YOLO 裁剪版) -> CPU 解码
//   -> HDMI 720p60(相机画面 + 检测框 + 文字) + LED + 串口日志
//
// 时钟:
//   ddr_ref_clk 125 MHz -> CPU PLL 140 MHz; DDR IP core_clk 93.75 MHz:peripherals + DDR
//   sys_clk 27 MHz(D18)       -> clk_hdmi PLL -> 74.25 MHz 像素 / 371.25 MHz 串行
//   camera_pclk(M21)          -> 相机采集(camera_mmio 内部异步 FIFO)
// 层级:DDR IP 在 u_soc.u_ddr3,和 ooo_ddr.fdc 里的 DDR PHY 约束同名,可直接沿用.
// 按键:KEY0(C22)复位;KEY1..KEY4(C23/B22/A22/B20)给固件(按下 = 1,已去抖).
// LED:A20 帧心跳(固件未起来前为 1 Hz 时钟心跳) C19 DDR 就绪 C18/E18/A17 = 检测类别+1(二进制).
// ============================================================================
module board_top_yolo_demo #(
    parameter         INIT_EVEN = "D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/source_demo/fw/tcm_even.dat",
    parameter         INIT_ODD  = "D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/source_demo/fw/tcm_odd.dat",
    parameter integer UART_BAUD = 921_600,          // CPU 137.5 MHz:divisor 149, actual about 922819 baud
    parameter integer KEY_DEBOUNCE_CYCLES = 2_500_000        // 复位键 20 ms @125 MHz
) (
    input wire rgmii_rxc, rgmii_rx_ctl,
    input wire [3:0] rgmii_rxd,
    output wire rgmii_txc, rgmii_tx_ctl,
    output wire [3:0] rgmii_txd,
    output wire phy_rstn, phy_mdc,
    inout wire phy_mdio,
    input  wire        sys_clk,                 // 27 MHz
    input  wire        ddr_ref_clk_p, ddr_ref_clk_n,
    input  wire        resetn,                  // KEY0,低有效
    input  wire [3:0]  key_n,                   // KEY1..KEY4,按下为 0
    output wire        led_clk_alive, led_ddr_ready, led_selftest, led_user3, led_user4,
    input  wire        camera_pclk, camera_vsync, camera_href,
    input  wire [7:0]  camera_data,
    inout  wire        camera_scl, camera_sda,
    output wire        camera_resetn,
    output wire        mem_cs_n, mem_rst_n, mem_ck, mem_ck_n, mem_cke, mem_ras_n, mem_cas_n, mem_we_n, mem_odt,
    output wire [14:0] mem_a,
    output wire [2:0]  mem_ba,
    inout  wire [3:0]  mem_dqs, mem_dqs_n,
    inout  wire [31:0] mem_dq,
    output wire [3:0]  mem_dm,
    output wire        uart_tx,
    input  wire        uart_rx,
    output wire        tmds_clk_p, tmds_clk_n,
    output wire [2:0]  tmds_data_p, tmds_data_n
);
    // ------------------------------------------------------------ 125 MHz 参考时钟 + 复位键
    wire ref_clk, ref_clk_g, key_resetn;
    GTP_INBUFDS u_ref_buf (.O(ref_clk), .I(ddr_ref_clk_p), .IB(ddr_ref_clk_n));
    GTP_CLKBUFG u_ref_bufg (.CLKIN(ref_clk), .CLKOUT(ref_clk_g));
    reset_button_debounce #(.STABLE_CYCLES(KEY_DEBOUNCE_CYCLES)) u_key (
        .clk(ref_clk_g), .keyn(resetn), .resetn_out(key_resetn));

    // ------------------------------------------------------------ CPU PLL:125 -> 137.5 MHz
    wire cpu_pll_out, cpu_clk, cpu_pll_lock;
    clk_cpu u_cpu_pll (.clkin1(ref_clk), .clkout0(cpu_pll_out), .lock(cpu_pll_lock));
    GTP_CLKBUFG u_cpu_bufg (.CLKIN(cpu_pll_out), .CLKOUT(cpu_clk));

    // ------------------------------------------------------------ HDMI 同源 IO 时钟:27 -> 371.25 -> /5 像素
    wire pix_clk, pix5_clk, hdmi_lock, hdmi_serial_pll;
    clk_hdmi u_hdmi_pll (.clkin1(sys_clk), .clkout0(), .clkout1(hdmi_serial_pll), .lock(hdmi_lock));
    // 专用 IOCLK + 区域分频输出直接送 OSERDES,避免两条独立全局树的硬宏 skew。
    // /5 输出保持 74.25 MHz,高电平占 40%;像素逻辑均在上升沿工作。
    wire hdmi_rstn = hdmi_lock & key_resetn;
    GTP_IOCLKBUF #(.GATE_EN("FALSE")) u_hdmi_ioclk (
        .CLKIN(hdmi_serial_pll), .DI(1'b1), .CLKOUT(pix5_clk));
    GTP_IOCLKDIV_E2 #(.DIV_FACTOR("5")) u_hdmi_pixdiv (
        .CLKIN(hdmi_serial_pll), .CE(1'b1), .RST_N(hdmi_rstn), .CLKDIVOUT(pix_clk));
    // 保留 OSERDES 的已有异步复位;像素域等分频时钟恢复后再同步释放三拍。
    reg [2:0] pix_rst_s;
    always @(posedge pix_clk or negedge hdmi_rstn)
        if (!hdmi_rstn) pix_rst_s <= 3'b000; else pix_rst_s <= {pix_rst_s[1:0], 1'b1};
    wire pix_resetn = pix_rst_s[2];

    wire [23:0] vid_rgb;
    wire        vid_de, vid_hs, vid_vs;
    rgb2tmds u_tmds (
        .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_data_p(tmds_data_p), .tmds_data_n(tmds_data_n),
        .rstn(hdmi_rstn), .vid_pdata(vid_rgb), .vid_pvde(vid_de), .vid_phsync(vid_hs), .vid_pvsync(vid_vs),
        .pixelclk(pix_clk), .serialclk(pix5_clk));

    // ------------------------------------------------------------ 相机 SCCB 开漏
    wire cam_scl_low, cam_sda_low;
    assign camera_scl = cam_scl_low ? 1'b0 : 1'bz;
    assign camera_sda = cam_sda_low ? 1'b0 : 1'bz;

    wire [1:0] test_status;
    wire [7:0] led;
    wire       core_clk, ddr_init_done;
    wire net_active, net_rx_valid, net_rx_ready, net_tx_valid, net_tx_ready;
    wire [7:0] net_rx_data, net_tx_data;
    wire network_resetn;
    yolo_ethernet u_ethernet (
        .clk125(ref_clk_g), .cpu_clk(cpu_clk), .cpu_resetn(network_resetn),
        .net_active(net_active), .net_rx_data(net_rx_data),
        .net_rx_valid(net_rx_valid), .net_rx_ready(net_rx_ready),
        .net_tx_data(net_tx_data), .net_tx_valid(net_tx_valid), .net_tx_ready(net_tx_ready),
        .rgmii_rxc(rgmii_rxc), .rgmii_rx_ctl(rgmii_rx_ctl), .rgmii_rxd(rgmii_rxd),
        .rgmii_txc(rgmii_txc), .rgmii_tx_ctl(rgmii_tx_ctl), .rgmii_txd(rgmii_txd),
        .phy_rstn(phy_rstn), .phy_mdc(phy_mdc), .phy_mdio(phy_mdio));
    yolo_demo_soc #(.INIT_EVEN(INIT_EVEN), .INIT_ODD(INIT_ODD), .UART_BAUD(UART_BAUD)) u_soc (
        .net_active(net_active), .net_rx_data(net_rx_data),
        .net_rx_valid(net_rx_valid), .net_rx_ready(net_rx_ready),
        .net_tx_data(net_tx_data), .net_tx_valid(net_tx_valid), .net_tx_ready(net_tx_ready),
        .network_resetn_o(network_resetn),
        .ref_clk(ref_clk), .key_resetn(key_resetn), .key_n(key_n),
        .cpu_clk(cpu_clk), .cpu_pll_lock(cpu_pll_lock),
        .core_clk_o(core_clk), .ddr_init_done_o(ddr_init_done),
        .uart_rx(uart_rx), .uart_tx(uart_tx), .led(led), .test_status(test_status),
        .camera_pclk(camera_pclk), .camera_vsync(camera_vsync), .camera_href(camera_href),
        .camera_data(camera_data), .camera_scl_in(camera_scl), .camera_sda_in(camera_sda),
        .camera_scl_low(cam_scl_low), .camera_sda_low(cam_sda_low), .camera_resetn(camera_resetn),
        .pix_clk(pix_clk), .pix_resetn(pix_resetn),
        .vid_rgb(vid_rgb), .vid_de(vid_de), .vid_hs(vid_hs), .vid_vs(vid_vs),
        .mem_cs_n(mem_cs_n), .mem_rst_n(mem_rst_n), .mem_ck(mem_ck), .mem_ck_n(mem_ck_n),
        .mem_cke(mem_cke), .mem_ras_n(mem_ras_n), .mem_cas_n(mem_cas_n), .mem_we_n(mem_we_n),
        .mem_odt(mem_odt), .mem_a(mem_a), .mem_ba(mem_ba), .mem_dqs(mem_dqs), .mem_dqs_n(mem_dqs_n),
        .mem_dq(mem_dq), .mem_dm(mem_dm));

    // ------------------------------------------------------------ LED
    reg [26:0] hb;
    always @(posedge core_clk) hb <= hb + 1'b1;
    assign led_clk_alive = (test_status == 2'd0) ? hb[26] : led[0];     // 固件起来后:每帧翻转
    assign led_ddr_ready = ddr_init_done;
    assign led_selftest  = led[1];
    assign led_user3     = led[2];
    assign led_user4     = led[3];
endmodule

// ----------------------------------------------------------------------------
// yolo_demo_soc -- DDR3 IP(u_ddr3)+ 复位/按键 + soc_demo(u_demo)
// ----------------------------------------------------------------------------
module yolo_demo_soc #(
    parameter         INIT_EVEN = "",
    parameter         INIT_ODD  = "",
    parameter integer UART_BAUD = 921_600
) (
    input wire net_active,
    input wire [7:0] net_rx_data,
    input wire net_rx_valid,
    output wire net_rx_ready,
    output wire [7:0] net_tx_data,
    output wire net_tx_valid,
    input wire net_tx_ready,
    output wire network_resetn_o,
    input  wire        ref_clk, key_resetn,
    input  wire        cpu_clk, cpu_pll_lock,
    input  wire [3:0]  key_n,
    output wire        core_clk_o, ddr_init_done_o,
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire [7:0]  led,
    output wire [1:0]  test_status,
    input  wire        camera_pclk, camera_vsync, camera_href,
    input  wire [7:0]  camera_data,
    input  wire        camera_scl_in, camera_sda_in,
    output wire        camera_scl_low, camera_sda_low, camera_resetn,
    input  wire        pix_clk, pix_resetn,
    output wire [23:0] vid_rgb,
    output wire        vid_de, vid_hs, vid_vs,
    output wire mem_cs_n, mem_rst_n, mem_ck, mem_ck_n, mem_cke, mem_ras_n, mem_cas_n, mem_we_n, mem_odt,
    output wire [14:0] mem_a,
    output wire [2:0]  mem_ba,
    inout  wire [3:0]  mem_dqs, mem_dqs_n,
    inout  wire [31:0] mem_dq,
    output wire [3:0]  mem_dm
);
    wire        core_clk, ddr_pll_lock, ddr_init_done;
    wire [27:0] axi_awaddr, axi_araddr;
    wire        axi_awuser_ap, axi_aruser_ap, axi_awready, axi_awvalid, axi_wready;
    wire        axi_arready, axi_arvalid, axi_rvalid, axi_rlast, axi_wusero_last;
    wire [3:0]  axi_awuser_id, axi_aruser_id, axi_awlen, axi_arlen, axi_rid, axi_wusero_id;
    wire [255:0] axi_wdata, axi_rdata;
    wire [31:0] axi_wstrb;
    assign core_clk_o = core_clk;
    assign ddr_init_done_o = ddr_init_done;
    // A CPU PLL loss cancels both mailboxes and resets the DDR IP
    // as well, so no pre-reset DDR response can enter a new transaction.
    wire ddr_reset_requestn = key_resetn & cpu_pll_lock;
    ddr3 u_ddr3 (
        .ref_clk(ref_clk), .resetn(ddr_reset_requestn), .core_clk(core_clk), .pll_lock(ddr_pll_lock),
        .phy_pll_lock(), .gpll_lock(), .rst_gpll_lock(), .ddrphy_cpd_lock(),
        .ddr_init_done(ddr_init_done),
        .axi_awaddr(axi_awaddr), .axi_awuser_ap(axi_awuser_ap), .axi_awuser_id(axi_awuser_id),
        .axi_awlen(axi_awlen), .axi_awready(axi_awready), .axi_awvalid(axi_awvalid),
        .axi_wdata(axi_wdata), .axi_wstrb(axi_wstrb), .axi_wready(axi_wready),
        .axi_wusero_id(axi_wusero_id), .axi_wusero_last(axi_wusero_last),
        .axi_araddr(axi_araddr), .axi_aruser_ap(axi_aruser_ap), .axi_aruser_id(axi_aruser_id),
        .axi_arlen(axi_arlen), .axi_arready(axi_arready), .axi_arvalid(axi_arvalid),
        .axi_rdata(axi_rdata), .axi_rid(axi_rid), .axi_rlast(axi_rlast), .axi_rvalid(axi_rvalid),
        .apb_clk(1'b0), .apb_rst_n(1'b0), .apb_sel(1'b0), .apb_enable(1'b0), .apb_addr(8'b0),
        .apb_write(1'b0), .apb_ready(), .apb_wdata(16'b0), .apb_rdata(),
        .mem_cs_n(mem_cs_n), .mem_rst_n(mem_rst_n), .mem_ck(mem_ck), .mem_ck_n(mem_ck_n),
        .mem_cke(mem_cke), .mem_ras_n(mem_ras_n), .mem_cas_n(mem_cas_n), .mem_we_n(mem_we_n),
        .mem_odt(mem_odt), .mem_a(mem_a), .mem_ba(mem_ba), .mem_dqs(mem_dqs), .mem_dqs_n(mem_dqs_n),
        .mem_dq(mem_dq), .mem_dm(mem_dm),
        .dbg_gate_start(1'b0), .dbg_cpd_start(1'b0), .dbg_ddrphy_rst_n(1'b1), .dbg_gpll_scan_rst(1'b0),
        .samp_position_dyn_adj(1'b0), .init_samp_position_even(32'b0), .wrcal_position_dyn_adj(1'b0),
        .init_wrcal_position(32'b0), .force_read_clk_ctrl(1'b0), .init_slip_step(16'b0),
        .init_read_clk_ctrl(12'b0), .debug_calib_ctrl(), .dbg_slice_status(), .dbg_slice_state(),
        .debug_data(), .dbg_dll_upd_state(), .debug_gpll_dps_phase(), .dbg_rst_dps_state(),
        .dbg_tran_err_rst_cnt(), .dbg_ddrphy_init_fail(), .debug_cpd_offset_adj(1'b0),
        .debug_cpd_offset_dir(1'b0), .debug_cpd_offset(10'b0), .debug_dps_cnt_dir0(),
        .debug_dps_cnt_dir1(), .ck_dly_en(1'b1), .init_ck_dly_step(8'b0), .ck_dly_set_bin(),
        .align_error(), .debug_rst_state(), .debug_cpd_state());

    // Both mailbox ends must reset together. Assert asynchronously on KEY0
    // or either PLL losing lock, then release independently in each domain.
    wire domain_resetn = key_resetn & cpu_pll_lock & ddr_pll_lock;
    reg [2:0] cpu_rst_s, periph_rst_s;
    always @(posedge cpu_clk or negedge domain_resetn)
        if (!domain_resetn) cpu_rst_s <= 3'b000;
        else cpu_rst_s <= {cpu_rst_s[1:0], 1'b1};
    always @(posedge core_clk or negedge domain_resetn)
        if (!domain_resetn) periph_rst_s <= 3'b000;
        else periph_rst_s <= {periph_rst_s[1:0], 1'b1};
    wire cpu_resetn = cpu_rst_s[2];
    assign network_resetn_o = cpu_resetn;
    wire soc_resetn = periph_rst_s[2];

    // ------------------------------------------------------------ 用户按键:同步 + 约 11 ms 去抖
    reg [3:0]  key_s1, key_s2, key_st;
    reg [19:0] key_cnt;
    always @(posedge core_clk) begin
        key_s1 <= ~key_n; key_s2 <= key_s1;
        key_cnt <= key_cnt + 1'b1;
        if (key_cnt == 20'd0) key_st <= key_s2;         // 每 2^20 拍采样一次
    end

    soc_demo #(.CLK_HZ(93_750_000), .CPU_CLK_HZ(137_500_000), .UART_BAUD(UART_BAUD), .INIT_EVEN(INIT_EVEN), .INIT_ODD(INIT_ODD),
               .CAM_DROP_FRAMES(10), .HDMI_ENABLE(1), .NET_ENABLE(1)) u_demo (
        .net_active(net_active), .net_rx_data(net_rx_data),
        .net_rx_valid(net_rx_valid), .net_rx_ready(net_rx_ready),
        .net_tx_data(net_tx_data), .net_tx_valid(net_tx_valid), .net_tx_ready(net_tx_ready),
        .clk(core_clk), .resetn(soc_resetn), .cpu_clk(cpu_clk), .cpu_resetn(cpu_resetn),
        .uart_rx(uart_rx), .uart_tx(uart_tx),
        .key(key_st), .led(led), .test_status(test_status),
        .camera_pclk(camera_pclk), .camera_vsync(camera_vsync), .camera_href(camera_href),
        .camera_data(camera_data), .camera_scl_in(camera_scl_in), .camera_sda_in(camera_sda_in),
        .camera_scl_low(camera_scl_low), .camera_sda_low(camera_sda_low), .camera_resetn(camera_resetn),
        .pix_clk(pix_clk), .pix_resetn(pix_resetn),
        .vid_rgb(vid_rgb), .vid_de(vid_de), .vid_hs(vid_hs), .vid_vs(vid_vs),
        .ddr_init_done(ddr_init_done),
        .axi_awaddr(axi_awaddr), .axi_awuser_ap(axi_awuser_ap), .axi_awuser_id(axi_awuser_id),
        .axi_awlen(axi_awlen), .axi_awready(axi_awready), .axi_awvalid(axi_awvalid),
        .axi_wdata(axi_wdata), .axi_wstrb(axi_wstrb), .axi_wready(axi_wready),
        .axi_araddr(axi_araddr), .axi_aruser_ap(axi_aruser_ap), .axi_aruser_id(axi_aruser_id),
        .axi_arlen(axi_arlen), .axi_arready(axi_arready), .axi_arvalid(axi_arvalid),
        .axi_rdata(axi_rdata), .axi_rvalid(axi_rvalid), .axi_rlast(axi_rlast), .axi_rid(axi_rid));
endmodule
