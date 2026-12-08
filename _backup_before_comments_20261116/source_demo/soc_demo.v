`timescale 1ns/1ps
// ============================================================================
// soc_demo  --  AI 演示 SoC:乱序双发核 + I$/D$ + 相机 + 预处理 + TPU + HDMI 叠加 + GPIO
//
// CPU/TCM/cache/system/UART:140 MHz; image peripherals/DDR user port:93.75 MHz.
// External peripheral MMIO crosses one acknowledged mailbox; CPU DDR line traffic uses u_port.
// Existing camera-PCLK and HDMI-pixel FIFO crossings remain in their original domains.
// 跑分工程(soc_ooo / board_top_ooo_bram / board_top_ooo_ddr)完全不动.
//
// 地址:0x0000_0000 TCM(启动程序)   0x4000_0000.. DDR(缓存,程序/数据/模型/特征图)
//       0x1000_xxxx 外设(见 demo_iobus)
// DDR 字节地址 = CPU 地址 - 0x4000_0000;DMA 用 32 位字地址(= 字节地址 >> 2).
//   0x0000_0000 程序   0x0100_0000 相机帧 A   0x0120_0000 相机帧 B
//   0x0200_0000 预处理输出(TPU 第一层输入,73728 B)   0x0300_0000.. 模型包与特征图(固件分配)
// ============================================================================
module soc_demo #(
    parameter integer CLK_HZ    = 93_750_000, // peripheral/DDR domain
    parameter integer CPU_CLK_HZ = 137_500_000,
    parameter integer TCM_BYTES = 65536,
    parameter         INIT_EVEN = "",
    parameter         INIT_ODD  = "",
    parameter integer UART_BAUD = 115_200,
    parameter integer CAM_DROP_FRAMES = 10,
    parameter integer HDMI_ENABLE = 1,
    parameter integer NET_ENABLE = 0
) (
    input  wire        clk, resetn,     // peripheral/DDR domain, 93.75 MHz
    input  wire        cpu_clk, cpu_resetn, // CPU domain, 140 MHz
    input wire net_active,
    input wire [7:0] net_rx_data,
    input wire net_rx_valid,
    output wire net_rx_ready,
    output wire [7:0] net_tx_data,
    output wire net_tx_valid,
    input wire net_tx_ready,
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire [3:0]  key,             // 用户按键(按下=1)
    output wire [7:0]  led,
    output wire [1:0]  test_status,
    // 相机 DVP
    input  wire        camera_pclk, camera_vsync, camera_href,
    input  wire [7:0]  camera_data,
    input  wire        camera_scl_in, camera_sda_in,
    output wire        camera_scl_low, camera_sda_low, camera_resetn,
    // HDMI 像素时钟域
    input  wire        pix_clk, pix_resetn,
    output wire [23:0] vid_rgb,
    output wire        vid_de, vid_hs, vid_vs,
    // DDR3 IP 用户口
    input  wire        ddr_init_done,
    output wire [27:0] axi_awaddr,
    output wire        axi_awuser_ap,
    output wire [3:0]  axi_awuser_id,
    output wire [3:0]  axi_awlen,
    input  wire        axi_awready,
    output wire        axi_awvalid,
    output wire [255:0] axi_wdata,
    output wire [31:0] axi_wstrb,
    input  wire        axi_wready,
    output wire [27:0] axi_araddr,
    output wire        axi_aruser_ap,
    output wire [3:0]  axi_aruser_id,
    output wire [3:0]  axi_arlen,
    input  wire        axi_arready,
    output wire        axi_arvalid,
    input  wire [255:0] axi_rdata,
    input  wire        axi_rvalid,
    input  wire        axi_rlast,
    input  wire [3:0]  axi_rid
);
    localparam integer LINE = 64;
    localparam [31:0] TCM_MASK = ~(TCM_BYTES - 1);

    // ================================================================ 核
    wire        ireq_valid, ireq_ready, irsp_valid, irsp_error;
    wire [31:0] ireq_addr;
    wire [63:0] irsp_data;
    wire        dreq_valid, dreq_we, dreq_ready, drsp_valid, drsp_error;
    wire [31:0] dreq_addr, dreq_wdata, drsp_rdata;
    wire [3:0]  dreq_wstrb;
    wire [1:0]  dreq_size;
    wire        irq_timer, irq_soft;
    wire        cmo_req, cmo_done;
    ooo_core #(.RESET_PC(32'h0000_0000)) u_core (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .irq_external(1'b0), .irq_software(irq_soft), .irq_timer(irq_timer),
        .ireq_valid(ireq_valid), .ireq_addr(ireq_addr), .ireq_ready(ireq_ready),
        .irsp_valid(irsp_valid), .irsp_data(irsp_data), .irsp_error(irsp_error),
        .dreq_valid(dreq_valid), .dreq_we(dreq_we), .dreq_addr(dreq_addr), .dreq_wdata(dreq_wdata),
        .dreq_wstrb(dreq_wstrb), .dreq_size(dreq_size), .dreq_ready(dreq_ready),
        .drsp_valid(drsp_valid), .drsp_rdata(drsp_rdata), .drsp_error(drsp_error),
        .cmo_req(cmo_req), .cmo_done(cmo_done),
        .dbg_cvalid(), .dbg_c0_pc(), .dbg_c1_pc(), .dbg_c0_wen(), .dbg_c1_wen(),
        .dbg_c0_rd(), .dbg_c1_rd(), .dbg_c0_pdst(), .dbg_c1_pdst(), .dbg_trap(), .perf_ev());

    wire        ti_valid, ti_rsp_valid;
    wire [31:0] ti_addr;
    wire [63:0] ti_rsp_data;
    wire        ic_valid, ic_ready, ic_rsp_valid, ic_rsp_error;
    wire [63:0] ic_rsp_data;
    ooo_ibus #(.TCM_BASE(32'h0), .TCM_MASK(TCM_MASK), .HAS_IC(1)) u_ibus (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .m_valid(ireq_valid), .m_addr(ireq_addr), .m_ready(ireq_ready),
        .m_rsp_valid(irsp_valid), .m_rsp_data(irsp_data), .m_rsp_error(irsp_error),
        .t_valid(ti_valid), .t_addr(ti_addr), .t_rsp_valid(ti_rsp_valid), .t_rsp_data(ti_rsp_data),
        .c_valid(ic_valid), .c_ready(ic_ready), .c_rsp_valid(ic_rsp_valid), .c_rsp_data(ic_rsp_data),
        .c_rsp_error(ic_rsp_error));

    wire        td_valid, td_rsp_valid, o_valid, o_ready, o_rsp_valid, o_rsp_error;
    wire [31:0] td_addr, td_rsp_rdata, o_rsp_rdata;
    wire        dc_valid, dc_ready, dc_rsp_valid, dc_rsp_error;
    wire [31:0] dc_rsp_rdata;
    ooo_dbus #(.TCM_BASE(32'h0), .TCM_MASK(TCM_MASK), .HAS_DC(1)) u_dbus (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .m_valid(dreq_valid), .m_we(dreq_we), .m_addr(dreq_addr), .m_wdata(dreq_wdata),
        .m_wstrb(dreq_wstrb), .m_size(dreq_size), .m_ready(dreq_ready),
        .m_rsp_valid(drsp_valid), .m_rsp_rdata(drsp_rdata), .m_rsp_error(drsp_error),
        .t_valid(td_valid), .t_addr(td_addr), .t_rsp_valid(td_rsp_valid), .t_rsp_rdata(td_rsp_rdata),
        .c_valid(dc_valid), .c_ready(dc_ready), .c_rsp_valid(dc_rsp_valid), .c_rsp_rdata(dc_rsp_rdata),
        .c_rsp_error(dc_rsp_error),
        .o_valid(o_valid), .o_ready(o_ready), .o_rsp_valid(o_rsp_valid), .o_rsp_rdata(o_rsp_rdata),
        .o_rsp_error(o_rsp_error));

    ooo_tcm #(.BYTES(TCM_BYTES), .INIT_EVEN(INIT_EVEN), .INIT_ODD(INIT_ODD)) u_tcm (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .i_valid(ti_valid), .i_addr(ti_addr), .i_rsp_valid(ti_rsp_valid), .i_rsp_data(ti_rsp_data),
        .d_valid(td_valid), .d_we(dreq_we), .d_addr(td_addr), .d_wdata(dreq_wdata), .d_wstrb(dreq_wstrb),
        .d_rsp_valid(td_rsp_valid), .d_rsp_rdata(td_rsp_rdata));

    // ---------------------------------------------------------------- 缓存 + DDR 行口
    wire              im_valid, im_ready, im_rsp_valid, im_rsp_error;
    wire [31:0]       im_addr;
    wire [LINE*8-1:0] im_rsp_data;
    wire              dm_valid, dm_we, dm_ready, dm_rsp_valid, dm_rsp_error;
    wire [31:0]       dm_addr;
    wire [LINE*8-1:0] dm_wdata, dm_rsp_data;
    wire              fl_done, inv_done;
    ooo_icache #(.SETS(128), .LINE(LINE)) u_ic (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .c_valid(ic_valid), .c_addr(ireq_addr), .c_ready(ic_ready),
        .c_rsp_valid(ic_rsp_valid), .c_rsp_data(ic_rsp_data), .c_rsp_error(ic_rsp_error),
        .inv_req(cmo_req && fl_done), .inv_done(inv_done),
        .m_valid(im_valid), .m_addr(im_addr), .m_ready(im_ready),
        .m_rsp_valid(im_rsp_valid), .m_rsp_data(im_rsp_data), .m_rsp_error(im_rsp_error));
    ooo_dcache #(.SETS(128), .LINE(LINE)) u_dc (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .c_valid(dc_valid), .c_we(dreq_we), .c_addr(dreq_addr), .c_wdata(dreq_wdata),
        .c_wstrb(dreq_wstrb), .c_ready(dc_ready),
        .c_rsp_valid(dc_rsp_valid), .c_rsp_rdata(dc_rsp_rdata), .c_rsp_error(dc_rsp_error),
        .fl_req(cmo_req), .fl_done(fl_done),
        .m_valid(dm_valid), .m_we(dm_we), .m_addr(dm_addr), .m_wdata(dm_wdata), .m_ready(dm_ready),
        .m_rsp_valid(dm_rsp_valid), .m_rsp_data(dm_rsp_data), .m_rsp_error(dm_rsp_error));
    reg cmo_done_r;
    always @(posedge cpu_clk) cmo_done_r <= cpu_resetn && cmo_req && inv_done;
    assign cmo_done = cmo_done_r;

    // CPU line port:140 MHz mailbox source; DDR/arbiter side:93.75 MHz.
    wire [27:0] c_awaddr, c_araddr;
    wire [3:0]  c_awlen, c_arlen, c_awid, c_arid;
    wire        c_awap, c_arap, c_awvalid, c_arvalid, c_awready, c_wready, c_arready, c_rvalid;
    wire [255:0] c_wdata;
    wire [31:0] c_wstrb;
    ooo_ddr_port #(.LINE(LINE), .CTRL_ADDR_WIDTH(28)) u_port (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .i_valid(im_valid), .i_addr(im_addr), .i_ready(im_ready),
        .i_rsp_valid(im_rsp_valid), .i_rsp_data(im_rsp_data), .i_rsp_error(im_rsp_error),
        .d_valid(dm_valid), .d_we(dm_we), .d_addr(dm_addr), .d_wdata(dm_wdata), .d_ready(dm_ready),
        .d_rsp_valid(dm_rsp_valid), .d_rsp_data(dm_rsp_data), .d_rsp_error(dm_rsp_error),
        .ddr_clk(clk), .ddr_resetn(resetn), .ddr_init_done(ddr_init_done),
        .axi_awaddr(c_awaddr), .axi_awuser_ap(c_awap), .axi_awuser_id(c_awid),
        .axi_awlen(c_awlen), .axi_awready(c_awready), .axi_awvalid(c_awvalid),
        .axi_wdata(c_wdata), .axi_wstrb(c_wstrb), .axi_wready(c_wready),
        .axi_araddr(c_araddr), .axi_aruser_ap(c_arap), .axi_aruser_id(c_arid),
        .axi_arlen(c_arlen), .axi_arready(c_arready), .axi_arvalid(c_arvalid),
        .axi_rdata(axi_rdata), .axi_rvalid(c_rvalid));

    // ================================================================ I/O
    // System registers and UART remain local to the CPU. The other five pages
    // share one acknowledged CPU->peripheral transaction, preserving strobes.
    wire [6:0] c_d_valid, c_d_ready, c_d_rsp_valid, c_d_rsp_error;
    wire [7*32-1:0] c_d_rsp_rdata;
    demo_iobus u_iobus (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .m_valid(o_valid), .m_we(dreq_we), .m_addr(dreq_addr), .m_ready(o_ready),
        .m_rsp_valid(o_rsp_valid), .m_rsp_rdata(o_rsp_rdata), .m_rsp_error(o_rsp_error),
        .d_valid(c_d_valid), .d_ready(c_d_ready), .d_rsp_valid(c_d_rsp_valid),
        .d_rsp_rdata(c_d_rsp_rdata), .d_rsp_error(c_d_rsp_error));

    wire c_mmio_ready, c_mmio_rsp_valid, c_mmio_rsp_error;
    wire [31:0] c_mmio_rsp_rdata;
    assign c_d_ready[6:2] = {5{c_mmio_ready}};
    assign c_d_rsp_valid[6:2] = {5{c_mmio_rsp_valid}};
    assign c_d_rsp_error[6:2] = {5{c_mmio_rsp_error}};
    assign c_d_rsp_rdata[7*32-1:2*32] = {5{c_mmio_rsp_rdata}};

    wire p_req_valid, p_req_write, p_req_ready;
    wire [1:0] p_req_size;
    wire [31:0] p_req_addr, p_req_wdata;
    wire [3:0] p_req_wstrb;
    wire p_rsp_valid, p_rsp_error;
    wire [31:0] p_rsp_rdata;
    demo_mmio_cdc u_mmio_cdc (
        .c_clk(cpu_clk), .c_resetn(cpu_resetn),
        .c_valid(|c_d_valid[6:2]), .c_write(dreq_we), .c_size(dreq_size),
        .c_addr(dreq_addr), .c_wdata(dreq_wdata), .c_wstrb(dreq_wstrb),
        .c_ready(c_mmio_ready), .c_rsp_valid(c_mmio_rsp_valid),
        .c_rsp_rdata(c_mmio_rsp_rdata), .c_rsp_error(c_mmio_rsp_error),
        .p_clk(clk), .p_resetn(resetn),
        .p_valid(p_req_valid), .p_write(p_req_write), .p_size(p_req_size),
        .p_addr(p_req_addr), .p_wdata(p_req_wdata), .p_wstrb(p_req_wstrb),
        .p_ready(p_req_ready), .p_rsp_valid(p_rsp_valid),
        .p_rsp_rdata(p_rsp_rdata), .p_rsp_error(p_rsp_error));

    wire [6:0] d_valid, d_ready, d_rsp_valid, d_rsp_error;
    wire [7*32-1:0] d_rsp_rdata;
    demo_iobus u_periph_iobus (
        .clk(clk), .resetn(resetn),
        .m_valid(p_req_valid), .m_we(p_req_write), .m_addr(p_req_addr), .m_ready(p_req_ready),
        .m_rsp_valid(p_rsp_valid), .m_rsp_rdata(p_rsp_rdata), .m_rsp_error(p_rsp_error),
        .d_valid(d_valid), .d_ready(d_ready), .d_rsp_valid(d_rsp_valid),
        .d_rsp_rdata(d_rsp_rdata), .d_rsp_error(d_rsp_error));
    // Pages 0/1 cannot be routed across this bridge. Return an explicit error
    // if that invariant is ever violated, instead of leaving a pending owner.
    reg [1:0] p_bad_rsp;
    always @(posedge clk) p_bad_rsp <= resetn ? d_valid[1:0] : 2'b00;
    assign d_ready[1:0] = 2'b11;
    assign d_rsp_valid[1:0] = p_bad_rsp;
    assign d_rsp_error[1:0] = 2'b11;
    assign d_rsp_rdata[2*32-1:0] = 64'd0;
    wire [31:0] loc = {20'd0, p_req_addr[11:0]};

    // 0: 系统寄存器
    wire [7:0] sys_led;
    ooo_mmio #(.CLK_HZ(CPU_CLK_HZ)) u_sys (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .req_valid(c_d_valid[0]), .req_write(dreq_we), .req_addr(dreq_addr[11:0]), .req_wdata(dreq_wdata),
        .req_wstrb(dreq_wstrb), .rsp_valid(c_d_rsp_valid[0]), .rsp_rdata(c_d_rsp_rdata[0*32 +: 32]),
        .test_status(test_status), .led(sys_led), .irq_timer(irq_timer), .irq_soft(irq_soft));
    assign c_d_ready[0] = 1'b1;
    assign c_d_rsp_error[0] = 1'b0;

    // 1: UART
    uart_mmio #(.CLK_HZ(CPU_CLK_HZ), .BAUD(UART_BAUD), .NET_ENABLE(NET_ENABLE)) u_uart (
        .clk(cpu_clk), .resetn(cpu_resetn),
        .req_valid(c_d_valid[1]), .req_write(dreq_we), .req_size(dreq_size), .req_addr({28'd0, dreq_addr[3:0]}),
        .req_wdata(dreq_wdata), .req_wstrb(dreq_wstrb), .req_ready(c_d_ready[1]), .rsp_valid(c_d_rsp_valid[1]),
        .rsp_rdata(c_d_rsp_rdata[1*32 +: 32]), .rsp_error(c_d_rsp_error[1]),
        .net_active(net_active), .net_rx_data(net_rx_data),
        .net_rx_valid(net_rx_valid), .net_rx_ready(net_rx_ready),
        .net_tx_data(net_tx_data), .net_tx_valid(net_tx_valid), .net_tx_ready(net_tx_ready),
        .uart_rx(uart_rx), .uart_tx(uart_tx), .uart_irq());

    // 2: 相机
    wire        cam_busy, cam_dual;
    wire [1:0]  cam_owned, pp_hold;
    wire [31:0] cam_seq0, cam_seq1;
    wire        cam_geom_ok;
    wire        cam_awvalid, cam_awready, cam_wready;
    wire [27:0] cam_awaddr;
    wire [255:0] cam_wdata;
    camera_mmio #(.CLK_HZ(CLK_HZ), .EXTERNAL_HOLD_ENABLE(1), .DROP_FRAMES(CAM_DROP_FRAMES)) u_cam (
        .clk(clk), .resetn(resetn), .busy(cam_busy), .dual_mode(cam_dual), .cpu_owned(cam_owned),
        .external_hold(pp_hold), .source_seq0(cam_seq0), .source_seq1(cam_seq1),
        .source_geometry_ok(cam_geom_ok),
        .req_valid(d_valid[2]), .req_write(p_req_write), .req_size(p_req_size), .req_addr(loc),
        .req_wdata(p_req_wdata), .req_wstrb(p_req_wstrb), .req_ready(d_ready[2]),
        .rsp_valid(d_rsp_valid[2]), .rsp_error(d_rsp_error[2]), .rsp_rdata(d_rsp_rdata[2*32 +: 32]),
        .pclk(camera_pclk), .vsync(camera_vsync), .href(camera_href), .din(camera_data),
        .scl_in(camera_scl_in), .sda_in(camera_sda_in), .scl_low(camera_scl_low), .sda_low(camera_sda_low),
        .sensor_resetn(camera_resetn),
        .dma_awvalid(cam_awvalid), .dma_awaddr(cam_awaddr), .dma_wdata(cam_wdata),
        .dma_awready(cam_awready), .dma_wready(cam_wready));

    // 3: 预处理(TPU 输入格式)
    wire        pp_busy, pp_done, pp_arvalid, pp_arready, pp_rvalid, pp_awvalid, pp_awready, pp_wready;
    wire [27:0] pp_araddr, pp_awaddr;
    wire [3:0]  pp_arlen, pp_awlen;
    wire [255:0] pp_wdata;
    wire        r_rlast;
    wire [3:0]  r_rid;
    preprocess_mmio #(.CLK_HZ(CLK_HZ), .OUTPUT_HOLD_ENABLE(0), .TPU_FORMAT(1)) u_pp (
        .output_hold(1'b0), .result_seq(), .result_buf(),
        .clk(clk), .resetn(resetn),
        .req_valid(d_valid[3]), .req_write(p_req_write), .req_size(p_req_size), .req_addr(loc),
        .req_wdata(p_req_wdata), .req_wstrb(p_req_wstrb), .req_ready(d_ready[3]),
        .rsp_valid(d_rsp_valid[3]), .rsp_error(d_rsp_error[3]), .rsp_rdata(d_rsp_rdata[3*32 +: 32]),
        .camera_dual_mode(cam_dual), .source_geometry_ok(cam_geom_ok), .cpu_owned(cam_owned),
        .source_seq0(cam_seq0), .source_seq1(cam_seq1),
        .busy(pp_busy), .done(pp_done), .source_hold(pp_hold),
        .araddr(pp_araddr), .awaddr(pp_awaddr), .arlen(pp_arlen), .awlen(pp_awlen), .arvalid(pp_arvalid), .awvalid(pp_awvalid),
        .wdata(pp_wdata), .arready(pp_arready), .rvalid(pp_rvalid), .rlast(r_rlast),
        .awready(pp_awready), .wready(pp_wready), .read_protocol_error(1'b0),
        .rid(r_rid), .rdata(axi_rdata));

    // 4: HDMI 显示 + 叠加
    wire        dsp_arvalid, dsp_arready, dsp_rvalid;
    wire [27:0] dsp_araddr;
    wire [3:0]  dsp_arlen;
    generate if (HDMI_ENABLE != 0) begin : g_hdmi
        hdmi_display u_disp (
            .clk(clk), .resetn(resetn),
            .req_valid(d_valid[4]), .req_write(p_req_write), .req_addr(loc), .req_wdata(p_req_wdata),
            .req_ready(d_ready[4]), .rsp_valid(d_rsp_valid[4]), .rsp_error(d_rsp_error[4]),
            .rsp_rdata(d_rsp_rdata[4*32 +: 32]),
            .araddr(dsp_araddr), .arlen(dsp_arlen), .arvalid(dsp_arvalid), .arready(dsp_arready),
            .rvalid(dsp_rvalid), .rdata(axi_rdata),
            .pix_clk(pix_clk), .pix_resetn(pix_resetn),
            .vid_rgb(vid_rgb), .vid_de(vid_de), .vid_hs(vid_hs), .vid_vs(vid_vs));
    end else begin : g_nohdmi
        assign d_ready[4] = 1'b1; assign d_rsp_error[4] = 1'b1;
        reg rv; always @(posedge clk) rv <= resetn && d_valid[4];
        assign d_rsp_valid[4] = rv; assign d_rsp_rdata[4*32 +: 32] = 32'd0;
        assign dsp_arvalid = 1'b0; assign dsp_araddr = 28'd0; assign dsp_arlen = 4'd0;
        assign vid_rgb = 24'd0; assign vid_de = 1'b0; assign vid_hs = 1'b0; assign vid_vs = 1'b0;
    end endgenerate

    // 5: GPIO(按键输入 / LED 输出)
    wire [15:0] gpio_out, gpio_dir;
    gpio_mmio #(.GPIO_WIDTH(16)) u_gpio (
        .clk(clk), .resetn(resetn),
        .req_valid(d_valid[5]), .req_write(p_req_write), .req_size(p_req_size), .req_addr(loc),
        .req_wdata(p_req_wdata), .req_wstrb(p_req_wstrb), .req_ready(d_ready[5]),
        .rsp_valid(d_rsp_valid[5]), .rsp_rdata(d_rsp_rdata[5*32 +: 32]), .rsp_error(d_rsp_error[5]),
        .gpio_in({12'd0, key}), .gpio_out(gpio_out), .gpio_dir(gpio_dir), .gpio_irq());
    assign led = sys_led | (gpio_out[15:8] & gpio_dir[15:8]);

    // 6: TPU
    wire [27:0] t_araddr, t_waraddr, t_awaddr;
    wire [3:0]  t_arlen, t_warlen, t_awlen;
    wire        t_arvalid, t_warvalid, t_awvalid, t_arready, t_warready, t_awready, t_wready;
    wire        t_rvalid, t_wrvalid;
    wire [255:0] t_wdata;
    // 全屏版:输入 256×144 → MAX_W 128→256,NCBMAX 16→8(cin 最多 64);加宽版(2026-11-14)改回 NCBMAX 16,cin 最多 128;
    //   行缓冲容量 5×8×256 = 5×16×128 不变(= v1 的配置)
    // P32:输出通道并行度 16→32,MAC 阵列 128→256(每拍 32×8 次 INT8 乘加);
    //   各层 cout 须为 32 的倍数 -> 固件加载模型时补零(结果逐位不变,见 demo.c pack_pad)
    tpu_mmio #(.P(32), .C(8), .MAX_W(256), .NCBMAX(16), .BURST(8), .WBURST(8), .CLK_HZ(CLK_HZ)) u_tpu (
        .clk(clk), .resetn(resetn),
        .req_valid(d_valid[6]), .req_write(p_req_write), .req_size(p_req_size), .req_addr(loc),
        .req_wdata(p_req_wdata), .req_wstrb(p_req_wstrb), .req_ready(d_ready[6]),
        .rsp_valid(d_rsp_valid[6]), .rsp_error(d_rsp_error[6]), .rsp_rdata(d_rsp_rdata[6*32 +: 32]),
        .araddr(t_araddr), .arlen(t_arlen), .awlen(t_awlen), .awaddr(t_awaddr), .arvalid(t_arvalid), .awvalid(t_awvalid),
        .wdata(t_wdata), .arready(t_arready), .rvalid(t_rvalid), .rlast(r_rlast),
        .awready(t_awready), .wready(t_wready), .arid(r_rid), .rdata(axi_rdata),
        .read_protocol_error(1'b0),
        .wt_araddr(t_waraddr), .wt_arlen(t_warlen), .wt_arvalid(t_warvalid), .wt_arready(t_warready),
        .wt_rvalid(t_wrvalid), .wt_rlast(r_rlast), .wt_rid(r_rid), .wt_rdata(axi_rdata),
        .wt_read_protocol_error(1'b0),
        .tpu_busy(), .tpu_done(), .tpu_pg_req());

    // ================================================================ DDR 仲裁
    wire [4:0] r_ready, r_rvalid;
    wire [3:0] w_awready, w_wready;
    demo_ddr_arb u_arb (
        .clk(clk), .resetn(resetn),
        .r_addr({t_waraddr, t_araddr, pp_araddr, c_araddr, dsp_araddr}),
        .r_len({t_warlen, t_arlen, pp_arlen, c_arlen, dsp_arlen}),
        .r_valid({t_warvalid, t_arvalid, pp_arvalid, c_arvalid, dsp_arvalid}),
        .r_ready(r_ready), .r_rvalid(r_rvalid), .r_rlast(r_rlast), .r_rid(r_rid),
        .w_addr({t_awaddr, pp_awaddr, c_awaddr, cam_awaddr}),
        .w_len({t_awlen, pp_awlen, c_awlen, 4'd0}),
        .w_valid({t_awvalid, pp_awvalid, c_awvalid, cam_awvalid}),
        .w_data({t_wdata, pp_wdata, c_wdata, cam_wdata}),
        .w_strb({32'hffff_ffff, 32'hffff_ffff, c_wstrb, 32'hffff_ffff}),
        .w_awready(w_awready), .w_wready(w_wready),
        .axi_araddr(axi_araddr), .axi_arlen(axi_arlen), .axi_aruser_id(axi_aruser_id),
        .axi_aruser_ap(axi_aruser_ap), .axi_arvalid(axi_arvalid), .axi_arready(axi_arready),
        .axi_rvalid(axi_rvalid), .axi_rlast(axi_rlast), .axi_rid(axi_rid),
        .axi_awaddr(axi_awaddr), .axi_awlen(axi_awlen), .axi_awuser_id(axi_awuser_id),
        .axi_awuser_ap(axi_awuser_ap), .axi_awvalid(axi_awvalid), .axi_awready(axi_awready),
        .axi_wdata(axi_wdata), .axi_wstrb(axi_wstrb), .axi_wready(axi_wready),
        .rd_beats(), .wr_beats());
    assign dsp_arready = r_ready[0];  assign dsp_rvalid = r_rvalid[0];
    assign c_arready   = r_ready[1];  assign c_rvalid   = r_rvalid[1];
    assign pp_arready  = r_ready[2];  assign pp_rvalid  = r_rvalid[2];
    assign t_arready   = r_ready[3];  assign t_rvalid   = r_rvalid[3];
    assign t_warready  = r_ready[4];  assign t_wrvalid  = r_rvalid[4];
    assign cam_awready = w_awready[0]; assign cam_wready = w_wready[0];
    assign c_awready   = w_awready[1]; assign c_wready   = w_wready[1];
    assign pp_awready  = w_awready[2]; assign pp_wready  = w_wready[2];
    assign t_awready   = w_awready[3]; assign t_wready   = w_wready[3];
endmodule
