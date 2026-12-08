`timescale 1ns/1ps
// ============================================================================
// demo_ddr_arb  --  演示 SoC 的 DDR 仲裁(全部在 DDR IP 的 core_clk 域)
//
// Pango DDR3 IP 用户口是"精简 AXI":读通道无 RREADY(每个 RVALID 拍必须收下),
// 写通道无 WVALID(数据在 AW 之后保持稳定,每个 WREADY 收一拍,可与 AW 同拍).
//
// 读:5 个主设备,同一时刻只有一个读事务在飞(锁定 owner 直到最后一拍).
//     R0 = HDMI 显示读(固定最高优先级,防画面欠流)
//     R1 = CPU 缓存行口(ooo_ddr_port)   R2 = 预处理读   R3 = TPU 激活读   R4 = TPU 权重读
//     R1..R4 轮转.
// 写:4 个主设备,同一时刻只有一个写事务(锁定到最后一个 W 拍).
//     W0 = 相机写(固定最高优先级,防相机 FIFO 溢出)
//     W1 = CPU 缓存行口   W2 = 预处理输出   W3 = TPU 输出;W1..W3 轮转.
// 返回给各主设备的 rid:R2(预处理)要求 rid==3、rlast==1,这里按 owner 给出.
// ============================================================================
module demo_ddr_arb (
    input  wire         clk, resetn,
    // ---- 读主设备(打包:每个 28 位地址 / 4 位长度)----
    input  wire [5*28-1:0] r_addr,
    input  wire [5*4-1:0]  r_len,
    input  wire [4:0]      r_valid,
    output wire [4:0]      r_ready,
    output wire [4:0]      r_rvalid,        // 路由给 owner 的数据拍
    output wire            r_rlast,
    output wire [3:0]      r_rid,
    // ---- 写主设备 ----
    input  wire [4*28-1:0] w_addr,
    input  wire [4*4-1:0]  w_len,
    input  wire [3:0]      w_valid,
    input  wire [4*256-1:0] w_data,
    input  wire [4*32-1:0] w_strb,
    output wire [3:0]      w_awready,
    output wire [3:0]      w_wready,
    // ---- DDR IP ----
    output wire [27:0]     axi_araddr,
    output wire [3:0]      axi_arlen,
    output wire [3:0]      axi_aruser_id,
    output wire            axi_aruser_ap,
    output wire            axi_arvalid,
    input  wire            axi_arready,
    input  wire            axi_rvalid,
    input  wire            axi_rlast,
    input  wire [3:0]      axi_rid,
    output wire [27:0]     axi_awaddr,
    output wire [3:0]      axi_awlen,
    output wire [3:0]      axi_awuser_id,
    output wire            axi_awuser_ap,
    output wire            axi_awvalid,
    input  wire            axi_awready,
    output wire [255:0]    axi_wdata,
    output wire [31:0]     axi_wstrb,
    input  wire            axi_wready,
    // ---- 观测 ----
    output reg  [31:0]     rd_beats, wr_beats
);
    // =========================================================== 读
    localparam R_IDLE = 2'd0, R_ADDR = 2'd1, R_DATA = 2'd2;
    reg [1:0] rst_r;
    reg [2:0] rown;                  // 当前 owner 0..4
    reg [2:0] rlast_rr;              // 上次服务的 1..4,用于轮转
    reg [4:0] rleft;
    // 轮转选择(R0 固定优先)
    function [2:0] pick_r;
        input [4:0] v; input [2:0] last;
        integer k; reg [2:0] c; reg found;
        begin
            pick_r = 3'd7; found = 1'b0;
            if (v[0]) begin pick_r = 3'd0; found = 1'b1; end
            for (k = 1; k <= 4; k = k + 1) begin
                c = ((last + k - 1) % 4) + 1;       // last+1 .. last+4 循环于 1..4
                if (!found && v[c]) begin pick_r = c; found = 1'b1; end
            end
        end
    endfunction
    wire [2:0] rsel = pick_r(r_valid, rlast_rr);
    assign axi_araddr    = r_addr[rown*28 +: 28];
    assign axi_arlen     = r_len[rown*4 +: 4];
    assign axi_aruser_id = {1'b0, rown};
    assign axi_aruser_ap = 1'b0;
    assign axi_arvalid   = resetn && (rst_r == R_ADDR) && r_valid[rown];
    wire   ar_fire       = axi_arvalid && axi_arready;
    assign r_ready       = ar_fire ? (5'b1 << rown) : 5'b0;
    wire   rwin          = (rst_r == R_DATA) || ar_fire;
    assign r_rvalid      = (axi_rvalid && rwin) ? (5'b1 << rown) : 5'b0;
    assign r_rlast       = axi_rlast;
    assign r_rid         = (rown == 3'd2) ? 4'd3 : {1'b0, rown};
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            rst_r <= R_IDLE; rown <= 3'd1; rlast_rr <= 3'd4; rleft <= 0; rd_beats <= 0;
        end else begin
            case (rst_r)
                R_IDLE: if (rsel != 3'd7) begin rown <= rsel; rst_r <= R_ADDR; end
                R_ADDR: if (ar_fire) begin
                            rleft <= {1'b0, axi_arlen} + 5'd1;
                            rst_r <= R_DATA;
                            if (rown != 3'd0) rlast_rr <= rown;
                        end
                default: ;
            endcase
            // 数据拍(含与 AR 同拍到达的情况)
            if (axi_rvalid && rwin) begin
                rd_beats <= rd_beats + 1;
                if (((rst_r == R_DATA) ? rleft : ({1'b0, axi_arlen} + 5'd1)) == 5'd1) rst_r <= R_IDLE;
                else rleft <= ((rst_r == R_DATA) ? rleft : ({1'b0, axi_arlen} + 5'd1)) - 5'd1;
            end
        end
    end

    // =========================================================== 写
    reg [1:0] wst;                   // 0 空闲,1 地址,2 数据
    reg [1:0] wown;
    reg [1:0] wlast_rr;
    reg [4:0] wleft;
    // PDS 2025 board A/B candidate, not a proven root-cause fix. Keep a
    // registered boundary between address selection and the DDR IP. Capture
    // on the existing owner-selection edge, so AW/W handshake timing stays
    // unchanged. Writers must hold address/length/valid until AW is accepted.
    (* syn_preserve = 1 *) reg [27:0] waddr_q;
    (* syn_preserve = 1 *) reg [3:0] wlen_q;
    function [2:0] pick_w;
        input [3:0] v; input [1:0] last;
        integer k; reg [1:0] c; reg found;
        begin
            pick_w = 3'd7; found = 1'b0;
            if (v[0]) begin pick_w = 3'd0; found = 1'b1; end
            for (k = 1; k <= 3; k = k + 1) begin
                c = ((last + k - 1) % 3) + 1;
                if (!found && v[c]) begin pick_w = {1'b0, c}; found = 1'b1; end
            end
        end
    endfunction
    wire [2:0] wsel = pick_w(w_valid, wlast_rr);
    assign axi_awaddr    = waddr_q;
    assign axi_awlen     = wlen_q;
    assign axi_awuser_id = {2'b01, wown};
    assign axi_awuser_ap = 1'b0;
    assign axi_awvalid   = resetn && (wst == 2'd1) && w_valid[wown];
    assign axi_wdata     = w_data[wown*256 +: 256];
    assign axi_wstrb     = w_strb[wown*32 +: 32];
    wire   aw_fire       = axi_awvalid && axi_awready;
    wire   w_fire        = axi_wready && ((wst == 2'd2) || aw_fire);
    assign w_awready     = aw_fire ? (4'b1 << wown) : 4'b0;
    assign w_wready      = w_fire ? (4'b1 << wown) : 4'b0;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            wst <= 2'd0; wown <= 2'd1; wlast_rr <= 2'd3; wleft <= 0; wr_beats <= 0;
            waddr_q <= 0; wlen_q <= 0;
        end else begin
            if (w_fire) wr_beats <= wr_beats + 1;
            case (wst)
                2'd0: if (wsel != 3'd7) begin
                          wown <= wsel[1:0]; wst <= 2'd1;
                          waddr_q <= w_addr[wsel[1:0]*28 +: 28];
                          wlen_q <= w_len[wsel[1:0]*4 +: 4];
                      end
                2'd1: if (aw_fire) begin
                          if (wown != 2'd0) wlast_rr <= wown;
                          if (w_fire && axi_awlen == 4'd0) wst <= 2'd0;
                          else begin
                              wst   <= 2'd2;
                              wleft <= {1'b0, axi_awlen} + 5'd1 - (w_fire ? 5'd1 : 5'd0);
                          end
                      end
                2'd2: if (w_fire) begin
                          wleft <= wleft - 5'd1;
                          if (wleft == 5'd1) wst <= 2'd0;
                      end
                default: wst <= 2'd0;
            endcase
        end
    end
endmodule
