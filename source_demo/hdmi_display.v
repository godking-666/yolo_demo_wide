`timescale 1ns/1ps
// ============================================================================
// hdmi_display  --  相机帧缓冲 -> 720p60 视频 + 识别结果叠加(框 / 文字 / 裁剪区)
//
// core_clk 域:MMIO 寄存器 + DDR 读(16 拍突发,每帧 57600 拍 = 1280x720 RGB565)
// pix_clk 域(74.25 MHz):720p 时序、像素解包、叠加.两域之间是 256 位异步 FIFO.
// 帧同步:像素域在场同步期间拉 frame_rst,两侧 FIFO 指针一起复位,读侧从帧首重新读
//        -> 每帧自动对齐(没有旧方案的"上下错几行").
//
// 寄存器(偏移):
//   0x000 ID "HDM1"
//   0x004 CTRL  bit0 视频开  bit1 画裁剪框  bit2 文字开  bit3 顶部压暗  bit4 显示缓冲(0=A 1=B)
//   0x008 STAT  {欠流计数[15:0], 帧计数[15:0]}(像素域计数,仅调试)
//   0x010+16*i  框 i(i=0..7,全屏版 8 个框):+0 {y0,x0}  +4 {y1,x1}  +8 {使能[31], RGB888[23:0]}(1280x720 坐标)
//               +12 框标签 {字数[31:28](0=不显示,最多 12), ly[25:16], lx[10:0]}(标签左上角,16x32 字,框色底黑字)
//   0x0F0 文字颜色 RGB888
//   0x100..0x19F 文字缓冲:2 行 x 80 字符(ASCII),按字写(低字节在前)
//   0x1A0..0x1FF 框标签文字:框 i 占 12 字节(3 个字)= 0x1A0 + 12*i(ASCII,低字节在前)
// 标签随文字开关(CTRL bit2)一起显示/隐藏;旧固件不写 +12,字数为 0,不显示标签.
// 寄存器在 core_clk 写、在 pix_clk 读(准静态,每帧至多变一次),约束里设 max_delay.
// ============================================================================
module hdmi_display #(
    parameter [27:0] FRAME_A = 28'h0400000,     // 字地址 = 字节 0x0100_0000
    parameter [27:0] FRAME_B = 28'h0480000
) (
    input  wire        clk, resetn,
    input  wire        req_valid, req_write,
    input  wire [31:0] req_addr, req_wdata,
    output wire        req_ready,
    output reg         rsp_valid, rsp_error,
    output reg  [31:0] rsp_rdata,
    output wire [27:0] araddr,
    output wire [3:0]  arlen,
    output wire        arvalid,
    input  wire        arready,
    input  wire        rvalid,
    input  wire [255:0] rdata,
    input  wire        pix_clk, pix_resetn,
    output reg  [23:0] vid_rgb,
    output reg         vid_de, vid_hs, vid_vs
);
    // ------------------------------------------------------------ 720p60 时序
    localparam H_ACT = 1280, H_FP = 110, H_SYNC = 40, H_TOT = 1650;
    localparam V_ACT = 720,  V_FP = 5,   V_SYNC = 5,  V_TOT = 750;
    localparam integer BEATS = 1280 * 720 * 2 / 32;          // 57600

    // ============================================================ MMIO 寄存器(core_clk 域)
    reg [4:0]  ctrl;
    localparam integer NB = 8;                   // 框数(全屏版 4 -> 8)
    reg [31:0] box_a [0:NB-1], box_b [0:NB-1], box_c [0:NB-1], box_l [0:NB-1];
    reg [23:0] txt_col;
    reg [31:0] txt [0:39];                       // 2 行 x 80 字符,按字存
    reg [15:0] st_under_pix, st_frames_pix;
    assign req_ready = resetn && !rsp_valid;
    wire acc = req_valid && req_ready;
    integer bi;
    wire       box_w = (req_addr[11:8] == 4'h0) && (req_addr[7:4] >= 4'd1) && (req_addr[7:4] <= 4'd8);
    wire [2:0] box_i = req_addr[6:4] - 3'd1;
    always @(posedge clk) begin
        if (!resetn) begin
            rsp_valid <= 1'b0; rsp_error <= 1'b0; rsp_rdata <= 32'd0;
            ctrl <= 5'b00101; txt_col <= 24'hffffff;      // 复位默认:视频 + 文字,不画裁剪框(全屏版没有裁剪区)
            for (bi = 0; bi < NB; bi = bi + 1) begin box_a[bi] <= 0; box_b[bi] <= 0; box_c[bi] <= 0; box_l[bi] <= 0; end
        end else begin
            rsp_valid <= acc; rsp_error <= 1'b0; rsp_rdata <= 32'd0;
            if (acc) begin
                if (req_write) begin
                    if (req_addr[11:0] == 12'h004) ctrl <= req_wdata[4:0];
                    else if (req_addr[11:0] == 12'h0f0) txt_col <= req_wdata[23:0];
                    else if (box_w) begin                      // 0x010..0x08F
                        case (req_addr[3:2])
                            2'd0: box_a[box_i] <= req_wdata;
                            2'd1: box_b[box_i] <= req_wdata;
                            2'd2: box_c[box_i] <= req_wdata;
                            default: box_l[box_i] <= req_wdata;
                        endcase
                    end
                end else begin
                    case (req_addr[11:0])
                        12'h000: rsp_rdata <= 32'h48444d31;
                        12'h004: rsp_rdata <= {27'd0, ctrl};
                        12'h008: rsp_rdata <= {st_under_pix, st_frames_pix};
                        default: rsp_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
    // 文字缓冲:单独的写口(分布式 RAM,像素域异步读)
    wire txt_we = acc && req_write && (req_addr[11:8] == 4'h1) && (req_addr[7:0] < 8'd160);
    always @(posedge clk) if (txt_we) txt[req_addr[7:2]] <= req_wdata;
    // 框标签文字:8 x 12 字节 = 24 个字(0x1A0..0x1FF)
    reg [31:0] lab [0:23];
    wire [7:0] lab_off = req_addr[7:0] - 8'hA0;
    wire lab_we = acc && req_write && (req_addr[11:8] == 4'h1) && (req_addr[7:0] >= 8'hA0);
    always @(posedge clk) if (lab_we) lab[lab_off[6:2]] <= req_wdata;

    // ============================================================ 帧复位跨域
    reg  frame_rst_pix;                          // 像素域产生(场同步期间为 1)
    (* async_reg = "true" *) reg [2:0] frs_c;
    always @(posedge clk) frs_c <= {frs_c[1:0], frame_rst_pix};
    wire frame_rst_c = frs_c[2] || !resetn;

    // ============================================================ 异步 FIFO(256 位 x 128)
    localparam AW = 7, DEPTH = 128;
    reg  [255:0] fmem [0:DEPTH-1];
    reg  [AW:0]  wbin, wgray, rbin, rgray;
    (* async_reg = "true" *) reg [AW:0] rgray_s1, rgray_s2;     // 读指针 -> 写域
    (* async_reg = "true" *) reg [AW:0] wgray_s1, wgray_s2;     // 写指针 -> 读域
    function [AW:0] g2b; input [AW:0] g; integer k;
        begin g2b[AW] = g[AW]; for (k = AW - 1; k >= 0; k = k - 1) g2b[k] = g2b[k + 1] ^ g[k]; end
    endfunction
    wire [AW:0] rbin_c = g2b(rgray_s2);
    wire [AW:0] used_c = wbin - rbin_c;

    // ============================================================ DDR 读(core_clk)
    reg         vid_buf;
    reg  [27:0] rd_addr;
    reg  [16:0] rd_left;                          // 剩余要发的拍数
    reg  [4:0]  inflight, drop;
    reg         ar_pend;
    // 空间:已用 + 在飞 + 本次 16 拍 <= DEPTH
    wire room = ({1'b0, used_c} + inflight + 9'd16) <= DEPTH;
    assign arvalid = ar_pend;
    assign araddr  = rd_addr;
    assign arlen   = 4'd15;
    wire [4:0] inflight_n = inflight + ((ar_pend && arready) ? 5'd16 : 5'd0) - (rvalid ? 5'd1 : 5'd0);
    always @(posedge clk) begin
        if (!resetn) begin inflight <= 0; drop <= 0; end
        else begin
            inflight <= inflight_n;
            // 帧复位时还在飞的拍属于旧帧:记下来,回来后丢弃
            if (frame_rst_c) drop <= inflight_n;
            else if (rvalid && drop != 0) drop <= drop - 5'd1;
        end
        if (frame_rst_c) begin
            wbin <= 0; wgray <= 0;
            rgray_s1 <= 0; rgray_s2 <= 0;
            ar_pend <= 1'b0;
            rd_left <= BEATS;
            vid_buf <= ctrl[4];
            rd_addr <= ctrl[4] ? FRAME_B : FRAME_A;
        end else begin
            rgray_s1 <= rgray; rgray_s2 <= rgray_s1;
            if (!ar_pend && rd_left != 0 && room && drop == 0) ar_pend <= 1'b1;
            if (ar_pend && arready) begin
                ar_pend <= 1'b0;
                rd_addr <= rd_addr + 28'd128;          // 16 拍 x 8 字
                rd_left <= rd_left - 17'd16;
            end
            if (rvalid && drop == 0) begin
                fmem[wbin[AW-1:0]] <= rdata;
                wbin  <= wbin + 1'b1;
                wgray <= (wbin + 1'b1) ^ ((wbin + 1'b1) >> 1);
            end
        end
    end

    // ============================================================ 像素域
    reg [10:0] hc;
    reg [9:0]  vc;
    always @(posedge pix_clk) begin
        if (!pix_resetn) begin hc <= 0; vc <= V_ACT + V_FP; end      // 从场同步开始:第一帧前先复位/预取 FIFO
        else if (hc == H_TOT - 1) begin hc <= 0; vc <= (vc == V_TOT - 1) ? 10'd0 : vc + 1'b1; end
        else hc <= hc + 1'b1;
    end
    wire de0 = (hc < H_ACT) && (vc < V_ACT);
    wire hs0 = (hc >= H_ACT + H_FP) && (hc < H_ACT + H_FP + H_SYNC);
    wire vs0 = (vc >= V_ACT + V_FP) && (vc < V_ACT + V_FP + V_SYNC);
    always @(posedge pix_clk) frame_rst_pix <= !pix_resetn || vs0;

    // 读侧 FIFO(像素域):head = 同步读出的下一拍,cur = 正在显示的 16 像素
    reg  [255:0] head, cur;
    reg          head_v, cur_v;
    wire [AW:0]  wbin_p = g2b(wgray_s2);
    wire         fempty = (wbin_p == rbin);
    wire         beat_end = de0 && (hc[3:0] == 4'd15);
    reg  [15:0]  under, frames;
    always @(posedge pix_clk) begin
        if (!pix_resetn) begin under <= 0; frames <= 0; end
        else if (vs0 && hc == 0 && vc == V_ACT + V_FP) frames <= frames + 1'b1;
        if (frame_rst_pix) begin
            rbin <= 0; rgray <= 0; wgray_s1 <= 0; wgray_s2 <= 0;
            cur_v <= 1'b0; head_v <= 1'b0;
        end else begin
            wgray_s1 <= wgray; wgray_s2 <= wgray_s1;
            if (!head_v && !fempty) begin
                head   <= fmem[rbin[AW-1:0]];
                head_v <= 1'b1;
                rbin   <= rbin + 1'b1;
                rgray  <= (rbin + 1'b1) ^ ((rbin + 1'b1) >> 1);
            end
            if ((beat_end || !cur_v) && head_v) begin
                cur <= head; cur_v <= 1'b1; head_v <= 1'b0;
            end else if (beat_end) begin
                cur_v <= 1'b0;
                // 一帧最后一拍之后本来就没有数据了,不算欠流
                if (pix_resetn && !(vc == V_ACT - 1 && hc == H_ACT - 1)) under <= under + 1'b1;
            end
        end
    end
    always @(posedge clk) begin st_under_pix <= under; st_frames_pix <= frames; end

    // ---- 阶段 A:取像素 + 文字地址 ----
    wire [15:0] p565 = cur[hc[3:0]*16 +: 16];
    wire [23:0] cam_rgb = cur_v ? {p565[15:11], p565[15:13], p565[10:5], p565[10:9], p565[4:0], p565[4:2]}
                                : 24'h303030;
    // 文字:2 行,每字 16x32(8x16 点阵放大 2 倍),行 0 在 y=4..35,行 1 在 y=38..69,x 从 8 开始
    wire        in_l0 = (vc >= 10'd4)  && (vc < 10'd36);
    wire        in_l1 = (vc >= 10'd38) && (vc < 10'd70);
    wire [10:0] tx = hc - 11'd8;
    wire [6:0]  tcol = tx[10:4];
    wire        in_txt = (in_l0 || in_l1) && (hc >= 11'd8) && (tcol < 7'd79);
    wire [9:0]  ty = in_l0 ? (vc - 10'd4) : (vc - 10'd38);
    wire [7:0]  tidx = (in_l1 ? 8'd80 : 8'd0) + tcol;
    wire [31:0] tword = txt[tidx[7:2]];
    wire [7:0]  tch = tword[tidx[1:0]*8 +: 8];
    reg  [23:0] a_rgb;
    reg         a_de, a_hs, a_vs, a_txt, a_band, a_crop;
    reg  [2:0]  a_bit;
    reg  [NB-1:0] box_hit;
    reg  [6:0]  a_tch; reg [3:0] a_trow;
    // 框标签命中(框 0 优先):lx <= hc < lx + 16*字数,ly <= vc < ly + 32
    reg  [NB-1:0] lab_hit_c;
    reg  [10:0] lab_dx_c [0:NB-1];
    reg  [9:0]  lab_dy_c [0:NB-1];
    integer lq;
    always @* begin
        for (lq = 0; lq < NB; lq = lq + 1) begin
            lab_dx_c[lq] = hc - box_l[lq][10:0];
            lab_dy_c[lq] = vc - box_l[lq][25:16];
            lab_hit_c[lq] = box_c[lq][31] && (box_l[lq][31:28] != 4'd0) && ctrl[2] &&
                            (hc >= box_l[lq][10:0]) && (lab_dx_c[lq] < {3'd0, box_l[lq][31:28], 4'd0}) &&
                            (vc >= box_l[lq][25:16]) && (lab_dy_c[lq] < 10'd32);
        end
    end
    reg  [2:0]  lab_q_c;                         // 命中的最小框号(框 0 优先)
    integer lp;
    always @* begin
        lab_q_c = 3'd0;
        for (lp = NB - 1; lp >= 0; lp = lp - 1) if (lab_hit_c[lp]) lab_q_c = lp[2:0];
    end
    reg         a_lab; reg [2:0] a_labq; reg [3:0] a_labcol, a_labrow; reg [2:0] a_labbit;
    reg  [10:0] a_x; reg [9:0] a_y;
    integer q;
    always @(posedge pix_clk) begin
        a_rgb <= cam_rgb; a_de <= de0; a_hs <= hs0; a_vs <= vs0;
        a_txt <= in_txt && ctrl[2]; a_bit <= tx[3:1];
        a_tch <= (tch[6:0] < 7'd32) ? 7'd32 : tch[6:0]; a_trow <= ty[4:1];
        a_lab <= |lab_hit_c; a_labq <= lab_q_c;
        a_labcol <= lab_dx_c[lab_q_c][7:4]; a_labbit <= lab_dx_c[lab_q_c][3:1]; a_labrow <= lab_dy_c[lab_q_c][4:1];
        a_band <= ctrl[3] && (vc < 10'd74);
        // 裁剪框 = 预处理的中央 640×640(x 320..959, y 40..679),框线画在区域外侧 3 像素
        a_crop <= ctrl[1] && (
            (((hc >= 11'd317 && hc < 11'd320) || (hc >= 11'd960 && hc < 11'd963)) && vc >= 10'd37 && vc < 10'd683) ||
            (((vc >= 10'd37 && vc < 10'd40) || (vc >= 10'd680 && vc < 10'd683)) && hc >= 11'd317 && hc < 11'd963));
        for (q = 0; q < NB; q = q + 1)
            box_hit[q] <= box_c[q][31] &&
                ((hc >= box_a[q][10:0] && hc <= box_b[q][10:0] &&
                  ((vc >= box_a[q][25:16] && vc < box_a[q][25:16] + 10'd3) ||
                   (vc + 10'd3 > box_b[q][25:16] && vc <= box_b[q][25:16]))) ||
                 (vc >= box_a[q][25:16] && vc <= box_b[q][25:16] &&
                  ((hc >= box_a[q][10:0] && hc < box_a[q][10:0] + 11'd3) ||
                   (hc + 11'd3 > box_b[q][10:0] && hc <= box_b[q][10:0]))));
    end
    // ---- 阶段 A2:选字(标签优先于顶部文字),字库取址(同步 ROM,下一拍出点阵)----
    wire [6:0]  lab_ci = {1'b0, a_labq, 3'b000} + {2'b00, a_labq, 2'b00} + {3'b000, a_labcol};   // 12*q + 列(0..95)
    wire [31:0] lab_w = lab[lab_ci[6:2]];
    wire [7:0]  lab_ch8 = lab_w[lab_ci[1:0]*8 +: 8];
    wire [6:0]  lab_ch = (lab_ch8[6:0] < 7'd32 || a_labcol > 4'd11) ? 7'd32 : lab_ch8[6:0];
    wire [7:0] frow;
    font_rom u_font (.clk(pix_clk), .ch(a_lab ? lab_ch : a_tch), .row(a_lab ? a_labrow : a_trow), .bits(frow));
    reg  [23:0] a2_rgb;
    reg         a2_de, a2_hs, a2_vs, a2_txt, a2_band, a2_crop, a2_lab;
    reg  [2:0]  a2_bit;
    reg  [NB-1:0] a2_hit;
    reg  [23:0] a2_labcol;
    always @(posedge pix_clk) begin
        a2_rgb <= a_rgb; a2_de <= a_de; a2_hs <= a_hs; a2_vs <= a_vs;
        a2_txt <= a_txt; a2_band <= a_band; a2_crop <= a_crop; a2_lab <= a_lab;
        a2_bit <= a_lab ? a_labbit : a_bit; a2_hit <= box_hit;
        a2_labcol <= box_c[a_labq][23:0];
    end
    // ---- 阶段 B:像素颜色 ----
    reg  [2:0]  hit_q;                           // 命中的最小框号(框 0 优先,与 4 框版的优先级相同)
    integer hp;
    always @* begin
        hit_q = 3'd0;
        for (hp = NB - 1; hp >= 0; hp = hp - 1) if (a2_hit[hp]) hit_q = hp[2:0];
    end
    reg  [23:0] b_rgb;
    reg         b_de, b_hs, b_vs, b_on, b_lab;
    always @(posedge pix_clk) begin
        b_de <= a2_de; b_hs <= a2_hs; b_vs <= a2_vs; b_lab <= a2_lab;
        b_on <= (a2_txt || a2_lab) && frow[3'd7 - a2_bit];
        // 优先级:框标签(框色底)> 框 > 裁剪线 > 压暗背景
        if (a2_lab)          b_rgb <= a2_labcol;
        else if (|a2_hit)    b_rgb <= box_c[hit_q][23:0];
        else if (a2_crop)    b_rgb <= 24'hc0c0c0;
        else if (a2_band)    b_rgb <= {1'b0, a2_rgb[23:17], 1'b0, a2_rgb[15:9], 1'b0, a2_rgb[7:1]};
        else                 b_rgb <= a2_rgb;
    end
    // ---- 阶段 C:文字叠加 + 输出寄存 ----
    always @(posedge pix_clk) begin
        vid_de <= b_de; vid_hs <= b_hs; vid_vs <= b_vs;
        vid_rgb <= !ctrl[0] ? 24'h000000 : (b_on ? (b_lab ? 24'h000000 : txt_col) : b_rgb);
    end
endmodule
