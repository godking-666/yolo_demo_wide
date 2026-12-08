`timescale 1ns/1ps
// Full-frame 1280x720 RGB565 -> 256x144, TPU input layout (v4 全屏, 2026-11).
//
// v4:整帧按 5:1 最近邻采样(源像素 x = 5u+2, y = 5v+2),输出 256x144,覆盖整个画面(v3 只取中央 640x640 -> 128x128)。
//   每个输出行:
//   1. 读:源行 y = 5v+2 的整行 2560 字节(10 个 256 B 对齐的 8 拍突发)读进行缓冲(80 x 32 B,LUT RAM);
//   2. 生成:每拍出 1 个像素,{R^0x80, G^0x80, B^0x80, 0 x5} 共 8 字节,4 个像素拼成一拍 32 B 放进输出缓冲(64 x 32 B),
//      CRC32 每拍处理 8 字节;
//   3. 写:64 拍输出用 8 个 8 拍突发写回.
//   像素格式、CRC 算法、寄存器表、认领/帧号握手、出错与取消语义与 v3 相同;只改几何(寄存器 14 = 高:宽 = 144:256).
// 行起点:源缓冲 + (2+5v)*2560 字节(2560 是 256 的倍数,整行 10 个块);行内像素字节位置 = 2*(5u+2) = 4+10u.
// 输出到 DDR 本地 0x02000000(CPU 0x42000000),294912 字节 / 9216 拍.
module preprocess_mmio #(parameter integer CLK_HZ=93750000,
    parameter integer OUTPUT_HOLD_ENABLE=0,
    parameter integer TPU_FORMAT=1) (
    input wire output_hold,
    output wire [31:0] result_seq,
    output wire result_buf,
    input wire clk, resetn,
    input wire req_valid, req_write,
    input wire [1:0] req_size,
    input wire [31:0] req_addr, req_wdata,
    input wire [3:0] req_wstrb,
    output wire req_ready,
    output reg rsp_valid, rsp_error,
    output reg [31:0] rsp_rdata,
    input wire camera_dual_mode, source_geometry_ok,
    input wire [1:0] cpu_owned,
    input wire [31:0] source_seq0, source_seq1,
    output reg busy, done,
    output wire [1:0] source_hold,
    output wire [27:0] araddr, awaddr,
    output wire [3:0] arlen, awlen,
    output wire arvalid, awvalid,
    output wire [255:0] wdata,
    input wire arready, rvalid, rlast, awready, wready, read_protocol_error,
    input wire [3:0] rid,
    input wire [255:0] rdata
);
    localparam IDLE=0, RADDR=1, RDATA=2, GEN=3, WADDR=4, WDATA=5, FINISH=6, HANG=7;
    localparam [31:0] OUT_BYTES_P = 32'd294912;     // 256*144*8
    localparam [31:0] OUT_BEATS_P = 32'd9216;
    localparam [31:0] NPIX        = 32'd36864;
    localparam [31:0] ROW0_OFF    = 32'h00001400;   // (y=2)*2560:第 0 行起点(256 B 对齐)
    localparam [31:0] ROW_STEP    = 32'd12800;      // 5 行
    localparam [7:0]  LAST_ROW    = 8'd143;
    localparam [11:0] GP0         = 12'd4;          // 第 0 个像素在行内的字节位置 = 2*2
    reg [2:0] state;
    reg selected_buf, active_buf;
    reg [31:0] expected_seq, job_seq, published_seq;
    assign result_seq=published_seq;
    assign result_buf=active_buf;
    wire output_locked=(OUTPUT_HOLD_ENABLE!=0) ? output_hold : 1'b0;
    reg error_latched, aborting;
    reg [7:0] error_code;
    reg [31:0] timer, elapsed, produced_bytes, pixels, writes, reads;
    reg [31:0] row_base;            // 当前行第一个 256 B 块的字节地址
    reg [7:0]  y;                   // 输出行 0..143
    reg [3:0]  rburst;              // 0..9
    reg [2:0]  rbeat;               // 突发内第几拍
    reg [6:0]  rindex;              // 行缓冲写指针 0..79
    reg [2:0]  wburst;              // 0..7
    reg [2:0]  wbeat;
    // 生成流水:g1 读行缓冲 + 选像素;g2 打包 + CRC
    reg [8:0]  gx;                  // 已发出的像素 0..256
    reg [11:0] gp;                  // 像素在 2560 B 行缓冲里的字节位置 = 4 + 10*gx
    reg        g1_v; reg [7:0] g1_x; reg [15:0] g1_pix;
    reg [255:0] obeat;              // 正在拼的输出拍
    reg [31:0] crc, published_crc;

    wire rbeat_in, ob_we;
    reg [255:0] rowbuf [0:79];
    reg [255:0] outbuf [0:63];
    always @(posedge clk) if (rbeat_in) rowbuf[rindex] <= rdata;
    always @(posedge clk) if (ob_we) outbuf[g1_x[7:2]] <= {px8, obeat[191:0]};
    wire [255:0] rb_q = rowbuf[gp[11:5]];
    wire [15:0]  rb_pix = rb_q[gp[4:1]*16 +: 16];

    // 8 字节 {R^80,G^80,B^80,0,0,0,0,0}(字节 0 在最低位)
    wire [7:0] r8 = {g1_pix[15:11], g1_pix[15:13]};
    wire [7:0] g8 = {g1_pix[10:5],  g1_pix[10:9]};
    wire [7:0] b8 = {g1_pix[4:0],   g1_pix[4:2]};
    wire [63:0] px8 = {40'd0, b8 ^ 8'h80, g8 ^ 8'h80, r8 ^ 8'h80};
    function [31:0] crc_bytes8;                    // 依次处理 8 个字节,与逐字节 CRC 相同
        input [31:0] previous;
        input [63:0] d;
        reg [31:0] c;
        integer n, k;
        begin
            c = previous;
            for (k = 0; k < 8; k = k + 1) begin
                c = c ^ {24'b0, d[k*8 +: 8]};
                for (n = 0; n < 8; n = n + 1) c = c[0] ? (c >> 1) ^ 32'hedb88320 : c >> 1;
            end
            crc_bytes8 = c;
        end
    endfunction

    wire [31:0] selected_seq=selected_buf ? source_seq1 : source_seq0;
    assign source_hold=busy ? (active_buf ? 2'b10 : 2'b01) : 2'b00;
    assign req_ready=resetn && !rsp_valid;
    wire accept=req_valid && req_ready;
    wire command=accept && req_write && req_addr==4 && req_size==2 && req_wstrb==15;
    wire start_cmd=command && req_wdata==1 && !busy && !output_locked && camera_dual_mode &&
                   source_geometry_ok && cpu_owned[selected_buf] && expected_seq==selected_seq &&
                   !read_protocol_error;
    wire abort_cmd=command && req_wdata==2;
    wire clear_cmd=command && req_wdata==4 && !busy && !output_locked && !read_protocol_error;
    wire select_cmd=accept && req_write && req_addr==12 && req_size==2 && req_wstrb==15 &&
                    !busy && req_wdata<=1;
    wire token_cmd=accept && req_write && req_addr==16 && req_size==2 && req_wstrb==15 && !busy;
    wire expired=busy && timer>=CLK_HZ*3;
    wire cancel=aborting || abort_cmd || expired || read_protocol_error;
    assign rbeat_in = (state==RDATA || (state==RADDR && arready)) && rvalid;
    assign ob_we = (state==GEN) && !cancel && g1_v && (g1_x[1:0]==2'd3);
    wire wbeat_out = wready && (state==WDATA || (state==WADDR && awready));

    wire [31:0] rd_addr_b = row_base + {20'd0, rburst, 8'd0};
    assign arvalid = resetn && state==RADDR;
    assign araddr  = rd_addr_b[29:2];               // 32 位字地址
    assign arlen   = 4'd7;
    assign awvalid = resetn && state==WADDR;
    assign awaddr  = 28'h0800000 + (writes << 3);  // 本地字节 0x02000000 / 4
    assign awlen   = 4'd7;
    assign wdata   = outbuf[{wburst, wbeat}];
    wire gen_done  = (gx == 9'd256) && !g1_v;

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            state<=IDLE; selected_buf<=0; active_buf<=0;
            expected_seq<=0; job_seq<=0; published_seq<=0;
            busy<=0; done<=0; error_latched<=0; aborting<=0; error_code<=0;
            timer<=0; elapsed<=0; produced_bytes<=0; pixels<=0; writes<=0; reads<=0;
            row_base<=0; y<=0; rburst<=0; rbeat<=0; rindex<=0; wburst<=0; wbeat<=0;
            gx<=0; gp<=0; g1_v<=0; g1_x<=0; g1_pix<=0; obeat<=0;
            crc<=32'hffffffff; published_crc<=0;
            rsp_valid<=0; rsp_error<=0; rsp_rdata<=0;
        end else begin
            rsp_valid<=0;
            if (accept) begin
                rsp_valid<=1; rsp_error<=0; rsp_rdata<=0;
                if(req_size!=2 || req_addr[1:0]!=0 || req_addr>60) rsp_error<=1;
                else if(req_write) begin
                    if(!(start_cmd || abort_cmd || clear_cmd || select_cmd || token_cmd)) rsp_error<=1;
                end else case(req_addr[5:2])
                    0: rsp_rdata<=32'h50525002;
                    1: rsp_rdata<=0;
                    2: rsp_rdata<={29'b0,(error_latched|read_protocol_error),done,busy};
                    3: rsp_rdata<={31'b0,selected_buf};
                    4: rsp_rdata<=expected_seq;
                    5: rsp_rdata<=done ? published_seq : 0;
                    6: rsp_rdata<=32'h42000000;
                    7: rsp_rdata<=done ? OUT_BYTES_P : 0;
                    8: rsp_rdata<=done ? published_crc : 0;
                    9: rsp_rdata<=read_protocol_error ? 32'd3 : {24'b0,error_code};
                    10: rsp_rdata<=reads;
                    11: rsp_rdata<=writes;
                    12: rsp_rdata<=produced_bytes;
                    13: rsp_rdata<=busy ? timer : elapsed;
                    14: rsp_rdata<=32'h00900100; // height:width = 144:256
                    15: rsp_rdata<={31'b0,active_buf};
                endcase
            end
            if(select_cmd) selected_buf<=req_wdata[0];
            if(token_cmd) expected_seq<=req_wdata;
            if(clear_cmd) begin done<=0; error_latched<=0; error_code<=0; published_crc<=0; end
            if(start_cmd) begin
                active_buf<=selected_buf; job_seq<=selected_seq;
                busy<=1; done<=0; error_latched<=0; aborting<=0; error_code<=0;
                timer<=0; elapsed<=0; produced_bytes<=0; pixels<=0; writes<=0; reads<=0;
                row_base<=(selected_buf ? 32'h01200000 : 32'h01000000) + ROW0_OFF;
                y<=0; rburst<=0; rbeat<=0; rindex<=0; wburst<=0; wbeat<=0;
                gx<=0; gp<=GP0; g1_v<=0; obeat<=0; crc<=32'hffffffff;
                published_seq<=0; published_crc<=0; state<=RADDR;
            end else if(busy) begin
                if(!expired) timer<=timer+1'b1;
                if(cancel && !aborting) begin
                    done<=0; error_latched<=1; aborting<=1;
                    error_code<=abort_cmd ? 8'd1 : 8'd2;
                end
                case(state)
                    // ---------------- 读一行(10 个 8 拍突发);取消要等当前突发收完
                    RADDR, RDATA: begin
                        if (state==RADDR && arready) state<=RDATA;
                        if (rbeat_in) begin
                            reads<=reads+1'b1;
                            rindex<=rindex+1'b1;
                            rbeat<=rbeat+1'b1;
                            if (rid!=4'd3 || (rlast != (rbeat==3'd7))) begin
                                state<=HANG; error_latched<=1; error_code<=3;
                            end else if (rbeat==3'd7) begin
                                if (cancel) begin busy<=0; elapsed<=timer; state<=IDLE; end
                                else if (rburst==4'd9) begin
                                    rburst<=0; state<=GEN;
                                    gx<=0; gp<=GP0; g1_v<=0;
                                end else begin rburst<=rburst+1'b1; state<=RADDR; end
                            end
                        end
                    end
                    // ---------------- 生成 256 个像素(每拍 1 个),拼进输出缓冲
                    GEN: if (cancel) begin busy<=0; elapsed<=timer; state<=IDLE; end
                         else begin
                        g1_v <= (gx < 9'd256);
                        if (gx < 9'd256) begin
                            g1_x <= gx[7:0]; g1_pix <= rb_pix;
                            gx <= gx + 1'b1; gp <= gp + 12'd10;
                        end
                        if (g1_v) begin
                            obeat[g1_x[1:0]*64 +: 64] <= px8;
                            crc <= crc_bytes8(crc, px8);
                            produced_bytes <= produced_bytes + 32'd8;
                            pixels <= pixels + 1'b1;
                        end
                        if (gen_done) begin state<=WADDR; wburst<=0; wbeat<=0; end
                    end
                    // ---------------- 写 64 拍(8 个 8 拍突发)
                    WADDR, WDATA: begin
                        if (state==WADDR && awready) state<=WDATA;
                        if (wbeat_out) begin
                            writes<=writes+1'b1;
                            wbeat<=wbeat+1'b1;
                            if (wbeat==3'd7) begin
                                if (cancel) begin busy<=0; elapsed<=timer; state<=IDLE; end
                                else if (wburst==3'd7) begin
                                    wburst<=0;
                                    if (y==LAST_ROW) state<=FINISH;
                                    else begin
                                        y<=y+1'b1; row_base<=row_base+ROW_STEP;
                                        rburst<=0; rbeat<=0; rindex<=0; state<=RADDR;
                                    end
                                end else begin wburst<=wburst+1'b1; state<=WADDR; end
                            end
                        end
                    end
                    FINISH: begin
                        busy<=0; elapsed<=timer; state<=IDLE;
                        if(!cancel && produced_bytes==OUT_BYTES_P && pixels==NPIX && writes==OUT_BEATS_P) begin
                            done<=1; published_seq<=job_seq; published_crc<=~crc;
                        end else if(!cancel) begin error_latched<=1; error_code<=4; end
                    end
                    default: begin end // HANG retains source lock until global reset.
                endcase
                if(read_protocol_error) begin
                    if((state!=WADDR && state!=WDATA) || (wbeat_out && wbeat==3'd7)) state<=HANG;
                    busy<=1; done<=0; error_latched<=1; aborting<=1; error_code<=3;
                end
            end else if(abort_cmd) begin
                done<=0; error_latched<=1; error_code<=1; published_crc<=0;
            end
        end
    end
endmodule
