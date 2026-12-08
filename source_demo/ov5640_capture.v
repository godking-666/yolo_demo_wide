`timescale 1ns/1ps
// DVP 信号全部与 PCLK 同步。第一个字节是 RGB565[15:8]。
// 只接收从 VSYNC 下降沿到下一个上升沿之间的一帧。
module ov5640_capture #(
    parameter integer WIDTH=1280, HEIGHT=720, DROP_FRAMES=10,
    parameter integer WARMUP_SKIP_ENABLE=0
) (
    input wire pclk, resetn, run,
    input wire skip_warmup,
    input wire vsync, href,
    input wire [7:0] din,
    input wire fifo_full,
    output wire fifo_write,
    output wire [15:0] fifo_data,
    output reg done, overflow, format_error,
    output wire [31:0] frame_crc32
);
    (* async_reg="true" *) reg [1:0] run_sync;
    (* async_reg="true", syn_preserve=1 *) reg [1:0] skip_warmup_sync;
    always @(posedge pclk or negedge resetn) begin
        if (!resetn) skip_warmup_sync<=0;
        else skip_warmup_sync<={skip_warmup_sync[0],(WARMUP_SKIP_ENABLE!=0) && skip_warmup};
    end
    // 把整条源同步总线一起打拍。这样去掉了外部 DVP -> 16 位 CRC 的半周期路径,
    // 像素顺序不变。
    // 依据 ADS 综合用户指南 5.22:把直连端口的触发器打包进 I/O 寄存器。
    // 保持原有的公共采样沿、延迟和复位值。
    (* syn_preserve=1, syn_useioff=1 *) reg [7:0] din_q;
    (* syn_preserve=1, syn_useioff=1 *) reg vsync_q, href_q;
    always @(posedge pclk or negedge resetn) begin
        if (!resetn) begin din_q<=0; vsync_q<=1; href_q<=0; end
        else begin din_q<=din; vsync_q<=vsync; href_q<=href; end
    end
    reg old_vs, old_href, active, started;
    reg [7:0] dropped;
    reg [12:0] line_bytes;
    reg [10:0] lines;
    reg [7:0] high_byte;
    reg [31:0] crc;
    // 反射式 IEEE CRC32,初值 FFFFFFFF,结果取反。存储器里每个 RGB565 像素
    // 低字节在前,尽管 DVP 先传高字节。
    function [31:0] crc_pixel;
        input [31:0] previous;
        input [15:0] pixel;
        reg [31:0] c;
        integer bitn;
        begin
            c=previous ^ {16'b0,pixel};
            for (bitn=0;bitn<16;bitn=bitn+1)
                c=c[0] ? (c>>1)^32'hedb88320 : c>>1;
            crc_pixel=c;
        end
    endfunction
    assign frame_crc32=~crc;
    wire frame_start=old_vs && !vsync_q;
    wire frame_end=!old_vs && vsync_q;
    wire line_end=old_href && !href_q;
    assign fifo_write=active && run_sync[1] && !done && !overflow && !format_error &&
                      !vsync_q && href_q && line_bytes[0] && line_bytes<WIDTH*2 &&
                      lines<HEIGHT && !fifo_full;
    assign fifo_data={high_byte,din_q};
    always @(posedge pclk or negedge resetn) begin
        if (!resetn) begin
            run_sync<=0; old_vs<=1; old_href<=0; active<=0; started<=0;
            dropped<=0; line_bytes<=0; lines<=0; high_byte<=0;
            done<=0; overflow<=0; format_error<=0; crc<=32'hffffffff;
        end else begin
            run_sync<={run_sync[0],run}; old_vs<=vsync_q; old_href<=href_q;
            if (fifo_write) crc<=crc_pixel(crc,fifo_data);
            if (!run_sync[1]) active<=0;
            else if (!started) begin
                if (frame_start) begin
                    if (!skip_warmup_sync[1] && dropped<DROP_FRAMES) dropped<=dropped+1'b1;
                    else begin
                        started<=1; active<=1; line_bytes<=0; lines<=0;
                        if (href_q) begin active<=0; format_error<=1; end
                    end
                end
            end else if (active) begin
                if (href_q && !vsync_q) begin
                    if (line_bytes>=WIDTH*2 || lines>=HEIGHT) begin
                        format_error<=1; active<=0;
                    end else begin
                        line_bytes<=line_bytes+1'b1;
                        if (!line_bytes[0]) high_byte<=din_q;
                        else if (fifo_full) begin overflow<=1; active<=0; end
                    end
                end
                if (line_end) begin
                    if (line_bytes!=WIDTH*2 || lines>=HEIGHT) begin format_error<=1; active<=0; end
                    else begin lines<=lines+1'b1; line_bytes<=0; end
                end
                if (frame_end) begin
                    active<=0;
                    // 最后一个 HREF 下降沿和 VSYNC 上升沿可能在同一个沿。
                    if (!href_q && ((line_end && line_bytes==WIDTH*2 && lines==HEIGHT-1) ||
                                  (!line_end && line_bytes==0 && lines==HEIGHT))) done<=1;
                    else format_error<=1;
                end
            end
        end
    end
endmodule
