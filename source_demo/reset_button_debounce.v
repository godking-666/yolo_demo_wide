`timescale 1ns / 1ps

// 低有效复位按键:按下立即复位,只有在持续稳定为高一段时间后才释放。
// 必须用一直在跑的参考时钟,不能用 PLL 被 resetn_out 复位住的时钟。
// 默认:125 MHz 下 20 ms。
module reset_button_debounce #(
    parameter integer STABLE_CYCLES = 2_500_000
) (
    input  wire clk,
    input  wire keyn,
    output reg  resetn_out = 1'b0
);
    localparam integer FILTER_CYCLES = (STABLE_CYCLES < 1) ? 1 : STABLE_CYCLES;
    localparam integer COUNT_WIDTH = (FILTER_CYCLES <= 1) ? 1 : $clog2(FILTER_CYCLES);
    localparam [COUNT_WIDTH-1:0] LAST_COUNT = FILTER_CYCLES - 1;

    // FPGA 上电初值保持复位有效,即使 KEY0 一开始就是松开的。
    // 两级都异步置位,在参考时钟沿上释放。
    reg [1:0] key_release_sync = 2'b00;
    reg [COUNT_WIDTH-1:0] stable_count = {COUNT_WIDTH{1'b0}};

    always @(posedge clk or negedge keyn) begin
        if (!keyn)
            key_release_sync <= 2'b00;
        else
            key_release_sync <= {key_release_sync[0], 1'b1};
    end

    always @(posedge clk or negedge keyn) begin
        if (!keyn) begin
            stable_count <= {COUNT_WIDTH{1'b0}};
            resetn_out <= 1'b0;
        end else if (!key_release_sync[1]) begin
            stable_count <= {COUNT_WIDTH{1'b0}};
            resetn_out <= 1'b0;
        end else if (!resetn_out) begin
            if (stable_count == LAST_COUNT)
                resetn_out <= 1'b1;
            else
                stable_count <= stable_count + 1'b1;
        end
    end
endmodule
