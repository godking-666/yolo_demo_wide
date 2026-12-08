`timescale 1ns/1ps
// RTL8211F-CG 管理模块,与 KEY0 / CPU 复位和 PHY 的 RXC 无关。
// clk 接一直在跑的 125 MHz 参考时钟。寄存器初值提供 FPGA 配置时的上电复位。
// restart 是可选的同步请求,用来复位 / 重新配置 PHY;
// 正式顶层里接低。
//
// 依据:提供的 RTL8211F(I)-CG Rev 1.4 手册 7.10/7.11/7.17 节、
// 表 26/31/39/59 和 9.3 节注 6:复位保持 >=10ms,释放后等待
// 200ms,覆盖访问等待和 100ms 配置窗口。
// 延迟寄存器的设置与 Linux 内核源码一致:
// https://github.com/torvalds/linux/blob/master/drivers/net/phy/realtek/realtek_main.c
// RTL8211F_RGMII_PAGE=0xd08,TXCR=0x11 bit8,RXCR=0x15 bit3,两者都是 2ns。
// 用读-改-写保留厂商的其余位;必须回读确认。
// 先扫描地址 1..7,再把地址 0 作为单 PHY 板的兜底。
// 手册表 11/表 37:地址 0 广播默认会响应,而
// strap 为 000 时锁存非零地址(PHYCR1 bit6)默认关闭。
// 提供的板卡手册没有标明实际的地址 strap 电阻。
module eth_phy_init #(
    parameter integer RESET_CYCLES = 1_250_000,
    parameter integer SETTLE_CYCLES = 25_000_000,
    parameter integer POLL_CYCLES = 1_250_000,
    parameter integer MDC_HALF_CYCLES = 63
) (
    input wire clk,
    input wire restart,
    output reg phy_rstn = 1'b0,
    output wire mdc,
    inout wire mdio,
    output reg ready = 1'b0,
    output reg link_up = 1'b0,
    output reg fault = 1'b0
);
    localparam [2:0] S_RESET=0, S_SETTLE=1, S_ISSUE=2, S_WAIT=3,
                     S_POLL=4, S_FAULT=5;
    reg [2:0] state = S_RESET;
    reg [31:0] timer = 0;
    reg [5:0] step = 0;
    reg [4:0] phy_addr = 1;
    reg [15:0] scratch = 0;
    reg cmd_start = 0;
    reg cmd_read;
    reg [4:0] cmd_reg;
    reg [15:0] cmd_data;
    wire mdio_busy, mdio_done, mdio_error;
    wire [15:0] mdio_rdata;

    eth_mdio_c22 #(.HALF_CYCLES(MDC_HALF_CYCLES)) u_mdio (
        .clk(clk), .cancel(restart), .start(cmd_start), .read_op(cmd_read),
        .phy_addr(phy_addr), .reg_addr(cmd_reg), .wdata(cmd_data),
        .busy(mdio_busy), .done(mdio_done), .error(mdio_error),
        .rdata(mdio_rdata), .mdc(mdc), .mdio(mdio));

    always @* begin
        cmd_read=0; cmd_reg=0; cmd_data=0;
        case (step)
            0: begin cmd_read=1; cmd_reg=2; end
            1: begin cmd_read=1; cmd_reg=3; end
            2: begin cmd_reg=31; cmd_data=16'h0d08; end
            3: begin cmd_read=1; cmd_reg=17; end
            4: begin cmd_reg=17; cmd_data=scratch | 16'h0100; end
            5: begin cmd_read=1; cmd_reg=17; end
            6: begin cmd_read=1; cmd_reg=21; end
            7: begin cmd_reg=21; cmd_data=scratch | 16'h0008; end
            8: begin cmd_read=1; cmd_reg=21; end
            9: begin cmd_reg=31; cmd_data=16'h0a43; end
            10: begin cmd_read=1; cmd_reg=24; end
            // 保持 RXC 一直有时钟:关闭 ALDPS 及其 PLL/晶振掉电。
            11: begin cmd_reg=24; cmd_data=scratch & 16'heff9; end
            12: begin cmd_read=1; cmd_reg=24; end
            13: begin cmd_reg=31; cmd_data=0; end
            // 不通告 10/100 能力,也不通告 PAUSE:MAC 没有 PAUSE 帧解析。
            14: begin cmd_reg=4; cmd_data=16'h0001; end
            15: begin cmd_read=1; cmd_reg=4; end
            16: begin cmd_reg=9; cmd_data=16'h0200; end
            17: begin cmd_read=1; cmd_reg=9; end
            // 通过 Clause 22 访问 Clause 45 MMD 7 寄存器 0x3c:不通告 EEE。
            // MAC 既不产生也不处理低功耗空闲(LPI)符号。
            18: begin cmd_reg=13; cmd_data=16'h0007; end
            19: begin cmd_reg=14; cmd_data=16'h003c; end
            20: begin cmd_reg=13; cmd_data=16'h4007; end
            21: begin cmd_reg=14; cmd_data=16'h0000; end
            22: begin cmd_read=1; cmd_reg=14; end
            // 1000BASE-T 的主从协商需要自动协商。
            23: begin cmd_reg=0; cmd_data=16'h1340; end
            24: begin cmd_read=1; cmd_reg=0; end
            25: begin cmd_reg=31; cmd_data=16'h0a43; end
            26: begin cmd_read=1; cmd_reg=26; end
            default: begin cmd_read=1; cmd_reg=2; end
        endcase
        // 离开上电等待状态时也做一次判断;这些状态下没有事务,
        // MDIO 命令引脚有确定的空闲值。
        if (state==S_RESET || state==S_SETTLE) begin
            cmd_read=0; cmd_reg=0; cmd_data=0;
        end
    end

    wire scan_bad = (step==0 && (mdio_error || mdio_rdata!=16'h001c)) ||
                    (step==1 && (mdio_error || mdio_rdata!=16'hc916));
    wire verify_bad = (step==5 && !mdio_rdata[8]) ||
                      (step==8 && !mdio_rdata[3]) ||
                      (step==12 && (mdio_rdata & 16'h1006)!=0) ||
                      (step==15 && (mdio_rdata & 16'h0dff)!=16'h0001) ||
                      (step==17 && (mdio_rdata & 16'h1f00)!=16'h0200) ||
                      (step==22 && mdio_rdata!=0) ||
                      (step==24 && (!mdio_rdata[12] || mdio_rdata[11] || mdio_rdata[10]));

    always @(posedge clk) begin
        cmd_start <= 0;
        if (restart) begin
            state<=S_RESET; timer<=0; step<=0; phy_addr<=1; scratch<=0;
            phy_rstn<=0; ready<=0; link_up<=0; fault<=0;
        end else case (state)
            S_RESET: begin
                if (timer == RESET_CYCLES-1) begin
                    timer<=0; phy_rstn<=1; state<=S_SETTLE;
                end else timer<=timer+1'b1;
            end
            S_SETTLE: begin
                if (timer == SETTLE_CYCLES-1) begin timer<=0; state<=S_ISSUE; end
                else timer<=timer+1'b1;
            end
            S_ISSUE: if (!mdio_busy) begin cmd_start<=1; state<=S_WAIT; end
            S_WAIT: if (mdio_done) begin
                if (scan_bad) begin
                    if (phy_addr==0) begin fault<=1; state<=S_FAULT; end
                    else begin
                        phy_addr <= (phy_addr==7) ? 5'd0 : phy_addr+1'b1;
                        step<=0; state<=S_ISSUE;
                    end
                end else if (mdio_error || verify_bad) begin
                    fault<=1; ready<=0; link_up<=0; state<=S_FAULT;
                end else if (step==26) begin
                    // 读 PHY 实时状态,而不是会锁存低电平的 BMSR。只有全双工、
                    // 1000 Mb/s 的链路才会打开固定速率的 MAC。
                    link_up <= mdio_rdata[2] && mdio_rdata[3] &&
                               (mdio_rdata[5:4]==2'b10);
                    timer<=0; state<=S_POLL;
                end else begin
                    if (step==3 || step==6 || step==10) scratch<=mdio_rdata;
                    if (step==25) ready<=1;
                    step<=step+1'b1; state<=S_ISSUE;
                end
            end
            S_POLL: begin
                if (timer==POLL_CYCLES-1) begin timer<=0; state<=S_ISSUE; end
                else timer<=timer+1'b1;
            end
            S_FAULT: begin ready<=0; link_up<=0; end
            default: begin state<=S_FAULT; fault<=1; ready<=0; link_up<=0; end
        endcase
    end
endmodule

// Clause 22 主机,每次传输都带 32 位前导码。在整个读周转和数据阶段
// 都释放 MDIO,并检查 PHY 返回的 TA 零位。
// 输出在 MDC 下降沿变化。读数据在 MDC 上升沿采样已经过两级寄存的值,
// 即上一个上升沿之后 PHY 给出并已稳定的数据(修复了旧版采样晚一位、错把 D15 当 TA 的问题)。
// TA 仍在 index16、数据在 15..0;输出 / 写时序不变。
// 默认高 / 低电平各 504ns,远大于 PHY 最大 t6 = 300ns。
module eth_mdio_c22 #(
    parameter integer HALF_CYCLES=63
) (
    input wire clk, cancel, start, read_op,
    input wire [4:0] phy_addr, reg_addr,
    input wire [15:0] wdata,
    output reg busy=0,
    output reg done=0,
    output reg error=0,
    output reg [15:0] rdata=0,
    output reg mdc=0,
    inout wire mdio
);
    localparam integer DIV_WIDTH=(HALF_CYCLES<2) ? 1 : $clog2(HALF_CYCLES);
    reg [DIV_WIDTH-1:0] divider=0;
    reg [63:0] frame=0;
    reg [5:0] bit_index=0;
    reg reading=0, drive=0, data_out=1;
    reg [1:0] mdio_sync=2'b11;
    assign mdio = drive ? data_out : 1'bz;
    always @(posedge clk) mdio_sync <= {mdio_sync[0],mdio};
    always @(posedge clk) begin
        done<=0;
        if (cancel) begin
            busy<=0; mdc<=0; divider<=0; drive<=0; data_out<=1;
            error<=0; rdata<=0; reading<=0; bit_index<=0; frame<=0;
        end else if (!busy) begin
            mdc<=0; drive<=0;
            if (start) begin
                frame <= {32'hffffffff,2'b01,(read_op ? 2'b10 : 2'b01),
                          phy_addr,reg_addr,2'b10,wdata};
                reading<=read_op; bit_index<=63; divider<=0;
                busy<=1; drive<=1; data_out<=1; error<=0; rdata<=0;
            end
        end else if (divider==HALF_CYCLES-1) begin
            divider<=0;
            if (!mdc) begin
                mdc<=1;
                if (reading && bit_index==16 && mdio_sync[1]!=0) error<=1;
                if (reading && bit_index<16) rdata<={rdata[14:0],mdio_sync[1]};
            end else begin
                mdc<=0;
                if (bit_index==0) begin busy<=0; done<=1; drive<=0; end
                else begin
                    bit_index<=bit_index-1'b1;
                    data_out<=frame[bit_index-1'b1];
                    drive<=!(reading && bit_index<=18);
                end
            end
        end else divider<=divider+1'b1;
    end
endmodule
