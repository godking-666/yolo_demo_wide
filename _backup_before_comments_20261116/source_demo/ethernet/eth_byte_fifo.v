`timescale 1ns/1ps
// Dual-clock byte FIFO. Both resets MUST assert together; release each locally.
// Gray pointers cross through two preserved synchronizers. Data is only read
// after the synchronized write pointer publishes it. Constrain pointer skew.
module eth_byte_fifo #(parameter AW = 9) (
    input wire wclk, wrstn,
    input wire [7:0] wdata,
    input wire wvalid,
    output wire wready,
    input wire rclk, rrstn,
    output wire [7:0] rdata,
    output wire rvalid,
    input wire rready
) /* synthesis syn_hier = "fixed" */;
    (* syn_ramstyle = "select_ram" *) reg [7:0] mem [0:(1<<AW)-1];
    reg [AW:0] wbin, rbin;
    (* syn_preserve = 1 *) reg [AW:0] wgray, rgray;
    (* syn_preserve = 1, async_reg = "true" *) reg [AW:0] rgray_w1, rgray_w2;
    (* syn_preserve = 1, async_reg = "true" *) reg [AW:0] wgray_r1, wgray_r2;
    reg full, empty;
    wire push = wvalid && wready;
    wire pop = rvalid && rready;
    wire [AW:0] wnext = wbin + push;
    wire [AW:0] rnext = rbin + pop;
    wire [AW:0] wgray_next = (wnext >> 1) ^ wnext;
    wire [AW:0] rgray_next = (rnext >> 1) ^ rnext;
    assign wready = wrstn && !full;
    assign rvalid = rrstn && !empty;
    assign rdata = mem[rbin[AW-1:0]];
    always @(posedge wclk or negedge wrstn) begin
        if (!wrstn) begin
            wbin <= 0; wgray <= 0; full <= 0;
            rgray_w1 <= 0; rgray_w2 <= 0;
        end else begin
            rgray_w1 <= rgray; rgray_w2 <= rgray_w1;
            if (push) mem[wbin[AW-1:0]] <= wdata;
            wbin <= wnext; wgray <= wgray_next;
            full <= wgray_next == {~rgray_w2[AW:AW-1], rgray_w2[AW-2:0]};
        end
    end
    always @(posedge rclk or negedge rrstn) begin
        if (!rrstn) begin
            rbin <= 0; rgray <= 0; empty <= 1;
            wgray_r1 <= 0; wgray_r2 <= 0;
        end else begin
            wgray_r1 <= wgray; wgray_r2 <= wgray_r1;
            rbin <= rnext; rgray <= rgray_next;
            empty <= rgray_next == wgray_r2;
        end
    end
endmodule
