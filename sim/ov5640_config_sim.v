// 仿真替身:跳过 SCCB 配置,100 拍后报告配置完成、ID=0x5640
module ov5640_config #(parameter integer CLK_HZ=93750000, parameter integer COLORBAR_ENABLE=0,
    parameter integer DVP_TEST_ENABLE=0) (
    input wire clk, resetn, scl_in, sda_in,
    output wire scl_low, sda_low,
    output reg sensor_resetn, config_done, config_error,
    output reg [7:0] config_error_code,
    output reg [15:0] sensor_id,
    output reg [7:0] config_index,
    input  wire cpu_req, cpu_read,
    input  wire [15:0] cpu_addr,
    input  wire [7:0]  cpu_wdata,
    output reg  cpu_busy, cpu_err,
    output reg  [7:0]  cpu_rdata
);
    // 运行期 SCCB 替身:约 2000 拍完成一次访问;0x380C..0x380F(HTS/VTS)可读写,初值 1892/740,其余读 0
    reg [7:0] tregs [0:3];
    reg [11:0] cn;
    reg crd; reg [15:0] ca; reg [7:0] cd;
    always @(posedge clk) begin
        if (!resetn) begin cpu_busy <= 0; cpu_err <= 0; cpu_rdata <= 0; cn <= 0;
            tregs[0] <= 8'h07; tregs[1] <= 8'h64; tregs[2] <= 8'h02; tregs[3] <= 8'hE4; end
        else if (!cpu_busy) begin
            if (cpu_req && config_done) begin cpu_busy <= 1; cpu_err <= 0; cn <= 0; crd <= cpu_read; ca <= cpu_addr; cd <= cpu_wdata; end
        end else if (cn != 12'd2000) cn <= cn + 1'b1;
        else begin
            cpu_busy <= 0;
            if (ca[15:2] == 14'h0E03) begin
                if (crd) cpu_rdata <= tregs[ca[1:0]]; else tregs[ca[1:0]] <= cd;
            end else if (crd) cpu_rdata <= 8'h00;
            if (!crd) $display("[sccb_sim] write %04x = %02x", ca, cd);
        end
    end
    assign scl_low = 1'b0; assign sda_low = 1'b0;
    reg [7:0] n;
    always @(posedge clk) begin
        if (!resetn) begin n <= 0; sensor_resetn <= 0; config_done <= 0; config_error <= 0;
            config_error_code <= 0; sensor_id <= 0; config_index <= 0; end
        else begin
            sensor_resetn <= 1;
            if (n != 8'd100) n <= n + 1'b1;
            else begin config_done <= 1; sensor_id <= 16'h5640; end
        end
    end
endmodule
