// 仿真替身:Pango 异步 FIFO IP(16 位写 x 4096,256 位读 x 256,读延迟 1 拍,先写入的字在低位)
module afifo_16i_64o_512 (
    input wire wr_clk, wr_rst, wr_en, input wire [15:0] wr_data, output wire wr_full,
    output wire [12:0] wr_water_level, output wire almost_full,
    input wire rd_clk, rd_rst, rd_en, output reg [255:0] rd_data, output wire rd_empty,
    output wire [8:0] rd_water_level, output wire almost_empty
);
    reg [15:0] m [0:4095];
    reg [12:0] wp = 0, rp = 0;      // 以 16 位为单位
    wire [12:0] used = wp - rp;
    assign wr_full = (used >= 13'd4092);
    assign wr_water_level = used;
    assign almost_full = wr_full;
    assign rd_empty = (used < 13'd16);
    assign rd_water_level = used[12:4];
    assign almost_empty = rd_empty;
    integer k;
    always @(posedge wr_clk or posedge wr_rst) if (wr_rst) wp <= 0; else if (wr_en && !wr_full) begin m[wp[11:0]] <= wr_data; wp <= wp + 1'b1; end
    always @(posedge rd_clk or posedge rd_rst)
        if (rd_rst) rp <= 0;
        else if (rd_en && !rd_empty) begin
            for (k = 0; k < 16; k = k + 1) rd_data[k*16 +: 16] <= m[(rp + k) & 12'hfff];
            rp <= rp + 13'd16;
        end
endmodule
