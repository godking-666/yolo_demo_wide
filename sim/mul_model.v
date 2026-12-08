// Behavioral replacement for the Pango APM multiplier IP (2 pipeline registers, ce-gated).
module mul(input ce, input rst, input clk, input [32:0] a, input [32:0] b, output reg [65:0] p);
  reg [65:0] p1;
  always @(posedge clk) if (ce) begin p1 <= $signed(a) * $signed(b); p <= p1; end
endmodule
