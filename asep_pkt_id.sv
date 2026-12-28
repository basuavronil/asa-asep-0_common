// asep_pkt_id : packet ID counter, 1..MAX then back to 1 (0 is reserved).
module asep_pkt_id #(parameter [6:0] MAX = 7'd120) (
  input  wire       clk, rst_n, clear, next,
  output reg  [6:0] id
);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n)     id <= 7'd1;
    else if (clear) id <= 7'd1;
    else if (next)  id <= (id >= MAX) ? 7'd1 : id + 7'd1;
endmodule
