// asep_err_counter : saturating error counter for the 3.7.1 register (7.2, 7.3.3).
module asep_err_counter #(parameter integer N = 4, W = 16) (
  input  wire         clk, rst_n, clear,
  input  wire [N-1:0] err,                     // each high bit counts once per cycle
  output reg  [W-1:0] count
);
  reg [W:0] sum; integer i;
  always_comb begin
    sum = clear ? '0 : {1'b0, count};
    for (i = 0; i < N; i = i + 1) if (err[i] && !sum[W]) sum = sum + 1'b1;
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) count <= '0;
    else        count <= sum[W] ? '1 : sum[W-1:0];
endmodule
