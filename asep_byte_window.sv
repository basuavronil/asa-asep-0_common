// asep_byte_window : 16-byte look-ahead window. The consumer sees the next bytes
// (win[127:120] is the oldest) and removes 0..4 of them per cycle with 'take'.
// After a 'last' word is loaded nothing more is accepted until 'pop_last'.
module asep_byte_window (
  input  wire         clk, rst_n,
  input  wire         s_valid,
  output wire         s_ready,
  input  wire [31:0]  s_data,
  input  wire [2:0]   s_cnt,
  input  wire         s_last,
  input  wire         s_err,
  output reg  [127:0] win,
  output reg  [4:0]   avail,
  output reg          last_in,
  output reg          err_in,
  input  wire [2:0]   take,
  input  wire         pop_last
);
  assign s_ready = (avail <= 5'd12) && !last_in;
  wire         fire = s_valid && s_ready;
  wire [4:0]   av1  = avail - {2'b00, take};
  wire [127:0] w1   = win << {take, 3'b000};
  wire [127:0] ins  = {asep_pkg::keep(s_data, s_cnt), 96'h0} >> {av1, 3'b000};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin win <= 128'h0; avail <= 5'd0; last_in <= 1'b0; err_in <= 1'b0; end
    else if (pop_last) begin win <= 128'h0; avail <= 5'd0; last_in <= 1'b0; err_in <= 1'b0; end
    else begin
      win   <= fire ? (w1 | ins) : w1;
      avail <= fire ? (av1 + {2'b00, s_cnt}) : av1;
      if (fire && s_last) begin last_in <= 1'b1; err_in <= s_err; end
    end
endmodule
