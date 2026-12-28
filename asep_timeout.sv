// asep_timeout : programmable watchdog. Uses in the ASEP layer:
//   data starve event (7.1), ACK/response timeout treated as NACK (7.5, 7.7, 7.8,
//   7.10), SPI interrupt repeat (7.7.6, REPEAT=1), SPI turnaround timer (7.7.1.3).
module asep_timeout #(parameter integer W = 24, parameter bit REPEAT = 1'b0) (
  input  wire         clk, rst_n,
  input  wire         en,                      // 0: idle and cleared
  input  wire         kick,                    // restart the timer
  input  wire         tick,                    // time base enable
  input  wire [W-1:0] limit,                   // ticks until expiry, 0 = never
  output reg          expired,                 // one-cycle pulse
  output reg          active                   // high from expiry until kick / !en
);
  reg [W-1:0] cnt;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin cnt <= '0; expired <= 1'b0; active <= 1'b0; end
    else begin
      expired <= 1'b0;
      if (!en || kick) begin cnt <= '0; active <= 1'b0; end
      else if (tick && limit != '0 && (REPEAT || !active)) begin
        if (cnt >= limit - 1'b1) begin expired <= 1'b1; active <= 1'b1; cnt <= '0; end
        else cnt <= cnt + 1'b1;
      end
    end
endmodule
