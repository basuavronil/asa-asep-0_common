// Bus models used by all testbenches (simulation only).
`timescale 1ns/1ps
// Byte-stream source: put(byte)... fin(err). RND=1 varies bytes per beat and adds gaps.
module tb_src #(parameter RND = 1, GAP = 1) (
  input  wire clk, output reg valid, input wire ready,
  output reg [31:0] data, output reg [2:0] cnt, output reg last, output reg err);
  reg [9:0] q[$]; reg [7:0] pend; reg has = 0; integer pk = 0;
  initial begin valid = 0; data = 0; cnt = 0; last = 0; err = 0; end
  task put(input [7:0] b); begin if (has) q.push_back({2'b00, pend}); pend = b; has = 1; end endtask
  task fin(input e); begin q.push_back({e, 1'b1, pend}); has = 0; pk = pk + 1; end endtask
  reg [9:0] x; integer n, i; reg stop; reg [31:0] d;
  always begin
    @(posedge clk);
    while (pk > 0) begin
      if (GAP && ($urandom % 4 == 0)) @(posedge clk);
      n = RND ? 1 + ($urandom % 4) : 4; d = $urandom; i = 0; stop = 0; x = 0;
      while (i < n && !stop) begin
        x = q.pop_front(); d[31 - 8*i -: 8] = x[7:0]; i = i + 1; stop = x[8];
      end
      valid <= 1; data <= d; cnt <= i[2:0]; last <= x[8]; err <= x[9];
      @(posedge clk); while (!ready) @(posedge clk);
      valid <= 0; if (stop) pk = pk - 1;
    end
  end
endmodule

// Byte-stream checker: ex(byte)... ex_end(err) queue the expected packet. Every beat but
// the last must carry 4 bytes when DENSE=1. ex_abort: packet closed by an empty error beat.
module tb_sink #(parameter DENSE = 1, parameter [127:0] NAME = "sink") (
  input wire clk, input wire valid, output reg ready,
  input wire [31:0] data, input wire [2:0] cnt, input wire last, input wire err);
  reg [10:0] eq[$]; reg [7:0] pend; reg has = 0; integer errors = 0, pkts = 0, nbyte = 0, rdy = 75;
  initial ready = 0;
  task ex(input [7:0] b); begin if (has) eq.push_back({3'b000, pend}); pend = b; has = 1; end endtask
  task ex_end(input e); begin eq.push_back({1'b0, e, 1'b1, pend}); has = 0; end endtask
  task ex_abort; begin if (has) eq.push_back({3'b000, pend}); eq.push_back({3'b111, 8'h00}); has = 0; end endtask
  function integer left(input dummy); left = eq.size(); endfunction
  reg [10:0] x, g; integer i;
  always @(posedge clk) begin
    ready <= ($urandom % 100) < rdy;
    if (valid && ready) begin
      if (DENSE && !last && cnt != 4) begin errors = errors + 1; $display("%0t %0s: short beat", $time, NAME); end
      for (i = 0; i < cnt || (i == 0 && last && cnt == 0); i = i + 1) begin
        if (eq.size() == 0) begin errors = errors + 1; if (errors < 10) $display("%0t %0s: unexpected data", $time, NAME); end
        else begin
          x = eq.pop_front();
          g = (cnt == 0) ? {1'b1, err, 1'b1, 8'h00}
                         : {1'b0, last && err && i == cnt - 1, last && i == cnt - 1, data[31 - 8*i -: 8]};
          if (g !== x) begin
            errors = errors + 1;
            if (errors < 10) $display("%0t %0s: pkt %0d byte %0d got %h expected %h {abort,err,last,byte}", $time, NAME, pkts, nbyte, g, x);
          end
        end
        nbyte = nbyte + 1;
      end
      if (last) begin pkts = pkts + 1; nbyte = 0; end
    end
  end
endmodule
