// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_timeout -o sim 0_common/*.sv 0_common/tb/tb_asep_timeout.sv && vvp sim
`timescale 1ns/1ps
module tb_asep_timeout;
// ---- clock, checks and reference packet builder (same text in every testbench)
reg clk = 0, rst_n = 0;
integer errors = 0, checks = 0;
always #5 clk = ~clk;
initial begin #(20_000_000); $display("FAIL: timeout"); $fatal; end

task tick(input integer n); repeat (n) @(posedge clk); endtask
task reset; begin rst_n = 0; tick(4); rst_n <= 1; tick(2); end endtask
task ck(input [255:0] name, input [159:0] got, input [159:0] exp);
  begin
    checks = checks + 1;
    if (got !== exp) begin errors = errors + 1; $display("%0t MISMATCH %0s: got %0h expected %0h", $time, name, got, exp); end
  end
endtask
task finish_tb(input integer extra);
  begin
    errors = errors + extra;
    if (errors == 0) $display("PASS");
    else             $display("FAIL errors=%0d", errors);
    $finish;
  end
endtask

// ---- reference packet: pk[0..pn-1]
reg [7:0] pk [0:131071]; integer pn = 0; integer mhb = 1;
// IEEE 802.3 CRC32, right-shifting form
function [31:0] ref_crc(input integer from, input integer to);
  reg [31:0] c; integer i, k;
  begin
    c = 32'hFFFFFFFF;
    for (i = from; i <= to; i = i + 1) begin
      c = c ^ {24'h0, pk[i]};
      for (k = 0; k < 8; k = k + 1) c = c[0] ? (c >> 1) ^ 32'hEDB88320 : (c >> 1);
    end
    ref_crc = ~c;
  end
endfunction
task b(input [7:0] v);   begin pk[pn] = v; pn = pn + 1; end endtask
task b2(input [15:0] v); begin b(v[15:8]); b(v[7:0]); end endtask
task b3(input [23:0] v); begin b(v[23:16]); b2(v[15:0]); end endtask
task b4(input [31:0] v); begin b2(v[31:16]); b2(v[15:0]); end endtask
task crc_from(input integer from); reg [31:0] c; begin c = ref_crc(from, pn - 1); b4(c); end endtask
task hdr(input [6:0] st, input fol, input [1:0] tsm, input [31:0] tsv);   // Tables 7-4 .. 7-7
  begin
    pn = 0; b({st, fol}); b({6'd0, tsm}); mhb = 1;
    if (tsm != 0) begin b4(tsv); mhb = 5; end
  end
endtask

  reg en = 0, kick = 0, tk = 1; reg [7:0] limit = 10; wire x1, a1, x2, a2; integer n1 = 0, n2 = 0;
  asep_timeout #(.W(8), .REPEAT(1'b0)) one (.clk(clk), .rst_n(rst_n), .en(en), .kick(kick), .tick(tk), .limit(limit), .expired(x1), .active(a1));
  asep_timeout #(.W(8), .REPEAT(1'b1)) rep (.clk(clk), .rst_n(rst_n), .en(en), .kick(kick), .tick(tk), .limit(limit), .expired(x2), .active(a2));
  always @(posedge clk) begin if (x1) n1 = n1 + 1; if (x2) n2 = n2 + 1; end
  initial begin
    reset; en <= 1; tick(1);
    tick(8);  @(negedge clk); ck("not yet", {x1, a1}, 0);
    tick(1);  @(negedge clk); ck("expired after limit ticks", {x1, a1}, 2'b11);
    tick(41); @(negedge clk); ck("single shot once", n1, 1); ck("repeat fires every limit", n2, 5); ck("active held", a1, 1);
    kick <= 1; tick(1); kick <= 0; @(negedge clk); ck("kick clears", {a1, a2}, 0);
    n1 = 0; repeat (20) begin tick(8); kick <= 1; tick(1); kick <= 0; end ck("regular kicks keep it quiet", n1, 0);
    tk <= 0; tick(50); ck("no ticks no expiry", n1, 0); tk <= 1; limit <= 0; tick(300); ck("limit 0 disables", n1, 0);
    finish_tb(0);
  end
endmodule
