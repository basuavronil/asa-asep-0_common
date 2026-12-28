// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_fifo -o sim 0_common/*.sv 0_common/tb/tb_asep_fifo.sv && vvp sim
`timescale 1ns/1ps
module tb_asep_fifo;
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

  reg wr = 0, commit = 0, rollback = 0, rd = 0; reg [7:0] wd = 0; wire full, rv; wire [7:0] rq;
  asep_fifo #(.DW(8), .AW(4)) dut (.clk(clk), .rst_n(rst_n), .wr(wr), .wdata(wd), .full(full), .commit(commit),
    .rollback(rollback), .rvalid(rv), .rdata(rq), .rd(rd));
  reg [7:0] good[$], spec[$], e; integer n;
  // reference model, evaluated with pre-edge values
  always @(posedge clk) if (rst_n) begin
    if (rd && rv) begin e = good.pop_front(); ck("read data", rq, e); end
    if (rollback) while (spec.size() > 0) e = spec.pop_front();
    else begin
      if (wr && !full) spec.push_back(wd);
      if (commit) while (spec.size() > 0) begin e = spec.pop_front(); good.push_back(e); end
    end
  end
  always @(negedge clk) if (rst_n) begin
    ck("rvalid", rv, good.size() > 0); ck("full", full, good.size() + spec.size() == 16);
  end
  initial begin
    reset;
    for (n = 0; n < 4000; n = n + 1) begin
      wr <= $urandom % 3 != 0; wd <= $urandom; commit <= $urandom % 6 == 0; rollback <= $urandom % 40 == 0;
      rd <= (n % 800 < 400) ? ($urandom % 2) : ($urandom % 8 == 0); tick(1);
    end
    finish_tb(0);
  end
endmodule
