// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_pkg -o sim 0_common/*.sv 0_common/tb/tb_asep_pkg.sv && vvp sim
`timescale 1ns/1ps
// CRC check value and packet length rules of asep_pkg
module tb_asep_pkg;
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

  reg [31:0] c; reg [71:0] s = "123456789"; reg [29:0] l; integer i;
  task len(input [255:0] nm, input [6:0] st, input [127:0] th, input kn, input [4:0] t, input [20:0] p);
    begin l = asep_pkg::layout(st, th); ck(nm, {l[29], l[25:0]}, {kn, t, p}); end
  endtask
  initial begin
    c = asep_pkg::CRC_INIT;
    for (i = 8; i >= 0; i = i - 1) c = asep_pkg::crc_upd(c, {s[8*i +: 8], 24'h0}, 1);
    ck("crc check value", asep_pkg::crc_out(c), 32'hCBF43926);
    c = asep_pkg::crc_upd(asep_pkg::CRC_INIT, "1234", 4); c = asep_pkg::crc_upd(c, {"567", 8'h0}, 3); c = asep_pkg::crc_upd(c, {"89", 16'h0}, 2);
    ck("crc mixed sizes", asep_pkg::crc_out(c), 32'hCBF43926);
    len("video raw12 1920px", 7'h01, {8'h20, 8'h03, 8'hC0, 8'h02, 8'h00, 88'h0}, 1, 5, 2880);
    len("video rgb888 1920",  7'h01, {8'h20, 8'h03, 8'hC0, 8'h10, 8'h00, 88'h0}, 1, 5, 5760);
    len("video yuv422 10b",   7'h01, {8'h20, 8'h03, 8'hC0, 8'h51, 8'h00, 88'h0}, 1, 5, 4800);
    len("video rgba 8+1b 2px",7'h01, {8'h20, 8'h00, 8'h01, 8'h20, 8'h40, 88'h0}, 1, 5, 7);
    len("video user bytes",   7'h01, {8'h60, 8'h01, 8'h05, 8'h00, 8'h00, 88'h0}, 1, 5, 261);
    len("pixelclk",           7'h01, 128'h0, 1, 9, 0);
    len("i2c ack 5 bits",     7'h02, {8'h01, 8'h02, 16'd5, 96'h0}, 1, 5, 1);
    len("i2c ack 6 bits",     7'h02, {8'h01, 8'h02, 16'd6, 96'h0}, 1, 5, 2);
    len("eth unset",          7'h03, 128'h0, 0, 2, 0);
    len("spi 128 bytes",      7'h04, {8'h81, 8'h02, 8'd128, 104'h0}, 1, 8, 160);
    len("spi 1 byte",         7'h04, {8'h81, 8'h02, 8'd1, 104'h0}, 1, 8, 2);
    len("gpio 9 pins",        7'h05, {8'h81, 8'h00, 8'd10, 16'h01FF, 88'h0}, 1, 5, 20);
    len("gpio 3 pins odd",    7'h05, {8'h81, 8'h00, 8'd7, 16'h0007, 88'h0}, 1, 5, 4);
    len("gpio edges",         7'h05, {8'h81, 8'h83, 8'hFF, 16'h0001, 88'h0}, 1, 5, 3069);
    len("edp edm 4 lane",     7'h06, {8'h22, 16'd100, 104'h0}, 1, 5, 400);
    len("edp 132b max",       7'h06, {8'hA0, 16'hFFFF, 104'h0}, 1, 3, 1081328);
    len("unknown type",       7'h7E, 128'h0, 0, 2, 0);
    finish_tb(0);
  end
endmodule
