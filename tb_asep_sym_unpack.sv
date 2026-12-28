// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_sym_unpack -o sim 0_common/*.sv 0_common/tb/tb_asep_sym_unpack.sv && vvp sim
`timescale 1ns/1ps
module sym_unpack_case #(parameter SYMW = 10, NS = 4, N = 200) (input wire clk, rst_n, output reg fin, output integer errs);
  localparam CW = $clog2(NS+1);
  wire sv, sr, sl, se, mv, ml; wire [31:0] sd; wire [2:0] sc; reg mr = 0, start = 0; reg [15:0] total = 0; wire [NS*SYMW-1:0] ms; wire [CW-1:0] mc;
  tb_src #(.RND(0)) src (clk, sv, sr, sd, sc, sl, se);
  asep_sym_unpack #(.SYMW(SYMW), .NS(NS)) dut (.clk(clk), .rst_n(rst_n), .start(start), .total(total), .drop(1'b0), .s_valid(sv), .s_ready(sr),
    .s_data(sd), .s_cnt(sc), .m_valid(mv), .m_ready(mr), .m_sym(ms), .m_cnt(mc), .m_last(ml));
  reg ev[$], x; reg [7:0] acc; reg v; integer nb, p, i, j, got;
  always @(posedge clk) begin
    mr <= $urandom % 4 != 0;
    if (mv && mr) begin
      for (j = 0; j < mc*SYMW; j = j + 1) begin x = ev.pop_front(); if (ms[NS*SYMW-1-j] !== x) errs = errs + 1; end
      got = got + mc; if (ml != (got == total)) errs = errs + 1;
    end
  end
  initial begin
    fin = 0; errs = 0; got = 0; wait (rst_n); @(posedge clk);
    for (p = 0; p < N; p = p + 1) begin
      got = 0; total <= 1 + $urandom % 40; start <= 1; @(posedge clk); start <= 0; @(posedge clk);
      nb = 0; acc = 0;
      for (i = 0; i < total*SYMW; i = i + 1) begin v = $urandom; ev.push_back(v); acc = {acc[6:0], v}; nb = nb + 1; if (nb == 8) begin src.put(acc); nb = 0; end end
      if (nb != 0) src.put((acc << (8-nb)) | (8'hFF >> nb));   // junk padding must be ignored
      src.fin(0);
      while (got < total || src.pk > 0) @(posedge clk);
      repeat (3) @(posedge clk); if (mv) errs = errs + 1;
    end
    fin = 1;
  end
endmodule
module tb_asep_sym_unpack;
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

  wire [2:0] f; integer e0, e1, e2;
  sym_unpack_case #(10, 4) a (clk, rst_n, f[0], e0); sym_unpack_case #(10, 1) c (clk, rst_n, f[1], e1); sym_unpack_case #(132, 1) d (clk, rst_n, f[2], e2);
  initial begin reset; wait (&f); finish_tb(e0 + e1 + e2); end
endmodule
