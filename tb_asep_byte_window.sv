// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_byte_window -o sim 0_common/*.sv 0_common/tb/tb_asep_byte_window.sv && vvp sim
`timescale 1ns/1ps
module tb_asep_byte_window;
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

  wire sv, sr, sl, se; wire [31:0] sd; wire [2:0] sc; wire [127:0] win; wire [4:0] av; wire li, ei;
  reg [2:0] take = 0; reg pop = 0;
  tb_src #(.RND(1), .GAP(0)) src (clk, sv, sr, sd, sc, sl, se);
  asep_byte_window dut (.clk(clk), .rst_n(rst_n), .s_valid(sv && rst_n), .s_ready(sr), .s_data(sd), .s_cnt(sc), .s_last(sl), .s_err(se),
    .win(win), .avail(av), .last_in(li), .err_in(ei), .take(take), .pop_last(pop));
  reg [7:0] eq[$], x; integer i, k, n, lens[$], got; reg [7:0] v;
  initial begin
    reset; got = 0;
    for (k = 0; k < 200; k = k + 1) begin
      n = 1 + $urandom % 50; lens.push_back(n);
      for (i = 0; i < n; i = i + 1) begin v = $urandom; src.put(v); eq.push_back(v); end
      src.fin(k[0]);
    end
    k = 0;
    while (k < 200) begin
      @(negedge clk);
      if (li && av == 0) begin
        n = lens.pop_front(); ck("packet length", got, n); ck("err flag", ei, k[0]);
        got = 0; k = k + 1; pop = 1; take = 0;
      end else begin
        pop = 0; take = $urandom % 5; if (take > av) take = av[2:0];
        for (i = 0; i < take; i = i + 1) begin x = eq.pop_front(); ck("byte", win[127 - 8*i -: 8], x); end
        got = got + take;
      end
    end
    finish_tb(0);
  end
endmodule
