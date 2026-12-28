// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_pkt_tx -o sim 0_common/*.sv 0_common/tb/tb_asep_pkt_tx.sv && vvp sim
`timescale 1ns/1ps
// Random descriptors against the reference builder: all combinations of time stamp,
// header length, header CRC, payload, tail and no-CRC packets
module tb_asep_pkt_tx;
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

  reg dv = 0, fol, hc, nc, hp, chk, te; wire dr; reg [6:0] st; reg [1:0] tsm; reg [31:0] tsv; reg [127:0] th; reg [4:0] tl; reg [20:0] pl; reg [15:0] tail;
  wire pv, pr, ple, pe; wire [31:0] pd; wire [2:0] pc; wire mv, mr, ml, le; wire [31:0] md; wire [2:0] mc;
  tb_src src (clk, pv, pr, pd, pc, ple, pe);
  asep_pkt_tx dut (.clk(clk), .rst_n(rst_n), .d_valid(dv), .d_ready(dr), .d_stype(st), .d_follow(fol), .d_ts_mode(tsm), .d_ts(tsv),
    .d_thdr(th), .d_tlen(tl), .d_hcrc(hc), .d_nocrc(nc), .d_has_pay(hp), .d_plen(pl), .d_plen_chk(chk), .d_tail_en(te), .d_tail(tail),
    .p_valid(pv), .p_ready(pr), .p_data(pd), .p_cnt(pc), .p_last(ple),
    .m_valid(mv), .m_ready(mr), .m_data(md), .m_cnt(mc), .m_last(ml), .len_err(le));
  tb_sink #(.NAME("packet")) snk (clk, mv, mr, md, mc, ml, 1'b0);
  integer k, i, n, nle = 0, xle = 0, cs; reg [7:0] v;
  always @(posedge clk) if (le) nle = nle + 1;
  initial begin
    reset;
    for (k = 0; k < 400; k = k + 1) begin
      st = $urandom; fol = $urandom; tsm = $urandom; tsv = $urandom; th = {$urandom, $urandom, $urandom, $urandom}; tl = 1 + $urandom % 16;
      nc = ($urandom % 8 == 0); hc = !nc && $urandom; hp = !nc && ($urandom % 4 != 0); te = !nc && ($urandom % 4 == 0); tail = $urandom;
      n = 1 + $urandom % 60; chk = $urandom; pl = ($urandom % 5 == 0) ? n + 1 : n;
      hdr(st, fol, tsm, tsv);
      for (i = 0; i < tl; i = i + 1) b(th[127 - 8*i -: 8]);
      cs = 0; if (hc) begin crc_from(0); cs = pn; end
      if (hp) begin for (i = 0; i < n; i = i + 1) begin v = $urandom; b(v); src.put(v); end src.fin(0); if (chk && pl != n) xle = xle + 1; end
      if (te) b2(tail);
      if (!nc) crc_from(cs);
      for (i = 0; i < pn; i = i + 1) snk.ex(pk[i]); snk.ex_end(0);
      dv <= 1; @(posedge clk); while (!dr) @(posedge clk); dv <= 0; #1;
    end
    while (snk.left(0) > 0) tick(1);
    ck("length errors", nle, xle); ck("packets", snk.pkts, 400); finish_tb(snk.errors);
  end
endmodule
