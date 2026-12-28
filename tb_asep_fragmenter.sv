// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_fragmenter -o sim 0_common/*.sv 0_common/tb/tb_asep_fragmenter.sv && vvp sim
`timescale 1ns/1ps
module tb_asep_fragmenter;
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

// Reference model of 7.3.1: list of packets -> containers, written byte by byte.
// str[]: all packet bytes in a row; pend[i]/pfol[i]: end offset and follow flag of packet i.
reg [7:0] str [0:262143]; integer sn = 0; integer pend [0:4095]; reg pfol [0:4095]; integer np = 0;
integer rp = 0, ip = 0; integer ncont [0:3]; integer i4;       // read position, packet index
initial for (i4 = 0; i4 < 4; i4 = i4 + 1) ncont[i4] = 0;
reg [7:0] ct [0:1023];
task model_add;                                 // append pk[] as one packet
  integer i; begin for (i = 0; i < pn; i = i + 1) begin str[sn] = pk[i]; sn = sn + 1; end pend[np] = sn; pfol[np] = pk[0][0]; np = np + 1; end
endtask
task model_container(input integer s);          // fill ct[0..s-1]
  integer p, r, start; reg [1:0] code; integer bp;
  begin
    start = (ip == 0) ? 0 : pend[ip-1]; r = pend[ip] - rp; bp = 0;
    if (rp == start)      begin code = 2'b11; bp = 2; end
    else if (r > s - 1)   code = 2'b00;
    else if (r == s - 1)  code = 2'b01;
    else begin bp = r + 2; code = (pfol[ip] && bp < s) ? 2'b11 : 2'b10; end
    ncont[code] = ncont[code] + 1;
    ct[0] = {code, bp[9:4]}; p = 1; if (code[1]) begin ct[1] = {bp[3:0], 4'h0}; p = 2; end
    while (p < s) begin
      ct[p] = str[rp]; rp = rp + 1; p = p + 1;
      if (rp == pend[ip]) begin
        ip = ip + 1;
        if (!pfol[ip-1]) while (p < s) begin ct[p] = 8'h00; p = p + 1; end
      end
    end
  end
endtask

  wire sv, sr, sl, se, mv, mr, ml; wire [31:0] sd, md; wire [2:0] sc, mc; reg qv = 0; reg [9:0] ql = 0; wire qr;
  tb_src #(.RND(0)) src (clk, sv, sr, sd, sc, sl, se);
  asep_fragmenter dut (.clk(clk), .rst_n(rst_n), .s_valid(sv && rst_n), .s_ready(sr), .s_data(sd), .s_cnt(sc), .s_last(sl),
    .slot_valid(qv), .slot_len(ql), .slot_ready(qr), .m_valid(mv), .m_ready(mr), .m_data(md), .m_cnt(mc), .m_last(ml));
  tb_sink #(.NAME("container")) snk (clk, mv, mr, md, mc, ml, 1'b0);
  integer k, i, n, s, nc = 0, sizes[$]; reg [7:0] v;
  initial begin
    reset;
    for (k = 0; k < 500; k = k + 1) begin
      n = (k % 7 == 0) ? 300 + $urandom % 3000 : 4 + $urandom % 60;
      pn = 0; for (i = 0; i < n; i = i + 1) begin v = $urandom; if (i == 0) v[0] = (k != 499) && ($urandom % 3 != 0); b(v); end
      model_add; for (i = 0; i < n; i = i + 1) src.put(pk[i]); src.fin(0);
    end
    while (ip < np) begin
      case ($urandom % 4)
        0: s = 8 + $urandom % 60;
        1: s = 1023;
        2: begin i = pend[ip] - rp + 1 + $urandom % 3; s = (i < 8) ? 8 : (i > 1023) ? 500 : i; end  // aim at the 01 / 10 corner
        default: s = 100 + $urandom % 400;
      endcase
      model_container(s); sizes.push_back(s); for (i = 0; i < s; i = i + 1) snk.ex(ct[i]); snk.ex_end(0);
    end
    while (sizes.size() > 0) begin
      s = sizes.pop_front(); qv <= 1; ql <= s; @(posedge clk); while (!qr) @(posedge clk); qv <= 0; nc = nc + 1;
      if ($urandom % 2) tick($urandom % 30);
    end
    while (snk.left(0) > 0) tick(1);
    tick(50); ck("containers", snk.pkts, nc);
    for (i = 0; i < 4; i = i + 1) ck("each fragmentation code used", ncont[i] > 5, 1);
    finish_tb(snk.errors);
  end
endmodule
