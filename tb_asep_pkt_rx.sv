// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_pkt_rx -o sim 0_common/*.sv 0_common/tb/tb_asep_pkt_rx.sv && vvp sim
`timescale 1ns/1ps
// Good, corrupted, cut, runt and wrong-type packets. TestDummy, video and eDP receivers
// see the same traffic so that header CRC and tail handling are covered as well.
module tb_asep_pkt_rx;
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

  wire sv, sl, se; wire [31:0] sd; wire [2:0] sc; wire [2:0] sr;
  wire all = &sr;                              // move only when all three can
  tb_src src (clk, sv, all, sd, sc, sl, se);
  wire [2:0] hv, pv, pl, pr, dn, ok, xc, xl, xt, xa; wire [127:0] th [0:2]; wire [31:0] pd [0:2]; wire [2:0] pc [0:2]; wire [15:0] tl [0:2];
  wire [31:0] tsq [0:2]; wire [1:0] tsmq [0:2]; wire [2:0] fo; wire [20:0] pln [0:2]; wire [2:0] kn;
  genvar g;
  generate for (g = 0; g < 3; g = g + 1) begin : r
    asep_pkt_rx #(.STYPE(g == 0 ? 7'h37 : g == 1 ? 7'h01 : 7'h06)) dut (.clk(clk), .rst_n(rst_n), .s_valid(sv && all), .s_ready(sr[g]), .s_data(sd),
      .s_cnt(sc), .s_last(sl), .s_err(se), .hold(1'b0), .h_valid(hv[g]), .follow(fo[g]), .ts_mode(tsmq[g]), .ts(tsq[g]), .thdr(th[g]), .plen(pln[g]), .plen_known(kn[g]),
      .p_valid(pv[g]), .p_ready(pr[g]), .p_data(pd[g]), .p_cnt(pc[g]), .p_last(pl[g]), .tail(tl[g]), .done(dn[g]), .ok(ok[g]),
      .e_crc(xc[g]), .e_len(xl[g]), .e_type(xt[g]), .e_abort(xa[g]));
  end endgenerate
  tb_sink #(.NAME("test"))  s0 (clk, pv[0], pr[0], pd[0], pc[0], pl[0], 1'b0);
  tb_sink #(.NAME("video")) s1 (clk, pv[1], pr[1], pd[1], pc[1], pl[1], 1'b0);
  tb_sink #(.NAME("edp"))   s2 (clk, pv[2], pr[2], pd[2], pc[2], pl[2], 1'b0);
  integer nhv = 0; always @(posedge clk) nhv = nhv + (|hv);
  // collect each receiver's verdict {ok, crc, len, type, abort}; the addressed one is
  // compared with the expectation, the other two must report a wrong stream type
  reg [4:0] got [0:2]; reg [2:0] seen = 0; integer nd = 0, j;
  always @(posedge clk) for (j = 0; j < 3; j = j + 1) if (dn[j]) begin
    got[j] = {ok[j], xc[j], xl[j], xt[j], xa[j]}; ck("one verdict per packet", seen[j], 0); seen[j] = 1;
  end
  task send(input integer to, input e, input [4:0] st); integer i;
    begin
      seen = 0; for (i = 0; i < pn; i = i + 1) src.put(pk[i]); src.fin(e);
      while (seen != 3'b111) tick(1); tick(2); nd = nd + 1;
      for (i = 0; i < 3; i = i + 1)
        if (i == to) ck("status", got[i], st); else if (e) ck("cut packet", got[i][4], 0); else ck("wrong type", {got[i][4], got[i][1]}, 2'b01);
    end
  endtask
  integer k, i, n, m, kind; reg [7:0] v; reg [31:0] t; reg [1:0] tm; reg [15:0] tw;
  initial begin
    reset;
    for (k = 0; k < 150; k = k + 1) begin
      t = $urandom; tm = $urandom; n = $urandom % 50; hdr(7'h37, k[0], tm, t); b2(n);
      for (i = 0; i < n; i = i + 1) begin v = $urandom; b(v); end
      crc_from(0); kind = k % 5;
      if (kind == 1) begin i = mhb + 3 + ($urandom % (n + 4)); pk[i] = pk[i] ^ (8'h01 << ($urandom % 8)); end
      if (kind == 2) pn = mhb + 1;                                       // runt, cut in the header
      if (kind == 3) begin pn = pn - 4; pk[mhb + 2] = pk[mhb + 2] + 1; crc_from(0); end  // length field off by one
      if (kind != 2 && kind != 4) begin for (i = 0; i < n; i = i + 1) s0.ex(pk[mhb + 3 + i]); if (n > 0) s0.ex_end(0); end
      if (kind == 4) begin pn = mhb + 3; end                              // abort right after the header
      send(0, kind == 4, kind == 0 ? 5'b10000 : kind == 1 ? 5'b01000 : kind == 2 ? 5'b00100 : kind == 3 ? 5'b00100 : 5'b00001);
      if (kind != 2 && kind != 4) begin ck("time stamp", {tsmq[0], tsq[0], fo[0]}, {tm, tm == 0 ? 32'h0 : t, k[0]}); ck("header", th[0][127:112], {pk[mhb+1], pk[mhb+2]}); end
    end
    // video line: header CRC error suppresses the header
    for (k = 0; k < 20; k = k + 1) begin
      n = 1 + $urandom % 30; hdr(7'h01, 0, 0, 0); b(8'h60); b2(n); b(0); b(0); crc_from(0); m = pn;
      for (i = 0; i < n; i = i + 1) begin v = $urandom; b(v); end crc_from(m);
      nhv = 0;
      if (k[0]) begin pk[3] = pk[3] ^ 8'h10; send(1, 0, 5'b01000); ck("no header after header CRC error", nhv, 0); end
      else begin for (i = 0; i < n; i = i + 1) s1.ex(pk[m + i]); s1.ex_end(0); send(1, 0, 5'b10000); ck("header seen", nhv, 1); end
    end
    // eDP data: two tail bytes are separated from the payload
    for (k = 0; k < 20; k = k + 1) begin
      n = $urandom % 20; tw = $urandom; hdr(7'h06, 0, 1, 32'h01020304); b(8'h21); b2(n); b2(16'h1234);
      for (i = 0; i < 2*n; i = i + 1) begin v = $urandom; b(v); s2.ex(v); end if (n > 0) s2.ex_end(0);
      b2(tw); crc_from(0); send(2, 0, 5'b10000); ck("tail", tl[2], tw);
    end
    ck("leftover payload", s0.left(0) + s1.left(0) + s2.left(0), 0);
    ck("packets closed", nd, 190); finish_tb(s0.errors + s1.errors + s2.errors);
  end
endmodule
