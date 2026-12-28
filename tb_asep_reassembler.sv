// Compile with: 0_common/*.sv
// Icarus: iverilog -g2012 -s tb_asep_reassembler -o sim 0_common/*.sv 0_common/tb/tb_asep_reassembler.sv && vvp sim
`timescale 1ns/1ps
// Random packets of several stream types through the reference container model, then
// broken container sequences
module tb_asep_reassembler;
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

  wire sv, sr, sl, se, mv, mr, ml, me, eo, et, ef; wire [31:0] sd, md; wire [2:0] sc, mc; reg cv = 0; reg [9:0] cl = 0; wire cr;
  tb_src #(.RND(0)) src (clk, sv, sr, sd, sc, sl, se);
  asep_reassembler dut (.clk(clk), .rst_n(rst_n), .c_valid(cv), .c_len(cl), .c_ready(cr), .s_valid(sv && rst_n), .s_ready(sr), .s_data(sd), .s_cnt(sc),
    .m_valid(mv), .m_ready(mr), .m_data(md), .m_cnt(mc), .m_last(ml), .m_err(me), .e_orphan(eo), .e_trunc(et), .e_format(ef));
  tb_sink #(.NAME("packet")) snk (clk, mv, mr, md, mc, ml, me);
  integer no = 0, nt = 0, nf = 0; always @(posedge clk) if (rst_n) begin no = no + eo; nt = nt + et; nf = nf + ef; end
  integer k, i, n, s, m, sizes[$]; reg [7:0] v;
  task pay(input integer c); integer j; for (j = 0; j < c; j = j + 1) begin v = $urandom; b(v); end endtask
  task rnd_packet(input fol); reg [1:0] ts;
    begin
      ts = $urandom; n = ($urandom % 6 == 0) ? 600 + $urandom % 1500 : $urandom % 40;
      case ($urandom % 8)
        0: begin hdr(7'h37, fol, ts, $urandom); b2(n); pay(n); crc_from(0); end
        1: begin hdr(7'h02, fol, ts, $urandom); b(8'h11); b(8'h94); b(8'h55); end                       // I2C byte mode, no CRC
        2: begin hdr(7'h02, fol, ts, $urandom); b(8'h12); b(8'h82); end                                 // same without data: 4 bytes
        3: begin hdr(7'h03, fol, ts, $urandom); if (n < 600) b2(n + 1); else b2(0); pay(n < 600 ? n + 1 : n + 1000); crc_from(0); end // length unset when long
        4: begin hdr(7'h01, fol, ts, $urandom); b(8'h60); b2(n % 16384); b(0); b(0); crc_from(0); m = pn; pay(n); crc_from(m); end
        5: begin hdr(7'h06, fol, ts, $urandom); b(8'h21); b2(n); b2(16'h1200); pay(2*n); b2(16'h3400); crc_from(0); end
        6: begin hdr(7'h04, fol, ts, $urandom); b(8'h85); b(8'h02); b(n % 129); pay(5); pay(((n % 129) * 10 + 7) / 8); crc_from(0); end
        default: begin hdr(7'h07, fol, ts, $urandom); b(8'h05); b(8'h40); crc_from(0); end                // I2S config read
      endcase
    end
  endtask
  task cont(input integer len); integer j;        // send ct[]
    begin for (j = 0; j < len; j = j + 1) src.put(ct[j]); src.fin(0); sizes.push_back(len); end
  endtask
  initial forever begin
    @(posedge clk);
    if (sizes.size() > 0) begin cv <= 1; cl <= sizes.pop_front(); @(posedge clk); while (!cr) @(posedge clk); cv <= 0; end
  end
  initial begin
    reset;
    for (k = 0; k < 800; k = k + 1) begin
      rnd_packet((k != 799) && ($urandom % 3 != 0)); model_add;
      for (i = 0; i < pn; i = i + 1) snk.ex(pk[i]); snk.ex_end(0);
    end
    while (ip < np) begin
      s = ($urandom % 3 == 0) ? 1023 : ($urandom % 2) ? 8 + $urandom % 60 : 100 + $urandom % 400;
      if (np - ip < 2 && 0) s = 1023;
      model_container(s); cont(s);
    end
    while (snk.left(0) > 0) tick(1); tick(100);
    ck("clean traffic raises no error", no + nt + nf, 0); ck("packets", snk.pkts, 800);

    // 1) orphan: middle fragment without an open packet is ignored
    ct[0] = 8'h00; for (i = 1; i < 20; i = i + 1) ct[i] = i; cont(20); tick(100); ck("orphan", {no[3:0], nt[3:0], nf[3:0]}, 12'h100);
    // 2) orphan tail followed by a new packet: the new packet must be recovered
    hdr(7'h37, 0, 0, 0); b2(3); pay(3); crc_from(0); for (i = 0; i < pn; i = i + 1) snk.ex(pk[i]); snk.ex_end(0);
    ct[0] = 8'hC0; ct[1] = 8'h70; for (i = 0; i < 5; i = i + 1) ct[2+i] = 8'hEE; for (i = 0; i < pn; i = i + 1) ct[7+i] = pk[i];
    cont(7 + pn); tick(200); ck("resync", {no[3:0], nt[3:0], nf[3:0]}, 12'h200); ck("recovered", snk.left(0), 0);
    // 3) truncation: packet of 40 bytes starts, then a new packet starts instead of the rest
    hdr(7'h37, 0, 0, 0); b2(40); pay(40); crc_from(0); ct[0] = 8'hC0; ct[1] = 8'h20;
    for (i = 0; i < 18; i = i + 1) begin ct[2+i] = pk[i]; snk.ex(pk[i]); end snk.ex_end(1); cont(20);
    hdr(7'h37, 0, 0, 0); b2(1); pay(1); crc_from(0); for (i = 0; i < pn; i = i + 1) begin ct[2+i] = pk[i]; snk.ex(pk[i]); end snk.ex_end(0);
    cont(2 + pn); tick(300); ck("truncation", {no[3:0], nt[3:0], nf[3:0]}, 12'h210); ck("abort seen", snk.left(0), 0);
    // 4) boundary position beyond the container
    ct[0] = 8'hBF; ct[1] = 8'hF0; cont(20); tick(100); ck("format", {no[3:0], nt[3:0], nf[3:0]}, 12'h211);
    ct[0] = 8'hC0; ct[1] = 8'h20; cont(2 + pn); for (i = 0; i < pn; i = i + 1) snk.ex(pk[i]); snk.ex_end(0);
    tick(200); ck("still alive", snk.left(0), 0);
    finish_tb(snk.errors);
  end
endmodule
