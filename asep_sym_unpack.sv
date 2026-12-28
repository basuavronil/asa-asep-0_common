// asep_sym_unpack : inverse of asep_sym_pack. 'start' loads the symbol count; padding
// bits after the last symbol are dropped.
module asep_sym_unpack #(parameter integer SYMW = 10, NS = 4, TW = 16, parameter integer CW = $clog2(NS+1)) (
  input  wire               clk, rst_n,
  input  wire               start,
  input  wire [TW-1:0]      total,
  input  wire               drop,              // packet ended early: drop the rest
  input  wire               s_valid,
  output wire               s_ready,
  input  wire [31:0]        s_data,
  input  wire [2:0]         s_cnt,
  output wire               m_valid,
  input  wire               m_ready,
  output wire [NS*SYMW-1:0] m_sym,
  output wire [CW-1:0]      m_cnt,
  output wire               m_last
);
  localparam integer AWD = 64 + NS*SYMW;
  localparam integer BW  = $clog2(AWD+1);
  reg  [AWD-1:0] acc;
  reg  [BW-1:0]  nb;
  reg  [TW-1:0]  left;
  wire           few  = (left < TW'(NS));
  assign         m_cnt  = few ? CW'(left) : CW'(NS);
  wire [BW-1:0]  need = BW'(m_cnt) * BW'(SYMW);
  wire   busy    = (left != '0);
  assign m_valid = busy && (nb >= need);
  assign m_last  = (left <= TW'(NS));
  assign m_sym   = acc[AWD-1 -: NS*SYMW] & ~({NS*SYMW{1'b1}} >> need);
  assign s_ready = !start && (!busy || (nb <= BW'(AWD-32)));

  wire           out = m_valid && m_ready;
  wire           in  = s_valid && s_ready;
  wire [BW-1:0]  nb1 = out ? nb - need : nb;
  wire [AWD-1:0] ac1 = out ? acc << need : acc;
  wire [AWD-1:0] ins = {asep_pkg::keep(s_data, s_cnt), {(AWD-32){1'b0}}};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin acc <= '0; nb <= '0; left <= '0; end
    else if (start) begin acc <= '0; nb <= '0; left <= total; end
    else if (drop) begin acc <= '0; nb <= '0; left <= '0; end
    else begin
      acc <= in ? (ac1 | (ins >> nb1)) : ac1;
      nb  <= in ? nb1 + BW'({s_cnt, 3'b000}) : nb1;
      if (out) left <= m_last ? '0 : left - TW'(NS);
    end
endmodule
