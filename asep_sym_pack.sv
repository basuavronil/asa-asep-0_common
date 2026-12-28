// asep_sym_pack : packs SYMW-bit symbols (NS per beat) MSB first into 32-bit words.
// The last byte is zero-padded. Used for SPI {CS1,CS0,data} and eDP plain lane modes.
module asep_sym_pack #(parameter integer SYMW = 10, NS = 4, parameter integer CW = $clog2(NS+1)) (
  input  wire               clk, rst_n,
  input  wire               s_valid,
  output wire               s_ready,
  input  wire [NS*SYMW-1:0] s_sym,             // first symbol in the top bits
  input  wire [CW-1:0]      s_cnt,             // 1..NS
  input  wire               s_last,
  output wire               m_valid,
  input  wire               m_ready,
  output wire [31:0]        m_data,
  output wire [2:0]         m_cnt,
  output wire               m_last
);
  localparam integer AWD = 64 + NS*SYMW;
  localparam integer BW  = $clog2(AWD+1);
  reg  [AWD-1:0] acc;
  reg  [BW-1:0]  nb;
  reg            fin;

  assign s_ready = !fin && (nb < BW'(64));
  assign m_valid = (nb >= BW'(32)) || (fin && nb != '0);
  assign m_last  = fin && (nb <= BW'(32));
  assign m_cnt   = (nb >= BW'(32)) ? 3'd4 : 3'((nb + BW'(7)) >> 3);
  assign m_data  = acc[AWD-1 -: 32];

  wire           in  = s_valid && s_ready;
  wire           out = m_valid && m_ready;
  wire [BW-1:0]  nb1 = !out ? nb : (nb > BW'(32)) ? nb - BW'(32) : '0;
  wire [AWD-1:0] ac1 = out ? acc << 32 : acc;
  wire [BW-1:0]  add = BW'(s_cnt) * BW'(SYMW);
  wire [NS*SYMW-1:0] msk = ~({NS*SYMW{1'b1}} >> add);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin acc <= '0; nb <= '0; fin <= 1'b0; end
    else begin
      acc <= in ? (ac1 | ({(s_sym & msk), 64'h0} >> nb1)) : ac1;
      nb  <= in ? nb1 + add : nb1;
      if (in && s_last)      fin <= 1'b1;
      else if (out && m_last) fin <= 1'b0;
    end
endmodule
