// asep_pkt_tx : builds one ASEP packet (7.3.2, 7.3.3)
//   common header | type header | [header CRC] | payload | [2 tail bytes] | [CRC32]
// The descriptor is taken with d_valid/d_ready; payload then streams through.
module asep_pkt_tx (
  input  wire         clk, rst_n,
  // descriptor
  input  wire         d_valid,
  output wire         d_ready,
  input  wire [6:0]   d_stype,
  input  wire         d_follow,                // same-container header follow flag
  input  wire [1:0]   d_ts_mode,
  input  wire [31:0]  d_ts,
  input  wire [127:0] d_thdr,                  // byte mHB+1 in [127:120]
  input  wire [4:0]   d_tlen,                  // 1..16
  input  wire         d_hcrc,                  // separate header CRC (video line)
  input  wire         d_nocrc,                 // no footer and no payload (I2C byte mode)
  input  wire         d_has_pay,
  input  wire [20:0]  d_plen,                  // expected payload bytes, checked
  input  wire         d_plen_chk,
  input  wire         d_tail_en,
  input  wire [15:0]  d_tail,
  // payload, any 1..4 bytes per beat
  input  wire         p_valid,
  output wire         p_ready,
  input  wire [31:0]  p_data,
  input  wire [2:0]   p_cnt,
  input  wire         p_last,
  // packet stream
  output wire         m_valid,
  input  wire         m_ready,
  output wire [31:0]  m_data,
  output wire [2:0]   m_cnt,
  output wire         m_last,
  output reg          len_err                  // payload size did not match d_plen
);
  typedef enum logic [2:0] {IDLE, HDR, HCRC, PAY, TAIL, CRC} st_t;
  st_t st;
  st_t after_hdr;

  reg [175:0] sr;
  reg [4:0]   hleft;
  reg         hcrc, nocrc, has_pay, chk, tail_en;
  reg [15:0]  tail;
  reg [20:0]  plen, pcount;
  reg [31:0]  crc;

  reg         k_valid, k_last;
  reg  [31:0] k_data;
  reg  [2:0]  k_cnt;
  wire        k_ready;
  wire        k_fire = k_valid && k_ready;
  wire [2:0]  hcnt   = (hleft > 5'd4) ? 3'd4 : hleft[2:0];

  assign d_ready = (st == IDLE);
  assign p_ready = (st == PAY) && k_ready;
  always_comb if (has_pay) after_hdr = PAY; else if (tail_en) after_hdr = TAIL; else after_hdr = CRC;

  always_comb begin
    k_valid = 1'b0; k_data = 32'h0; k_cnt = 3'd0; k_last = 1'b0;
    case (st)
      HDR:  begin k_valid = 1'b1; k_data = sr[175:144]; k_cnt = hcnt;
                  k_last = nocrc && (hleft <= 5'd4); end
      HCRC: begin k_valid = 1'b1; k_data = asep_pkg::crc_out(crc); k_cnt = 3'd4; end
      PAY:  begin k_valid = p_valid; k_data = p_data; k_cnt = p_cnt; end
      TAIL: begin k_valid = 1'b1; k_data = {tail, 16'h0}; k_cnt = 3'd2; end
      CRC:  begin k_valid = 1'b1; k_data = asep_pkg::crc_out(crc); k_cnt = 3'd4; k_last = 1'b1; end
      default: ;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st <= IDLE; sr <= '0; hleft <= '0; hcrc <= 1'b0; nocrc <= 1'b0; has_pay <= 1'b0;
      chk <= 1'b0; tail_en <= 1'b0; tail <= '0; plen <= '0; pcount <= '0;
      crc <= asep_pkg::CRC_INIT; len_err <= 1'b0;
    end else begin
      len_err <= 1'b0;
      if (st == IDLE) begin
        if (d_valid) begin
          sr <= (d_ts_mode == asep_pkg::TS_NONE)
                ? {d_stype, d_follow, 6'd0, d_ts_mode, d_thdr, 32'h0}
                : {d_stype, d_follow, 6'd0, d_ts_mode, d_ts, d_thdr};
          hleft   <= d_tlen + ((d_ts_mode == asep_pkg::TS_NONE) ? 5'd2 : 5'd6);
          hcrc    <= d_hcrc;   nocrc <= d_nocrc; has_pay <= d_has_pay;
          chk     <= d_plen_chk; plen <= d_plen; pcount <= '0;
          tail_en <= d_tail_en; tail <= d_tail;
          crc     <= asep_pkg::CRC_INIT;
          st      <= HDR;
        end
      end else if (k_fire) begin
        if (st != HCRC) crc <= asep_pkg::crc_upd(crc, k_data, k_cnt);
        case (st)
          HDR: begin
            sr    <= sr << 32;
            hleft <= hleft - {2'b00, hcnt};
            if (hleft <= 5'd4) st <= nocrc ? IDLE : hcrc ? HCRC : after_hdr;
          end
          HCRC: begin crc <= asep_pkg::CRC_INIT; st <= after_hdr; end
          PAY: begin
            pcount <= pcount + {18'd0, p_cnt};
            if (p_last) begin
              st      <= tail_en ? TAIL : CRC;
              len_err <= chk && (pcount + {18'd0, p_cnt} != plen);
            end
          end
          TAIL:    st <= CRC;
          default: st <= IDLE;
        endcase
      end
    end

  wire unused_err;
  asep_byte_packer u_pack (
    .clk(clk), .rst_n(rst_n),
    .s_valid(k_valid), .s_ready(k_ready), .s_data(k_data), .s_cnt(k_cnt), .s_last(k_last), .s_err(1'b0),
    .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data), .m_cnt(m_cnt), .m_last(m_last), .m_err(unused_err));
endmodule
