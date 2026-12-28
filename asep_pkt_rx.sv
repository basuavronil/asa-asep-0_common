// asep_pkt_rx : takes one ASEP packet apart and checks it (inverse of asep_pkt_tx)
//   h_valid : one-cycle pulse, header fields valid (they hold until the next packet)
//   p_*     : payload, 4 bytes per beat except the last beat
//   done    : one-cycle pulse closing EVERY packet; ok=1 only if all checks passed
// Payload leaves before the footer has been checked, so act on 'done && ok'
// (or put an asep_fifo with commit=done&&ok, rollback=done&&!ok behind it).
module asep_pkt_rx #(parameter [6:0] STYPE = asep_pkg::ST_TEST) (
  input  wire         clk, rst_n,
  input  wire         s_valid,
  output wire         s_ready,
  input  wire [31:0]  s_data,
  input  wire [2:0]   s_cnt,
  input  wire         s_last,
  input  wire         s_err,                   // with s_last: packet was cut short
  input  wire         hold,                    // consumer still busy: delay 'done'
  output reg          h_valid,
  output reg          follow,
  output reg  [1:0]   ts_mode,
  output reg  [31:0]  ts,
  output reg  [127:0] thdr,
  output wire [20:0]  plen,                    // payload length from the header
  output wire         plen_known,
  output wire         p_valid,
  input  wire         p_ready,
  output wire [31:0]  p_data,
  output wire [2:0]   p_cnt,
  output wire         p_last,
  output reg  [15:0]  tail,
  output reg          done, ok,
  output reg          e_crc, e_len, e_type, e_abort
);
  typedef enum logic [3:0] {COM, TS, TH0, THN, HCRC, HOUT, PAY, TAIL, CRC, FLUSH} st_t;
  st_t st;

  wire [127:0] win;
  wire [4:0]   avail;
  wire         last_in, err_in;
  reg  [2:0]   take;
  reg          pop;

  asep_byte_window u_win (
    .clk(clk), .rst_n(rst_n), .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
    .s_cnt(s_cnt), .s_last(s_last), .s_err(s_err), .win(win), .avail(avail),
    .last_in(last_in), .err_in(err_in), .take(take), .pop_last(pop));

  wire       hcrc, nocrc, tail2;
  wire [4:0] tlen;
  assign {plen_known, hcrc, nocrc, tail2, tlen, plen} = asep_pkg::layout(STYPE, thdr);

  reg  [4:0]  tcnt;
  reg  [31:0] crc;
  reg  [20:0] pcount;
  reg         f_crc, f_len, f_type;
  wire [4:0]  tleft = tlen - tcnt;
  wire [31:0] top   = win[127:96];
  wire [4:0]  holdb = (nocrc ? 5'd0 : 5'd4) + (tail2 ? 5'd2 : 5'd0);   // bytes that are not payload
  wire [4:0]  rem   = (avail > holdb) ? avail - holdb : 5'd0;

  // bytes needed before the current header step can proceed
  reg [2:0] need;
  always_comb
    case (st)
      COM, TH0, TAIL: need = 3'd2;
      THN:            need = (tleft > 5'd4) ? 3'd4 : tleft[2:0];
      TS, HCRC, CRC:  need = 3'd4;
      default:        need = 3'd0;
    endcase
  wire have  = avail >= {2'b00, need};
  wire abort = last_in && err_in;
  wire short_pkt = last_in && !have;

  assign p_valid = (st == PAY) && !abort && (last_in ? (rem != 5'd0) : (rem >= 5'd4));
  assign p_cnt   = (rem >= 5'd4) ? 3'd4 : rem[2:0];
  assign p_data  = asep_pkg::keep(top, p_cnt);
  assign p_last  = last_in && (rem <= 5'd4);

  always_comb begin
    take = 3'd0; pop = 1'b0;
    case (st)
      COM, TS, TH0, THN, HCRC, TAIL: if (have && !abort) take = need;
      PAY:   if (p_valid && p_ready) take = p_cnt;
      CRC:   if (!hold) pop = 1'b1;
      FLUSH: if (last_in) pop = !hold;
             else         take = (avail >= 5'd4) ? 3'd4 : avail[2:0];
      default: ;
    endcase
  end

  wire crc_bad = !nocrc && (top != asep_pkg::crc_out(crc));

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st <= COM; h_valid <= 1'b0; follow <= 1'b0; ts_mode <= '0; ts <= '0; thdr <= '0;
      tail <= '0; done <= 1'b0; ok <= 1'b0; e_crc <= 1'b0; e_len <= 1'b0; e_type <= 1'b0;
      e_abort <= 1'b0; tcnt <= '0; crc <= asep_pkg::CRC_INIT; pcount <= '0;
      f_crc <= 1'b0; f_len <= 1'b0; f_type <= 1'b0;
    end else begin
      h_valid <= 1'b0; done <= 1'b0; ok <= 1'b0;
      e_crc <= 1'b0; e_len <= 1'b0; e_type <= 1'b0; e_abort <= 1'b0;

      if (take != 3'd0 && st != HCRC && st != FLUSH) crc <= asep_pkg::crc_upd(crc, top, take);

      if (st != FLUSH && abort) st <= FLUSH;
      else case (st)
        COM: if (have) begin
          follow <= top[24]; ts_mode <= top[17:16]; ts <= '0; thdr <= '0; tcnt <= '0; pcount <= '0;
          if (top[31:25] != STYPE) begin f_type <= 1'b1; st <= FLUSH; end
          else st <= (top[17:16] == asep_pkg::TS_NONE) ? TH0 : TS;
        end else if (short_pkt) begin f_len <= 1'b1; st <= FLUSH; end
        TS: if (have) begin ts <= top; st <= TH0; end
            else if (short_pkt) begin f_len <= 1'b1; st <= FLUSH; end
        TH0: if (have) begin thdr[127:112] <= top[31:16]; tcnt <= 5'd2; st <= THN; end
             else if (short_pkt) begin f_len <= 1'b1; st <= FLUSH; end
        THN: if (tleft == 5'd0) st <= hcrc ? HCRC : HOUT;
             else if (have) begin
               thdr <= thdr | ({asep_pkg::keep(top, need), 96'h0} >> {tcnt, 3'b000});
               tcnt <= tcnt + {2'b00, need};
             end else if (short_pkt) begin f_len <= 1'b1; st <= FLUSH; end
        HCRC: if (have) begin
                crc <= asep_pkg::CRC_INIT;
                if (top != asep_pkg::crc_out(crc)) begin f_crc <= 1'b1; st <= FLUSH; end
                else st <= HOUT;
              end else if (short_pkt) begin f_len <= 1'b1; st <= FLUSH; end
        HOUT: begin h_valid <= 1'b1; st <= PAY; end
        PAY: begin
          if (p_valid && p_ready) pcount <= pcount + {18'd0, p_cnt};
          if (last_in) begin
            if (avail < holdb) begin f_len <= 1'b1; st <= FLUSH; end
            else if (rem == 5'd0 || (p_valid && p_ready && p_last)) st <= tail2 ? TAIL : CRC;
          end
        end
        TAIL: if (have) begin tail <= top[31:16]; st <= CRC; end
        CRC: if (!hold) begin
          done  <= 1'b1;
          e_crc <= crc_bad;
          e_len <= plen_known && (pcount != plen);
          ok    <= !crc_bad && !(plen_known && (pcount != plen));
          crc   <= asep_pkg::CRC_INIT; st <= COM;
        end
        FLUSH: if (last_in && !hold) begin
          done <= 1'b1; e_crc <= f_crc; e_len <= f_len; e_type <= f_type; e_abort <= err_in;
          f_crc <= 1'b0; f_len <= 1'b0; f_type <= 1'b0;
          crc <= asep_pkg::CRC_INIT; st <= COM;
        end
        default: st <= COM;
      endcase
    end
endmodule
