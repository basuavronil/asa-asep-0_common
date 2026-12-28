// asep_fragmenter (ASE side, 7.3.1) : maps ASEP packets onto DLL container payloads.
// One container is produced per slot request; the slot is accepted only when enough
// is known to choose the fragmentation code. Follow flag = 1 packs the next packet
// into the same container, follow flag = 0 pads the rest of it with 0x00.
// Requires 8 <= slot_len <= 1023 and FIFO space (4 << AW bytes) > slot_len + 4.
module asep_fragmenter #(parameter integer AW = 9, LAW = 6) (
  input  wire        clk, rst_n,
  // ASEP packets
  input  wire        s_valid,
  output wire        s_ready,
  input  wire [31:0] s_data,
  input  wire [2:0]  s_cnt,
  input  wire        s_last,
  // container slot request from the DLL
  input  wire        slot_valid,
  input  wire [9:0]  slot_len,                 // container payload size in bytes
  output wire        slot_ready,
  // container payload
  output wire        m_valid,
  input  wire        m_ready,
  output wire [31:0] m_data,
  output wire [2:0]  m_cnt,
  output wire        m_last
);
  localparam integer LW = asep_pkg::LEN_W;
  // ---- write side: data FIFO plus one {follow, length} entry per finished packet
  reg  [LW-1:0] cur;                           // bytes written of the unfinished packet
  reg           first, fol;
  wire          df_full, lf_full, lf_ne;
  assign        s_ready = !df_full && !lf_full;
  wire          wr    = s_valid && s_ready;
  wire          fol_c = first ? s_data[24] : fol;
  wire [LW-1:0] cur_n = cur + {{(LW-3){1'b0}}, s_cnt};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin cur <= '0; first <= 1'b1; fol <= 1'b0; end
    else if (wr) begin
      cur <= s_last ? '0 : cur_n; first <= s_last; fol <= fol_c;
    end

  wire          dv, wready;
  wire [34:0]   dq;
  wire [LW:0]   lq;
  reg           lpop;
  asep_fifo #(.DW(35), .AW(AW)) u_df (.clk(clk), .rst_n(rst_n), .wr(wr), .wdata({s_cnt, s_data}),
    .full(df_full), .commit(1'b1), .rollback(1'b0), .rvalid(dv), .rdata(dq), .rd(wready));
  asep_fifo #(.DW(LW+1), .AW(LAW)) u_lf (.clk(clk), .rst_n(rst_n), .wr(wr && s_last), .wdata({fol_c, cur_n}),
    .full(lf_full), .commit(1'b1), .rollback(1'b0), .rvalid(lf_ne), .rdata(lq), .rd(lpop));

  // ---- read side: byte window
  wire [127:0] win; wire [4:0] avail; reg [2:0] take; wire u0, u1;
  asep_byte_window u_win (.clk(clk), .rst_n(rst_n), .s_valid(dv), .s_ready(wready), .s_data(dq[31:0]),
    .s_cnt(dq[34:32]), .s_last(1'b0), .s_err(1'b0), .win(win), .avail(avail), .last_in(u0), .err_in(u1),
    .take(take), .pop_last(1'b0));

  typedef enum logic [1:0] {IDLE, HDR, DATA, PAD} st_t;
  st_t st;
  reg  [LW-1:0] sent;                          // bytes of the head packet already sent
  reg  [9:0]    left;                          // bytes still free in the container
  reg  [1:0]    code;
  reg  [9:0]    pos;

  wire [LW-1:0] slen   = {{(LW-10){1'b0}}, slot_len};
  wire [LW-1:0] r_head = lq[LW-1:0] - sent;    // remaining, valid when lf_ne
  wire [LW-1:0] have   = cur - sent;           // available, valid when !lf_ne
  wire          cont   = (sent != '0);
  wire          decide = lf_ne || (have >= slen);
  assign        slot_ready = (st == IDLE) && decide;

  wire [31:0] dw = asep_pkg::keep(win[127:96], dcnt);
  reg         k_valid, k_last;
  reg  [31:0] k_data;
  reg  [2:0]  k_cnt;
  wire        k_ready;
  wire        k_fire = k_valid && k_ready;
  // chunk size: limited by window, container space and packet end
  wire [2:0] dc_w = (avail >= 5'd4) ? 3'd4 : avail[2:0];
  wire [2:0] dc_c = (left < {7'd0, dc_w}) ? left[2:0] : dc_w;
  wire [2:0] dcnt = (lf_ne && r_head < {{(LW-3){1'b0}}, dc_c}) ? r_head[2:0] : dc_c;
  wire       pkt_end = lf_ne && (r_head == {{(LW-3){1'b0}}, dcnt});
  wire [9:0] left_n  = left - {7'd0, k_cnt};

  always_comb begin
    k_valid = 1'b0; k_data = 32'h0; k_cnt = 3'd0; k_last = 1'b0; take = 3'd0; lpop = 1'b0;
    case (st)
      HDR: begin
        k_valid = 1'b1; k_data = {code, pos[9:4], pos[3:0], 4'h0, 16'h0};
        k_cnt = code[1] ? 3'd2 : 3'd1;
      end
      DATA: begin
        k_valid = (dcnt != 3'd0); k_data = dw; k_cnt = dcnt;
        k_last = (left == {7'd0, dcnt});
        if (k_ready) begin take = dcnt; lpop = pkt_end && (dcnt != 3'd0); end
      end
      PAD: begin
        k_valid = 1'b1; k_cnt = (left > 10'd4) ? 3'd4 : left[2:0]; k_last = (left <= 10'd4);
      end
      default: ;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin st <= IDLE; sent <= '0; left <= '0; code <= '0; pos <= '0; end
    else case (st)
      IDLE: if (slot_valid && slot_ready) begin
        left <= slot_len; pos <= 10'd0; st <= HDR;
        if (!cont) begin                       // container opens with a new packet
          code <= asep_pkg::FR_END_NEW; pos <= 10'd2;
        end else if (!lf_ne || r_head >= slen) code <= asep_pkg::FR_MID;
        else if (r_head == slen - 1'b1)        code <= asep_pkg::FR_END_EXACT;
        else begin
          pos  <= r_head[9:0] + 10'd2;
          code <= (lq[LW] && r_head != slen - 21'd2) ? asep_pkg::FR_END_NEW : asep_pkg::FR_END_PAD;
        end
      end
      HDR: if (k_fire) begin left <= left_n; st <= DATA; end
      DATA: if (k_fire) begin
        left <= left_n;
        sent <= pkt_end ? '0 : sent + {{(LW-3){1'b0}}, dcnt};
        if (left_n == 10'd0)             st <= IDLE;
        else if (pkt_end && !lq[LW])     st <= PAD;
      end
      default: if (k_fire) begin left <= left_n; if (k_last) st <= IDLE; end
    endcase

  wire u2;
  asep_byte_packer u_pack (.clk(clk), .rst_n(rst_n), .s_valid(k_valid), .s_ready(k_ready), .s_data(k_data),
    .s_cnt(k_cnt), .s_last(k_last), .s_err(1'b0), .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data),
    .m_cnt(m_cnt), .m_last(m_last), .m_err(u2));
endmodule
