// asep_reassembler (ASD side, 7.3.1) : recovers ASEP packets from DLL containers.
// Packet ends come from the boundary position, or from the length in the packet
// header when a packet starts and ends inside one container (follow flag chaining).
// A broken sequence closes the open packet with m_last+m_err and resynchronises at
// the next packet header.
module asep_reassembler (
  input  wire        clk, rst_n,
  input  wire        c_valid,                  // new container
  input  wire [9:0]  c_len,                    // its payload size in bytes (>= 2)
  output wire        c_ready,
  input  wire        s_valid,                  // container bytes, first byte in [31:24]
  output wire        s_ready,
  input  wire [31:0] s_data,
  input  wire [2:0]  s_cnt,
  output wire        m_valid,                  // ASEP packets
  input  wire        m_ready,
  output wire [31:0] m_data,
  output wire [2:0]  m_cnt,
  output wire        m_last,
  output wire        m_err,
  output reg         e_orphan,                 // continuation without an open packet
  output reg         e_trunc,                  // new packet before the old one ended
  output reg         e_format                  // illegal boundary position
);
  localparam integer LW = asep_pkg::LEN_W;
  typedef enum logic [2:0] {IDLE, HEAD, ABT, BODY, SKIP, NEWP, DROP} st_t;
  st_t st, nxt;                                // nxt: state after ABT

  wire [127:0] win; wire [4:0] avail; reg [2:0] take; wire u0, u1;
  asep_byte_window u_win (.clk(clk), .rst_n(rst_n), .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
    .s_cnt(s_cnt), .s_last(1'b0), .s_err(1'b0), .win(win), .avail(avail), .last_in(u0), .err_in(u1),
    .take(take), .pop_last(1'b0));

  reg  [9:0] left, seg;                        // bytes left in container / in this segment
  reg        seg_end, open, more;              // more: another packet follows this segment
  // header capture of a packet that starts in this container
  reg  [6:0]   h_st;
  reg          h_fol, h_ts;
  reg  [127:0] h_th;
  reg  [4:0]   h_cnt;                          // header bytes seen, saturates

  wire [7:0] b0 = win[127:120];
  wire [1:0] code = b0[7:6];
  wire [9:0] pos  = {b0[5:0], win[119:116]};
  wire       head_ok = b0[7] ? (avail >= 5'd2) : (avail >= 5'd1);
  assign     c_ready = (st == IDLE);

  // ---- header decode, including the byte taken this cycle
  reg  [6:0]   n_st; reg n_fol, n_ts; reg [127:0] n_th;
  wire [4:0]   th_idx = h_cnt - ((h_cnt >= 5'd2 && h_ts) ? 5'd6 : 5'd2);
  wire         in_th  = (h_cnt >= 5'd2) && (!h_ts || h_cnt >= 5'd6);
  always_comb begin
    n_st = h_st; n_fol = h_fol; n_ts = h_ts; n_th = h_th;
    if (h_cnt == 5'd0)      begin n_st = b0[7:1]; n_fol = b0[0]; end
    else if (h_cnt == 5'd1) n_ts = (b0[1:0] != asep_pkg::TS_NONE);
    else if (in_th)         n_th = h_th | ({b0, 120'h0} >> {th_idx, 3'b000});
  end
  wire         known, hcrc, nocrc, tail2;
  wire [4:0]   tlen;
  wire [20:0]  plen;
  assign {known, hcrc, nocrc, tail2, tlen, plen} = asep_pkg::layout(n_st, n_th);
  wire [4:0]   hb     = n_ts ? 5'd6 : 5'd2;
  wire         hdr_done = (h_cnt + 5'd1 >= hb + 5'd2) && (h_cnt + 5'd1 == hb + tlen);
  wire [LW-1:0] rest  = plen + (hcrc ? 21'd4 : 21'd0) + (nocrc ? 21'd0 : 21'd4) + (tail2 ? 21'd2 : 21'd0);
  wire [9:0]   left1  = left - 10'd1;
  wire         fits   = known && (rest <= {11'd0, left1});

  reg         k_valid, k_last, k_err;
  reg  [31:0] k_data;
  reg  [2:0]  k_cnt;
  wire        k_ready;
  wire        k_fire = k_valid && k_ready;
  // chunk size in BODY / SKIP / DROP
  wire [9:0]  lim = (st == DROP) ? left : seg;
  wire [2:0]  n_w = (avail >= 5'd4) ? 3'd4 : avail[2:0];
  wire [2:0]  n   = (lim < {7'd0, n_w}) ? lim[2:0] : n_w;

  wire [31:0] dw  = asep_pkg::keep(win[127:96], n);

  always_comb begin
    k_valid = 1'b0; k_data = dw; k_cnt = n; k_last = 1'b0; k_err = 1'b0; take = 3'd0;
    case (st)
      HEAD: if (head_ok) take = b0[7] ? 3'd2 : 3'd1;
      ABT:  begin k_valid = 1'b1; k_cnt = 3'd0; k_data = 32'h0; k_last = 1'b1; k_err = 1'b1; end
      BODY: begin k_valid = (n != 3'd0); k_last = seg_end && (seg == {7'd0, n}); take = k_ready ? n : 3'd0; end
      SKIP, DROP: take = n;
      NEWP: begin
        k_valid = (avail != 5'd0); k_cnt = 3'd1; k_data = {b0, 24'h0};
        k_last = hdr_done && known && (rest == 21'd0);
        take = (k_ready && avail != 5'd0) ? 3'd1 : 3'd0;
      end
      default: ;
    endcase
  end

  wire [9:0] left_t = left - {7'd0, take};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st <= IDLE; nxt <= IDLE; left <= '0; seg <= '0; seg_end <= 1'b0; open <= 1'b0; more <= 1'b0;
      h_st <= '0; h_fol <= 1'b0; h_ts <= 1'b0; h_th <= '0; h_cnt <= '0;
      e_orphan <= 1'b0; e_trunc <= 1'b0; e_format <= 1'b0;
    end else begin
      e_orphan <= 1'b0; e_trunc <= 1'b0; e_format <= 1'b0;
      left <= left_t;
      case (st)
        IDLE: if (c_valid) begin left <= c_len; st <= (c_len < 10'd2) ? DROP : HEAD; end
        HEAD: if (head_ok) begin
          seg <= code[1] ? pos - 10'd2 : left - 10'd1;
          seg_end <= (code != asep_pkg::FR_MID);
          more    <= (code == asep_pkg::FR_END_NEW);
          h_cnt <= '0; h_th <= '0; h_ts <= 1'b0;
          if (code[1] && (pos < 10'd2 || pos > left ||
              (pos == left && code == asep_pkg::FR_END_NEW) ||
              (pos == 10'd2 && code == asep_pkg::FR_END_PAD))) begin
            e_format <= 1'b1; nxt <= DROP; st <= open ? ABT : DROP;
          end else if (code == asep_pkg::FR_END_NEW && pos == 10'd2) begin
            e_trunc <= open; nxt <= NEWP; st <= open ? ABT : NEWP;
          end else if (!open) begin
            e_orphan <= 1'b1; st <= (code == asep_pkg::FR_END_NEW) ? SKIP : DROP;
          end else st <= BODY;
        end
        ABT: if (k_ready) begin open <= 1'b0; st <= nxt; end
        BODY: if (k_fire) begin
          seg <= seg - {7'd0, n};
          if (seg == {7'd0, n}) begin
            open  <= !seg_end;
            h_cnt <= '0; h_th <= '0; h_ts <= 1'b0;
            if (left_t == 10'd0)       st <= IDLE;
            else                       st <= (seg_end && more) ? NEWP : DROP;
          end
        end
        SKIP: begin
          seg <= seg - {7'd0, n};
          if (seg == {7'd0, n}) st <= NEWP;
        end
        NEWP: if (k_fire) begin
          h_st <= n_st; h_fol <= n_fol; h_ts <= n_ts; h_th <= n_th; h_cnt <= h_cnt + 5'd1;
          open <= 1'b1;
          if (hdr_done && fits) begin          // packet also ends in this container
            seg <= rest[9:0]; seg_end <= 1'b1; more <= n_fol;
            if (rest == '0) begin
              open  <= 1'b0; h_cnt <= '0; h_th <= '0; h_ts <= 1'b0;
              st    <= (left_t == 10'd0) ? IDLE : n_fol ? NEWP : DROP;
            end else st <= BODY;
          end else if (left_t == 10'd0) st <= IDLE;
          else if (hdr_done) begin             // packet runs into the next container
            seg <= left_t; seg_end <= 1'b0; more <= 1'b0; st <= BODY;
          end
        end
        default: if (left_t == 10'd0) st <= IDLE; // DROP
      endcase
    end

  asep_byte_packer u_pack (.clk(clk), .rst_n(rst_n), .s_valid(k_valid), .s_ready(k_ready), .s_data(k_data),
    .s_cnt(k_cnt), .s_last(k_last), .s_err(k_err), .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data),
    .m_cnt(m_cnt), .m_last(m_last), .m_err(m_err));
endmodule
