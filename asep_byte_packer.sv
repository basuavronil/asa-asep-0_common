// asep_byte_packer : turns chunks of 0..4 bytes into dense 32-bit words.
// Every output word except the last holds 4 bytes. A 'last' chunk with no bytes
// left over still produces one closing beat (m_cnt = 0) so 'last' is never lost.
module asep_byte_packer (
  input  wire        clk, rst_n,
  input  wire        s_valid,
  output wire        s_ready,
  input  wire [31:0] s_data,
  input  wire [2:0]  s_cnt,
  input  wire        s_last,
  input  wire        s_err,
  output reg         m_valid,
  input  wire        m_ready,
  output reg  [31:0] m_data,
  output reg  [2:0]  m_cnt,
  output reg         m_last,
  output reg         m_err
);
  reg [23:0] hold;                             // 0..3 (or 0..3 flush) pending bytes
  reg [1:0]  fill;
  reg        flush, flush_err;

  wire        adv   = !m_valid || m_ready;
  assign      s_ready = adv && !flush;
  wire        fire  = s_valid && s_ready;
  wire [55:0] merged = {hold, 32'h0} | ({asep_pkg::keep(s_data, s_cnt), 24'h0} >> {fill, 3'b000});
  wire [2:0]  total = {1'b0, fill} + s_cnt;    // 0..7

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      m_valid <= 1'b0; m_data <= 32'h0; m_cnt <= 3'd0; m_last <= 1'b0; m_err <= 1'b0;
      hold <= 24'h0; fill <= 2'd0; flush <= 1'b0; flush_err <= 1'b0;
    end else if (adv) begin
      m_valid <= 1'b0;
      if (flush) begin
        m_valid <= 1'b1; m_data <= {hold, 8'h0}; m_cnt <= {1'b0, fill};
        m_last <= 1'b1; m_err <= flush_err;
        hold <= 24'h0; fill <= 2'd0; flush <= 1'b0;
      end else if (fire) begin
        if (s_last && total <= 3'd4) begin
          m_valid <= 1'b1; m_data <= merged[55:24]; m_cnt <= total;
          m_last <= 1'b1; m_err <= s_err;
          hold <= 24'h0; fill <= 2'd0;
        end else if (total >= 3'd4) begin
          m_valid <= 1'b1; m_data <= merged[55:24]; m_cnt <= 3'd4;
          m_last <= 1'b0; m_err <= 1'b0;
          hold <= merged[23:0]; fill <= total[1:0];
          flush <= s_last; flush_err <= s_err;
        end else begin
          hold <= merged[55:32]; fill <= total[1:0];
        end
      end
    end
endmodule
