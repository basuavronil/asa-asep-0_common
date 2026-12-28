// asep_fifo : first-word-fall-through FIFO with commit / rollback.
// Written words become readable only after 'commit'. Tie commit=1 and
// rollback=0 for an ordinary FIFO. 'commit' includes a word written that cycle.
module asep_fifo #(parameter integer DW = 36, AW = 9) (
  input  wire          clk, rst_n,
  input  wire          wr,
  input  wire [DW-1:0] wdata,
  output wire          full,
  input  wire          commit,
  input  wire          rollback,
  output wire          rvalid,
  output wire [DW-1:0] rdata,
  input  wire          rd
);
  reg [DW-1:0] mem [0:(1<<AW)-1];
  reg [AW:0] wp, cp, rp;                       // speculative write, committed, read
  wire do_wr = wr && !full;
  wire [AW:0] wp_n = wp + {{AW{1'b0}}, do_wr};

  assign full   = (wp - rp) == {1'b1, {AW{1'b0}}};
  assign rvalid = (cp != rp);
  assign rdata  = mem[rp[AW-1:0]];

  always_ff @(posedge clk) if (do_wr) mem[wp[AW-1:0]] <= wdata;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin wp <= '0; cp <= '0; rp <= '0; end
    else begin
      if (rollback) wp <= cp;
      else begin
        wp <= wp_n;
        if (commit) cp <= wp_n;
      end
      if (rd && rvalid) rp <= rp + 1'b1;
    end
endmodule
