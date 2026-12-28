// ============================================================================
// asep_pkg : constants, CRC32 and packet-length rules shared by all ASEP blocks
// Byte order used everywhere: the first byte on the wire sits in data[31:24].
// ============================================================================
package asep_pkg;

  // ---- Table 7-1 stream types -------------------------------------------
  localparam [6:0] ST_VIDEO = 7'h01, ST_I2C  = 7'h02, ST_ETH = 7'h03,
                   ST_SPI   = 7'h04, ST_GPIO = 7'h05, ST_EDP = 7'h06,
                   ST_I2S   = 7'h07, ST_TEST = 7'h37;

  // ---- Table 7-5 PTB time stamp switch ----------------------------------
  localparam [1:0] TS_NONE = 2'b00, TS_INGRESS = 2'b01,
                   TS_PRESENT = 2'b10, TS_USER = 2'b11;

  // ---- Table 7-2 container fragmentation codes --------------------------
  localparam [1:0] FR_MID = 2'b00, FR_END_EXACT = 2'b01,
                   FR_END_PAD = 2'b10, FR_END_NEW = 2'b11;

  // Longest packet: eDP 128b/132b, 65535 symbols * 16.5 bytes -> 21 bits
  localparam integer LEN_W = 21;

  // ---- CRC32 -------------------------------------------------------------
  // ASSUMPTION: section 4.2.9 (CRC definition) was not supplied. These are the
  // IEEE 802.3 settings. If 4.2.9 differs, change ONLY these four constants.
  localparam [31:0] CRC_POLY    = 32'h04C1_1DB7;
  localparam [31:0] CRC_INIT    = 32'hFFFF_FFFF;
  localparam [31:0] CRC_XOROUT  = 32'hFFFF_FFFF;
  localparam        CRC_REFLECT = 1'b1;   // 1: LSB of each byte first, result reflected

  function automatic [31:0] crc_byte(input [31:0] c, input [7:0] d);
    reg [31:0] r; reg b; integer i;
    begin
      r = c;
      for (i = 0; i < 8; i = i + 1) begin
        b = CRC_REFLECT ? d[i] : d[7-i];
        r = {r[30:0], 1'b0} ^ ((r[31] ^ b) ? CRC_POLY : 32'h0);
      end
      crc_byte = r;
    end
  endfunction

  // Advance over the first n (0..4) bytes of d, d[31:24] first
  function automatic [31:0] crc_upd(input [31:0] c, input [31:0] d, input [2:0] n);
    reg [31:0] r;
    begin
      r = c;
      if (n > 3'd0) r = crc_byte(r, d[31:24]);
      if (n > 3'd1) r = crc_byte(r, d[23:16]);
      if (n > 3'd2) r = crc_byte(r, d[15:8]);
      if (n > 3'd3) r = crc_byte(r, d[7:0]);
      crc_upd = r;
    end
  endfunction

  function automatic [31:0] crc_out(input [31:0] c);
    reg [31:0] r; integer i;
    begin
      for (i = 0; i < 32; i = i + 1) r[i] = CRC_REFLECT ? c[31-i] : c[i];
      crc_out = r ^ CRC_XOROUT;
    end
  endfunction

  // Keep the first n bytes, zero the rest
  function automatic [31:0] keep(input [31:0] d, input [2:0] n);
    case (n)
      3'd0:    keep = 32'h0;
      3'd1:    keep = {d[31:24], 24'h0};
      3'd2:    keep = {d[31:16], 16'h0};
      3'd3:    keep = {d[31:8],  8'h0};
      default: keep = d;
    endcase
  endfunction

  function automatic [4:0] popcnt16(input [15:0] v);
    integer i;
    begin
      popcnt16 = 5'd0;
      for (i = 0; i < 16; i = i + 1) popcnt16 = popcnt16 + {4'd0, v[i]};
    end
  endfunction

  // Bits per pixel, assuming densely packed pixels (Table II-1 not supplied)
  function automatic [6:0] video_bpp(input [3:0] fmt, input [3:0] depth, input [1:0] alpha);
    reg [6:0] d, a;
    begin
      case (depth)
        4'd0: d = 7'd8;  4'd1: d = 7'd10; 4'd2: d = 7'd12; 4'd3: d = 7'd14;
        4'd4: d = 7'd16; 4'd5: d = 7'd20; 4'd6: d = 7'd24; 4'd7: d = 7'd28;
        4'd8: d = 7'd32; default: d = 7'd0;
      endcase
      case (alpha)
        2'b00: a = 7'd0; 2'b01: a = 7'd1; 2'b10: a = 7'd8; default: a = d;
      endcase
      case (fmt)
        4'd0:    video_bpp = d;                          // RAW
        4'd1:    video_bpp = (d << 1) + d;               // RGB
        4'd2:    video_bpp = (d << 1) + d + a;           // RGBalpha
        4'd3:    video_bpp = d << 2;                     // RGBW
        4'd4:    video_bpp = (d << 1) + d;               // YUV444
        4'd5:    video_bpp = d << 1;                     // YUV422
        4'd6:    video_bpp = d + (d >> 1);               // YUV411
        default: video_bpp = 7'd0;
      endcase
    end
  endfunction

  // --------------------------------------------------------------------------
  // Packet layout from the stream-type specific header.
  //   th[127:120] = byte mHB+1, th[119:112] = byte mHB+2, ...
  // Result: {known, hcrc, nocrc, tail2, tlen[4:0], plen[20:0]}
  //   known : total length can be derived from the header
  //   hcrc  : separate CRC32 after the header (video lines)
  //   nocrc : no footer (I2C byte mode)
  //   tail2 : two trailing bytes before the footer (eDP Komma45/Komma67)
  //   tlen  : type-specific header bytes; valid once th bytes 1-2 are present
  //   plen  : payload bytes; valid once all tlen bytes are present
  // --------------------------------------------------------------------------
  function automatic [29:0] layout(input [6:0] st, input [127:0] th);
    reg known, hcrc, nocrc, tail2;
    reg [4:0]  tl, pins;
    reg [20:0] pl, x;
    reg [7:0]  t1, t2, t3, t4, t5, t6, t7;
    begin
      t1 = th[127:120]; t2 = th[119:112]; t3 = th[111:104]; t4 = th[103:96];
      t5 = th[95:88];   t6 = th[87:80];   t7 = th[79:72];
      known = 1'b1; hcrc = 1'b0; nocrc = 1'b0; tail2 = 1'b0;
      tl = 5'd2; pl = 21'd0; x = 21'd0; pins = 5'd0;
      case (st)
        // ------------------------------------------------ 7.4 video
        ST_VIDEO: case (t1[7:5])
          3'd0: tl = 5'd9;                                         // Pixelclk
          3'd1: begin                                              // pixel line
            tl = 5'd5; hcrc = 1'b1;
            x  = {7'd0, t2[5:0], t3} * {14'd0, video_bpp(t4[7:4], t4[3:0], t5[7:6])};
            pl = (x + 21'd3) >> 2;                                 // VL*2*bpp/8, rounded up
            known = (x != 21'd0);
          end
          3'd2, 3'd3: begin tl = 5'd5; hcrc = 1'b1; pl = {7'd0, t2[5:0], t3}; end
          3'd4: begin tl = 5'd5; hcrc = 1'b1; end                  // null line: no payload
          default: known = 1'b0;
        endcase
        // ------------------------------------------------ 7.5 I2C
        ST_I2C: case ({t2[7], t2[5]})
          2'b10: begin tl = t2[4] ? 5'd3 : 5'd2; nocrc = 1'b1; end // byte mode
          2'b00: case (t2[2:0])                                    // bulk mode
            3'd0: begin tl = 5'd7; pl = {5'd0, t6, t7}; end        // write
            3'd1: tl = 5'd7;                                       // read
            3'd2: begin tl = 5'd5; pl = ({5'd0, t3, t4} + 21'd10) >> 3; end // ceil((L+3)/8)
            3'd3: begin tl = 5'd6; pl = {5'd0, t3, t4}; end        // ack byte + rdata
            default: known = 1'b0;
          endcase
          2'b01: case (t2[2:0])                                    // configuration mode
            3'd0, 3'd3: begin tl = 5'd4; pl = {17'd0, t3[3:0]}; end
            3'd1: tl = 5'd3;
            3'd2: tl = 5'd4;
            default: known = 1'b0;
          endcase
          default: known = 1'b0;
        endcase
        // ------------------------------------------------ 7.6 Ethernet
        ST_ETH: begin pl = {6'd0, t1[6:0], t2}; known = (pl != 21'd0); end
        // ------------------------------------------------ 7.7 SPI
        ST_SPI:
          if (t1[6:0] == 7'd127)      tl = 5'd4;                   // interrupt
          else if (t1[7]) begin                                    // data: ceil(L*10/8)
            tl = 5'd8; pl = ({13'd0, t3} * 21'd5 + 21'd3) >> 2;
          end
          else if (t2[7:6] == 2'b01)  tl = 5'd2;                   // config read
          else                        tl = 5'd5;                   // write / ack / read rsp
        // ------------------------------------------------ 7.8 GPIO
        ST_GPIO:
          if (!t1[7]) begin
            if (t2[6:5] == 2'b01)     tl = 5'd2;                   // config read
            else if (t2[7])           tl = 5'd4;                   // mode 2
            else begin                tl = 5'd2; pl = {16'd0, t2[3:0], 1'b0}; end // mode 1
          end else begin
            tl = 5'd5; x = {11'd0, t2[1:0], t3}; pins = popcnt16({t4, t5});
            if (t2[7])                pl = (x << 1) + x;           // edge groups, 3 bytes
            else if (pins > 5'd8)     pl = x << 1;
            else if (pins > 5'd4)     pl = x;
            else if (pins > 5'd2)     pl = (x + 21'd1) >> 1;
            else if (pins == 5'd2)    pl = (x + 21'd3) >> 2;
            else if (pins == 5'd1)    pl = (x + 21'd7) >> 3;
          end
        // ------------------------------------------------ 7.9 (e)DP
        ST_EDP: case (t1[7:5])
          3'd0: tl = 5'd13;                                        // VB packet
          3'd1: begin                                              // EDM data, Komma0-3 in header
            tl = 5'd5; tail2 = 1'b1;
            if (!t1[4]) pl = {5'd0, t2, t3} << t1[1:0];
            known = (t1[1:0] != 2'd3);
          end
          3'd2: begin tl = 5'd2; pl = {16'd0, t2[4:0]}; end        // AUX
          3'd3: tl = 5'd7;                                         // stream clock
          3'd4: begin tl = 5'd3; pl = ({5'd0, t2, t3} * 21'd5 + 21'd3) >> 2; end
          3'd5: begin tl = 5'd3; pl = {1'b0, t2, t3, 4'd0} + (({5'd0, t2, t3} + 21'd1) >> 1); end // ceil(L*16.5)
          default: known = 1'b0;
        endcase
        // ------------------------------------------------ 7.10 I2S
        ST_I2S:
          if (t1[7])                  begin tl = 5'd6; pl = {11'd0, t2[1:0], t3}; end
          else if (t2[7:6] == 2'b01)  tl = 5'd2;
          else                        tl = 5'd8;
        // ------------------------------------------------ 7.11 TestDummy
        ST_TEST: pl = {5'd0, t1, t2};
        default: known = 1'b0;
      endcase
      layout = {known, hcrc, nocrc, tail2, tl, pl};
    end
  endfunction
endpackage
