// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Internal constants and packed interface structs for Matrox MGA-2064W & TI TVP3026.
// Reference: Matrox MGA-2064W Developer Specification (10470-MS-0300),
//            TI TVP3026 Data Manual (SLAS098B).

package mga2064w_00_pkg;

    // MGA-2064W MACCESS[1:0] pixel widths (10470-MS-0300 Sec. 4.3.6)
    localparam logic [1:0] MGA_PW8  = 2'b00;
    localparam logic [1:0] MGA_PW16 = 2'b01;
    localparam logic [1:0] MGA_PW32 = 2'b10;
    localparam logic [1:0] MGA_PW24 = 2'b11;

    // MGA-2064W DWGCTL[3:0] drawing opcodes (10470-MS-0300 Sec. 4.3.5)
    localparam logic [3:0] OP_LINE_OPEN      = 4'h0;
    localparam logic [3:0] OP_AUTOLINE_OPEN  = 4'h1;
    localparam logic [3:0] OP_LINE_CLOSE     = 4'h2;
    localparam logic [3:0] OP_AUTOLINE_CLOSE = 4'h3;
    localparam logic [3:0] OP_TRAP           = 4'h4;
    localparam logic [3:0] OP_TRAP_ILOAD     = 4'h5;
    localparam logic [3:0] OP_BITBLT         = 4'h8;
    localparam logic [3:0] OP_ILOAD          = 4'h9;
    localparam logic [3:0] OP_IDUMP          = 4'hA;
    localparam logic [3:0] OP_FBITBLT        = 4'hC;
    localparam logic [3:0] OP_ILOAD_SCALE    = 4'hD;
    localparam logic [3:0] OP_ILOAD_FILTER   = 4'hF;

    // MGA-2064W DWGCTL[6:4] access types (10470-MS-0300 Sec. 4.3.5)
    localparam logic [2:0] ATYPE_RPL  = 3'd0;
    localparam logic [2:0] ATYPE_RSTR = 3'd1;
    localparam logic [2:0] ATYPE_ZI   = 3'd2;
    localparam logic [2:0] ATYPE_BLK  = 3'd4;
    localparam logic [2:0] ATYPE_I    = 3'd7;

    // MGA-2064W DWGCTL[10:8] Z-buffer comparison modes (10470-MS-0300 Sec. 4.3.5)
    localparam logic [2:0] ZMODE_NOZCMP = 3'd0;
    localparam logic [2:0] ZMODE_ZE     = 3'd2;
    localparam logic [2:0] ZMODE_ZNE    = 3'd3;
    localparam logic [2:0] ZMODE_ZLT    = 3'd4;
    localparam logic [2:0] ZMODE_ZLTE   = 3'd5;
    localparam logic [2:0] ZMODE_ZGT    = 3'd6;
    localparam logic [2:0] ZMODE_ZGTE   = 3'd7;

    // MGA-2064W DWGCTL[27:25] BLTMOD formats (10470-MS-0300 Sec. 4.3.5)
    localparam logic [2:0] BLTMOD_BMONOLEF = 3'd0;
    localparam logic [2:0] BLTMOD_BFCOL    = 3'd2;
    localparam logic [2:0] BLTMOD_BU32BGR  = 3'd3;
    localparam logic [2:0] BLTMOD_BMONOWF  = 3'd4;
    localparam logic [2:0] BLTMOD_BUYUV_U  = 3'd5; // UYVY variant
    localparam logic [2:0] BLTMOD_BUYUV    = 3'd6; // YUY2
    localparam logic [2:0] BLTMOD_BU32RGB  = 3'd7;

    // Scanout pixel format decoded from VGA + CRTCEXT + TVP3026
    typedef enum logic [2:0] {
        SCAN_VGA_TEXT   = 3'd0,
        SCAN_VGA_PLANAR = 3'd1,
        SCAN_VGA_256    = 3'd2,
        SCAN_MGA_8      = 3'd3,
        SCAN_MGA_1555   = 3'd4,
        SCAN_MGA_565    = 3'd5,
        SCAN_MGA_24     = 3'd6,
        SCAN_MGA_32     = 3'd7
    } scan_fmt_e;

    // Quasi-static display & TVP3026 configuration exported from clk_cpu to clk_vga
    typedef struct packed {
        logic        mgamode;          // CRTCEXT3[7]
        scan_fmt_e   scan_fmt;
        logic        bgr_order;        // TVP3026 XTRUECOLORCTRL[5]
        logic        direct_color;     // 1 = pass 15/16/24/32bpp through R/G/B LUTs
        logic        screen_off;       // SR01[5]
        logic        dot8_mode;        // SR01[0] (1 = 8px/char, 0 = 9px/char)
        logic        line_gfx_en;      // AR10[2]
        logic        blink_en;         // AR10[3]
        logic        double_scan;      // CR09[7] scan doubling
        logic        double_horiz;     // VGA 320px horizontal pixel doubling
        logic [4:0]  char_max_scan;    // CR09[4:0]
        logic [8:0]  h_chars;          // CR01 + 1 (1..256 VGA character cells per line)
        logic [4:0]  preset_row_scan;  // CR08[4:0]
        logic [1:0]  byte_pan;         // CR08[6:5]
        logic [3:0]  pel_pan;          // AR13[3:0]
        logic        ppm_en;           // AR10[5] (zero byte/pel pan after Line Compare)
        logic [1:0]  vga_wrap_mode;    // 00=20b MGA, 01=15b 256KB planar, 11=13b 64KB Chain-4/Text
        logic [11:0] h_total;          // Pixels per scanline (1..4095)
        logic [11:0] h_disp;           // Active pixels per scanline
        logic [11:0] h_sync_start;
        logic [11:0] h_sync_end;
        logic        hsync_pol;        // 1 = active-low
        logic [11:0] v_total;          // Scanlines per frame
        logic [11:0] v_disp;           // Active scanlines
        logic [11:0] v_sync_start;
        logic [11:0] v_sync_end;
        logic        vsync_pol;        // 1 = active-low
        logic [11:0] line_compare;     // CR18 + overflow bits
        logic [19:0] start_addr;       // 20-bit start address (qwords in MGA, cells in VGA)
        logic [9:0]  pitch_units;      // 10-bit CR13 + CRTCEXT0[5:4]
        logic [15:0] text_cur_pos;     // {CR0E, CR0F}
        logic [4:0]  text_cur_start;   // CR0A[4:0]
        logic [4:0]  text_cur_end;     // CR0B[4:0]
        logic        text_cur_dis;     // CR0A[5]
        logic [9:0]  pix_clk_step;     // 10-bit NCO step on 108 MHz clk_vga (0.1 MHz res)
        logic        pix_clk_full;     // 1 = ce_pixel always 1 (108 MHz)
        logic [7:0]  pix_mask;         // TVP3026 0x02 PIXMASK
        logic [1:0]  cur_mode;         // TVP3026 XCURCTRL[1:0]: 0=off, 1=3col, 2=XGA, 3=X11
        logic [11:0] cur_x;            // TVP3026 CUR_X (bottom-right + 1)
        logic [11:0] cur_y;            // TVP3026 CUR_Y (bottom-right + 1)
        logic [3:0]  color_sel;        // AR14[3:0]
        logic        pal_p54s;         // AR10[7]
    } scan_cfg_t;

    // 4x4 ordered Bayer matrix (0..15) for Gouraud dithering (10470-MS-0300 Sec. 4.3.6)
    function automatic logic [3:0] bayer4x4(input logic [1:0] x, input logic [1:0] y);
        case ({y, x})
            4'b00_00: return 4'd0;
            4'b00_01: return 4'd8;
            4'b00_10: return 4'd2;
            4'b00_11: return 4'd10;
            4'b01_00: return 4'd12;
            4'b01_01: return 4'd4;
            4'b01_10: return 4'd14;
            4'b01_11: return 4'd6;
            4'b10_00: return 4'd3;
            4'b10_01: return 4'd11;
            4'b10_10: return 4'd1;
            4'b10_11: return 4'd9;
            4'b11_00: return 4'd15;
            4'b11_01: return 4'd7;
            4'b11_10: return 4'd13;
            default:  return 4'd5;
        endcase
    endfunction

    // Boolean raster op per bit: out = bop[{src, dst}]
    function automatic logic [31:0] apply_rop32(
        input logic [3:0]  bop,
        input logic [31:0] src,
        input logic [31:0] dst
    );
        logic [31:0] r;
        r = (bop[3] ? ( src &  dst) : 32'h0) |
            (bop[2] ? ( src & ~dst) : 32'h0) |
            (bop[1] ? (~src &  dst) : 32'h0) |
            (bop[0] ? (~src & ~dst) : 32'h0);
        return r;
    endfunction

endpackage
