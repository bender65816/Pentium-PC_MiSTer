// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Internal video pipeline structs and ROP3 dependency helpers for the Tseng
// Labs ET6000 PCI graphics controller, integrated 135 MHz CLKDAC, scanout
// engine, and ACL 2D accelerator.
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            Tseng Labs ET4000/W32p Data Book (1994), IBM VGA Technical Reference.

package et6000_00_pkg;
    import et6000_pkg::*;

    // PCI Slot 00:09.0 ({bus=8'h00, dev=5'd9, fn=3'd0})
    localparam logic [15:0] PCI_BDF_ET6000 = 16'h0048;

    // Decoded CRTC, Sequencer, Attribute, CLKDAC, and Hardware Sprite state
    typedef struct packed {
        et6k_scan_fmt_e scan_fmt;
        logic           svga_mode;
        logic           cga_shift2;
        logic           cga_row_ma13;
        logic           herc_row_ma14;
        logic           byte_addr_mode;
        logic [3:0]     plane_enable;
        logic           screen_off;
        logic           dot8_mode;
        logic [1:0]     vga_wrap_mode;
        logic           double_horiz;
        logic           double_scan;
        logic           interlace_en;
        logic           line_gfx_en;
        logic           blink_en;
        logic           ppm_en;
        logic [8:0]     h_chars;
        logic [11:0]    h_total;
        logic [11:0]    h_disp;
        logic [11:0]    h_sync_start;
        logic [11:0]    h_sync_end;
        logic [11:0]    v_total;
        logic [11:0]    v_disp;
        logic [11:0]    v_sync_start;
        logic [11:0]    v_sync_end;
        logic [11:0]    line_compare;
        logic           hsync_pol;
        logic           vsync_pol;
        logic           dpms_hs_off;
        logic           dpms_vs_off;
        logic [4:0]     char_max_scan;
        logic [4:0]     preset_row_scan;
        logic [1:0]     byte_pan;
        logic [3:0]     pel_pan;
        logic [19:0]    start_addr;
        logic [9:0]     pitch_units;
        logic [15:0]    text_cur_pos;
        logic [4:0]     text_cur_start;
        logic [4:0]     text_cur_end;
        logic           text_cur_dis;
        logic [9:0]     pix_clk_step;
        logic           pix_clk_full;
        logic [7:0]     pix_mask;
        logic [3:0]     color_sel;
        logic           pal_p54s;
        logic           spr_en;
        logic [11:0]    spr_base_1kb;
        logic [5:0]     spr_x_preset;
        logic [5:0]     spr_y_preset;
        logic [11:0]    spr_x;
        logic [11:0]    spr_y;
        logic [23:0]    spr_col0_rgb;
        logic [23:0]    spr_col1_rgb;
    } et6k_scan_cfg_t;

    // Exact boolean dependency checks on 8-bit Microsoft ROP3 truth tables
    // ({Pat, Src, Dst} -> bit index 0..7) so unused VRAM operands are never read.
    function automatic logic et6k_rop3_uses_dst(input logic [7:0] rop);
        return (((rop & 8'hAA) >> 1) != (rop & 8'h55));
    endfunction

    function automatic logic et6k_rop3_uses_src(input logic [7:0] rop);
        return (((rop & 8'hCC) >> 2) != (rop & 8'h33));
    endfunction

    function automatic logic et6k_rop3_uses_pat(input logic [7:0] rop);
        return (((rop & 8'hF0) >> 4) != (rop & 8'h0F));
    endfunction

endpackage
