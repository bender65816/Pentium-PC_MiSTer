// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Tseng Labs ET6000 Scanout Engine:
//   - clk_vram (120 MHz): Burst scanout request generator (128-qw legacy VGA cap /
//     256-qw SVGA cap), 16-bit VGA MA wraparound, CR17 CGA/Hercules row-scan bank
//     substitution, and HBlank 2-qword 64x64x2 VRAM hardware sprite prefetch.
//   - clk_vga  (108 MHz): 10-bit fractional pixel-clock NCO, CRTC timing generator,
//     4-bank 16-byte ring unpacker (Text, CGA 2-bpp/1-bpp, Planar 4-bpp, VGA 256,
//     ET6000 8/15/16/packed-24/32-bpp), AR13 pel panning, CR08 preset row scan &
//     byte panning, start_addr[0] half-qword Mode-X offset, Line Compare + PPM
//     split-screen, CR09 double-scan, and 64x64x2 hardware sprite compositor.
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            IBM VGA Technical Reference.

module et6000_scanout
    import et6000_pkg::*, et6000_00_pkg::*;
(
    input  logic           clk_cpu,
    input  logic           clk_vram,
    input  logic           clk_vga,
    input  logic           rst,

    input  et6k_scan_cfg_t scan_cfg,

    // EGA 16-entry palette write port from clk_cpu
    input  logic           ega_pal_wr,
    input  logic [3:0]     ega_pal_addr,
    input  logic [5:0]     ega_pal_data,

    // Synchronized display status back to clk_cpu
    output logic           disp_de_cpu,
    output logic           disp_vsync_cpu,
    output logic           disp_vline_cpu,
    output logic [11:0]    disp_vcount_cpu,

    // Burst scanout & sprite request port to et6000_mdram_ctrl (clk_vram)
    output logic           scan_req_valid,
    output logic           scan_req_is_spr,
    output logic [18:0]    scan_req_qw_addr,
    output logic [3:0]     scan_req_len_qw,
    input  logic           scan_req_ready,
    output logic           scan_fifo_rst_vram,
    input  logic [8:0]     scan_fifo_used_vram,

    // Scanout FIFO pop & sprite line buffer from et6000_mdram_ctrl (clk_vga)
    output logic           scan_fifo_rd_en,
    output logic           scan_fifo_rst_vga,
    input  logic [63:0]    scan_fifo_rdata,
    input  logic           scan_fifo_not_empty,
    input  logic [127:0]   spr_line_data,

    // Reset-free M10K read ports in et6000_vga_dac (clk_vga)
    output logic [11:0]    vga_font_addr,
    input  logic [7:0]     vga_font_data,
    output logic [7:0]     vga_lut_r_addr,
    output logic [7:0]     vga_lut_g_addr,
    output logic [7:0]     vga_lut_b_addr,
    input  logic [7:0]     vga_lut_r_data,
    input  logic [7:0]     vga_lut_g_data,
    input  logic [7:0]     vga_lut_b_data,

    // Pixel video output (clk_vga)
    output logic           ce_pixel,
    output logic [7:0]     vga_r,
    output logic [7:0]     vga_g,
    output logic [7:0]     vga_b,
    output logic           vga_hs,
    output logic           vga_vs,
    output logic           vga_de
);

    // -------------------------------------------------------------------------
    // Reset synchronization into clk_vram and clk_vga
    // -------------------------------------------------------------------------
    logic rst_vram_meta1, rst_vram_meta2;
    always_ff @(posedge clk_vram) begin
        rst_vram_meta1 <= rst;
        rst_vram_meta2 <= rst_vram_meta1;
    end
    wire rst_vram = rst_vram_meta2;

    logic rst_vga_meta1, rst_vga_meta2;
    always_ff @(posedge clk_vga) begin
        rst_vga_meta1 <= rst;
        rst_vga_meta2 <= rst_vga_meta1;
    end
    wire rst_vga = rst_vga_meta2;

    function automatic logic [11:0] bin2gray12(input logic [11:0] b);
        return b ^ {1'b0, b[11:1]};
    endfunction

    function automatic logic [11:0] gray2bin12(input logic [11:0] g);
        logic [11:0] b;
        b[11] = g[11];
        for (int i = 10; i >= 0; i = i - 1) begin
            b[i] = b[i+1] ^ g[i];
        end
        return b;
    endfunction

    // -------------------------------------------------------------------------
    // Display status CDC (clk_vga -> clk_cpu) & Atomic VRetrace Start Latch
    // -------------------------------------------------------------------------
    logic        vga_de_int_q, vga_vs_int_q, vga_vline_int_q;
    logic [11:0] vcnt_gray_vga_q;
    logic        frame_rst_vga_q;

    logic        de_cpu_meta1, de_cpu_meta2;
    logic        vs_cpu_meta1, vs_cpu_meta2;
    logic        vl_cpu_meta1, vl_cpu_meta2;
    logic [11:0] vc_cpu_meta1, vc_cpu_meta2;
    logic        frst_cpu_meta1, frst_cpu_meta2;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            de_cpu_meta1   <= 1'b0; de_cpu_meta2   <= 1'b0;
            vs_cpu_meta1   <= 1'b0; vs_cpu_meta2   <= 1'b0;
            vl_cpu_meta1   <= 1'b0; vl_cpu_meta2   <= 1'b0;
            vc_cpu_meta1   <= 12'd0; vc_cpu_meta2  <= 12'd0;
            frst_cpu_meta1 <= 1'b1; frst_cpu_meta2 <= 1'b1;
        end else begin
            de_cpu_meta1   <= vga_de_int_q;    de_cpu_meta2   <= de_cpu_meta1;
            vs_cpu_meta1   <= vga_vs_int_q;    vs_cpu_meta2   <= vs_cpu_meta1;
            vl_cpu_meta1   <= vga_vline_int_q; vl_cpu_meta2   <= vl_cpu_meta1;
            vc_cpu_meta1   <= vcnt_gray_vga_q; vc_cpu_meta2   <= vc_cpu_meta1;
            frst_cpu_meta1 <= frame_rst_vga_q; frst_cpu_meta2 <= frst_cpu_meta1;
        end
    end

    assign disp_de_cpu     = de_cpu_meta2;
    assign disp_vsync_cpu  = vs_cpu_meta2;
    assign disp_vline_cpu  = vl_cpu_meta2;
    assign disp_vcount_cpu = gray2bin12(vc_cpu_meta2);

    // Frame-latched VGA/ET6000 geometry registered cleanly on clk_cpu during VRetrace
    function automatic logic [3:0] calc_cell_pan(
        input et6k_scan_fmt_e fmt,
        input logic           dot8,
        input logic [3:0]     raw_pel
    );
        case (fmt)
            ET6K_SCAN_TEXT:   return dot8 ? {1'b0, raw_pel[2:0]}
                                          : (raw_pel[3] ? 4'd0 : ({1'b0, raw_pel[2:0]} + 4'd1));
            ET6K_SCAN_PLANAR: return {1'b0, raw_pel[2:0]};
            default:          return 4'd0;
        endcase
    endfunction

    function automatic logic [2:0] calc_ring_pan_bytes(
        input et6k_scan_fmt_e fmt,
        input logic           svga_mode,
        input logic           ma_odd,
        input logic [3:0]     raw_pel
    );
        if (svga_mode) begin
            return {ma_odd, 2'b00} | {3{1'b0 & raw_pel[3] & raw_pel[0]}};
        end
        case (fmt)
            ET6K_SCAN_TEXT,
            ET6K_SCAN_PLANAR: return {ma_odd, 2'b00};
            ET6K_SCAN_VGA256: return {ma_odd, raw_pel[2:1]};
            default:          return {ma_odd, 2'b00};
        endcase
    endfunction

    function automatic logic [1:0] calc_extra_qw(
        input logic d_odd,
        input logic ma_odd,
        input logic has_pel
    );
        logic [2:0] s;
        s = {2'b00, d_odd} + {2'b00, ma_odd} + {2'b00, has_pel} + 3'd1;
        if (s[0]) begin end
        return s[2:1];
    endfunction

    function automatic logic [18:0] apply_vga_wrap(
        input logic [18:0] addr,
        input logic [1:0]  wmode
    );
        return {addr[18:15] & {4{~wmode[0]}},
                addr[14:13] & {2{~wmode[1]}},
                addr[12:0]};
    endfunction

    logic [19:0] top_eff_ma_d;
    logic [18:0] top_start_qw_d;
    logic [10:0] top_line_qw_d;
    logic [9:0]  row_stride_qw_d;
    logic [8:0]  split_vga_qw_d;
    logic [3:0]  top_cell_pan_d, split_cell_pan_d;
    logic [2:0]  top_ring_pan_d, split_ring_pan_d;
    logic        split_qw0_d;

    logic [19:0] lat_eff_ma_q;
    logic [1:0]  lat_byte_pan_q;
    logic [4:0]  lat_preset_row_q;

    logic [18:0] f_top_start_qw_q;
    logic [10:0] f_top_line_qw_q;
    logic [9:0]  f_row_stride_qw_q;
    logic [8:0]  f_split_vga_qw_q;
    logic [3:0]  f_top_cell_pan_q, f_split_cell_pan_q;
    logic [2:0]  f_top_ring_pan_q, f_split_ring_pan_q;
    logic [1:0]  f_split_text_lo_q;
    logic        f_split_qw0_q;
    logic [1:0]  f_wrap_mode_q;

    logic [10:0] svga_bytes_qw_c, svga_bytes_qw_q;

    always_comb begin
        logic [9:0]  qw8, vga_dwords;
        logic [10:0] qw24;
        logic [8:0]  top_vga_qw;
        logic        top_ma_odd, split_ma_odd, top_has_pel, split_has_pel;
        logic [10:0] svga_line_qw;

        qw8  = {1'b0, scan_cfg.h_disp[11:3]} + {9'd0, |scan_cfg.h_disp[2:0]};
        qw24 = {qw8, 1'b0} + {1'b0, qw8};
        case (scan_cfg.scan_fmt)
            ET6K_SCAN_LIN8:  svga_bytes_qw_c = {1'b0, qw8};
            ET6K_SCAN_1555,
            ET6K_SCAN_565:   svga_bytes_qw_c = {qw8, 1'b0};
            ET6K_SCAN_24:    svga_bytes_qw_c = qw24;
            default:         svga_bytes_qw_c = {qw8[8:0], 2'b00};
        endcase
        if (svga_bytes_qw_c == 11'd0) svga_bytes_qw_c = 11'd1;

        top_eff_ma_d   = scan_cfg.start_addr + {18'd0, (scan_cfg.svga_mode ? 2'd0 : scan_cfg.byte_pan)};
        top_start_qw_d = apply_vga_wrap(lat_eff_ma_q[19:1], scan_cfg.vga_wrap_mode);
        top_ma_odd     = lat_eff_ma_q[0];
        split_qw0_d    = !scan_cfg.svga_mode && !scan_cfg.ppm_en && lat_byte_pan_q[1];
        split_ma_odd   = !scan_cfg.svga_mode && !scan_cfg.ppm_en && lat_byte_pan_q[0];

        // Add +1 extra qword in SVGA mode when start_addr[0] == 1 shifts start by +4 bytes
        svga_line_qw   = svga_bytes_qw_q + {10'd0, top_ma_odd};

        top_cell_pan_d   = scan_cfg.svga_mode ? 4'd0
                           : calc_cell_pan(scan_cfg.scan_fmt, scan_cfg.dot8_mode, scan_cfg.pel_pan);
        split_cell_pan_d = scan_cfg.ppm_en ? 4'd0 : top_cell_pan_d;

        top_ring_pan_d   = calc_ring_pan_bytes(scan_cfg.scan_fmt, scan_cfg.svga_mode, top_ma_odd, scan_cfg.pel_pan);
        split_ring_pan_d = scan_cfg.svga_mode ? 3'd0
                           : calc_ring_pan_bytes(scan_cfg.scan_fmt, 1'b0, split_ma_odd,
                                                 scan_cfg.ppm_en ? 4'h8 : scan_cfg.pel_pan);

        vga_dwords     = ((scan_cfg.scan_fmt == ET6K_SCAN_VGA256) && !scan_cfg.double_horiz)
                         ? {scan_cfg.h_chars, 1'b0}
                         : {1'b0, scan_cfg.h_chars};
        top_has_pel    = (top_cell_pan_d   != 4'd0) || (top_ring_pan_d[1:0]   != 2'd0);
        split_has_pel  = (split_cell_pan_d != 4'd0) || (split_ring_pan_d[1:0] != 2'd0);
        top_vga_qw     = vga_dwords[9:1] + {7'd0, calc_extra_qw(vga_dwords[0], top_ma_odd,   top_has_pel)};
        split_vga_qw_d = vga_dwords[9:1] + {7'd0, calc_extra_qw(vga_dwords[0], split_ma_odd, split_has_pel)};

        top_line_qw_d   = ((scan_cfg.scan_fmt >= ET6K_SCAN_LIN8)) ? svga_line_qw : {2'b00, top_vga_qw};
        row_stride_qw_d = scan_cfg.pitch_units;
    end

    // Latch start_addr ONCE at VSync rising edge (so mid-VSync CR0C/CR0D edits never tear!)
    logic vs_latch_prev_q;
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            vs_latch_prev_q    <= 1'b0;
            lat_eff_ma_q       <= 20'd0;
            lat_byte_pan_q     <= 2'd0;
            lat_preset_row_q   <= 5'd0;
            f_top_start_qw_q   <= 19'd0;
            f_top_line_qw_q    <= 11'd40;
            f_row_stride_qw_q  <= 10'd40;
            f_split_vga_qw_q   <= 9'd40;
            f_top_ring_pan_q   <= 3'd0;
            f_split_ring_pan_q <= 3'd0;
            f_top_cell_pan_q   <= 4'd0;
            f_split_cell_pan_q <= 4'd0;
            f_split_text_lo_q  <= 2'd0;
            f_split_qw0_q      <= 1'b0;
            f_wrap_mode_q      <= 2'd0;
            svga_bytes_qw_q    <= 11'd40;
        end else begin
            svga_bytes_qw_q <= svga_bytes_qw_c;
            vs_latch_prev_q <= vs_cpu_meta2;
            if (vs_cpu_meta2 && !vs_latch_prev_q) begin
                lat_eff_ma_q     <= top_eff_ma_d;
                lat_byte_pan_q   <= scan_cfg.byte_pan;
                lat_preset_row_q <= scan_cfg.svga_mode ? 5'd0 : scan_cfg.preset_row_scan;
            end
            if (frst_cpu_meta2) begin
                f_top_start_qw_q   <= top_start_qw_d;
                f_top_line_qw_q    <= top_line_qw_d;
                f_row_stride_qw_q  <= row_stride_qw_d;
                f_split_vga_qw_q   <= split_vga_qw_d;
                f_top_ring_pan_q   <= top_ring_pan_d;
                f_split_ring_pan_q <= split_ring_pan_d;
                f_top_cell_pan_q   <= top_cell_pan_d;
                f_split_cell_pan_q <= split_cell_pan_d;
                f_split_text_lo_q  <= scan_cfg.ppm_en ? 2'd0 : lat_byte_pan_q;
                f_split_qw0_q      <= split_qw0_d;
                f_wrap_mode_q      <= scan_cfg.vga_wrap_mode;
            end
        end
    end

    // -------------------------------------------------------------------------
    // clk_vram (120 MHz): Burst Scanout + HBlank 64x64x2 Sprite Row Fetcher
    // -------------------------------------------------------------------------
    logic       frst_vram_meta1, frst_vram_meta2;
    logic       spr_tog_vga_q;
    logic [5:0] spr_req_row_vga_q;
    logic       spr_tog_vram_meta1, spr_tog_vram_meta2, spr_tog_vram_prev_q;

    always_ff @(posedge clk_vram) begin
        if (rst_vram) begin
            frst_vram_meta1     <= 1'b1;
            frst_vram_meta2     <= 1'b1;
            spr_tog_vram_meta1  <= 1'b0;
            spr_tog_vram_meta2  <= 1'b0;
            spr_tog_vram_prev_q <= 1'b0;
        end else begin
            frst_vram_meta1     <= frame_rst_vga_q;
            frst_vram_meta2     <= frst_vram_meta1;
            spr_tog_vram_meta1  <= spr_tog_vga_q;
            spr_tog_vram_meta2  <= spr_tog_vram_meta1;
            spr_tog_vram_prev_q <= spr_tog_vram_meta2;
        end
    end

    assign scan_fifo_rst_vram = frst_vram_meta2;

    logic        fetch_req_q;
    logic        fetch_is_spr_q;
    logic [18:0] fetch_addr_q;
    logic [3:0]  fetch_burst_q;
    logic [11:0] fetch_y_q;
    logic [4:0]  fetch_sub_y_q;
    logic        fetch_dbl_q, fetch_post_lc_q;
    logic [18:0] fetch_row_qw_q;
    logic [10:0] fetch_line_rem_q;
    logic        spr_pend_vram_q;
    logic [5:0]  spr_row_vram_q;

    // Frame-latched clk_vram copies of quasi-static geometry
    logic        vram_svga_q, vram_screen_off_q, vram_dbl_scan_q;
    logic        vram_cga_ma13_q, vram_herc_ma14_q, vram_byte_mode_q;
    logic [1:0]  vram_wrap_mode_q;
    logic [4:0]  vram_char_max_q;
    logic [11:0] vram_v_disp_q, vram_lc_q;
    logic [10:0] vram_top_line_qw_q;
    logic [8:0]  vram_split_qw_q;
    logic        vram_split_qw0_q;
    logic [9:0]  vram_stride_qw_q;
    logic [11:0] vram_spr_base_q;

    logic [8:0]  fifo_cap_vram, fifo_free_vram;
    logic        at_wrap_edge;
    logic [3:0]  next_burst;

    // Leave 16-qword burst-inflight headroom below physical 256-entry M10K FIFO
    assign fifo_cap_vram  = vram_svga_q ? 9'd240 : 9'd128;
    assign fifo_free_vram = (scan_fifo_used_vram >= fifo_cap_vram)
                            ? 9'd0 : (fifo_cap_vram - scan_fifo_used_vram);
    assign at_wrap_edge   = vram_wrap_mode_q[0] && (&fetch_addr_q[12:3]) &&
                            (vram_wrap_mode_q[1] || (&fetch_addr_q[14:13]));

    always_comb begin
        if (at_wrap_edge) begin
            next_burst = ((fetch_line_rem_q != 11'd0) && (fifo_free_vram != 9'd0)) ? 4'd1 : 4'd0;
        end else if ((fetch_line_rem_q >= 11'd8) && (fifo_free_vram >= 9'd8)) begin
            next_burst = 4'd8;
        end else if ((fetch_line_rem_q[10:3] == 8'd0) && (fetch_line_rem_q[2:0] != 3'd0) &&
                     (fifo_free_vram >= {6'd0, fetch_line_rem_q[2:0]})) begin
            next_burst = {1'b0, fetch_line_rem_q[2:0]};
        end else begin
            next_burst = 4'd0;
        end
    end

    logic [18:0] eff_scan_qw_addr;
    always_comb begin
        eff_scan_qw_addr = fetch_addr_q;
        if (vram_cga_ma13_q) begin
            if (vram_byte_mode_q) eff_scan_qw_addr[12] = fetch_sub_y_q[0];
            else                  eff_scan_qw_addr[11] = fetch_sub_y_q[0];
        end
        if (vram_herc_ma14_q) begin
            if (vram_byte_mode_q) eff_scan_qw_addr[13] = fetch_sub_y_q[1];
            else                  eff_scan_qw_addr[12] = fetch_sub_y_q[1];
        end
    end

    assign scan_req_valid   = fetch_req_q && (!frst_vram_meta2 || fetch_is_spr_q);
    assign scan_req_is_spr  = fetch_is_spr_q;
    assign scan_req_qw_addr = fetch_is_spr_q ? {vram_spr_base_q, spr_row_vram_q, 1'b0} : eff_scan_qw_addr;
    assign scan_req_len_qw  = fetch_burst_q;

    always_ff @(posedge clk_vram) begin
        if (rst_vram) begin
            fetch_req_q        <= 1'b0;
            fetch_is_spr_q     <= 1'b0;
            fetch_addr_q       <= 19'd0;
            fetch_burst_q      <= 4'd0;
            fetch_y_q          <= 12'd0;
            fetch_sub_y_q      <= 5'd0;
            fetch_dbl_q        <= 1'b0;
            fetch_post_lc_q    <= 1'b0;
            fetch_row_qw_q     <= 19'd0;
            fetch_line_rem_q   <= 11'd0;
            spr_pend_vram_q    <= 1'b0;
            spr_row_vram_q     <= 6'd0;
            vram_svga_q        <= 1'b0;
            vram_screen_off_q  <= 1'b1;
            vram_dbl_scan_q    <= 1'b0;
            vram_cga_ma13_q    <= 1'b0;
            vram_herc_ma14_q   <= 1'b0;
            vram_byte_mode_q   <= 1'b0;
            vram_wrap_mode_q   <= 2'd0;
            vram_char_max_q    <= 5'd0;
            vram_v_disp_q      <= 12'd480;
            vram_lc_q          <= 12'h7FF;
            vram_top_line_qw_q <= 11'd40;
            vram_split_qw_q    <= 9'd40;
            vram_split_qw0_q   <= 1'b0;
            vram_stride_qw_q   <= 10'd40;
            vram_spr_base_q    <= 12'd0;
        end else begin
            if (spr_tog_vram_meta2 ^ spr_tog_vram_prev_q) begin
                spr_pend_vram_q <= 1'b1;
                spr_row_vram_q  <= spr_req_row_vga_q;
                vram_spr_base_q <= scan_cfg.spr_base_1kb;
            end

            if (frst_vram_meta2) begin
                if (fetch_req_q && fetch_is_spr_q) begin
                    if (scan_req_ready) fetch_req_q <= 1'b0;
                end else if (spr_pend_vram_q) begin
                    spr_pend_vram_q <= 1'b0;
                    fetch_req_q     <= 1'b1;
                    fetch_is_spr_q  <= 1'b1;
                    fetch_burst_q   <= 4'd2;
                end else begin
                    fetch_req_q <= 1'b0;
                end

                vram_svga_q        <= scan_cfg.svga_mode;
                vram_screen_off_q  <= scan_cfg.screen_off;
                vram_dbl_scan_q    <= scan_cfg.double_scan;
                vram_cga_ma13_q    <= scan_cfg.cga_row_ma13;
                vram_herc_ma14_q   <= scan_cfg.herc_row_ma14;
                vram_byte_mode_q   <= scan_cfg.byte_addr_mode;
                vram_wrap_mode_q   <= f_wrap_mode_q;
                vram_char_max_q    <= scan_cfg.char_max_scan;
                vram_v_disp_q      <= scan_cfg.v_disp;
                vram_lc_q          <= scan_cfg.line_compare;
                vram_top_line_qw_q <= f_top_line_qw_q;
                vram_split_qw_q    <= f_split_vga_qw_q;
                vram_split_qw0_q   <= f_split_qw0_q;
                vram_stride_qw_q   <= f_row_stride_qw_q;
                vram_spr_base_q    <= scan_cfg.spr_base_1kb;

                fetch_y_q          <= 12'd0;
                fetch_sub_y_q      <= lat_preset_row_q;
                fetch_dbl_q        <= 1'b0;
                fetch_post_lc_q    <= 1'b0;
                fetch_row_qw_q     <= f_top_start_qw_q;
                fetch_addr_q       <= f_top_start_qw_q;
                fetch_line_rem_q   <= f_top_line_qw_q;
            end else begin
                // Dynamic mid-frame *Second Reality* LineCompare update support
                vram_lc_q <= scan_cfg.line_compare;

                if (fetch_req_q) begin
                    if (scan_req_ready) begin
                        fetch_req_q <= 1'b0;
                        if (!fetch_is_spr_q) begin
                            if (fetch_line_rem_q <= {7'd0, fetch_burst_q}) begin
                                logic [18:0] stepped_row, nxt_row;
                                logic        hit_lc, adv_row;
                                stepped_row      = apply_vga_wrap(fetch_row_qw_q + {9'd0, vram_stride_qw_q}, vram_wrap_mode_q);
                                hit_lc           = !vram_svga_q && (fetch_y_q == vram_lc_q);
                                adv_row          = (!vram_dbl_scan_q || fetch_dbl_q) &&
                                                   (fetch_sub_y_q >= vram_char_max_q);
                                fetch_y_q        <= fetch_y_q + 12'd1;
                                fetch_line_rem_q <= (fetch_post_lc_q || hit_lc) ? {2'b00, vram_split_qw_q} : vram_top_line_qw_q;
                                nxt_row          = hit_lc  ? {18'd0, vram_split_qw0_q} :
                                                   adv_row ? stepped_row : fetch_row_qw_q;
                                if (hit_lc) begin
                                    fetch_post_lc_q <= 1'b1;
                                    fetch_sub_y_q   <= 5'd0;
                                    fetch_dbl_q     <= 1'b0;
                                end else begin
                                    if (vram_dbl_scan_q && !fetch_dbl_q) begin
                                        fetch_dbl_q <= 1'b1;
                                    end else begin
                                        fetch_dbl_q   <= 1'b0;
                                        fetch_sub_y_q <= (fetch_sub_y_q >= vram_char_max_q) ? 5'd0 : (fetch_sub_y_q + 5'd1);
                                    end
                                end
                                fetch_row_qw_q <= nxt_row;
                                fetch_addr_q   <= nxt_row;
                            end else begin
                                fetch_line_rem_q <= fetch_line_rem_q - {7'd0, fetch_burst_q};
                                fetch_addr_q     <= apply_vga_wrap(fetch_addr_q + {15'd0, fetch_burst_q}, vram_wrap_mode_q);
                            end
                        end
                    end
                end else if (spr_pend_vram_q) begin
                    spr_pend_vram_q <= 1'b0;
                    fetch_req_q     <= 1'b1;
                    fetch_is_spr_q  <= 1'b1;
                    fetch_burst_q   <= 4'd2;
                end else if (!vram_screen_off_q && (fetch_y_q < vram_v_disp_q) && (next_burst != 4'd0)) begin
                    fetch_req_q    <= 1'b1;
                    fetch_is_spr_q <= 1'b0;
                    fetch_burst_q  <= next_burst;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // clk_vga (108 MHz): 10-Bit Fractional Pixel Clock NCO & EGA MLAB Palette
    // -------------------------------------------------------------------------
    logic [9:0]  nco_acc_q;
    logic        ce_pix_s0;
    logic        ce_pix_s1_q, ce_pix_s2_q;

    logic [11:0] hcnt_q, vcnt_q;
    logic [5:0]  frame_cnt_q;
    logic [3:0]  char_px_q;
    logic [4:0]  text_sub_y_q;
    logic        text_dbl_q, vga_post_lc_q;
    logic [15:0] text_cell_idx_q;
    logic [15:0] text_row_base_q;
    logic        text_cur_y_ok_q;
    logic        text_cur_cell_eq_q;
    logic        spr_line_hit_vga_q;
    logic        spr_eval_pend_q;
    logic [11:0] spr_eval_y_q;
    logic [12:0] spr_eff_x0_q;
    logic [11:0] spr_min_x_q;

    (* ramstyle = "MLAB, no_rw_check" *) logic [5:0] ega_pal_ram [0:15];
    logic       pal_init_done_q;
    logic [3:0] pal_init_idx_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            pal_init_done_q <= 1'b0;
            pal_init_idx_q  <= 4'd0;
        end else if (!pal_init_done_q) begin
            if (pal_init_idx_q == 4'd15) pal_init_done_q <= 1'b1;
            else pal_init_idx_q <= pal_init_idx_q + 4'd1;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (!pal_init_done_q) begin
            ega_pal_ram[pal_init_idx_q] <= {2'b00, pal_init_idx_q};
        end else if (ega_pal_wr) begin
            ega_pal_ram[ega_pal_addr] <= ega_pal_data;
        end
    end

    always_ff @(posedge clk_vga) begin
        if (rst_vga) begin
            nco_acc_q   <= 10'd0;
            ce_pix_s0   <= 1'b0;
            ce_pix_s1_q <= 1'b0;
            ce_pix_s2_q <= 1'b0;
        end else begin
            if (scan_cfg.pix_clk_full) begin
                nco_acc_q <= 10'd0;
                ce_pix_s0 <= 1'b1;
            end else begin
                logic [10:0] sum;
                sum       = {1'b0, nco_acc_q} + {1'b0, scan_cfg.pix_clk_step};
                nco_acc_q <= sum[9:0];
                ce_pix_s0 <= sum[10];
            end
            ce_pix_s1_q <= ce_pix_s0;
            ce_pix_s2_q <= ce_pix_s1_q;
        end
    end

    // -------------------------------------------------------------------------
    // clk_vga: 4-Bank Byte-Interleaved 16-Byte Ring Unpacker
    // -------------------------------------------------------------------------
    logic [7:0]  rbank0_q [0:3];
    logic [7:0]  rbank1_q [0:3];
    logic [7:0]  rbank2_q [0:3];
    logic [7:0]  rbank3_q [0:3];
    logic        ring_wr_half_q;
    logic [3:0]  ring_rd_ptr_q;
    logic [4:0]  ring_used_q;
    logic [2:0]  line_pan_rem_q;
    logic        line_first_qw_q;
    logic [10:0] line_qw_left_q;
    logic        line_preload_q;
    logic        rd_inflight_q;
    logic        vga_prefetch_win_q;

    logic [7:0]  text_next_ch_q, text_next_attr_q;
    logic [7:0]  text_cur_ch_q,  text_cur_attr_q, text_cur_glyph_q;
    logic [31:0] pln_cur_dw_q;

    assign vga_font_addr = {text_next_ch_q, text_sub_y_q[3:0]};

    logic [31:0] ring_pix32;
    always_comb begin
        logic [1:0] phi, plo, i0, i1, i2, i3;
        logic [7:0] b0, b1, b2, b3;
        phi = ring_rd_ptr_q[3:2];
        plo = ring_rd_ptr_q[1:0];
        i0  = phi + ((plo > 2'd0) ? 2'd1 : 2'd0);
        i1  = phi + ((plo > 2'd1) ? 2'd1 : 2'd0);
        i2  = phi + ((plo > 2'd2) ? 2'd1 : 2'd0);
        i3  = phi;
        b0  = rbank0_q[i0];
        b1  = rbank1_q[i1];
        b2  = rbank2_q[i2];
        b3  = rbank3_q[i3];
        case (plo)
            2'd0: ring_pix32 = {b3, b2, b1, b0};
            2'd1: ring_pix32 = {b0, b3, b2, b1};
            2'd2: ring_pix32 = {b1, b0, b3, b2};
            2'd3: ring_pix32 = {b2, b1, b0, b3};
        endcase
    end

    logic        active_de, h_at_disp, h_in_disp, v_in_disp, v_is_last, v_eq_lc;
    logic        next_v_active_q;
    logic [11:0] h_rem, v_next;
    logic [12:0] h_disp_rem, v_rem;
    logic        pre_line_t8, pre_line_t3, pre_line_t1;
    logic [3:0]  char_last_px;
    logic [2:0]  consume_bytes;
    logic        want_fifo_rd;

    assign h_rem        = scan_cfg.h_total - hcnt_q;
    assign h_disp_rem   = {1'b0, scan_cfg.h_disp} - {1'b0, hcnt_q};
    assign v_rem        = {1'b0, scan_cfg.v_total} - {1'b0, vcnt_q};
    assign v_next       = vcnt_q + 12'd1;
    assign h_at_disp    = (h_disp_rem == 13'd0);
    assign h_in_disp    = !h_disp_rem[12] && !h_at_disp;
    assign v_in_disp    = (vcnt_q < scan_cfg.v_disp);
    assign v_is_last    = v_rem[12] || (v_rem[11:1] == 11'd0);
    assign v_eq_lc      = (vcnt_q == scan_cfg.line_compare);
    assign active_de    = h_in_disp && v_in_disp;
    assign char_last_px = scan_cfg.dot8_mode ? 4'd7 : 4'd8;
    assign pre_line_t8  = next_v_active_q && (h_rem == 12'd10);
    assign pre_line_t3  = next_v_active_q && (h_rem == 12'd4);
    assign pre_line_t1  = next_v_active_q && (h_rem == 12'd2);

    always_comb begin
        consume_bytes = 3'd0;
        if (ce_pix_s0 && !frame_rst_vga_q) begin
            case (scan_cfg.scan_fmt)
                ET6K_SCAN_TEXT: begin
                    if (pre_line_t3 || pre_line_t1 ||
                        (active_de && (char_px_q == char_last_px) &&
                         ((h_disp_rem[11:4] != 8'd0) ||
                          (h_disp_rem[3:0] > (scan_cfg.dot8_mode ? 4'd9 : 4'd10))))) begin
                        consume_bytes = 3'd4;
                    end
                end
                ET6K_SCAN_PLANAR: begin
                    if (pre_line_t1 || (active_de && (char_px_q[2:0] == 3'd7) &&
                                        (h_disp_rem[11:1] != 11'd0))) begin
                        consume_bytes = 3'd4;
                    end
                end
                ET6K_SCAN_VGA256: begin
                    if (active_de && (!scan_cfg.double_horiz || hcnt_q[0])) begin
                        consume_bytes = 3'd1;
                    end
                end
                ET6K_SCAN_LIN8: begin
                    if (active_de) consume_bytes = 3'd1;
                end
                ET6K_SCAN_1555, ET6K_SCAN_565: begin
                    if (active_de) consume_bytes = 3'd2;
                end
                ET6K_SCAN_24: begin
                    if (active_de) consume_bytes = 3'd3;
                end
                default: begin // ET6K_SCAN_32
                    if (active_de) consume_bytes = 3'd4;
                end
            endcase
        end
    end

    assign want_fifo_rd      = line_preload_q && !frame_rst_vga_q && !rd_inflight_q &&
                               (line_qw_left_q != 11'd0) && (ring_used_q <= 5'd8) &&
                               scan_fifo_not_empty;
    assign scan_fifo_rd_en   = want_fifo_rd;
    assign scan_fifo_rst_vga = frame_rst_vga_q;

    // -------------------------------------------------------------------------
    // Stage 0 -> Stage 1 -> Stage 2 Video Pipeline + 64x64x2 Sprite Compositor
    // -------------------------------------------------------------------------
    logic       s0_de_q, s0_blank_q, s0_hs_q, s0_vs_q;
    logic       s0_use_lut_q;
    logic [7:0] s0_lut_r_q, s0_lut_g_q, s0_lut_b_q;
    logic       s0_spr_x_ge_q;
    logic [6:0] s0_spr_dx_hi_q;
    logic [5:0] s0_spr_px_q;

    logic       s1_de_q, s1_blank_q, s1_hs_q, s1_vs_q;
    logic       s1_use_lut_q;
    logic [7:0] s1_tc_r_q, s1_tc_g_q, s1_tc_b_q;
    logic       s1_spr_hit_q;
    logic [1:0] s1_spr_code_q;

    assign vga_lut_r_addr = s0_lut_r_q;
    assign vga_lut_g_addr = s0_lut_g_q;
    assign vga_lut_b_addr = s0_lut_b_q;

    function automatic logic [7:0] exp5to8(input logic [4:0] v);
        return {v, v[4:2]};
    endfunction

    function automatic logic [7:0] exp6to8(input logic [5:0] v);
        return {v, v[5:4]};
    endfunction

    logic       s0_use_lut_d;
    logic [7:0] s0_lut_r_d, s0_lut_g_d, s0_lut_b_d;
    logic       s0_spr_x_ge_d;
    logic [6:0] s0_spr_dx_hi_d;
    logic [5:0] s0_spr_px_d;

    always_comb begin
        logic [7:0]  idx8, ega_idx8;
        logic [15:0] pix16;
        logic [12:0] spr_cx_full;
        logic        fg_bit, cur_on, blink_hide;
        logic [3:0]  fg_col, bg_col, c4, c4_text, c4_pln, c4_raw;
        logic [2:0]  bidx, cga_pair_sh;
        logic [7:0]  p0, p1, p2, p3;

        pix16 = ring_pix32[15:0];
        if (char_px_q == 4'd8) begin
            fg_bit = (scan_cfg.line_gfx_en && (text_cur_ch_q >= 8'hC0) && (text_cur_ch_q <= 8'hDF))
                     ? text_cur_glyph_q[0] : 1'b0;
        end else begin
            fg_bit = text_cur_glyph_q[3'd7 - char_px_q[2:0]];
        end
        blink_hide = scan_cfg.blink_en && text_cur_attr_q[7] && frame_cnt_q[4];
        if (blink_hide) fg_bit = 1'b0;
        cur_on  = text_cur_y_ok_q && text_cur_cell_eq_q;
        fg_col  = text_cur_attr_q[3:0];
        bg_col  = scan_cfg.blink_en ? {1'b0, text_cur_attr_q[6:4]} : text_cur_attr_q[7:4];
        c4_text = (cur_on || fg_bit) ? fg_col : bg_col;

        bidx = 3'd7 - char_px_q[2:0];
        p0   = pln_cur_dw_q[7:0];
        p1   = pln_cur_dw_q[15:8];
        p2   = pln_cur_dw_q[23:16];
        p3   = pln_cur_dw_q[31:24];
        cga_pair_sh = {2'd3 - char_px_q[1:0], 1'b0};
        if (scan_cfg.cga_shift2) begin
            c4_raw = {2'b00, char_px_q[2] ? p1[cga_pair_sh +: 2] : p0[cga_pair_sh +: 2]};
        end else begin
            c4_raw = {p3[bidx], p2[bidx], p1[bidx], p0[bidx]};
        end
        c4_pln = c4_raw & scan_cfg.plane_enable;

        c4 = (scan_cfg.scan_fmt == ET6K_SCAN_TEXT) ? c4_text : c4_pln;
        begin
            logic [5:0] ep;
            ep       = ega_pal_ram[c4];
            ega_idx8 = {scan_cfg.color_sel[3:2],
                        scan_cfg.pal_p54s ? scan_cfg.color_sel[1:0] : ep[5:4],
                        ep[3:0]};
        end
        idx8 = (((scan_cfg.scan_fmt == ET6K_SCAN_TEXT) || (scan_cfg.scan_fmt == ET6K_SCAN_PLANAR))
                ? ega_idx8 : ring_pix32[7:0]) & scan_cfg.pix_mask;

        s0_use_lut_d = 1'b1;
        s0_lut_r_d   = idx8;
        s0_lut_g_d   = idx8;
        s0_lut_b_d   = idx8;

        case (scan_cfg.scan_fmt)
            ET6K_SCAN_TEXT, ET6K_SCAN_PLANAR, ET6K_SCAN_VGA256, ET6K_SCAN_LIN8: ;
            ET6K_SCAN_1555: begin
                s0_use_lut_d = 1'b0;
                s0_lut_r_d   = exp5to8(pix16[14:10]);
                s0_lut_g_d   = exp5to8(pix16[9:5]);
                s0_lut_b_d   = exp5to8(pix16[4:0]);
            end
            ET6K_SCAN_565: begin
                s0_use_lut_d = 1'b0;
                s0_lut_r_d   = exp5to8(pix16[15:11]);
                s0_lut_g_d   = exp6to8(pix16[10:5]);
                s0_lut_b_d   = exp5to8(pix16[4:0]);
            end
            default: begin // ET6K_SCAN_24, ET6K_SCAN_32 (Little-Endian B, G, R)
                s0_use_lut_d = 1'b0;
                s0_lut_r_d   = ring_pix32[23:16];
                s0_lut_g_d   = ring_pix32[15:8];
                s0_lut_b_d   = ring_pix32[7:0];
            end
        endcase

        // Single 13-bit subtractor in Stage 0; hit reduction & 64:1 mux happen in Stage 1!
        spr_cx_full    = {1'b0, hcnt_q} - spr_eff_x0_q;
        s0_spr_x_ge_d  = (hcnt_q >= spr_min_x_q);
        s0_spr_dx_hi_d = spr_cx_full[12:6];
        s0_spr_px_d    = spr_cx_full[5:0];
    end

    // -------------------------------------------------------------------------
    // clk_vga Main Pipeline Sequential Block
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_vga) begin
        if (rst_vga) begin
            hcnt_q             <= 12'd0;
            vcnt_q             <= 12'd0;
            next_v_active_q    <= 1'b1;
            frame_cnt_q        <= 6'd0;
            char_px_q          <= 4'd0;
            text_sub_y_q       <= 5'd0;
            text_dbl_q         <= 1'b0;
            vga_post_lc_q      <= 1'b0;
            text_cell_idx_q    <= 16'd0;
            text_row_base_q    <= 16'd0;
            text_cur_y_ok_q    <= 1'b0;
            text_cur_cell_eq_q <= 1'b0;
            frame_rst_vga_q    <= 1'b0;
            vga_prefetch_win_q <= 1'b0;
            ring_wr_half_q     <= 1'b0;
            ring_rd_ptr_q      <= 4'd0;
            ring_used_q        <= 5'd0;
            line_pan_rem_q     <= 3'd0;
            line_first_qw_q    <= 1'b0;
            line_qw_left_q     <= 11'd0;
            line_preload_q     <= 1'b0;
            rd_inflight_q      <= 1'b0;

            spr_tog_vga_q      <= 1'b0;
            spr_req_row_vga_q  <= 6'd0;
            spr_line_hit_vga_q <= 1'b0;
            spr_eval_pend_q    <= 1'b0;
            spr_eval_y_q       <= 12'd0;
            spr_eff_x0_q       <= 13'd0;
            spr_min_x_q        <= 12'd0;

            s0_de_q            <= 1'b0;
            s0_blank_q         <= 1'b1;
            s0_hs_q            <= 1'b1;
            s0_vs_q            <= 1'b1;
            s0_use_lut_q       <= 1'b1;
            s0_lut_r_q         <= 8'd0;
            s0_lut_g_q         <= 8'd0;
            s0_lut_b_q         <= 8'd0;
            s0_spr_x_ge_q      <= 1'b0;
            s0_spr_dx_hi_q     <= 7'd0;
            s0_spr_px_q        <= 6'd0;

            s1_de_q            <= 1'b0;
            s1_blank_q         <= 1'b1;
            s1_hs_q            <= 1'b1;
            s1_vs_q            <= 1'b1;
            s1_use_lut_q       <= 1'b1;
            s1_tc_r_q          <= 8'd0;
            s1_tc_g_q          <= 8'd0;
            s1_tc_b_q          <= 8'd0;
            s1_spr_hit_q       <= 1'b0;
            s1_spr_code_q      <= 2'b10;

            vga_hs             <= 1'b1;
            vga_vs             <= 1'b1;
            vga_de             <= 1'b0;
            vga_r              <= 8'd0;
            vga_g              <= 8'd0;
            vga_b              <= 8'd0;
            ce_pixel           <= 1'b0;

            vga_de_int_q       <= 1'b0;
            vga_vs_int_q       <= 1'b0;
            vga_vline_int_q    <= 1'b0;
            vcnt_gray_vga_q    <= 12'd0;
        end else begin
            next_v_active_q    <= v_is_last || (v_next < scan_cfg.v_disp);
            vga_prefetch_win_q <= v_rem[12] || (v_rem[11:2] == 10'd0);
            text_cur_y_ok_q    <= !scan_cfg.text_cur_dis && !frame_cnt_q[4] &&
                                  (text_sub_y_q >= scan_cfg.text_cur_start) &&
                                  (text_sub_y_q <= scan_cfg.text_cur_end);

            // 16-byte ping-pong ring buffer update on every clk_vga cycle
            if (frame_rst_vga_q) begin
                ring_wr_half_q  <= 1'b0;
                ring_rd_ptr_q   <= 4'd0;
                ring_used_q     <= 5'd0;
                line_pan_rem_q  <= 3'd0;
                line_first_qw_q <= 1'b0;
                line_qw_left_q  <= 11'd0;
                line_preload_q  <= 1'b0;
                rd_inflight_q   <= 1'b0;
            end else begin
                logic [4:0] add_bytes;
                add_bytes = line_first_qw_q ? (5'd8 - {2'd0, line_pan_rem_q}) : 5'd8;
                if (rd_inflight_q) begin
                    if (!ring_wr_half_q) begin
                        rbank0_q[0] <= scan_fifo_rdata[7:0];   rbank1_q[0] <= scan_fifo_rdata[15:8];
                        rbank2_q[0] <= scan_fifo_rdata[23:16]; rbank3_q[0] <= scan_fifo_rdata[31:24];
                        rbank0_q[1] <= scan_fifo_rdata[39:32]; rbank1_q[1] <= scan_fifo_rdata[47:40];
                        rbank2_q[1] <= scan_fifo_rdata[55:48]; rbank3_q[1] <= scan_fifo_rdata[63:56];
                    end else begin
                        rbank0_q[2] <= scan_fifo_rdata[7:0];   rbank1_q[2] <= scan_fifo_rdata[15:8];
                        rbank2_q[2] <= scan_fifo_rdata[23:16]; rbank3_q[2] <= scan_fifo_rdata[31:24];
                        rbank0_q[3] <= scan_fifo_rdata[39:32]; rbank1_q[3] <= scan_fifo_rdata[47:40];
                        rbank2_q[3] <= scan_fifo_rdata[55:48]; rbank3_q[3] <= scan_fifo_rdata[63:56];
                    end
                    ring_wr_half_q  <= ~ring_wr_half_q;
                    line_first_qw_q <= 1'b0;
                end
                ring_rd_ptr_q <= ring_rd_ptr_q + {1'b0, consume_bytes};
                ring_used_q   <= ring_used_q + (rd_inflight_q ? add_bytes : 5'd0) - {2'd0, consume_bytes};

                if (want_fifo_rd) begin
                    rd_inflight_q  <= 1'b1;
                    line_qw_left_q <= line_qw_left_q - 11'd1;
                end else begin
                    rd_inflight_q  <= 1'b0;
                end
            end

            // Stage 0: CRTC counters & pixel unpack on ce_pix_s0
            if (ce_pix_s0) begin
                logic       hs_raw, vs_raw;
                logic [2:0] cur_ring_pan;
                logic [3:0] cur_cell_pan;

                hs_raw       = !scan_cfg.dpms_hs_off &&
                               (hcnt_q >= scan_cfg.h_sync_start) && (hcnt_q < scan_cfg.h_sync_end);
                vs_raw       = !scan_cfg.dpms_vs_off &&
                               (vcnt_q >= scan_cfg.v_sync_start) && (vcnt_q < scan_cfg.v_sync_end);
                cur_ring_pan = vga_post_lc_q ? f_split_ring_pan_q : f_top_ring_pan_q;
                cur_cell_pan = vga_post_lc_q ? f_split_cell_pan_q : f_top_cell_pan_q;

                s0_de_q        <= active_de;
                s0_blank_q     <= scan_cfg.screen_off;
                s0_hs_q        <= scan_cfg.hsync_pol ? ~hs_raw : hs_raw;
                s0_vs_q        <= scan_cfg.vsync_pol ? ~vs_raw : vs_raw;
                s0_use_lut_q   <= s0_use_lut_d;
                s0_lut_r_q     <= s0_lut_r_d;
                s0_lut_g_q     <= s0_lut_g_d;
                s0_lut_b_q     <= s0_lut_b_d;
                s0_spr_x_ge_q  <= s0_spr_x_ge_d;
                s0_spr_dx_hi_q <= s0_spr_dx_hi_d;
                s0_spr_px_q    <= s0_spr_px_d;

                vga_de_int_q    <= active_de;
                vga_vs_int_q    <= vs_raw;
                vga_vline_int_q <= v_eq_lc;
                vcnt_gray_vga_q <= bin2gray12(vcnt_q);

                if (scan_cfg.scan_fmt == ET6K_SCAN_TEXT) begin
                    if (pre_line_t3) begin
                        text_next_ch_q   <= ring_pix32[7:0];
                        text_next_attr_q <= ring_pix32[15:8];
                    end else if (pre_line_t1) begin
                        text_cur_ch_q      <= text_next_ch_q;
                        text_cur_attr_q    <= text_next_attr_q;
                        text_cur_glyph_q   <= vga_font_data;
                        text_next_ch_q     <= ring_pix32[7:0];
                        text_next_attr_q   <= ring_pix32[15:8];
                        char_px_q          <= cur_cell_pan;
                        text_cell_idx_q    <= text_row_base_q;
                        text_cur_cell_eq_q <= (text_row_base_q == scan_cfg.text_cur_pos);
                    end else if (active_de) begin
                        if (char_px_q == char_last_px) begin
                            char_px_q          <= 4'd0;
                            text_cell_idx_q    <= text_cell_idx_q + 16'd1;
                            text_cur_cell_eq_q <= ((text_cell_idx_q + 16'd1) == scan_cfg.text_cur_pos);
                            text_cur_ch_q      <= text_next_ch_q;
                            text_cur_attr_q    <= text_next_attr_q;
                            text_cur_glyph_q   <= vga_font_data;
                            text_next_ch_q     <= ring_pix32[7:0];
                            text_next_attr_q   <= ring_pix32[15:8];
                        end else begin
                            char_px_q <= char_px_q + 4'd1;
                        end
                    end
                end

                if (scan_cfg.scan_fmt == ET6K_SCAN_PLANAR) begin
                    if (pre_line_t1) begin
                        pln_cur_dw_q <= ring_pix32;
                        char_px_q    <= cur_cell_pan;
                    end else if (active_de) begin
                        if (char_px_q[2:0] == 3'd7) begin
                            pln_cur_dw_q <= ring_pix32;
                            char_px_q    <= 4'd0;
                        end else begin
                            char_px_q <= {1'b0, char_px_q[2:0] + 3'd1};
                        end
                    end
                end

                // Evaluate next-line sprite row 1 clk_vga cycle into HBlank (decoupled from h_disp_rem!)
                if (spr_eval_pend_q) begin
                    logic [11:0] spr_dy_raw, spr_cy_full;
                    spr_eval_pend_q <= 1'b0;
                    spr_dy_raw      = spr_eval_y_q - scan_cfg.spr_y;
                    spr_cy_full     = (scan_cfg.double_scan ? {1'b0, spr_dy_raw[11:1]} : spr_dy_raw) +
                                      {6'd0, scan_cfg.spr_y_preset};
                    if (scan_cfg.spr_en && !scan_cfg.screen_off &&
                        (spr_eval_y_q < scan_cfg.v_disp) &&
                        (spr_eval_y_q >= scan_cfg.spr_y) &&
                        (spr_cy_full[11:6] == 6'd0)) begin
                        spr_line_hit_vga_q <= 1'b1;
                        spr_req_row_vga_q  <= spr_cy_full[5:0];
                        spr_tog_vga_q      <= ~spr_tog_vga_q;
                    end else begin
                        spr_line_hit_vga_q <= 1'b0;
                    end
                end

                // End of active display on scanline: flush ring & arm HBlank sprite row eval
                if (h_at_disp) begin
                    ring_wr_half_q  <= 1'b0;
                    ring_rd_ptr_q   <= 4'd0;
                    ring_used_q     <= 5'd0;
                    line_first_qw_q <= 1'b0;
                    line_preload_q  <= 1'b0;
                    rd_inflight_q   <= 1'b0;

                    spr_eval_pend_q <= 1'b1;
                    spr_eval_y_q    <= v_is_last ? 12'd0 : v_next;
                    spr_min_x_q     <= scan_cfg.spr_x;
                    spr_eff_x0_q    <= {1'b0, scan_cfg.spr_x} - {7'd0, scan_cfg.spr_x_preset};

                    if (v_is_last) begin
                        vga_post_lc_q   <= 1'b0;
                        text_sub_y_q    <= lat_preset_row_q;
                        text_dbl_q      <= 1'b0;
                        text_row_base_q <= lat_eff_ma_q[15:0];
                    end else if (v_in_disp) begin
                        if (!scan_cfg.svga_mode && v_eq_lc) begin
                            vga_post_lc_q   <= 1'b1;
                            text_sub_y_q    <= 5'd0;
                            text_dbl_q      <= 1'b0;
                            text_row_base_q <= {14'd0, f_split_text_lo_q};
                        end else if (scan_cfg.double_scan && !text_dbl_q) begin
                            text_dbl_q <= 1'b1;
                        end else begin
                            text_dbl_q <= 1'b0;
                            if (text_sub_y_q >= scan_cfg.char_max_scan) begin
                                text_sub_y_q    <= 5'd0;
                                text_row_base_q <= text_row_base_q + {5'd0, scan_cfg.pitch_units, 1'b0};
                            end else begin
                                text_sub_y_q <= text_sub_y_q + 5'd1;
                            end
                        end
                    end
                end

                if (pre_line_t8) begin
                    ring_wr_half_q  <= 1'b0;
                    ring_rd_ptr_q   <= {1'b0, cur_ring_pan};
                    ring_used_q     <= 5'd0;
                    line_pan_rem_q  <= cur_ring_pan;
                    line_first_qw_q <= 1'b1;
                    line_qw_left_q  <= vga_post_lc_q ? {2'b00, f_split_vga_qw_q} : f_top_line_qw_q;
                    line_preload_q  <= 1'b1;
                end

                if ((h_rem <= 12'd1) && v_is_last) begin
                    frame_rst_vga_q <= 1'b0;
                end else if (vs_raw) begin
                    frame_rst_vga_q <= 1'b1;
                end else if (scan_cfg.svga_mode || vga_prefetch_win_q) begin
                    frame_rst_vga_q <= 1'b0;
                end

                if (h_rem <= 12'd1) begin
                    hcnt_q <= 12'd0;
                    if (v_is_last) begin
                        vcnt_q      <= 12'd0;
                        frame_cnt_q <= frame_cnt_q + 6'd1;
                    end else begin
                        vcnt_q <= v_next;
                    end
                end else begin
                    hcnt_q <= hcnt_q + 12'd1;
                end
            end

            // Stage 1: Capture Stage 0 metadata alongside M10K LUT outputs & 64:1 sprite code mux
            if (ce_pix_s1_q) begin
                s1_de_q       <= s0_de_q;
                s1_blank_q    <= s0_blank_q;
                s1_hs_q       <= s0_hs_q;
                s1_vs_q       <= s0_vs_q;
                s1_use_lut_q  <= s0_use_lut_q;
                s1_tc_r_q     <= s0_lut_r_q;
                s1_tc_g_q     <= s0_lut_g_q;
                s1_tc_b_q     <= s0_lut_b_q;
                s1_spr_hit_q  <= s0_de_q && spr_line_hit_vga_q && s0_spr_x_ge_q && (s0_spr_dx_hi_q == 7'd0);
                s1_spr_code_q <= spr_line_data[{s0_spr_px_q, 1'b0} +: 2];
            end

            // Stage 2: Final RGB mux + ET6000 64x64x2 Hardware Sprite Overlay
            //   2'b00 = Color 0, 2'b01 = Color 1, 2'b10 = Transparent, 2'b11 = XOR Invert
            ce_pixel <= ce_pix_s2_q;
            if (ce_pix_s2_q) begin
                logic [23:0] base_rgb, final_rgb;

                base_rgb = s1_use_lut_q ? {vga_lut_r_data, vga_lut_g_data, vga_lut_b_data}
                                        : {s1_tc_r_q, s1_tc_g_q, s1_tc_b_q};

                if (!s1_spr_hit_q || (s1_spr_code_q == 2'b10)) begin
                    final_rgb = base_rgb;
                end else if (s1_spr_code_q == 2'b00) begin
                    final_rgb = scan_cfg.spr_col0_rgb;
                end else if (s1_spr_code_q == 2'b01) begin
                    final_rgb = scan_cfg.spr_col1_rgb;
                end else begin
                    final_rgb = ~base_rgb;
                end

                vga_de <= s1_de_q;
                vga_hs <= s1_hs_q;
                vga_vs <= s1_vs_q;
                if (!s1_de_q || s1_blank_q) {vga_r, vga_g, vga_b} <= 24'd0;
                else                        {vga_r, vga_g, vga_b} <= final_rgb;
            end
        end
    end

    // Suppress unused field notice on interlace_en shadow bit
    always_comb begin
        if (scan_cfg.interlace_en || v_rem[0]) begin end
    end

endmodule
