// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Dual-line 8 KB (1024x64) M10K DDR3 burst scanout FIFO, CRTC timing generator,
// 16-byte ping-pong ring pixel unpacker (VGA text/planar/256, MGA 8/15/16/packed-24/32bpp),
// and TI TVP3026 LUT + 64x64 hardware cursor compositor.
// Reference: Matrox MGA-2064W Developer Specification (10470-MS-0300),
//            TI TVP3026 Data Manual (SLAS098B).

module mga2064w_scanout
    import ddr3_map_pkg::*, mga2064w_00_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        clk_vga,
    input  logic        rst,

    input  scan_cfg_t   scan_cfg,

    // EGA 16-entry & TVP3026 3-entry cursor palette write ports from clk_cpu
    input  logic        ega_pal_wr,
    input  logic [3:0]  ega_pal_addr,
    input  logic [5:0]  ega_pal_data,
    input  logic        cur_pal_wr,
    input  logic [1:0]  cur_pal_addr,
    input  logic [23:0] cur_pal_data,

    // Priority-0 DDR3 burst scanout port (clk_cpu)
    output ddr3_req_t   ddr3_scan_req,
    input  ddr3_rsp_t   ddr3_scan_rsp,

    // Synchronized display status back to clk_cpu
    output logic        disp_de_cpu,
    output logic        disp_vsync_cpu,
    output logic        disp_vline_cpu,
    output logic [11:0] disp_vcount_cpu,

    // Reset-free M10K read ports in mga2064w_vga_dac (clk_vga)
    output logic [11:0] vga_font_addr,
    input  logic [7:0]  vga_font_data,
    output logic [7:0]  vga_lut_r_addr,
    output logic [7:0]  vga_lut_g_addr,
    output logic [7:0]  vga_lut_b_addr,
    input  logic [7:0]  vga_lut_r_data,
    input  logic [7:0]  vga_lut_g_data,
    input  logic [7:0]  vga_lut_b_data,
    output logic [8:0]  vga_cur_addr,
    input  logic [7:0]  vga_cur_p0_data,
    input  logic [7:0]  vga_cur_p1_data,

    // Pixel video output (clk_vga)
    output logic        ce_pixel,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de
);

    // -------------------------------------------------------------------------
    // Reset synchronization into clk_vga
    // -------------------------------------------------------------------------
    logic rst_vga_meta1, rst_vga_meta2;
    always_ff @(posedge clk_vga) begin
        rst_vga_meta1 <= rst;
        rst_vga_meta2 <= rst_vga_meta1;
    end
    logic rst_vga;
    assign rst_vga = rst_vga_meta2;

    function automatic logic [10:0] bin2gray11(input logic [10:0] b);
        return b ^ {1'b0, b[10:1]};
    endfunction

    function automatic logic [10:0] gray2bin11(input logic [10:0] g);
        logic [10:0] b;
        b[10] = g[10];
        for (int i = 9; i >= 0; i = i - 1) begin
            b[i] = b[i+1] ^ g[i];
        end
        return b;
    endfunction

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
    // 8 KB (1024 x 64) Dual-Clock Reset-Free M10K Burst Scanout FIFO
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [63:0] scan_fifo [0:1023];

    logic        fifo_wr_en;
    logic [10:0] wr_ptr_q;
    logic [10:0] rd_ptr_q;
    logic [9:0]  fifo_rd_addr;
    logic [63:0] fifo_rd_q;

    always_ff @(posedge clk_cpu) begin
        if (fifo_wr_en) begin
            scan_fifo[wr_ptr_q[9:0]] <= ddr3_scan_rsp.rdata;
        end
    end

    always_ff @(posedge clk_vga) begin
        fifo_rd_q <= scan_fifo[fifo_rd_addr];
    end

    // Pointer & frame-reset CDC
    logic        frame_rst_vga_q;
    logic        frame_rst_cpu_meta1, frame_rst_cpu_meta2;
    logic [10:0] rd_ptr_gray_vga_q;
    logic [10:0] rd_ptr_gray_cpu_meta1, rd_ptr_gray_cpu_meta2;
    logic [10:0] wr_ptr_gray_cpu_q;
    logic [10:0] wr_ptr_gray_vga_meta1, wr_ptr_gray_vga_meta2;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            frame_rst_cpu_meta1   <= 1'b1;
            frame_rst_cpu_meta2   <= 1'b1;
            rd_ptr_gray_cpu_meta1 <= 11'd0;
            rd_ptr_gray_cpu_meta2 <= 11'd0;
        end else begin
            frame_rst_cpu_meta1   <= frame_rst_vga_q;
            frame_rst_cpu_meta2   <= frame_rst_cpu_meta1;
            rd_ptr_gray_cpu_meta1 <= rd_ptr_gray_vga_q;
            rd_ptr_gray_cpu_meta2 <= rd_ptr_gray_cpu_meta1;
        end
    end

    always_ff @(posedge clk_vga) begin
        if (rst_vga) begin
            wr_ptr_gray_vga_meta1 <= 11'd0;
            wr_ptr_gray_vga_meta2 <= 11'd0;
        end else begin
            wr_ptr_gray_vga_meta1 <= wr_ptr_gray_cpu_q;
            wr_ptr_gray_vga_meta2 <= wr_ptr_gray_vga_meta1;
        end
    end

    logic [10:0] rd_ptr_cpu;
    logic [10:0] wr_ptr_vga;
    assign rd_ptr_cpu = gray2bin11(rd_ptr_gray_cpu_meta2);
    assign wr_ptr_vga = gray2bin11(wr_ptr_gray_vga_meta2);

    // Sync signals back to clk_cpu (Gray-coded VCOUNT + VSync/DE/VLine)
    logic        vga_de_int_q, vga_vs_int_q, vga_vline_int_q;
    logic [11:0] vcnt_gray_vga_q;

    logic        de_cpu_meta1, de_cpu_meta2;
    logic        vs_cpu_meta1, vs_cpu_meta2;
    logic        vl_cpu_meta1, vl_cpu_meta2;
    logic [11:0] vc_cpu_meta1, vc_cpu_meta2;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            de_cpu_meta1 <= 1'b0;  de_cpu_meta2 <= 1'b0;
            vs_cpu_meta1 <= 1'b0;  vs_cpu_meta2 <= 1'b0;
            vl_cpu_meta1 <= 1'b0;  vl_cpu_meta2 <= 1'b0;
            vc_cpu_meta1 <= 12'd0; vc_cpu_meta2 <= 12'd0;
        end else begin
            de_cpu_meta1 <= vga_de_int_q;    de_cpu_meta2 <= de_cpu_meta1;
            vs_cpu_meta1 <= vga_vs_int_q;    vs_cpu_meta2 <= vs_cpu_meta1;
            vl_cpu_meta1 <= vga_vline_int_q; vl_cpu_meta2 <= vl_cpu_meta1;
            vc_cpu_meta1 <= vcnt_gray_vga_q; vc_cpu_meta2 <= vc_cpu_meta1;
        end
    end

    assign disp_de_cpu     = de_cpu_meta2;
    assign disp_vsync_cpu  = vs_cpu_meta2;
    assign disp_vline_cpu  = vl_cpu_meta2;
    assign disp_vcount_cpu = gray2bin12(vc_cpu_meta2);

    // Frame-latched VGA/MGA geometry registered on clk_cpu during Vertical Retrace
    function automatic logic [3:0] calc_cell_pan(
        input scan_fmt_e  fmt,
        input logic       dot8,
        input logic [3:0] raw_pel
    );
        case (fmt)
            SCAN_VGA_TEXT:   return dot8 ? {1'b0, raw_pel[2:0]}
                                         : (raw_pel[3] ? 4'd0 : ({1'b0, raw_pel[2:0]} + 4'd1));
            SCAN_VGA_PLANAR: return {1'b0, raw_pel[2:0]};
            default:         return 4'd0;
        endcase
    endfunction

    function automatic logic [2:0] calc_ring_pan_bytes(
        input scan_fmt_e  fmt,
        input logic       ma_odd,
        input logic [3:0] raw_pel
    );
        case (fmt)
            SCAN_VGA_TEXT,
            SCAN_VGA_PLANAR: return {ma_odd, 2'b00};
            SCAN_VGA_256:    return {ma_odd, raw_pel[2:1]};
            default:         return 3'd0;
        endcase
    endfunction

    function automatic logic [1:0] calc_extra_qw(
        input logic d_odd,
        input logic ma_odd,
        input logic has_pel
    );
        logic [2:0] s;
        s = {2'b00, d_odd} + {2'b00, ma_odd} + {2'b00, has_pel} + 3'd1;
        return s[2:1];
    endfunction

    function automatic logic [19:0] apply_vga_wrap(
        input logic [19:0] addr,
        input logic [1:0]  wmode
    );
        return {addr[19:15] & {5{~wmode[0]}},
                addr[14:13] & {2{~wmode[1]}},
                addr[12:0]};
    endfunction

    logic [19:0] top_eff_ma_d, top_start_qw_d;
    logic [10:0] top_line_qw_d, row_stride_qw;
    logic [8:0]  split_vga_qw_d;
    logic [3:0]  top_cell_pan_d, split_cell_pan_d;
    logic [2:0]  top_ring_pan_d, split_ring_pan_d;
    logic        split_qw0_d;

    logic [19:0] lat_eff_ma_q;
    logic [1:0]  lat_byte_pan_q;
    logic [4:0]  lat_preset_row_q;

    logic [10:0] f_top_line_qw_q;
    logic [8:0]  f_split_vga_qw_q;
    logic [3:0]  f_top_cell_pan_q, f_split_cell_pan_q;
    logic [2:0]  f_top_ring_pan_q, f_split_ring_pan_q;
    logic [1:0]  f_split_text_lo_q;
    logic        f_split_qw0_q;
    logic [1:0]  f_wrap_mode_q;
    logic        fetch_dbl_q, fetch_post_lc_q, text_dbl_q, vga_post_lc_q;

    always_comb begin
        logic [9:0]  qw8, vga_dwords;
        logic [10:0] qw24, mga_line_qw;
        logic [8:0]  top_vga_qw;
        logic        top_ma_odd, split_ma_odd, top_has_pel, split_has_pel;

        qw8  = {1'b0, scan_cfg.h_disp[11:3]} + {9'd0, |scan_cfg.h_disp[2:0]};
        qw24 = {qw8, 1'b0} + {1'b0, qw8};
        case (scan_cfg.scan_fmt)
            SCAN_MGA_8:   mga_line_qw = {1'b0, qw8};
            SCAN_MGA_1555,
            SCAN_MGA_565: mga_line_qw = {qw8, 1'b0};
            SCAN_MGA_24:  mga_line_qw = qw24;
            default:      mga_line_qw = {qw8[8:0], 2'b00};
        endcase
        if (mga_line_qw == 11'd0) mga_line_qw = 11'd1;

        top_eff_ma_d   = scan_cfg.start_addr + {18'd0, (scan_cfg.mgamode ? 2'd0 : scan_cfg.byte_pan)};
        top_start_qw_d = apply_vga_wrap(scan_cfg.mgamode ? lat_eff_ma_q : {1'b0, lat_eff_ma_q[19:1]},
                                        scan_cfg.vga_wrap_mode);
        top_ma_odd     = !scan_cfg.mgamode && lat_eff_ma_q[0];
        split_qw0_d    = !scan_cfg.mgamode && !scan_cfg.ppm_en && lat_byte_pan_q[1];
        split_ma_odd   = !scan_cfg.mgamode && !scan_cfg.ppm_en && lat_byte_pan_q[0];

        top_cell_pan_d   = scan_cfg.mgamode ? 4'd0
                           : calc_cell_pan(scan_cfg.scan_fmt, scan_cfg.dot8_mode, scan_cfg.pel_pan);
        split_cell_pan_d = scan_cfg.ppm_en ? 4'd0 : top_cell_pan_d;

        top_ring_pan_d   = scan_cfg.mgamode ? 3'd0
                           : calc_ring_pan_bytes(scan_cfg.scan_fmt, top_ma_odd, scan_cfg.pel_pan);
        split_ring_pan_d = scan_cfg.mgamode ? 3'd0
                           : calc_ring_pan_bytes(scan_cfg.scan_fmt, split_ma_odd,
                                                 scan_cfg.ppm_en ? 4'h8 : scan_cfg.pel_pan);

        vga_dwords     = ((scan_cfg.scan_fmt == SCAN_VGA_256) && !scan_cfg.double_horiz)
                         ? {scan_cfg.h_chars, 1'b0}
                         : {1'b0, scan_cfg.h_chars};
        top_has_pel    = (top_cell_pan_d   != 4'd0) || (top_ring_pan_d[1:0]   != 2'd0);
        split_has_pel  = (split_cell_pan_d != 4'd0) || (split_ring_pan_d[1:0] != 2'd0);
        top_vga_qw     = vga_dwords[9:1] + {7'd0, calc_extra_qw(vga_dwords[0], top_ma_odd,   top_has_pel)};
        split_vga_qw_d = vga_dwords[9:1] + {7'd0, calc_extra_qw(vga_dwords[0], split_ma_odd, split_has_pel)};
        top_line_qw_d  = scan_cfg.mgamode ? mga_line_qw : {2'b00, top_vga_qw};

        row_stride_qw  = scan_cfg.mgamode ? {scan_cfg.pitch_units, 1'b0}
                                          : {1'b0, scan_cfg.pitch_units};
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            lat_eff_ma_q       <= 20'd0;
            lat_byte_pan_q     <= 2'd0;
            lat_preset_row_q   <= 5'd0;
            f_top_line_qw_q    <= 11'd40;
            f_split_vga_qw_q   <= 9'd40;
            f_top_ring_pan_q   <= 3'd0;
            f_split_ring_pan_q <= 3'd0;
            f_top_cell_pan_q   <= 4'd0;
            f_split_cell_pan_q <= 4'd0;
            f_split_text_lo_q  <= 2'd0;
            f_split_qw0_q      <= 1'b0;
            f_wrap_mode_q      <= 2'd0;
        end else begin
            if (vs_cpu_meta2) begin
                lat_eff_ma_q     <= top_eff_ma_d;
                lat_byte_pan_q   <= scan_cfg.byte_pan;
                lat_preset_row_q <= scan_cfg.mgamode ? 5'd0 : scan_cfg.preset_row_scan;
            end
            if (frame_rst_cpu_meta2) begin
                f_top_line_qw_q    <= top_line_qw_d;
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
    // clk_cpu: Priority-0 DDR3 Burst Fetcher (burstcnt = 8..16)
    // -------------------------------------------------------------------------
    logic        fetch_req_q;
    logic [19:0] fetch_addr_q;
    logic [4:0]  fetch_burst_q;
    logic [11:0] fetch_y_q;
    logic [4:0]  fetch_sub_y_q;
    logic [19:0] fetch_row_qw_q;
    logic [10:0] fetch_line_rem_q;
    logic [10:0] inflight_q;

    logic [10:0] fifo_used_cpu;
    logic        fifo_over_cap, fifo_top_ones4, fifo_free_ge16, fifo_free_ge8, fifo_free_ge_rem;
    logic [4:0]  next_burst;

    assign fifo_used_cpu    = wr_ptr_q - rd_ptr_cpu + inflight_q;
    assign fifo_over_cap    = scan_cfg.mgamode ? fifo_used_cpu[10] : (|fifo_used_cpu[10:7]);
    assign fifo_top_ones4   = (scan_cfg.mgamode ? (&fifo_used_cpu[9:7]) : 1'b1) && (&fifo_used_cpu[6:4]);
    assign fifo_free_ge16   = !fifo_over_cap && !(fifo_top_ones4 && (|fifo_used_cpu[3:0]));
    assign fifo_free_ge8    = !fifo_over_cap && !(fifo_top_ones4 && fifo_used_cpu[3] && (|fifo_used_cpu[2:0]));
    assign fifo_free_ge_rem = fifo_free_ge8 ||
                              (!fifo_over_cap && fifo_top_ones4 && fifo_used_cpu[3] &&
                               (({1'b0, fifo_used_cpu[2:0]} + {1'b0, fetch_line_rem_q[2:0]}) <= 4'd8));

    logic at_wrap_edge;
    assign at_wrap_edge = f_wrap_mode_q[0] && (&fetch_addr_q[12:4]) &&
                          (f_wrap_mode_q[1] || (&fetch_addr_q[14:13]));

    always_comb begin
        if (at_wrap_edge) begin
            next_burst = ((fetch_line_rem_q != 11'd0) && !fifo_over_cap) ? 5'd1 : 5'd0;
        end else if ((fetch_line_rem_q >= 11'd16) && fifo_free_ge16) begin
            next_burst = 5'd16;
        end else if ((fetch_line_rem_q >= 11'd8) && fifo_free_ge8) begin
            next_burst = 5'd8;
        end else if ((fetch_line_rem_q[10:3] == 8'd0) && (fetch_line_rem_q[2:0] != 3'd0) &&
                     fifo_free_ge_rem) begin
            next_burst = fetch_line_rem_q[4:0];
        end else begin
            next_burst = 5'd0;
        end
    end

    assign fifo_wr_en = ddr3_scan_rsp.rvalid && !frame_rst_cpu_meta2;

    always_comb begin
        ddr3_scan_req.valid    = fetch_req_q && !frame_rst_cpu_meta2;
        ddr3_scan_req.we       = 1'b0;
        ddr3_scan_req.addr     = {DDR3_WRAM_BASE[28:20], fetch_addr_q};
        ddr3_scan_req.wdata    = 64'd0;
        ddr3_scan_req.be       = 8'hFF;
        ddr3_scan_req.burstcnt = {3'd0, fetch_burst_q};
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            wr_ptr_q          <= 11'd0;
            wr_ptr_gray_cpu_q <= 11'd0;
            fetch_req_q       <= 1'b0;
            fetch_addr_q      <= 20'd0;
            fetch_burst_q     <= 5'd0;
            fetch_y_q         <= 12'd0;
            fetch_sub_y_q     <= 5'd0;
            fetch_dbl_q       <= 1'b0;
            fetch_post_lc_q   <= 1'b0;
            fetch_row_qw_q    <= 20'd0;
            fetch_line_rem_q  <= 11'd0;
            inflight_q        <= 11'd0;
        end else if (frame_rst_cpu_meta2) begin
            if (ddr3_scan_rsp.rvalid && (inflight_q != 11'd0)) begin
                inflight_q <= inflight_q - 11'd1;
            end
            fetch_req_q       <= 1'b0;
            wr_ptr_q          <= 11'd0;
            wr_ptr_gray_cpu_q <= 11'd0;
            fetch_y_q         <= 12'd0;
            fetch_sub_y_q     <= lat_preset_row_q;
            fetch_dbl_q       <= 1'b0;
            fetch_post_lc_q   <= 1'b0;
            fetch_row_qw_q    <= top_start_qw_d;
            fetch_addr_q      <= top_start_qw_d;
            fetch_line_rem_q  <= top_line_qw_d;
        end else begin
            logic        req_acc;
            logic [10:0] inflight_nxt;
            req_acc      = fetch_req_q && ddr3_scan_rsp.ready;
            inflight_nxt = inflight_q + (req_acc ? {6'd0, fetch_burst_q} : 11'd0)
                                      - (ddr3_scan_rsp.rvalid ? 11'd1 : 11'd0);
            inflight_q   <= inflight_nxt;

            if (ddr3_scan_rsp.rvalid) begin
                wr_ptr_q          <= wr_ptr_q + 11'd1;
                wr_ptr_gray_cpu_q <= bin2gray11(wr_ptr_q + 11'd1);
            end

            if (req_acc) begin
                fetch_req_q <= 1'b0;
                if (fetch_line_rem_q <= {6'd0, fetch_burst_q}) begin
                    logic [19:0] stepped_row, nxt_row;
                    logic        hit_lc, adv_row;
                    stepped_row      = apply_vga_wrap(fetch_row_qw_q + {9'd0, row_stride_qw}, f_wrap_mode_q);
                    hit_lc           = !scan_cfg.mgamode && (fetch_y_q == scan_cfg.line_compare);
                    adv_row          = scan_cfg.mgamode ||
                                       ((!scan_cfg.double_scan || fetch_dbl_q) &&
                                        (fetch_sub_y_q >= scan_cfg.char_max_scan));
                    fetch_y_q        <= fetch_y_q + 12'd1;
                    fetch_line_rem_q <= (fetch_post_lc_q || hit_lc) ? {2'b00, f_split_vga_qw_q} : f_top_line_qw_q;
                    nxt_row          = hit_lc  ? {19'd0, f_split_qw0_q} :
                                       adv_row ? stepped_row : fetch_row_qw_q;
                    if (hit_lc) begin
                        fetch_post_lc_q <= 1'b1;
                        fetch_sub_y_q   <= 5'd0;
                        fetch_dbl_q     <= 1'b0;
                    end else if (!scan_cfg.mgamode) begin
                        if (scan_cfg.double_scan && !fetch_dbl_q) begin
                            fetch_dbl_q <= 1'b1;
                        end else begin
                            fetch_dbl_q   <= 1'b0;
                            fetch_sub_y_q <= (fetch_sub_y_q >= scan_cfg.char_max_scan) ? 5'd0 : (fetch_sub_y_q + 5'd1);
                        end
                    end
                    fetch_row_qw_q <= nxt_row;
                    fetch_addr_q   <= nxt_row;
                end else begin
                    fetch_line_rem_q <= fetch_line_rem_q - {6'd0, fetch_burst_q};
                    fetch_addr_q     <= apply_vga_wrap(fetch_addr_q + {15'd0, fetch_burst_q}, f_wrap_mode_q);
                end
            end else if (!fetch_req_q && !scan_cfg.screen_off &&
                         (fetch_y_q < scan_cfg.v_disp) && (next_burst != 5'd0)) begin
                fetch_req_q   <= 1'b1;
                fetch_burst_q <= next_burst;
            end
        end
    end

    // -------------------------------------------------------------------------
    // clk_vga: 10-Bit Fractional Pixel Clock NCO & CRTC Timing Counters
    // -------------------------------------------------------------------------
    logic [9:0]  nco_acc_q;
    logic        ce_pix_s0;
    logic        ce_pix_s1_q, ce_pix_s2_q;

    logic [11:0] hcnt_q, vcnt_q;
    logic [5:0]  frame_cnt_q;
    logic [3:0]  char_px_q;
    logic [4:0]  text_sub_y_q;
    logic [15:0] text_cell_idx_q;
    logic [15:0] text_row_base_q;
    logic        text_cur_y_ok_q;
    logic        text_cur_cell_eq_q;

    // MLAB-backed quasi-static EGA (16x6) & cursor (4x24) palettes (reset-free!)
    (* ramstyle = "MLAB, no_rw_check" *) logic [5:0]  ega_pal_ram [0:15];
    (* ramstyle = "MLAB, no_rw_check" *) logic [23:0] cur_pal_ram [0:3];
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
            if (pal_init_idx_q[3:2] == 2'd0) begin
                case (pal_init_idx_q[1:0])
                    2'd2:    cur_pal_ram[pal_init_idx_q[1:0]] <= 24'hFFFFFF;
                    2'd3:    cur_pal_ram[pal_init_idx_q[1:0]] <= 24'hFF0000;
                    default: cur_pal_ram[pal_init_idx_q[1:0]] <= 24'h000000;
                endcase
            end
        end else begin
            if (ega_pal_wr) ega_pal_ram[ega_pal_addr] <= ega_pal_data;
            if (cur_pal_wr) cur_pal_ram[cur_pal_addr] <= cur_pal_data;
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
                sum = {1'b0, nco_acc_q} + {1'b0, scan_cfg.pix_clk_step};
                nco_acc_q <= sum[9:0];
                ce_pix_s0 <= sum[10];
            end
            ce_pix_s1_q <= ce_pix_s0;
            ce_pix_s2_q <= ce_pix_s1_q;
        end
    end

    // -------------------------------------------------------------------------
    // clk_vga: 4-Bank Byte-Interleaved 16-Byte Ring Unpacker
    // Bank k holds bytes {k, k+4, k+8, k+12} -> 4 x (4:1 mux) + 4-way byte rotate = 64 ALUTs!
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

    // Text & planar current/prefetch registers (pln_cur_dw_q breaks ring->ega_pal clk_vga path!)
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

    // CRTC control strobes (shared h_rem, h_disp_rem, v_rem, v_next subtractors/adders)
    logic        active_de, h_at_disp, h_in_disp, v_in_disp, v_is_last, v_eq_lc;
    logic        next_v_active_q;
    logic [11:0] h_rem, v_next;
    logic [12:0] h_disp_rem, v_rem;
    logic        pre_line_t8, pre_line_t3, pre_line_t1;
    logic [3:0]  char_last_px;
    logic [2:0]  consume_bytes;
    logic        fifo_not_empty_vga;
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
                SCAN_VGA_TEXT: begin
                    if (pre_line_t3 || pre_line_t1 ||
                        (active_de && (char_px_q == char_last_px) &&
                         ((h_disp_rem[11:4] != 8'd0) ||
                          (h_disp_rem[3:0] > (scan_cfg.dot8_mode ? 4'd9 : 4'd10))))) begin
                        consume_bytes = 3'd4;
                    end
                end
                SCAN_VGA_PLANAR: begin
                    if (pre_line_t1 || (active_de && (char_px_q[2:0] == 3'd7) &&
                                        (h_disp_rem[11:1] != 11'd0))) begin
                        consume_bytes = 3'd4;
                    end
                end
                SCAN_VGA_256: begin
                    if (active_de && (!scan_cfg.double_horiz || hcnt_q[0])) begin
                        consume_bytes = 3'd1;
                    end
                end
                SCAN_MGA_8: begin
                    if (active_de) consume_bytes = 3'd1;
                end
                SCAN_MGA_1555, SCAN_MGA_565: begin
                    if (active_de) consume_bytes = 3'd2;
                end
                SCAN_MGA_24: begin
                    if (active_de) consume_bytes = 3'd3;
                end
                default: begin
                    if (active_de) consume_bytes = 3'd4;
                end
            endcase
        end
    end

    // Registered-only FIFO read condition (zero combinational dependency on consume_bytes!)
    assign fifo_not_empty_vga = (rd_ptr_q != wr_ptr_vga);
    assign want_fifo_rd       = line_preload_q && !frame_rst_vga_q && !rd_inflight_q &&
                                (line_qw_left_q != 11'd0) && (ring_used_q <= 5'd8) &&
                                fifo_not_empty_vga;
    assign fifo_rd_addr       = rd_ptr_q[9:0];

    // Stage 0 -> Stage 1 -> Stage 2 video pipeline signals
    // (s0_lut_r/g/b_q doubles as TrueColor RGB -> eliminates 24 duplicate FFs & muxes!)
    logic        s0_de_q, s0_blank_q, s0_hs_q, s0_vs_q;
    logic        s0_use_lut_q;
    logic [7:0]  s0_lut_r_q, s0_lut_g_q, s0_lut_b_q;
    logic        s0_cur_hit_q;
    logic [2:0]  s0_cur_bit_q;
    logic [8:0]  s0_cur_addr_q;

    logic        s1_de_q, s1_blank_q, s1_hs_q, s1_vs_q;
    logic        s1_use_lut_q;
    logic [7:0]  s1_tc_r_q, s1_tc_g_q, s1_tc_b_q;
    logic        s1_cur_hit_q;
    logic [2:0]  s1_cur_bit_q;

    assign vga_lut_r_addr = s0_lut_r_q;
    assign vga_lut_g_addr = s0_lut_g_q;
    assign vga_lut_b_addr = s0_lut_b_q;
    assign vga_cur_addr   = s0_cur_addr_q;

    function automatic logic [7:0] exp5to8(input logic [4:0] v);
        return {v, v[4:2]};
    endfunction
    function automatic logic [7:0] exp6to8(input logic [5:0] v);
        return {v, v[5:4]};
    endfunction

    // Stage 0 combinational pixel decode + cursor coordinate test (reads ONLY flip-flops!)
    logic        s0_use_lut_d;
    logic [7:0]  s0_lut_r_d, s0_lut_g_d, s0_lut_b_d;
    logic        s0_cur_hit_d;
    logic [2:0]  s0_cur_bit_d;
    logic [8:0]  s0_cur_addr_d;

    always_comb begin
        logic [7:0]  idx8, ega_idx8;
        logic [15:0] pix16;
        logic [11:0] cx_off, cy_off;
        logic        fg_bit, cur_on, blink_hide;
        logic [3:0]  fg_col, bg_col, c4, c4_text, c4_pln;
        logic [2:0]  bidx;

        idx8         = 8'h00;
        pix16        = ring_pix32[15:0];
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

        bidx    = 3'd7 - char_px_q[2:0];
        begin
            logic [7:0] p0, p1, p2, p3;
            p0 = pln_cur_dw_q[7:0];
            p1 = pln_cur_dw_q[15:8];
            p2 = pln_cur_dw_q[23:16];
            p3 = pln_cur_dw_q[31:24];
            c4_pln = {p3[bidx], p2[bidx], p1[bidx], p0[bidx]};
        end

        // Single shared MLAB EGA palette + 8-bit indexed pixel path
        c4 = (scan_cfg.scan_fmt == SCAN_VGA_TEXT) ? c4_text : c4_pln;
        begin
            logic [5:0] ep;
            ep       = ega_pal_ram[c4];
            ega_idx8 = {scan_cfg.color_sel[3:2],
                        scan_cfg.pal_p54s ? scan_cfg.color_sel[1:0] : ep[5:4],
                        ep[3:0]};
        end
        idx8     = (((scan_cfg.scan_fmt == SCAN_VGA_TEXT) || (scan_cfg.scan_fmt == SCAN_VGA_PLANAR))
                    ? ega_idx8 : ring_pix32[7:0]) & scan_cfg.pix_mask;

        s0_use_lut_d = 1'b1;
        s0_lut_r_d   = idx8;
        s0_lut_g_d   = idx8;
        s0_lut_b_d   = idx8;

        case (scan_cfg.scan_fmt)
            SCAN_VGA_TEXT, SCAN_VGA_PLANAR, SCAN_VGA_256, SCAN_MGA_8: ;
            SCAN_MGA_1555: begin
                s0_use_lut_d = scan_cfg.direct_color;
                s0_lut_r_d   = exp5to8(pix16[14:10]);
                s0_lut_g_d   = exp5to8(pix16[9:5]);
                s0_lut_b_d   = exp5to8(pix16[4:0]);
            end
            SCAN_MGA_565: begin
                s0_use_lut_d = scan_cfg.direct_color;
                s0_lut_r_d   = exp5to8(pix16[15:11]);
                s0_lut_g_d   = exp6to8(pix16[10:5]);
                s0_lut_b_d   = exp5to8(pix16[4:0]);
            end
            default: begin
                s0_use_lut_d = scan_cfg.direct_color;
                s0_lut_r_d   = scan_cfg.bgr_order ? ring_pix32[7:0]   : ring_pix32[23:16];
                s0_lut_g_d   = ring_pix32[15:8];
                s0_lut_b_d   = scan_cfg.bgr_order ? ring_pix32[23:16] : ring_pix32[7:0];
            end
        endcase

        // Single-subtractor cursor hit test: 0 <= hcnt+64-cur_x < 64 iff upper bits == 0!
        cx_off        = (hcnt_q + 12'd64) - scan_cfg.cur_x;
        cy_off        = (vcnt_q + 12'd64) - scan_cfg.cur_y;
        s0_cur_hit_d  = active_de && (scan_cfg.cur_mode != 2'b00) &&
                        (cx_off[11:6] == 6'd0) && (cy_off[11:6] == 6'd0);
        s0_cur_addr_d = {cy_off[5:0], cx_off[5:3]};
        s0_cur_bit_d  = 3'd7 - cx_off[2:0];
    end

    // -------------------------------------------------------------------------
    // clk_vga Main Pipeline Sequential Block
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_vga) begin
        if (rst_vga) begin
            hcnt_q            <= 12'd0;
            vcnt_q            <= 12'd0;
            next_v_active_q   <= 1'b1;
            frame_cnt_q       <= 6'd0;
            char_px_q         <= 4'd0;
            text_sub_y_q      <= 5'd0;
            text_dbl_q        <= 1'b0;
            vga_post_lc_q     <= 1'b0;
            text_cell_idx_q   <= 16'd0;
            text_row_base_q   <= 16'd0;
            text_cur_y_ok_q   <= 1'b0;
            text_cur_cell_eq_q <= 1'b0;
            frame_rst_vga_q    <= 1'b0;
            vga_prefetch_win_q <= 1'b0;
            rd_ptr_q          <= 11'd0;
            rd_ptr_gray_vga_q <= 11'd0;
            ring_wr_half_q    <= 1'b0;
            ring_rd_ptr_q     <= 4'd0;
            ring_used_q       <= 5'd0;
            line_pan_rem_q    <= 3'd0;
            line_first_qw_q   <= 1'b0;
            line_qw_left_q    <= 11'd0;
            line_preload_q    <= 1'b0;
            rd_inflight_q     <= 1'b0;

            s0_de_q           <= 1'b0;
            s0_blank_q        <= 1'b1;
            s0_hs_q           <= 1'b1;
            s0_vs_q           <= 1'b1;
            s0_use_lut_q      <= 1'b1;
            s0_cur_hit_q      <= 1'b0;

            s1_de_q           <= 1'b0;
            s1_blank_q        <= 1'b1;
            s1_hs_q           <= 1'b1;
            s1_vs_q           <= 1'b1;
            s1_use_lut_q      <= 1'b1;
            s1_cur_hit_q      <= 1'b0;

            vga_hs            <= 1'b1;
            vga_vs            <= 1'b1;
            vga_de            <= 1'b0;
            ce_pixel          <= 1'b0;

            vga_de_int_q      <= 1'b0;
            vga_vs_int_q      <= 1'b0;
            vga_vline_int_q   <= 1'b0;
            vcnt_gray_vga_q   <= 12'd0;
        end else begin
            next_v_active_q    <= v_is_last || (v_next < scan_cfg.v_disp);
            vga_prefetch_win_q <= v_rem[12] || (v_rem[11:2] == 10'd0);
            text_cur_y_ok_q <= !scan_cfg.text_cur_dis && !frame_cnt_q[4] &&
                               (text_sub_y_q >= scan_cfg.text_cur_start) &&
                               (text_sub_y_q <= scan_cfg.text_cur_end);
            // 16-byte ping-pong ring buffer update on every clk_vga cycle
            if (frame_rst_vga_q) begin
                rd_ptr_q          <= 11'd0;
                rd_ptr_gray_vga_q <= 11'd0;
                ring_wr_half_q    <= 1'b0;
                ring_rd_ptr_q     <= 4'd0;
                ring_used_q       <= 5'd0;
                line_pan_rem_q    <= 3'd0;
                line_first_qw_q   <= 1'b0;
                line_qw_left_q    <= 11'd0;
                line_preload_q    <= 1'b0;
                rd_inflight_q     <= 1'b0;
            end else begin
                logic [4:0] add_bytes;
                add_bytes = line_first_qw_q ? (5'd8 - {2'd0, line_pan_rem_q}) : 5'd8;
                if (rd_inflight_q) begin
                    if (!ring_wr_half_q) begin
                        rbank0_q[0] <= fifo_rd_q[7:0];   rbank1_q[0] <= fifo_rd_q[15:8];
                        rbank2_q[0] <= fifo_rd_q[23:16]; rbank3_q[0] <= fifo_rd_q[31:24];
                        rbank0_q[1] <= fifo_rd_q[39:32]; rbank1_q[1] <= fifo_rd_q[47:40];
                        rbank2_q[1] <= fifo_rd_q[55:48]; rbank3_q[1] <= fifo_rd_q[63:56];
                    end else begin
                        rbank0_q[2] <= fifo_rd_q[7:0];   rbank1_q[2] <= fifo_rd_q[15:8];
                        rbank2_q[2] <= fifo_rd_q[23:16]; rbank3_q[2] <= fifo_rd_q[31:24];
                        rbank0_q[3] <= fifo_rd_q[39:32]; rbank1_q[3] <= fifo_rd_q[47:40];
                        rbank2_q[3] <= fifo_rd_q[55:48]; rbank3_q[3] <= fifo_rd_q[63:56];
                    end
                    ring_wr_half_q  <= ~ring_wr_half_q;
                    line_first_qw_q <= 1'b0;
                end
                ring_rd_ptr_q <= ring_rd_ptr_q + {1'b0, consume_bytes};
                ring_used_q   <= ring_used_q + (rd_inflight_q ? add_bytes : 5'd0) - {2'd0, consume_bytes};

                if (want_fifo_rd) begin
                    rd_inflight_q     <= 1'b1;
                    rd_ptr_q          <= rd_ptr_q + 11'd1;
                    rd_ptr_gray_vga_q <= bin2gray11(rd_ptr_q + 11'd1);
                    line_qw_left_q    <= line_qw_left_q - 11'd1;
                end else begin
                    rd_inflight_q     <= 1'b0;
                end
            end

            // Stage 0: CRTC counters & pixel unpack on ce_pix_s0
            if (ce_pix_s0) begin
                logic hs_raw, vs_raw;
                logic [2:0] cur_ring_pan;
                logic [3:0] cur_cell_pan;
                hs_raw       = (hcnt_q >= scan_cfg.h_sync_start) && (hcnt_q < scan_cfg.h_sync_end);
                vs_raw       = (vcnt_q >= scan_cfg.v_sync_start) && (vcnt_q < scan_cfg.v_sync_end);
                cur_ring_pan = vga_post_lc_q ? f_split_ring_pan_q : f_top_ring_pan_q;
                cur_cell_pan = vga_post_lc_q ? f_split_cell_pan_q : f_top_cell_pan_q;

                s0_de_q       <= active_de;
                s0_blank_q    <= scan_cfg.screen_off;
                s0_hs_q       <= scan_cfg.hsync_pol ? ~hs_raw : hs_raw;
                s0_vs_q       <= scan_cfg.vsync_pol ? ~vs_raw : vs_raw;
                s0_use_lut_q  <= s0_use_lut_d;
                s0_lut_r_q    <= s0_lut_r_d;
                s0_lut_g_q    <= s0_lut_g_d;
                s0_lut_b_q    <= s0_lut_b_d;
                s0_cur_hit_q  <= s0_cur_hit_d;
                s0_cur_bit_q  <= s0_cur_bit_d;
                s0_cur_addr_q <= s0_cur_addr_d;

                vga_de_int_q    <= active_de;
                vga_vs_int_q    <= vs_raw;
                vga_vline_int_q <= v_eq_lc;
                vcnt_gray_vga_q <= bin2gray12(vcnt_q);

                // VGA text character prefetch pipeline
                if (scan_cfg.scan_fmt == SCAN_VGA_TEXT) begin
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

                if (scan_cfg.scan_fmt == SCAN_VGA_PLANAR) begin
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

                // Flush ring at end of active scanline and prepare next line's text row
                if (h_at_disp) begin
                    ring_wr_half_q  <= 1'b0;
                    ring_rd_ptr_q   <= 4'd0;
                    ring_used_q     <= 5'd0;
                    line_first_qw_q <= 1'b0;
                    line_preload_q  <= 1'b0;
                    rd_inflight_q   <= 1'b0;
                    if (v_is_last) begin
                        vga_post_lc_q   <= 1'b0;
                        text_sub_y_q    <= lat_preset_row_q;
                        text_dbl_q      <= 1'b0;
                        text_row_base_q <= lat_eff_ma_q[15:0];
                    end else if (v_in_disp) begin
                        if (!scan_cfg.mgamode && v_eq_lc) begin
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

                // Preload 2 qwords (16 bytes) into ring during HBlank before line start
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
                end else if (scan_cfg.mgamode || vga_prefetch_win_q) begin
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

            // Stage 1: Capture s0 metadata alongside M10K LUT & cursor outputs
            if (ce_pix_s1_q) begin
                s1_de_q      <= s0_de_q;
                s1_blank_q   <= s0_blank_q;
                s1_hs_q      <= s0_hs_q;
                s1_vs_q      <= s0_vs_q;
                s1_use_lut_q <= s0_use_lut_q;
                s1_tc_r_q    <= s0_lut_r_q;
                s1_tc_g_q    <= s0_lut_g_q;
                s1_tc_b_q    <= s0_lut_b_q;
                s1_cur_hit_q <= s0_cur_hit_q;
                s1_cur_bit_q <= s0_cur_bit_q;
            end

            // Stage 2: Final RGB mux + MLAB-backed TVP3026 64x64 hardware cursor overlay
            ce_pixel <= ce_pix_s2_q;
            if (ce_pix_s2_q) begin
                logic [23:0] base_rgb, cur_rgb;
                logic [1:0]  cpx, cur_idx;
                logic        use_col, use_xor;

                cpx      = {vga_cur_p1_data[s1_cur_bit_q], vga_cur_p0_data[s1_cur_bit_q]};
                use_col  = s1_cur_hit_q && (
                           ((scan_cfg.cur_mode == 2'b01) && (cpx != 2'b00)) ||
                           ((scan_cfg.cur_mode == 2'b10) && !cpx[1]) ||
                           ((scan_cfg.cur_mode == 2'b11) &&  cpx[1]));
                use_xor  = s1_cur_hit_q && (scan_cfg.cur_mode == 2'b10) && (cpx == 2'b11);
                cur_idx  = (scan_cfg.cur_mode == 2'b01) ? cpx : (cpx[0] ? 2'd2 : 2'd1);
                cur_rgb  = cur_pal_ram[cur_idx];
                base_rgb = (s1_use_lut_q ? {vga_lut_r_data, vga_lut_g_data, vga_lut_b_data}
                                         : {s1_tc_r_q, s1_tc_g_q, s1_tc_b_q}) ^ {24{use_xor}};

                vga_de <= s1_de_q;
                vga_hs <= s1_hs_q;
                vga_vs <= s1_vs_q;
                if (!s1_de_q || s1_blank_q) {vga_r, vga_g, vga_b} <= 24'd0;
                else                        {vga_r, vga_g, vga_b} <= use_col ? cur_rgb : base_rgb;
            end
        end
    end

endmodule
