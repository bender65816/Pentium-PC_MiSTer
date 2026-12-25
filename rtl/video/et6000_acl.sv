// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Tseng Labs ET6000 ACL (Accelerator) 2D Graphics Engine & MMU Controller:
//   - MMU Base Pointers MBP0..MBP2 (0x00..0x0B) & MMU_CONTROL (0x13, masked 0x70 readback)
//   - Double-buffered Queued + Working Register Architecture (0x80..0xB7, 0xA3 trigger)
//   - 256-entry ternary Microsoft ROP3 (0x00..0xFF) with zero-waste operand read skipping
//   - Screen-to-Screen BitBLT (+X/-X, +Y/-Y), Solid & 8x8 Pattern Fill (incl. 0x3D 24-bpp wrap)
//   - Src == Pat Color-Key Transparency (0x13) across 8/16/24/32-bpp pixels
//   - Bit-Addressable VRAM Mix-Map Monochrome-to-Color Expansion (0x32/0x08) &
//     MMU2 Host-to-Screen Streaming Color Expansion / Image Write (0x01/0x02)
//   - Hardware Bresenham Line Draw (ACL_XY_DIRECTION[7] == 1)
//   - 1-Qword Read Latches + 64-Bit Write Coalescer over coherent acl_mem_* port.
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            Tseng Labs ET4000/W32p Data Book (1994).

module et6000_acl
    import et6000_pkg::*, et6000_00_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,

    // MMIO Register Slave (256 B at BAR0 + 0x3FFF00 or legacy 0xBFF00 / 0xAFF00)
    input  logic        reg_valid,
    input  logic        reg_we,
    input  logic [7:0]  reg_addr,
    input  logic [31:0] reg_wdata,
    input  logic [3:0]  reg_be,
    output logic [31:0] reg_rdata,
    output logic        reg_ready,

    // MMU2 Host-to-Screen Data Streaming Port (0xBC000..0xBDFFF / BAR0 + 0x200000)
    output logic        host_stream_active,
    input  logic        host_data_valid,
    input  logic [31:0] host_data_wdata,
    input  logic [3:0]  host_data_be,
    output logic        host_data_ready,

    // Exported MMU Base Pointers, WC Sync & IRQ
    output logic [21:0] mmu_mbp0_o,
    output logic [21:0] mmu_mbp1_o,
    output logic [21:0] mmu_mbp2_o,
    output logic [2:0]  mmu_apt_o,
    output logic        acl_busy_o,
    output logic        acl_start_flush_o,
    input  logic        wc_busy_i,
    output logic        acl_irq_o,

    // Coherent 64-bit ACL Memory Port to et6000_mdram_ctrl (clk_cpu)
    output logic        acl_mem_valid,
    output logic        acl_mem_we,
    output logic [21:3] acl_mem_qw_addr,
    output logic [63:0] acl_mem_wdata,
    output logic [7:0]  acl_mem_be,
    input  logic        acl_mem_ready,
    input  logic        acl_mem_rvalid,
    input  logic [63:0] acl_mem_rdata
);

    // -------------------------------------------------------------------------
    // MMU, Non-Queued Status/Control, Queued (q_*), and Working (w_*) Registers
    // -------------------------------------------------------------------------
    logic [21:0] mbp0_q, mbp1_q, mbp2_q;
    logic [2:0]  mmu_lac_q, mmu_apt_q;

    logic        suspend_q;
    logic        start_on_dst_q;
    logic [7:0]  cfg_32_q, pwr_37_q;
    logic [2:0]  irq_mask_q;
    logic [1:0]  irq_stat_q;
    logic [11:0] nq_x_pos_q, nq_y_pos_q;

    // Queued register set (0x80..0xB7)
    logic        q_pending_q;
    logic [21:0] q_pat_addr_q, q_src_addr_q, q_dst_addr_q;
    logic [24:0] q_mix_addr_q;
    logic [11:0] q_pat_yoff_q, q_src_yoff_q, q_dst_yoff_q;
    logic [14:0] q_mix_yoff_q;
    logic [1:0]  q_pix_depth_q;
    logic [7:0]  q_xydir_q;
    logic [6:0]  q_pat_wrap_q, q_src_wrap_q;
    logic [7:0]  q_xfer_dis_q, q_sec_edge_q;
    logic [11:0] q_x_pos_q, q_y_pos_q;
    logic [11:0] q_x_cnt_q, q_y_cnt_q;
    logic [7:0]  q_mix_ctrl_q;
    logic [3:0]  q_step_inh_q;
    logic [7:0]  q_bg_rop_q, q_fg_rop_q;
    logic [15:0] q_err_term_q;
    logic [11:0] q_delta_min_q, q_delta_maj_q;
    logic [15:0] q_sec_err_q;
    logic [11:0] q_sec_min_q, q_sec_maj_q;

    // Working register set popped when execution begins
    logic [21:0] w_pat_init_q, w_src_init_q;
    logic [21:0] w_pat_stride_q, w_src_stride_q, w_dst_stride_q;
    logic [14:0] w_mix_yoff_q;
    logic [1:0]  w_bpp_m1_q;
    logic [7:0]  w_xydir_q;
    logic [6:0]  w_pat_wrap_q, w_src_wrap_q;
    logic [7:0]  w_xfer_dis_q;
    logic [11:0] w_x_cnt_q;
    logic [7:0]  w_mix_ctrl_q;
    logic [3:0]  w_step_inh_q;
    logic [7:0]  w_bg_rop_q, w_fg_rop_q;
    logic        w_fg_need_src_q, w_bg_need_src_q;
    logic        w_fg_need_pat_q, w_bg_need_pat_q;
    logic        w_fg_need_dst_q, w_bg_need_dst_q;
    logic [19:0] w_div3_s4_q;
    logic signed [15:0] w_delta_min_q, w_delta_maj_q;

    assign mmu_mbp0_o = mbp0_q;
    assign mmu_mbp1_o = mbp1_q;
    assign mmu_mbp2_o = mbp2_q;
    assign mmu_apt_o  = mmu_apt_q;
    assign acl_irq_o  = |(irq_stat_q & irq_mask_q[1:0]);

    // -------------------------------------------------------------------------
    // Host-to-Screen 8-Byte FIFO for W32p/ET6K CPU Streaming Modes (0x01 / 0x02)
    // -------------------------------------------------------------------------
    logic [7:0]  hfifo_mem_q [0:7];
    logic [3:0]  hfifo_wr_ptr_q, hfifo_rd_ptr_q;
    logic [2:0]  hfifo_bit_idx_q;
    wire  [3:0]  hfifo_used   = hfifo_wr_ptr_q - hfifo_rd_ptr_q;
    wire  [3:0]  hfifo_free   = 4'd8 - hfifo_used;
    wire  [2:0]  hfifo_wr_cnt = {2'd0, host_data_be[0]} + {2'd0, host_data_be[1]} +
                                {2'd0, host_data_be[2]} + {2'd0, host_data_be[3]};

    // -------------------------------------------------------------------------
    // Working Execution State Machine & 1-Qword Read Caches / Write Coalescer
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ACL_IDLE      = 4'd0,
        ACL_WAIT_WC   = 4'd1,
        ACL_PIX_START = 4'd2,
        ACL_BYTE_STEP = 4'd3,
        ACL_ROP_CALC  = 4'd4,
        ACL_LINE_STEP = 4'd5,
        ACL_NEXT_ROW  = 4'd6,
        ACL_RD_REQ    = 4'd7,
        ACL_RD_RSP    = 4'd8,
        ACL_WR_FLUSH  = 4'd9,
        ACL_FINAL_WR  = 4'd10
    } acl_st_e;

    typedef enum logic [1:0] {
        RDTGT_MIX = 2'd0,
        RDTGT_SRC = 2'd1,
        RDTGT_PAT = 2'd2,
        RDTGT_DST = 2'd3
    } rd_tgt_e;

    acl_st_e     acl_st_q, rd_ret_st_q;
    rd_tgt_e     rd_tgt_q;
    logic [21:3] rd_req_qw_q;

    // 1-qword read caches
    logic        src_cv_q, pat_cv_q, dst_cv_q, mix_cv_q;
    logic [21:3] src_ctag_q, pat_ctag_q, dst_ctag_q, mix_ctag_q;
    logic [63:0] src_cqw_q, pat_cqw_q, dst_cqw_q, mix_cqw_q;

    // 1-qword write coalescer + 1 pending pixel commit staging buffer
    logic        wr_bv_q;
    logic [21:3] wr_btag_q;
    logic [63:0] wr_bqw_q;
    logic [7:0]  wr_bbe_q;

    logic [1:0]  pend_wr_cnt_q, pend_wr_idx_q;
    logic [21:0] pend_wr_addr_q [0:3];
    logic [7:0]  pend_wr_byte_q [0:3];
    logic        post_commit_next_line_q;
    logic        post_commit_done_q;

    // Active address & pixel/line counters
    logic [21:0] cur_src_row_q, cur_pat_row_q, cur_dst_row_q;
    logic [24:0] cur_mix_row_q;
    logic [21:0] cur_src_q, cur_pat_q, cur_dst_q, line_px_origin_q;
    logic [24:0] cur_mix_q;
    logic [4:0]  src_x_mod24_q, pat_x_mod24_q;
    logic [2:0]  src_y_wrap_cnt_q, pat_y_wrap_cnt_q;

    logic [11:0] rem_x_q, rem_y_q;
    logic [11:0] line_steps_rem_q;
    logic signed [15:0] bres_err_q;

    logic [1:0]  px_bidx_q;
    logic        px_mix_bit_q;
    logic        px_src_eq_pat_q;
    logic [7:0]  rop_sb_q, rop_pb_q, rop_db_q;
    logic [21:0] rop_dst_addr_q;
    logic        rop_end_of_x_q, rop_last_px_byte_q;
    logic [21:0] px_out_addr_q [0:3];
    logic [7:0]  px_out_byte_q [0:3];

    wire mem_inflight = (acl_st_q == ACL_RD_REQ) || (acl_st_q == ACL_RD_RSP) ||
                        (acl_st_q == ACL_WR_FLUSH) || (acl_st_q == ACL_FINAL_WR);
    wire st_active    = (acl_st_q != ACL_IDLE);
    wire rdst_status  = (st_active || q_pending_q) && !(suspend_q && !mem_inflight);
    wire wrst_status  = q_pending_q;

    logic host_stream_active_q;
    always_ff @(posedge clk_cpu) begin
        if (rst) host_stream_active_q <= 1'b0;
        else     host_stream_active_q <= st_active && ((w_mix_ctrl_q == 8'h01) || (w_mix_ctrl_q == 8'h02));
    end

    assign acl_busy_o         = st_active || q_pending_q;
    assign host_stream_active = host_stream_active_q;
    assign host_data_ready    = !host_stream_active_q || (hfifo_free >= 4'd4);

    // Stall PCI/MMU trigger write to 0xA3 only if queue slot is already occupied (WRST == 1)
    wire trig_dst_a3 = reg_valid && reg_we && (reg_addr[7:2] == 6'h28) && reg_be[3] && start_on_dst_q;
    assign reg_ready = !(trig_dst_a3 && q_pending_q);

    // -------------------------------------------------------------------------
    // Helper Functions: ROP3 Byte, Wrap Stepping, and Byte-Enable Merge
    // -------------------------------------------------------------------------
    function automatic logic [7:0] apply_rop3_8(
        input logic [7:0] rop,
        input logic [7:0] pat,
        input logic [7:0] src,
        input logic [7:0] dst
    );
        logic [31:0] r32;
        r32 = et6k_apply_rop3_32(rop, {24'd0, pat}, {24'd0, src}, {24'd0, dst});
        if (|r32[31:8]) begin end
        return r32[7:0];
    endfunction

    function automatic logic [21:0] step_x_addr(
        input logic [21:0] addr,
        input logic [21:0] row_base,
        input logic        x_dec,
        input logic [3:0]  x_wrap,
        input logic [4:0]  mod24_cur,
        output logic [4:0] mod24_nxt
    );
        logic [21:0] mask;
        logic        has_pow2_wrap;
        mod24_nxt     = mod24_cur;
        has_pow2_wrap = 1'b1;
        mask          = 22'd0;
        case (x_wrap)
            4'h0: mask = 22'h00_0000;
            4'h1: mask = 22'h00_0001;
            4'h2: mask = 22'h00_0003;
            4'h3: mask = 22'h00_0007;
            4'h4: mask = 22'h00_000F;
            4'h5: mask = 22'h00_001F;
            4'h6: mask = 22'h00_003F;
            default: has_pow2_wrap = 1'b0;
        endcase

        if (x_wrap == 4'hD) begin
            // ET6000 special 24-byte (8 px @ 24-bpp) tile wrap (single 22-bit adder!)
            if (!x_dec) begin
                if (mod24_cur == 5'd23) begin
                    mod24_nxt = 5'd0;
                    return row_base;
                end else begin
                    mod24_nxt = mod24_cur + 5'd1;
                    return addr + 22'd1;
                end
            end else begin
                if (mod24_cur == 5'd0) begin
                    mod24_nxt = 5'd23;
                    return row_base + 22'd23;
                end else begin
                    mod24_nxt = mod24_cur - 5'd1;
                    return addr - 22'd1;
                end
            end
        end else if (has_pow2_wrap) begin
            logic [21:0] stepped;
            stepped = x_dec ? (addr - 22'd1) : (addr + 22'd1);
            return (addr & ~mask) | (stepped & mask);
        end else begin
            return x_dec ? (addr - 22'd1) : (addr + 22'd1);
        end
    endfunction

    function automatic logic [21:0] step_y_row(
        input logic [21:0] row_base,
        input logic [21:0] init_base,
        input logic [21:0] stride,
        input logic        y_dec,
        input logic [2:0]  y_wrap,
        input logic [2:0]  ycnt_cur,
        output logic [2:0] ycnt_nxt
    );
        logic [2:0]  ymask;
        logic        do_wrap;
        do_wrap = (y_wrap <= 3'd3);
        case (y_wrap[1:0])
            2'd0: ymask = 3'd0;
            2'd1: ymask = 3'd1;
            2'd2: ymask = 3'd3;
            2'd3: ymask = 3'd7;
        endcase
        if (do_wrap && (ycnt_cur == ymask)) begin
            ycnt_nxt = 3'd0;
            return init_base;
        end else begin
            ycnt_nxt = ycnt_cur + 3'd1;
            return y_dec ? (row_base - stride) : (row_base + stride);
        end
    endfunction

    // -------------------------------------------------------------------------
    // Combinational Readback Mux for 256-Byte MMU & ACL Register Space
    // -------------------------------------------------------------------------
    always_comb begin
        reg_rdata = 32'd0;
        case (reg_addr[7:2])
            6'h00: reg_rdata = {10'd0, mbp0_q};
            6'h01: reg_rdata = {10'd0, mbp1_q};
            6'h02: reg_rdata = {10'd0, mbp2_q};
            // 0x13 MMU_CONTROL reads back LAC[6:4] only (mask 8'h70 per real ET6000 silicon!)
            6'h04: reg_rdata = {{1'b0, mmu_lac_q, 4'b0000}, 24'd0};
            6'h0C: reg_rdata = {8'h00, cfg_32_q, {3'd0, start_on_dst_q, 4'd0}, {7'd0, suspend_q}};
            6'h0D: reg_rdata = {pwr_37_q, {5'd0, rdst_status, rdst_status, wrst_status},
                                {6'd0, irq_stat_q}, {5'd0, irq_mask_q}};
            6'h0E: reg_rdata = {4'd0, nq_y_pos_q, 4'd0, nq_x_pos_q};
            6'h20: reg_rdata = {10'd0, q_pat_addr_q};
            6'h21: reg_rdata = {10'd0, q_src_addr_q};
            6'h22: reg_rdata = {4'd0, q_src_yoff_q, 4'd0, q_pat_yoff_q};
            6'h23: reg_rdata = {q_xydir_q, {2'd0, q_pix_depth_q, 4'd0}, 4'd0, q_dst_yoff_q};
            6'h24: reg_rdata = {q_sec_edge_q, {1'b0, q_src_wrap_q}, q_xfer_dis_q, {1'b0, q_pat_wrap_q}};
            6'h25: reg_rdata = {4'd0, q_y_pos_q, 4'd0, q_x_pos_q};
            6'h26: reg_rdata = {4'd0, q_y_cnt_q, 4'd0, q_x_cnt_q};
            6'h27: reg_rdata = {q_fg_rop_q, q_bg_rop_q, {4'd0, q_step_inh_q}, q_mix_ctrl_q};
            6'h28: reg_rdata = {10'd0, q_dst_addr_q};
            6'h29: reg_rdata = {7'd0, q_mix_addr_q};
            6'h2A: reg_rdata = {q_err_term_q, 1'b0, q_mix_yoff_q};
            6'h2B: reg_rdata = {4'd0, q_delta_maj_q, 4'd0, q_delta_min_q};
            6'h2C: reg_rdata = {q_sec_err_q, 16'd0};
            6'h2D: reg_rdata = {4'd0, q_sec_maj_q, 4'd0, q_sec_min_q};
            default: reg_rdata = 32'd0;
        endcase
    end

    // -------------------------------------------------------------------------
    // Combinational Memory Port & Operand Dependency Signals
    // -------------------------------------------------------------------------
    wire [7:0] active_rop     = px_mix_bit_q ? w_fg_rop_q : w_bg_rop_q;
    wire       is_transp_mode = (w_mix_ctrl_q == 8'h13);
    wire       is_cpu_src     = (w_mix_ctrl_q == 8'h01);
    wire       is_cpu_mix     = (w_mix_ctrl_q == 8'h02);
    wire       is_vram_mix    = (w_mix_ctrl_q == 8'h32) || (w_mix_ctrl_q == 8'h08);
    wire       is_linedraw    = w_xydir_q[7];

    wire       need_src = px_mix_bit_q ? w_fg_need_src_q : w_bg_need_src_q;
    wire       need_pat = px_mix_bit_q ? w_fg_need_pat_q : w_bg_need_pat_q;
    wire       need_dst = px_mix_bit_q ? w_fg_need_dst_q : w_bg_need_dst_q;

    wire       src_hit  = src_cv_q && (src_ctag_q == cur_src_q[21:3]);
    wire       pat_hit  = pat_cv_q && (pat_ctag_q == cur_pat_q[21:3]);
    wire       dst_hit  = dst_cv_q && (dst_ctag_q == cur_dst_q[21:3]);
    wire       mix_hit  = mix_cv_q && (mix_ctag_q == cur_mix_q[24:6]);

    always_comb begin
        acl_mem_valid   = 1'b0;
        acl_mem_we      = 1'b0;
        acl_mem_qw_addr = rd_req_qw_q;
        acl_mem_wdata   = wr_bqw_q;
        acl_mem_be      = wr_bbe_q;

        case (acl_st_q)
            ACL_RD_REQ: begin
                acl_mem_valid   = 1'b1;
                acl_mem_we      = 1'b0;
                acl_mem_qw_addr = rd_req_qw_q;
                acl_mem_be      = 8'hFF;
            end
            ACL_WR_FLUSH, ACL_FINAL_WR: begin
                acl_mem_valid   = 1'b1;
                acl_mem_we      = 1'b1;
                acl_mem_qw_addr = wr_btag_q;
                acl_mem_wdata   = wr_bqw_q;
                acl_mem_be      = wr_bbe_q;
            end
            default: ;
        endcase
    end

    // -------------------------------------------------------------------------
    // Main Sequential Block: Register Writes, Host FIFO, and 2D Execution Engine
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_cpu) begin
        acl_start_flush_o <= 1'b0;

        if (rst) begin
            mbp0_q            <= 22'd0;
            mbp1_q            <= 22'd0;
            mbp2_q            <= 22'd0;
            mmu_lac_q         <= 3'd0;
            mmu_apt_q         <= 3'd0;
            suspend_q         <= 1'b0;
            start_on_dst_q    <= 1'b1;
            cfg_32_q          <= 8'h00;
            pwr_37_q          <= 8'h00;
            irq_mask_q        <= 3'd0;
            irq_stat_q        <= 2'd0;
            nq_x_pos_q        <= 12'd0;
            nq_y_pos_q        <= 12'd0;

            q_pending_q       <= 1'b0;
            q_pat_addr_q      <= 22'd0;
            q_src_addr_q      <= 22'd0;
            q_dst_addr_q      <= 22'd0;
            q_mix_addr_q      <= 25'd0;
            q_pat_yoff_q      <= 12'd0;
            q_src_yoff_q      <= 12'd0;
            q_dst_yoff_q      <= 12'd0;
            q_mix_yoff_q      <= 15'd0;
            q_pix_depth_q     <= 2'd0;
            q_xydir_q         <= 8'h00;
            q_pat_wrap_q      <= 7'h77;
            q_src_wrap_q      <= 7'h77;
            q_xfer_dis_q      <= 8'h00;
            q_sec_edge_q      <= 8'h00;
            q_x_pos_q         <= 12'd0;
            q_y_pos_q         <= 12'd0;
            q_x_cnt_q         <= 12'd0;
            q_y_cnt_q         <= 12'd0;
            q_mix_ctrl_q      <= 8'h33;
            q_step_inh_q      <= 4'h0;
            q_bg_rop_q        <= 8'hAA;
            q_fg_rop_q        <= 8'hCC;
            q_err_term_q      <= 16'd0;
            q_delta_min_q     <= 12'd0;
            q_delta_maj_q     <= 12'd0;
            q_sec_err_q       <= 16'd0;
            q_sec_min_q       <= 12'd0;
            q_sec_maj_q       <= 12'd0;

            w_pat_init_q      <= 22'd0;
            w_src_init_q      <= 22'd0;
            w_pat_stride_q    <= 22'd1;
            w_src_stride_q    <= 22'd1;
            w_dst_stride_q    <= 22'd1;
            w_mix_yoff_q      <= 15'd0;
            w_bpp_m1_q        <= 2'd0;
            w_xydir_q         <= 8'd0;
            w_pat_wrap_q      <= 7'h77;
            w_src_wrap_q      <= 7'h77;
            w_xfer_dis_q      <= 8'd0;
            w_x_cnt_q         <= 12'd0;
            w_mix_ctrl_q      <= 8'h33;
            w_step_inh_q      <= 4'd0;
            w_bg_rop_q        <= 8'hAA;
            w_fg_rop_q        <= 8'hCC;
            w_fg_need_src_q   <= 1'b1;
            w_bg_need_src_q   <= 1'b0;
            w_fg_need_pat_q   <= 1'b0;
            w_bg_need_pat_q   <= 1'b0;
            w_fg_need_dst_q   <= 1'b0;
            w_bg_need_dst_q   <= 1'b1;
            w_div3_s4_q       <= 20'd0;
            w_delta_min_q     <= 16'sd0;
            w_delta_maj_q     <= 16'sd0;

            hfifo_wr_ptr_q    <= 4'd0;
            hfifo_rd_ptr_q    <= 4'd0;
            hfifo_bit_idx_q   <= 3'd0;

            acl_st_q          <= ACL_IDLE;
            rd_ret_st_q       <= ACL_IDLE;
            rd_tgt_q          <= RDTGT_SRC;
            rd_req_qw_q       <= 19'd0;

            src_cv_q          <= 1'b0; pat_cv_q <= 1'b0; dst_cv_q <= 1'b0; mix_cv_q <= 1'b0;
            src_ctag_q        <= 19'd0; pat_ctag_q <= 19'd0; dst_ctag_q <= 19'd0; mix_ctag_q <= 19'd0;
            src_cqw_q         <= 64'd0; pat_cqw_q  <= 64'd0; dst_cqw_q  <= 64'd0; mix_cqw_q  <= 64'd0;

            wr_bv_q           <= 1'b0;
            wr_btag_q         <= 19'd0;
            wr_bqw_q          <= 64'd0;
            wr_bbe_q          <= 8'h00;

            pend_wr_cnt_q     <= 2'd0;
            pend_wr_idx_q     <= 2'd0;
            post_commit_next_line_q <= 1'b0;
            post_commit_done_q      <= 1'b0;

            cur_src_row_q     <= 22'd0; cur_pat_row_q <= 22'd0; cur_dst_row_q <= 22'd0;
            cur_mix_row_q     <= 25'd0;
            cur_src_q         <= 22'd0; cur_pat_q <= 22'd0; cur_dst_q <= 22'd0;
            line_px_origin_q  <= 22'd0;
            cur_mix_q         <= 25'd0;
            src_x_mod24_q     <= 5'd0;  pat_x_mod24_q <= 5'd0;
            src_y_wrap_cnt_q  <= 3'd0;  pat_y_wrap_cnt_q <= 3'd0;
            rem_x_q           <= 12'd0; rem_y_q <= 12'd0;
            line_steps_rem_q  <= 12'd0;
            bres_err_q        <= 16'sd0;
            px_bidx_q         <= 2'd0;
            px_mix_bit_q      <= 1'b1;
            px_src_eq_pat_q   <= 1'b1;
            rop_sb_q          <= 8'd0;
            rop_pb_q          <= 8'd0;
            rop_db_q          <= 8'd0;
            rop_dst_addr_q    <= 22'd0;
            rop_end_of_x_q    <= 1'b0;
            rop_last_px_byte_q<= 1'b0;
        end else begin
            // 1. Host-to-Screen MMU2 FIFO push (parallel lane offsets)
            if (pci_ce && host_data_valid && host_data_ready && host_stream_active) begin
                logic [2:0] base_p, p1, p2, p3;
                base_p = hfifo_wr_ptr_q[2:0];
                p1     = base_p + {2'd0, host_data_be[0]};
                p2     = base_p + {2'd0, host_data_be[0]} + {2'd0, host_data_be[1]};
                p3     = base_p + {2'd0, host_data_be[0]} + {2'd0, host_data_be[1]} + {2'd0, host_data_be[2]};
                if (host_data_be[0]) hfifo_mem_q[base_p] <= host_data_wdata[7:0];
                if (host_data_be[1]) hfifo_mem_q[p1]     <= host_data_wdata[15:8];
                if (host_data_be[2]) hfifo_mem_q[p2]     <= host_data_wdata[23:16];
                if (host_data_be[3]) hfifo_mem_q[p3]     <= host_data_wdata[31:24];
                hfifo_wr_ptr_q <= hfifo_wr_ptr_q + {1'b0, hfifo_wr_cnt};
            end

            // 2. MMU & ACL Register Writes (on pci_ce)
            if (pci_ce && reg_valid && reg_we && reg_ready) begin
                case (reg_addr[7:2])
                    6'h00: begin
                        if (reg_be[0]) mbp0_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) mbp0_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) mbp0_q[21:16] <= reg_wdata[21:16];
                    end
                    6'h01: begin
                        if (reg_be[0]) mbp1_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) mbp1_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) mbp1_q[21:16] <= reg_wdata[21:16];
                    end
                    6'h02: begin
                        if (reg_be[0]) mbp2_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) mbp2_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) mbp2_q[21:16] <= reg_wdata[21:16];
                    end
                    6'h04: if (reg_be[3]) begin // 0x13 MMU_CONTROL
                        mmu_lac_q <= reg_wdata[30:28];
                        mmu_apt_q <= reg_wdata[26:24];
                    end
                    6'h0C: begin // 0x30..0x33
                        if (reg_be[0]) begin // 0x30 ACL_SUSPEND_TERMINATE
                            suspend_q <= reg_wdata[0];
                            if (reg_wdata[1] || reg_wdata[4]) begin
                                hfifo_wr_ptr_q  <= 4'd0;
                                hfifo_rd_ptr_q  <= 4'd0;
                                hfifo_bit_idx_q <= 3'd0;
                            end
                            if (reg_wdata[4]) begin
                                q_pending_q   <= 1'b0;
                                wr_bv_q       <= 1'b0;
                                pend_wr_cnt_q <= 2'd0;
                                if (!mem_inflight) acl_st_q <= ACL_IDLE;
                            end
                        end
                        if (reg_be[1]) begin // 0x31 ACL_OPERATION_STATE
                            if (reg_wdata[12]) start_on_dst_q <= 1'b1;
                            if (reg_wdata[8] || reg_wdata[11]) suspend_q <= 1'b0;
                        end
                        if (reg_be[2]) cfg_32_q <= reg_wdata[23:16];
                    end
                    6'h0D: begin // 0x34..0x37
                        if (reg_be[0]) irq_mask_q <= reg_wdata[2:0];
                        if (reg_be[1]) irq_stat_q <= irq_stat_q & ~reg_wdata[9:8];
                        if (reg_be[3]) pwr_37_q   <= reg_wdata[31:24];
                    end
                    6'h0E: begin // 0x38..0x3B
                        if (reg_be[0]) nq_x_pos_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) nq_x_pos_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) nq_y_pos_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) nq_y_pos_q[11:8] <= reg_wdata[27:24];
                    end
                    6'h20: begin // 0x80 ACL_PATTERN_ADDRESS
                        if (reg_be[0]) q_pat_addr_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) q_pat_addr_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) q_pat_addr_q[21:16] <= reg_wdata[21:16];
                    end
                    6'h21: begin // 0x84 ACL_SOURCE_ADDRESS
                        if (reg_be[0]) q_src_addr_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) q_src_addr_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) q_src_addr_q[21:16] <= reg_wdata[21:16];
                    end
                    6'h22: begin // 0x88 PAT_Y_OFF, 0x8A SRC_Y_OFF
                        if (reg_be[0]) q_pat_yoff_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_pat_yoff_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_src_yoff_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_src_yoff_q[11:8] <= reg_wdata[27:24];
                    end
                    6'h23: begin // 0x8C DST_Y_OFF, 0x8E PIXEL_DEPTH, 0x8F XY_DIRECTION
                        if (reg_be[0]) q_dst_yoff_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_dst_yoff_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_pix_depth_q      <= reg_wdata[21:20];
                        if (reg_be[3]) q_xydir_q          <= reg_wdata[31:24];
                    end
                    6'h24: begin // 0x90 PAT_WRAP, 0x91 XFER_DIS, 0x92 SRC_WRAP, 0x93 SEC_EDGE
                        if (reg_be[0]) q_pat_wrap_q <= reg_wdata[6:0];
                        if (reg_be[1]) q_xfer_dis_q <= reg_wdata[15:8];
                        if (reg_be[2]) q_src_wrap_q <= reg_wdata[22:16];
                        if (reg_be[3]) q_sec_edge_q <= reg_wdata[31:24];
                    end
                    6'h25: begin // 0x94 X_POS, 0x96 Y_POS
                        if (reg_be[0]) q_x_pos_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_x_pos_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_y_pos_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_y_pos_q[11:8] <= reg_wdata[27:24];
                    end
                    6'h26: begin // 0x98 X_COUNT, 0x9A Y_COUNT
                        if (reg_be[0]) q_x_cnt_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_x_cnt_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_y_cnt_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_y_cnt_q[11:8] <= reg_wdata[27:24];
                    end
                    6'h27: begin // 0x9C MIX_CTRL, 0x9D STEP_INH, 0x9E BG_ROP, 0x9F FG_ROP
                        if (reg_be[0]) q_mix_ctrl_q <= reg_wdata[7:0];
                        if (reg_be[1]) q_step_inh_q <= reg_wdata[11:8];
                        if (reg_be[2]) q_bg_rop_q   <= reg_wdata[23:16];
                        if (reg_be[3]) q_fg_rop_q   <= reg_wdata[31:24];
                    end
                    6'h28: begin // 0xA0..0xA3 ACL_DESTINATION_ADDRESS (0xA3 launches!)
                        if (reg_be[0]) q_dst_addr_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) q_dst_addr_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) q_dst_addr_q[21:16] <= reg_wdata[21:16];
                        if (reg_be[3] && start_on_dst_q) begin
                            q_pending_q <= 1'b1;
                        end
                    end
                    6'h29: begin // 0xA4 ACL_MIX_ADDRESS (25-bit bit address)
                        if (reg_be[0]) q_mix_addr_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) q_mix_addr_q[15:8]  <= reg_wdata[15:8];
                        if (reg_be[2]) q_mix_addr_q[23:16] <= reg_wdata[23:16];
                        if (reg_be[3]) q_mix_addr_q[24]    <= reg_wdata[24];
                    end
                    6'h2A: begin // 0xA8 MIX_Y_OFF, 0xAA ERROR_TERM
                        if (reg_be[0]) q_mix_yoff_q[7:0]   <= reg_wdata[7:0];
                        if (reg_be[1]) q_mix_yoff_q[14:8]  <= reg_wdata[14:8];
                        if (reg_be[2]) q_err_term_q[7:0]   <= reg_wdata[23:16];
                        if (reg_be[3]) q_err_term_q[15:8]  <= reg_wdata[31:24];
                    end
                    6'h2B: begin // 0xAC DELTA_MINOR, 0xAE DELTA_MAJOR
                        if (reg_be[0]) q_delta_min_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_delta_min_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_delta_maj_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_delta_maj_q[11:8] <= reg_wdata[27:24];
                    end
                    6'h2C: begin
                        if (reg_be[2]) q_sec_err_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_sec_err_q[15:8] <= reg_wdata[31:24];
                    end
                    6'h2D: begin
                        if (reg_be[0]) q_sec_min_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) q_sec_min_q[11:8] <= reg_wdata[11:8];
                        if (reg_be[2]) q_sec_maj_q[7:0]  <= reg_wdata[23:16];
                        if (reg_be[3]) q_sec_maj_q[11:8] <= reg_wdata[27:24];
                    end
                    default: ;
                endcase
            end

            // 3. 2D Execution Engine FSM
            case (acl_st_q)
                ACL_IDLE: begin
                    if (q_pending_q && !suspend_q) begin
                        q_pending_q       <= 1'b0;
                        irq_stat_q[0]     <= 1'b1;
                        acl_start_flush_o <= 1'b1;

                        w_pat_init_q      <= q_pat_addr_q;
                        w_src_init_q      <= q_src_addr_q;
                        w_pat_stride_q    <= {10'd0, q_pat_yoff_q} + 22'd1;
                        w_src_stride_q    <= {10'd0, q_src_yoff_q} + 22'd1;
                        w_dst_stride_q    <= {10'd0, q_dst_yoff_q} + 22'd1;
                        w_mix_yoff_q      <= q_mix_yoff_q;
                        w_bpp_m1_q        <= q_pix_depth_q;
                        w_xydir_q         <= q_xydir_q;
                        w_pat_wrap_q      <= q_pat_wrap_q;
                        w_src_wrap_q      <= q_src_wrap_q;
                        w_xfer_dis_q      <= q_xfer_dis_q;
                        w_x_cnt_q         <= q_x_cnt_q;
                        w_mix_ctrl_q      <= q_mix_ctrl_q;
                        w_step_inh_q      <= q_step_inh_q;
                        w_bg_rop_q        <= q_bg_rop_q;
                        w_fg_rop_q        <= q_fg_rop_q;
                        w_fg_need_src_q   <= (q_mix_ctrl_q != 8'h01) &&
                                             ((q_mix_ctrl_q == 8'h13) || et6k_rop3_uses_src(q_fg_rop_q));
                        w_bg_need_src_q   <= (q_mix_ctrl_q != 8'h01) &&
                                             ((q_mix_ctrl_q == 8'h13) || et6k_rop3_uses_src(q_bg_rop_q));
                        w_fg_need_pat_q   <= (q_mix_ctrl_q == 8'h13) || et6k_rop3_uses_pat(q_fg_rop_q);
                        w_bg_need_pat_q   <= (q_mix_ctrl_q == 8'h13) || et6k_rop3_uses_pat(q_bg_rop_q);
                        w_fg_need_dst_q   <= et6k_rop3_uses_dst(q_fg_rop_q);
                        w_bg_need_dst_q   <= et6k_rop3_uses_dst(q_bg_rop_q);
                        w_delta_min_q     <= {4'd0, q_delta_min_q};
                        w_delta_maj_q     <= {4'd0, q_delta_maj_q};
                        begin
                            logic [12:0] n_b;
                            logic [15:0] s2;
                            n_b = {1'b0, q_x_cnt_q} + 13'd1;
                            s2  = {3'd0, n_b} + {1'b0, n_b, 2'b00};
                            w_div3_s4_q <= {4'd0, s2} + {s2, 4'b0000};
                        end

                        cur_pat_row_q     <= q_pat_addr_q;
                        cur_src_row_q     <= q_src_addr_q;
                        cur_dst_row_q     <= q_dst_addr_q;
                        cur_mix_row_q     <= q_mix_addr_q;
                        cur_pat_q         <= q_pat_addr_q;
                        cur_src_q         <= q_src_addr_q;
                        cur_dst_q         <= q_dst_addr_q;
                        line_px_origin_q  <= q_dst_addr_q;
                        cur_mix_q         <= q_mix_addr_q;
                        src_x_mod24_q     <= 5'd0;
                        pat_x_mod24_q     <= 5'd0;
                        src_y_wrap_cnt_q  <= 3'd0;
                        pat_y_wrap_cnt_q  <= 3'd0;

                        rem_x_q           <= q_x_cnt_q;
                        rem_y_q           <= q_y_cnt_q;
                        line_steps_rem_q  <= q_y_cnt_q;
                        bres_err_q        <= q_xydir_q[5] ? $signed(q_err_term_q)
                                                          : (({4'd0, q_delta_min_q} <<< 1) - {4'd0, q_delta_maj_q});

                        hfifo_wr_ptr_q    <= 4'd0;
                        hfifo_rd_ptr_q    <= 4'd0;
                        hfifo_bit_idx_q   <= 3'd0;
                        src_cv_q          <= 1'b0;
                        pat_cv_q          <= 1'b0;
                        dst_cv_q          <= 1'b0;
                        mix_cv_q          <= 1'b0;
                        wr_bv_q           <= 1'b0;
                        wr_bbe_q          <= 8'h00;
                        pend_wr_cnt_q     <= 2'd0;
                        pend_wr_idx_q     <= 2'd0;
                        post_commit_next_line_q <= 1'b0;
                        post_commit_done_q      <= 1'b0;

                        acl_st_q          <= ACL_WAIT_WC;
                    end
                end

                ACL_WAIT_WC: begin
                    if (w_xydir_q[7] && w_xydir_q[2]) begin
                        logic [28:0] s8;
                        s8 = {9'd0, w_div3_s4_q} + {1'b0, w_div3_s4_q, 8'h00} + 29'd21845;
                        if (s8[28] || (|s8[15:0])) begin end
                        case (w_bpp_m1_q)
                            2'd0:    line_steps_rem_q <= w_x_cnt_q;
                            2'd1:    line_steps_rem_q <= {1'b0, w_x_cnt_q[11:1]};
                            2'd2:    line_steps_rem_q <= s8[27:16] - 12'd1;
                            default: line_steps_rem_q <= {2'b00, w_x_cnt_q[11:2]};
                        endcase
                    end
                    if (!wc_busy_i && !suspend_q) begin
                        acl_st_q <= ACL_PIX_START;
                    end
                end

                // Drain pending 1..4 pixel bytes into the 64-bit write coalescer,
                // or determine the Mix bit for the next pixel.
                ACL_PIX_START: begin
                    if (suspend_q) begin
                        // Stay quiescent while suspended
                    end else if (pend_wr_idx_q < pend_wr_cnt_q) begin
                        logic [21:0] wa;
                        logic [7:0]  wb;
                        wa = pend_wr_addr_q[pend_wr_idx_q];
                        wb = pend_wr_byte_q[pend_wr_idx_q];
                        if (!wr_bv_q || (wr_btag_q == wa[21:3])) begin
                            wr_bv_q                       <= 1'b1;
                            wr_btag_q                     <= wa[21:3];
                            if (!wr_bv_q) wr_bbe_q        <= (8'h01 << wa[2:0]);
                            else          wr_bbe_q[wa[2:0]] <= 1'b1;
                            wr_bqw_q[{wa[2:0], 3'b000} +: 8] <= wb;
                            // Keep read caches coherent if overlapping destination qword is modified
                            if (src_cv_q && (src_ctag_q == wa[21:3])) src_cv_q <= 1'b0;
                            if (dst_cv_q && (dst_ctag_q == wa[21:3])) dst_cv_q <= 1'b0;
                            if (pat_cv_q && (pat_ctag_q == wa[21:3])) pat_cv_q <= 1'b0;
                            pend_wr_idx_q <= pend_wr_idx_q + 2'd1;
                        end else begin
                            acl_st_q <= ACL_WR_FLUSH;
                        end
                    end else if (post_commit_done_q) begin
                        post_commit_done_q <= 1'b0;
                        pend_wr_cnt_q      <= 2'd0;
                        pend_wr_idx_q      <= 2'd0;
                        if (wr_bv_q) begin
                            acl_st_q <= ACL_FINAL_WR;
                        end else begin
                            irq_stat_q[1] <= 1'b1;
                            acl_st_q      <= ACL_IDLE;
                        end
                    end else if (post_commit_next_line_q) begin
                        post_commit_next_line_q <= 1'b0;
                        pend_wr_cnt_q           <= 2'd0;
                        pend_wr_idx_q           <= 2'd0;
                        acl_st_q                <= ACL_NEXT_ROW;
                    end else begin
                        // Start a new pixel! Resolve Mix bit first.
                        pend_wr_cnt_q   <= 2'd0;
                        pend_wr_idx_q   <= 2'd0;
                        px_bidx_q       <= 2'd0;
                        px_src_eq_pat_q <= 1'b1;

                        if (is_vram_mix) begin
                            if (mix_hit) begin
                                logic [7:0] mb;
                                mb           = mix_cqw_q[{cur_mix_q[5:3], 3'b000} +: 8];
                                px_mix_bit_q <= mb[cur_mix_q[2:0]];
                                if (!w_step_inh_q[3]) cur_mix_q <= cur_mix_q + 25'd1;
                                acl_st_q     <= ACL_BYTE_STEP;
                            end else begin
                                rd_tgt_q    <= RDTGT_MIX;
                                rd_req_qw_q <= cur_mix_q[24:6];
                                rd_ret_st_q <= ACL_PIX_START;
                                acl_st_q    <= ACL_RD_REQ;
                            end
                        end else if (is_cpu_mix) begin
                            if (hfifo_used != 4'd0) begin
                                px_mix_bit_q <= hfifo_mem_q[hfifo_rd_ptr_q[2:0]][hfifo_bit_idx_q];
                                if (hfifo_bit_idx_q == 3'd7) begin
                                    hfifo_bit_idx_q <= 3'd0;
                                    hfifo_rd_ptr_q  <= hfifo_rd_ptr_q + 4'd1;
                                end else begin
                                    hfifo_bit_idx_q <= hfifo_bit_idx_q + 3'd1;
                                end
                                acl_st_q <= ACL_BYTE_STEP;
                            end
                        end else begin
                            px_mix_bit_q <= 1'b1;
                            acl_st_q     <= ACL_BYTE_STEP;
                        end
                    end
                end

                ACL_BYTE_STEP: begin
                    if (suspend_q) begin
                        // Wait
                    end else if (is_cpu_src && (hfifo_used == 4'd0)) begin
                        // Wait for host CPU write to MMU2
                    end else if (need_src && !src_hit) begin
                        rd_tgt_q    <= RDTGT_SRC;
                        rd_req_qw_q <= cur_src_q[21:3];
                        rd_ret_st_q <= ACL_BYTE_STEP;
                        acl_st_q    <= ACL_RD_REQ;
                    end else if (need_pat && !pat_hit) begin
                        rd_tgt_q    <= RDTGT_PAT;
                        rd_req_qw_q <= cur_pat_q[21:3];
                        rd_ret_st_q <= ACL_BYTE_STEP;
                        acl_st_q    <= ACL_RD_REQ;
                    end else if (need_dst && !dst_hit) begin
                        rd_tgt_q    <= RDTGT_DST;
                        rd_req_qw_q <= cur_dst_q[21:3];
                        rd_ret_st_q <= ACL_BYTE_STEP;
                        acl_st_q    <= ACL_RD_REQ;
                    end else begin
                        logic        end_of_x, last_px_byte;
                        logic [4:0]  nxt_s24, nxt_p24;
                        logic [21:0] nxt_src, nxt_pat, nxt_dst;

                        rop_sb_q <= is_cpu_src ? hfifo_mem_q[hfifo_rd_ptr_q[2:0]]
                                               : src_cqw_q[{cur_src_q[2:0], 3'b000} +: 8];
                        rop_pb_q <= pat_cqw_q[{cur_pat_q[2:0], 3'b000} +: 8];
                        rop_db_q <= dst_cqw_q[{cur_dst_q[2:0], 3'b000} +: 8];
                        rop_dst_addr_q <= cur_dst_q;

                        if (is_cpu_src) hfifo_rd_ptr_q <= hfifo_rd_ptr_q + 4'd1;

                        end_of_x     = !is_linedraw && (rem_x_q == 12'd0);
                        last_px_byte = (px_bidx_q == w_bpp_m1_q) || end_of_x;
                        rop_end_of_x_q     <= end_of_x;
                        rop_last_px_byte_q <= last_px_byte;

                        // Advance X byte pointers in parallel with operand latch
                        nxt_src = w_step_inh_q[1] ? cur_src_q
                                  : step_x_addr(cur_src_q, cur_src_row_q, w_xydir_q[0],
                                                w_src_wrap_q[3:0], src_x_mod24_q, nxt_s24);
                        nxt_pat = w_step_inh_q[2] ? cur_pat_q
                                  : step_x_addr(cur_pat_q, cur_pat_row_q, w_xydir_q[0],
                                                w_pat_wrap_q[3:0], pat_x_mod24_q, nxt_p24);
                        nxt_dst = w_step_inh_q[0] ? cur_dst_q
                                  : (w_xydir_q[0] ? (cur_dst_q - 22'd1) : (cur_dst_q + 22'd1));

                        if (!is_linedraw || !last_px_byte) begin
                            cur_src_q <= nxt_src;
                            cur_pat_q <= nxt_pat;
                            cur_dst_q <= nxt_dst;
                            if (!w_step_inh_q[1]) src_x_mod24_q <= nxt_s24;
                            if (!w_step_inh_q[2]) pat_x_mod24_q <= nxt_p24;
                        end
                        if (!is_linedraw && (rem_x_q != 12'd0)) begin
                            rem_x_q <= rem_x_q - 12'd1;
                        end

                        acl_st_q <= ACL_ROP_CALC;
                    end
                end

                ACL_ROP_CALC: begin
                    logic [7:0] ob;
                    logic       eq_now;
                    ob     = apply_rop3_8(active_rop, rop_pb_q, rop_sb_q, rop_db_q);
                    eq_now = px_src_eq_pat_q && (rop_sb_q == rop_pb_q);

                    px_src_eq_pat_q          <= eq_now;
                    px_out_addr_q[px_bidx_q] <= rop_dst_addr_q;
                    px_out_byte_q[px_bidx_q] <= ob;

                    if (!rop_last_px_byte_q) begin
                        px_bidx_q <= px_bidx_q + 2'd1;
                        acl_st_q  <= ACL_BYTE_STEP;
                    end else begin
                        // Pixel complete: enqueue output bytes unless color-key transparent or NOP (0xAA)
                        if (!(is_transp_mode && eq_now) && (active_rop != 8'hAA) && !w_xfer_dis_q[0]) begin
                            for (int k = 0; k < 4; k = k + 1) begin
                                if (k == int'(px_bidx_q)) begin
                                    pend_wr_addr_q[k] <= rop_dst_addr_q;
                                    pend_wr_byte_q[k] <= ob;
                                end else begin
                                    pend_wr_addr_q[k] <= px_out_addr_q[k];
                                    pend_wr_byte_q[k] <= px_out_byte_q[k];
                                end
                            end
                            pend_wr_cnt_q <= px_bidx_q + 2'd1;
                            pend_wr_idx_q <= 2'd0;
                        end

                        if (is_linedraw) begin
                            if (line_steps_rem_q == 12'd0) begin
                                post_commit_done_q <= 1'b1;
                                acl_st_q           <= ACL_PIX_START;
                            end else begin
                                acl_st_q           <= ACL_LINE_STEP;
                            end
                        end else if (rop_end_of_x_q) begin
                            if (rem_y_q == 12'd0) begin
                                post_commit_done_q <= 1'b1;
                            end else begin
                                post_commit_next_line_q <= 1'b1;
                            end
                            acl_st_q <= ACL_PIX_START;
                        end else begin
                            acl_st_q <= ACL_PIX_START;
                        end
                    end
                end

                ACL_LINE_STEP: begin
                    logic        step_minor;
                    logic [21:0] bpp_bytes, dx_step, dst_stepped;
                    bpp_bytes  = {20'd0, w_bpp_m1_q} + 22'd1;
                    step_minor = (bres_err_q > 16'sd0) ||
                                 ((bres_err_q == 16'sd0) && !w_xydir_q[4]);
                    if (step_minor) begin
                        bres_err_q <= bres_err_q + ((w_delta_min_q - w_delta_maj_q) <<< 1);
                    end else begin
                        bres_err_q <= bres_err_q + (w_delta_min_q <<< 1);
                    end

                    dx_step = (w_xydir_q[2] || step_minor)
                              ? (w_xydir_q[0] ? (line_px_origin_q - bpp_bytes)
                                              : (line_px_origin_q + bpp_bytes))
                              : line_px_origin_q;
                    dst_stepped = (!w_xydir_q[2] || step_minor)
                                  ? (w_xydir_q[1] ? (dx_step - w_dst_stride_q)
                                                  : (dx_step + w_dst_stride_q))
                                  : dx_step;

                    line_px_origin_q <= dst_stepped;
                    cur_dst_q        <= dst_stepped;
                    cur_src_q        <= cur_src_row_q;
                    cur_pat_q        <= cur_pat_row_q;
                    line_steps_rem_q <= line_steps_rem_q - 12'd1;
                    acl_st_q         <= ACL_PIX_START;
                end

                ACL_NEXT_ROW: begin
                    logic [2:0]  nxt_sy, nxt_py;
                    logic [21:0] ns_row, np_row, nd_row;
                    ns_row = w_step_inh_q[1] ? cur_src_row_q
                             : step_y_row(cur_src_row_q, w_src_init_q, w_src_stride_q,
                                          w_xydir_q[1], w_src_wrap_q[6:4], src_y_wrap_cnt_q, nxt_sy);
                    np_row = w_step_inh_q[2] ? cur_pat_row_q
                             : step_y_row(cur_pat_row_q, w_pat_init_q, w_pat_stride_q,
                                          w_xydir_q[1], w_pat_wrap_q[6:4], pat_y_wrap_cnt_q, nxt_py);
                    nd_row = w_step_inh_q[0] ? cur_dst_row_q
                             : (w_xydir_q[1] ? (cur_dst_row_q - w_dst_stride_q)
                                             : (cur_dst_row_q + w_dst_stride_q));

                    if (!w_step_inh_q[1]) src_y_wrap_cnt_q <= nxt_sy;
                    if (!w_step_inh_q[2]) pat_y_wrap_cnt_q <= nxt_py;
                    cur_src_row_q <= ns_row;
                    cur_pat_row_q <= np_row;
                    cur_dst_row_q <= nd_row;
                    cur_src_q     <= ns_row;
                    cur_pat_q     <= np_row;
                    cur_dst_q     <= nd_row;
                    src_x_mod24_q <= 5'd0;
                    pat_x_mod24_q <= 5'd0;

                    if (!w_step_inh_q[3]) begin
                        cur_mix_row_q <= cur_mix_row_q + {10'd0, w_mix_yoff_q};
                        cur_mix_q     <= cur_mix_row_q + {10'd0, w_mix_yoff_q};
                    end
                    if (is_cpu_mix && (hfifo_bit_idx_q != 3'd0)) begin
                        hfifo_bit_idx_q <= 3'd0;
                        hfifo_rd_ptr_q  <= hfifo_rd_ptr_q + 4'd1;
                    end
                    rem_x_q  <= w_x_cnt_q;
                    rem_y_q  <= rem_y_q - 12'd1;
                    acl_st_q <= ACL_PIX_START;
                end

                ACL_RD_REQ: begin
                    // If wr_buf holds dirty bytes for the exact qword we are about to read,
                    // flush wr_buf first so read-after-write is 100% coherent!
                    if (wr_bv_q && (wr_btag_q == rd_req_qw_q)) begin
                        acl_st_q <= ACL_WR_FLUSH;
                    end else if (acl_mem_ready) begin
                        if (acl_mem_rvalid) begin
                            case (rd_tgt_q)
                                RDTGT_MIX: begin mix_cv_q <= 1'b1; mix_ctag_q <= rd_req_qw_q; mix_cqw_q <= acl_mem_rdata; end
                                RDTGT_SRC: begin src_cv_q <= 1'b1; src_ctag_q <= rd_req_qw_q; src_cqw_q <= acl_mem_rdata; end
                                RDTGT_PAT: begin pat_cv_q <= 1'b1; pat_ctag_q <= rd_req_qw_q; pat_cqw_q <= acl_mem_rdata; end
                                RDTGT_DST: begin dst_cv_q <= 1'b1; dst_ctag_q <= rd_req_qw_q; dst_cqw_q <= acl_mem_rdata; end
                            endcase
                            acl_st_q <= rd_ret_st_q;
                        end else begin
                            acl_st_q <= ACL_RD_RSP;
                        end
                    end
                end

                ACL_RD_RSP: begin
                    if (acl_mem_rvalid) begin
                        case (rd_tgt_q)
                            RDTGT_MIX: begin mix_cv_q <= 1'b1; mix_ctag_q <= rd_req_qw_q; mix_cqw_q <= acl_mem_rdata; end
                            RDTGT_SRC: begin src_cv_q <= 1'b1; src_ctag_q <= rd_req_qw_q; src_cqw_q <= acl_mem_rdata; end
                            RDTGT_PAT: begin pat_cv_q <= 1'b1; pat_ctag_q <= rd_req_qw_q; pat_cqw_q <= acl_mem_rdata; end
                            RDTGT_DST: begin dst_cv_q <= 1'b1; dst_ctag_q <= rd_req_qw_q; dst_cqw_q <= acl_mem_rdata; end
                        endcase
                        acl_st_q <= rd_ret_st_q;
                    end
                end

                ACL_WR_FLUSH: begin
                    if (acl_mem_ready) begin
                        wr_bv_q  <= 1'b0;
                        wr_bbe_q <= 8'h00;
                        acl_st_q <= (pend_wr_idx_q < pend_wr_cnt_q) ? ACL_PIX_START : ACL_RD_REQ;
                    end
                end

                ACL_FINAL_WR: begin
                    if (acl_mem_ready) begin
                        wr_bv_q       <= 1'b0;
                        wr_bbe_q      <= 8'h00;
                        irq_stat_q[1] <= 1'b1;
                        acl_st_q      <= ACL_IDLE;
                    end
                end

                default: acl_st_q <= ACL_IDLE;
            endcase
        end
    end

    // Suppress unused-signal warnings on shadow-only control bits
    always_comb begin
        if (&{1'b0, reg_addr[1:0], irq_mask_q[2], w_xydir_q[6], w_xydir_q[5], w_xydir_q[3], w_xfer_dis_q[7:1]}) begin
        end
    end

endmodule
