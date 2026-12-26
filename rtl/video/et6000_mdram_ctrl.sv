// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 120.000 MHz 4-bank 64-byte fine-interleaved GPIO SDR SDRAM controller with
// 12-M10K on-chip MoSys MD908-style multi-bank cache, write-combining ring,
// and Priority-0 dual-clock CRT/SVGA scanout + H_blank hardware sprite engine.
//
// Memory structures (12 M10Ks total):
//   - 2 M10Ks (256 x 64): Dual-clock scanout line FIFO (clk_vram -> clk_vga)
//   - 2 M10Ks (256 x 80): Dual-clock 64-bit write-combining ring (clk_cpu -> clk_vram)
//   - 8 M10Ks (1024 x 64): 32-bank x 256 B XOR-hashed write-through row & prefetch cache
//
// References:
//   - Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996)
//   - MoSys MD908 Multibank DRAM (MDRAM) Datasheet (1996)
//   - Winbond W9825G6KH-6 & Alliance AS4C32M16SB-6TIN SDR SDRAM Datasheets

module et6000_mdram_ctrl
    import et6000_pkg::*;
#(
    parameter int unsigned INIT_WAIT_CLKS  = 12200, // >= 100 us at 120.0 MHz
    parameter int unsigned REF_PERIOD_CLKS = 930,   // <= 7.8125 us per row at 120.0 MHz
    parameter int unsigned CAS_LATENCY     = 3      // 2 or 3 (3 universal 120/133 MHz dual-rank)
) (
    input  logic         clk_cpu,
    input  logic         clk_vram,
    input  logic         clk_vram_cap,
    input  logic         clk_vga,
    input  logic         rst,
    output logic         init_done,

    // Host / Fastpath / Legacy VGA / Option ROM Port (clk_cpu, 23-bit byte space:
    // 0x00_0000..0x3F_FFFF = 4 MB MDRAM, 0x40_0000..0x40_FFFF = 64 KB Option ROM)
    input  logic         host_mem_valid,
    input  logic         host_mem_we,
    input  logic         host_mem_bypass_wc,
    input  logic [22:3]  host_mem_qw_addr,
    input  logic [63:0]  host_mem_wdata,
    input  logic [7:0]   host_mem_be,
    input  logic         wc_flush_req,
    output logic         host_mem_ready,
    output logic         host_mem_rvalid,
    output logic [63:0]  host_mem_rdata,
    output logic         wc_busy,

    // ET6000 ACL 2D Accelerator Port (clk_cpu, 4 MB MDRAM space, cache-coherent)
    input  logic         acl_mem_valid,
    input  logic         acl_mem_we,
    input  logic [21:3]  acl_mem_qw_addr,
    input  logic [63:0]  acl_mem_wdata,
    input  logic [7:0]   acl_mem_be,
    output logic         acl_mem_ready,
    output logic         acl_mem_rvalid,
    output logic [63:0]  acl_mem_rdata,

    // Priority-0 Scanout & H_blank 16-Byte Hardware Sprite Request Port (clk_vram)
    input  logic         scan_req_valid,
    input  logic         scan_req_is_spr,
    input  logic [18:0]  scan_req_qw_addr,
    input  logic [3:0]   scan_req_len_qw,
    input  logic         scan_fifo_rst_vram,
    output logic         scan_req_ready,
    output logic [8:0]   scan_fifo_used_vram,

    // Scanout 256x64 M10K FIFO Pop & 128-bit Sprite Line Output (clk_vga)
    input  logic         scan_fifo_rd_en,
    input  logic         scan_fifo_rst_vga,
    output logic [63:0]  scan_fifo_rdata,
    output logic         scan_fifo_not_empty,
    output logic [127:0] spr_line_data,

    // External 16-bit SDR SDRAM Pads (clk_vram IOE registered)
    output logic         sdram_cke,
    output logic [12:0]  sdram_a,
    output logic [1:0]   sdram_ba,
    output logic [15:0]  sdram_dq_o,
    output logic         sdram_dq_oe,
    input  logic [15:0]  sdram_dq_i,
    output logic         sdram_dqml,
    output logic         sdram_dqmh,
    output logic         sdram_ncs,
    output logic         sdram_ncas,
    output logic         sdram_nras,
    output logic         sdram_nwe
);

    // JEDEC SDR SDRAM {nRAS, nCAS, nWE} command encodings (nCS driven separately for dual-rank)
    localparam logic [2:0] RAS_CAS_NOP = 3'b111;
    localparam logic [2:0] RAS_CAS_ACT = 3'b011;
    localparam logic [2:0] RAS_CAS_RD  = 3'b101;
    localparam logic [2:0] RAS_CAS_WR  = 3'b100;
    localparam logic [2:0] RAS_CAS_PRE = 3'b010;
    localparam logic [2:0] RAS_CAS_REF = 3'b001;
    localparam logic [2:0] RAS_CAS_MRS = 3'b000;

    // Mode Register: A9=1 (WB=1 single-location write), A[6:4]=CL, A3=0 (Seq), A[2:0]=011 (BL=8)
    localparam logic [12:0] MODE_REG = {3'b000, 1'b1, 2'b00, CAS_LATENCY[2:0], 1'b0, 3'b011};

    // Read capture tap aligned to dq_in_fab_q (dq_in_q @ 2+CL, dq_in_cap_q @ 3+CL, dq_in_fab_q @ 4+CL)
    localparam int unsigned RD_PIPE_TAP = CAS_LATENCY + 4;
    localparam int unsigned RD_PIPE_LEN = RD_PIPE_TAP + 1;

    // -------------------------------------------------------------------------
    // Helper functions (Gray CDC + 32-bank XOR hash)
    // -------------------------------------------------------------------------
    function automatic logic [8:0] bin2gray9(input logic [8:0] b);
        return b ^ {1'b0, b[8:1]};
    endfunction

    function automatic logic [8:0] gray2bin9(input logic [8:0] g);
        logic [8:0] b;
        b[8] = g[8];
        for (int i = 7; i >= 0; i = i - 1) begin
            b[i] = b[i + 1] ^ g[i];
        end
        return b;
    endfunction

    function automatic logic [4:0] mdram_bank_hash(input logic [17:8] addr_mid);
        return addr_mid[12:8] ^ addr_mid[17:13];
    endfunction

    function automatic logic [1:0] first_active_hw(input logic [2:0] mask_lo);
        if (mask_lo[0])      return 2'd0;
        else if (mask_lo[1]) return 2'd1;
        else if (mask_lo[2]) return 2'd2;
        else                 return 2'd3;
    endfunction

    // -------------------------------------------------------------------------
    // Reset & init_done synchronizers (*_meta1* matches PentiumPC.sdc false_path)
    // -------------------------------------------------------------------------
    logic rst_vram_meta1_q, rst_vram_meta2_q;
    logic rst_vga_meta1_q,  rst_vga_meta2_q;

    always_ff @(posedge clk_vram) begin
        rst_vram_meta1_q <= rst;
        rst_vram_meta2_q <= rst_vram_meta1_q;
    end

    always_ff @(posedge clk_vga) begin
        rst_vga_meta1_q <= rst;
        rst_vga_meta2_q <= rst_vga_meta1_q;
    end

    wire rst_vram = rst_vram_meta2_q;
    wire rst_vga  = rst_vga_meta2_q;

    logic init_done_vram_q;
    logic init_done_cpu_meta1_q, init_done_cpu_meta2_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            init_done_cpu_meta1_q <= 1'b0;
            init_done_cpu_meta2_q <= 1'b0;
        end else begin
            init_done_cpu_meta1_q <= init_done_vram_q;
            init_done_cpu_meta2_q <= init_done_cpu_meta1_q;
        end
    end

    assign init_done = init_done_cpu_meta2_q;

    // =========================================================================
    // 1. 2-M10K (256 x 64) Dual-Clock Scanout Burst FIFO + 128-bit Sprite CDC
    // =========================================================================
    (* ramstyle = "M10K, no_rw_check" *) logic [63:0] scan_fifo_ram [0:255];

    logic        scan_fifo_we;
    logic [63:0] scan_fifo_wdata;
    logic [8:0]  scan_wr_ptr_vram_q;
    logic [8:0]  scan_wr_gray_vram_q;
    logic [8:0]  scan_alloc_ptr_vram_q;
    logic [8:0]  scan_fifo_used_q;
    logic        scan_used_urg_q;

    logic [8:0]  scan_rd_ptr_vga_q;
    logic [8:0]  scan_rd_gray_vga_q;
    logic [63:0] scan_fifo_rdata_q;

    always_ff @(posedge clk_vram) begin
        if (scan_fifo_we) begin
            scan_fifo_ram[scan_wr_ptr_vram_q[7:0]] <= scan_fifo_wdata;
        end
    end

    always_ff @(posedge clk_vga) begin
        scan_fifo_rdata_q <= scan_fifo_ram[scan_rd_ptr_vga_q[7:0]];
    end

    assign scan_fifo_rdata = scan_fifo_rdata_q;

    // Gray pointer CDC: clk_vga <-> clk_vram
    logic [8:0] scan_rd_gray_vram_meta1_q, scan_rd_gray_vram_meta2_q;
    logic [8:0] scan_rd_bin_vram_q;
    logic [8:0] scan_wr_gray_vga_meta1_q,  scan_wr_gray_vga_meta2_q;
    logic [1:0] scan_rst_tail_vga_q;

    always_ff @(posedge clk_vram) begin
        if (rst_vram || scan_fifo_rst_vram) begin
            scan_rd_gray_vram_meta1_q <= 9'd0;
            scan_rd_gray_vram_meta2_q <= 9'd0;
            scan_rd_bin_vram_q        <= 9'd0;
        end else begin
            scan_rd_gray_vram_meta1_q <= scan_rd_gray_vga_q;
            scan_rd_gray_vram_meta2_q <= scan_rd_gray_vram_meta1_q;
            scan_rd_bin_vram_q        <= gray2bin9(scan_rd_gray_vram_meta2_q);
        end
    end

    wire do_scan_pop = scan_fifo_rd_en && !scan_fifo_rst_vga && scan_fifo_not_empty;

    always_ff @(posedge clk_vga) begin
        if (rst_vga || scan_fifo_rst_vga) begin
            scan_wr_gray_vga_meta1_q <= 9'd0;
            scan_wr_gray_vga_meta2_q <= 9'd0;
            scan_rd_ptr_vga_q        <= 9'd0;
            scan_rd_gray_vga_q       <= 9'd0;
            scan_rst_tail_vga_q      <= 2'b11;
        end else begin
            scan_wr_gray_vga_meta1_q <= scan_wr_gray_vram_q;
            scan_wr_gray_vga_meta2_q <= scan_wr_gray_vga_meta1_q;
            scan_rst_tail_vga_q      <= {scan_rst_tail_vga_q[0], 1'b0};
            if (do_scan_pop) begin
                scan_rd_ptr_vga_q  <= scan_rd_ptr_vga_q + 9'd1;
                scan_rd_gray_vga_q <= bin2gray9(scan_rd_ptr_vga_q + 9'd1);
            end
        end
    end

    assign scan_fifo_not_empty = !scan_fifo_rst_vga && !scan_rst_tail_vga_q[1] &&
                                 (scan_rd_gray_vga_q != scan_wr_gray_vga_meta2_q);

    // Sprite 128-bit line CDC (clk_vram -> clk_vga)
    logic [127:0] spr_hold_vram_q;
    logic         spr_tog_vram_q;
    logic         spr_tog_vga_meta1_q, spr_tog_vga_meta2_q, spr_tog_vga_seen_q;
    logic [127:0] spr_line_vga_q;

    always_ff @(posedge clk_vga) begin
        if (rst_vga) begin
            spr_tog_vga_meta1_q <= 1'b0;
            spr_tog_vga_meta2_q <= 1'b0;
            spr_tog_vga_seen_q  <= 1'b0;
            spr_line_vga_q      <= 128'd0;
        end else begin
            spr_tog_vga_meta1_q <= spr_tog_vram_q;
            spr_tog_vga_meta2_q <= spr_tog_vga_meta1_q;
            if (spr_tog_vga_meta2_q != spr_tog_vga_seen_q) begin
                spr_tog_vga_seen_q <= spr_tog_vga_meta2_q;
                spr_line_vga_q     <= spr_hold_vram_q;
            end
        end
    end

    assign spr_line_data = spr_line_vga_q;

    // =========================================================================
    // 2. 2-M10K (256 x 80) Dual-Clock Write-Combining Burst Ring
    //    Entry[79]=1: SET_PAGE {1'b1, 65'd0, page_hi[22:9]}
    //    Entry[79]=0: WRITE_QW {1'b0, wt_hit, qw_lo[8:3], be[7:0], wdata[63:0]}
    // =========================================================================
    (* ramstyle = "M10K, no_rw_check" *) logic [79:0] wc_ring_ram [0:255];

    logic        wc_ring_we;
    logic [7:0]  wc_ring_waddr;
    logic [79:0] wc_ring_wdata;
    logic [7:0]  wc_ring_raddr;
    logic [79:0] wc_ring_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (wc_ring_we) begin
            wc_ring_ram[wc_ring_waddr] <= wc_ring_wdata;
        end
    end

    always_ff @(posedge clk_vram) begin
        wc_ring_rdata_q <= wc_ring_ram[wc_ring_raddr];
    end

    // =========================================================================
    // 3. 8-M10K (1024 x 64) 32-Bank XOR-Hashed Write-Through MoSys MDRAM Cache
    //    Port B (clk_vram): BL=8 burst refill + WC byte-masked write-through
    //    Port A (clk_cpu):  1-cycle reset-free 64-bit qword read
    // =========================================================================
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b0 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b1 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b2 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b3 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b4 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b5 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b6 [0:1023];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] mdram_b7 [0:1023];

    logic [7:0]  mdram_vram_we;
    logic [9:0]  mdram_vram_waddr;
    logic [63:0] mdram_vram_wdata;

    logic [9:0]  mdram_cpu_raddr;
    logic [7:0]  mdram_r0_q, mdram_r1_q, mdram_r2_q, mdram_r3_q;
    logic [7:0]  mdram_r4_q, mdram_r5_q, mdram_r6_q, mdram_r7_q;

    always_ff @(posedge clk_vram) begin
        if (mdram_vram_we[0]) mdram_b0[mdram_vram_waddr] <= mdram_vram_wdata[7:0];
        if (mdram_vram_we[1]) mdram_b1[mdram_vram_waddr] <= mdram_vram_wdata[15:8];
        if (mdram_vram_we[2]) mdram_b2[mdram_vram_waddr] <= mdram_vram_wdata[23:16];
        if (mdram_vram_we[3]) mdram_b3[mdram_vram_waddr] <= mdram_vram_wdata[31:24];
        if (mdram_vram_we[4]) mdram_b4[mdram_vram_waddr] <= mdram_vram_wdata[39:32];
        if (mdram_vram_we[5]) mdram_b5[mdram_vram_waddr] <= mdram_vram_wdata[47:40];
        if (mdram_vram_we[6]) mdram_b6[mdram_vram_waddr] <= mdram_vram_wdata[55:48];
        if (mdram_vram_we[7]) mdram_b7[mdram_vram_waddr] <= mdram_vram_wdata[63:56];
    end

    always_ff @(posedge clk_cpu) begin
        mdram_r0_q <= mdram_b0[mdram_cpu_raddr];
        mdram_r1_q <= mdram_b1[mdram_cpu_raddr];
        mdram_r2_q <= mdram_b2[mdram_cpu_raddr];
        mdram_r3_q <= mdram_b3[mdram_cpu_raddr];
        mdram_r4_q <= mdram_b4[mdram_cpu_raddr];
        mdram_r5_q <= mdram_b5[mdram_cpu_raddr];
        mdram_r6_q <= mdram_b6[mdram_cpu_raddr];
        mdram_r7_q <= mdram_b7[mdram_cpu_raddr];
    end

    wire [63:0] mdram_cpu_rdata = {mdram_r7_q, mdram_r6_q, mdram_r5_q, mdram_r4_q,
                                   mdram_r3_q, mdram_r2_q, mdram_r1_q, mdram_r0_q};

    // =========================================================================
    // 4. clk_cpu Front-End: 2-Way Qword Coalescer, MLAB 32-Bank Tags & Prefetcher
    // =========================================================================
    // Mirrored dual-MLAB tag arrays (2 MLABs = 20 ALMs, 0 M10Ks) with 1-cycle deferred
    // write + combinational bypass:
    //   - tag_in_mlab: dedicated to incoming host/ACL bank lookup (zero path to sub_v FFs)
    //   - tag_bg_mlab: dedicated to registered rd_pend_bank_q / pf_eval_bank_q lookup
    (* ramstyle = "MLAB, no_rw_check" *) logic [14:0] tag_in_mlab [0:31]; // qw_addr[22:8]
    (* ramstyle = "MLAB, no_rw_check" *) logic [14:0] tag_bg_mlab [0:31]; // qw_addr[22:8]
    logic        tag_wr_v_q;
    logic [4:0]  tag_wr_bank_q;
    logic [14:0] tag_wr_data_q;
    logic [3:0]  tag_wr_clr_mask_q;

    always_ff @(posedge clk_cpu) begin
        if (tag_wr_v_q) begin
            tag_in_mlab[tag_wr_bank_q] <= tag_wr_data_q;
            tag_bg_mlab[tag_wr_bank_q] <= tag_wr_data_q;
        end
    end

    logic [3:0]  sub_v_cpu_q [0:31]; // 4 x 64 B sub-lines per 256 B bank

    // WC ring pointers & CDC
    logic [8:0]  wc_wr_ptr_cpu_q;
    logic [8:0]  wc_wr_gray_cpu_q;
    logic [8:0]  wc_done_gray_vram_q;
    logic [8:0]  wc_done_gray_cpu_meta1_q, wc_done_gray_cpu_meta2_q;
    logic        wc_ring_has_space_q;

    wire [8:0] wc_done_bin_nxt = gray2bin9(wc_done_gray_cpu_meta2_q);
    wire [8:0] wc_wr_ptr_nxt   = wc_ring_we ? (wc_wr_ptr_cpu_q + 9'd1) : wc_wr_ptr_cpu_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            wc_done_gray_cpu_meta1_q <= 9'd0;
            wc_done_gray_cpu_meta2_q <= 9'd0;
            wc_ring_has_space_q      <= 1'b1;
        end else begin
            wc_done_gray_cpu_meta1_q <= wc_done_gray_vram_q;
            wc_done_gray_cpu_meta2_q <= wc_done_gray_cpu_meta1_q;
            wc_ring_has_space_q      <= ((wc_wr_ptr_nxt - wc_done_bin_nxt) <= 9'd250);
        end
    end

    // Front-end qword coalescer state
    logic        wc_cur_v_q;
    logic        wc_cur_wt_q;
    logic [22:3] wc_cur_qw_q;
    logic [63:0] wc_cur_data_q;
    logic [7:0]  wc_cur_be_q;
    logic        wc_ring_page_v_q;
    logic [22:9] wc_ring_page_q;
    logic [5:0]  wc_idle_cnt_q;
    logic [31:0] wc_touched_bank_q;

    wire wc_all_drained_cpu = !wc_cur_v_q && (wc_wr_gray_cpu_q == wc_done_gray_cpu_meta2_q);
    assign wc_busy          = !wc_all_drained_cpu;

    // Demand read miss & background prefetch CDC channels (clk_cpu <-> clk_vram)
    logic        rd_req_tog_cpu_q;
    logic        rd_req_bypass_cpu_q;
    logic [22:3] rd_req_qw_cpu_q;

    logic        rd_crit_tog_vram_q;
    logic [63:0] rd_crit_data_vram_q;
    logic        rd_done_tog_vram_q;

    logic        rd_crit_tog_cpu_meta1_q, rd_crit_tog_cpu_meta2_q;
    logic        rd_done_tog_cpu_meta1_q, rd_done_tog_cpu_meta2_q;

    logic        pf_req_tog_cpu_q;
    logic [21:6] pf_req_sub_cpu_q; // 64 B sub-line address in 4 MB MDRAM
    logic        pf_done_tog_vram_q;
    logic        pf_done_tog_cpu_meta1_q, pf_done_tog_cpu_meta2_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            rd_crit_tog_cpu_meta1_q <= 1'b0;
            rd_crit_tog_cpu_meta2_q <= 1'b0;
            rd_done_tog_cpu_meta1_q <= 1'b0;
            rd_done_tog_cpu_meta2_q <= 1'b0;
            pf_done_tog_cpu_meta1_q <= 1'b0;
            pf_done_tog_cpu_meta2_q <= 1'b0;
        end else begin
            rd_crit_tog_cpu_meta1_q <= rd_crit_tog_vram_q;
            rd_crit_tog_cpu_meta2_q <= rd_crit_tog_cpu_meta1_q;
            rd_done_tog_cpu_meta1_q <= rd_done_tog_vram_q;
            rd_done_tog_cpu_meta2_q <= rd_done_tog_cpu_meta1_q;
            pf_done_tog_cpu_meta1_q <= pf_done_tog_vram_q;
            pf_done_tog_cpu_meta2_q <= pf_done_tog_cpu_meta1_q;
        end
    end

    typedef enum logic [1:0] {
        CPU_RD_IDLE      = 2'd0,
        CPU_RD_WAIT_PREP = 2'd1,
        CPU_RD_WAIT_CRIT = 2'd2
    } cpu_rd_st_e;

    cpu_rd_st_e  cpu_rd_st_q;
    logic        rd_is_acl_q;
    logic        rd_bypass_q;
    logic [22:3] rd_pend_qw_q;
    logic [4:0]  rd_pend_bank_q;

    // Background fill tracking (validates sub-line when rd_done / pf_done arrives)
    logic        fill_pend_q;
    logic        fill_killed_q;
    logic [4:0]  fill_bank_q;
    logic [1:0]  fill_sub_q;

    logic        pf_pend_q;
    logic        pf_killed_q;
    logic [4:0]  pf_bank_q;
    logic [1:0]  pf_sub_q;

    // Registered idle-cycle +64 B / +128 B sequential prefetch candidate evaluator
    logic        pf_eval_v_q;
    logic [21:6] pf_eval_sub_addr_q;
    logic [4:0]  pf_eval_bank_q;
    logic [4:0]  pf_eval_src_bank_q;
    logic        pf_eval_allow_same_q;
    logic        pf_eval_can_step2_q;

    logic        host_hit_rvalid_q;
    logic        acl_hit_rvalid_q;
    logic        host_miss_rvalid_q;
    logic        acl_miss_rvalid_q;
    logic [63:0] miss_rdata_cpu_q;

    wire rd_vram_busy_cpu = (rd_req_tog_cpu_q != rd_done_tog_cpu_meta2_q);
    wire pf_vram_busy_cpu = (pf_req_tog_cpu_q != pf_done_tog_cpu_meta2_q);

    // Arbitrate host_mem (Priority 0) > acl_mem (Priority 1) on clk_cpu
    wire         in_is_host  = host_mem_valid;
    wire         in_is_acl   = !host_mem_valid && acl_mem_valid;
    wire         cpu_has_req = host_mem_valid || acl_mem_valid;
    wire         in_wr_req   = (in_is_host && host_mem_we) || (in_is_acl && acl_mem_we);
    wire         in_rd_req   = (in_is_host && !host_mem_we) || (in_is_acl && !acl_mem_we);
    wire         in_rd_byp   = in_is_host && host_mem_bypass_wc;
    wire [22:3]  in_qw_addr  = in_is_host ? host_mem_qw_addr : {1'b0, acl_mem_qw_addr};
    wire [63:0]  in_wdata    = in_is_host ? host_mem_wdata   : acl_mem_wdata;
    wire [7:0]   in_be       = in_is_host ? host_mem_be      : acl_mem_be;

    wire [4:0]   in_bank     = mdram_bank_hash(in_qw_addr[17:8]);
    wire [1:0]   in_sub      = in_qw_addr[7:6];

    // Dedicated incoming tag/valid port (in_bank) vs registered background port (tag_bg_idx)
    wire         use_pend_lk   = (cpu_rd_st_q == CPU_RD_WAIT_PREP);
    wire         use_pf_lk     = (cpu_rd_st_q == CPU_RD_IDLE) && !cpu_has_req;

    wire [14:0]  tag_in_raw    = tag_in_mlab[in_bank];
    wire         tag_in_byp    = tag_wr_v_q && (tag_wr_bank_q == in_bank);
    wire [14:0]  tag_in_val    = tag_in_byp ? tag_wr_data_q : tag_in_raw;
    wire [3:0]   sub_v_in_raw  = sub_v_cpu_q[in_bank];
    wire [3:0]   sub_v_in_rd   = tag_in_byp ? (sub_v_in_raw & ~tag_wr_clr_mask_q) : sub_v_in_raw;
    wire         wc_dirty_in   = wc_touched_bank_q[in_bank];
    wire         tag_eq_in     = (tag_in_val == in_qw_addr[22:8]);

    wire         in_cache_hit  = !in_rd_byp &&
                                 sub_v_in_rd[in_sub] &&
                                 tag_eq_in &&
                                 (!wc_dirty_in || wc_all_drained_cpu);

    wire [4:0]   tag_bg_idx    = use_pend_lk ? rd_pend_bank_q : pf_eval_bank_q;
    wire [14:0]  tag_bg_raw    = tag_bg_mlab[tag_bg_idx];
    wire         tag_bg_byp    = tag_wr_v_q && (tag_wr_bank_q == tag_bg_idx);
    wire [14:0]  tag_bg_val    = tag_bg_byp ? tag_wr_data_q : tag_bg_raw;
    wire [3:0]   sub_v_bg_raw  = sub_v_cpu_q[tag_bg_idx];
    wire [3:0]   sub_v_bg_rd   = tag_bg_byp ? (sub_v_bg_raw & ~tag_wr_clr_mask_q) : sub_v_bg_raw;
    wire         wc_dirty_pend = wc_touched_bank_q[rd_pend_bank_q];
    wire         tag_eq_pend   = (tag_bg_val == rd_pend_qw_q[22:8]);

    wire         pend_cache_hit = !rd_bypass_q &&
                                  sub_v_bg_rd[rd_pend_qw_q[7:6]] &&
                                  tag_eq_pend &&
                                  (!wc_dirty_pend || wc_all_drained_cpu);

    wire [4:0]   mdram_rd_bank   = use_pend_lk ? rd_pend_bank_q    : in_bank;
    wire [4:0]   mdram_rd_qw_lo  = use_pend_lk ? rd_pend_qw_q[7:3] : in_qw_addr[7:3];
    assign       mdram_cpu_raddr = {mdram_rd_bank, mdram_rd_qw_lo};

    // WC coalescer push / header decisions
    wire cur_needs_hdr  = wc_cur_v_q && (!wc_ring_page_v_q || (wc_cur_qw_q[22:9] != wc_ring_page_q));
    wire in_same_qw     = wc_cur_v_q && (in_qw_addr == wc_cur_qw_q);
    wire in_wr_can_take = init_done_cpu_meta2_q && (cpu_rd_st_q == CPU_RD_IDLE) &&
                          ((in_be == 8'h00) ||
                           !wc_cur_v_q ||
                           in_same_qw ||
                           (!cur_needs_hdr && wc_ring_has_space_q));

    wire wr_fire        = in_wr_req && in_wr_can_take;
    wire rd_accept_idle = init_done_cpu_meta2_q && (cpu_rd_st_q == CPU_RD_IDLE) && in_rd_req;

    // Write-through hit evaluated on dedicated tag_in_mlab port when wr_fire accepts a qword
    wire in_wt_hit      = tag_eq_in &&
                          (sub_v_in_rd[in_sub] ||
                           (fill_pend_q && (in_bank == fill_bank_q) && (in_sub == fill_sub_q)));

    assign host_mem_ready  = in_is_host && (host_mem_we ? in_wr_can_take : rd_accept_idle);
    assign acl_mem_ready   = in_is_acl  && (acl_mem_we  ? in_wr_can_take : rd_accept_idle);

    assign host_mem_rvalid = host_hit_rvalid_q || host_miss_rvalid_q;
    assign acl_mem_rvalid  = acl_hit_rvalid_q  || acl_miss_rvalid_q;
    assign host_mem_rdata  = host_hit_rvalid_q ? mdram_cpu_rdata : miss_rdata_cpu_q;
    assign acl_mem_rdata   = acl_hit_rvalid_q  ? mdram_cpu_rdata : miss_rdata_cpu_q;

    // Registered-source WC flush trigger
    wire wc_flush_trig = wc_flush_req ||
                         (cpu_rd_st_q == CPU_RD_WAIT_PREP) ||
                         (wc_idle_cnt_q >= 6'd4);

    // Combinational WC ring write port signals (wdata driven 100% from registered wc_cur_*_q FFs)
    logic do_push_hdr_cur;
    logic do_push_data_cur;

    always_comb begin
        do_push_hdr_cur  = 1'b0;
        do_push_data_cur = 1'b0;

        if (cur_needs_hdr && wc_ring_has_space_q) begin
            do_push_hdr_cur = 1'b1;
        end else if (wc_cur_v_q && !cur_needs_hdr && wc_ring_has_space_q) begin
            if (wr_fire && (in_be != 8'h00) && !in_same_qw) begin
                do_push_data_cur = 1'b1;
            end else if (!wr_fire && wc_flush_trig) begin
                do_push_data_cur = 1'b1;
            end
        end

        wc_ring_we    = do_push_hdr_cur || do_push_data_cur;
        wc_ring_waddr = wc_wr_ptr_cpu_q[7:0];
        if (do_push_hdr_cur) begin
            wc_ring_wdata = {1'b1, 65'd0, wc_cur_qw_q[22:9]};
        end else begin
            wc_ring_wdata = {1'b0, wc_cur_wt_q, wc_cur_qw_q[8:3], wc_cur_be_q, wc_cur_data_q};
        end
    end

    wire fill_just_done = fill_pend_q && !rd_vram_busy_cpu;

    wire [14:0] pf_eval_tag      = {1'b0, pf_eval_sub_addr_q[21:8]};
    wire [1:0]  pf_eval_sub      = pf_eval_sub_addr_q[7:6];
    wire        pf_eval_tag_same = (sub_v_bg_rd != 4'b0000) && (tag_bg_val == pf_eval_tag);
    wire        pf_eval_hit      = sub_v_bg_rd[pf_eval_sub] && (tag_bg_val == pf_eval_tag);
    wire        pf_eval_bank_ok  = (pf_eval_bank_q != pf_eval_src_bank_q) ||
                                   pf_eval_allow_same_q ||
                                   pf_eval_tag_same;
    wire [21:6] pf_step2_sub     = pf_eval_sub_addr_q + 16'd1;
    wire [21:6] in_nxt1_sub_addr = in_qw_addr[21:6] + 16'd1;
    wire [21:6] pend_nxt1_sub    = rd_pend_qw_q[21:6] + 16'd1;
    wire [21:6] fill_nxt1_sub    = rd_req_qw_cpu_q[21:6] + 16'd1;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            tag_wr_v_q           <= 1'b0;
            tag_wr_bank_q        <= 5'd0;
            tag_wr_data_q        <= 15'd0;
            tag_wr_clr_mask_q    <= 4'b0000;

            wc_wr_ptr_cpu_q      <= 9'd0;
            wc_wr_gray_cpu_q     <= 9'd0;
            wc_cur_v_q           <= 1'b0;
            wc_cur_wt_q          <= 1'b0;
            wc_cur_qw_q          <= 20'd0;
            wc_cur_data_q        <= 64'd0;
            wc_cur_be_q          <= 8'h00;
            wc_ring_page_v_q     <= 1'b0;
            wc_ring_page_q       <= 14'd0;
            wc_idle_cnt_q        <= 6'd0;
            wc_touched_bank_q    <= 32'd0;

            cpu_rd_st_q          <= CPU_RD_IDLE;
            rd_is_acl_q          <= 1'b0;
            rd_bypass_q          <= 1'b0;
            rd_pend_qw_q         <= 20'd0;
            rd_pend_bank_q       <= 5'd0;
            rd_req_tog_cpu_q     <= 1'b0;
            rd_req_bypass_cpu_q  <= 1'b0;
            rd_req_qw_cpu_q      <= 20'd0;

            fill_pend_q          <= 1'b0;
            fill_killed_q        <= 1'b0;
            fill_bank_q          <= 5'd0;
            fill_sub_q           <= 2'd0;

            pf_req_tog_cpu_q     <= 1'b0;
            pf_req_sub_cpu_q     <= 16'd0;
            pf_pend_q            <= 1'b0;
            pf_killed_q          <= 1'b0;
            pf_bank_q            <= 5'd0;
            pf_sub_q             <= 2'd0;

            pf_eval_v_q          <= 1'b0;
            pf_eval_sub_addr_q   <= 16'd0;
            pf_eval_bank_q       <= 5'd0;
            pf_eval_src_bank_q   <= 5'd0;
            pf_eval_allow_same_q <= 1'b0;
            pf_eval_can_step2_q  <= 1'b0;

            host_hit_rvalid_q    <= 1'b0;
            acl_hit_rvalid_q     <= 1'b0;
            host_miss_rvalid_q   <= 1'b0;
            acl_miss_rvalid_q    <= 1'b0;
            miss_rdata_cpu_q     <= 64'd0;

            for (int b = 0; b < 32; b = b + 1) begin
                sub_v_cpu_q[b] <= 4'b0000;
            end
        end else begin
            tag_wr_v_q         <= 1'b0;
            host_hit_rvalid_q  <= 1'b0;
            acl_hit_rvalid_q   <= 1'b0;
            host_miss_rvalid_q <= 1'b0;
            acl_miss_rvalid_q  <= 1'b0;

            // 0. Commit 1-cycle deferred sub-line valid clear alongside MLAB tag write
            if (tag_wr_v_q && (tag_wr_clr_mask_q != 4'b0000)) begin
                sub_v_cpu_q[tag_wr_bank_q] <= sub_v_cpu_q[tag_wr_bank_q] & ~tag_wr_clr_mask_q;
            end

            // 1. Complete background sub-line demand fill validation
            if (fill_pend_q && !rd_vram_busy_cpu) begin
                fill_pend_q <= 1'b0;
                if (!fill_killed_q) begin
                    sub_v_cpu_q[fill_bank_q][fill_sub_q] <= 1'b1;
                end
            end

            // 2. Complete background next-subline prefetch validation
            if (pf_pend_q && !pf_vram_busy_cpu) begin
                pf_pend_q <= 1'b0;
                if (!pf_killed_q &&
                    !(wr_fire && (in_be != 8'h00) && (in_bank == pf_bank_q) && (in_sub == pf_sub_q))) begin
                    sub_v_cpu_q[pf_bank_q][pf_sub_q] <= 1'b1;
                end
            end

            // 3. WC ring pointer & page tracker update
            if (wc_ring_we) begin
                wc_wr_ptr_cpu_q  <= wc_wr_ptr_cpu_q + 9'd1;
                wc_wr_gray_cpu_q <= bin2gray9(wc_wr_ptr_cpu_q + 9'd1);
                if (do_push_hdr_cur) begin
                    wc_ring_page_v_q <= 1'b1;
                    wc_ring_page_q   <= wc_cur_qw_q[22:9];
                end
            end

            // 4. WC idle timeout & touched-bank mask
            if (wr_fire && (in_be != 8'h00)) begin
                wc_idle_cnt_q              <= 6'd0;
                wc_touched_bank_q[in_bank] <= 1'b1;
                pf_eval_v_q                <= 1'b0;
                if (pf_pend_q && (in_bank == pf_bank_q) && (in_sub == pf_sub_q)) begin
                    pf_killed_q <= 1'b1;
                end
            end else begin
                if (wc_all_drained_cpu) begin
                    wc_touched_bank_q <= 32'd0;
                end
                if (wc_cur_v_q && (wc_idle_cnt_q != 6'd63)) begin
                    wc_idle_cnt_q <= wc_idle_cnt_q + 6'd1;
                end else if (!wc_cur_v_q) begin
                    wc_idle_cnt_q <= 6'd0;
                end
            end

            // 5. Front-end 64-bit qword coalescer update
            if (wr_fire && (in_be != 8'h00)) begin
                if (in_same_qw) begin
                    for (int i = 0; i < 8; i = i + 1) begin
                        if (in_be[i]) begin
                            wc_cur_data_q[i*8 +: 8] <= in_wdata[i*8 +: 8];
                        end
                    end
                    wc_cur_be_q <= wc_cur_be_q | in_be;
                end else begin
                    wc_cur_v_q    <= 1'b1;
                    wc_cur_wt_q   <= in_wt_hit;
                    wc_cur_qw_q   <= in_qw_addr;
                    wc_cur_data_q <= in_wdata;
                    wc_cur_be_q   <= in_be;
                end
            end else if (do_push_data_cur) begin
                wc_cur_v_q <= 1'b0;
            end

            // 6. Read hit / miss / prefetch state machine
            case (cpu_rd_st_q)
                CPU_RD_IDLE: begin
                    if (rd_accept_idle) begin
                        // Unconditionally capture pending fields so lk_cache_hit drives only 4 FFs
                        rd_is_acl_q    <= in_is_acl;
                        rd_bypass_q    <= in_rd_byp;
                        rd_pend_qw_q   <= in_qw_addr;
                        rd_pend_bank_q <= in_bank;

                        if (in_cache_hit) begin
                            host_hit_rvalid_q <= in_is_host;
                            acl_hit_rvalid_q  <= in_is_acl;
                            if (!in_qw_addr[22] && (in_qw_addr[21:6] != 16'hFFFF)) begin
                                pf_eval_v_q          <= 1'b1;
                                pf_eval_sub_addr_q   <= in_nxt1_sub_addr;
                                pf_eval_bank_q       <= mdram_bank_hash(in_nxt1_sub_addr[17:8]);
                                pf_eval_src_bank_q   <= in_bank;
                                pf_eval_allow_same_q <= (in_qw_addr[5:3] == 3'd7);
                                pf_eval_can_step2_q  <= (in_qw_addr[21:6] < 16'hFFFE);
                            end
                        end else begin
                            pf_eval_v_q <= 1'b0;
                            cpu_rd_st_q <= CPU_RD_WAIT_PREP;
                        end
                    end else if (fill_just_done && !fill_killed_q &&
                                 !rd_req_qw_cpu_q[22] && (rd_req_qw_cpu_q[21:6] != 16'hFFFF)) begin
                        pf_eval_v_q          <= 1'b1;
                        pf_eval_sub_addr_q   <= fill_nxt1_sub;
                        pf_eval_bank_q       <= mdram_bank_hash(fill_nxt1_sub[17:8]);
                        pf_eval_src_bank_q   <= fill_bank_q;
                        pf_eval_allow_same_q <= 1'b1;
                        pf_eval_can_step2_q  <= 1'b0;
                    end else if (use_pf_lk && pf_eval_v_q) begin
                        // Idle-cycle background +64 B / +128 B sequential prefetch evaluator
                        if (!wc_all_drained_cpu) begin
                            pf_eval_v_q <= 1'b0;
                        end else if (pf_eval_hit) begin
                            if (pf_eval_can_step2_q) begin
                                pf_eval_sub_addr_q  <= pf_step2_sub;
                                pf_eval_bank_q      <= mdram_bank_hash(pf_step2_sub[17:8]);
                                pf_eval_can_step2_q <= 1'b0;
                            end else begin
                                pf_eval_v_q <= 1'b0;
                            end
                        end else if (!pf_eval_bank_ok) begin
                            pf_eval_v_q <= 1'b0;
                        end else if (!rd_vram_busy_cpu && !pf_vram_busy_cpu &&
                                     !fill_pend_q && !pf_pend_q) begin
                            tag_wr_v_q        <= 1'b1;
                            tag_wr_bank_q     <= pf_eval_bank_q;
                            tag_wr_data_q     <= pf_eval_tag;
                            tag_wr_clr_mask_q <= pf_eval_tag_same ? 4'b0000 : 4'b1111;
                            pf_pend_q         <= 1'b1;
                            pf_killed_q       <= 1'b0;
                            pf_bank_q         <= pf_eval_bank_q;
                            pf_sub_q          <= pf_eval_sub;
                            pf_req_sub_cpu_q  <= pf_eval_sub_addr_q;
                            pf_req_tog_cpu_q  <= ~pf_req_tog_cpu_q;
                            pf_eval_v_q       <= 1'b0;
                        end
                    end
                end

                CPU_RD_WAIT_PREP: begin
                    if (pend_cache_hit && !(fill_pend_q && rd_vram_busy_cpu)) begin
                        // Hit immediately after write-through WC drain or prior sub-line fill
                        host_hit_rvalid_q <= !rd_is_acl_q;
                        acl_hit_rvalid_q  <=  rd_is_acl_q;
                        cpu_rd_st_q       <= CPU_RD_IDLE;
                        if (!rd_pend_qw_q[22] && (rd_pend_qw_q[21:6] != 16'hFFFF)) begin
                            pf_eval_v_q          <= 1'b1;
                            pf_eval_sub_addr_q   <= pend_nxt1_sub;
                            pf_eval_bank_q       <= mdram_bank_hash(pend_nxt1_sub[17:8]);
                            pf_eval_src_bank_q   <= rd_pend_bank_q;
                            pf_eval_allow_same_q <= 1'b1;
                            pf_eval_can_step2_q  <= (rd_pend_qw_q[21:6] < 16'hFFFE);
                        end
                    end else if (wc_all_drained_cpu && !rd_vram_busy_cpu && !pf_vram_busy_cpu &&
                                 !fill_pend_q && !pf_pend_q) begin
                        // Launch critical-qword-first demand read on clk_vram
                        if (!rd_bypass_q) begin
                            tag_wr_v_q        <= 1'b1;
                            tag_wr_bank_q     <= rd_pend_bank_q;
                            tag_wr_data_q     <= rd_pend_qw_q[22:8];
                            tag_wr_clr_mask_q <= ((sub_v_bg_rd == 4'b0000) || !tag_eq_pend)
                                                 ? 4'b1111
                                                 : (4'b0001 << rd_pend_qw_q[7:6]);
                            fill_pend_q       <= 1'b1;
                            fill_killed_q     <= 1'b0;
                            fill_bank_q       <= rd_pend_bank_q;
                            fill_sub_q        <= rd_pend_qw_q[7:6];
                        end
                        rd_req_bypass_cpu_q <= rd_bypass_q;
                        rd_req_qw_cpu_q     <= rd_pend_qw_q;
                        rd_req_tog_cpu_q    <= ~rd_req_tog_cpu_q;
                        cpu_rd_st_q         <= CPU_RD_WAIT_CRIT;
                    end
                end

                CPU_RD_WAIT_CRIT: begin
                    if (rd_crit_tog_cpu_meta2_q == rd_req_tog_cpu_q) begin
                        miss_rdata_cpu_q   <= rd_crit_data_vram_q;
                        host_miss_rvalid_q <= !rd_is_acl_q;
                        acl_miss_rvalid_q  <=  rd_is_acl_q;
                        cpu_rd_st_q        <= CPU_RD_IDLE;
                        if (fill_just_done && !fill_killed_q &&
                            !rd_req_qw_cpu_q[22] && (rd_req_qw_cpu_q[21:6] != 16'hFFFF)) begin
                            pf_eval_v_q          <= 1'b1;
                            pf_eval_sub_addr_q   <= fill_nxt1_sub;
                            pf_eval_bank_q       <= mdram_bank_hash(fill_nxt1_sub[17:8]);
                            pf_eval_src_bank_q   <= fill_bank_q;
                            pf_eval_allow_same_q <= 1'b1;
                            pf_eval_can_step2_q  <= 1'b0;
                        end
                    end
                end

                default: cpu_rd_st_q <= CPU_RD_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 5. clk_vram Back-End: 4-Bank Open-Page Interleaved BL=8 / WB=1 SDRAM Engine
    // =========================================================================

    // Synchronize clk_cpu WC write Gray pointer, demand read toggle, and prefetch toggle
    logic [8:0] wc_wr_gray_vram_meta1_q, wc_wr_gray_vram_meta2_q;
    logic       rd_req_tog_vram_meta1_q, rd_req_tog_vram_meta2_q, rd_req_seen_vram_q;
    logic       pf_req_tog_vram_meta1_q, pf_req_tog_vram_meta2_q, pf_req_seen_vram_q;

    always_ff @(posedge clk_vram) begin
        if (rst_vram) begin
            wc_wr_gray_vram_meta1_q <= 9'd0;
            wc_wr_gray_vram_meta2_q <= 9'd0;
            rd_req_tog_vram_meta1_q <= 1'b0;
            rd_req_tog_vram_meta2_q <= 1'b0;
            pf_req_tog_vram_meta1_q <= 1'b0;
            pf_req_tog_vram_meta2_q <= 1'b0;
        end else begin
            wc_wr_gray_vram_meta1_q <= wc_wr_gray_cpu_q;
            wc_wr_gray_vram_meta2_q <= wc_wr_gray_vram_meta1_q;
            rd_req_tog_vram_meta1_q <= rd_req_tog_cpu_q;
            rd_req_tog_vram_meta2_q <= rd_req_tog_vram_meta1_q;
            pf_req_tog_vram_meta1_q <= pf_req_tog_cpu_q;
            pf_req_tog_vram_meta2_q <= pf_req_tog_vram_meta1_q;
        end
    end

    // 2-stage WC M10K prefetch skid on clk_vram (zero combinational path from wc_pop_head to M10K)
    logic [8:0]  wc_rd_ptr_vram_q;
    logic [8:0]  wc_rd_gray_vram_q;
    logic [8:0]  wc_done_ptr_vram_q;
    logic        wc_mem_rd_pend_q;
    logic        wc_head_v_q;
    logic        wc_head_chain_ok_q;
    logic [79:0] wc_head_data_q;
    logic        wc_skid_v_q;
    logic        wc_skid_chain_ok_q;
    logic [79:0] wc_skid_data_q;
    logic        wc_pop_head;

    wire wc_ring_not_empty_vram = (wc_rd_gray_vram_q != wc_wr_gray_vram_meta2_q);
    wire wc_issue_m10k_rd       = wc_ring_not_empty_vram &&
                                  !(wc_head_v_q && (wc_skid_v_q || wc_mem_rd_pend_q));
    wire wc_rdata_chain_ok      = !wc_ring_rdata_q[79] && (|wc_ring_rdata_q[71:64]);

    assign wc_ring_raddr = wc_rd_ptr_vram_q[7:0];

    always_ff @(posedge clk_vram) begin
        if (rst_vram) begin
            wc_rd_ptr_vram_q   <= 9'd0;
            wc_rd_gray_vram_q  <= 9'd0;
            wc_mem_rd_pend_q   <= 1'b0;
            wc_head_v_q        <= 1'b0;
            wc_head_chain_ok_q <= 1'b0;
            wc_head_data_q     <= 80'd0;
            wc_skid_v_q        <= 1'b0;
            wc_skid_chain_ok_q <= 1'b0;
            wc_skid_data_q     <= 80'd0;
        end else begin
            wc_mem_rd_pend_q <= wc_issue_m10k_rd;

            if (wc_issue_m10k_rd) begin
                wc_rd_ptr_vram_q  <= wc_rd_ptr_vram_q + 9'd1;
                wc_rd_gray_vram_q <= bin2gray9(wc_rd_ptr_vram_q + 9'd1);
            end

            if (wc_pop_head) begin
                if (wc_skid_v_q) begin
                    wc_head_v_q        <= 1'b1;
                    wc_head_chain_ok_q <= wc_skid_chain_ok_q;
                    wc_head_data_q     <= wc_skid_data_q;
                    wc_skid_v_q        <= 1'b0;
                end else if (wc_mem_rd_pend_q) begin
                    wc_head_v_q        <= 1'b1;
                    wc_head_chain_ok_q <= wc_rdata_chain_ok;
                    wc_head_data_q     <= wc_ring_rdata_q;
                end else begin
                    wc_head_v_q        <= 1'b0;
                end
            end else if (wc_mem_rd_pend_q) begin
                if (!wc_head_v_q) begin
                    wc_head_v_q        <= 1'b1;
                    wc_head_chain_ok_q <= wc_rdata_chain_ok;
                    wc_head_data_q     <= wc_ring_rdata_q;
                end else begin
                    wc_skid_v_q        <= 1'b1;
                    wc_skid_chain_ok_q <= wc_rdata_chain_ok;
                    wc_skid_data_q     <= wc_ring_rdata_q;
                end
            end
        end
    end

    // 1-deep Priority-0 Scanout / Sprite command staging queue on clk_vram
    logic        scan_pend_v_q;
    logic        scan_pend_spr_q;
    logic [18:0] scan_pend_qw_q;
    logic [2:0]  scan_pend_rem_q;
    logic        scan_pend_end_odd_q;
    logic        scan_pend_len1_q;
    logic        scan_launch_ack;

    assign scan_req_ready = init_done_vram_q && !scan_fifo_rst_vram && !scan_pend_v_q;

    wire       scan_accept_now = scan_req_valid && scan_req_ready;
    wire [3:0] scan_in_slen    = (scan_req_len_qw == 4'd0) ? 4'd1 : scan_req_len_qw;
    wire [3:0] scan_in_span    = (scan_in_slen - 4'd1) + {3'd0, scan_req_qw_addr[0]};
    wire [8:0] scan_alloc_nxt  = (scan_accept_now && !scan_req_is_spr)
                                 ? (scan_alloc_ptr_vram_q + {5'd0, scan_in_slen})
                                 : scan_alloc_ptr_vram_q;
    wire [8:0] scan_used_nxt   = scan_alloc_nxt - scan_rd_bin_vram_q;

    assign scan_fifo_used_vram = scan_fifo_rst_vram ? 9'd0 : scan_fifo_used_q;

    // Read return tag & data assembly pipeline
    typedef enum logic [1:0] {
        RD_DST_NONE  = 2'd0,
        RD_DST_SCAN  = 2'd1,
        RD_DST_SPR   = 2'd2,
        RD_DST_MDRAM = 2'd3
    } rd_dst_e;

    typedef struct packed {
        logic       valid;
        rd_dst_e    dst;
        logic [2:0] beat;       // 0..7 within BL=8
        logic       keep_qw;    // For SCAN (push to FIFO) or MDRAM (write to M10K)
        logic       is_crit;    // Pulse rd_crit_tog on beat 3 or 7
        logic       is_last_qw; // Pulse rd_done_tog / pf_done_tog / spr_tog
        logic       is_pf;      // 1 = prefetch done, 0 = demand done
        logic [9:0] mdram_idx;  // {bank[4:0], sub[1:0], qw_idx[2:0]}
    } rd_tag_t;

    rd_tag_t     rd_pipe_q [0:RD_PIPE_LEN-1];
    logic        rd_emit_v;
    rd_tag_t     rd_emit_tag;
    logic        scan_drop_inflight_q;
    logic [47:0] rd_asm48_q;

    // 4-bank open-page tracking & JEDEC timing counters
    logic [3:0]  bank_open_q;
    logic [10:0] bank_row_q      [0:3];
    logic [1:0]  bank_trcd_q     [0:3];
    logic [1:0]  bank_trp_q      [0:3];
    logic [3:0]  bank_pre_wait_q [0:3];
    logic        trrd_cnt_q;
    logic [4:0]  rd_to_wr_wait_q;
    logic        wr_to_rd_wait_q;

    // Refresh timer & debt counter
    logic [11:0] ref_timer_q;
    logic [3:0]  ref_pend_q;

    // Main clk_vram SDRAM FSM
    typedef enum logic [4:0] {
        VR_INIT_WAIT   = 5'd0,
        VR_INIT_R0_PRE = 5'd1,
        VR_INIT_R0_REF = 5'd2,
        VR_INIT_R0_MRS = 5'd3,
        VR_INIT_R1_CS  = 5'd4,
        VR_INIT_R1_PRE = 5'd5,
        VR_INIT_R1_REF = 5'd6,
        VR_INIT_R1_MRS = 5'd7,
        VR_INIT_DONE   = 5'd8,
        VR_ARB         = 5'd9,
        VR_RD_CMD      = 5'd10,
        VR_RD_GAP      = 5'd11,
        VR_WC_PREP     = 5'd12,
        VR_WC_STREAM   = 5'd13,
        VR_REF_PRE     = 5'd14,
        VR_REF_R0      = 5'd15,
        VR_REF_R1_CS   = 5'd16,
        VR_REF_R1      = 5'd17,
        VR_REF_EXIT    = 5'd18
    } vram_st_e;

    (* syn_encoding = "one-hot" *) vram_st_e vr_st_q;
    logic [15:0] vr_wait_q;
    logic [3:0]  vr_init_refs_q;

    // Active BL=8 read burst state
    rd_dst_e     rd_job_dst_q;
    logic        rd_job_is_pf_q;
    logic        rd_job_bypass_q;
    logic [22:4] rd_cur_pair_q;
    logic [22:4] rd_next_pair_q;
    logic [2:0]  rd_bl8_rem_q;     // Remaining BL=8 bursts AFTER rd_cur_pair_q (0..4)
    logic        rd_first_bl8_q;
    logic        rd_start_odd_q;
    logic        rd_end_odd_q;
    logic        rd_single_len1_q;
    logic        rd_crit_qw_odd_q; // Requested critical qw[3] (odd vs even qword in BL=8)
    logic [4:0]  rd_mdram_bank_q;
    logic [1:0]  rd_mdram_sub_q;
    logic [2:0]  rd_gap_cnt_q;
    logic        rd_inflight_tag_v_q;
    rd_tag_t     rd_inflight_tag_q;

    // Active WC write state
    logic [22:9] wc_page_hi_q;
    logic [22:3] wc_cur_vram_qw_q;
    logic [63:0] wc_cur_vram_data_q;
    logic [7:0]  wc_cur_vram_be_q;
    logic [3:0]  wc_hw_mask_q;
    logic        wc_wt_pend_q;
    logic [9:0]  wc_wt_idx_q;

    // Fabric launch & 2-stage capture FFs (same-clock cross-die hop on clk_vram_cap -> local CDC to clk_vram)
    (* preserve *) logic [15:0] dq_in_cap_q;
    (* preserve *) logic [15:0] dq_in_fab_q;
    (* preserve *) logic        cmd_cke_q;
    (* preserve *) logic [12:0] cmd_a_q;
    (* preserve *) logic [1:0]  cmd_ba_q;
    (* preserve *) logic [15:0] cmd_dq_o_q;
    (* preserve *) logic        cmd_dq_oe_q;
    (* preserve *) logic        cmd_dqml_q;
    (* preserve *) logic        cmd_dqmh_q;
    (* preserve *) logic        cmd_ncs_q;
    (* preserve *) logic        cmd_nras_q;
    (* preserve *) logic        cmd_ncas_q;
    (* preserve *) logic        cmd_nwe_q;

    // IOE pad registers (pure FF -> IOE pad transfer, 100% IOE packing)
    (* altera_attribute = "-name FAST_INPUT_REGISTER ON" *)         logic [15:0] dq_in_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        cke_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [12:0] a_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [1:0]  ba_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [15:0] dq_o_q;
    (* altera_attribute = "-name FAST_OUTPUT_ENABLE_REGISTER ON" *) logic        dq_oe_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        dqml_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        dqmh_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        ncs_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        nras_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        ncas_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        nwe_q;

    logic        nxt_cke;
    logic [12:0] nxt_a;
    logic [1:0]  nxt_ba;
    logic [15:0] nxt_dq_o;
    logic        nxt_dq_oe;
    logic        nxt_dqml;
    logic        nxt_dqmh;
    logic        nxt_ncs;
    logic [2:0]  nxt_ras_cas;

    always_ff @(posedge clk_vram_cap) begin
        dq_in_q     <= sdram_dq_i;
        dq_in_cap_q <= dq_in_q;
    end

    always_ff @(posedge clk_vram) begin
        cmd_cke_q   <= nxt_cke;
        cmd_a_q     <= nxt_a;
        cmd_ba_q    <= nxt_ba;
        cmd_dq_o_q  <= nxt_dq_o;
        cmd_dq_oe_q <= nxt_dq_oe;
        cmd_dqml_q  <= nxt_dqml;
        cmd_dqmh_q  <= nxt_dqmh;
        cmd_ncs_q   <= nxt_ncs;
        cmd_nras_q  <= nxt_ras_cas[2];
        cmd_ncas_q  <= nxt_ras_cas[1];
        cmd_nwe_q   <= nxt_ras_cas[0];

        dq_in_fab_q <= dq_in_cap_q;
        cke_q       <= cmd_cke_q;
        a_q         <= cmd_a_q;
        ba_q        <= cmd_ba_q;
        dq_o_q      <= cmd_dq_o_q;
        dq_oe_q     <= cmd_dq_oe_q;
        dqml_q      <= cmd_dqml_q;
        dqmh_q      <= cmd_dqmh_q;
        ncs_q       <= cmd_ncs_q;
        nras_q      <= cmd_nras_q;
        ncas_q      <= cmd_ncas_q;
        nwe_q       <= cmd_nwe_q;
    end

    assign sdram_cke   = cke_q;
    assign sdram_a     = a_q;
    assign sdram_ba    = ba_q;
    assign sdram_dq_o  = dq_o_q;
    assign sdram_dq_oe = dq_oe_q;
    assign sdram_dqml  = dqml_q;
    assign sdram_dqmh  = dqmh_q;
    assign sdram_ncs   = ncs_q;
    assign sdram_nras  = nras_q;
    assign sdram_ncas  = ncas_q;
    assign sdram_nwe   = nwe_q;

    // Pre-computed open-row match per bank for active WC 512 B page
    logic [3:0] wc_page_row_hit;
    always_comb begin
        for (int b = 0; b < 4; b = b + 1) begin
            wc_page_row_hit[b] = bank_open_q[b] && (bank_row_q[b] == wc_page_hi_q[22:12]);
        end
    end

    wire wc_last_hw = (wc_hw_mask_q == 4'b0001) ||
                      (wc_hw_mask_q == 4'b0010) ||
                      (wc_hw_mask_q == 4'b0100) ||
                      (wc_hw_mask_q == 4'b1000);

    // Pending work requests at VR_ARB (2-tier scanout watermark: urgent < 176 qw = 1,408 B
    // leaves > 600 B safety margin above underflow at 1024x768x32@60 while guaranteeing
    // H_blank drain bandwidth for CPU/WC writes on every scanline)
    wire req_p0_scan = scan_pend_v_q && !scan_fifo_rst_vram;
    wire req_p0_urg  = req_p0_scan && (scan_pend_spr_q || scan_used_urg_q);
    wire req_p1_rd   = (rd_req_tog_vram_meta2_q != rd_req_seen_vram_q);
    wire req_p2_wc   = wc_head_v_q;
    wire req_p3_pf   = (pf_req_tog_vram_meta2_q != pf_req_seen_vram_q) && !req_p2_wc && !wc_ring_not_empty_vram;
    wire req_ref_urg = (ref_pend_q >= 4'd4);
    wire req_ref_any = (ref_pend_q != 4'd0);

    // Read return tap output (`dq_in_fab_q` valid here!)
    wire rd_tap_valid = rd_pipe_q[RD_PIPE_TAP].valid;
    wire [63:0] rd_assembled_qw = {dq_in_fab_q, rd_asm48_q};

    // Port B write multiplex for 8x M10K MDRAM cache (mutually exclusive: RD tap vs WC write-through)
    wire mdram_rd_fill_we = rd_tap_valid &&
                            (rd_pipe_q[RD_PIPE_TAP].dst == RD_DST_MDRAM) &&
                            (rd_pipe_q[RD_PIPE_TAP].beat[1:0] == 2'd3) &&
                            rd_pipe_q[RD_PIPE_TAP].keep_qw;

    wire do_wc_wt_now     = (rd_to_wr_wait_q == 5'd0) && !mdram_rd_fill_we && wc_wt_pend_q;

    always_comb begin
        if (mdram_rd_fill_we) begin
            mdram_vram_we    = 8'hFF;
            mdram_vram_waddr = rd_pipe_q[RD_PIPE_TAP].mdram_idx;
            mdram_vram_wdata = rd_assembled_qw;
        end else if (do_wc_wt_now) begin
            mdram_vram_we    = wc_cur_vram_be_q;
            mdram_vram_waddr = wc_wt_idx_q;
            mdram_vram_wdata = wc_cur_vram_data_q;
        end else begin
            mdram_vram_we    = 8'h00;
            mdram_vram_waddr = 10'd0;
            mdram_vram_wdata = 64'd0;
        end
    end

    // Scanout FIFO write strobe from read return tap
    assign scan_fifo_we    = rd_tap_valid &&
                             (rd_pipe_q[RD_PIPE_TAP].dst == RD_DST_SCAN) &&
                             (rd_pipe_q[RD_PIPE_TAP].beat[1:0] == 2'd3) &&
                             rd_pipe_q[RD_PIPE_TAP].keep_qw &&
                             !scan_fifo_rst_vram &&
                             !scan_drop_inflight_q;
    assign scan_fifo_wdata = rd_assembled_qw;

    // Combinational next-pad-register & per-bank control outputs for clk_vram FSM
    logic [3:0]  cmd_bank_act, cmd_bank_pre, cmd_bank_rd, cmd_bank_wr;
    logic        cmd_do_act, cmd_do_pre_all, cmd_do_rd, cmd_do_wr;
    logic [10:0] cmd_row;
    logic [15:0] cmd_wdata;

    always_comb begin
        nxt_cke         = !rst_vram;
        nxt_ncs         = 1'b0;
        nxt_ras_cas     = RAS_CAS_NOP;
        nxt_a           = {2'b00, cmd_a_q[10:0]};
        nxt_ba          = cmd_ba_q;
        nxt_dq_o        = cmd_dq_o_q;
        nxt_dq_oe       = 1'b0;
        nxt_dqml        = 1'b0;
        nxt_dqmh        = 1'b0;

        cmd_bank_act    = 4'b0000;
        cmd_bank_pre    = 4'b0000;
        cmd_bank_rd     = 4'b0000;
        cmd_bank_wr     = 4'b0000;
        cmd_do_pre_all  = 1'b0;
        cmd_row         = 11'd0;
        cmd_wdata       = 16'd0;

        wc_pop_head     = 1'b0;
        scan_launch_ack = 1'b0;
        rd_emit_v       = 1'b0;
        rd_emit_tag     = '0;

        if (rst_vram) begin
            nxt_cke     = 1'b0;
            nxt_ncs     = 1'b0;
            nxt_ras_cas = RAS_CAS_NOP;
            nxt_a       = 13'h1800;
            nxt_ba      = 2'd0;
            nxt_dq_o    = 16'd0;
            nxt_dq_oe   = 1'b0;
            nxt_dqml    = 1'b1;
            nxt_dqmh    = 1'b1;
        end else begin
            case (vr_st_q)
                VR_INIT_WAIT: begin
                    nxt_a    = 13'h1800;
                    nxt_dqml = 1'b1;
                    nxt_dqmh = 1'b1;
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_PRE;
                        nxt_a       = 13'h0400; // A10=1: Precharge All Rank 0
                    end
                end

                VR_INIT_R0_PRE: begin
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_REF;
                    end
                end

                VR_INIT_R0_REF: begin
                    if (vr_wait_q == 16'd0) begin
                        if (vr_init_refs_q == 4'd0) begin
                            nxt_ras_cas = RAS_CAS_MRS;
                            nxt_ba      = 2'b00;
                            nxt_a       = MODE_REG;
                        end else begin
                            nxt_ras_cas = RAS_CAS_REF;
                        end
                    end
                end

                VR_INIT_R0_MRS: begin
                    // Keep nCS=0 during Rank-0 tMRD; pre-assert nCS=1 on transition
                    if (vr_wait_q == 16'd0) begin
                        nxt_ncs = 1'b1;
                    end
                end

                VR_INIT_R1_CS: begin
                    // Rank 1 nCS=1 pre-asserted >= 1 full clock before Rank-1 PRE ALL
                    nxt_ncs = 1'b1;
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_PRE;
                        nxt_a       = 13'h0400;
                    end
                end

                VR_INIT_R1_PRE: begin
                    nxt_ncs = 1'b1;
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_REF;
                    end
                end

                VR_INIT_R1_REF: begin
                    nxt_ncs = 1'b1;
                    if (vr_wait_q == 16'd0) begin
                        if (vr_init_refs_q == 4'd0) begin
                            nxt_ras_cas = RAS_CAS_MRS;
                            nxt_ba      = 2'b00;
                            nxt_a       = MODE_REG;
                        end else begin
                            nxt_ras_cas = RAS_CAS_REF;
                        end
                    end
                end

                VR_INIT_R1_MRS: begin
                    // Hold nCS=1 throughout Rank-1 tMRD, then return nCS=0 in VR_INIT_DONE
                    nxt_ncs = 1'b1;
                end

                VR_INIT_DONE: begin
                    nxt_ncs = 1'b0;
                end

                VR_ARB: begin
                    if (req_ref_urg) begin
                        // Defer command to VR_REF_PRE / VR_REF_R0
                    end else if (req_p0_urg) begin
                        scan_launch_ack = 1'b1;
                    end else if (req_p1_rd) begin
                        // Demand read launched in sequential block
                    end else if (req_p2_wc) begin
                        wc_pop_head = 1'b1;
                    end else if (req_p0_scan) begin
                        scan_launch_ack = 1'b1;
                    end
                end

                VR_RD_CMD: begin
                    automatic logic [1:0]  r_ba  = rd_cur_pair_q[7:6];
                    automatic logic [10:0] r_row = rd_cur_pair_q[22:12];
                    automatic logic [8:0]  r_col = {rd_cur_pair_q[11:8], rd_cur_pair_q[5:4], 3'b000};

                    cmd_row = r_row;
                    for (int b = 0; b < 4; b = b + 1) begin
                        if (r_ba == 2'(b)) begin
                            if (!bank_open_q[b]) begin
                                if ((bank_trp_q[b] == 2'd0) && !trrd_cnt_q) begin
                                    cmd_bank_act[b] = 1'b1;
                                end
                            end else if (bank_row_q[b] == r_row) begin
                                if ((bank_trcd_q[b] == 2'd0) && !wr_to_rd_wait_q) begin
                                    cmd_bank_rd[b] = 1'b1;
                                end
                            end else begin
                                if (bank_pre_wait_q[b] == 4'd0) begin
                                    cmd_bank_pre[b] = 1'b1;
                                end
                            end
                        end
                    end

                    if (|cmd_bank_rd) begin
                        automatic logic keep_lo;

                        nxt_ras_cas = RAS_CAS_RD;
                        nxt_ba      = r_ba;
                        nxt_a       = {2'b00, 1'b0, 1'b0, r_col}; // A12:11=00, A10=0, A9=0

                        if (rd_job_dst_q == RD_DST_SCAN) begin
                            keep_lo = rd_first_bl8_q ? !rd_start_odd_q : 1'b1;
                        end else if (rd_job_dst_q == RD_DST_SPR) begin
                            keep_lo = 1'b1;
                        end else begin
                            keep_lo = !rd_job_bypass_q;
                        end

                        rd_emit_v              = 1'b1;
                        rd_emit_tag.valid      = 1'b1;
                        rd_emit_tag.dst        = rd_job_dst_q;
                        rd_emit_tag.beat       = 3'd0;
                        rd_emit_tag.keep_qw    = keep_lo;
                        rd_emit_tag.is_crit    = (rd_job_dst_q == RD_DST_MDRAM) && !rd_job_is_pf_q &&
                                                 rd_first_bl8_q && !rd_crit_qw_odd_q;
                        rd_emit_tag.is_last_qw = 1'b0;
                        rd_emit_tag.is_pf      = rd_job_is_pf_q;
                        rd_emit_tag.mdram_idx  = {rd_mdram_bank_q, rd_mdram_sub_q, rd_cur_pair_q[5:4], 1'b0};
                    end else if (|cmd_bank_pre) begin
                        nxt_ras_cas = RAS_CAS_PRE;
                        nxt_ba      = r_ba;
                        nxt_a       = 13'h0000; // A10=0: Precharge single bank r_ba
                    end else if (|cmd_bank_act) begin
                        nxt_ras_cas = RAS_CAS_ACT;
                        nxt_ba      = r_ba;
                        nxt_a       = {2'b00, r_row};
                    end
                end

                VR_RD_GAP: begin
                    // Overlap next-bank PRE/ACT behind current bank's 7-clock BL=8 burst!
                    if (rd_bl8_rem_q != 3'd0) begin
                        automatic logic [1:0]  nb     = rd_next_pair_q[7:6];
                        automatic logic [10:0] nrow   = rd_next_pair_q[22:12];
                        automatic logic [1:0]  cur_ba = rd_cur_pair_q[7:6];
                        cmd_row = nrow;
                        if (nb != cur_ba) begin
                            for (int b = 0; b < 4; b = b + 1) begin
                                if (nb == 2'(b)) begin
                                    if (!bank_open_q[b]) begin
                                        if ((bank_trp_q[b] == 2'd0) && !trrd_cnt_q) begin
                                            cmd_bank_act[b] = 1'b1;
                                        end
                                    end else if (bank_row_q[b] != nrow) begin
                                        if (bank_pre_wait_q[b] == 4'd0) begin
                                            cmd_bank_pre[b] = 1'b1;
                                        end
                                    end
                                end
                            end
                            if (|cmd_bank_pre) begin
                                nxt_ras_cas = RAS_CAS_PRE;
                                nxt_ba      = nb;
                                nxt_a       = 13'h0000;
                            end else if (|cmd_bank_act) begin
                                nxt_ras_cas = RAS_CAS_ACT;
                                nxt_ba      = nb;
                                nxt_a       = {2'b00, nrow};
                            end
                        end
                    end
                end

                VR_WC_PREP: begin
                    automatic logic [1:0]  w_ba  = wc_cur_vram_qw_q[7:6];
                    automatic logic [10:0] w_row = wc_cur_vram_qw_q[22:12];
                    cmd_row = w_row;
                    for (int b = 0; b < 4; b = b + 1) begin
                        if (w_ba == 2'(b)) begin
                            if (!bank_open_q[b]) begin
                                if ((bank_trp_q[b] == 2'd0) && !trrd_cnt_q) begin
                                    cmd_bank_act[b] = 1'b1;
                                end
                            end else if (bank_row_q[b] != w_row) begin
                                if (bank_pre_wait_q[b] == 4'd0) begin
                                    cmd_bank_pre[b] = 1'b1;
                                end
                            end
                        end
                    end
                    if (|cmd_bank_act) begin
                        nxt_ras_cas = RAS_CAS_ACT;
                        nxt_ba      = w_ba;
                        nxt_a       = {2'b00, w_row};
                    end else if (|cmd_bank_pre) begin
                        nxt_ras_cas = RAS_CAS_PRE;
                        nxt_ba      = w_ba;
                        nxt_a       = 13'h0000;
                    end
                end

                VR_WC_STREAM: begin
                    automatic logic [1:0] w_ba = wc_cur_vram_qw_q[7:6];
                    automatic logic [1:0] hw   = first_active_hw(wc_hw_mask_q[2:0]);
                    automatic logic [1:0] hw_be= wc_cur_vram_be_q[hw*2 +: 2];
                    automatic logic [1:0] dqm  = ~hw_be;
                    automatic logic [8:0] wcol = {wc_cur_vram_qw_q[11:8], wc_cur_vram_qw_q[5:3], hw};

                    for (int b = 0; b < 4; b = b + 1) begin
                        if ((w_ba == 2'(b)) && (bank_trcd_q[b] == 2'd0) && (rd_to_wr_wait_q == 5'd0)) begin
                            cmd_bank_wr[b] = 1'b1;
                        end
                    end

                    if (|cmd_bank_wr) begin
                        cmd_wdata   = wc_cur_vram_data_q[hw*16 +: 16];

                        nxt_ras_cas = RAS_CAS_WR;
                        nxt_ba      = w_ba;
                        nxt_a       = {dqm, 1'b0, 1'b0, wcol}; // A[12:11]=DQM, A10=0, A9=0
                        nxt_dq_o    = cmd_wdata;
                        nxt_dq_oe   = 1'b1;
                        nxt_dqml    = dqm[0];
                        nxt_dqmh    = dqm[1];

                        // Chain next sequential/same-row WC qword with 0 bubble cycles!
                        if (wc_last_hw &&
                            (!wc_wt_pend_q || do_wc_wt_now) &&
                            !req_p0_urg && !req_ref_urg && !req_p1_rd &&
                            wc_head_v_q && wc_head_chain_ok_q) begin
                            wc_pop_head = 1'b1;
                        end
                    end
                end

                VR_REF_PRE: begin
                    if ((bank_pre_wait_q[0] == 4'd0) && (bank_pre_wait_q[1] == 4'd0) &&
                        (bank_pre_wait_q[2] == 4'd0) && (bank_pre_wait_q[3] == 4'd0)) begin
                        cmd_do_pre_all = 1'b1;
                        nxt_ras_cas    = RAS_CAS_PRE;
                        nxt_a          = 13'h0400; // A10=1: Precharge All Rank 0
                    end
                end

                VR_REF_R0: begin
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_REF;
                    end
                end

                VR_REF_R1_CS: begin
                    // Pre-assert Rank 1 nCS=1 >= 1 full clock before Rank-1 REF
                    nxt_ncs = 1'b1;
                    if (vr_wait_q == 16'd0) begin
                        nxt_ras_cas = RAS_CAS_REF;
                    end
                end

                VR_REF_R1: begin
                    nxt_ncs = 1'b1;
                end

                VR_REF_EXIT: begin
                    nxt_ncs = 1'b0;
                end

                default: ;
            endcase
        end

        cmd_do_act = |cmd_bank_act;
        cmd_do_rd  = |cmd_bank_rd;
        cmd_do_wr  = |cmd_bank_wr;
    end

    // Sequential clk_vram state, bank timing timers, and read capture pipeline
    always_ff @(posedge clk_vram) begin
        if (rst_vram) begin
            vr_st_q              <= VR_INIT_WAIT;
            vr_wait_q            <= 16'(INIT_WAIT_CLKS);
            vr_init_refs_q       <= 4'd0;
            init_done_vram_q     <= 1'b0;

            bank_open_q          <= 4'b0000;
            for (int b = 0; b < 4; b = b + 1) begin
                bank_row_q[b]      <= 11'd0;
                bank_trcd_q[b]     <= 2'd0;
                bank_trp_q[b]      <= 2'd0;
                bank_pre_wait_q[b] <= 4'd0;
            end
            trrd_cnt_q           <= 1'b0;
            rd_to_wr_wait_q      <= 5'd0;
            wr_to_rd_wait_q      <= 1'b0;

            ref_timer_q          <= 12'd0;
            ref_pend_q           <= 4'd0;

            scan_pend_v_q         <= 1'b0;
            scan_pend_spr_q       <= 1'b0;
            scan_pend_qw_q        <= 19'd0;
            scan_pend_rem_q       <= 3'd0;
            scan_pend_end_odd_q   <= 1'b0;
            scan_pend_len1_q      <= 1'b0;
            scan_wr_ptr_vram_q    <= 9'd0;
            scan_wr_gray_vram_q   <= 9'd0;
            scan_alloc_ptr_vram_q <= 9'd0;
            scan_fifo_used_q      <= 9'd0;
            scan_used_urg_q       <= 1'b1;
            scan_drop_inflight_q  <= 1'b0;

            spr_hold_vram_q      <= 128'd0;
            spr_tog_vram_q       <= 1'b0;

            rd_req_seen_vram_q   <= 1'b0;
            pf_req_seen_vram_q   <= 1'b0;
            rd_crit_tog_vram_q   <= 1'b0;
            rd_crit_data_vram_q  <= 64'd0;
            rd_done_tog_vram_q   <= 1'b0;
            pf_done_tog_vram_q   <= 1'b0;

            rd_job_dst_q         <= RD_DST_NONE;
            rd_job_is_pf_q       <= 1'b0;
            rd_job_bypass_q      <= 1'b0;
            rd_cur_pair_q        <= 19'd0;
            rd_next_pair_q       <= 19'd0;
            rd_bl8_rem_q         <= 3'd0;
            rd_first_bl8_q       <= 1'b0;
            rd_start_odd_q       <= 1'b0;
            rd_end_odd_q         <= 1'b0;
            rd_single_len1_q     <= 1'b0;
            rd_crit_qw_odd_q     <= 1'b0;
            rd_mdram_bank_q      <= 5'd0;
            rd_mdram_sub_q       <= 2'd0;
            rd_gap_cnt_q         <= 3'd0;
            rd_inflight_tag_v_q  <= 1'b0;
            rd_inflight_tag_q    <= '0;
            rd_asm48_q           <= 48'd0;
            for (int p = 0; p < RD_PIPE_LEN; p = p + 1) begin
                rd_pipe_q[p] <= '0;
            end

            wc_page_hi_q         <= 14'd0;
            wc_cur_vram_qw_q     <= 20'd0;
            wc_cur_vram_data_q   <= 64'd0;
            wc_cur_vram_be_q     <= 8'h00;
            wc_hw_mask_q         <= 4'b0000;
            wc_wt_pend_q         <= 1'b0;
            wc_wt_idx_q          <= 10'd0;
            wc_done_ptr_vram_q   <= 9'd0;
            wc_done_gray_vram_q  <= 9'd0;
        end else begin
            // 1. Decrement per-bank & bus turnaround timers
            for (int b = 0; b < 4; b = b + 1) begin
                if (bank_trcd_q[b] != 2'd0)     bank_trcd_q[b]     <= bank_trcd_q[b] - 2'd1;
                if (bank_trp_q[b] != 2'd0)      bank_trp_q[b]      <= bank_trp_q[b] - 2'd1;
                if (bank_pre_wait_q[b] != 4'd0) bank_pre_wait_q[b] <= bank_pre_wait_q[b] - 4'd1;
            end
            trrd_cnt_q      <= 1'b0;
            wr_to_rd_wait_q <= 1'b0;
            if (rd_to_wr_wait_q != 5'd0) rd_to_wr_wait_q <= rd_to_wr_wait_q - 5'd1;

            // Apply per-bank state transitions from issued SDRAM commands (zero cross-bank muxing)
            for (int b = 0; b < 4; b = b + 1) begin
                if (cmd_bank_act[b]) begin
                    bank_open_q[b]     <= 1'b1;
                    bank_row_q[b]      <= cmd_row;
                    bank_trcd_q[b]     <= 2'd2; // tRCD = 3 clks
                    bank_pre_wait_q[b] <= 4'd5; // tRAS = 6 clks
                end
                if (cmd_bank_pre[b]) begin
                    bank_open_q[b] <= 1'b0;
                    bank_trp_q[b]  <= 2'd2;     // tRP  = 3 clks
                end
                if (cmd_bank_rd[b]) begin
                    bank_pre_wait_q[b] <= 4'd7; // BL=8 non-truncating read-to-precharge
                end
                if (cmd_bank_wr[b]) begin
                    if (bank_pre_wait_q[b] <= 4'd1) begin
                        bank_pre_wait_q[b] <= 4'd1; // tWR = 2 clks
                    end
                end
            end
            if (cmd_do_pre_all) begin
                bank_open_q <= 4'b0000;
                for (int b = 0; b < 4; b = b + 1) begin
                    bank_trp_q[b] <= 2'd2;
                end
            end
            if (cmd_do_act) trrd_cnt_q      <= 1'b1; // tRRD = 2 clks
            if (cmd_do_rd)  rd_to_wr_wait_q <= 5'(CAS_LATENCY + 12);
            if (cmd_do_wr)  wr_to_rd_wait_q <= 1'b1;

            // Clear pending write-through flag once Port B writes mdram_b0..b7
            if (do_wc_wt_now) begin
                wc_wt_pend_q <= 1'b0;
            end

            // 2. Periodic CBR refresh timer
            if (init_done_vram_q) begin
                if (ref_timer_q >= 12'(REF_PERIOD_CLKS - 1)) begin
                    ref_timer_q <= 12'd0;
                    if (ref_pend_q != 4'hF) ref_pend_q <= ref_pend_q + 4'd1;
                end else begin
                    ref_timer_q <= ref_timer_q + 12'd1;
                end
            end

            // Pre-register next BL=8 pair address ahead of VR_RD_GAP lookahead
            rd_next_pair_q <= (rd_job_dst_q == RD_DST_MDRAM)
                              ? {rd_cur_pair_q[22:6], rd_cur_pair_q[5:4] + 2'd1}
                              : (rd_cur_pair_q + 19'd1);

            // 3. Scanout FIFO pointer, registered occupancy & command queue
            if (scan_fifo_rst_vram) begin
                scan_pend_v_q         <= 1'b0;
                scan_wr_ptr_vram_q    <= 9'd0;
                scan_wr_gray_vram_q   <= 9'd0;
                scan_alloc_ptr_vram_q <= 9'd0;
                scan_fifo_used_q      <= 9'd0;
                scan_used_urg_q       <= 1'b1;
                if ((rd_job_dst_q == RD_DST_SCAN) || rd_inflight_tag_v_q) begin
                    scan_drop_inflight_q <= 1'b1;
                end
                for (int p = 0; p < RD_PIPE_LEN; p = p + 1) begin
                    if (rd_pipe_q[p].valid && (rd_pipe_q[p].dst == RD_DST_SCAN)) begin
                        scan_drop_inflight_q <= 1'b1;
                    end
                end
            end else begin
                scan_alloc_ptr_vram_q <= scan_alloc_nxt;
                scan_fifo_used_q      <= scan_used_nxt;
                scan_used_urg_q       <= (scan_fifo_used_q < 9'd176);

                if (scan_fifo_we) begin
                    scan_wr_ptr_vram_q  <= scan_wr_ptr_vram_q + 9'd1;
                    scan_wr_gray_vram_q <= bin2gray9(scan_wr_ptr_vram_q + 9'd1);
                end

                if (scan_accept_now) begin
                    scan_pend_v_q       <= 1'b1;
                    scan_pend_spr_q     <= scan_req_is_spr;
                    scan_pend_qw_q      <= scan_req_qw_addr;
                    scan_pend_rem_q     <= scan_in_span[3:1];
                    scan_pend_end_odd_q <= scan_in_span[0];
                    scan_pend_len1_q    <= (scan_in_slen == 4'd1);
                end else if (scan_launch_ack) begin
                    scan_pend_v_q <= 1'b0;
                end
            end

            // Clear scan_drop_inflight_q once read pipeline has drained all prior scan tags
            if (scan_drop_inflight_q && !scan_fifo_rst_vram && (rd_job_dst_q != RD_DST_SCAN)) begin
                automatic logic any_scan_pipe = rd_inflight_tag_v_q && (rd_inflight_tag_q.dst == RD_DST_SCAN);
                for (int p = 0; p < RD_PIPE_LEN; p = p + 1) begin
                    if (rd_pipe_q[p].valid && (rd_pipe_q[p].dst == RD_DST_SCAN)) begin
                        any_scan_pipe = 1'b1;
                    end
                end
                if (!any_scan_pipe) begin
                    scan_drop_inflight_q <= 1'b0;
                end
            end

            // 4. Advance 8-beat read return tag pipeline & assemble 64-bit qwords
            for (int p = RD_PIPE_LEN - 1; p > 0; p = p - 1) begin
                rd_pipe_q[p] <= rd_pipe_q[p - 1];
            end

            if (rd_emit_v) begin
                rd_pipe_q[0] <= rd_emit_tag;
                // Generate beats 1..7 automatically over the next 7 clocks
                rd_inflight_tag_v_q    <= 1'b1;
                rd_inflight_tag_q      <= rd_emit_tag;
                rd_inflight_tag_q.beat <= 3'd1;
            end else if (rd_inflight_tag_v_q) begin
                automatic rd_tag_t t    = rd_inflight_tag_q;
                automatic logic is_last = (rd_bl8_rem_q == 3'd0);

                if (t.beat == 3'd4) begin
                    // Transition from even qword (beats 0..3) to odd qword (beats 4..7)
                    t.mdram_idx[0] = 1'b1;
                    if (t.dst == RD_DST_SCAN) begin
                        if (rd_first_bl8_q && is_last) begin
                            t.keep_qw = !rd_single_len1_q || rd_start_odd_q;
                        end else if (rd_first_bl8_q) begin
                            t.keep_qw = 1'b1;
                        end else if (is_last) begin
                            t.keep_qw = rd_end_odd_q;
                        end else begin
                            t.keep_qw = 1'b1;
                        end
                    end
                    t.is_crit = (t.dst == RD_DST_MDRAM) && !t.is_pf &&
                                rd_first_bl8_q && rd_crit_qw_odd_q;
                end

                if (t.beat == 3'd7) begin
                    t.is_last_qw        = is_last;
                    rd_inflight_tag_v_q <= 1'b0;
                end else begin
                    t.is_last_qw           = 1'b0;
                    rd_inflight_tag_q      <= t;
                    rd_inflight_tag_q.beat <= t.beat + 3'd1;
                end
                rd_pipe_q[0] <= t;
            end else begin
                rd_pipe_q[0] <= '0;
            end

            // Capture incoming 16-bit SDRAM DQ words at RD_PIPE_TAP
            if (rd_tap_valid) begin
                case (rd_pipe_q[RD_PIPE_TAP].beat[1:0])
                    2'd0: rd_asm48_q[15:0]  <= dq_in_fab_q;
                    2'd1: rd_asm48_q[31:16] <= dq_in_fab_q;
                    2'd2: rd_asm48_q[47:32] <= dq_in_fab_q;
                    2'd3: begin
                        if (rd_pipe_q[RD_PIPE_TAP].dst == RD_DST_SPR) begin
                            if (!rd_pipe_q[RD_PIPE_TAP].beat[2]) begin
                                spr_hold_vram_q[63:0] <= rd_assembled_qw;
                            end else begin
                                spr_hold_vram_q[127:64] <= rd_assembled_qw;
                                spr_tog_vram_q          <= ~spr_tog_vram_q;
                            end
                        end
                        if (rd_pipe_q[RD_PIPE_TAP].is_crit) begin
                            rd_crit_data_vram_q <= rd_assembled_qw;
                            rd_crit_tog_vram_q  <= ~rd_crit_tog_vram_q;
                        end
                        if (rd_pipe_q[RD_PIPE_TAP].is_last_qw &&
                            (rd_pipe_q[RD_PIPE_TAP].dst == RD_DST_MDRAM)) begin
                            if (rd_pipe_q[RD_PIPE_TAP].is_pf) begin
                                pf_done_tog_vram_q <= ~pf_done_tog_vram_q;
                            end else begin
                                rd_done_tog_vram_q <= ~rd_done_tog_vram_q;
                            end
                        end
                    end
                endcase
            end

            // 5. Main SDRAM controller state transitions
            case (vr_st_q)
                VR_INIT_WAIT: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q <= 16'd2; // tRP = 3
                        vr_st_q   <= VR_INIT_R0_PRE;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R0_PRE: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q      <= 16'd8; // tRFC = 9
                        vr_init_refs_q <= 4'd7;  // 8x CBR refresh
                        vr_st_q        <= VR_INIT_R0_REF;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R0_REF: begin
                    if (vr_wait_q == 16'd0) begin
                        if (vr_init_refs_q == 4'd0) begin
                            vr_wait_q <= 16'd2; // tMRD = 3
                            vr_st_q   <= VR_INIT_R0_MRS;
                        end else begin
                            vr_wait_q      <= 16'd8;
                            vr_init_refs_q <= vr_init_refs_q - 4'd1;
                        end
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R0_MRS: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q <= 16'd1; // 2 cycles of pre-asserted nCS=1 before Rank-1 PRE
                        vr_st_q   <= VR_INIT_R1_CS;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R1_CS: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q <= 16'd2; // tRP = 3
                        vr_st_q   <= VR_INIT_R1_PRE;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R1_PRE: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q      <= 16'd8; // tRFC = 9
                        vr_init_refs_q <= 4'd7;
                        vr_st_q        <= VR_INIT_R1_REF;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R1_REF: begin
                    if (vr_wait_q == 16'd0) begin
                        if (vr_init_refs_q == 4'd0) begin
                            vr_wait_q <= 16'd2; // tMRD = 3
                            vr_st_q   <= VR_INIT_R1_MRS;
                        end else begin
                            vr_wait_q      <= 16'd8;
                            vr_init_refs_q <= vr_init_refs_q - 4'd1;
                        end
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_R1_MRS: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_st_q <= VR_INIT_DONE;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_INIT_DONE: begin
                    init_done_vram_q <= 1'b1;
                    vr_st_q          <= VR_ARB;
                end

                VR_ARB: begin
                    if (req_ref_urg) begin
                        if (|bank_open_q) begin
                            vr_st_q <= VR_REF_PRE;
                        end else begin
                            vr_wait_q <= 16'd0;
                            vr_st_q   <= VR_REF_R0;
                        end
                    end else if (req_p0_urg) begin
                        // Priority 0a: Urgent Scanout (<208 qw) or H_blank 16 B hardware sprite fetch
                        if (scan_pend_spr_q) begin
                            rd_job_dst_q     <= RD_DST_SPR;
                            rd_job_is_pf_q   <= 1'b0;
                            rd_job_bypass_q  <= 1'b0;
                            rd_cur_pair_q    <= {1'b0, scan_pend_qw_q[18:1]};
                            rd_bl8_rem_q     <= 3'd0;
                            rd_first_bl8_q   <= 1'b1;
                            rd_start_odd_q   <= 1'b0;
                            rd_end_odd_q     <= 1'b1;
                            rd_single_len1_q <= 1'b0;
                        end else begin
                            rd_job_dst_q     <= RD_DST_SCAN;
                            rd_job_is_pf_q   <= 1'b0;
                            rd_job_bypass_q  <= 1'b0;
                            rd_cur_pair_q    <= {1'b0, scan_pend_qw_q[18:1]};
                            rd_bl8_rem_q     <= scan_pend_rem_q;
                            rd_first_bl8_q   <= 1'b1;
                            rd_start_odd_q   <= scan_pend_qw_q[0];
                            rd_end_odd_q     <= scan_pend_end_odd_q;
                            rd_single_len1_q <= scan_pend_len1_q;
                        end
                        vr_st_q <= VR_RD_CMD;
                    end else if (req_p1_rd) begin
                        // Priority 1: Critical-qword-first Host / ACL Demand Read Miss
                        rd_req_seen_vram_q <= rd_req_tog_vram_meta2_q;
                        rd_job_dst_q       <= RD_DST_MDRAM;
                        rd_job_is_pf_q     <= 1'b0;
                        rd_job_bypass_q    <= rd_req_bypass_cpu_q;
                        rd_cur_pair_q      <= rd_req_qw_cpu_q[22:4];
                        rd_bl8_rem_q       <= rd_req_bypass_cpu_q ? 3'd0 : 3'd3;
                        rd_first_bl8_q     <= 1'b1;
                        rd_crit_qw_odd_q   <= rd_req_qw_cpu_q[3];
                        rd_mdram_bank_q    <= mdram_bank_hash(rd_req_qw_cpu_q[17:8]);
                        rd_mdram_sub_q     <= rd_req_qw_cpu_q[7:6];
                        vr_st_q            <= VR_RD_CMD;
                    end else if (req_p2_wc) begin
                        // Priority 2: Drain 256-entry 80-bit Write-Combining Ring
                        if (wc_head_data_q[79]) begin
                            wc_page_hi_q        <= wc_head_data_q[13:0];
                            wc_done_ptr_vram_q  <= wc_done_ptr_vram_q + 9'd1;
                            wc_done_gray_vram_q <= bin2gray9(wc_done_ptr_vram_q + 9'd1);
                        end else begin
                            automatic logic [22:3] wqw = {wc_page_hi_q, wc_head_data_q[77:72]};
                            automatic logic [7:0]  wbe = wc_head_data_q[71:64];
                            automatic logic [3:0]  hm  = {|wbe[7:6], |wbe[5:4], |wbe[3:2], |wbe[1:0]};
                            wc_cur_vram_qw_q   <= wqw;
                            wc_cur_vram_data_q <= wc_head_data_q[63:0];
                            wc_cur_vram_be_q   <= wbe;
                            wc_hw_mask_q       <= hm;
                            wc_wt_pend_q       <= wc_head_data_q[78];
                            wc_wt_idx_q        <= {mdram_bank_hash(wqw[17:8]), wqw[7:6], wqw[5:3]};
                            if (hm == 4'b0000) begin
                                wc_done_ptr_vram_q  <= wc_done_ptr_vram_q + 9'd1;
                                wc_done_gray_vram_q <= bin2gray9(wc_done_ptr_vram_q + 9'd1);
                            end else if (wc_page_row_hit[wqw[7:6]]) begin
                                vr_st_q <= VR_WC_STREAM;
                            end else begin
                                vr_st_q <= VR_WC_PREP;
                            end
                        end
                    end else if (req_p0_scan) begin
                        // Priority 0b: Top-off Scanout FIFO (208..256 qw)
                        rd_job_dst_q     <= RD_DST_SCAN;
                        rd_job_is_pf_q   <= 1'b0;
                        rd_job_bypass_q  <= 1'b0;
                        rd_cur_pair_q    <= {1'b0, scan_pend_qw_q[18:1]};
                        rd_bl8_rem_q     <= scan_pend_rem_q;
                        rd_first_bl8_q   <= 1'b1;
                        rd_start_odd_q   <= scan_pend_qw_q[0];
                        rd_end_odd_q     <= scan_pend_end_odd_q;
                        rd_single_len1_q <= scan_pend_len1_q;
                        vr_st_q          <= VR_RD_CMD;
                    end else if (req_ref_any) begin
                        if (|bank_open_q) begin
                            vr_st_q <= VR_REF_PRE;
                        end else begin
                            vr_wait_q <= 16'd0;
                            vr_st_q   <= VR_REF_R0;
                        end
                    end else if (req_p3_pf) begin
                        // Priority 3: Speculative Next-Subline (64 B = 4 x BL=8) Prefetch
                        pf_req_seen_vram_q <= pf_req_tog_vram_meta2_q;
                        rd_job_dst_q       <= RD_DST_MDRAM;
                        rd_job_is_pf_q     <= 1'b1;
                        rd_job_bypass_q    <= 1'b0;
                        rd_cur_pair_q      <= {1'b0, pf_req_sub_cpu_q, 2'b00};
                        rd_bl8_rem_q       <= 3'd3;
                        rd_first_bl8_q     <= 1'b1;
                        rd_crit_qw_odd_q   <= 1'b0;
                        rd_mdram_bank_q    <= mdram_bank_hash(pf_req_sub_cpu_q[17:8]);
                        rd_mdram_sub_q     <= pf_req_sub_cpu_q[7:6];
                        vr_st_q            <= VR_RD_CMD;
                    end
                end

                VR_RD_CMD: begin
                    if (cmd_do_rd) begin
                        rd_gap_cnt_q <= 3'd6; // 7 gap clocks (6..0) -> 8 clocks per BL=8
                        vr_st_q      <= VR_RD_GAP;
                    end
                end

                VR_RD_GAP: begin
                    if (rd_gap_cnt_q == 3'd0) begin
                        if (rd_bl8_rem_q == 3'd0) begin
                            rd_job_dst_q <= RD_DST_NONE;
                            vr_st_q      <= VR_ARB;
                        end else begin
                            rd_cur_pair_q  <= rd_next_pair_q;
                            rd_bl8_rem_q   <= rd_bl8_rem_q - 3'd1;
                            rd_first_bl8_q <= 1'b0;
                            vr_st_q        <= VR_RD_CMD;
                        end
                    end else begin
                        rd_gap_cnt_q <= rd_gap_cnt_q - 3'd1;
                    end
                end

                VR_WC_PREP: begin
                    if (cmd_do_act) begin
                        vr_st_q <= VR_WC_STREAM;
                    end
                end

                VR_WC_STREAM: begin
                    if (cmd_do_wr) begin
                        automatic logic [1:0] hw       = first_active_hw(wc_hw_mask_q[2:0]);
                        automatic logic [3:0] rem_mask = wc_hw_mask_q & ~(4'b0001 << hw);
                        if (rem_mask != 4'b0000) begin
                            wc_hw_mask_q <= rem_mask;
                        end else if (!wc_wt_pend_q || do_wc_wt_now) begin
                            // Completed all active halfwords AND Port B write-through!
                            wc_done_ptr_vram_q  <= wc_done_ptr_vram_q + 9'd1;
                            wc_done_gray_vram_q <= bin2gray9(wc_done_ptr_vram_q + 9'd1);
                            if (wc_pop_head) begin
                                automatic logic [22:3] nqw = {wc_page_hi_q, wc_head_data_q[77:72]};
                                automatic logic [7:0]  nbe = wc_head_data_q[71:64];
                                automatic logic [3:0]  nhm = {|nbe[7:6], |nbe[5:4], |nbe[3:2], |nbe[1:0]};
                                wc_cur_vram_qw_q   <= nqw;
                                wc_cur_vram_data_q <= wc_head_data_q[63:0];
                                wc_cur_vram_be_q   <= nbe;
                                wc_hw_mask_q       <= nhm;
                                wc_wt_pend_q       <= wc_head_data_q[78];
                                wc_wt_idx_q        <= {mdram_bank_hash(nqw[17:8]), nqw[7:6], nqw[5:3]};
                                if (wc_page_row_hit[nqw[7:6]]) begin
                                    vr_st_q <= VR_WC_STREAM;
                                end else begin
                                    vr_st_q <= VR_WC_PREP;
                                end
                            end else begin
                                wc_hw_mask_q <= 4'b0000;
                                vr_st_q      <= VR_ARB;
                            end
                        end else begin
                            // Wait for in-flight RD tap to finish Port B before finalizing write-through
                            wc_hw_mask_q <= 4'b0000;
                        end
                    end else if (wc_hw_mask_q == 4'b0000) begin
                        if (!wc_wt_pend_q || do_wc_wt_now) begin
                            wc_done_ptr_vram_q  <= wc_done_ptr_vram_q + 9'd1;
                            wc_done_gray_vram_q <= bin2gray9(wc_done_ptr_vram_q + 9'd1);
                            vr_st_q             <= VR_ARB;
                        end
                    end
                end

                VR_REF_PRE: begin
                    if (cmd_do_pre_all) begin
                        vr_wait_q <= 16'd2; // tRP = 3
                        vr_st_q   <= VR_REF_R0;
                    end
                end

                VR_REF_R0: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q <= 16'd8; // tRFC = 9 on Rank 0
                        vr_st_q   <= VR_REF_R1_CS;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_REF_R1_CS: begin
                    // Note: wait until Rank-0 tRFC finishes, then 1 cycle nCS=1 pre-assert, then Rank-1 REF!
                    if (vr_wait_q == 16'd0) begin
                        vr_wait_q <= 16'd8; // tRFC = 9 on Rank 1
                        vr_st_q   <= VR_REF_R1;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_REF_R1: begin
                    if (vr_wait_q == 16'd0) begin
                        vr_st_q <= VR_REF_EXIT;
                    end else begin
                        vr_wait_q <= vr_wait_q - 16'd1;
                    end
                end

                VR_REF_EXIT: begin
                    if (ref_pend_q != 4'd0) ref_pend_q <= ref_pend_q - 4'd1;
                    vr_st_q <= VR_ARB;
                end

                default: vr_st_q <= VR_ARB;
            endcase
        end
    end

endmodule
