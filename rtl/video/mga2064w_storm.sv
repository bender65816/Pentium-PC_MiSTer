// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Matrox MGA-2064W STORM 64-bit 2D & untextured 3D Gouraud/Z-buffer drawing engine.
// Compact Cyclone V architecture: 1 M10K BFIFO, unified 16x72 M10K read/write burst RAM
// (2 M10Ks), 1 M10K Gouraud/Z DDA + cold DWGREG RAM, single 32-bit DDA ALU (S16.15/S8.15),
// single 24-bit AR adder, channel-serial BUYUV, byte-serial ROP/PLNWT & PW24.
// Reference: Matrox MGA-2064W Developer Specification (10470-MS-0300, Ch. 4).

module mga2064w_storm
    import ddr3_map_pkg::*, mga2064w_00_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic        soft_rst,

    input  logic [1:0]  opmode_dma,
    input  logic        opmode_wr_pulse,

    input  logic        host_wr_valid,
    input  logic        host_wr_is_dmawin,
    input  logic        host_wr_exec,
    input  logic [5:0]  host_wr_reg,
    input  logic [31:0] host_wr_data,
    output logic        host_wr_ready,

    input  logic        idump_rd_valid,
    output logic [31:0] idump_rd_data,
    output logic        idump_rd_ready,

    output logic [5:0]  bfifo_free,
    output logic        bfifo_full,
    output logic        bfifo_empty,
    output logic        dwg_busy,

    output ddr3_req_t   storm_ddr_req,
    input  ddr3_rsp_t   storm_ddr_rsp
);

    // -------------------------------------------------------------------------
    // 1) 32-Entry Reset-Free M10K BFIFO (1 M10K)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [39:0] bfifo_mem [0:31];

    logic [5:0]  bf_wptr_q, bf_rptr_q;
    logic [5:0]  bf_used;
    logic        bf_push, bf_rd_en;
    logic [39:0] bf_push_data, bf_rd_q;

    assign bf_used     = bf_wptr_q - bf_rptr_q;
    assign bfifo_free  = 6'd32 - bf_used;
    assign bfifo_full  = (bf_used == 6'd32);
    assign bfifo_empty = (bf_used == 6'd0);

    always_ff @(posedge clk_cpu) begin
        if (bf_push)  bfifo_mem[bf_wptr_q[4:0]] <= bf_push_data;
        if (bf_rd_en) bf_rd_q <= bfifo_mem[bf_rptr_q[4:0]];
    end

    logic [31:0] dma_hdr_q;
    logic [5:0]  dma_cnt_q;
    logic        host_can_accept, host_fire;

    assign host_can_accept = !bfifo_full || (host_wr_is_dmawin && (
                             ((opmode_dma == 2'b00) && ((dma_cnt_q == 6'd0) || (dma_hdr_q[7:0] == 8'h15) || (dma_hdr_q[7:0] == 8'hFF))) ||
                             ((opmode_dma == 2'b10) && (dma_cnt_q == 6'd0))));
    assign host_wr_ready   = host_can_accept;
    assign host_fire       = pci_ce && host_wr_valid && host_can_accept;

    always_comb begin
        logic [7:0] tag8;
        bf_push = 1'b0;
        tag8    = 8'd0;
        if (host_fire && !soft_rst) begin
            if (!host_wr_is_dmawin) begin
                bf_push = 1'b1;
                tag8    = {host_wr_exec, 1'b0, host_wr_reg};
            end else if (opmode_dma == 2'b00) begin
                if ((dma_cnt_q != 6'd0) && (dma_hdr_q[7:0] != 8'h15) && (dma_hdr_q[7:0] != 8'hFF)) begin
                    bf_push = 1'b1;
                    tag8    = {dma_hdr_q[6], 1'b0, dma_hdr_q[5:0]};
                end
            end else if (opmode_dma == 2'b01) begin
                bf_push = 1'b1;
                tag8    = 8'h40;
            end else if (opmode_dma == 2'b10) begin
                if (dma_cnt_q != 6'd0) begin
                    bf_push = 1'b1;
                    tag8    = dma_hdr_q[0] ? 8'h10 : 8'h91;
                end
            end
        end
        bf_push_data = {tag8, host_wr_data};
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || soft_rst) begin
            bf_wptr_q <= 6'd0;
            dma_cnt_q <= 6'd0;
        end else begin
            if (opmode_wr_pulse) dma_cnt_q <= 6'd0;
            if (bf_push) bf_wptr_q <= bf_wptr_q + 6'd1;
            if (host_fire && host_wr_is_dmawin) begin
                if (opmode_dma == 2'b00)
                    dma_cnt_q <= (dma_cnt_q == 6'd0) ? 6'd4  : (dma_cnt_q - 6'd1);
                else if (opmode_dma == 2'b10)
                    dma_cnt_q <= (dma_cnt_q == 6'd0) ? 6'd32 : (dma_cnt_q - 6'd1);
            end
        end
    end
    always_ff @(posedge clk_cpu) begin
        if (host_fire && host_wr_is_dmawin) begin
            if (opmode_dma == 2'b00)
                dma_hdr_q <= (dma_cnt_q == 6'd0) ? host_wr_data : {8'd0, dma_hdr_q[31:8]};
            else if (opmode_dma == 2'b10)
                dma_hdr_q <= (dma_cnt_q == 6'd0) ? host_wr_data : {1'b0, dma_hdr_q[31:1]};
        end
    end

    // -------------------------------------------------------------------------
    // 2) Unified 16 x 72 Reset-Free M10K Burst RAM (2 M10Ks total: 0..7=WB, 8..15=BLT RD)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [71:0] burst_ram [0:15];

    logic        bram_wr_en;
    logic [3:0]  bram_wr_addr, bram_rd_addr;
    logic [71:0] bram_wr_data, bram_rd_q;

    always_ff @(posedge clk_cpu) begin
        if (bram_wr_en) burst_ram[bram_wr_addr] <= bram_wr_data;
        bram_rd_q <= burst_ram[bram_rd_addr];
    end

    // -------------------------------------------------------------------------
    // 3) 32 x 32 Reset-Free M10K Gouraud/Z DDA + Cold DWGREG RAM (1 M10K)
    //  0..3: cur[Z,R,G,B]; 4..7: line[Z,R,G,B]; 8..11: dx; 12..15: dy
    // 16=ZORG, 17=PLNWT, 18=XYSTRT, 19=XYEND, 20=AR3, 21=YDSTORG, 22=YDST,
    // 23=LEN, 24=XDST, 25=FXLEFT, 26=FXRIGHT, 27=YTOP, 28=PAT0, 29=PAT1, 30=YBOT
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [31:0] dda_ram [0:31];
    logic        dda_wr_en;
    logic [4:0]  dda_wr_addr, dda_rd_addr;
    logic [31:0] dda_wr_data, dda_rd_q;

    always_ff @(posedge clk_cpu) begin
        if (dda_wr_en) dda_ram[dda_wr_addr] <= dda_wr_data;
        dda_rd_q <= dda_ram[dda_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Hot Live Registers
    // -------------------------------------------------------------------------
    logic [3:0]  dwg_opcode_q, dwg_bop_q;
    logic [2:0]  dwg_atype_q, dwg_zmode_q, dwg_bltmod_q;
    logic        dwg_linear_q, dwg_solid_q, dwg_pattern_q, dwg_transc_q;

    logic [1:0]  pix_pw_q;
    logic        pix_nodither_q, pix_dit555_q, plnwt_all1_q;
    logic [31:0] bcol_q, fcol_q;
    logic [2:0]  shift_x_q, shift_y_q;
    logic [4:0]  sgn_q;
    logic signed [17:0] ar0_q, ar2_q, ar4_q, ar5_q, ar6_q;
    logic signed [23:0] ar1_q;
    logic [11:0] cxleft_q, cxright_q;
    logic [12:0] pitch_iy_q;
    logic        pitch_ylin_q;

    logic [15:0] cur_zval_q;
    logic [7:0]  cur_r_q, cur_g_q, cur_b_q;

    // -------------------------------------------------------------------------
    // Main STORM FSM (32 states -> 5-bit user encoding)
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_INIT          = 5'd0,
        ST_IDLE          = 5'd1,
        ST_POP_WAIT      = 5'd2,
        ST_POP_WR2       = 5'd3,
        ST_SETUP_RD      = 5'd4,
        ST_YCLIP         = 5'd5,
        ST_DDA_RD_A      = 5'd6,
        ST_DDA_RD_B      = 5'd7,
        ST_DDA_WB        = 5'd8,
        ST_EXEC_STEP     = 5'd9,
        ST_LINE_ADV      = 5'd10,
        ST_TRAP_EDGE_L   = 5'd11,
        ST_TRAP_EDGE_R   = 5'd12,
        ST_ILOAD_POP     = 5'd13,
        ST_YUV_CONV      = 5'd14,
        ST_BLT_RD_REQ    = 5'd15,
        ST_BLT_RD_RSP    = 5'd16,
        ST_BLT_RD_BUF    = 5'd17,
        ST_BLT_RD_CAP    = 5'd18,
        ST_PX_Z_ADDR     = 5'd19,
        ST_PX_Z_RD_REQ   = 5'd20,
        ST_PX_Z_RD_RSP   = 5'd21,
        ST_PX_Z_WR_REQ   = 5'd22,
        ST_PX_RMW_RD     = 5'd23,
        ST_PX_RMW_RSP    = 5'd24,
        ST_PX_RMW_APPLY  = 5'd25,
        ST_PX_COMMIT     = 5'd26,
        ST_WB_FLUSH_PREP = 5'd27,
        ST_WB_FLUSH_RD   = 5'd28,
        ST_WB_FLUSH_SEND = 5'd29,
        ST_IDUMP_RD      = 5'd30,
        ST_IDUMP_RSP     = 5'd31
    } storm_st_e;

    typedef enum logic [2:0] {
        WBR_EXEC   = 3'd0,
        WBR_LINE   = 3'd1,
        WBR_BLT    = 3'd2,
        WBR_RMW    = 3'd3,
        WBR_COMMIT = 3'd4,
        WBR_DDA    = 3'd5
    } wb_ret_e;

    storm_st_e   st_q;
    wb_ret_e     wb_ret_q;
    logic        dda_ret_trap_q;
    logic        blt_adv_pend_q;
    assign bf_rd_en = (st_q != ST_POP_WAIT);

    logic        idump_hold_q, exec_pend_q, line_ystep_q, y_clipped_q;
    logic [7:0]  pat_row_q;
    logic [4:0]  sub_cnt_q;
    logic [1:0]  dda_op_q, dda_ch_q;
    logic [31:0] tmp32_q;      // Shared: POP_WR2 / SETUP / DDA_A / RMW_DST
    logic [12:0] auto_adx_q, auto_ady_q;

    logic signed [12:0] cur_x_q, cur_y_q, trap_xl_q, trap_xr_q;
    logic [22:0]        y_px_base_q;
    logic [12:0]        rem_lines_q;

    logic [22:0] cur_baddr_q, cur_z_baddr_q;
    logic [31:0] cur_pix_q;
    logic [1:0]  pw24_byte_q;

    // Write combiner & 64B-aligned BITBLT read cache
    logic        wc_valid_q;
    logic [19:0] wc_qw_addr_q;
    logic [63:0] wc_data_q;
    logic [7:0]  wc_be_q;
    logic [19:0] wb_base_q;
    logic [3:0]  wb_cnt_q, wb_send_idx_q;

    logic [22:0] blt_src_line_q, blt_src_cur_q, blt_baddr_q;
    logic        blt_cache_v_q;
    logic [16:0] blt_cache_tag_q;
    logic [2:0]  blt_rd_cnt_q, blt_boff_q;

    // Separate ILOAD shift & IDUMP pack registers (avoids 20:1 mux inflation)
    logic [31:0] host_dw_q, idump_pack_q;
    logic [5:0]  host_bits_rem_q;
    logic [1:0]  iload_bcnt_q;
    logic [23:0] iload_prev_rgb_q;
    logic        iload_yuv_hi_q;
    logic [1:0]  idump_bytes_q;

    // 13x13 setup multiply (1 registered DSP)
    logic signed [25:0] setup_ymul_q;

    assign dwg_busy       = (st_q != ST_IDLE) || !bfifo_empty;
    assign idump_rd_data  = idump_pack_q;
    assign idump_rd_ready = idump_hold_q;

    logic is_gouraud, is_autoline, is_line_op, is_iload_op, is_blt_op;
    assign is_gouraud  = (dwg_atype_q == ATYPE_I) || (dwg_atype_q == ATYPE_ZI);
    assign is_autoline = (dwg_opcode_q == OP_AUTOLINE_OPEN) || (dwg_opcode_q == OP_AUTOLINE_CLOSE);
    assign is_line_op  = (dwg_opcode_q == OP_LINE_OPEN) || (dwg_opcode_q == OP_LINE_CLOSE) || is_autoline;
    assign is_iload_op = (dwg_opcode_q == OP_ILOAD) || (dwg_opcode_q == OP_TRAP_ILOAD) ||
                         (dwg_opcode_q == OP_ILOAD_SCALE) || (dwg_opcode_q == OP_ILOAD_FILTER);
    assign is_blt_op   = (dwg_opcode_q == OP_BITBLT) || (dwg_opcode_q == OP_FBITBLT);

    // -------------------------------------------------------------------------
    // Single Shared 32-Bit DDA ALU & dda_ram Port Control (0 DSPs)
    // -------------------------------------------------------------------------
    logic signed [32:0] dda_alu_sum;
    logic [31:0]        dda_wb_val;
    logic [15:0]        dda_clamped_z;
    logic [7:0]         dda_clamped_c;

    always_comb begin
        logic               is_sub;
        logic signed [32:0] a33, b33;
        is_sub = (dda_op_q == 2'd3) && sgn_q[4];
        a33    = {tmp32_q[31],  tmp32_q};
        b33    = {dda_rd_q[31], dda_rd_q};
        if (dda_op_q == 2'd0) dda_alu_sum = a33;
        else if (is_sub)      dda_alu_sum = a33 - b33;
        else                  dda_alu_sum = a33 + b33;

        dda_wb_val    = dda_alu_sum[31:0];
        dda_clamped_z = dda_alu_sum[32] ? 16'd0 :
                        dda_alu_sum[31] ? 16'hFFFF : dda_alu_sum[30:15];
        dda_clamped_c = dda_alu_sum[32] ? 8'd0 :
                        (|dda_alu_sum[31:23]) ? 8'd255 : dda_alu_sum[22:15];
    end

    logic [2:0] py3_cur;
    assign py3_cur = cur_y_q[2:0] + shift_y_q;

    always_comb begin
        logic [1:0]  ch, sub;
        logic [5:0]  ridx;
        logic        init_all1;
        logic [31:0] pop_wdata;
        ridx      = bf_rd_q[37:32];
        ch        = bf_rd_q[35:34];
        sub       = bf_rd_q[33:32];
        init_all1 = (st_q == ST_INIT) && ((sub_cnt_q == 5'd17) || (sub_cnt_q == 5'd28) ||
                                          (sub_cnt_q == 5'd29) || (sub_cnt_q == 5'd30));

        // Compact 4:1 dda_wr_data (reads bf_rd_q directly in both ST_POP_WAIT and ST_POP_WR2!)
        if (st_q == ST_POP_WR2)
            pop_wdata = {{16{bf_rd_q[31]}}, bf_rd_q[31:16]};
        else if ((ridx[5:4] == 2'b11) && (ch != 2'd0))
            pop_wdata = {{8{bf_rd_q[23]}}, bf_rd_q[23:0]};
        else if (ridx == 6'h00)
            pop_wdata = 32'd0;
        else
            pop_wdata = bf_rd_q[31:0];

        dda_wr_en   = 1'b0;
        dda_wr_addr = 5'd0;
        dda_wr_data = pop_wdata;
        dda_rd_addr = 5'd16; // default ZORG for ST_EXEC_STEP -> ST_PX_Z_ADDR

        if (st_q == ST_INIT) begin
            dda_wr_en   = 1'b1;
            dda_wr_addr = sub_cnt_q;
            dda_wr_data = {32{init_all1}};
        end else if ((st_q == ST_POP_WAIT) && !bf_rd_q[38]) begin
            if (ridx[5:4] == 2'b11) begin
                if (sub == 2'd0)      begin dda_wr_en = 1'b1; dda_wr_addr = {3'b001, ch}; end
                else if (sub == 2'd2) begin dda_wr_en = 1'b1; dda_wr_addr = {3'b010, ch}; end
                else if (sub == 2'd3) begin dda_wr_en = 1'b1; dda_wr_addr = {3'b011, ch}; end
            end else begin
                case (ridx)
                    6'h00: if (bf_rd_q[12]) begin dda_wr_en = 1'b1; dda_wr_addr = 5'd20; end
                    6'h03: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd16; end
                    6'h04: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd28; end
                    6'h05: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd29; end
                    6'h07: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd17; end
                    6'h10: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd18; end
                    6'h11: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd19; end
                    6'h17, 6'h22: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd23; end
                    6'h1B: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd20; end
                    6'h21, 6'h2A: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd25; end
                    6'h24: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd22; end
                    6'h25: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd21; end
                    6'h26: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd27; end
                    6'h27: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd30; end
                    6'h2B: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd26; end
                    6'h2C: begin dda_wr_en = 1'b1; dda_wr_addr = 5'd24; end
                    default: ;
                endcase
            end
        end else if (st_q == ST_POP_WR2) begin
            dda_wr_en   = 1'b1;
            dda_wr_addr = sub_cnt_q;
        end else if ((st_q == ST_SETUP_RD) && is_autoline && (sub_cnt_q == 5'd4)) begin
            dda_wr_en   = 1'b1;
            dda_wr_addr = 5'd18;
            dda_wr_data = dda_rd_q;
        end else if (st_q == ST_DDA_WB) begin
            dda_wr_en   = 1'b1;
            dda_wr_addr = {1'b0, (dda_op_q >= 2'd2) ? 2'b01 : 2'b00, dda_ch_q};
            dda_wr_data = dda_wb_val;
        end

        case (st_q)
            ST_SETUP_RD: begin
                case (sub_cnt_q[2:0])
                    3'd0:    dda_rd_addr = 5'd21; // YDSTORG
                    3'd1:    dda_rd_addr = is_autoline ? 5'd18 : 5'd22; // XYSTRT / YDST
                    3'd2:    dda_rd_addr = is_autoline ? 5'd19 : 5'd23; // XYEND / LEN
                    3'd3:    dda_rd_addr = is_autoline ? 5'd19 : (is_line_op ? 5'd24 : 5'd25); // XYEND / XDST / FXLEFT
                    3'd4:    dda_rd_addr = 5'd26; // FXRIGHT
                    default: dda_rd_addr = 5'd20; // AR3
                endcase
            end
            ST_YCLIP: begin
                case (sub_cnt_q[1:0])
                    2'd0:    dda_rd_addr = 5'd27; // YTOP
                    2'd1:    dda_rd_addr = 5'd30; // YBOT
                    default: dda_rd_addr = {4'b1110, py3_cur[2]}; // 28=PAT0, 29=PAT1
                endcase
            end
            ST_PX_RMW_RSP, ST_PX_RMW_APPLY: dda_rd_addr = 5'd17; // PLNWT
            ST_DDA_RD_A: dda_rd_addr = {1'b0, (dda_op_q == 2'd1) ? 2'b00 : 2'b01, dda_ch_q};
            ST_DDA_RD_B: dda_rd_addr = {1'b0, (dda_op_q == 2'd2) ? 2'b11 : 2'b10, dda_ch_q};
            default:     dda_rd_addr = 5'd16; // ZORG
        endcase
    end

    // -------------------------------------------------------------------------
    // Shared Address, Channel-Serial BUYUV, Factored Bayer Packer, Byte-Serial ROP
    // -------------------------------------------------------------------------
    logic        blt_is_mono;
    logic [22:0] cur_px_idx, shared_px_baddr, blt_px_baddr, baddr_eff;
    assign blt_is_mono = ((dwg_bltmod_q == BLTMOD_BMONOLEF) || (dwg_bltmod_q == BLTMOD_BMONOWF)) && dwg_linear_q;
    assign cur_px_idx  = y_px_base_q + {{10{cur_x_q[12]}}, cur_x_q};

    // DSP-backed pixel-byte address scaling (replaces two 23-bit *3 adders + two 4:1 23-bit muxes)
    wire [2:0] pw_bytes_w = (pix_pw_q == MGA_PW8)  ? 3'd1 :
                            (pix_pw_q == MGA_PW16) ? 3'd2 :
                            (pix_pw_q == MGA_PW24) ? 3'd3 : 3'd4;
    (* multstyle = "dsp" *) wire [25:0] px_baddr_mul_w  = cur_px_idx    * pw_bytes_w;
    (* multstyle = "dsp" *) wire [25:0] blt_baddr_mul_w = blt_src_cur_q * pw_bytes_w;
    assign shared_px_baddr = px_baddr_mul_w[22:0];
    assign blt_px_baddr    = blt_baddr_mul_w[22:0];

    assign baddr_eff = cur_baddr_q + {21'd0, pw24_byte_q};

    // Channel-serial 11-bit YUV->RGB converter (0=R, 1=G, 2=B -> 1 clamp, 4 adders)
    logic [7:0] yuv_ch_out;
    always_comb begin
        logic [7:0]         yi, ui, vi;
        logic signed [10:0] ys, us, vs, c1, c2, c3, csum;
        if (dwg_bltmod_q == BLTMOD_BUYUV) begin
            yi = iload_yuv_hi_q ? host_dw_q[23:16] : host_dw_q[7:0];
            ui = host_dw_q[15:8];
            vi = host_dw_q[31:24];
        end else begin
            ui = host_dw_q[7:0];
            yi = iload_yuv_hi_q ? host_dw_q[31:24] : host_dw_q[15:8];
            vi = host_dw_q[23:16];
        end
        ys = $signed({3'd0, yi}) - 11'sd16;
        if (ys < 11'sd0) ys = 11'sd0;
        ys = ys + (ys >>> 3);
        us = $signed({3'd0, ui}) - 11'sd128;
        vs = $signed({3'd0, vi}) - 11'sd128;
        case (sub_cnt_q[1:0])
            2'd0:    begin c1 = vs;                        c2 = (vs >>> 2);  c3 = (vs >>> 3); end
            2'd1:    begin c1 = -(vs >>> 1) - (vs >>> 2);  c2 = -(us >>> 2); c3 = -(us >>> 4); end
            default: begin c1 = us;                        c2 = (us >>> 1);  c3 = (us >>> 2); end
        endcase
        csum       = ys + c1 + c2 + c3;
        yuv_ch_out = (csum < 11'sd0) ? 8'd0 : (csum > 11'sd255) ? 8'd255 : csum[7:0];
    end

    function automatic logic [7:0] sat_add8(input logic [7:0] a, input logic [7:0] b);
        logic [8:0] s;
        s = {1'b0, a} + {1'b0, b};
        return s[8] ? 8'hFF : s[7:0];
    endfunction

    // Factored 3-adder Bayer dither & pixel packer (reads cur_r/g/b_q for Gouraud & BUYUV)
    logic [31:0] shared_packed_pix;
    always_comb begin
        logic [3:0]  bv;
        logic [7:0]  dr, dg, db, rd, gd, bd, p8;
        logic [15:0] p16;
        bv = (pix_nodither_q || is_iload_op) ? 4'd0 : bayer4x4(cur_x_q[1:0], cur_y_q[1:0]);
        if (pix_pw_q == MGA_PW8) begin
            dr = {3'd0, bv, 1'b0};
            dg = {3'd0, bv, 1'b0};
            db = {2'd0, bv, 2'b0};
        end else begin
            dr = {5'd0, bv[3:1]};
            dg = pix_dit555_q ? {5'd0, bv[3:1]} : {6'd0, bv[3:2]};
            db = {5'd0, bv[3:1]};
        end
        rd  = sat_add8(cur_r_q, dr);
        gd  = sat_add8(cur_g_q, dg);
        bd  = sat_add8(cur_b_q, db);
        p8  = {rd[7:5], gd[7:5], bd[7:6]};
        p16 = pix_dit555_q ? {1'b0, rd[7:3], gd[7:3], bd[7:3]}
                           : {rd[7:3], gd[7:2], bd[7:3]};
        case (pix_pw_q)
            MGA_PW8:  shared_packed_pix = {4{p8}};
            MGA_PW16: shared_packed_pix = {p16, p16};
            default:  shared_packed_pix = {8'h00, cur_r_q, cur_g_q, cur_b_q};
        endcase
    end

    // Separate BITBLT BRAM and DDR3 read qword extractors (severs DDR3 rdata & baddr_eff from cur_pix_q)
    logic [7:0]  blt_ext_byte, ddr_ext_byte, rop_byte_out;
    logic [31:0] blt_aligned_pix, ddr_aligned_pix;

    always_comb begin
        logic [31:0] bw32, dw32;
        logic [15:0] bh16, dh16;
        logic [2:0]  dboff;
        logic [3:0]  eff_bop;
        logic [7:0]  sb, db, pm, rb;

        bw32            = blt_boff_q[2] ? bram_rd_q[63:32] : bram_rd_q[31:0];
        bh16            = blt_boff_q[1] ? bw32[31:16]      : bw32[15:0];
        blt_ext_byte    = blt_boff_q[0] ? bh16[15:8]       : bh16[7:0];
        blt_aligned_pix = {bw32[31:16], bh16[15:8], blt_ext_byte};

        dboff           = baddr_eff[2:0];
        dw32            = dboff[2] ? storm_ddr_rsp.rdata[63:32] : storm_ddr_rsp.rdata[31:0];
        dh16            = dboff[1] ? dw32[31:16]                : dw32[15:0];
        ddr_ext_byte    = dboff[0] ? dh16[15:8]                 : dh16[7:0];
        ddr_aligned_pix = {dw32[31:16], dh16[15:8], ddr_ext_byte};

        eff_bop      = (dwg_atype_q == ATYPE_RSTR) ? dwg_bop_q : 4'hC;
        sb           = cur_pix_q[{pw24_byte_q, 3'b000} +: 8];
        db           = tmp32_q[{pw24_byte_q, 3'b000} +: 8];
        pm           = plnwt_all1_q ? 8'hFF : dda_rd_q[{pw24_byte_q, 3'b000} +: 8];
        rb           = (eff_bop[3] ? ( sb &  db) : 8'h00) |
                       (eff_bop[2] ? ( sb & ~db) : 8'h00) |
                       (eff_bop[1] ? (~sb &  db) : 8'h00) |
                       (eff_bop[0] ? (~sb & ~db) : 8'h00);
        rop_byte_out = (rb & pm) | (db & ~pm);
    end

    // Single shared 24-bit AR adder (replaces 5 separate 18..24-bit adders!)
    logic               ar4_step_cond;
    logic signed [23:0] ar_sum;
    assign ar4_step_cond = (ar4_q < 18'sd0) && (ar6_q > 18'sd0);

    always_comb begin
        logic signed [23:0] aa;
        logic signed [17:0] ab;
        if (st_q == ST_LINE_ADV) begin
            aa = {{6{ar4_q[17]}}, ar4_q};
            ab = ar5_q;
        end else if ((st_q == ST_TRAP_EDGE_L) && ar4_step_cond) begin
            aa = {{6{ar4_q[17]}}, ar4_q};
            ab = ar6_q;
        end else if (st_q == ST_TRAP_EDGE_L) begin
            aa = ar1_q;
            ab = ar2_q;
        end else if (st_q == ST_TRAP_EDGE_R) begin
            aa = ar1_q;
            ab = ar0_q;
        end else begin
            aa = ar1_q;
            ab = (ar1_q >= 24'sd0) ? ar2_q : ar0_q;
        end
        ar_sum = aa + {{6{ab[17]}}, ab};
    end

    // Single shared 23-bit add/sub (replaces 6 separate 23-bit adders)
    logic signed [12:0] cur_x_step, cur_y_step;
    logic [22:0]        shared_addr_sum;
    logic [12:0]        rem_lines_dec;
    logic               yclip_cmp_lt;

    always_comb begin
        logic [22:0] sa, sb;
        logic        ssub;
        ssub = 1'b0;
        if (st_q == ST_SETUP_RD) begin
            sa = y_px_base_q;
            sb = setup_ymul_q[22:0];
        end else if (st_q == ST_PX_Z_ADDR) begin
            sa = cur_z_baddr_q;
            sb = dda_rd_q[22:0];
        end else if (st_q == ST_YCLIP) begin
            sa = blt_src_line_q;
            sb = {{5{ar5_q[17]}}, ar5_q};
        end else if (st_q == ST_BLT_RD_CAP) begin
            if (!blt_is_mono && (pix_pw_q == MGA_PW24) && (pw24_byte_q < 2'd2)) begin
                sa = blt_baddr_q;
                sb = 23'd1;
            end else begin
                sa   = blt_src_cur_q;
                sb   = 23'd1;
                ssub = sgn_q[1];
            end
        end else begin
            sa   = y_px_base_q;
            sb   = {10'd0, pitch_iy_q};
            ssub = sgn_q[2];
        end
        shared_addr_sum = ssub ? (sa - sb) : (sa + sb);
    end

    // Single shared 23-bit YTOP/YBOT clip comparator (sub_cnt_q == 1 checks y < YTOP; == 2 checks YBOT < y)
    assign yclip_cmp_lt  = (sub_cnt_q[1:0] == 2'd1) ? (y_px_base_q < dda_rd_q[22:0]) : (dda_rd_q[22:0] < y_px_base_q);
    wire signed [12:0] x_step_base = (st_q == ST_TRAP_EDGE_L) ? trap_xl_q :
                                     (st_q == ST_TRAP_EDGE_R) ? trap_xr_q : cur_x_q;
    wire               x_step_dec  = (st_q == ST_TRAP_EDGE_L) ? sgn_q[4] :
                                     (st_q == ST_TRAP_EDGE_R) ? sgn_q[3] :
                                     (sgn_q[1] && ((st_q == ST_BLT_RD_CAP) || is_line_op));
    assign cur_x_step    = x_step_base + (x_step_dec ? -13'sd1 : 13'sd1);
    assign cur_y_step    = sgn_q[2] ? (cur_y_q - 13'sd1) : (cur_y_q + 13'sd1);
    assign rem_lines_dec = rem_lines_q - 13'd1;

    // Separate cycle 3/4 endpoint diff+abs from cycle 5 (auto_dmin - auto_dmaj) so auto_steep
    // never chains into auto_abs -> auto_ady_q (eliminates 3-serial-carry-chain false path).
    wire               auto_steep = (auto_ady_q > auto_adx_q);
    wire [12:0]        auto_dmaj  = auto_steep ? auto_ady_q : auto_adx_q;
    wire [12:0]        auto_dmin  = auto_steep ? auto_adx_q : auto_ady_q;
    wire signed [13:0] auto_diff5 = $signed({1'b0, auto_dmin}) - $signed({1'b0, auto_dmaj});
    logic signed [13:0] auto_diff;
    logic [12:0]        auto_abs;
    always_comb begin
        if (sub_cnt_q[2:0] == 3'd3)
            auto_diff = $signed({dda_rd_q[12], dda_rd_q[12:0]}) - $signed({tmp32_q[12], tmp32_q[12:0]});
        else
            auto_diff = $signed({dda_rd_q[28], dda_rd_q[28:16]}) - $signed({tmp32_q[28], tmp32_q[28:16]});
        auto_abs = auto_diff[13] ? (-auto_diff[12:0]) : auto_diff[12:0];
    end

    function automatic logic z_test_pass(input logic [2:0] zm, input logic [15:0] znew, input logic [15:0] zold);
        logic lt, eq;
        lt = (znew < zold);
        eq = (znew == zold);
        case (zm)
            ZMODE_NOZCMP: return 1'b1;
            ZMODE_ZE:     return eq;
            ZMODE_ZNE:    return !eq;
            ZMODE_ZLT:    return lt;
            ZMODE_ZLTE:   return lt || eq;
            ZMODE_ZGT:    return !lt && !eq;
            ZMODE_ZGTE:   return !lt;
            default:      return 1'b1;
        endcase
    endfunction

    function automatic logic [31:0] bitrev_bytes32(input logic [31:0] v);
        logic [31:0] r;
        for (int by = 0; by < 4; by = by + 1)
            for (int bi = 0; bi < 8; bi = bi + 1)
                r[by*8 + bi] = v[by*8 + (7 - bi)];
        return r;
    endfunction

    // Shifter-free 32-bit write-combiner lane replicator (replicated 2x to 64b)
    logic [7:0]  px_lane_be;
    logic [31:0] px_lane_d32;

    always_comb begin
        logic [2:0] boff;
        logic [7:0] b24;
        boff = baddr_eff[2:0];
        case (pw24_byte_q)
            2'd0:    b24 = cur_pix_q[7:0];
            2'd1:    b24 = cur_pix_q[15:8];
            default: b24 = cur_pix_q[23:16];
        endcase
        case (pix_pw_q)
            MGA_PW8:  begin px_lane_be = 8'b0000_0001 << boff;              px_lane_d32 = {4{cur_pix_q[7:0]}}; end
            MGA_PW16: begin px_lane_be = 8'b0000_0011 << {boff[2:1], 1'b0}; px_lane_d32 = {2{cur_pix_q[15:0]}}; end
            MGA_PW24: begin px_lane_be = 8'b0000_0001 << boff;              px_lane_d32 = {4{b24}}; end
            default:  begin px_lane_be = boff[2] ? 8'hF0 : 8'h0F;           px_lane_d32 = cur_pix_q; end
        endcase
    end

    // Unified Burst RAM & Zero-Adder DDR3 Request Control
    logic [19:0] wb_next_qw;
    logic        wb_can_append, wb_push_now, wc_can_merge, wc_commit_ok;
    assign wb_next_qw    = wb_base_q + {16'd0, wb_cnt_q};
    assign wb_can_append = wc_valid_q && ((wb_cnt_q == 4'd0) ||
                           ((wb_cnt_q < 4'd8) && (wc_qw_addr_q == wb_next_qw)));
    assign wb_push_now   = wb_can_append && (
                           ((st_q == ST_PX_COMMIT) && (wc_qw_addr_q != baddr_eff[22:3])) ||
                           (st_q == ST_WB_FLUSH_PREP));
    assign wc_can_merge  = wc_valid_q && (wc_qw_addr_q == baddr_eff[22:3]);
    assign wc_commit_ok  = wc_can_merge || !wc_valid_q || wb_can_append;

    logic [2:0] wb_rd_idx;
    assign wb_rd_idx    = ((st_q == ST_WB_FLUSH_SEND) && storm_ddr_rsp.ready)
                          ? (wb_send_idx_q[2:0] + 3'd1) : wb_send_idx_q[2:0];
    assign bram_wr_en   = wb_push_now || ((st_q == ST_BLT_RD_RSP) && storm_ddr_rsp.rvalid);
    assign bram_wr_addr = wb_push_now ? {1'b0, wb_cnt_q[2:0]} : {1'b1, blt_rd_cnt_q};
    assign bram_wr_data = wb_push_now ? {wc_be_q, wc_data_q}  : {8'h00, storm_ddr_rsp.rdata};
    assign bram_rd_addr = (st_q == ST_BLT_RD_BUF) ? {1'b1, blt_baddr_q[5:3]} : {1'b0, wb_rd_idx};

    always_comb begin
        logic [19:0] req_qw;
        storm_ddr_req.valid    = 1'b0;
        storm_ddr_req.we       = 1'b0;
        req_qw                 = baddr_eff[22:3];
        storm_ddr_req.wdata    = (st_q == ST_PX_Z_WR_REQ) ? {4{cur_zval_q}} : bram_rd_q[63:0];
        storm_ddr_req.be       = 8'hFF;
        storm_ddr_req.burstcnt = 8'd1;
        case (st_q)
            ST_WB_FLUSH_SEND: begin
                storm_ddr_req.valid    = 1'b1;
                storm_ddr_req.we       = 1'b1;
                req_qw                 = wb_base_q;
                storm_ddr_req.be       = bram_rd_q[71:64];
                storm_ddr_req.burstcnt = {4'd0, wb_cnt_q};
            end
            ST_BLT_RD_REQ: begin
                storm_ddr_req.valid    = 1'b1;
                req_qw                 = {blt_cache_tag_q, 3'b000};
                storm_ddr_req.burstcnt = 8'd8;
            end
            ST_PX_Z_RD_REQ: begin
                storm_ddr_req.valid = 1'b1;
                req_qw              = cur_z_baddr_q[22:3];
            end
            ST_PX_Z_WR_REQ: begin
                storm_ddr_req.valid = 1'b1;
                storm_ddr_req.we    = 1'b1;
                req_qw              = cur_z_baddr_q[22:3];
                storm_ddr_req.be    = 8'b0000_0011 << {cur_z_baddr_q[2:1], 1'b0};
            end
            ST_PX_RMW_RD: storm_ddr_req.valid = !wc_valid_q && (wb_cnt_q == 4'd0);
            ST_IDUMP_RD:  storm_ddr_req.valid = 1'b1;
            default: ;
        endcase
        storm_ddr_req.addr = {DDR3_WRAM_BASE[28:20], req_qw};
    end

    logic cur_px_clipped, pat_bit_now, cur_needs_rmw;
    assign cur_px_clipped = y_clipped_q ||
                            (cur_x_q < $signed({1'b0, cxleft_q})) ||
                            (cur_x_q > $signed({1'b0, cxright_q}));
    assign cur_needs_rmw  = (dwg_atype_q == ATYPE_RSTR) ||
                            ((dwg_atype_q == ATYPE_RPL) && !plnwt_all1_q);
    assign pat_bit_now    = pat_row_q[cur_x_q[2:0] + shift_x_q];

    logic        lt_fg, lt_skip, blt_mbit, fg_sel;
    logic [31:0] lt_col, host_dw_fmt;
    assign blt_mbit    = (dwg_bltmod_q == BLTMOD_BMONOWF)
                         ? blt_ext_byte[3'd7 - blt_src_cur_q[2:0]] : blt_ext_byte[blt_src_cur_q[2:0]];
    assign lt_fg       = dwg_solid_q ? 1'b1 : (dwg_pattern_q ? pat_bit_now : 1'b1);
    assign lt_skip     = cur_px_clipped || (!lt_fg && dwg_transc_q);
    assign fg_sel      = (st_q == ST_BLT_RD_CAP) ? blt_mbit : (is_iload_op ? host_dw_q[0] : lt_fg);
    assign lt_col      = (is_gouraud || (st_q == ST_YUV_CONV))
                         ? shared_packed_pix : (fg_sel ? fcol_q : bcol_q);
    assign host_dw_fmt = (dwg_bltmod_q == BLTMOD_BU32RGB)
                         ? {8'h00, host_dw_q[7:0], host_dw_q[15:8], host_dw_q[23:16]} : host_dw_q;

    // Factored cur_pix_q write bus (keep narrow selects to prevent Quartus flattening 4:1 back to 13:1)
    logic        cpx_w_en, cpx_b_en;
    logic [1:0]  cpx_w_sel, cpx_b_idx;
    logic [7:0]  cpx_b_val;
    logic [31:0] cpx_w_val, iload_filt_rgb;
    logic [1:0]  iload_last_b;
    logic        iload_do_byte, iload_do_filt;
    wire         cur_x_eq_xr    = (cur_x_q == trap_xr_q);
    wire         cur_x_gt_xr    = (cur_x_q >  trap_xr_q);
    wire         cur_x_ge_xr    = cur_x_gt_xr || cur_x_eq_xr;
    wire         iload_x_done   = (dwg_opcode_q == OP_TRAP_ILOAD) ? cur_x_ge_xr : cur_x_gt_xr;
    wire         iload_is_mono  = (dwg_bltmod_q == BLTMOD_BMONOLEF) || (dwg_bltmod_q == BLTMOD_BMONOWF);
    wire         iload_is_yuv   = (dwg_bltmod_q == BLTMOD_BUYUV)    || (dwg_bltmod_q == BLTMOD_BUYUV_U);
    wire         iload_is_32    = (dwg_bltmod_q == BLTMOD_BU32BGR)  || (dwg_bltmod_q == BLTMOD_BU32RGB);

    assign iload_last_b  = (pix_pw_q == MGA_PW8) ? 2'd0 : (pix_pw_q == MGA_PW16) ? 2'd1 :
                           (pix_pw_q == MGA_PW24) ? 2'd2 : 2'd3;
    assign iload_do_byte = (st_q == ST_EXEC_STEP) && !idump_hold_q && (rem_lines_q != 13'd0) && !line_ystep_q &&
                           is_iload_op && !iload_x_done && (host_bits_rem_q != 6'd0) &&
                           !iload_is_mono && !iload_is_yuv && !iload_is_32;
    assign iload_do_filt = iload_do_byte && (iload_bcnt_q == iload_last_b) &&
                           (dwg_opcode_q == OP_ILOAD_FILTER) && (pix_pw_q == MGA_PW24);

    always_comb begin
        logic [8:0] fr, fg, fb;
        fr = {1'b0, host_dw_q[7:0]}  + {1'b0, iload_prev_rgb_q[23:16]};
        fg = {1'b0, cur_pix_q[15:8]} + {1'b0, iload_prev_rgb_q[15:8]};
        fb = {1'b0, cur_pix_q[7:0]}  + {1'b0, iload_prev_rgb_q[7:0]};
        iload_filt_rgb = {8'h00, fr[8:1], fg[8:1], fb[8:1]};

        cpx_w_en  = 1'b0;
        cpx_w_sel = 2'd0;
        cpx_b_en  = 1'b0;
        cpx_b_idx = pw24_byte_q;
        cpx_b_val = rop_byte_out;

        if (!idump_hold_q) begin
            if (st_q == ST_PX_RMW_APPLY) begin
                cpx_b_en  = 1'b1;
                cpx_b_idx = pw24_byte_q;
                cpx_b_val = rop_byte_out;
            end else if (st_q == ST_YUV_CONV) begin
                if (sub_cnt_q[1:0] == 2'd3) begin cpx_w_en = 1'b1; cpx_w_sel = 2'd0; end
            end else if (st_q == ST_BLT_RD_CAP) begin
                if (!blt_is_mono && (pix_pw_q == MGA_PW24)) begin
                    cpx_b_en  = 1'b1;
                    cpx_b_idx = pw24_byte_q;
                    cpx_b_val = blt_ext_byte;
                end else begin
                    cpx_w_en  = 1'b1;
                    cpx_w_sel = blt_is_mono ? 2'd0 : 2'd2;
                end
            end else if ((st_q == ST_EXEC_STEP) && (rem_lines_q != 13'd0) && !line_ystep_q) begin
                if (is_line_op || ((dwg_opcode_q == OP_TRAP) && !cur_x_ge_xr)) begin
                    cpx_w_en = 1'b1; cpx_w_sel = 2'd0;
                end else if (is_iload_op && !iload_x_done && (host_bits_rem_q != 6'd0)) begin
                    if (iload_is_mono) begin
                        cpx_w_en = 1'b1; cpx_w_sel = 2'd0;
                    end else if (iload_is_32) begin
                        cpx_w_en = 1'b1; cpx_w_sel = 2'd1;
                    end else if (iload_do_filt) begin
                        cpx_w_en = 1'b1; cpx_w_sel = 2'd3;
                    end else if (iload_do_byte) begin
                        cpx_b_en  = 1'b1;
                        cpx_b_idx = iload_bcnt_q;
                        cpx_b_val = host_dw_q[7:0];
                    end
                end
            end
        end

        case (cpx_w_sel)
            2'd0:    cpx_w_val = lt_col;
            2'd1:    cpx_w_val = host_dw_fmt;
            2'd2:    cpx_w_val = blt_aligned_pix;
            default: cpx_w_val = iload_filt_rgb;
        endcase
    end

    // Reset-free byte-enabled write-combiner & pixel registers (zero sclr/can_merge muxes!)
    always_ff @(posedge clk_cpu) begin
        if (cpx_w_en)      cur_pix_q <= cpx_w_val;
        else if (cpx_b_en) cur_pix_q[{cpx_b_idx, 3'b000} +: 8] <= cpx_b_val;

        if (!idump_hold_q && (st_q == ST_PX_COMMIT) && wc_commit_ok) begin
            for (int b = 0; b < 4; b = b + 1) begin
                if (px_lane_be[b])   wc_data_q[b*8 +: 8]      <= px_lane_d32[b*8 +: 8];
                if (px_lane_be[b+4]) wc_data_q[(b+4)*8 +: 8]  <= px_lane_d32[b*8 +: 8];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main Sequential FSM & Registers (Uniform Synchronous Reset for LAB Packing)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_cpu) begin
        if (rst || soft_rst) begin
            st_q             <= ST_INIT;
            wb_ret_q         <= WBR_EXEC;
            dda_ret_trap_q   <= 1'b0;
            blt_adv_pend_q   <= 1'b0;
            bf_rptr_q        <= 6'd0;
            idump_hold_q     <= 1'b0;
            exec_pend_q      <= 1'b0;
            line_ystep_q     <= 1'b0;
            y_clipped_q      <= 1'b0;
            pat_row_q        <= 8'hFF;
            sub_cnt_q        <= 5'd0;

            dwg_opcode_q     <= 4'd0;
            dwg_atype_q      <= 3'd0;
            dwg_linear_q     <= 1'b0;
            dwg_zmode_q      <= 3'd0;
            dwg_solid_q      <= 1'b0;
            dwg_bop_q        <= 4'hC;
            dwg_bltmod_q     <= 3'd0;
            dwg_pattern_q    <= 1'b0;
            dwg_transc_q     <= 1'b0;

            pix_pw_q         <= 2'd0;
            pix_nodither_q   <= 1'b0;
            pix_dit555_q     <= 1'b0;
            plnwt_all1_q     <= 1'b1;
            bcol_q           <= 32'd0;
            fcol_q           <= 32'hFFFF_FFFF;
            shift_x_q        <= 3'd0;
            shift_y_q        <= 3'd0;
            sgn_q            <= 5'd0;
            ar0_q            <= 18'sd0;
            ar1_q            <= 24'sd0;
            ar2_q            <= 18'sd0;
            ar4_q            <= 18'sd0;
            ar5_q            <= 18'sd0;
            ar6_q            <= 18'sd0;
            cxleft_q         <= 12'd0;
            cxright_q        <= 12'hFFF;
            pitch_iy_q       <= 13'd640;
            pitch_ylin_q     <= 1'b0;

            cur_zval_q       <= 16'd0;
            cur_r_q          <= 8'd0;
            cur_g_q          <= 8'd0;
            cur_b_q          <= 8'd0;
            dda_op_q         <= 2'd0;
            dda_ch_q         <= 2'd0;
            tmp32_q          <= 32'd0;
            auto_adx_q       <= 13'd0;
            auto_ady_q       <= 13'd0;
            setup_ymul_q     <= 26'sd0;

            cur_x_q          <= 13'sd0;
            cur_y_q          <= 13'sd0;
            trap_xl_q        <= 13'sd0;
            trap_xr_q        <= 13'sd0;
            y_px_base_q      <= 23'd0;
            rem_lines_q      <= 13'd0;
            cur_baddr_q      <= 23'd0;
            cur_z_baddr_q    <= 23'd0;
            pw24_byte_q      <= 2'd0;

            wc_valid_q       <= 1'b0;
            wc_qw_addr_q     <= 20'd0;
            wc_be_q          <= 8'd0;
            wb_base_q        <= 20'd0;
            wb_cnt_q         <= 4'd0;
            wb_send_idx_q    <= 4'd0;

            blt_src_line_q   <= 23'd0;
            blt_src_cur_q    <= 23'd0;
            blt_baddr_q      <= 23'd0;
            blt_cache_v_q    <= 1'b0;
            blt_cache_tag_q  <= 17'd0;
            blt_rd_cnt_q     <= 3'd0;
            blt_boff_q       <= 3'd0;

            host_dw_q        <= 32'd0;
            idump_pack_q     <= 32'd0;
            host_bits_rem_q  <= 6'd0;
            iload_bcnt_q     <= 2'd0;
            iload_prev_rgb_q <= 24'd0;
            iload_yuv_hi_q   <= 1'b0;
            idump_bytes_q    <= 2'd0;
        end else if (idump_hold_q) begin
            if (pci_ce && idump_rd_valid) begin
                idump_hold_q  <= 1'b0;
                idump_pack_q  <= 32'd0;
                idump_bytes_q <= 2'd0;
            end
        end else begin
            case (st_q)
                ST_INIT: begin
                    if (sub_cnt_q == 5'd31) begin
                        sub_cnt_q <= 5'd0;
                        st_q      <= ST_IDLE;
                    end else begin
                        sub_cnt_q <= sub_cnt_q + 5'd1;
                    end
                end

                ST_IDLE: begin
                    if (!bfifo_empty) begin
                        bf_rptr_q <= bf_rptr_q + 6'd1;
                        st_q      <= ST_POP_WAIT;
                    end
                end

                ST_POP_WAIT: begin
                    logic [5:0]  ridx;
                    logic [31:0] wd;
                    ridx = bf_rd_q[37:32];
                    wd   = bf_rd_q[31:0];
                    if (bf_rd_q[38]) begin
                        st_q <= ST_IDLE;
                    end else begin
                        case (ridx)
                            6'h00: begin
                                dwg_opcode_q  <= wd[3:0];   dwg_atype_q   <= wd[6:4];
                                dwg_linear_q  <= wd[7];     dwg_zmode_q   <= wd[10:8];
                                dwg_solid_q   <= wd[11];    dwg_bop_q     <= wd[19:16];
                                dwg_bltmod_q  <= wd[27:25]; dwg_pattern_q <= wd[28];
                                dwg_transc_q  <= wd[29];
                                if (wd[12]) begin
                                    ar0_q <= 18'sd0; ar1_q <= 24'sd0; ar2_q <= 18'sd0;
                                    ar4_q <= 18'sd0; ar5_q <= 18'sd0; ar6_q <= 18'sd0;
                                end
                                if (wd[13]) sgn_q <= 5'd0;
                                if (wd[14]) begin shift_x_q <= 3'd0; shift_y_q <= 3'd0; end
                            end
                            6'h01: begin pix_pw_q <= wd[1:0]; pix_nodither_q <= wd[30]; pix_dit555_q <= wd[31]; end
                            6'h07: plnwt_all1_q <= &wd;
                            6'h08: bcol_q       <= wd;
                            6'h09: fcol_q       <= wd;
                            6'h14: begin shift_x_q <= wd[2:0]; shift_y_q <= wd[6:4]; end
                            6'h16: sgn_q        <= wd[4:0];
                            6'h18: ar0_q        <= $signed(wd[17:0]);
                            6'h19: ar1_q        <= $signed(wd[23:0]);
                            6'h1A: ar2_q        <= $signed(wd[17:0]);
                            6'h1C: ar4_q        <= $signed(wd[17:0]);
                            6'h1D: ar5_q        <= $signed(wd[17:0]);
                            6'h1E: ar6_q        <= $signed(wd[17:0]);
                            6'h20: begin cxleft_q <= wd[11:0]; cxright_q <= wd[27:16]; end
                            6'h23: begin pitch_iy_q <= wd[12:0]; pitch_ylin_q <= wd[15]; end
                            6'h28: cxleft_q     <= wd[11:0];
                            6'h29: cxright_q    <= wd[11:0];
                            default: ;
                        endcase
                        if ((ridx == 6'h21) || (ridx == 6'h22)) begin
                            exec_pend_q <= bf_rd_q[39];
                            sub_cnt_q   <= (ridx == 6'h21) ? 5'd26 : 5'd22;
                            st_q        <= ST_POP_WR2;
                        end else if (bf_rd_q[39]) begin
                            sub_cnt_q <= 5'd0;
                            st_q      <= ST_SETUP_RD;
                        end else begin
                            st_q      <= ST_IDLE;
                        end
                    end
                end

                ST_POP_WR2: begin
                    sub_cnt_q <= 5'd0;
                    st_q      <= exec_pend_q ? ST_SETUP_RD : ST_IDLE;
                end

                // Unified sequential primitive setup reading cold DWGREGs from dda_ram
                ST_SETUP_RD: begin
                    case (sub_cnt_q[2:0])
                        3'd0: begin
                            wc_valid_q      <= 1'b0;
                            wb_cnt_q        <= 4'd0;
                            blt_cache_v_q   <= 1'b0;
                            pw24_byte_q     <= 2'd0;
                            host_bits_rem_q <= 6'd0;
                            iload_bcnt_q    <= 2'd0;
                            iload_yuv_hi_q  <= 1'b0;
                            idump_bytes_q   <= 2'd0;
                            idump_pack_q    <= 32'd0;
                            line_ystep_q    <= 1'b1;
                            blt_adv_pend_q  <= 1'b0;
                            sub_cnt_q       <= 5'd1;
                        end
                        3'd1: begin
                            y_px_base_q <= dda_rd_q[22:0]; // YDSTORG
                            sub_cnt_q   <= 5'd2;
                        end
                        3'd2: begin
                            logic signed [12:0] y0;
                            tmp32_q <= dda_rd_q; // XYSTRT or YDST
                            y0       = is_autoline ? $signed(dda_rd_q[28:16]) : $signed(dda_rd_q[12:0]);
                            cur_y_q <= y0;
                            if (is_autoline) cur_x_q <= $signed(dda_rd_q[12:0]);
                            setup_ymul_q <= y0 * $signed({1'b0, pitch_iy_q});
                            sub_cnt_q    <= 5'd3;
                        end
                        3'd3: begin
                            if (is_autoline) begin
                                auto_adx_q  <= auto_abs;
                                sgn_q[1]    <= auto_diff[13];
                                y_px_base_q <= shared_addr_sum;
                            end else begin
                                rem_lines_q <= (dwg_opcode_q == OP_LINE_CLOSE) ? (dda_rd_q[12:0] + 13'd1) : dda_rd_q[12:0];
                                y_px_base_q <= pitch_ylin_q ? {tmp32_q[21], tmp32_q[21:0]}
                                                            : shared_addr_sum;
                            end
                            sub_cnt_q <= 5'd4;
                        end
                        3'd4: begin
                            if (is_autoline) begin
                                auto_ady_q <= auto_abs;
                                sgn_q[2]   <= auto_diff[13];
                                sub_cnt_q  <= 5'd5;
                            end else if (is_line_op) begin
                                cur_x_q <= $signed(dda_rd_q[12:0]); // XDST
                                if (is_gouraud) begin
                                    dda_op_q <= 2'd0; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0;
                                    st_q <= ST_DDA_RD_A;
                                end else st_q <= ST_EXEC_STEP;
                            end else begin
                                trap_xl_q <= $signed(dda_rd_q[12:0]); // FXLEFT
                                sub_cnt_q <= 5'd5;
                            end
                        end
                        3'd5: begin
                            if (is_autoline) begin
                                logic signed [14:0] e_init;
                                e_init      = $signed({auto_diff5[13], auto_diff5}) + $signed({2'd0, auto_dmin});
                                sgn_q[0]    <= auto_steep;
                                ar0_q       <= $signed({4'd0, auto_dmin, 1'b0});
                                ar1_q       <= {{9{e_init[14]}}, e_init};
                                ar2_q       <= {{3{auto_diff5[13]}}, auto_diff5, 1'b0};
                                rem_lines_q <= (dwg_opcode_q == OP_AUTOLINE_CLOSE) ? (auto_dmaj + 13'd1) : auto_dmaj;
                                if (is_gouraud) begin
                                    dda_op_q <= 2'd0; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0;
                                    st_q <= ST_DDA_RD_A;
                                end else st_q <= ST_EXEC_STEP;
                            end else begin
                                trap_xr_q <= $signed(dda_rd_q[12:0]); // FXRIGHT
                                cur_x_q   <= (is_blt_op && sgn_q[1]) ? $signed(dda_rd_q[12:0]) : trap_xl_q;
                                sub_cnt_q <= 5'd6;
                            end
                        end
                        default: begin
                            blt_src_line_q <= dda_rd_q[22:0]; // AR3
                            blt_src_cur_q  <= dda_rd_q[22:0];
                            if (is_gouraud) begin
                                dda_op_q <= 2'd0; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0;
                                st_q <= ST_DDA_RD_A;
                            end else st_q <= ST_EXEC_STEP;
                        end
                    endcase
                end

                // Per-scanline YTOP/YBOT clip & 8-bit pattern row refresh from dda_ram
                ST_YCLIP: begin
                    case (sub_cnt_q[1:0])
                        2'd0: begin
                            if (blt_adv_pend_q) begin
                                blt_src_line_q <= shared_addr_sum;
                                blt_src_cur_q  <= shared_addr_sum;
                                blt_adv_pend_q <= 1'b0;
                            end
                            sub_cnt_q <= 5'd1;
                        end
                        2'd1: begin
                            y_clipped_q <= yclip_cmp_lt;
                            sub_cnt_q   <= 5'd2;
                        end
                        2'd2: begin
                            if (yclip_cmp_lt) y_clipped_q <= 1'b1;
                            sub_cnt_q <= 5'd3;
                        end
                        default: begin
                            pat_row_q <= dda_rd_q[{py3_cur[1:0], 3'b000} +: 8];
                            st_q      <= ST_EXEC_STEP;
                        end
                    endcase
                end

                ST_DDA_RD_A: st_q <= ST_DDA_RD_B;
                ST_DDA_RD_B: begin tmp32_q <= dda_rd_q; st_q <= ST_DDA_WB; end
                ST_DDA_WB: begin
                    if (dda_op_q <= 2'd1) begin
                        case (dda_ch_q)
                            2'd0: cur_zval_q <= dda_clamped_z;
                            2'd1: cur_r_q    <= dda_clamped_c;
                            2'd2: cur_g_q    <= dda_clamped_c;
                            2'd3: cur_b_q    <= dda_clamped_c;
                        endcase
                    end
                    if (dda_ch_q == 2'd3) st_q <= dda_ret_trap_q ? ST_TRAP_EDGE_L : ST_EXEC_STEP;
                    else begin dda_ch_q <= dda_ch_q + 2'd1; st_q <= ST_DDA_RD_A; end
                end

                ST_EXEC_STEP: begin
                    pw24_byte_q <= 2'd0;
                    if (rem_lines_q == 13'd0) begin
                        if (wc_valid_q || (wb_cnt_q != 4'd0)) begin
                            wb_ret_q <= WBR_EXEC;
                            st_q     <= ST_WB_FLUSH_PREP;
                        end else if ((dwg_opcode_q == OP_IDUMP) && (idump_bytes_q != 2'd0)) begin
                            idump_hold_q <= 1'b1;
                            st_q         <= ST_IDLE;
                        end else begin
                            st_q <= ST_IDLE;
                        end
                    end else if (line_ystep_q) begin
                        line_ystep_q <= 1'b0;
                        sub_cnt_q    <= 5'd0;
                        st_q         <= ST_YCLIP;
                    end else begin
                        cur_baddr_q   <= shared_px_baddr;
                        cur_z_baddr_q <= {cur_px_idx[21:0], 1'b0};
                        case (dwg_opcode_q)
                            OP_LINE_OPEN, OP_LINE_CLOSE, OP_AUTOLINE_OPEN, OP_AUTOLINE_CLOSE: begin
                                logic step_minor;
                                step_minor  = (ar1_q >= 24'sd0);
                                rem_lines_q <= rem_lines_dec;
                                ar1_q       <= ar_sum;
                                if (!sgn_q[0] || step_minor) cur_x_q <= cur_x_step;
                                if (sgn_q[0] || step_minor) begin
                                    cur_y_q      <= cur_y_step;
                                    y_px_base_q  <= shared_addr_sum;
                                    line_ystep_q <= 1'b1;
                                end

                                if (lt_skip) begin
                                    if (is_gouraud) begin dda_op_q <= 2'd1; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0; st_q <= ST_DDA_RD_A; end
                                end else if (dwg_atype_q == ATYPE_ZI) st_q <= ST_PX_Z_ADDR;
                                else if (cur_needs_rmw)               st_q <= ST_PX_RMW_RD;
                                else                                  st_q <= ST_PX_COMMIT;
                            end

                            OP_TRAP: begin
                                if (cur_x_ge_xr) begin
                                    st_q <= ST_LINE_ADV;
                                end else begin
                                    cur_x_q <= cur_x_step;
                                    if (lt_skip) begin
                                        if (is_gouraud) begin dda_op_q <= 2'd1; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0; st_q <= ST_DDA_RD_A; end
                                    end else if (dwg_atype_q == ATYPE_ZI) st_q <= ST_PX_Z_ADDR;
                                    else if (cur_needs_rmw)               st_q <= ST_PX_RMW_RD;
                                    else                                  st_q <= ST_PX_COMMIT;
                                end
                            end

                            OP_ILOAD, OP_TRAP_ILOAD, OP_ILOAD_SCALE, OP_ILOAD_FILTER: begin
                                if (iload_x_done) begin
                                    st_q <= ST_LINE_ADV;
                                end else if (host_bits_rem_q == 6'd0) begin
                                    if (!bfifo_empty) begin
                                        bf_rptr_q <= bf_rptr_q + 6'd1;
                                        st_q      <= ST_ILOAD_POP;
                                    end
                                end else if (iload_is_mono) begin
                                    host_dw_q       <= {1'b0, host_dw_q[31:1]};
                                    host_bits_rem_q <= host_bits_rem_q - 6'd1;
                                    cur_x_q         <= cur_x_step;
                                    if (!cur_px_clipped && (host_dw_q[0] || !dwg_transc_q))
                                        st_q <= cur_needs_rmw ? ST_PX_RMW_RD : ST_PX_COMMIT;
                                end else if (iload_is_yuv) begin
                                    sub_cnt_q <= 5'd0;
                                    st_q      <= ST_YUV_CONV;
                                end else if (iload_is_32) begin
                                    host_bits_rem_q <= 6'd0;
                                    cur_x_q         <= cur_x_step;
                                    if (!cur_px_clipped) st_q <= cur_needs_rmw ? ST_PX_RMW_RD : ST_PX_COMMIT;
                                end else begin
                                    host_dw_q       <= {8'd0, host_dw_q[31:8]};
                                    host_bits_rem_q <= host_bits_rem_q - 6'd8;
                                    if (iload_bcnt_q == iload_last_b) begin
                                        iload_bcnt_q <= 2'd0;
                                        cur_x_q      <= cur_x_step;
                                        if (iload_do_filt)
                                            iload_prev_rgb_q <= {host_dw_q[7:0], cur_pix_q[15:0]};
                                        if (!cur_px_clipped) st_q <= cur_needs_rmw ? ST_PX_RMW_RD : ST_PX_COMMIT;
                                    end else iload_bcnt_q <= iload_bcnt_q + 2'd1;
                                end
                            end

                            OP_BITBLT, OP_FBITBLT: begin
                                if (sgn_q[1] ? (cur_x_q < trap_xl_q) : cur_x_gt_xr) begin
                                    if (wc_valid_q || (wb_cnt_q != 4'd0)) begin
                                        wb_ret_q <= WBR_LINE;
                                        st_q     <= ST_WB_FLUSH_PREP;
                                    end else st_q <= ST_LINE_ADV;
                                end else begin
                                    blt_baddr_q <= blt_is_mono ? {3'd0, blt_src_cur_q[22:3]} : blt_px_baddr;
                                    st_q        <= ST_BLT_RD_BUF;
                                end
                            end

                            OP_IDUMP: begin
                                if (cur_x_gt_xr) st_q <= ST_LINE_ADV;
                                else             st_q <= ST_IDUMP_RD;
                            end

                            default: rem_lines_q <= 13'd0;
                        endcase
                    end
                end

                // Single shared end-of-scanline advance for TRAP, ILOAD, BITBLT, IDUMP
                ST_LINE_ADV: begin
                    rem_lines_q    <= rem_lines_dec;
                    cur_y_q        <= cur_y_step;
                    y_px_base_q    <= shared_addr_sum;
                    line_ystep_q   <= 1'b1;
                    iload_yuv_hi_q <= 1'b0;
                    if (!dwg_linear_q) begin host_bits_rem_q <= 6'd0; iload_bcnt_q <= 2'd0; end

                    if ((dwg_opcode_q == OP_TRAP) || (dwg_opcode_q == OP_TRAP_ILOAD)) begin
                        ar4_q <= ar_sum[17:0]; // ar4 + ar5
                        if (is_gouraud) begin
                            dda_op_q <= 2'd2; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b1;
                            st_q <= ST_DDA_RD_A;
                        end else st_q <= ST_TRAP_EDGE_L;
                    end else begin
                        cur_x_q        <= (is_blt_op && sgn_q[1]) ? trap_xr_q : trap_xl_q;
                        blt_adv_pend_q <= 1'b1;
                        blt_cache_v_q  <= 1'b0;
                        if ((dwg_opcode_q == OP_IDUMP) && !dwg_linear_q && (idump_bytes_q != 2'd0))
                            idump_hold_q <= 1'b1;
                        st_q <= ST_EXEC_STEP;
                    end
                end

                ST_TRAP_EDGE_L: begin
                    if (ar4_step_cond) begin
                        ar4_q     <= ar_sum[17:0]; // ar4 + ar6
                        trap_xl_q <= cur_x_step;
                        if (is_gouraud) begin
                            dda_op_q <= 2'd3; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b1;
                            st_q <= ST_DDA_RD_A;
                        end
                    end else begin
                        ar1_q <= ar_sum; // ar1 + ar2
                        st_q  <= ST_TRAP_EDGE_R;
                    end
                end

                ST_TRAP_EDGE_R: begin
                    if ((ar1_q < 24'sd0) && (ar0_q > 18'sd0)) begin
                        ar1_q     <= ar_sum; // ar1 + ar0
                        trap_xr_q <= cur_x_step;
                    end else begin
                        cur_x_q <= trap_xl_q;
                        if (is_gouraud) begin
                            dda_op_q <= 2'd0; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0;
                            st_q <= ST_DDA_RD_A;
                        end else st_q <= ST_EXEC_STEP;
                    end
                end

                ST_ILOAD_POP: begin
                    host_dw_q       <= (dwg_bltmod_q == BLTMOD_BMONOWF)
                                       ? bitrev_bytes32(bf_rd_q[31:0]) : bf_rd_q[31:0];
                    host_bits_rem_q <= 6'd32;
                    st_q            <= ST_EXEC_STEP;
                end

                // Channel-serial BUYUV YUV->RGB conversion (4 cycles, 1 shared adder/clamp)
                ST_YUV_CONV: begin
                    case (sub_cnt_q[1:0])
                        2'd0: begin cur_r_q <= yuv_ch_out; sub_cnt_q <= 5'd1; end
                        2'd1: begin cur_g_q <= yuv_ch_out; sub_cnt_q <= 5'd2; end
                        2'd2: begin cur_b_q <= yuv_ch_out; sub_cnt_q <= 5'd3; end
                        default: begin
                            cur_x_q <= cur_x_step;
                            if (!iload_yuv_hi_q) iload_yuv_hi_q <= 1'b1;
                            else begin iload_yuv_hi_q <= 1'b0; host_bits_rem_q <= 6'd0; end
                            if (!cur_px_clipped) st_q <= cur_needs_rmw ? ST_PX_RMW_RD : ST_PX_COMMIT;
                            else                 st_q <= ST_EXEC_STEP;
                        end
                    endcase
                end

                // 64B-aligned BITBLT cache check
                ST_BLT_RD_BUF: begin
                    blt_boff_q <= blt_baddr_q[2:0];
                    if (blt_cache_v_q && (blt_baddr_q[22:6] == blt_cache_tag_q)) begin
                        st_q <= ST_BLT_RD_CAP;
                    end else if (wc_valid_q || (wb_cnt_q != 4'd0)) begin
                        wb_ret_q <= WBR_BLT;
                        st_q     <= ST_WB_FLUSH_PREP;
                    end else begin
                        blt_cache_tag_q <= blt_baddr_q[22:6];
                        blt_rd_cnt_q    <= 3'd0;
                        st_q            <= ST_BLT_RD_REQ;
                    end
                end

                ST_BLT_RD_REQ: if (storm_ddr_rsp.ready) st_q <= ST_BLT_RD_RSP;

                ST_BLT_RD_RSP: if (storm_ddr_rsp.rvalid) begin
                    if (blt_rd_cnt_q == 3'd7) begin blt_cache_v_q <= 1'b1; st_q <= ST_BLT_RD_BUF; end
                    else blt_rd_cnt_q <= blt_rd_cnt_q + 3'd1;
                end

                ST_BLT_RD_CAP: begin
                    if (!blt_is_mono && (pix_pw_q == MGA_PW24) && (pw24_byte_q < 2'd2)) begin
                        pw24_byte_q <= pw24_byte_q + 2'd1;
                        blt_baddr_q <= shared_addr_sum;
                        st_q        <= ST_BLT_RD_BUF;
                    end else begin
                        pw24_byte_q   <= 2'd0;
                        cur_x_q       <= cur_x_step;
                        blt_src_cur_q <= shared_addr_sum;
                        if (!cur_px_clipped && (!blt_is_mono || blt_mbit || !dwg_transc_q))
                            st_q <= cur_needs_rmw ? ST_PX_RMW_RD : ST_PX_COMMIT;
                        else
                            st_q <= ST_EXEC_STEP;
                    end
                end

                // Add ZORG from dda_ram[16] to Z pixel offset
                ST_PX_Z_ADDR: begin
                    cur_z_baddr_q <= shared_addr_sum;
                    st_q          <= ST_PX_Z_RD_REQ;
                end

                ST_PX_Z_RD_REQ: if (storm_ddr_rsp.ready) st_q <= ST_PX_Z_RD_RSP;

                ST_PX_Z_RD_RSP: if (storm_ddr_rsp.rvalid) begin
                    logic [15:0] z_old;
                    z_old = storm_ddr_rsp.rdata[{cur_z_baddr_q[2:1], 4'd0} +: 16];
                    if (z_test_pass(dwg_zmode_q, cur_zval_q, z_old)) st_q <= ST_PX_Z_WR_REQ;
                    else begin dda_op_q <= 2'd1; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0; st_q <= ST_DDA_RD_A; end
                end

                ST_PX_Z_WR_REQ: if (storm_ddr_rsp.ready) st_q <= ST_PX_COMMIT;

                ST_PX_RMW_RD: begin
                    if (wc_valid_q || (wb_cnt_q != 4'd0)) begin
                        wb_ret_q <= WBR_RMW;
                        st_q     <= ST_WB_FLUSH_PREP;
                    end else if (storm_ddr_rsp.ready) st_q <= ST_PX_RMW_RSP;
                end

                ST_PX_RMW_RSP: if (storm_ddr_rsp.rvalid) begin
                    if (pix_pw_q == MGA_PW24) begin
                        tmp32_q[{pw24_byte_q, 3'b000} +: 8] <= ddr_ext_byte;
                        if (pw24_byte_q == 2'd2) begin
                            pw24_byte_q <= 2'd0;
                            st_q        <= ST_PX_RMW_APPLY;
                        end else begin
                            pw24_byte_q <= pw24_byte_q + 2'd1;
                            st_q        <= ST_PX_RMW_RD;
                        end
                    end else begin
                        tmp32_q     <= ddr_aligned_pix;
                        pw24_byte_q <= 2'd0;
                        st_q        <= ST_PX_RMW_APPLY;
                    end
                end

                // Byte-serial 8-bit ROP + PLNWT apply (4 cycles, 8 LUTs vs 64 LUTs)
                ST_PX_RMW_APPLY: begin
                    if (pw24_byte_q == 2'd3) begin
                        pw24_byte_q <= 2'd0;
                        st_q        <= ST_PX_COMMIT;
                    end else begin
                        pw24_byte_q <= pw24_byte_q + 2'd1;
                    end
                end

                ST_PX_COMMIT: begin
                    if (!wc_commit_ok) begin
                        wb_send_idx_q <= 4'd0;
                        wb_ret_q      <= WBR_COMMIT;
                        st_q          <= ST_WB_FLUSH_RD;
                    end else begin
                        if (wc_can_merge) begin
                            wc_be_q <= wc_be_q | px_lane_be;
                        end else begin
                            if (wc_valid_q) begin
                                if (wb_cnt_q == 4'd0) wb_base_q <= wc_qw_addr_q;
                                wb_cnt_q <= wb_cnt_q + 4'd1;
                            end
                            wc_valid_q   <= 1'b1;
                            wc_qw_addr_q <= baddr_eff[22:3];
                            wc_be_q      <= px_lane_be;
                        end

                        if ((pix_pw_q == MGA_PW24) && (pw24_byte_q < 2'd2)) begin
                            pw24_byte_q <= pw24_byte_q + 2'd1;
                            if (!wc_can_merge && wc_valid_q && (wb_cnt_q == 4'd7)) begin
                                wb_send_idx_q <= 4'd0; wb_ret_q <= WBR_COMMIT; st_q <= ST_WB_FLUSH_RD;
                            end
                        end else begin
                            pw24_byte_q <= 2'd0;
                            if (is_gouraud) begin
                                dda_op_q <= 2'd1; dda_ch_q <= 2'd0; dda_ret_trap_q <= 1'b0;
                            end
                            if (!wc_can_merge && wc_valid_q && (wb_cnt_q == 4'd7)) begin
                                wb_send_idx_q <= 4'd0;
                                wb_ret_q      <= is_gouraud ? WBR_DDA : WBR_EXEC;
                                st_q          <= ST_WB_FLUSH_RD;
                            end else begin
                                st_q <= is_gouraud ? ST_DDA_RD_A : ST_EXEC_STEP;
                            end
                        end
                    end
                end

                ST_WB_FLUSH_PREP: begin
                    if (wb_can_append) begin
                        wc_valid_q <= 1'b0;
                        if (wb_cnt_q == 4'd0) wb_base_q <= wc_qw_addr_q;
                        wb_cnt_q <= wb_cnt_q + 4'd1;
                    end
                    wb_send_idx_q <= 4'd0;
                    st_q          <= ST_WB_FLUSH_RD;
                end

                ST_WB_FLUSH_RD: st_q <= ST_WB_FLUSH_SEND;

                ST_WB_FLUSH_SEND: if (storm_ddr_rsp.ready) begin
                    if ((wb_send_idx_q + 4'd1) >= wb_cnt_q) begin
                        wb_cnt_q <= 4'd0;
                        case (wb_ret_q)
                            WBR_EXEC:   st_q <= ST_EXEC_STEP;
                            WBR_LINE:   st_q <= ST_LINE_ADV;
                            WBR_BLT:    st_q <= ST_BLT_RD_BUF;
                            WBR_RMW:    st_q <= ST_PX_RMW_RD;
                            WBR_COMMIT: st_q <= ST_PX_COMMIT;
                            default:    st_q <= ST_DDA_RD_A;
                        endcase
                    end else wb_send_idx_q <= wb_send_idx_q + 4'd1;
                end

                ST_IDUMP_RD: if (storm_ddr_rsp.ready) st_q <= ST_IDUMP_RSP;

                ST_IDUMP_RSP: if (storm_ddr_rsp.rvalid) begin
                    if (pix_pw_q == MGA_PW24) begin
                        idump_pack_q[{pw24_byte_q, 3'b000} +: 8] <= ddr_ext_byte;
                        if (pw24_byte_q == 2'd2) begin
                            pw24_byte_q <= 2'd0; cur_x_q <= cur_x_step;
                            idump_bytes_q <= 2'd0; idump_hold_q <= 1'b1; st_q <= ST_EXEC_STEP;
                        end else begin
                            pw24_byte_q <= pw24_byte_q + 2'd1; st_q <= ST_IDUMP_RD;
                        end
                    end else begin
                        cur_x_q <= cur_x_step;
                        st_q    <= ST_EXEC_STEP;
                        case (pix_pw_q)
                            MGA_PW8: begin
                                idump_pack_q[{idump_bytes_q, 3'b000} +: 8] <= ddr_ext_byte;
                                if (idump_bytes_q == 2'd3) begin idump_bytes_q <= 2'd0; idump_hold_q <= 1'b1; end
                                else idump_bytes_q <= idump_bytes_q + 2'd1;
                            end
                            MGA_PW16: begin
                                idump_pack_q[{idump_bytes_q[1], 4'd0} +: 16] <= ddr_aligned_pix[15:0];
                                if (idump_bytes_q == 2'd2) begin idump_bytes_q <= 2'd0; idump_hold_q <= 1'b1; end
                                else idump_bytes_q <= 2'd2;
                            end
                            default: begin idump_pack_q <= ddr_aligned_pix; idump_bytes_q <= 2'd0; idump_hold_q <= 1'b1; end
                        endcase
                    end
                end

                default: st_q <= ST_IDLE;
            endcase
        end
    end

endmodule
