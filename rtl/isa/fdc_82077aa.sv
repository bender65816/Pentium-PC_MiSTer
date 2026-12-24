// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Intel 82077AA dual-drive floppy disk controller (LDN 0).
// Reference: Intel 82077AA Datasheet (290166) and Winbond W83977TF Datasheet.

module fdc_82077aa
    import isa_pkg::*;
(
    input  logic             clk_cpu,
    input  logic             pci_ce,
    input  logic             rst,
    input  logic             por_rst,
    input  logic             io_sel,
    input  logic [2:0]       io_addr,
    input  logic             io_rd,
    input  logic             io_wr,
    input  logic [7:0]       io_wdata,
    output logic [7:0]       io_rdata,
    input  logic             dma_dack,
    input  logic             dma_ior,
    input  logic             dma_iow,
    input  logic             dma_tc,
    input  logic [7:0]       dma_wdata,
    output logic [7:0]       dma_rdata,
    output logic             dma_drq,
    output logic             irq_o,
    input  blk_hps_i_t [1:0] fdd_blk_i,
    output blk_hps_o_t [1:0] fdd_blk_o
);

    // 1 KB (2 x 512B) reset-free M10K sector buffer split by byte lane (avoid 276020).
    (* ramstyle = "M10K" *) logic [7:0] sec_lo [0:511];
    (* ramstyle = "M10K" *) logic [7:0] sec_hi [0:511];

    logic [8:0] ram_addr;
    logic       ram_we_lo, ram_we_hi;
    logic [7:0] ram_wdata_lo, ram_wdata_hi;
    logic [7:0] ram_q_lo, ram_q_hi;

    always_ff @(posedge clk_cpu) begin
        if (ram_we_lo) sec_lo[ram_addr] <= ram_wdata_lo;
        ram_q_lo <= sec_lo[ram_addr];
    end

    always_ff @(posedge clk_cpu) begin
        if (ram_we_hi) sec_hi[ram_addr] <= ram_wdata_hi;
        ram_q_hi <= sec_hi[ram_addr];
    end

    // Drive geometry latched from img_mounted / img_size (360K..2.88M).
    logic       drv_mounted_q [0:1];
    logic       drv_ro_q      [0:1];
    logic       drv_dskchg_q  [0:1];
    logic [6:0] drv_cyls_q    [0:1];
    logic [1:0] drv_heads_q   [0:1];
    logic [5:0] drv_spt_q     [0:1];
    logic [7:0] cur_cyl_q     [0:1];

    // Standard 82077AA host registers.
    logic [7:0] dor_q;
    logic [1:0] tdr_q;
    logic       in_reset_q;

    // SPECIFY / CONFIGURE / PERPENDICULAR / LOCK state.
    logic [7:0] srt_hut_q;
    logic [7:0] hlt_nd_q;
    logic       non_dma_q;
    logic [7:0] cfg_byte_q;
    logic [7:0] pretrk_q;
    logic [5:0] perp_cfg_q;
    logic       lock_q;

    // Interrupt state: compact 2-bit/drive sense-interrupt queue + result IRQ.
    logic [3:0] pend_int_q;
    logic [3:0] pend_rst_q;
    logic [3:0] pend_hd_q;
    logic       irq_q;

    typedef enum logic [3:0] {
        ST_IDLE        = 4'd0,
        ST_CMD_PARAMS  = 4'd1,
        ST_EXEC_PREP   = 4'd2,
        ST_HPS_RD_REQ  = 4'd3,
        ST_HPS_RD_WAIT = 4'd4,
        ST_RD_PREFETCH = 4'd5,
        ST_RD_XFER     = 4'd6,
        ST_WR_XFER     = 4'd7,
        ST_WR_PAD      = 4'd8,
        ST_HPS_WR_REQ  = 4'd9,
        ST_HPS_WR_WAIT = 4'd10,
        ST_FMT_ID      = 4'd11,
        ST_FMT_FILL    = 4'd12,
        ST_RESULT      = 4'd13
    } fdc_state_e;

    (* syn_encoding = "user" *) fdc_state_e state_q;

    // Result presentation mode: 0=7-byte std, 1=1/2-byte {res_b0,res_b1}, 2=10-byte DUMPREG.
    logic [1:0]  res_mode_q;
    logic [7:0]  res_b0_q;
    logic [7:0]  res_b1_q;
    logic [3:0]  phase_idx_q;
    logic [3:0]  phase_len_q;

    logic [7:0]  cmd_op_q;
    logic        cmd_mt_q;
    logic [1:0]  cmd_ds_q;
    logic        cmd_hd_q;
    logic        active_drv_q;
    logic [7:0]  xfer_c_q;
    logic [7:0]  xfer_h_q;
    logic [7:0]  xfer_r_q;
    logic [7:0]  xfer_n_q;
    logic [7:0]  xfer_eot_q;
    logic [7:0]  fmt_sc_q;
    logic [7:0]  fmt_fill_q;
    logic [7:0]  fmt_sec_idx_q;
    logic [1:0]  fmt_id_idx_q;
    logic [8:0]  byte_idx_q;
    logic [8:0]  sec_len_m1_q;
    logic [7:0]  fill_word_q;
    logic        tc_seen_q;
    logic        is_write_op_q;
    logic        is_format_op_q;
    logic [12:0] active_lba_q;
    logic        sd_rd_q [0:1];
    logic        sd_wr_q [0:1];
    logic        sd_ack_seen_q;

    // Single shared 13-bit sector-count geometry decoder (360K..2.88M).
    function automatic logic [14:0] decode_geom_sec(input logic [12:0] nsec);
        if (nsec <= 13'd360)       return {7'd40, 2'd1, 6'd9};
        else if (nsec <= 13'd640)  return {7'd40, 2'd2, 6'd8};
        else if (nsec <= 13'd720)  return {7'd40, 2'd2, 6'd9};
        else if (nsec <= 13'd1440) return {7'd80, 2'd2, 6'd9};
        else if (nsec <= 13'd2400) return {7'd80, 2'd2, 6'd15};
        else if (nsec <= 13'd2880) return {7'd80, 2'd2, 6'd18};
        else if (nsec <= 13'd3360) return {7'd80, 2'd2, 6'd21};
        else                       return {7'd80, 2'd2, 6'd36};
    endfunction

    // Single shared zero-DSP CHS -> 13-bit LBA translator (0..5759 for 2.88M).
    wire [7:0]  lba_r_safe = (xfer_r_q == 8'd0) ? 8'd1 : xfer_r_q;
    wire [7:0]  lba_trk_w  = (drv_heads_q[active_drv_q] == 2'd2) ? {xfer_c_q[6:0], xfer_h_q[0]} : xfer_c_q;
    logic [12:0] lba_trk_x_spt;
    always_comb begin
        case (drv_spt_q[active_drv_q])
            6'd8:    lba_trk_x_spt = {2'd0, lba_trk_w, 3'd0};
            6'd9:    lba_trk_x_spt = {2'd0, lba_trk_w, 3'd0} + {5'd0, lba_trk_w};
            6'd15:   lba_trk_x_spt = {1'd0, lba_trk_w, 4'd0} - {5'd0, lba_trk_w};
            6'd18:   lba_trk_x_spt = {1'd0, lba_trk_w, 4'd0} + {4'd0, lba_trk_w, 1'd0};
            6'd21:   lba_trk_x_spt = {1'd0, lba_trk_w, 4'd0} + {3'd0, lba_trk_w, 2'd0} + {5'd0, lba_trk_w};
            default: lba_trk_x_spt = {lba_trk_w, 5'd0} + {3'd0, lba_trk_w, 2'd0};
        endcase
    end
    wire [12:0] cur_lba_w = lba_trk_x_spt + {5'd0, (lba_r_safe - 8'd1)};

    function automatic logic [3:0] cmd_total_len(input logic [7:0] op);
        case (op[4:0])
            5'h02:   return 4'd9;
            5'h03:   return 4'd3;
            5'h04:   return 4'd2;
            5'h05:   return 4'd9;
            5'h06:   return 4'd9;
            5'h07:   return 4'd2;
            5'h08:   return 4'd1;
            5'h09:   return 4'd9;
            5'h0A:   return 4'd2;
            5'h0C:   return 4'd9;
            5'h0D:   return 4'd6;
            5'h0E:   return 4'd1;
            5'h0F:   return 4'd3;
            5'h10:   return 4'd1;
            5'h12:   return 4'd2;
            5'h13:   return 4'd4;
            5'h14:   return 4'd1;
            default: return 4'd1;
        endcase
    endfunction

    function automatic logic [8:0] calc_sec_len_m1(input logic [7:0] n_val, input logic [7:0] dtl_val);
        case (n_val)
            8'd0:    return (dtl_val == 8'd0) ? 9'd255 : {1'b0, (dtl_val - 8'd1)};
            8'd1:    return 9'd255;
            default: return 9'd511;
        endcase
    endfunction

    // M10K port mux between HPS (clk_cpu ungated) and FDC byte engine.
    wire        hps_active    = (state_q == ST_HPS_RD_WAIT) || (state_q == ST_HPS_WR_WAIT);
    wire        hps_wr_pulse  = (state_q == ST_HPS_RD_WAIT) && fdd_blk_i[active_drv_q].sd_ack && fdd_blk_i[active_drv_q].sd_buff_wr;
    wire [7:0]  hps_word_addr = fdd_blk_i[active_drv_q].sd_buff_addr[7:0];
    wire [15:0] hps_dout      = fdd_blk_i[active_drv_q].sd_buff_dout;

    wire       fifo_rd_ev  = pci_ce && io_sel && io_rd && (io_addr == 3'd5);
    wire       fifo_wr_ev  = pci_ce && io_sel && io_wr && (io_addr == 3'd5);
    wire       dma_rd_ev   = pci_ce && dma_dack && dma_ior;
    wire       dma_wr_ev   = pci_ce && dma_dack && dma_iow;
    wire       xfer_rd_ev  = non_dma_q ? fifo_rd_ev : dma_rd_ev;
    wire       xfer_wr_ev  = non_dma_q ? fifo_wr_ev : dma_wr_ev;
    wire [7:0] xfer_wbyte  = non_dma_q ? io_wdata : dma_wdata;
    wire [7:0] cur_rd_byte = byte_idx_q[0] ? ram_q_hi : ram_q_lo;

    wire       fdc_ram_we    = ((state_q == ST_WR_XFER) && xfer_wr_ev) || (state_q == ST_WR_PAD);
    wire [7:0] fdc_ram_wdata = (state_q == ST_WR_PAD) ? 8'h00 : xfer_wbyte;

    always_comb begin
        if (hps_active) begin
            ram_addr     = {active_drv_q, hps_word_addr};
            ram_we_lo    = hps_wr_pulse;
            ram_we_hi    = hps_wr_pulse;
            ram_wdata_lo = hps_dout[7:0];
            ram_wdata_hi = hps_dout[15:8];
        end else if (state_q == ST_FMT_FILL) begin
            ram_addr     = {active_drv_q, fill_word_q};
            ram_we_lo    = 1'b1;
            ram_we_hi    = 1'b1;
            ram_wdata_lo = fmt_fill_q;
            ram_wdata_hi = fmt_fill_q;
        end else begin
            ram_addr     = {active_drv_q, byte_idx_q[8:1]};
            ram_we_lo    = fdc_ram_we && !byte_idx_q[0];
            ram_we_hi    = fdc_ram_we &&  byte_idx_q[0];
            ram_wdata_lo = fdc_ram_wdata;
            ram_wdata_hi = fdc_ram_wdata;
        end
    end

    always_comb begin
        for (int d = 0; d < 2; d = d + 1) begin
            fdd_blk_o[d]             = BLK_HPS_O_IDLE;
            fdd_blk_o[d].sd_lba      = {19'd0, active_lba_q};
            fdd_blk_o[d].sd_blk_cnt  = 6'd0;
            fdd_blk_o[d].sd_rd       = sd_rd_q[d];
            fdd_blk_o[d].sd_wr       = sd_wr_q[d];
            fdd_blk_o[d].sd_buff_din = {ram_q_hi, ram_q_lo};
        end
    end

    // Direct register-sourced result read mux (eliminates 80-FF result buffer).
    logic [7:0] res_rd_byte;
    always_comb begin
        res_rd_byte = 8'h00;
        case (res_mode_q)
            2'd0: begin // 7-byte standard result {ST0, ST1, ST2, C, H, R, N}
                case (phase_idx_q)
                    4'd0: res_rd_byte = res_b0_q;
                    4'd1: res_rd_byte = res_b1_q;
                    4'd2: res_rd_byte = 8'h00;
                    4'd3: res_rd_byte = xfer_c_q;
                    4'd4: res_rd_byte = xfer_h_q;
                    4'd5: res_rd_byte = xfer_r_q;
                    4'd6: res_rd_byte = xfer_n_q;
                    default: res_rd_byte = 8'h00;
                endcase
            end
            2'd1: begin // 1- or 2-byte immediate result (SIS, SDS, VERSION, LOCK, INVALID)
                res_rd_byte = (phase_idx_q == 4'd0) ? res_b0_q : res_b1_q;
            end
            default: begin // 10-byte DUMPREG
                case (phase_idx_q)
                    4'd0: res_rd_byte = cur_cyl_q[0];
                    4'd1: res_rd_byte = cur_cyl_q[1];
                    4'd4: res_rd_byte = srt_hut_q;
                    4'd5: res_rd_byte = hlt_nd_q;
                    4'd6: res_rd_byte = xfer_eot_q;
                    4'd7: res_rd_byte = {lock_q, 1'b0, perp_cfg_q};
                    4'd8: res_rd_byte = cfg_byte_q;
                    4'd9: res_rd_byte = pretrk_q;
                    default: res_rd_byte = 8'h00;
                endcase
            end
        endcase
    end

    logic [7:0] msr_val;
    always_comb begin
        msr_val = 8'h00;
        if (!in_reset_q) begin
            case (state_q)
                ST_IDLE:       msr_val = 8'h80;
                ST_CMD_PARAMS: msr_val = 8'h90;
                ST_RD_XFER:    msr_val = non_dma_q ? 8'hF0 : 8'h10;
                ST_WR_XFER,
                ST_FMT_ID:     msr_val = non_dma_q ? 8'hB0 : 8'h10;
                ST_RESULT:     msr_val = 8'hD0;
                default:       msr_val = 8'h10;
            endcase
        end
    end

    wire cur_sel_drv   = dor_q[0];
    wire cur_sel_valid = !dor_q[1];
    wire cur_trk0      = cur_sel_valid && (cur_cyl_q[cur_sel_drv] == 8'h00);
    wire cur_wp        = cur_sel_valid && drv_ro_q[cur_sel_drv];
    wire cur_dskchg    = cur_sel_valid ? (drv_dskchg_q[cur_sel_drv] || !drv_mounted_q[cur_sel_drv]) : 1'b1;

    always_comb begin
        case (io_addr)
            3'd0:    io_rdata = {irq_q, 2'b00, cur_trk0, 1'b0, xfer_h_q[0], cur_wp, 1'b0};
            3'd1:    io_rdata = {2'b11, dor_q[1:0], 2'b00, dor_q[5], dor_q[4]};
            3'd2:    io_rdata = dor_q;
            3'd3:    io_rdata = {6'd0, tdr_q};
            3'd4:    io_rdata = msr_val;
            3'd5:    io_rdata = (state_q == ST_RESULT) ? res_rd_byte : cur_rd_byte;
            3'd7:    io_rdata = {cur_dskchg, 7'h7F};
            default: io_rdata = 8'hFF;
        endcase
    end

    assign dma_rdata = cur_rd_byte;
    assign dma_drq   = !in_reset_q && dor_q[3] && !non_dma_q &&
                       ((state_q == ST_RD_XFER) || (state_q == ST_WR_XFER) || (state_q == ST_FMT_ID));
    assign irq_o     = dor_q[3] && irq_q;

    // Next-sector CHS advancement helper.
    logic [7:0] next_c_w, next_h_w, next_r_w;
    logic       has_more_sec_w;
    always_comb begin
        if (xfer_r_q < xfer_eot_q) begin
            next_c_w       = xfer_c_q;
            next_h_w       = xfer_h_q;
            next_r_w       = xfer_r_q + 8'd1;
            has_more_sec_w = 1'b1;
        end else if (cmd_mt_q && (xfer_h_q == 8'd0) && (drv_heads_q[active_drv_q] == 2'd2)) begin
            next_c_w       = xfer_c_q;
            next_h_w       = 8'd1;
            next_r_w       = 8'd1;
            has_more_sec_w = 1'b1;
        end else begin
            next_c_w       = xfer_c_q + 8'd1;
            next_h_w       = cmd_mt_q ? 8'd0 : xfer_h_q;
            next_r_w       = 8'd1;
            has_more_sec_w = 1'b0;
        end
    end

    wire [3:0]  op_clen_w    = cmd_total_len(io_wdata);
    wire        dor_wr_ev    = pci_ce && io_sel && io_wr && (io_addr == 3'd2);
    wire        dsr_wr_ev    = pci_ce && io_sel && io_wr && (io_addr == 3'd4);
    wire        dor_assert_r = dor_wr_ev && !io_wdata[2];
    wire        dor_exit_r   = dor_wr_ev && !dor_q[2] && io_wdata[2];
    wire        dsr_swrst_r  = dsr_wr_ev && io_wdata[7];
    wire        sw_reset_ev  = dor_assert_r || dsr_swrst_r;

    wire        mnt_sel_d0   = fdd_blk_i[0].img_mounted;
    wire [12:0] mnt_nsec_w   = mnt_sel_d0 ? fdd_blk_i[0].img_size[21:9] : fdd_blk_i[1].img_size[21:9];
    wire        mnt_nz_w     = mnt_sel_d0 ? (|fdd_blk_i[0].img_size[23:9]) : (|fdd_blk_i[1].img_size[23:9]);
    wire [14:0] mnt_geom_w   = decode_geom_sec(mnt_nsec_w);

    wire [7:0]  seek_cur_c_w = cmd_ds_q[1] ? 8'd0 : cur_cyl_q[cmd_ds_q[0]];
    logic [7:0] seek_new_c_w;
    always_comb begin
        if (cmd_op_q[7]) begin
            if (cmd_op_q[6]) seek_new_c_w = seek_cur_c_w + io_wdata;
            else             seek_new_c_w = (seek_cur_c_w > io_wdata) ? (seek_cur_c_w - io_wdata) : 8'd0;
        end else begin
            seek_new_c_w = io_wdata;
        end
    end

    wire [1:0] sds_ds_w  = io_wdata[1:0];
    wire       sds_hd_w  = io_wdata[2];
    wire       sds_wp_w  = !sds_ds_w[1] && drv_ro_q[sds_ds_w[0]];
    wire [7:0] sds_cyl_w = sds_ds_w[1] ? 8'd0 : cur_cyl_q[sds_ds_w[0]];
    wire       sds_t0_w  = (sds_cyl_w == 8'd0);

    // Geometry mount latching (ungated clk_cpu): persists across warm resets and PLL switches.
    always_ff @(posedge clk_cpu) begin
        if (por_rst) begin
            for (int d = 0; d < 2; d = d + 1) begin
                drv_mounted_q[d] <= 1'b0;
                drv_ro_q[d]      <= 1'b0;
                drv_cyls_q[d]    <= 7'd80;
                drv_heads_q[d]   <= 2'd2;
                drv_spt_q[d]     <= 6'd18;
            end
        end else if (fdd_blk_i[0].img_mounted) begin
            if (mnt_nz_w) begin
                drv_mounted_q[0] <= 1'b1;
                drv_ro_q[0]      <= fdd_blk_i[0].img_readonly;
                drv_cyls_q[0]    <= mnt_geom_w[14:8];
                drv_heads_q[0]   <= mnt_geom_w[7:6];
                drv_spt_q[0]     <= mnt_geom_w[5:0];
            end else begin
                drv_mounted_q[0] <= 1'b0;
                drv_ro_q[0]      <= 1'b0;
            end
        end else if (fdd_blk_i[1].img_mounted) begin
            if (mnt_nz_w) begin
                drv_mounted_q[1] <= 1'b1;
                drv_ro_q[1]      <= fdd_blk_i[1].img_readonly;
                drv_cyls_q[1]    <= mnt_geom_w[14:8];
                drv_heads_q[1]   <= mnt_geom_w[7:6];
                drv_spt_q[1]     <= mnt_geom_w[5:0];
            end else begin
                drv_mounted_q[1] <= 1'b0;
                drv_ro_q[1]      <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (por_rst || rst) begin
            drv_dskchg_q[0] <= 1'b1;
            drv_dskchg_q[1] <= 1'b1;
        end else begin
            if (fdd_blk_i[0].img_mounted) drv_dskchg_q[0] <= 1'b1;
            else if (fdd_blk_i[1].img_mounted) drv_dskchg_q[1] <= 1'b1;

            if (pci_ce && !in_reset_q && (state_q == ST_CMD_PARAMS) && fifo_wr_ev &&
                (phase_idx_q == (phase_len_q - 4'd1))) begin
                if ((cmd_op_q[4:0] == 5'h07) && !io_wdata[1] && drv_mounted_q[io_wdata[0]]) begin
                    drv_dskchg_q[io_wdata[0]] <= 1'b0;
                end else if ((cmd_op_q[4:0] == 5'h0F) && !cmd_ds_q[1] && drv_mounted_q[cmd_ds_q[0]]) begin
                    drv_dskchg_q[cmd_ds_q[0]] <= 1'b0;
                end
            end
        end
    end

    // Main controller registers & FSM.
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            dor_q          <= 8'h00;
            tdr_q          <= 2'd0;
            in_reset_q     <= 1'b1;
            srt_hut_q      <= 8'h00;
            hlt_nd_q       <= 8'h00;
            non_dma_q      <= 1'b0;
            cfg_byte_q     <= 8'h00;
            pretrk_q       <= 8'h00;
            perp_cfg_q     <= 6'd0;
            lock_q         <= 1'b0;
            pend_int_q     <= 4'b0000;
            pend_rst_q     <= 4'b0000;
            pend_hd_q      <= 4'b0000;
            irq_q          <= 1'b0;
            state_q        <= ST_IDLE;
            res_mode_q     <= 2'd0;
            res_b0_q       <= 8'h00;
            res_b1_q       <= 8'h00;
            phase_idx_q    <= 4'd0;
            phase_len_q    <= 4'd0;
            cmd_op_q       <= 8'h00;
            cmd_mt_q       <= 1'b0;
            cmd_ds_q       <= 2'd0;
            cmd_hd_q       <= 1'b0;
            active_drv_q   <= 1'b0;
            xfer_c_q       <= 8'd0;
            xfer_h_q       <= 8'd0;
            xfer_r_q       <= 8'd1;
            xfer_n_q       <= 8'd2;
            xfer_eot_q     <= 8'd18;
            fmt_sc_q       <= 8'd18;
            fmt_fill_q     <= 8'hF6;
            fmt_sec_idx_q  <= 8'd0;
            fmt_id_idx_q   <= 2'd0;
            byte_idx_q     <= 9'd0;
            sec_len_m1_q   <= 9'd511;
            fill_word_q    <= 8'd0;
            tc_seen_q      <= 1'b0;
            is_write_op_q  <= 1'b0;
            is_format_op_q <= 1'b0;
            active_lba_q   <= 13'd0;
            sd_rd_q[0]     <= 1'b0;
            sd_rd_q[1]     <= 1'b0;
            sd_wr_q[0]     <= 1'b0;
            sd_wr_q[1]     <= 1'b0;
            sd_ack_seen_q  <= 1'b0;
            cur_cyl_q[0]   <= 8'd0;
            cur_cyl_q[1]   <= 8'd0;
        end else begin
            if (pci_ce && io_sel && io_wr) begin
                case (io_addr)
                    3'd2: begin
                        dor_q <= io_wdata;
                        if (!io_wdata[2]) begin
                            in_reset_q <= 1'b1;
                        end else if (dor_exit_r) begin
                            in_reset_q <= 1'b0;
                            if (!cfg_byte_q[4]) begin
                                pend_int_q <= 4'b1111;
                                pend_rst_q <= 4'b1111;
                                pend_hd_q  <= 4'b0000;
                                irq_q      <= 1'b1;
                            end
                        end
                    end
                    3'd3: tdr_q <= io_wdata[1:0];
                    3'd4: begin
                        if (io_wdata[7] && !cfg_byte_q[4]) begin
                            pend_int_q <= 4'b1111;
                            pend_rst_q <= 4'b1111;
                            pend_hd_q  <= 4'b0000;
                            irq_q      <= 1'b1;
                        end
                    end
                    default: ;
                endcase
            end

            if (sw_reset_ev) begin
                state_q       <= ST_IDLE;
                sd_rd_q[0]    <= 1'b0;
                sd_rd_q[1]    <= 1'b0;
                sd_wr_q[0]    <= 1'b0;
                sd_wr_q[1]    <= 1'b0;
                sd_ack_seen_q <= 1'b0;
                tc_seen_q     <= 1'b0;
                if (!lock_q) begin
                    cfg_byte_q <= 8'h00;
                    pretrk_q   <= 8'h00;
                end
                if (dor_assert_r) begin
                    irq_q      <= 1'b0;
                    pend_int_q <= 4'b0000;
                end
            end else if (!in_reset_q) begin
                case (state_q)
                    ST_IDLE: begin
                        if (fifo_wr_ev) begin
                            cmd_op_q    <= io_wdata;
                            cmd_mt_q    <= io_wdata[7];
                            phase_len_q <= op_clen_w;
                            phase_idx_q <= 4'd1;
                            if (io_wdata[4:0] != 5'h08) begin
                                pend_int_q <= pend_int_q & ~pend_rst_q;
                                pend_rst_q <= 4'b0000;
                                irq_q      <= |(pend_int_q & ~pend_rst_q);
                            end
                            if (op_clen_w == 4'd1) begin
                                phase_idx_q <= 4'd0;
                                res_mode_q  <= 2'd1;
                                state_q     <= ST_RESULT;
                                case (io_wdata[4:0])
                                    5'h08: begin // SENSE INTERRUPT STATUS
                                        if (pend_int_q[0]) begin
                                            res_b0_q      <= pend_rst_q[0] ? 8'hC0 : {3'b001, 2'b00, pend_hd_q[0], 2'd0};
                                            res_b1_q      <= cur_cyl_q[0];
                                            phase_len_q   <= 4'd2;
                                            pend_int_q[0] <= 1'b0;
                                            irq_q         <= (pend_int_q[3:1] != 3'b000);
                                        end else if (pend_int_q[1]) begin
                                            res_b0_q      <= pend_rst_q[1] ? 8'hC1 : {3'b001, 2'b00, pend_hd_q[1], 2'd1};
                                            res_b1_q      <= cur_cyl_q[1];
                                            phase_len_q   <= 4'd2;
                                            pend_int_q[1] <= 1'b0;
                                            irq_q         <= (pend_int_q[3:2] != 2'b00);
                                        end else if (pend_int_q[2]) begin
                                            res_b0_q      <= pend_rst_q[2] ? 8'hC2 : {3'b001, 2'b00, pend_hd_q[2], 2'd2};
                                            res_b1_q      <= 8'd0;
                                            phase_len_q   <= 4'd2;
                                            pend_int_q[2] <= 1'b0;
                                            irq_q         <= pend_int_q[3];
                                        end else if (pend_int_q[3]) begin
                                            res_b0_q      <= pend_rst_q[3] ? 8'hC3 : {3'b001, 2'b00, pend_hd_q[3], 2'd3};
                                            res_b1_q      <= 8'd0;
                                            phase_len_q   <= 4'd2;
                                            pend_int_q[3] <= 1'b0;
                                            irq_q         <= 1'b0;
                                        end else begin
                                            res_b0_q    <= 8'h80;
                                            phase_len_q <= 4'd1;
                                            irq_q       <= 1'b0;
                                        end
                                    end
                                    5'h0E: begin res_mode_q <= 2'd2; phase_len_q <= 4'd10; end
                                    5'h10: begin res_b0_q   <= 8'h90; phase_len_q <= 4'd1; end
                                    5'h14: begin
                                        lock_q      <= io_wdata[7];
                                        res_b0_q    <= {3'b000, io_wdata[7], 4'b0000};
                                        phase_len_q <= 4'd1;
                                    end
                                    default: begin res_b0_q <= 8'h80; phase_len_q <= 4'd1; end
                                endcase
                            end else begin
                                state_q <= ST_CMD_PARAMS;
                            end
                        end
                    end

                    ST_CMD_PARAMS: begin
                        if (fifo_wr_ev) begin
                            // Direct stream-in of command parameters (no 10-byte staging array).
                            case (cmd_op_q[4:0])
                                5'h03: begin // SPECIFY
                                    if (phase_idx_q == 4'd1) srt_hut_q <= io_wdata;
                                    else begin
                                        hlt_nd_q  <= io_wdata;
                                        non_dma_q <= io_wdata[0];
                                    end
                                end
                                5'h0F: begin // SEEK / RELATIVE SEEK
                                    if (phase_idx_q == 4'd1) begin
                                        cmd_ds_q <= io_wdata[1:0];
                                        cmd_hd_q <= io_wdata[2];
                                    end
                                end
                                5'h13: begin // CONFIGURE
                                    if (phase_idx_q == 4'd2) cfg_byte_q <= io_wdata;
                                    else if (phase_idx_q == 4'd3) pretrk_q <= io_wdata;
                                end
                                5'h02, 5'h05, 5'h06, 5'h09, 5'h0C: begin // READ/WRITE/READ TRACK
                                    case (phase_idx_q)
                                        4'd1: begin cmd_ds_q <= io_wdata[1:0]; active_drv_q <= io_wdata[0]; end
                                        4'd2: xfer_c_q   <= io_wdata;
                                        4'd3: xfer_h_q   <= io_wdata;
                                        4'd4: xfer_r_q   <= (cmd_op_q[4:0] == 5'h02) ? 8'd1 : io_wdata;
                                        4'd5: xfer_n_q   <= io_wdata;
                                        4'd6: xfer_eot_q <= io_wdata;
                                        4'd8: sec_len_m1_q <= calc_sec_len_m1(xfer_n_q, io_wdata);
                                        default: ;
                                    endcase
                                end
                                5'h0D: begin // FORMAT A TRACK
                                    case (phase_idx_q)
                                        4'd1: begin
                                            cmd_ds_q     <= io_wdata[1:0];
                                            active_drv_q <= io_wdata[0];
                                            xfer_c_q     <= io_wdata[1] ? 8'd0 : cur_cyl_q[io_wdata[0]];
                                            xfer_h_q     <= {7'd0, io_wdata[2]};
                                            xfer_r_q     <= 8'd1;
                                        end
                                        4'd2: xfer_n_q   <= io_wdata;
                                        4'd3: fmt_sc_q   <= io_wdata;
                                        4'd5: fmt_fill_q <= io_wdata;
                                        default: ;
                                    endcase
                                end
                                default: ;
                            endcase

                            if (phase_idx_q == (phase_len_q - 4'd1)) begin
                                case (cmd_op_q[4:0])
                                    5'h03, 5'h13: state_q <= ST_IDLE;
                                    5'h12: begin perp_cfg_q <= io_wdata[5:0]; state_q <= ST_IDLE; end
                                    5'h04: begin // SENSE DRIVE STATUS
                                        res_b0_q    <= {1'b0, sds_wp_w, 1'b1, sds_t0_w, 1'b1, sds_hd_w, sds_ds_w};
                                        res_mode_q  <= 2'd1;
                                        phase_len_q <= 4'd1;
                                        phase_idx_q <= 4'd0;
                                        state_q     <= ST_RESULT;
                                    end
                                    5'h07: begin // RECALIBRATE
                                        if (!sds_ds_w[1]) cur_cyl_q[sds_ds_w[0]] <= 8'd0;
                                        pend_int_q[sds_ds_w] <= 1'b1;
                                        pend_rst_q[sds_ds_w] <= 1'b0;
                                        pend_hd_q[sds_ds_w]  <= 1'b0;
                                        irq_q                <= 1'b1;
                                        state_q              <= ST_IDLE;
                                    end
                                    5'h0F: begin // SEEK / RELATIVE SEEK
                                        if (!cmd_ds_q[1]) cur_cyl_q[cmd_ds_q[0]] <= seek_new_c_w;
                                        pend_int_q[cmd_ds_q] <= 1'b1;
                                        pend_rst_q[cmd_ds_q] <= 1'b0;
                                        pend_hd_q[cmd_ds_q]  <= cmd_hd_q;
                                        irq_q                <= 1'b1;
                                        state_q              <= ST_IDLE;
                                    end
                                    5'h0A: begin // READ ID
                                        res_b0_q    <= {(!sds_ds_w[1] && drv_mounted_q[sds_ds_w[0]]) ? 2'b00 : 2'b01, 3'b000, sds_hd_w, sds_ds_w};
                                        res_b1_q    <= (!sds_ds_w[1] && drv_mounted_q[sds_ds_w[0]]) ? 8'h00 : 8'h01;
                                        xfer_c_q    <= sds_cyl_w;
                                        xfer_h_q    <= {7'd0, sds_hd_w};
                                        xfer_r_q    <= 8'd1;
                                        xfer_n_q    <= 8'd2;
                                        res_mode_q  <= 2'd0;
                                        phase_len_q <= 4'd7;
                                        phase_idx_q <= 4'd0;
                                        irq_q       <= 1'b1;
                                        state_q     <= ST_RESULT;
                                    end
                                    5'h02, 5'h05, 5'h06, 5'h09, 5'h0C: begin
                                        is_write_op_q  <= (cmd_op_q[4:0] == 5'h05) || (cmd_op_q[4:0] == 5'h09);
                                        is_format_op_q <= 1'b0;
                                        tc_seen_q      <= 1'b0;
                                        if (cfg_byte_q[6] && !cmd_ds_q[1]) cur_cyl_q[cmd_ds_q[0]] <= xfer_c_q;
                                        state_q <= ST_EXEC_PREP;
                                    end
                                    5'h0D: begin
                                        fmt_sec_idx_q  <= 8'd0;
                                        fmt_id_idx_q   <= 2'd0;
                                        is_write_op_q  <= 1'b1;
                                        is_format_op_q <= 1'b1;
                                        tc_seen_q      <= 1'b0;
                                        state_q        <= ST_EXEC_PREP;
                                    end
                                    default: begin
                                        res_b0_q    <= 8'h80;
                                        res_mode_q  <= 2'd1;
                                        phase_len_q <= 4'd1;
                                        phase_idx_q <= 4'd0;
                                        state_q     <= ST_RESULT;
                                    end
                                endcase
                            end else begin
                                phase_idx_q <= phase_idx_q + 4'd1;
                            end
                        end
                    end

                    ST_EXEC_PREP: begin
                        if (cmd_ds_q[1] || !drv_mounted_q[active_drv_q]) begin
                            res_b0_q    <= {2'b01, 3'b000, xfer_h_q[0], cmd_ds_q};
                            res_b1_q    <= 8'h01;
                            res_mode_q  <= 2'd0;
                            phase_len_q <= 4'd7;
                            phase_idx_q <= 4'd0;
                            irq_q       <= 1'b1;
                            state_q     <= ST_RESULT;
                        end else if (is_write_op_q && drv_ro_q[active_drv_q]) begin
                            res_b0_q    <= {2'b01, 3'b000, xfer_h_q[0], cmd_ds_q};
                            res_b1_q    <= 8'h02;
                            res_mode_q  <= 2'd0;
                            phase_len_q <= 4'd7;
                            phase_idx_q <= 4'd0;
                            irq_q       <= 1'b1;
                            state_q     <= ST_RESULT;
                        end else if (is_format_op_q) begin
                            if (fmt_sc_q == 8'd0) begin
                                res_b0_q    <= {2'b00, 3'b000, xfer_h_q[0], cmd_ds_q};
                                res_b1_q    <= 8'h00;
                                res_mode_q  <= 2'd0;
                                phase_len_q <= 4'd7;
                                phase_idx_q <= 4'd0;
                                irq_q       <= 1'b1;
                                state_q     <= ST_RESULT;
                            end else begin
                                fmt_id_idx_q <= 2'd0;
                                state_q      <= ST_FMT_ID;
                            end
                        end else if ((xfer_r_q == 8'd0) ||
                                     (xfer_r_q > {2'd0, drv_spt_q[active_drv_q]}) ||
                                     (xfer_h_q >= {6'd0, drv_heads_q[active_drv_q]}) ||
                                     (xfer_c_q >= {1'b0, drv_cyls_q[active_drv_q]})) begin
                            res_b0_q    <= {2'b01, 3'b000, xfer_h_q[0], cmd_ds_q};
                            res_b1_q    <= 8'h04;
                            res_mode_q  <= 2'd0;
                            phase_len_q <= 4'd7;
                            phase_idx_q <= 4'd0;
                            irq_q       <= 1'b1;
                            state_q     <= ST_RESULT;
                        end else begin
                            active_lba_q <= cur_lba_w;
                            byte_idx_q   <= 9'd0;
                            state_q      <= is_write_op_q ? ST_WR_XFER : ST_HPS_RD_REQ;
                        end
                    end

                    ST_HPS_RD_REQ: begin
                        sd_rd_q[active_drv_q] <= 1'b1;
                        sd_ack_seen_q         <= 1'b0;
                        state_q               <= ST_HPS_RD_WAIT;
                    end

                    ST_HPS_RD_WAIT: begin
                        if (fdd_blk_i[active_drv_q].sd_ack) begin
                            sd_rd_q[active_drv_q] <= 1'b0;
                            sd_ack_seen_q         <= 1'b1;
                        end else if (sd_ack_seen_q) begin
                            byte_idx_q <= 9'd0;
                            state_q    <= ST_RD_PREFETCH;
                        end
                    end

                    ST_RD_PREFETCH: state_q <= ST_RD_XFER;

                    ST_RD_XFER: begin
                        if (xfer_rd_ev) begin
                            if ((!non_dma_q && dma_tc) || (byte_idx_q == sec_len_m1_q)) begin
                                if (!non_dma_q && dma_tc) begin
                                    xfer_c_q    <= next_c_w;
                                    xfer_h_q    <= next_h_w;
                                    xfer_r_q    <= next_r_w;
                                    res_b0_q    <= {2'b00, 3'b000, next_h_w[0], cmd_ds_q};
                                    res_b1_q    <= 8'h00;
                                    res_mode_q  <= 2'd0;
                                    phase_len_q <= 4'd7;
                                    phase_idx_q <= 4'd0;
                                    irq_q       <= 1'b1;
                                    state_q     <= ST_RESULT;
                                end else if (has_more_sec_w) begin
                                    xfer_c_q <= next_c_w;
                                    xfer_h_q <= next_h_w;
                                    xfer_r_q <= next_r_w;
                                    state_q  <= ST_EXEC_PREP;
                                end else begin
                                    res_b0_q    <= {non_dma_q ? 2'b00 : 2'b01, 3'b000, xfer_h_q[0], cmd_ds_q};
                                    res_b1_q    <= non_dma_q ? 8'h00 : 8'h80;
                                    res_mode_q  <= 2'd0;
                                    phase_len_q <= 4'd7;
                                    phase_idx_q <= 4'd0;
                                    irq_q       <= 1'b1;
                                    state_q     <= ST_RESULT;
                                end
                            end else begin
                                byte_idx_q <= byte_idx_q + 9'd1;
                                state_q    <= ST_RD_PREFETCH;
                            end
                        end
                    end

                    ST_WR_XFER: begin
                        if (xfer_wr_ev) begin
                            if ((!non_dma_q && dma_tc) || (byte_idx_q == sec_len_m1_q)) begin
                                if (!non_dma_q && dma_tc) tc_seen_q <= 1'b1;
                                if (byte_idx_q == 9'd511) state_q <= ST_HPS_WR_REQ;
                                else begin
                                    byte_idx_q <= byte_idx_q + 9'd1;
                                    state_q    <= ST_WR_PAD;
                                end
                            end else begin
                                byte_idx_q <= byte_idx_q + 9'd1;
                            end
                        end
                    end

                    ST_WR_PAD: begin
                        if (byte_idx_q == 9'd511) state_q <= ST_HPS_WR_REQ;
                        else                      byte_idx_q <= byte_idx_q + 9'd1;
                    end

                    ST_FMT_ID: begin
                        if (xfer_wr_ev) begin
                            if (!non_dma_q && dma_tc) tc_seen_q <= 1'b1;
                            case (fmt_id_idx_q)
                                2'd0: xfer_c_q <= xfer_wbyte;
                                2'd1: xfer_h_q <= xfer_wbyte;
                                2'd2: xfer_r_q <= xfer_wbyte;
                                2'd3: xfer_n_q <= xfer_wbyte;
                            endcase
                            if (fmt_id_idx_q == 2'd3) begin
                                fill_word_q <= 8'd0;
                                state_q     <= ST_FMT_FILL;
                            end else begin
                                fmt_id_idx_q <= fmt_id_idx_q + 2'd1;
                            end
                        end
                    end

                    ST_FMT_FILL: begin
                        if (fill_word_q == 8'd255) begin
                            active_lba_q <= cur_lba_w;
                            state_q      <= ST_HPS_WR_REQ;
                        end else begin
                            fill_word_q <= fill_word_q + 8'd1;
                        end
                    end

                    ST_HPS_WR_REQ: begin
                        sd_wr_q[active_drv_q] <= 1'b1;
                        sd_ack_seen_q         <= 1'b0;
                        state_q               <= ST_HPS_WR_WAIT;
                    end

                    ST_HPS_WR_WAIT: begin
                        if (fdd_blk_i[active_drv_q].sd_ack) begin
                            sd_wr_q[active_drv_q] <= 1'b0;
                            sd_ack_seen_q         <= 1'b1;
                        end else if (sd_ack_seen_q) begin
                            if (is_format_op_q) begin
                                if (tc_seen_q || (fmt_sec_idx_q == (fmt_sc_q - 8'd1))) begin
                                    res_b0_q    <= {2'b00, 3'b000, xfer_h_q[0], cmd_ds_q};
                                    res_b1_q    <= 8'h00;
                                    res_mode_q  <= 2'd0;
                                    phase_len_q <= 4'd7;
                                    phase_idx_q <= 4'd0;
                                    irq_q       <= 1'b1;
                                    state_q     <= ST_RESULT;
                                end else begin
                                    fmt_sec_idx_q <= fmt_sec_idx_q + 8'd1;
                                    fmt_id_idx_q  <= 2'd0;
                                    state_q       <= ST_FMT_ID;
                                end
                            end else if (tc_seen_q) begin
                                xfer_c_q    <= next_c_w;
                                xfer_h_q    <= next_h_w;
                                xfer_r_q    <= next_r_w;
                                res_b0_q    <= {2'b00, 3'b000, next_h_w[0], cmd_ds_q};
                                res_b1_q    <= 8'h00;
                                res_mode_q  <= 2'd0;
                                phase_len_q <= 4'd7;
                                phase_idx_q <= 4'd0;
                                irq_q       <= 1'b1;
                                state_q     <= ST_RESULT;
                            end else if (has_more_sec_w) begin
                                xfer_c_q <= next_c_w;
                                xfer_h_q <= next_h_w;
                                xfer_r_q <= next_r_w;
                                state_q  <= ST_EXEC_PREP;
                            end else begin
                                res_b0_q    <= {non_dma_q ? 2'b00 : 2'b01, 3'b000, xfer_h_q[0], cmd_ds_q};
                                res_b1_q    <= non_dma_q ? 8'h00 : 8'h80;
                                res_mode_q  <= 2'd0;
                                phase_len_q <= 4'd7;
                                phase_idx_q <= 4'd0;
                                irq_q       <= 1'b1;
                                state_q     <= ST_RESULT;
                            end
                        end
                    end

                    ST_RESULT: begin
                        if (fifo_rd_ev) begin
                            if (phase_idx_q == 4'd0) irq_q <= (pend_int_q != 4'b0000);
                            if (phase_idx_q == (phase_len_q - 4'd1)) state_q <= ST_IDLE;
                            else                                     phase_idx_q <= phase_idx_q + 4'd1;
                        end
                    end

                    default: state_q <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
