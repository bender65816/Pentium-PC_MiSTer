// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 Function 1 (8086:7111) Dual-Channel Bus-Master UltraDMA/33 + PIO
// ATA-4 HDD & ATAPI-4 CD-ROM controller with SFF-8038i scatter-gather PRD engine
// and dual 4 KB reset-free M10K sector FIFOs (8 M10Ks total).
// Reference: Intel PIIX4 (290562-001), SFF-8038i Rev 1.0, ATA/ATAPI-4 (NCITS 317-1998).

module piix4_ide_chan
    import isa_pkg::*;
#(
    parameter bit HAS_ATAPI = 1'b0 // 1 = Master drive (blk[0]) is ATAPI CD-ROM
) (
    input  logic             clk_cpu,
    input  logic             rst,
    input  logic             por_rst,
    input  logic             ide_decode_en,
    input  logic             bm_io_en,
    input  logic             bm_master_en,

    input  logic             tf_valid,
    input  logic             tf_we,
    input  logic             tf_is_ctl,
    input  logic [2:0]       tf_reg,
    input  logic [3:0]       tf_be,
    input  logic [31:0]      tf_wdata,
    input  logic [7:0]       tf_wbyte,
    output logic             tf_ready,
    output logic             tf_is_pio_rd,
    output logic [31:0]      tf_pio_rdata,
    output logic [31:0]      tf_rdata,

    input  logic             bm_valid,
    input  logic             bm_we,
    input  logic [2:0]       bm_off,
    input  logic [3:0]       bm_be,
    input  logic [31:0]      bm_wdata,
    output logic [31:0]      bm_rdata,

    // Shared IDENTIFY word generator port (1 copy in piix4_ide_bm)
    output logic             id_fill_act,
    output logic             id_is_atapi,
    output logic [7:0]       id_idx,
    output logic [31:0]      id_cap,
    output logic [7:0]       id_heads,
    output logic [7:0]       id_spt,
    output logic [7:0]       id_multi,
    input  logic [15:0]      id_word_in,

    input  blk_hps_i_t [1:0] blk_i,
    output blk_hps_o_t [1:0] blk_o,

    output logic             dma_valid,
    output logic             dma_we,
    output logic [31:0]      dma_addr,
    output logic [31:0]      dma_wdata,
    output logic [3:0]       dma_be,
    input  logic             dma_ready,
    input  logic             dma_rvalid,
    input  logic [31:0]      dma_rdata,

    output logic             irq_out
);

    // 4 KB reset-free M10K sector/block FIFO (2048 x 16 = 4 M10Ks per channel)
    (* ramstyle = "M10K" *) logic [15:0] fifo_mem [0:2047];
    logic [10:0] fifo_addr;
    logic        fifo_we;
    logic [15:0] fifo_wdata;
    logic [15:0] fifo_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (fifo_we) fifo_mem[fifo_addr] <= fifo_wdata;
        fifo_rdata_q <= fifo_mem[fifo_addr];
    end

    // Drive presence & geometry
    logic [1:0]  drv_present_q;
    logic [31:0] drv_sectors_q [0:1];
    logic [7:0]  drv_multi_q   [0:1];
    logic [7:0]  drv_heads_q   [0:1];
    logic [7:0]  drv_spt_q     [0:1];

    // Task file registers (LBA48 two-deep)
    logic [7:0]  feat_q;
    logic [7:0]  scnt_q, scnt_prev_q;
    logic [7:0]  lba0_q, lba0_prev_q;
    logic [7:0]  lba1_q, lba2_q;
    logic [7:0]  drv_head_q;
    logic [7:0]  dev_ctl_q;
    logic [7:0]  err_reg_q;

    logic        bsy_q, drdy_q, dsc_q, drq_q, err_bit_q;
    logic        irq_q;
    logic        sel_drv;
    logic        sel_is_atapi;
    logic        sel_present;

    assign sel_drv      = drv_head_q[4];
    assign sel_is_atapi = HAS_ATAPI && !sel_drv;
    assign sel_present  = drv_present_q[sel_drv];
    assign irq_out      = irq_q && !dev_ctl_q[1];

    // ATAPI shift-register CDB
    logic [95:0] cdb_sr_q;
    logic [2:0]  cdb_cnt_q;
    logic        atapi_cdb_phase_q;
    logic [3:0]  sense_key_q;
    logic [7:0]  sense_asc_q;

    // SFF-8038i Bus-Master registers
    logic [7:0]  bm_cmd_q;
    logic [7:0]  bm_sts_q;
    logic [27:2] bm_prdt_q;

    (* syn_encoding = "user" *)
    typedef enum logic [4:0] {
        ST_IDLE        = 5'd0,
        ST_ID_FILL     = 5'd1,
        ST_ATAPI_FILL  = 5'd2,
        ST_CHS_MUL1    = 5'd3,
        ST_CHS_MUL2    = 5'd4,
        ST_HPS_RD      = 5'd5,
        ST_HPS_RD_WAIT = 5'd6,
        ST_HPS_WR      = 5'd7,
        ST_HPS_WR_WAIT = 5'd8,
        ST_PIO_WAIT    = 5'd9,
        ST_PIO_RD0     = 5'd10,
        ST_PIO_RD1     = 5'd11,
        ST_PIO_WR1     = 5'd12,
        ST_DMA_WAIT_EN = 5'd13,
        ST_BM_PRD0     = 5'd14,
        ST_BM_PRD0_W   = 5'd15,
        ST_BM_PRD1     = 5'd16,
        ST_BM_PRD1_W   = 5'd17,
        ST_BM_RD_F0    = 5'd18,
        ST_BM_RD_F1    = 5'd19,
        ST_BM_MEM_WR   = 5'd20,
        ST_BM_MEM_RD   = 5'd21,
        ST_BM_MEM_RDW  = 5'd22,
        ST_BM_WR_F1    = 5'd23,
        ST_TOC_MSF     = 5'd24
    } ide_fsm_e;

    ide_fsm_e    fsm_q;
    logic        op_is_dma_q;
    logic        op_is_wr_q;
    logic        op_is_atapi_q;
    logic [31:0] cur_lba_q;
    logic [16:0] rem_blks_q;
    logic [2:0]  hps_sub_q;
    logic [2:0]  hps_sub_tgt_q;
    logic [10:0] fifo_idx_q;
    logic [10:0] fifo_lim_q;
    logic [10:0] fill_waddr_q;
    logic [15:0] fill_word_q;
    logic        fill_valid_q;
    logic        fill_phase_q;
    (* syn_encoding = "user" *) logic [2:0] atapi_tbl_q;
    logic        toc_msf_q;

    logic        pio_is32_q;
    logic [15:0] tmp16_q;
    logic        cmd_pend_q;
    logic [7:0]  cmd_byte_q;

    logic [23:0] mul_acc_q;
    logic [23:0] mul_a_q;
    logic [7:0]  mul_b_q;
    logic [7:0]  msf_min_q, msf_sec_q;

    logic [27:0] prd_ptr_q;
    logic [27:0] buf_addr_q;
    logic [16:0] buf_rem_q;
    logic        prd_eot_q;
    logic        prd_loaded_q;
    logic        bm_is32_q;

    logic [1:0]  hps_rd_q, hps_wr_q;
    logic [8:0]  hps_buf_addr_sel;
    assign hps_buf_addr_sel = blk_i[sel_drv].sd_buff_addr;

    // Shared IDENTIFY generator interface
    assign id_fill_act = (fsm_q == ST_ID_FILL);
    assign id_is_atapi = sel_is_atapi;
    assign id_idx      = fifo_idx_q[7:0];
    assign id_cap      = drv_sectors_q[sel_drv];
    assign id_heads    = drv_heads_q[sel_drv];
    assign id_spt      = drv_spt_q[sel_drv];
    assign id_multi    = drv_multi_q[sel_drv];

    always_comb begin
        for (int d = 0; d < 2; d = d + 1) begin
            blk_o[d]            = BLK_HPS_O_IDLE;
            blk_o[d].sd_lba     = cur_lba_q;
            blk_o[d].sd_blk_cnt = 6'd0;
            blk_o[d].sd_rd      = hps_rd_q[d];
            blk_o[d].sd_wr      = hps_wr_q[d];
            blk_o[d].sd_buff_din = fifo_rdata_q;
        end
    end

    always_comb begin
        dma_valid = 1'b0;
        dma_we    = 1'b0;
        dma_addr  = 32'd0;
        dma_wdata = 32'd0;
        dma_be    = 4'b0000;

        case (fsm_q)
            ST_BM_PRD0: begin
                dma_valid = 1'b1;
                dma_addr  = {4'd0, prd_ptr_q[27:2], 2'b00};
                dma_be    = 4'b1111;
            end
            ST_BM_PRD1: begin
                dma_valid = 1'b1;
                dma_addr  = {4'd0, prd_ptr_q[27:2], 2'b00} + 32'd4;
                dma_be    = 4'b1111;
            end
            ST_BM_MEM_WR: begin
                dma_valid = 1'b1;
                dma_we    = 1'b1;
                dma_addr  = {4'd0, buf_addr_q[27:2], 2'b00};
                if (bm_is32_q) begin
                    dma_be    = 4'b1111;
                    dma_wdata = {fifo_rdata_q, tmp16_q};
                end else begin
                    dma_be    = buf_addr_q[1] ? 4'b1100 : 4'b0011;
                    dma_wdata = {tmp16_q, tmp16_q};
                end
            end
            ST_BM_MEM_RD: begin
                dma_valid = 1'b1;
                dma_addr  = {4'd0, buf_addr_q[27:2], 2'b00};
                dma_be    = bm_is32_q ? 4'b1111 : (buf_addr_q[1] ? 4'b1100 : 4'b0011);
            end
            default: ;
        endcase
    end

    logic        bm_step_is32;
    logic [10:0] bm_next_fidx;
    logic [16:0] bm_next_brem;
    logic [27:0] bm_next_badr;
    logic        bm_next_can32;
    logic        bm_fidx_done;
    logic        bm_brem_zero;

    always_comb begin
        bm_step_is32  = (fsm_q == ST_BM_WR_F1) ? 1'b1 : bm_is32_q;
        bm_next_fidx  = fifo_idx_q + ((fsm_q == ST_BM_WR_F1) ? 11'd1 : (bm_step_is32 ? 11'd2 : 11'd1));
        bm_next_brem  = buf_rem_q  - (bm_step_is32 ? 17'd4 : 17'd2);
        bm_next_badr  = buf_addr_q + (bm_step_is32 ? 28'd4 : 28'd2);
        bm_fidx_done  = (bm_next_fidx >= fifo_lim_q);
        bm_brem_zero  = (bm_next_brem == 17'd0);
        bm_next_can32 = !bm_next_badr[1] && (bm_next_brem >= 17'd4) && ((bm_next_fidx + 11'd1) < fifo_lim_q);
    end

    logic [31:0] cur_lba_inc;
    assign cur_lba_inc = cur_lba_q + 32'd1;

    // Synchronous reset-free M10K ATAPI static response template ROM (256 x 16 = 1 M10K on Secondary)
    (* romstyle = "M10K" *) logic [15:0] atapi_rom [0:255];
    logic [15:0] atapi_rom_q;
    logic [15:0] atapi_tbl_word;
    logic [29:0] cd_total_blks;
    logic [29:0] cd_last_lba;
    assign cd_total_blks = drv_sectors_q[0][31:2];
    assign cd_last_lba   = (cd_total_blks != 30'd0) ? (cd_total_blks - 30'd1) : 30'd0;

    initial begin
        for (int i = 0; i < 256; i = i + 1) atapi_rom[i] = 16'h0000;
        // 0: INQUIRY (words 0..17)
        atapi_rom[8'h00] = 16'h8005; atapi_rom[8'h01] = 16'h2100; atapi_rom[8'h02] = 16'h001F;
        atapi_rom[8'h04] = 16'h5441; atapi_rom[8'h05] = 16'h5041; atapi_rom[8'h06] = 16'h2049;
        atapi_rom[8'h07] = 16'h2020; atapi_rom[8'h08] = 16'h4443; atapi_rom[8'h09] = 16'h522D;
        atapi_rom[8'h0A] = 16'h4D4F; atapi_rom[8'h0B] = 16'h2020; atapi_rom[8'h0C] = 16'h2020;
        atapi_rom[8'h0D] = 16'h2020; atapi_rom[8'h0E] = 16'h2020; atapi_rom[8'h0F] = 16'h2020;
        atapi_rom[8'h10] = 16'h2E31; atapi_rom[8'h11] = 16'h3030;
        // 1: READ CAPACITY
        atapi_rom[8'h23] = 16'h0008;
        // 2: READ TOC
        atapi_rom[8'h40] = 16'h1200; atapi_rom[8'h41] = 16'h0101; atapi_rom[8'h42] = 16'h1400;
        atapi_rom[8'h43] = 16'h0001; atapi_rom[8'h46] = 16'h1400; atapi_rom[8'h47] = 16'h00AA;
        // 3: REQUEST SENSE
        atapi_rom[8'h60] = 16'h0070; atapi_rom[8'h63] = 16'h000A;
        // 4: MODE SENSE(6)
        atapi_rom[8'h80] = 16'h000E;
        // 5: MODE SENSE(10)
        atapi_rom[8'hA0] = 16'h1600; atapi_rom[8'hA1] = 16'h0001;
        atapi_rom[8'hA4] = 16'h0E2A; atapi_rom[8'hA5] = 16'h0001;
        // 6: READ SUB-CHANNEL
        atapi_rom[8'hC0] = 16'h1500; atapi_rom[8'hC1] = 16'h0C00;
        atapi_rom[8'hC2] = 16'h1401; atapi_rom[8'hC3] = 16'h0101;
    end

    always_ff @(posedge clk_cpu) begin
        if (HAS_ATAPI)
            atapi_rom_q <= atapi_rom[{atapi_tbl_q, fifo_idx_q[4:0]}];
    end

    always_comb begin
        atapi_tbl_word = 16'h0000;
        if (HAS_ATAPI) begin
            atapi_tbl_word = atapi_rom_q;
            case ({atapi_tbl_q, fifo_idx_q[4:0]})
                8'h20: atapi_tbl_word = {cd_last_lba[23:16], 2'b00, cd_last_lba[29:24]};
                8'h21: atapi_tbl_word = {cd_last_lba[7:0], cd_last_lba[15:8]};
                8'h45: atapi_tbl_word = toc_msf_q ? 16'h0002 : 16'h0000;
                8'h48: atapi_tbl_word = toc_msf_q ? {msf_min_q, 8'h00} : {cd_total_blks[23:16], 2'b00, cd_total_blks[29:24]};
                8'h49: atapi_tbl_word = toc_msf_q ? {mul_acc_q[7:0], msf_sec_q} : {cd_total_blks[7:0], cd_total_blks[15:8]};
                8'h61: atapi_tbl_word = {12'h000, sense_key_q};
                8'h66: atapi_tbl_word = {8'h00, sense_asc_q};
                default: ;
            endcase
        end
    end

    // FIFO port mux (single-port M10K)
    always_comb begin
        fifo_addr  = fifo_idx_q;
        fifo_we    = 1'b0;
        fifo_wdata = 16'h0000;

        case (fsm_q)
            ST_ID_FILL, ST_ATAPI_FILL: begin
                fifo_addr  = fill_waddr_q;
                fifo_we    = fill_valid_q;
                fifo_wdata = fill_word_q;
            end
            ST_HPS_RD, ST_HPS_RD_WAIT: begin
                fifo_addr  = {hps_sub_q, hps_buf_addr_sel[7:0]};
                fifo_we    = blk_i[sel_drv].sd_ack && blk_i[sel_drv].sd_buff_wr;
                fifo_wdata = blk_i[sel_drv].sd_buff_dout;
            end
            ST_HPS_WR, ST_HPS_WR_WAIT: begin
                fifo_addr  = {hps_sub_q, hps_buf_addr_sel[7:0]};
            end
            ST_PIO_WAIT: begin
                if (tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && tf_we && drq_q && !atapi_cdb_phase_q && op_is_wr_q) begin
                    fifo_we    = 1'b1;
                    fifo_wdata = tf_wdata[15:0];
                end
            end
            ST_PIO_RD0, ST_BM_RD_F1, ST_BM_MEM_WR: begin
                fifo_addr = fifo_idx_q + 11'd1;
            end
            ST_PIO_WR1, ST_BM_WR_F1: begin
                fifo_we    = !atapi_cdb_phase_q;
                fifo_wdata = tmp16_q;
            end
            ST_BM_MEM_RDW: begin
                if (dma_rvalid) begin
                    fifo_we    = 1'b1;
                    fifo_wdata = bm_is32_q ? dma_rdata[15:0] : (buf_addr_q[1] ? dma_rdata[31:16] : dma_rdata[15:0]);
                end
            end
            default: ;
        endcase
    end

    logic tf_data_rd_hit, tf_data_wr_hit;
    assign tf_data_rd_hit = tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && !tf_we && (fsm_q == ST_PIO_WAIT) && drq_q && !op_is_wr_q;
    assign tf_data_wr_hit = tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && tf_we && (fsm_q == ST_PIO_WAIT) && drq_q && (op_is_wr_q || atapi_cdb_phase_q);
    assign tf_is_pio_rd   = (fsm_q == ST_PIO_RD0) || (fsm_q == ST_PIO_RD1);
    assign tf_pio_rdata   = (fsm_q == ST_PIO_RD1) ? {fifo_rdata_q, tmp16_q} : {16'h0000, fifo_rdata_q};

    always_comb begin
        tf_ready = 1'b1;
        tf_rdata = 32'hFFFF_FFFF;

        if (cmd_pend_q || tf_data_rd_hit) begin
            tf_ready = 1'b0;
        end else if (fsm_q == ST_PIO_RD0) begin
            tf_ready = !pio_is32_q;
            tf_rdata = {16'h0000, fifo_rdata_q};
        end else if (fsm_q == ST_PIO_RD1) begin
            tf_ready = 1'b1;
            tf_rdata = {fifo_rdata_q, tmp16_q};
        end else if (tf_data_wr_hit && (tf_be == 4'b1111)) begin
            tf_ready = 1'b0;
        end else if (fsm_q == ST_PIO_WR1) begin
            tf_ready = 1'b1;
        end else if (!sel_present) begin
            tf_rdata = 32'h0000_0000;
        end else if (tf_is_ctl) begin
            tf_rdata = {4{{bsy_q, drdy_q, 1'b0, dsc_q, drq_q, 1'b0, 1'b0, err_bit_q}}};
        end else begin
            case (tf_reg)
                3'd0: tf_rdata = 32'h0000_0000;
                3'd1: tf_rdata = {4{err_reg_q}};
                3'd2: tf_rdata = {4{scnt_q}};
                3'd3: tf_rdata = {4{lba0_q}};
                3'd4: tf_rdata = {4{lba1_q}};
                3'd5: tf_rdata = {4{lba2_q}};
                3'd6: tf_rdata = {4{drv_head_q}};
                default: tf_rdata = {4{{bsy_q, drdy_q, 1'b0, dsc_q, drq_q, 1'b0, 1'b0, err_bit_q}}};
            endcase
        end
    end

    always_comb begin
        bm_rdata = bm_off[2] ? {4'd0, bm_prdt_q, 2'b00} : {8'h00, bm_sts_q, 8'h00, bm_cmd_q};
    end

    logic bm_can_run;
    assign bm_can_run = bm_cmd_q[0] && bm_master_en;

    // Mounted drive geometry persists across warm resets and runtime PLL switches.
    always_ff @(posedge clk_cpu) begin
        if (por_rst) begin
            drv_present_q    <= 2'b00;
            drv_sectors_q[0] <= 32'd0;
            drv_sectors_q[1] <= 32'd0;
        end else begin
            for (int d = 0; d < 2; d = d + 1) begin
                if (blk_i[d].img_mounted) begin
                    drv_present_q[d] <= (blk_i[d].img_size != 64'd0);
                    drv_sectors_q[d] <= blk_i[d].img_size[40:9];
                end
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            drv_multi_q[0]   <= 8'd1;
            drv_multi_q[1]   <= 8'd1;
            drv_heads_q[0]   <= 8'd16;
            drv_heads_q[1]   <= 8'd16;
            drv_spt_q[0]     <= 8'd63;
            drv_spt_q[1]     <= 8'd63;

            feat_q       <= 8'h00;
            scnt_q       <= 8'h01; scnt_prev_q <= 8'h00;
            lba0_q       <= 8'h01; lba0_prev_q <= 8'h00;
            lba1_q       <= HAS_ATAPI ? 8'h14 : 8'h00;
            lba2_q       <= HAS_ATAPI ? 8'hEB : 8'h00;
            drv_head_q   <= 8'hA0;
            dev_ctl_q    <= 8'h00;
            err_reg_q    <= 8'h01;

            bsy_q        <= 1'b0;
            drdy_q       <= !HAS_ATAPI;
            dsc_q        <= !HAS_ATAPI;
            drq_q        <= 1'b0;
            err_bit_q    <= 1'b0;
            irq_q        <= 1'b0;

            cdb_sr_q          <= 96'd0;
            cdb_cnt_q         <= 3'd0;
            atapi_cdb_phase_q <= 1'b0;
            sense_key_q       <= 4'h0;
            sense_asc_q       <= 8'h00;

            bm_cmd_q     <= 8'h00;
            bm_sts_q     <= 8'h60;
            bm_prdt_q    <= 26'd0;

            fsm_q         <= ST_IDLE;
            op_is_dma_q   <= 1'b0;
            op_is_wr_q    <= 1'b0;
            op_is_atapi_q <= 1'b0;
            cur_lba_q     <= 32'd0;
            rem_blks_q    <= 17'd0;
            hps_sub_q     <= 3'd0;
            hps_sub_tgt_q <= 3'd1;
            fifo_idx_q    <= 11'd0;
            fifo_lim_q    <= 11'd256;
            fill_waddr_q  <= 11'd0;
            fill_word_q   <= 16'd0;
            fill_valid_q  <= 1'b0;
            fill_phase_q  <= 1'b0;
            atapi_tbl_q   <= 3'd0;
            toc_msf_q     <= 1'b0;
            pio_is32_q    <= 1'b0;
            tmp16_q       <= 16'd0;
            cmd_pend_q    <= 1'b0;
            cmd_byte_q    <= 8'h00;
            mul_acc_q     <= 24'd0;
            mul_a_q       <= 24'd0;
            mul_b_q       <= 8'd0;
            msf_min_q     <= 8'd0;
            msf_sec_q     <= 8'd0;

            prd_ptr_q    <= 28'd0;
            buf_addr_q   <= 28'd0;
            buf_rem_q    <= 17'd0;
            prd_eot_q    <= 1'b0;
            prd_loaded_q <= 1'b0;
            bm_is32_q    <= 1'b0;
            hps_rd_q     <= 2'b00;
            hps_wr_q     <= 2'b00;
        end else begin
            if (bm_valid && bm_we && bm_io_en) begin
                if (!bm_off[2]) begin
                    if (bm_be[0]) begin
                        bm_cmd_q <= {4'h0, bm_wdata[3], 2'b00, bm_wdata[0]};
                        if (bm_wdata[0] && !bm_cmd_q[0]) begin
                            bm_sts_q[0]  <= 1'b1;
                            prd_ptr_q    <= {bm_prdt_q, 2'b00};
                            prd_loaded_q <= 1'b0;
                        end else if (!bm_wdata[0]) begin
                            bm_sts_q[0] <= 1'b0;
                        end
                    end
                    if (bm_be[2]) begin
                        bm_sts_q[6:5] <= bm_wdata[22:21];
                        if (bm_wdata[18]) bm_sts_q[2] <= 1'b0;
                        if (bm_wdata[17]) bm_sts_q[1] <= 1'b0;
                    end
                end else begin
                    if (bm_be[0]) bm_prdt_q[7:2]   <= bm_wdata[7:2];
                    if (bm_be[1]) bm_prdt_q[15:8]  <= bm_wdata[15:8];
                    if (bm_be[2]) bm_prdt_q[23:16] <= bm_wdata[23:16];
                    if (bm_be[3]) bm_prdt_q[27:24] <= bm_wdata[27:24];
                end
            end

            if (tf_valid && !tf_we && ide_decode_en && !tf_is_ctl && (tf_reg == 3'd7)) begin
                irq_q <= 1'b0;
            end

            if (tf_valid && tf_we && ide_decode_en && !cmd_pend_q) begin
                if (tf_is_ctl) begin
                    dev_ctl_q <= tf_wbyte;
                    if (tf_wbyte[2]) begin
                        fsm_q             <= ST_IDLE;
                        hps_rd_q          <= 2'b00;
                        hps_wr_q          <= 2'b00;
                        bsy_q             <= 1'b0;
                        drq_q             <= 1'b0;
                        err_bit_q         <= 1'b0;
                        irq_q             <= 1'b0;
                        atapi_cdb_phase_q <= 1'b0;
                        drv_head_q        <= 8'hA0;
                        err_reg_q         <= 8'h01;
                        scnt_q            <= 8'h01;
                        lba0_q            <= 8'h01;
                        lba1_q            <= HAS_ATAPI ? 8'h14 : 8'h00;
                        lba2_q            <= HAS_ATAPI ? 8'hEB : 8'h00;
                        drdy_q            <= !HAS_ATAPI && drv_present_q[0];
                        dsc_q             <= !HAS_ATAPI && drv_present_q[0];
                    end
                end else begin
                    case (tf_reg)
                        3'd1: feat_q <= tf_wbyte;
                        3'd2: begin scnt_prev_q <= scnt_q; scnt_q <= tf_wbyte; end
                        3'd3: begin lba0_prev_q <= lba0_q; lba0_q <= tf_wbyte; end
                        3'd4: lba1_q <= tf_wbyte;
                        3'd5: lba2_q <= tf_wbyte;
                        3'd6: begin
                            drv_head_q <= tf_wbyte;
                            if (!drv_present_q[tf_wbyte[4]]) err_bit_q <= 1'b0;
                            if (HAS_ATAPI && !tf_wbyte[4]) begin
                                drdy_q <= 1'b0;
                            end else begin
                                drdy_q <= drv_present_q[tf_wbyte[4]];
                                dsc_q  <= drv_present_q[tf_wbyte[4]];
                            end
                        end
                        3'd7: begin
                            irq_q             <= 1'b0;
                            err_bit_q         <= 1'b0;
                            err_reg_q         <= 8'h00;
                            drq_q             <= 1'b0;
                            atapi_cdb_phase_q <= 1'b0;
                            op_is_atapi_q     <= 1'b0;
                            if (!sel_present) begin
                                bsy_q <= 1'b0;
                                if (tf_wbyte == 8'h90) begin
                                    err_reg_q <= 8'h01;
                                    scnt_q    <= 8'h01;
                                    lba0_q    <= 8'h01;
                                    lba1_q    <= HAS_ATAPI ? 8'h14 : 8'h00;
                                    lba2_q    <= HAS_ATAPI ? 8'hEB : 8'h00;
                                    if (drv_present_q[0]) irq_q <= 1'b1;
                                end
                            end else begin
                                bsy_q      <= 1'b1;
                                cmd_pend_q <= 1'b1;
                                cmd_byte_q <= tf_wbyte;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            if (cmd_pend_q) begin
                cmd_pend_q <= 1'b0;
                if (HAS_ATAPI && sel_is_atapi) begin
                    case (cmd_byte_q)
                        8'h08: begin
                            bsy_q <= 1'b0; drdy_q <= 1'b0; drq_q <= 1'b0;
                            err_reg_q <= 8'h01; scnt_q <= 8'h01; lba0_q <= 8'h01;
                            lba1_q <= 8'h14; lba2_q <= 8'hEB; fsm_q <= ST_IDLE;
                        end
                        8'hA1: begin
                            bsy_q <= 1'b1; op_is_wr_q <= 1'b0; op_is_dma_q <= 1'b0;
                            rem_blks_q <= 17'd0; fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd256;
                            fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ID_FILL;
                        end
                        8'hA0: begin
                            bsy_q <= 1'b0; drq_q <= 1'b1; scnt_q <= 8'h01;
                            cdb_cnt_q <= 3'd0; atapi_cdb_phase_q <= 1'b1;
                            op_is_atapi_q <= 1'b1; op_is_dma_q <= feat_q[0];
                            op_is_wr_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                        end
                        8'hEF, 8'hE7: begin bsy_q <= 1'b0; irq_q <= 1'b1; end
                        default: begin
                            bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04;
                            scnt_q <= 8'h01; lba0_q <= 8'h01; lba1_q <= 8'h14; lba2_q <= 8'hEB;
                            irq_q <= 1'b1;
                        end
                    endcase
                end else begin
                    case (cmd_byte_q)
                        8'hEC: begin
                            bsy_q <= 1'b1; op_is_wr_q <= 1'b0; op_is_dma_q <= 1'b0;
                            rem_blks_q <= 17'd0; fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd256;
                            fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ID_FILL;
                        end
                        8'h20, 8'h21, 8'hC4, 8'hC8, 8'hC9: begin
                            bsy_q         <= 1'b1;
                            op_is_wr_q    <= 1'b0;
                            op_is_dma_q   <= (cmd_byte_q == 8'hC8) || (cmd_byte_q == 8'hC9);
                            prd_loaded_q  <= 1'b0;
                            prd_ptr_q     <= {bm_prdt_q, 2'b00};
                            rem_blks_q    <= (scnt_q == 8'd0) ? 17'd256 : {9'd0, scnt_q};
                            hps_sub_q     <= 3'd0;
                            hps_sub_tgt_q <= 3'd1;
                            fifo_lim_q    <= 11'd256;
                            if (drv_head_q[6]) begin
                                cur_lba_q <= {4'd0, drv_head_q[3:0], lba2_q, lba1_q, lba0_q};
                                fsm_q     <= ((cmd_byte_q == 8'hC8) || (cmd_byte_q == 8'hC9))
                                             ? (bm_can_run ? ST_HPS_RD : ST_DMA_WAIT_EN) : ST_HPS_RD;
                            end else begin
                                mul_acc_q <= 24'd0;
                                mul_a_q   <= {8'd0, lba2_q, lba1_q};
                                mul_b_q   <= drv_heads_q[sel_drv];
                                fsm_q     <= ST_CHS_MUL1;
                            end
                        end
                        8'h24, 8'h25: begin
                            bsy_q         <= 1'b1;
                            op_is_wr_q    <= 1'b0;
                            op_is_dma_q   <= (cmd_byte_q == 8'h25);
                            prd_loaded_q  <= 1'b0;
                            prd_ptr_q     <= {bm_prdt_q, 2'b00};
                            rem_blks_q    <= ({scnt_prev_q, scnt_q} == 16'd0) ? 17'd65536 : {1'b0, scnt_prev_q, scnt_q};
                            cur_lba_q     <= {lba0_prev_q, lba2_q, lba1_q, lba0_q};
                            hps_sub_q     <= 3'd0;
                            hps_sub_tgt_q <= 3'd1;
                            fifo_lim_q    <= 11'd256;
                            fsm_q         <= (cmd_byte_q == 8'h25)
                                             ? (bm_can_run ? ST_HPS_RD : ST_DMA_WAIT_EN) : ST_HPS_RD;
                        end
                        8'h30, 8'h31, 8'hC5, 8'hCA, 8'hCB: begin
                            op_is_wr_q    <= 1'b1;
                            op_is_dma_q   <= (cmd_byte_q == 8'hCA) || (cmd_byte_q == 8'hCB);
                            prd_loaded_q  <= 1'b0;
                            prd_ptr_q     <= {bm_prdt_q, 2'b00};
                            rem_blks_q    <= (scnt_q == 8'd0) ? 17'd256 : {9'd0, scnt_q};
                            hps_sub_q     <= 3'd0;
                            hps_sub_tgt_q <= 3'd1;
                            fifo_idx_q    <= 11'd0;
                            fifo_lim_q    <= 11'd256;
                            if (drv_head_q[6]) begin
                                cur_lba_q <= {4'd0, drv_head_q[3:0], lba2_q, lba1_q, lba0_q};
                                if ((cmd_byte_q == 8'hCA) || (cmd_byte_q == 8'hCB)) begin
                                    bsy_q <= 1'b1;
                                    fsm_q <= bm_can_run ? ST_BM_PRD0 : ST_DMA_WAIT_EN;
                                end else begin
                                    bsy_q <= 1'b0; drq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                end
                            end else begin
                                bsy_q <= 1'b1; mul_acc_q <= 24'd0;
                                mul_a_q <= {8'd0, lba2_q, lba1_q}; mul_b_q <= drv_heads_q[sel_drv];
                                fsm_q <= ST_CHS_MUL1;
                            end
                        end
                        8'h34, 8'h35: begin
                            op_is_wr_q    <= 1'b1;
                            op_is_dma_q   <= (cmd_byte_q == 8'h35);
                            prd_loaded_q  <= 1'b0;
                            prd_ptr_q     <= {bm_prdt_q, 2'b00};
                            rem_blks_q    <= ({scnt_prev_q, scnt_q} == 16'd0) ? 17'd65536 : {1'b0, scnt_prev_q, scnt_q};
                            cur_lba_q     <= {lba0_prev_q, lba2_q, lba1_q, lba0_q};
                            hps_sub_q     <= 3'd0;
                            hps_sub_tgt_q <= 3'd1;
                            fifo_idx_q    <= 11'd0;
                            fifo_lim_q    <= 11'd256;
                            if (cmd_byte_q == 8'h35) begin
                                bsy_q <= 1'b1; fsm_q <= bm_can_run ? ST_BM_PRD0 : ST_DMA_WAIT_EN;
                            end else begin
                                bsy_q <= 1'b0; drq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                            end
                        end
                        8'hC6: begin
                            if (scnt_q <= 8'd1) begin
                                drv_multi_q[sel_drv] <= scnt_q;
                                bsy_q <= 1'b0; drdy_q <= 1'b1; irq_q <= 1'b1;
                            end else begin
                                bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04; irq_q <= 1'b1;
                            end
                        end
                        8'h91: begin
                            drv_heads_q[sel_drv] <= {4'd0, drv_head_q[3:0]} + 8'd1;
                            drv_spt_q[sel_drv]   <= (scnt_q == 8'd0) ? 8'd63 : scnt_q;
                            bsy_q <= 1'b0; drdy_q <= 1'b1; irq_q <= 1'b1;
                        end
                        8'h90: begin
                            err_reg_q <= 8'h01; scnt_q <= 8'h01; lba0_q <= 8'h01;
                            lba1_q <= 8'h00; lba2_q <= 8'h00;
                            bsy_q <= 1'b0; drdy_q <= 1'b1; irq_q <= 1'b1;
                        end
                        8'h10, 8'h40, 8'h41, 8'h70, 8'hE7, 8'hEA, 8'hEF, 8'hE0, 8'hE1, 8'hE5: begin
                            bsy_q <= 1'b0; drdy_q <= 1'b1; dsc_q <= 1'b1; irq_q <= 1'b1;
                        end
                        default: begin
                            bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04; irq_q <= 1'b1;
                        end
                    endcase
                end
            end

            case (fsm_q)
                ST_IDLE: ;

                ST_ID_FILL: begin
                    if (!fill_phase_q) begin
                        fill_valid_q <= 1'b0;
                        if (fill_valid_q && (fill_waddr_q == 11'd255)) begin
                            fifo_idx_q <= 11'd0; bsy_q <= 1'b0; drdy_q <= 1'b1;
                            drq_q <= 1'b1; irq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                        end else begin
                            fill_phase_q <= 1'b1;
                        end
                    end else begin
                        fill_phase_q <= 1'b0;
                        fill_word_q  <= id_word_in;
                        fill_waddr_q <= fifo_idx_q;
                        fill_valid_q <= 1'b1;
                        fifo_idx_q   <= fifo_idx_q + 11'd1;
                    end
                end

                ST_TOC_MSF: begin
                    if (HAS_ATAPI) begin
                        automatic logic ge_min = (mul_acc_q >= 24'd4500);
                        if (ge_min || (mul_acc_q >= 24'd75)) begin
                            mul_acc_q <= mul_acc_q - (ge_min ? 24'd4500 : 24'd75);
                            if (ge_min) msf_min_q <= msf_min_q + 8'd1;
                            else        msf_sec_q <= msf_sec_q + 8'd1;
                        end else begin
                            fifo_idx_q   <= 11'd0;
                            fill_valid_q <= 1'b0;
                            fill_phase_q <= 1'b0;
                            fsm_q        <= ST_ATAPI_FILL;
                        end
                    end else begin
                        fsm_q <= ST_IDLE;
                    end
                end

                ST_ATAPI_FILL: begin
                    if (HAS_ATAPI) begin
                        if (!fill_phase_q) begin
                            fill_valid_q <= 1'b0;
                            if (fill_valid_q && ((fill_waddr_q + 11'd1) >= fifo_lim_q)) begin
                                fifo_idx_q <= 11'd0; bsy_q <= 1'b0; drq_q <= 1'b1;
                                scnt_q <= 8'h02; lba1_q <= {fifo_lim_q[6:0], 1'b0};
                                lba2_q <= {4'd0, fifo_lim_q[10:7]}; irq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                            end else begin
                                fill_phase_q <= 1'b1;
                            end
                        end else begin
                            fill_phase_q <= 1'b0;
                            fill_word_q  <= atapi_tbl_word;
                            fill_waddr_q <= fifo_idx_q;
                            fill_valid_q <= 1'b1;
                            fifo_idx_q   <= fifo_idx_q + 11'd1;
                        end
                    end else begin
                        fsm_q <= ST_IDLE;
                    end
                end

                ST_CHS_MUL1: begin
                    if (mul_b_q != 8'd0) begin
                        if (mul_b_q[0]) mul_acc_q <= mul_acc_q + mul_a_q;
                        mul_a_q <= mul_a_q << 1;
                        mul_b_q <= mul_b_q >> 1;
                    end else begin
                        mul_a_q   <= mul_acc_q + {20'd0, drv_head_q[3:0]};
                        mul_acc_q <= 24'd0;
                        mul_b_q   <= drv_spt_q[sel_drv];
                        fsm_q     <= ST_CHS_MUL2;
                    end
                end

                ST_CHS_MUL2: begin
                    if (mul_b_q != 8'd0) begin
                        if (mul_b_q[0]) mul_acc_q <= mul_acc_q + mul_a_q;
                        mul_a_q <= mul_a_q << 1;
                        mul_b_q <= mul_b_q >> 1;
                    end else begin
                        cur_lba_q <= {8'd0, mul_acc_q} + ((lba0_q != 8'd0) ? ({24'd0, lba0_q} - 32'd1) : 32'd0);
                        if (op_is_dma_q) begin
                            fsm_q <= bm_can_run ? (op_is_wr_q ? ST_BM_PRD0 : ST_HPS_RD) : ST_DMA_WAIT_EN;
                        end else if (op_is_wr_q) begin
                            bsy_q <= 1'b0; drq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                        end else begin
                            fsm_q <= ST_HPS_RD;
                        end
                    end
                end

                ST_DMA_WAIT_EN: begin
                    if (bm_can_run) begin
                        bm_sts_q[0] <= 1'b1;
                        fsm_q       <= op_is_wr_q ? (prd_loaded_q ? ST_BM_MEM_RD : ST_BM_PRD0) : ST_HPS_RD;
                    end
                end

                ST_HPS_RD: begin
                    hps_rd_q[sel_drv] <= 1'b1;
                    if (blk_i[sel_drv].sd_ack) begin
                        hps_rd_q[sel_drv] <= 1'b0;
                        fsm_q             <= ST_HPS_RD_WAIT;
                    end
                end

                ST_HPS_RD_WAIT: begin
                    if (!blk_i[sel_drv].sd_ack) begin
                        cur_lba_q <= cur_lba_inc;
                        if ((hps_sub_q + 3'd1) < hps_sub_tgt_q) begin
                            hps_sub_q <= hps_sub_q + 3'd1;
                            fsm_q     <= ST_HPS_RD;
                        end else begin
                            hps_sub_q  <= 3'd0;
                            fifo_idx_q <= 11'd0;
                            rem_blks_q <= rem_blks_q - 17'd1;
                            if (op_is_dma_q) begin
                                if (!bm_can_run) begin
                                    fsm_q <= ST_DMA_WAIT_EN;
                                end else if (!prd_loaded_q) begin
                                    fsm_q <= ST_BM_PRD0;
                                end else begin
                                    bm_is32_q <= !buf_addr_q[1] && (buf_rem_q >= 17'd4);
                                    fsm_q     <= ST_BM_RD_F0;
                                end
                            end else begin
                                bsy_q <= 1'b0; drq_q <= 1'b1;
                                if (HAS_ATAPI && op_is_atapi_q) begin
                                    scnt_q <= 8'h02; lba1_q <= 8'h00; lba2_q <= 8'h08;
                                end
                                irq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                            end
                        end
                    end
                end

                ST_HPS_WR: begin
                    hps_wr_q[sel_drv] <= 1'b1;
                    if (blk_i[sel_drv].sd_ack) begin
                        hps_wr_q[sel_drv] <= 1'b0;
                        fsm_q             <= ST_HPS_WR_WAIT;
                    end
                end

                ST_HPS_WR_WAIT: begin
                    if (!blk_i[sel_drv].sd_ack) begin
                        cur_lba_q  <= cur_lba_inc;
                        fifo_idx_q <= 11'd0;
                        if (rem_blks_q <= 17'd1) begin
                            rem_blks_q <= 17'd0; bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; irq_q <= 1'b1;
                            if (op_is_dma_q) begin bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; end
                            fsm_q <= ST_IDLE;
                        end else begin
                            rem_blks_q <= rem_blks_q - 17'd1;
                            if (op_is_dma_q) begin
                                if (buf_rem_q == 17'd0) begin
                                    if (prd_eot_q) begin
                                        bsy_q <= 1'b0; drdy_q <= 1'b1; irq_q <= 1'b1;
                                        bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; fsm_q <= ST_IDLE;
                                    end else begin
                                        fsm_q <= ST_BM_PRD0;
                                    end
                                end else begin
                                    bm_is32_q <= !buf_addr_q[1] && (buf_rem_q >= 17'd4);
                                    fsm_q     <= ST_BM_MEM_RD;
                                end
                            end else begin
                                bsy_q <= 1'b0; drq_q <= 1'b1; irq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                            end
                        end
                    end
                end

                ST_PIO_WAIT: begin
                    if (tf_data_rd_hit) begin
                        pio_is32_q <= (tf_be == 4'b1111);
                        fsm_q      <= ST_PIO_RD0;
                    end else if (tf_data_wr_hit) begin
                        if (HAS_ATAPI && atapi_cdb_phase_q) begin
                            cdb_sr_q <= {tf_wdata[15:0], cdb_sr_q[95:16]};
                            if (tf_be == 4'b1111) begin
                                tmp16_q   <= tf_wdata[31:16];
                                cdb_cnt_q <= cdb_cnt_q + 3'd1;
                                fsm_q     <= ST_PIO_WR1;
                            end else if (cdb_cnt_q >= 3'd5) begin
                                atapi_cdb_phase_q <= 1'b0; drq_q <= 1'b0; bsy_q <= 1'b1;
                            end else begin
                                cdb_cnt_q <= cdb_cnt_q + 3'd1;
                            end
                        end else if (tf_be == 4'b1111) begin
                            tmp16_q    <= tf_wdata[31:16];
                            fifo_idx_q <= fifo_idx_q + 11'd1;
                            fsm_q      <= ST_PIO_WR1;
                        end else if ((fifo_idx_q + 11'd1) >= fifo_lim_q) begin
                            drq_q <= 1'b0; bsy_q <= 1'b1; fifo_idx_q <= 11'd0; fsm_q <= ST_HPS_WR;
                        end else begin
                            fifo_idx_q <= fifo_idx_q + 11'd1;
                        end
                    end else if (HAS_ATAPI && op_is_atapi_q && bsy_q && !atapi_cdb_phase_q) begin
                        op_is_wr_q <= 1'b0;
                        if ((cdb_sr_q[7:0] == 8'h03) || (cdb_sr_q[7:0] == 8'h12) ||
                            (cdb_sr_q[7:0] == 8'h1A) || (cdb_sr_q[7:0] == 8'h25) ||
                            (cdb_sr_q[7:0] == 8'h42) || (cdb_sr_q[7:0] == 8'h43) ||
                            (cdb_sr_q[7:0] == 8'h5A)) begin
                            atapi_tbl_q <= (cdb_sr_q[7:0] == 8'h12) ? 3'd0 :
                                           (cdb_sr_q[7:0] == 8'h25) ? 3'd1 :
                                           (cdb_sr_q[7:0] == 8'h43) ? 3'd2 :
                                           (cdb_sr_q[7:0] == 8'h03) ? 3'd3 :
                                           (cdb_sr_q[7:0] == 8'h1A) ? 3'd4 :
                                           (cdb_sr_q[7:0] == 8'h5A) ? 3'd5 : 3'd6;
                        end
                        case (cdb_sr_q[7:0])
                            8'h00, 8'h1B, 8'h1E, 8'h45, 8'h47, 8'h4B: begin
                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_q <= 1'b1; fsm_q <= ST_IDLE;
                            end
                            8'h03: begin fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd9;  rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0;                             fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ATAPI_FILL; end
                            8'h12: begin
                                fifo_idx_q <= 11'd0; rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0; fill_valid_q <= 1'b0; fill_phase_q <= 1'b0;
                                fifo_lim_q <= ((cdb_sr_q[39:32] == 8'd0) || (cdb_sr_q[39:32] >= 8'd36)) ? 11'd18 : {4'd0, cdb_sr_q[39:33]};
                                fsm_q      <= ST_ATAPI_FILL;
                            end
                            8'h25: begin fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd4;  rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0;                             fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ATAPI_FILL; end
                            8'h43: begin
                                toc_msf_q <= cdb_sr_q[9]; fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd10;
                                rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0; fill_valid_q <= 1'b0; fill_phase_q <= 1'b0;
                                if (cdb_sr_q[9]) begin
                                    mul_acc_q <= cd_total_blks[23:0] + 24'd150; msf_min_q <= 8'd0; msf_sec_q <= 8'd0; fsm_q <= ST_TOC_MSF;
                                end else fsm_q <= ST_ATAPI_FILL;
                            end
                            8'h1A: begin fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd8;  rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0;                             fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ATAPI_FILL; end
                            8'h5A: begin fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd12; rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0;                             fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ATAPI_FILL; end
                            8'h42: begin fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd8;  rem_blks_q <= 17'd0; op_is_dma_q <= 1'b0;                             fill_valid_q <= 1'b0; fill_phase_q <= 1'b0; fsm_q <= ST_ATAPI_FILL; end
                            8'h28, 8'hA8: begin
                                automatic logic [15:0] cd_cnt = (cdb_sr_q[7:0] == 8'h28) ? {cdb_sr_q[63:56], cdb_sr_q[71:64]}
                                                                                         : {cdb_sr_q[71:64], cdb_sr_q[79:72]};
                                cur_lba_q     <= {cdb_sr_q[21:16], cdb_sr_q[31:24], cdb_sr_q[39:32], cdb_sr_q[47:40], 2'b00};
                                rem_blks_q    <= {1'b0, cd_cnt};
                                hps_sub_q     <= 3'd0;
                                hps_sub_tgt_q <= 3'd4;
                                fifo_lim_q    <= 11'd1024;
                                prd_loaded_q  <= 1'b0;
                                prd_ptr_q     <= {bm_prdt_q, 2'b00};
                                if (cd_cnt == 16'd0) begin
                                    bsy_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_q <= 1'b1; fsm_q <= ST_IDLE;
                                end else begin
                                    fsm_q <= op_is_dma_q ? (bm_can_run ? ST_HPS_RD : ST_DMA_WAIT_EN) : ST_HPS_RD;
                                end
                            end
                            default: begin
                                sense_key_q <= 4'h5; sense_asc_q <= 8'h20;
                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h50;
                                scnt_q <= 8'h03; irq_q <= 1'b1; fsm_q <= ST_IDLE;
                            end
                        endcase
                    end
                end

                ST_PIO_RD0: begin
                    tmp16_q <= fifo_rdata_q;
                    if (pio_is32_q) begin
                        fsm_q <= ST_PIO_RD1;
                    end else if ((fifo_idx_q + 11'd1) >= fifo_lim_q) begin
                        fifo_idx_q <= 11'd0; drq_q <= 1'b0;
                        if (rem_blks_q != 17'd0) begin bsy_q <= 1'b1; fsm_q <= ST_HPS_RD; end
                        else begin
                            drdy_q <= 1'b1;
                            if (HAS_ATAPI && op_is_atapi_q) begin scnt_q <= 8'h03; irq_q <= 1'b1; end
                            fsm_q <= ST_IDLE;
                        end
                    end else begin
                        fifo_idx_q <= fifo_idx_q + 11'd1; fsm_q <= ST_PIO_WAIT;
                    end
                end

                ST_PIO_RD1: begin
                    if ((fifo_idx_q + 11'd2) >= fifo_lim_q) begin
                        fifo_idx_q <= 11'd0; drq_q <= 1'b0;
                        if (rem_blks_q != 17'd0) begin bsy_q <= 1'b1; fsm_q <= ST_HPS_RD; end
                        else begin
                            drdy_q <= 1'b1;
                            if (HAS_ATAPI && op_is_atapi_q) begin scnt_q <= 8'h03; irq_q <= 1'b1; end
                            fsm_q <= ST_IDLE;
                        end
                    end else begin
                        fifo_idx_q <= fifo_idx_q + 11'd2; fsm_q <= ST_PIO_WAIT;
                    end
                end

                ST_PIO_WR1: begin
                    if (HAS_ATAPI && atapi_cdb_phase_q) begin
                        cdb_sr_q <= {tmp16_q, cdb_sr_q[95:16]};
                        if (cdb_cnt_q >= 3'd5) begin
                            atapi_cdb_phase_q <= 1'b0; drq_q <= 1'b0; bsy_q <= 1'b1;
                        end else begin
                            cdb_cnt_q <= cdb_cnt_q + 3'd1;
                        end
                        fsm_q <= ST_PIO_WAIT;
                    end else if ((fifo_idx_q + 11'd1) >= fifo_lim_q) begin
                        drq_q <= 1'b0; bsy_q <= 1'b1; fifo_idx_q <= 11'd0; fsm_q <= ST_HPS_WR;
                    end else begin
                        fifo_idx_q <= fifo_idx_q + 11'd1; fsm_q <= ST_PIO_WAIT;
                    end
                end

                ST_BM_PRD0:   if (dma_ready)  fsm_q <= ST_BM_PRD0_W;
                ST_BM_PRD0_W: if (dma_rvalid) begin buf_addr_q <= {dma_rdata[27:1], 1'b0}; fsm_q <= ST_BM_PRD1; end
                ST_BM_PRD1:   if (dma_ready)  fsm_q <= ST_BM_PRD1_W;

                ST_BM_PRD1_W: begin
                    if (dma_rvalid) begin
                        automatic logic [16:0] cnt = (dma_rdata[15:0] == 16'h0000) ? 17'd65536 : {1'b0, dma_rdata[15:0]};
                        buf_rem_q    <= cnt;
                        prd_eot_q    <= dma_rdata[31];
                        prd_ptr_q    <= prd_ptr_q + 28'd8;
                        prd_loaded_q <= 1'b1;
                        bm_is32_q    <= !buf_addr_q[1] && (cnt >= 17'd4) && ((fifo_idx_q + 11'd1) < fifo_lim_q);
                        fsm_q        <= op_is_wr_q ? ST_BM_MEM_RD : ST_BM_RD_F0;
                    end
                end

                ST_BM_RD_F0: fsm_q <= ST_BM_RD_F1;
                ST_BM_RD_F1: begin tmp16_q <= fifo_rdata_q; fsm_q <= ST_BM_MEM_WR; end

                ST_BM_MEM_WR: begin
                    if (dma_ready) begin
                        fifo_idx_q <= bm_fidx_done ? 11'd0 : bm_next_fidx;
                        buf_rem_q  <= bm_next_brem;
                        buf_addr_q <= bm_next_badr;
                        bm_is32_q  <= bm_next_can32;

                        if (bm_fidx_done) begin
                            if ((rem_blks_q == 17'd0) || (bm_brem_zero && prd_eot_q)) begin
                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                if (HAS_ATAPI && op_is_atapi_q) scnt_q <= 8'h03;
                                bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; irq_q <= 1'b1; fsm_q <= ST_IDLE;
                            end else begin
                                if (bm_brem_zero) prd_loaded_q <= 1'b0;
                                fsm_q <= ST_HPS_RD;
                            end
                        end else if (bm_brem_zero) begin
                            if (prd_eot_q) begin
                                bsy_q <= 1'b0; drdy_q <= 1'b1;
                                if (HAS_ATAPI && op_is_atapi_q) scnt_q <= 8'h03;
                                bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; irq_q <= 1'b1; fsm_q <= ST_IDLE;
                            end else begin
                                prd_loaded_q <= 1'b0; fsm_q <= ST_BM_PRD0;
                            end
                        end else begin
                            fsm_q <= ST_BM_RD_F0;
                        end
                    end
                end

                ST_BM_MEM_RD: if (dma_ready) fsm_q <= ST_BM_MEM_RDW;

                ST_BM_MEM_RDW: begin
                    if (dma_rvalid) begin
                        if (bm_is32_q) begin
                            tmp16_q    <= dma_rdata[31:16];
                            fifo_idx_q <= fifo_idx_q + 11'd1;
                            fsm_q      <= ST_BM_WR_F1;
                        end else begin
                            fifo_idx_q <= bm_fidx_done ? 11'd0 : bm_next_fidx;
                            buf_rem_q  <= bm_next_brem;
                            buf_addr_q <= bm_next_badr;
                            bm_is32_q  <= bm_next_can32;
                            if (bm_fidx_done || (bm_brem_zero && prd_eot_q)) begin
                                fifo_idx_q <= 11'd0; fsm_q <= ST_HPS_WR;
                            end else if (bm_brem_zero) begin
                                prd_loaded_q <= 1'b0; fsm_q <= ST_BM_PRD0;
                            end else begin
                                fsm_q <= ST_BM_MEM_RD;
                            end
                        end
                    end
                end

                ST_BM_WR_F1: begin
                    fifo_idx_q <= bm_fidx_done ? 11'd0 : bm_next_fidx;
                    buf_rem_q  <= bm_next_brem;
                    buf_addr_q <= bm_next_badr;
                    bm_is32_q  <= bm_next_can32;
                    if (bm_fidx_done || (bm_brem_zero && prd_eot_q)) begin
                        fifo_idx_q <= 11'd0; fsm_q <= ST_HPS_WR;
                    end else if (bm_brem_zero) begin
                        prd_loaded_q <= 1'b0; fsm_q <= ST_BM_PRD0;
                    end else begin
                        fsm_q <= ST_BM_MEM_RD;
                    end
                end

                default: fsm_q <= ST_IDLE;
            endcase
        end
    end

endmodule

module piix4_ide_bm
    import isa_pkg::*;
(
    input  logic             clk_cpu,
    input  logic             rst,
    input  logic             por_rst,
    input  logic             pri_decode_en,
    input  logic             sec_decode_en,
    input  logic             bm_io_en,
    input  logic             bm_master_en,
    input  logic [15:4]      bm_base,

    input  logic             io_valid,
    input  logic             io_we,
    input  logic [15:0]      io_addr,
    input  logic [3:0]       io_be,
    input  logic [31:0]      io_wdata,
    input  logic [7:0]       io_byte_w,
    output logic             io_claim,
    output logic             io_ready,
    output logic [31:0]      io_rdata,

    input  blk_hps_i_t [3:0] ide_blk_i,
    output blk_hps_o_t [3:0] ide_blk_o,

    output logic             dma_valid,
    output logic             dma_we,
    output logic [31:0]      dma_addr,
    output logic [31:0]      dma_wdata,
    output logic [3:0]       dma_be,
    input  logic             dma_ready,
    input  logic             dma_rvalid,
    input  logic [31:0]      dma_rdata,

    output logic [1:0]       ide_irq
);

    logic sel_pri_tf, sel_pri_ctl, sel_sec_tf, sel_sec_ctl;
    logic sel_bm_pri, sel_bm_sec;

    assign sel_pri_tf  = pri_decode_en && (io_addr >= 16'h01F0) && (io_addr <= 16'h01F7);
    assign sel_pri_ctl = pri_decode_en && (io_addr == 16'h03F6);
    assign sel_sec_tf  = sec_decode_en && (io_addr >= 16'h0170) && (io_addr <= 16'h0177);
    assign sel_sec_ctl = sec_decode_en && (io_addr == 16'h0376);
    assign sel_bm_pri  = bm_io_en && (bm_base != 12'd0) && (io_addr[15:4] == bm_base) && !io_addr[3];
    assign sel_bm_sec  = bm_io_en && (bm_base != 12'd0) && (io_addr[15:4] == bm_base) &&  io_addr[3];

    assign io_claim = sel_pri_tf | sel_pri_ctl | sel_sec_tf | sel_sec_ctl | sel_bm_pri | sel_bm_sec;

    logic        pri_tf_ready, sec_tf_ready;
    logic        pri_is_pio_rd, sec_is_pio_rd;
    logic [31:0] pri_pio_rdata, sec_pio_rdata;
    logic [31:0] pri_tf_rdata, sec_tf_rdata, pri_bm_rdata, sec_bm_rdata;

    logic        ch0_dma_valid, ch0_dma_we, ch0_dma_ready, ch0_dma_rvalid;
    logic [31:0] ch0_dma_addr, ch0_dma_wdata;
    logic [3:0]  ch0_dma_be;

    logic        ch1_dma_valid, ch1_dma_we, ch1_dma_ready, ch1_dma_rvalid;
    logic [31:0] ch1_dma_addr, ch1_dma_wdata;
    logic [3:0]  ch1_dma_be;

    // Shared synchronous reset-free M10K IDENTIFY / IDENTIFY PACKET template ROM (256 x 16 = 1 M10K)
    (* romstyle = "M10K" *) logic [15:0] id_rom [0:255];
    logic [15:0] id_rom_q;
    logic        p_id_act, s_id_act, p_id_atapi, s_id_atapi;
    logic [7:0]  p_id_idx, s_id_idx, p_id_h, s_id_h, p_id_spt, s_id_spt, p_id_mul, s_id_mul;
    logic [31:0] p_id_cap, s_id_cap;
    logic [15:0] shared_id_word;

    initial begin
        for (int i = 0; i < 256; i = i + 1) id_rom[i] = 16'h0000;
        // ATA HDD template ({1'b0, idx[6:0]})
        id_rom[8'd0]   = 16'h0040; id_rom[8'd3]   = 16'd16;   id_rom[8'd6]   = 16'd63;
        id_rom[8'd27]  = 16'h4154; id_rom[8'd28]  = 16'h412D; id_rom[8'd29]  = 16'h3420;
        id_rom[8'd47]  = 16'h8001; id_rom[8'd49]  = 16'h0F00; id_rom[8'd53]  = 16'h0007;
        id_rom[8'd63]  = 16'h0407; id_rom[8'd64]  = 16'h0003; id_rom[8'd80]  = 16'h001E;
        id_rom[8'd83]  = 16'h4400; id_rom[8'd86]  = 16'h4400; id_rom[8'd88]  = 16'h0407;
        // ATAPI CD-ROM template ({1'b1, idx[6:0]})
        id_rom[8'd128 + 8'd0]  = 16'h8580; id_rom[8'd128 + 8'd27] = 16'h4154;
        id_rom[8'd128 + 8'd28] = 16'h4150; id_rom[8'd128 + 8'd29] = 16'h4920;
        id_rom[8'd128 + 8'd49] = 16'h0300; id_rom[8'd128 + 8'd53] = 16'h0006;
        id_rom[8'd128 + 8'd63] = 16'h0407; id_rom[8'd128 + 8'd64] = 16'h0003;
        id_rom[8'd128 + 8'd80] = 16'h001E; id_rom[8'd128 + 8'd88] = 16'h0407;
    end

    wire       id_use_sec_c = s_id_act && !p_id_act;
    wire       id_is_atp_c  = id_use_sec_c ? s_id_atapi : p_id_atapi;
    wire [7:0] id_idx_c     = id_use_sec_c ? s_id_idx   : p_id_idx;
    wire [31:0] id_cap_c    = id_use_sec_c ? s_id_cap   : p_id_cap;
    wire [16:0] id_cyl_raw_c = {1'b0, id_cap_c[25:10]} + {7'd0, id_cap_c[25:16]};

    logic        id_is_atp_q;
    logic [7:0]  id_idx_q;
    logic [31:0] id_cap_q;
    logic [7:0]  id_heads_q, id_spt_q, id_mul_q;
    logic [15:0] id_cyl_chs_q;

    always_ff @(posedge clk_cpu) begin
        id_rom_q     <= id_rom[{id_is_atp_c, id_idx_c[6:0]}];
        id_is_atp_q  <= id_is_atp_c;
        id_idx_q     <= id_idx_c;
        id_cap_q     <= id_cap_c;
        id_heads_q   <= id_use_sec_c ? s_id_h   : p_id_h;
        id_spt_q     <= id_use_sec_c ? s_id_spt : p_id_spt;
        id_mul_q     <= id_use_sec_c ? s_id_mul : p_id_mul;
        id_cyl_chs_q <= (id_cap_c[31:10] == 22'd0) ? 16'd1 :
                        ((|id_cap_c[31:26] || (id_cyl_raw_c > 17'd16383)) ? 16'd16383 : id_cyl_raw_c[15:0]);
    end

    always_comb begin
        shared_id_word = id_idx_q[7] ? 16'h0000 : id_rom_q;
        if (!id_idx_q[7] && !id_is_atp_q) begin
            case (id_idx_q[6:0])
                7'd1, 7'd54:          shared_id_word = id_cyl_chs_q;
                7'd55:                shared_id_word = {8'd0, id_heads_q};
                7'd56:                shared_id_word = {8'd0, id_spt_q};
                7'd57, 7'd60, 7'd100: shared_id_word = id_cap_q[15:0];
                7'd58, 7'd101:        shared_id_word = id_cap_q[31:16];
                7'd59:                shared_id_word = (id_mul_q != 8'd0) ? {8'h01, id_mul_q} : 16'h0000;
                7'd61:                shared_id_word = {4'd0, id_cap_q[27:16]};
                default: ;
            endcase
        end
    end

    logic        sel_pri_any_q, sel_sec_any_q, sel_bm_pri_q, sel_bm_sec_q;
    logic        sel_pri_pio_q, sel_sec_pio_q;
    logic [31:0] ide_reg_rdata_comb, ide_reg_rdata_q;

    piix4_ide_chan #(
        .HAS_ATAPI (1'b0)
    ) u_pri (
        .clk_cpu       (clk_cpu),
        .rst           (rst),
        .por_rst       (por_rst),
        .ide_decode_en (pri_decode_en),
        .bm_io_en      (bm_io_en),
        .bm_master_en  (bm_master_en),
        .tf_valid      (io_valid && sel_pri_any_q),
        .tf_we         (io_we),
        .tf_is_ctl     (sel_pri_ctl),
        .tf_reg        (io_addr[2:0]),
        .tf_be         (io_be),
        .tf_wdata      (io_wdata),
        .tf_wbyte      (io_byte_w),
        .tf_ready      (pri_tf_ready),
        .tf_is_pio_rd  (pri_is_pio_rd),
        .tf_pio_rdata  (pri_pio_rdata),
        .tf_rdata      (pri_tf_rdata),
        .bm_valid      (io_valid && sel_bm_pri_q),
        .bm_we         (io_we),
        .bm_off        (io_addr[2:0]),
        .bm_be         (io_be),
        .bm_wdata      (io_wdata),
        .bm_rdata      (pri_bm_rdata),
        .id_fill_act   (p_id_act),
        .id_is_atapi   (p_id_atapi),
        .id_idx        (p_id_idx),
        .id_cap        (p_id_cap),
        .id_heads      (p_id_h),
        .id_spt        (p_id_spt),
        .id_multi      (p_id_mul),
        .id_word_in    (shared_id_word),
        .blk_i         (ide_blk_i[1:0]),
        .blk_o         (ide_blk_o[1:0]),
        .dma_valid     (ch0_dma_valid),
        .dma_we        (ch0_dma_we),
        .dma_addr      (ch0_dma_addr),
        .dma_wdata     (ch0_dma_wdata),
        .dma_be        (ch0_dma_be),
        .dma_ready     (ch0_dma_ready),
        .dma_rvalid    (ch0_dma_rvalid),
        .dma_rdata     (dma_rdata),
        .irq_out       (ide_irq[0])
    );

    piix4_ide_chan #(
        .HAS_ATAPI (1'b1)
    ) u_sec (
        .clk_cpu       (clk_cpu),
        .rst           (rst),
        .por_rst       (por_rst),
        .ide_decode_en (sec_decode_en),
        .bm_io_en      (bm_io_en),
        .bm_master_en  (bm_master_en),
        .tf_valid      (io_valid && sel_sec_any_q),
        .tf_we         (io_we),
        .tf_is_ctl     (sel_sec_ctl),
        .tf_reg        (io_addr[2:0]),
        .tf_be         (io_be),
        .tf_wdata      (io_wdata),
        .tf_wbyte      (io_byte_w),
        .tf_ready      (sec_tf_ready),
        .tf_is_pio_rd  (sec_is_pio_rd),
        .tf_pio_rdata  (sec_pio_rdata),
        .tf_rdata      (sec_tf_rdata),
        .bm_valid      (io_valid && sel_bm_sec_q),
        .bm_we         (io_we),
        .bm_off        (io_addr[2:0]),
        .bm_be         (io_be),
        .bm_wdata      (io_wdata),
        .bm_rdata      (sec_bm_rdata),
        .id_fill_act   (s_id_act),
        .id_is_atapi   (s_id_atapi),
        .id_idx        (s_id_idx),
        .id_cap        (s_id_cap),
        .id_heads      (s_id_h),
        .id_spt        (s_id_spt),
        .id_multi      (s_id_mul),
        .id_word_in    (shared_id_word),
        .blk_i         (ide_blk_i[3:2]),
        .blk_o         (ide_blk_o[3:2]),
        .dma_valid     (ch1_dma_valid),
        .dma_we        (ch1_dma_we),
        .dma_addr      (ch1_dma_addr),
        .dma_wdata     (ch1_dma_wdata),
        .dma_be        (ch1_dma_be),
        .dma_ready     (ch1_dma_ready),
        .dma_rvalid    (ch1_dma_rvalid),
        .dma_rdata     (dma_rdata),
        .irq_out       (ide_irq[1])
    );

    always_comb begin
        ide_reg_rdata_comb = ((sel_pri_tf || sel_pri_ctl) ? pri_tf_rdata : 32'd0) |
                             ((sel_sec_tf || sel_sec_ctl) ? sec_tf_rdata : 32'd0) |
                             (sel_bm_pri                  ? pri_bm_rdata : 32'd0) |
                             (sel_bm_sec                  ? sec_bm_rdata : 32'd0);
        io_ready = (sel_pri_any_q ? pri_tf_ready : 1'b1) &&
                   (sel_sec_any_q ? sec_tf_ready : 1'b1);
        io_rdata = (sel_pri_pio_q && pri_is_pio_rd) ? pri_pio_rdata :
                   ((sel_sec_pio_q && sec_is_pio_rd) ? sec_pio_rdata : ide_reg_rdata_q);
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            sel_pri_any_q   <= 1'b0;
            sel_sec_any_q   <= 1'b0;
            sel_bm_pri_q    <= 1'b0;
            sel_bm_sec_q    <= 1'b0;
            sel_pri_pio_q   <= 1'b0;
            sel_sec_pio_q   <= 1'b0;
            ide_reg_rdata_q <= 32'd0;
        end else if (!io_valid) begin
            sel_pri_any_q   <= sel_pri_tf || sel_pri_ctl;
            sel_sec_any_q   <= sel_sec_tf || sel_sec_ctl;
            sel_bm_pri_q    <= sel_bm_pri;
            sel_bm_sec_q    <= sel_bm_sec;
            sel_pri_pio_q   <= sel_pri_tf && !sel_pri_ctl;
            sel_sec_pio_q   <= sel_sec_tf && !sel_sec_ctl;
            ide_reg_rdata_q <= ide_reg_rdata_comb;
        end
    end

    logic       dma_owner_q;
    logic [1:0] dma_arb_st_q; // 0=IDLE, 1=WAIT_RDY, 2=WAIT_RVAL

    wire dma_sel_owner = (dma_arb_st_q == 2'd0) ? (!ch0_dma_valid && ch1_dma_valid) : dma_owner_q;
    wire dma_sel_valid = dma_sel_owner ? ch1_dma_valid : ch0_dma_valid;
    wire dma_sel_we    = dma_sel_owner ? ch1_dma_we    : ch0_dma_we;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            dma_owner_q  <= 1'b0;
            dma_arb_st_q <= 2'd0;
        end else begin
            case (dma_arb_st_q)
                2'd0: begin
                    if (ch0_dma_valid || ch1_dma_valid) begin
                        dma_owner_q <= !ch0_dma_valid;
                        if (dma_ready)
                            dma_arb_st_q <= dma_sel_we ? 2'd0 : 2'd2;
                        else
                            dma_arb_st_q <= 2'd1;
                    end
                end
                2'd1: begin
                    if (dma_ready)
                        dma_arb_st_q <= dma_sel_we ? 2'd0 : 2'd2;
                end
                2'd2: begin
                    if (dma_rvalid)
                        dma_arb_st_q <= 2'd0;
                end
                default: dma_arb_st_q <= 2'd0;
            endcase
        end
    end

    always_comb begin
        dma_valid      = 1'b0;
        dma_we         = 1'b0;
        dma_addr       = 32'd0;
        dma_wdata      = 32'd0;
        dma_be         = 4'b0000;
        ch0_dma_ready  = 1'b0;
        ch1_dma_ready  = 1'b0;
        ch0_dma_rvalid = (dma_arb_st_q == 2'd2) && !dma_owner_q && dma_rvalid;
        ch1_dma_rvalid = (dma_arb_st_q == 2'd2) &&  dma_owner_q && dma_rvalid;

        if ((dma_arb_st_q != 2'd2) && dma_sel_valid) begin
            dma_valid     = 1'b1;
            dma_we        = dma_sel_owner ? ch1_dma_we    : ch0_dma_we;
            dma_addr      = dma_sel_owner ? ch1_dma_addr  : ch0_dma_addr;
            dma_wdata     = dma_sel_owner ? ch1_dma_wdata : ch0_dma_wdata;
            dma_be        = dma_sel_owner ? ch1_dma_be    : ch0_dma_be;
            ch0_dma_ready = !dma_sel_owner && dma_ready;
            ch1_dma_ready =  dma_sel_owner && dma_ready;
        end
    end

endmodule
