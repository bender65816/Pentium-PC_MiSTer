// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 Function 1 (8086:7111) Dual-Channel Bus-Master UltraDMA/33 + PIO
// ATA-4 HDD & ATAPI-4 CD-ROM controller with SFF-8038i scatter-gather PRD engine.
// Single time-shared execution engine + 32x32 M10K channel context store (1 M10K),
// independent Primary (256x16, 1 M10K) and Secondary (1024x16, 2 M10Ks) sector
// FIFOs, shared 512x16 IDENTIFY/ATAPI template ROM (1 M10K), and 1 CHS DSP.
// Reference: Intel PIIX4 (290562-001), SFF-8038i Rev 1.0, ATA/ATAPI-4 (NCITS 317-1998).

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

    output logic [1:0]       ide_irq,

    output cdda_stream_t     cdda_out,
    input  logic             cdda_need_data,
    input  logic             cdda_fifo_empty
);

    // -------------------------------------------------------------------------
    // 1. Always-Live I/O Decode, Drive Presence/Geometry, IRQs & Background HPS
    // -------------------------------------------------------------------------
    logic sel_pri_tf, sel_pri_ctl, sel_sec_tf, sel_sec_ctl;
    logic sel_bm_pri, sel_bm_sec;

    assign sel_pri_tf  = pri_decode_en && (io_addr >= 16'h01F0) && (io_addr <= 16'h01F7);
    assign sel_pri_ctl = pri_decode_en && (io_addr == 16'h03F6);
    assign sel_sec_tf  = sec_decode_en && (io_addr >= 16'h0170) && (io_addr <= 16'h0177);
    assign sel_sec_ctl = sec_decode_en && (io_addr == 16'h0376);
    assign sel_bm_pri  = bm_io_en && (bm_base != 12'd0) && (io_addr[15:4] == bm_base) && !io_addr[3];
    assign sel_bm_sec  = bm_io_en && (bm_base != 12'd0) && (io_addr[15:4] == bm_base) &&  io_addr[3];

    assign io_claim = sel_pri_tf | sel_pri_ctl | sel_sec_tf | sel_sec_ctl | sel_bm_pri | sel_bm_sec;

    // Mounted drive geometry persists across warm resets and runtime PLL switches.
    // ATA sector capacities live in ctx_ram[28..31]; ATAPI CD-ROM block count in cd_blks_q.
    logic [3:0]  drv_present_q;
    logic [29:0] cd_blks_q;
    logic [2:0]  cap_dirty_q;
    logic        cd_mount_ev_q;
    logic        cap_wr_commit;
    logic [1:0]  cap_wr_drv;

    // Always-live IRQ & background HPS transfer state for both channels
    logic [1:0]  irq_ch_q;
    logic [1:0]  nien_ch_q;
    assign ide_irq = irq_ch_q & ~nien_ch_q;

    logic [3:0]  hps_rd_q, hps_wr_q;
    logic [31:0] hps_lba_q [0:1];
    logic [1:0]  hps_drv_q;
    logic [1:0]  hps_sub_ch1_q;
    logic [1:0]  hps_active_q;
    logic [1:0]  hps_is_rd_q;
    logic [1:0]  hps_ack_seen_q;
    logic [1:0]  hps_done_q;

    // -------------------------------------------------------------------------
    // 2. Reset-Free M10Ks: Primary FIFO (256x16), Secondary FIFO (1024x16),
    //    Shared IDENTIFY/ATAPI ROM (512x16), and Dual-Channel Context (32x32)
    // -------------------------------------------------------------------------
    // Pack Primary FIFO (256x16 R/W at [0..255], Port A) + folded Command Decode ROM
    // (256x20 RO at [256..511], Port B) in a single 512x20 TDP M10K.
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] pri_cmd_ram [0:511];
    (* ramstyle = "M10K" *)              logic [15:0] fifo_sec    [0:1023];
    logic [7:0]  fpri_addr;
    logic        fpri_we;
    logic [15:0] fpri_wdata;
    logic [19:0] fpri_raw_q, cmd_dec_q;
    wire  [15:0] fpri_rdata_q = fpri_raw_q[15:0];
    logic [7:0]  cmd_dec_b;
    logic [9:0]  fsec_addr;
    logic        fsec_we;
    logic [15:0] fsec_wdata, fsec_rdata_q, sec_lat_q;

    always_ff @(posedge clk_cpu) begin
        if (fpri_we) pri_cmd_ram[{1'b0, fpri_addr}] <= {4'd0, fpri_wdata};
        fpri_raw_q <= pri_cmd_ram[{1'b0, fpri_addr}];
        cmd_dec_q  <= pri_cmd_ram[{1'b1, cmd_dec_b}];
        if (fsec_we) fifo_sec[fsec_addr] <= fsec_wdata;
        fsec_rdata_q <= fifo_sec[fsec_addr];
        sec_lat_q    <= fsec_rdata_q;
    end

    (* romstyle = "M10K" *) logic [15:0] id_rom [0:511];
    logic [15:0] id_rom_q;

    initial begin
        for (int i = 0; i < 512; i = i + 1) id_rom[i] = 16'h0000;
        // ATA HDD template ({1'b0, 1'b0, idx[6:0]})
        id_rom[9'd0]   = 16'h0040; id_rom[9'd3]   = 16'd16;   id_rom[9'd6]   = 16'd63;
        id_rom[9'd27]  = 16'h4154; id_rom[9'd28]  = 16'h412D; id_rom[9'd29]  = 16'h3420;
        id_rom[9'd47]  = 16'h8001; id_rom[9'd49]  = 16'h0F00; id_rom[9'd53]  = 16'h0007;
        id_rom[9'd63]  = 16'h0407; id_rom[9'd64]  = 16'h0003; id_rom[9'd80]  = 16'h001E;
        id_rom[9'd83]  = 16'h4400; id_rom[9'd86]  = 16'h4400; id_rom[9'd88]  = 16'h0407;
        // ATAPI CD-ROM IDENTIFY template ({1'b0, 1'b1, idx[6:0]})
        id_rom[9'd128 + 9'd0]  = 16'h8580; id_rom[9'd128 + 9'd27] = 16'h4154;
        id_rom[9'd128 + 9'd28] = 16'h4150; id_rom[9'd128 + 9'd29] = 16'h4920;
        id_rom[9'd128 + 9'd49] = 16'h0300; id_rom[9'd128 + 9'd53] = 16'h0006;
        id_rom[9'd128 + 9'd63] = 16'h0407; id_rom[9'd128 + 9'd64] = 16'h0003;
        id_rom[9'd128 + 9'd80] = 16'h001E; id_rom[9'd128 + 9'd88] = 16'h0407;
        // ATAPI SCSI response templates ({1'b1, tbl[2:0], idx[4:0]})
        id_rom[9'h100] = 16'h8005; id_rom[9'h101] = 16'h2100; id_rom[9'h102] = 16'h001F;
        id_rom[9'h104] = 16'h5441; id_rom[9'h105] = 16'h5041; id_rom[9'h106] = 16'h2049;
        id_rom[9'h107] = 16'h2020; id_rom[9'h108] = 16'h4443; id_rom[9'h109] = 16'h522D;
        id_rom[9'h10A] = 16'h4D4F; id_rom[9'h10B] = 16'h2020; id_rom[9'h10C] = 16'h2020;
        id_rom[9'h10D] = 16'h2020; id_rom[9'h10E] = 16'h2020; id_rom[9'h10F] = 16'h2020;
        id_rom[9'h110] = 16'h2E31; id_rom[9'h111] = 16'h3030;
        id_rom[9'h123] = 16'h0008;
        id_rom[9'h140] = 16'h1200; id_rom[9'h141] = 16'h0101; id_rom[9'h142] = 16'h1400;
        id_rom[9'h143] = 16'h0001; id_rom[9'h146] = 16'h1400; id_rom[9'h147] = 16'h00AA;
        id_rom[9'h160] = 16'h0070; id_rom[9'h163] = 16'h000A;
        id_rom[9'h180] = 16'h000E;
        id_rom[9'h1A0] = 16'h1600; id_rom[9'h1A1] = 16'h0001;
        id_rom[9'h1A4] = 16'h0E2A; id_rom[9'h1A5] = 16'h0001;
        id_rom[9'h1A6] = 16'h0301; id_rom[9'h1A7] = 16'h0020;
        id_rom[9'h1A8] = 16'hC202; id_rom[9'h1A9] = 16'h0001;
        id_rom[9'h1AA] = 16'h8000; id_rom[9'h1AB] = 16'hC202;
        id_rom[9'h1E0] = 16'h1600; id_rom[9'h1E1] = 16'h0001;
        id_rom[9'h1E4] = 16'h0E0E; id_rom[9'h1E5] = 16'h0004; id_rom[9'h1E7] = 16'h4B00;
        id_rom[9'h1F0] = 16'h0113;
        id_rom[9'h1F2] = 16'h0E0E; id_rom[9'h1F3] = 16'h0004; id_rom[9'h1F5] = 16'h4B00;
    end

    localparam logic [2:0]
        ATA_ERR  = 3'd0, ATA_ID   = 3'd1, ATA_XFER = 3'd2, ATA_MULT = 3'd3,
        ATA_INIT = 3'd4, ATA_DIAG = 3'd5, ATA_NOP  = 3'd6;
    localparam logic [2:0]
        AP_ERR   = 3'd0, AP_SRST  = 3'd1, AP_ID    = 3'd2, AP_PKT   = 3'd3, AP_NOP = 3'd4;
    localparam logic [2:0]
        SC_ERR   = 3'd0, SC_NOP   = 3'd1, SC_TBL   = 3'd2, SC_RD10  = 3'd3,
        SC_RD12  = 3'd4, SC_AUDIO = 3'd5, SC_DYN   = 3'd6, SC_MSEL  = 3'd7;

    initial begin
        for (int i = 0; i < 256; i = i + 1) begin
            logic [7:0] b;
            logic [2:0] aa, pa, sa;
            logic [1:0] tbl2;
            logic       wr, dma, l48, is_inq;
            logic [4:0] lim;
            b = i[7:0];
            aa = ATA_ERR; wr = 1'b0; dma = 1'b0; l48 = 1'b0; pa = AP_ERR;
            case (b)
                8'hEC: aa = ATA_ID;
                8'h20, 8'h21, 8'hC4: begin aa = ATA_XFER; end
                8'hC8, 8'hC9:        begin aa = ATA_XFER; dma = 1'b1; end
                8'h24:               begin aa = ATA_XFER; l48 = 1'b1; end
                8'h25:               begin aa = ATA_XFER; dma = 1'b1; l48 = 1'b1; end
                8'h30, 8'h31, 8'hC5: begin aa = ATA_XFER; wr = 1'b1; end
                8'hCA, 8'hCB:        begin aa = ATA_XFER; wr = 1'b1; dma = 1'b1; end
                8'h34:               begin aa = ATA_XFER; wr = 1'b1; l48 = 1'b1; end
                8'h35:               begin aa = ATA_XFER; wr = 1'b1; dma = 1'b1; l48 = 1'b1; end
                8'hC6: aa = ATA_MULT;
                8'h91: aa = ATA_INIT;
                8'h90: aa = ATA_DIAG;
                8'h10, 8'h40, 8'h41, 8'h70, 8'hE7, 8'hEA, 8'hEF, 8'hE0, 8'hE1, 8'hE5: aa = ATA_NOP;
                default: ;
            endcase
            case (b)
                8'h08: pa = AP_SRST;
                8'hA1: pa = AP_ID;
                8'hA0: pa = AP_PKT;
                8'hEF, 8'hE7: pa = AP_NOP;
                default: ;
            endcase

            sa = SC_ERR; tbl2 = 2'd0; lim = 5'd0; is_inq = 1'b0;
            case (b)
                8'h00, 8'h1E, 8'hBB:               sa = SC_NOP;
                8'h1B, 8'h2B, 8'h45, 8'h47, 8'h48,
                8'h4B, 8'h4E, 8'hA5:               sa = SC_AUDIO;
                8'h12: begin sa = SC_TBL; tbl2 = 2'd0; lim = 5'd18; is_inq = 1'b1; end
                8'h25: begin sa = SC_TBL; tbl2 = 2'd1; lim = 5'd4;  end
                8'h03: begin sa = SC_TBL; tbl2 = 2'd3; lim = 5'd9;  end
                8'h1A, 8'h5A, 8'h42, 8'h43:        sa = SC_DYN;
                8'h15, 8'h55:                      sa = SC_MSEL;
                8'h28: sa = SC_RD10;
                8'hA8: sa = SC_RD12;
                default: ;
            endcase
            pri_cmd_ram[{1'b0, b}] = 20'd0;
            pri_cmd_ram[{1'b1, b}] = {is_inq, lim, tbl2, sa, pa, l48, dma, wr, aa};
        end
    end

    // 32x32 dual-channel swap context RAM (16 words/channel, single-port write-through)
    (* ramstyle = "M10K" *) logic [31:0] ctx_ram [0:31];
    logic [4:0]  ctx_addr;
    logic        ctx_we;
    logic [31:0] ctx_wdata, ctx_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (ctx_we) begin
            ctx_ram[ctx_addr] <= ctx_wdata;
            ctx_rdata_q       <= ctx_wdata;
        end else begin
            ctx_rdata_q <= ctx_ram[ctx_addr];
        end
    end

    // -------------------------------------------------------------------------
    // 3. Single Active Channel Engine State (Time-Shared Across Primary/Secondary)
    // -------------------------------------------------------------------------
    (* syn_encoding = "user" *)
    typedef enum logic [2:0] {
        SW_IDLE    = 3'd0,
        SW_SAVE    = 3'd1,
        SW_LOAD_R0 = 3'd2,
        SW_LOAD    = 3'd3,
        SW_SETTLE  = 3'd4,
        SW_INIT    = 3'd5
    } swap_st_e;

    swap_st_e    sw_st_q;
    logic [3:0]  sw_idx_q;
    logic        act_ch_q;           // 0 = Primary (0x1F0), 1 = Secondary (0x170)
    logic [1:0]  ch_saved_busy_q;
    logic [1:0]  ch_saved_dma_wait_q;

    // Latched host I/O request metadata (captured during !io_valid decode cycle)
    logic        req_ch_q;
    logic        req_is_tf_q, req_is_ctl_q, req_is_bm_q, req_is_pio_q;
    logic [31:0] ide_reg_rdata_q;

    // Active channel registers (saved/restored across channel switches via ctx_ram)
    logic [7:0]  drv_multi_q [0:1];
    logic [7:0]  drv_heads_q [0:1];
    logic [7:0]  drv_spt_q   [0:1];

    logic [7:0]  feat_q;
    logic [7:0]  scnt_q, scnt_prev_q;
    logic [7:0]  lba0_q, lba0_prev_q;
    logic [7:0]  lba1_q, lba2_q;
    logic [7:0]  drv_head_q;
    logic [7:0]  dev_ctl_q;
    logic [7:0]  err_reg_q;

    logic        bsy_q, drdy_q, dsc_q, drq_q, err_bit_q;

    // SFF-8038i Bus-Master registers (active channel + live inactive-channel shadow
    // so BM status/command/PRDT reads complete in 1 cycle without channel swap)
    logic [7:0]  bm_cmd_q,  bm_cmd_oth_q;
    logic [7:0]  bm_sts_q,  bm_sts_oth_q;
    logic [27:2] bm_prdt_q, bm_prdt_oth_q;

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
        ST_TOC_MSF     = 5'd24,
        ST_WIN_POST    = 5'd25,
        ST_PLAY_TRK    = 5'd26,
        ST_MSEL_PARSE  = 5'd27
    } ide_fsm_e;

    ide_fsm_e    fsm_q;
    logic        op_is_dma_q;
    logic        op_is_wr_q;
    logic        op_is_atapi_q;
    logic [31:0] cur_lba_q;
    logic [16:0] rem_blks_q;
    logic [2:0]  hps_sub_q;
    logic        hps_tgt4_q;        // 0 = 1 sub-block (ATA 512B), 1 = 4 sub-blocks (ATAPI 2048B)
    logic [10:0] fifo_idx_q;
    logic [10:0] fifo_lim_q;
    logic        cmd_pend_q;
    logic [7:0]  cmd_byte_q;

    logic [27:2] prd_ptr_q;
    logic [27:1] buf_addr_q;
    logic [16:0] buf_rem_q;
    logic        prd_eot_q;
    logic        prd_loaded_q;
    logic        bm_is32_q;

    // Transient registers (only live inside non-swappable atomic states)
    logic [1:0]  fill_phase_q;
    logic        pio_is32_q;
    logic [15:0] tmp16_q;
    logic [23:0] mul_a_q;
    logic [23:0] mul_acc_q;
    logic [7:0]  mul_b_q;

    // Secondary-only ATAPI state (never modified when act_ch_q == 0, no swap needed)
    logic [79:0] cdb_sr_q;
    logic [2:0]  cdb_cnt_q;
    logic        atapi_cdb_phase_q;
    logic [3:0]  sense_key_q;
    logic [7:0]  sense_asc_q;
    logic        cd_seen_host_q;
    logic        cd_ua_q;
    (* syn_encoding = "user" *) logic [2:0] atapi_tbl_q;
    logic        toc_msf_q;
    logic [7:0]  msf_min_q, msf_sec_q;

    // Multi-track TOC & Red Book CD-DA streaming state (Slot 4 / Secondary Master)
    localparam logic [31:0] CDDA_AUDIO_BLK = 32'h8000_0000;
    localparam logic [31:0] CDDA_TOC_BLK   = 32'hC000_0000;

    (* syn_encoding = "user" *)
    typedef enum logic [1:0] {
        CDDA_IDLE  = 2'd0,
        CDDA_PLAY  = 2'd1,
        CDDA_PAUSE = 2'd2,
        CDDA_DONE  = 2'd3
    } cdda_st_e;

    (* syn_encoding = "user" *)
    typedef enum logic [1:0] {
        BG4_IDLE     = 2'd0,
        BG4_WAIT_ACK = 2'd1,
        BG4_XFER     = 2'd2
    } bg4_st_e;

    cdda_st_e    cdda_state_q;
    logic [23:0] cdda_cur_lba_q;
    logic [23:0] cdda_end_lba_q;
    logic [2:0]  cdda_sub_q;
    logic        cdda_fetch_done_q;
    logic        cdda_flush_q;
    logic [15:0] cdda_l_lat_q;
    logic [7:0]  cdda_vol_l_q, cdda_vol_r_q;
    logic [3:0]  cdda_ch_l_q,  cdda_ch_r_q;

    bg4_st_e     bg4_st_q;
    logic        bg4_rd_q;

    logic [2:0]  dyn_step_q;
    (* syn_encoding = "user" *) logic [1:0] win_op_q;
    logic [10:0] dyn_alloc_w_q;
    logic        op_is_msel_q, msel_is10_q;

    wire [7:0] cdb_b0 = cdb_sr_q[7:0];
    wire [7:0] cdb_b1 = cdb_sr_q[15:8];
    wire [7:0] cdb_b2 = cdb_sr_q[23:16];
    wire [7:0] cdb_b3 = cdb_sr_q[31:24];
    wire [7:0] cdb_b4 = cdb_sr_q[39:32];
    wire [7:0] cdb_b5 = cdb_sr_q[47:40];
    wire [7:0] cdb_b6 = cdb_sr_q[55:48];
    wire [7:0] cdb_b7 = cdb_sr_q[63:56];
    wire [7:0] cdb_b8 = cdb_sr_q[71:64];
    wire [7:0] cdb_b9 = cdb_sr_q[79:72];

    wire        toc_ge_min   = (mul_a_q >= 24'd4500);
    wire        play_has_m   = (msf_min_q != 8'd0);
    wire        play_has_s   = (msf_sec_q != 8'd0);
    wire        msf_sub      = (fsm_q == ST_TOC_MSF) || (!play_has_m && !play_has_s);
    wire [23:0] msf_mag      = (fsm_q == ST_TOC_MSF)
                               ? (toc_ge_min ? 24'd4500 : 24'd75)
                               : (play_has_m ? 24'd4500 : (play_has_s ? 24'd75 : 24'd150));

    wire [29:0] cd_total_blks = cd_blks_q;
    wire        aud_is_cur    = ({cdb_b2, cdb_b3, cdb_b4, cdb_b5} == 32'hFFFF_FFFF);
    wire [23:0] aud_st_lba    = aud_is_cur ? cdda_cur_lba_q : {cdb_b3, cdb_b4, cdb_b5};
    wire [23:0] aud_plen      = (cdb_b0 == 8'h45) ? {8'd0, cdb_b7, cdb_b8} : {cdb_b7, cdb_b8, cdb_b9};
    wire [2:0]  cdda_low2     = {1'b0, cdda_cur_lba_q[1:0]} + {1'b0, cdda_sub_q[1:0]};

    // Single time-shared 30-bit adder/subtractor across mutually exclusive FSM states & CD-DA LBA
    logic [29:0] alu_a, alu_b;
    logic        alu_sub, alu_cin;
    wire  [24:0] alu_lo25 = {1'b0, alu_a[23:0]} + {1'b0, (alu_sub ? ~alu_b[23:0] : alu_b[23:0])} + {24'd0, alu_cin};
    wire  [5:0]  alu_hi6  = alu_a[29:24] + (alu_sub ? ~alu_b[29:24] : alu_b[29:24]) + {5'd0, alu_lo25[24]};
    wire  [24:0] msf_res  = alu_lo25;

    wire [15:0] sc_len_bytes = cdb_b0[6] ? {cdb_b7, cdb_b8} : {8'd0, cdb_b4};
    wire [10:0] sc_len_raw_w = {1'b0, sc_len_bytes[9:1]} + {10'd0, sc_len_bytes[0]};
    wire [10:0] sc_alloc_w   = (|sc_len_bytes[15:10]) ? 11'd512 : sc_len_raw_w;

    assign cdda_out.flush   = cdda_flush_q;
    assign cdda_out.playing = (cdda_state_q == CDDA_PLAY);
    assign cdda_out.push    = (bg4_st_q == BG4_XFER) && ide_blk_i[2].sd_buff_wr &&
                              ide_blk_i[2].sd_buff_addr[0] && (cdda_state_q == CDDA_PLAY) && !cdda_flush_q &&
                              ((cdda_sub_q != 3'd4) || (ide_blk_i[2].sd_buff_addr[7:1] < 7'd76));
    assign cdda_out.left    = cdda_l_lat_q;
    assign cdda_out.right   = ide_blk_i[2].sd_buff_dout;
    assign cdda_out.vol_l   = (cdda_ch_l_q[0] ? cdda_vol_l_q : (cdda_ch_l_q[1] ? cdda_vol_r_q : 8'h00));
    assign cdda_out.vol_r   = (cdda_ch_r_q[1] ? cdda_vol_r_q : (cdda_ch_r_q[0] ? cdda_vol_l_q : 8'h00));

    // Derived active-channel wires
    wire         sel_drv         = drv_head_q[4];
    wire [1:0]   sel_drv_abs     = {act_ch_q, sel_drv};
    wire         sel_is_atapi    = act_ch_q && !sel_drv;
    wire         sel_present     = drv_present_q[sel_drv_abs];
    wire         drv_present_m   = drv_present_q[{act_ch_q, 1'b0}];
    wire         ide_decode_en   = act_ch_q ? sec_decode_en : pri_decode_en;
    wire         atapi_cdb_eff   = act_ch_q && atapi_cdb_phase_q;
    wire [10:0]  fifo_idx_p1     = fifo_idx_q + 11'd1;
    wire [10:0]  fifo_idx_p2     = fifo_idx_q + 11'd2;
    wire [2:0]   hps_tgt_eff     = hps_tgt4_q ? 3'd4 : ((act_ch_q && (win_op_q == 2'd1)) ? 3'd2 : 3'd1);
    wire [15:0]  eng_fifo_rdata_q = act_ch_q ? fsec_rdata_q : fpri_rdata_q;
    wire         bm_can_run      = bm_cmd_q[0] && bm_master_en;
    wire [31:0]  cur_lba_inc     = cur_lba_q + 32'd1;

    // Engine-gated host I/O strobes
    wire eng_run    = (sw_st_q == SW_IDLE);
    wire ch_match   = (req_ch_q == act_ch_q);
    wire tf_valid   = eng_run && io_valid && req_is_tf_q && ch_match;
    wire bm_valid   = eng_run && io_valid && req_is_bm_q && ch_match;
    wire tf_we      = io_we;
    wire tf_is_ctl  = req_is_ctl_q;
    wire [2:0] tf_reg   = io_addr[2:0];
    wire [3:0] tf_be    = io_be;
    wire [31:0] tf_wdata = io_wdata;
    wire [7:0] tf_wbyte  = io_byte_w;
    wire       bm_we     = io_we;
    wire [2:0] bm_off    = io_addr[2:0];
    wire [3:0] bm_be     = io_be;
    wire [31:0] bm_wdata = io_wdata;

    wire       cmd_wr_cyc = tf_valid && tf_we && !tf_is_ctl && (tf_reg == 3'd7);
    assign     cmd_dec_b  = cmd_wr_cyc ? tf_wbyte : (cmd_pend_q ? cmd_byte_q : cdb_sr_q[7:0]);

    wire [2:0] dec_ata_act = cmd_dec_q[2:0];
    wire       dec_ata_wr  = cmd_dec_q[3];
    wire       dec_ata_dma = cmd_dec_q[4];
    wire       dec_ata_l48 = cmd_dec_q[5];
    wire [2:0] dec_ap_act  = cmd_dec_q[8:6];
    wire [2:0] dec_sc_act  = cmd_dec_q[11:9];
    wire [2:0] dec_sc_tbl  = {1'b0, cmd_dec_q[13:12]};
    wire [4:0] dec_sc_lim  = cmd_dec_q[18:14];
    wire       dec_sc_inq  = cmd_dec_q[19];

    // Swap & background CD-DA arbitration
    wire atapi_cdb_wait  = act_ch_q && (fsm_q == ST_PIO_WAIT) && op_is_atapi_q && bsy_q && !atapi_cdb_phase_q;
    wire oth_saved_rdy   = ch_saved_busy_q[~act_ch_q] && (act_ch_q || (bg4_st_q == BG4_IDLE));
    wire other_need_svc  = oth_saved_rdy || hps_done_q[~act_ch_q] ||
                           (ch_saved_dma_wait_q[~act_ch_q] && bm_master_en);
    wire eng_idle_or_wt  = (fsm_q == ST_IDLE) || (fsm_q == ST_PIO_WAIT) || (fsm_q == ST_DMA_WAIT_EN) ||
                           ((fsm_q == ST_HPS_RD_WAIT || fsm_q == ST_HPS_WR_WAIT) && !hps_done_q[act_ch_q]);
    wire swap_safe       = !cmd_pend_q &&
                           (eng_idle_or_wt || (fsm_q == ST_BM_RD_F0) || (fsm_q == ST_BM_MEM_RD));
    wire bm_rd_req       = req_is_bm_q && !io_we;
    wire cpu_need_swap   = io_valid && !ch_match && !bm_rd_req;
    wire bg_need_swap    = !io_valid && eng_idle_or_wt && other_need_svc;
    wire start_swap_now  = eng_run && swap_safe && (cpu_need_swap || bg_need_swap);

    wire sec_cdda_busy   = act_ch_q && (cmd_pend_q || atapi_cdb_phase_q || bsy_q);
    wire alu_busy_mul    = (fsm_q == ST_CHS_MUL1) || (fsm_q == ST_CHS_MUL2);
    wire bg4_launch_c    = (bg4_st_q == BG4_IDLE) && eng_run && !start_swap_now &&
                           !hps_active_q[1] && !hps_done_q[1] && !sec_cdda_busy && !alu_busy_mul &&
                           !cd_mount_ev_q && drv_present_q[2] && (cdda_state_q == CDDA_PLAY) &&
                           !cdda_fetch_done_q && !cdda_flush_q && cdda_need_data;

    always_comb begin
        alu_a   = cd_total_blks;
        alu_b   = 30'd1;
        alu_sub = 1'b1;
        alu_cin = 1'b1;
        if (bg4_launch_c) begin
            alu_a   = {6'd0, cdda_cur_lba_q};
            alu_b   = {8'd0, cdda_cur_lba_q[23:2]};
            alu_sub = 1'b0;
            alu_cin = cdda_low2[2] | cdda_sub_q[2];
        end else begin
            case (fsm_q)
                ST_TOC_MSF, ST_PLAY_TRK: begin
                    alu_a   = {6'd0, mul_a_q};
                    alu_b   = {6'd0, msf_mag};
                    alu_sub = msf_sub;
                    alu_cin = msf_sub;
                end
                ST_CHS_MUL1, ST_CHS_MUL2: begin
                    if (mul_b_q != 8'd0) begin
                        alu_a   = {6'd0, mul_acc_q};
                        alu_b   = {6'd0, mul_a_q};
                        alu_sub = 1'b0;
                        alu_cin = 1'b0;
                    end else begin
                        alu_a   = {22'd0, lba0_q};
                        alu_b   = 30'd1;
                        alu_sub = 1'b1;
                        alu_cin = 1'b1;
                    end
                end
                ST_WIN_POST: begin
                    alu_a   = {6'd0, cd_total_blks[23:0]};
                    alu_b   = 30'd150;
                    alu_sub = 1'b0;
                    alu_cin = 1'b0;
                end
                default: begin
                    if (dec_sc_act == SC_AUDIO) begin
                        alu_a   = {6'd0, aud_st_lba};
                        alu_b   = {6'd0, aud_plen};
                        alu_sub = 1'b0;
                        alu_cin = 1'b0;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 4. Context Swap & ATA Capacity RAM Mux (32x32 M10K: 0..10 ch0, 16..26 ch1, 28..31 cap)
    // -------------------------------------------------------------------------
    wire [2:0] mnt_ata_vec = {ide_blk_i[3].img_mounted, ide_blk_i[1].img_mounted, ide_blk_i[0].img_mounted};
    wire [2:0] cap_req_vec = mnt_ata_vec | cap_dirty_q;
    assign cap_wr_drv      = cap_req_vec[0] ? 2'd0 : (cap_req_vec[1] ? 2'd1 : 2'd3);
    assign cap_wr_commit   = eng_run && !por_rst && (|cap_req_vec);

    always_ff @(posedge clk_cpu) begin
        if (por_rst) begin
            drv_present_q <= 4'b0100;
            cd_mount_ev_q <= 1'b0;
            cd_blks_q     <= 30'd0;
            cap_dirty_q   <= 3'b111;
        end else begin
            automatic logic [2:0] nxt_dirty = cap_dirty_q | mnt_ata_vec;
            if (cap_wr_commit) begin
                if (cap_wr_drv == 2'd0)      nxt_dirty[0] = 1'b0;
                else if (cap_wr_drv == 2'd1) nxt_dirty[1] = 1'b0;
                else                         nxt_dirty[2] = 1'b0;
            end
            cap_dirty_q   <= nxt_dirty;
            cd_mount_ev_q <= ide_blk_i[2].img_mounted;
            for (int d = 0; d < 4; d = d + 1) begin
                if ((d != 2) && ide_blk_i[d].img_mounted) begin
                    drv_present_q[d] <= (ide_blk_i[d].img_size != 64'd0);
                end
            end
            drv_present_q[2] <= 1'b1;
            if (ide_blk_i[2].img_mounted) cd_blks_q <= ide_blk_i[2].img_size[40:11];
        end
    end

    always_comb begin
        ctx_we    = 1'b0;
        ctx_addr  = {3'b111, sel_drv_abs};
        ctx_wdata = 32'd0;

        if (sw_st_q == SW_INIT) begin
            ctx_we   = !rst;
            ctx_addr = {1'b1, sw_idx_q};
            case (sw_idx_q)
                4'd0:    ctx_wdata = 32'hA0EB_1401;
                4'd1:    ctx_wdata = 32'h0100_0100;
                4'd2:    ctx_wdata = {8'd63, 8'd63, 16'h0000};
                4'd3:    ctx_wdata = {8'd1, 8'd1, 8'd16, 8'd16};
                4'd10:   ctx_wdata = {17'd0, 11'd256, 4'd0};
                default: ctx_wdata = 32'd0;
            endcase
        end else if (sw_st_q == SW_SAVE) begin
            ctx_we   = 1'b1;
            ctx_addr = {act_ch_q, sw_idx_q};
            case (sw_idx_q)
                4'd0:    ctx_wdata = {drv_head_q, lba2_q, lba1_q, lba0_q};
                4'd1:    ctx_wdata = {err_reg_q, dev_ctl_q, scnt_q, feat_q};
                4'd2:    ctx_wdata = {drv_spt_q[1], drv_spt_q[0], lba0_prev_q, scnt_prev_q};
                4'd3:    ctx_wdata = {drv_multi_q[1], drv_multi_q[0], drv_heads_q[1], drv_heads_q[0]};
                4'd4:    ctx_wdata = 32'd0;
                4'd5:    ctx_wdata = {1'b0, bsy_q, drdy_q, dsc_q, drq_q, err_bit_q,
                                      op_is_dma_q, op_is_wr_q, op_is_atapi_q, prd_eot_q,
                                      prd_loaded_q, bm_is32_q, cmd_pend_q, cmd_byte_q,
                                      fsm_q, hps_sub_q, hps_tgt4_q, op_is_msel_q, 1'b0};
                4'd6:    ctx_wdata = cur_lba_q;
                4'd7:    ctx_wdata = {rem_blks_q, fifo_idx_q, 4'd0};
                4'd8:    ctx_wdata = {prd_ptr_q, 6'd0};
                4'd9:    ctx_wdata = {buf_addr_q, 5'd0};
                default: ctx_wdata = {buf_rem_q, fifo_lim_q, 4'd0};
            endcase
        end else if ((sw_st_q == SW_LOAD_R0) || (sw_st_q == SW_LOAD)) begin
            ctx_addr = {act_ch_q, sw_idx_q};
        end else if (cap_wr_commit) begin
            ctx_we    = 1'b1;
            ctx_addr  = {3'b111, cap_wr_drv};
            ctx_wdata = ide_blk_i[cap_wr_drv].img_size[40:9];
        end
    end

    // -------------------------------------------------------------------------
    // 5. Shared Single-Port IDENTIFY & ATAPI Response Generator
    // -------------------------------------------------------------------------
    wire [31:0]  sel_cap_c     = ctx_rdata_q;
    wire [16:0]  id_cyl_raw_c  = {1'b0, sel_cap_c[25:10]} + {7'd0, sel_cap_c[25:16]};
    wire [4:0]   atapi_rom_idx = ((atapi_tbl_q == 3'd7) && !toc_msf_q) ? {1'b1, fifo_idx_q[3:0]} : fifo_idx_q[4:0];
    wire [8:0]   id_rom_addr   = (fsm_q == ST_ATAPI_FILL) ? {1'b1, atapi_tbl_q, atapi_rom_idx}
                                                          : {1'b0, sel_is_atapi, fifo_idx_q[6:0]};
    logic [15:0] id_cyl_chs_q;

    always_ff @(posedge clk_cpu) begin
        id_rom_q     <= id_rom[id_rom_addr];
        id_cyl_chs_q <= (sel_cap_c[31:10] == 22'd0) ? 16'd1 :
                        ((|sel_cap_c[31:26] || (id_cyl_raw_c > 17'd16383)) ? 16'd16383 : id_cyl_raw_c[15:0]);
    end

    logic [15:0] fill_rom_word;
    always_comb begin
        fill_rom_word = id_rom_q;
        if (fsm_q == ST_ID_FILL) begin
            if (fifo_idx_q[7]) begin
                fill_rom_word = 16'h0000;
            end else if (!sel_is_atapi) begin
                case (fifo_idx_q[6:0])
                    7'd1, 7'd54:          fill_rom_word = id_cyl_chs_q;
                    7'd55:                fill_rom_word = {8'd0, drv_heads_q[sel_drv]};
                    7'd56:                fill_rom_word = {8'd0, drv_spt_q[sel_drv]};
                    7'd57, 7'd60, 7'd100: fill_rom_word = sel_cap_c[15:0];
                    7'd58, 7'd101:        fill_rom_word = sel_cap_c[31:16];
                    7'd59:                fill_rom_word = (drv_multi_q[sel_drv] != 8'd0) ? {8'h01, drv_multi_q[sel_drv]} : 16'h0000;
                    7'd61:                fill_rom_word = {4'd0, sel_cap_c[27:16]};
                    default: ;
                endcase
            end
        end else begin
            case ({atapi_tbl_q, atapi_rom_idx})
                8'h20: fill_rom_word = {mul_a_q[23:16], 2'b00, msf_sec_q[5:0]};
                8'h21: fill_rom_word = {mul_a_q[7:0], mul_a_q[15:8]};
                8'h45: fill_rom_word = toc_msf_q ? 16'h0002 : 16'h0000;
                8'h48: fill_rom_word = toc_msf_q ? {msf_min_q, 8'h00} : {cd_total_blks[23:16], 2'b00, cd_total_blks[29:24]};
                8'h49: fill_rom_word = toc_msf_q ? {mul_a_q[7:0], msf_sec_q} : {cd_total_blks[7:0], cd_total_blks[15:8]};
                8'h61: fill_rom_word = {12'h000, sense_key_q};
                8'h66: fill_rom_word = {8'h00, sense_asc_q};
                8'hE7, 8'hF5: fill_rom_word = (msf_min_q[1:0] == 2'd1) ? 16'h0000 : 16'h4B00;
                8'hE8, 8'hF6: fill_rom_word = (msf_min_q[1:0] == 2'd1) ? 16'hFF0F :
                                              (msf_min_q[1:0] == 2'd2) ? 16'hFF01 : {cdda_vol_l_q, 4'h0, cdda_ch_l_q};
                8'hE9, 8'hF7: fill_rom_word = (msf_min_q[1:0] == 2'd1) ? 16'hFF0F :
                                              (msf_min_q[1:0] == 2'd2) ? 16'hFF02 : {cdda_vol_r_q, 4'h0, cdda_ch_r_q};
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 6. HPS Block Outputs, Dual FIFO Port Muxes & Direct DMA Output
    // -------------------------------------------------------------------------
    always_comb begin
        for (int d = 0; d < 4; d = d + 1) begin
            ide_blk_o[d]             = BLK_HPS_O_IDLE;
            ide_blk_o[d].sd_lba      = hps_lba_q[d[1]];
            ide_blk_o[d].sd_blk_cnt  = 6'd0;
            ide_blk_o[d].sd_rd       = hps_rd_q[d] || ((d == 2) && bg4_rd_q);
            ide_blk_o[d].sd_wr       = hps_wr_q[d];
            ide_blk_o[d].sd_buff_din = d[1] ? fsec_rdata_q : fpri_rdata_q;
        end
    end

    logic [9:0]  eng_fifo_addr;
    logic        eng_fifo_we;
    logic [15:0] eng_fifo_wdata;

    always_comb begin
        automatic logic [7:0] ast = (cdda_state_q == CDDA_PLAY)  ? 8'h11 :
                                    (cdda_state_q == CDDA_PAUSE) ? 8'h12 :
                                    (cdda_state_q == CDDA_DONE)  ? 8'h13 : 8'h15;
        eng_fifo_addr = fifo_idx_q[9:0];
        eng_fifo_we   = 1'b0;

        case (fsm_q)
            ST_WIN_POST:                                     eng_fifo_wdata = {ast, 8'h00};
            ST_PIO_WAIT:                                     eng_fifo_wdata = tf_wdata[15:0];
            ST_ID_FILL, ST_ATAPI_FILL, ST_PIO_WR1, ST_BM_WR_F1: eng_fifo_wdata = tmp16_q;
            default:                                         eng_fifo_wdata = buf_addr_q[1] ? dma_rdata[31:16] : dma_rdata[15:0];
        endcase

        if (eng_run) begin
            case (fsm_q)
                ST_ID_FILL, ST_ATAPI_FILL: begin
                    eng_fifo_we = fill_phase_q[1];
                end
                ST_WIN_POST: begin
                    if ((win_op_q == 2'd2) && (dyn_step_q == 3'd2) && fill_phase_q[0]) begin
                        eng_fifo_we = 1'b1;
                    end
                end
                ST_MSEL_PARSE: begin
                    eng_fifo_addr = fifo_idx_q[9:0];
                end
                ST_PIO_WAIT: begin
                    if (tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && tf_we && drq_q && !atapi_cdb_eff && op_is_wr_q) begin
                        eng_fifo_we = 1'b1;
                    end
                end
                ST_PIO_RD0, ST_BM_RD_F1, ST_BM_MEM_WR: begin
                    eng_fifo_addr = fifo_idx_p1[9:0];
                end
                ST_PIO_WR1, ST_BM_WR_F1: begin
                    eng_fifo_we = !atapi_cdb_eff;
                end
                ST_BM_MEM_RDW: begin
                    if (dma_rvalid) begin
                        eng_fifo_we = 1'b1;
                    end
                end
                default: ;
            endcase
        end

        // Primary FIFO: always serves background HPS when ch0 sd_ack is active, else engine when act_ch_q==0
        if (hps_active_q[0] && ide_blk_i[{1'b0, hps_drv_q[0]}].sd_ack) begin
            fpri_addr  = ide_blk_i[{1'b0, hps_drv_q[0]}].sd_buff_addr[7:0];
            fpri_we    = hps_is_rd_q[0] && ide_blk_i[{1'b0, hps_drv_q[0]}].sd_buff_wr;
            fpri_wdata = ide_blk_i[{1'b0, hps_drv_q[0]}].sd_buff_dout;
        end else begin
            fpri_addr  = eng_fifo_addr[7:0];
            fpri_we    = !act_ch_q && eng_fifo_we;
            fpri_wdata = eng_fifo_wdata;
        end

        // Secondary FIFO: always serves background HPS when ch1 sd_ack is active, else engine when act_ch_q==1
        if (hps_active_q[1] && ide_blk_i[{1'b1, hps_drv_q[1]}].sd_ack) begin
            fsec_addr  = {hps_sub_ch1_q, ide_blk_i[{1'b1, hps_drv_q[1]}].sd_buff_addr[7:0]};
            fsec_we    = hps_is_rd_q[1] && ide_blk_i[{1'b1, hps_drv_q[1]}].sd_buff_wr;
            fsec_wdata = ide_blk_i[{1'b1, hps_drv_q[1]}].sd_buff_dout;
        end else begin
            fsec_addr  = eng_fifo_addr;
            fsec_we    = act_ch_q && eng_fifo_we;
            fsec_wdata = eng_fifo_wdata;
        end
    end

    always_comb begin
        dma_valid = 1'b0;
        dma_we    = 1'b0;
        dma_addr  = 32'd0;
        dma_wdata = 32'd0;
        dma_be    = 4'b0000;

        if (eng_run && !start_swap_now) begin
            case (fsm_q)
                ST_BM_PRD0, ST_BM_PRD1: begin
                    dma_valid = 1'b1;
                    dma_addr  = {4'd0, prd_ptr_q, 2'b00};
                    dma_be    = 4'b1111;
                end
                ST_BM_MEM_WR: begin
                    dma_valid = 1'b1;
                    dma_we    = 1'b1;
                    dma_addr  = {4'd0, buf_addr_q[27:2], 2'b00};
                    if (bm_is32_q) begin
                        dma_be    = 4'b1111;
                        dma_wdata = {eng_fifo_rdata_q, tmp16_q};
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
    end

    logic        bm_step_is32;
    logic [10:0] bm_next_fidx;
    logic [16:0] bm_next_brem;
    logic [27:1] bm_next_badr;
    logic        bm_next_can32;
    logic        bm_fidx_done;
    logic        bm_brem_zero;

    always_comb begin
        bm_step_is32  = bm_is32_q;
        bm_next_fidx  = (fsm_q == ST_BM_WR_F1) ? fifo_idx_p1 : (bm_step_is32 ? fifo_idx_p2 : fifo_idx_p1);
        bm_next_brem  = buf_rem_q  - (bm_step_is32 ? 17'd4 : 17'd2);
        bm_next_badr  = buf_addr_q + (bm_step_is32 ? 27'd2 : 27'd1);
        bm_fidx_done  = (bm_next_fidx >= fifo_lim_q);
        bm_brem_zero  = (bm_next_brem == 17'd0);
        bm_next_can32 = !bm_next_badr[1] && (|bm_next_brem[16:2]) && ((bm_next_fidx + 11'd1) < fifo_lim_q);
    end

    // -------------------------------------------------------------------------
    // 7. Host Readback & Ready Logic
    // -------------------------------------------------------------------------
    wire tf_data_rd_hit = tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && !tf_we && (fsm_q == ST_PIO_WAIT) && drq_q && !op_is_wr_q;
    wire tf_data_wr_hit = tf_valid && !tf_is_ctl && (tf_reg == 3'd0) && tf_we && (fsm_q == ST_PIO_WAIT) && drq_q && (op_is_wr_q || atapi_cdb_eff);
    wire tf_is_pio_rd   = (fsm_q == ST_PIO_RD0) || (fsm_q == ST_PIO_RD1);
    wire [31:0] tf_pio_rdata = (fsm_q == ST_PIO_RD1) ? {eng_fifo_rdata_q, tmp16_q} : {16'h0000, eng_fifo_rdata_q};
    wire [7:0]  status_byte  = {bsy_q, drdy_q, 1'b0, dsc_q, drq_q, 1'b0, 1'b0, err_bit_q};

    logic        tf_ready;
    logic [7:0]  tf_rbyte;
    logic [31:0] bm_rdata, ide_reg_rdata_comb;
    wire         settle_hold = (sw_st_q == SW_SETTLE) && io_valid;
    wire         r_is_ctl    = settle_hold ? req_is_ctl_q : (sel_pri_ctl || sel_sec_ctl);
    wire         r_is_bm     = settle_hold ? req_is_bm_q  : (sel_bm_pri || sel_bm_sec);
    wire         r_bm_oth    = settle_hold ? (req_ch_q != act_ch_q) : (sel_bm_sec != act_ch_q);

    always_comb begin
        tf_ready = 1'b1;
        if (cmd_pend_q || tf_data_rd_hit)           tf_ready = 1'b0;
        else if (fsm_q == ST_PIO_RD0)               tf_ready = !pio_is32_q;
        else if (fsm_q == ST_PIO_RD1)               tf_ready = 1'b1;
        else if (tf_data_wr_hit && (tf_be == 4'b1111)) tf_ready = 1'b0;
        else if (fsm_q == ST_PIO_WR1)               tf_ready = 1'b1;

        if (!sel_present) begin
            tf_rbyte = 8'h00;
        end else if (r_is_ctl) begin
            tf_rbyte = status_byte;
        end else begin
            case (io_addr[2:0])
                3'd0:    tf_rbyte = 8'h00;
                3'd1:    tf_rbyte = err_reg_q;
                3'd2:    tf_rbyte = scnt_q;
                3'd3:    tf_rbyte = lba0_q;
                3'd4:    tf_rbyte = lba1_q;
                3'd5:    tf_rbyte = lba2_q;
                3'd6:    tf_rbyte = drv_head_q;
                default: tf_rbyte = status_byte;
            endcase
        end

        bm_rdata           = io_addr[2] ? {4'd0, (r_bm_oth ? bm_prdt_oth_q : bm_prdt_q), 2'b00}
                                        : {8'h00, (r_bm_oth ? bm_sts_oth_q  : bm_sts_q),  8'h00, (r_bm_oth ? bm_cmd_oth_q : bm_cmd_q)};
        ide_reg_rdata_comb = r_is_bm ? bm_rdata : {4{tf_rbyte}};

        if (io_valid && bm_rd_req)
            io_ready = 1'b1;
        else if (!eng_run || (io_valid && !ch_match))
            io_ready = 1'b0;
        else
            io_ready = req_is_tf_q ? tf_ready : 1'b1;

        io_rdata = (eng_run && ch_match && req_is_pio_q && tf_is_pio_rd) ? tf_pio_rdata : ide_reg_rdata_q;
    end

    // -------------------------------------------------------------------------
    // 8. Main Sequential Control (Background HPS, Swap FSM & Active Engine)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            sw_st_q             <= SW_INIT;
            sw_idx_q            <= 4'd0;
            act_ch_q            <= 1'b0;
            ch_saved_busy_q     <= 2'b00;
            ch_saved_dma_wait_q <= 2'b00;

            req_ch_q            <= 1'b0;
            req_is_tf_q         <= 1'b0;
            req_is_ctl_q        <= 1'b0;
            req_is_bm_q         <= 1'b0;
            req_is_pio_q        <= 1'b0;

            irq_ch_q            <= 2'b00;
            nien_ch_q           <= 2'b00;
            hps_rd_q            <= 4'b0000;
            hps_wr_q            <= 4'b0000;
            hps_drv_q           <= 2'b00;
            hps_sub_ch1_q       <= 2'd0;
            hps_active_q        <= 2'b00;
            hps_is_rd_q         <= 2'b00;
            hps_ack_seen_q      <= 2'b00;
            hps_done_q          <= 2'b00;

            // Active engine starts loaded with Primary (ch0) reset defaults
            drv_multi_q[0] <= 8'd1;  drv_multi_q[1] <= 8'd1;
            drv_heads_q[0] <= 8'd16; drv_heads_q[1] <= 8'd16;
            drv_spt_q[0]   <= 8'd63; drv_spt_q[1]   <= 8'd63;

            feat_q       <= 8'h00;
            scnt_q       <= 8'h01; scnt_prev_q <= 8'h00;
            lba0_q       <= 8'h01; lba0_prev_q <= 8'h00;
            lba1_q       <= 8'h00;
            lba2_q       <= 8'h00;
            drv_head_q   <= 8'hA0;
            dev_ctl_q    <= 8'h00;
            err_reg_q    <= 8'h01;

            bsy_q        <= 1'b0;
            drdy_q       <= 1'b1;
            dsc_q        <= 1'b1;
            drq_q        <= 1'b0;
            err_bit_q    <= 1'b0;

            cdb_cnt_q         <= 3'd0;
            atapi_cdb_phase_q <= 1'b0;
            sense_key_q       <= 4'h0;
            sense_asc_q       <= 8'h00;
            cd_seen_host_q    <= 1'b0;
            cd_ua_q           <= 1'b0;
            atapi_tbl_q       <= 3'd0;
            toc_msf_q         <= 1'b0;

            bm_cmd_q     <= 8'h00; bm_cmd_oth_q  <= 8'h00;
            bm_sts_q     <= 8'h60; bm_sts_oth_q  <= 8'h60;
            bm_prdt_q    <= 26'd0; bm_prdt_oth_q <= 26'd0;

            fsm_q         <= ST_IDLE;
            op_is_dma_q   <= 1'b0;
            op_is_wr_q    <= 1'b0;
            op_is_atapi_q <= 1'b0;
            rem_blks_q    <= 17'd0;
            hps_sub_q     <= 3'd0;
            hps_tgt4_q    <= 1'b0;
            fifo_idx_q    <= 11'd0;
            fifo_lim_q    <= 11'd256;
            fill_phase_q  <= 2'd0;
            pio_is32_q    <= 1'b0;
            cmd_pend_q    <= 1'b0;

            prd_eot_q    <= 1'b0;
            prd_loaded_q <= 1'b0;
            bm_is32_q    <= 1'b0;

            cdda_state_q      <= CDDA_IDLE;
            cdda_cur_lba_q    <= 24'd0;
            cdda_sub_q        <= 3'd0;
            cdda_fetch_done_q <= 1'b0;
            cdda_flush_q      <= 1'b1;
            cdda_vol_l_q      <= 8'hFF;
            cdda_vol_r_q      <= 8'hFF;
            cdda_ch_l_q       <= 4'h1;
            cdda_ch_r_q       <= 4'h2;

            bg4_st_q          <= BG4_IDLE;
            bg4_rd_q          <= 1'b0;

            dyn_step_q        <= 3'd0;
            win_op_q          <= 2'd0;
            op_is_msel_q      <= 1'b0;
            msel_is10_q       <= 1'b0;
        end else begin
            cdda_flush_q <= 1'b0;

            if (cd_mount_ev_q) begin
                cdda_state_q      <= CDDA_IDLE;
                cdda_cur_lba_q    <= 24'd0;
                cdda_fetch_done_q <= 1'b0;
                cdda_flush_q      <= 1'b1;
                if (cd_seen_host_q && (cd_blks_q != 30'd0)) begin
                    cd_ua_q     <= 1'b1;
                    sense_key_q <= 4'h6;
                    sense_asc_q <= 8'h28;
                end else if (cd_blks_q == 30'd0) begin
                    cd_ua_q     <= 1'b0;
                    sense_key_q <= 4'h2;
                    sense_asc_q <= 8'h3A;
                end
            end else if ((cdda_state_q == CDDA_PLAY) && cdda_fetch_done_q &&
                         (bg4_st_q == BG4_IDLE) && cdda_fifo_empty) begin
                cdda_state_q <= CDDA_DONE;
            end

            // Background Slot-4 Red Book CD-DA sub-block streamer
            case (bg4_st_q)
                BG4_IDLE: begin
                    if (bg4_launch_c) begin
                        bg4_st_q     <= BG4_WAIT_ACK;
                        bg4_rd_q     <= 1'b1;
                        hps_lba_q[1] <= {5'b10000, alu_lo25, cdda_low2[1:0]};
                    end
                end

                BG4_WAIT_ACK: begin
                    if (ide_blk_i[2].sd_ack) begin
                        bg4_rd_q <= 1'b0;
                        bg4_st_q <= BG4_XFER;
                    end
                end

                BG4_XFER: begin
                    if (ide_blk_i[2].sd_buff_wr) begin
                        if (!ide_blk_i[2].sd_buff_addr[0])
                            cdda_l_lat_q <= ide_blk_i[2].sd_buff_dout;
                    end else if (!ide_blk_i[2].sd_ack) begin
                        bg4_st_q <= BG4_IDLE;
                        if ((cdda_state_q == CDDA_PLAY) && !cdda_flush_q) begin
                            if (cdda_sub_q < 3'd4) begin
                                cdda_sub_q <= cdda_sub_q + 3'd1;
                            end else begin
                                automatic logic [23:0] cdda_lba_inc = cdda_cur_lba_q + 24'd1;
                                cdda_sub_q     <= 3'd0;
                                cdda_cur_lba_q <= cdda_lba_inc;
                                if (cdda_lba_inc >= cdda_end_lba_q)
                                    cdda_fetch_done_q <= 1'b1;
                            end
                        end
                    end
                end

                default: bg4_st_q <= BG4_IDLE;
            endcase
            // Capture host I/O decode metadata during !io_valid (H_IO_DEC)
            if (!io_valid) begin
                req_ch_q     <= sel_sec_tf || sel_sec_ctl || sel_bm_sec;
                req_is_tf_q  <= sel_pri_tf || sel_pri_ctl || sel_sec_tf || sel_sec_ctl;
                req_is_ctl_q <= sel_pri_ctl || sel_sec_ctl;
                req_is_bm_q  <= sel_bm_pri || sel_bm_sec;
                req_is_pio_q <= sel_pri_tf || sel_sec_tf;
                if ((sw_st_q == SW_IDLE) || ((sel_bm_pri || sel_bm_sec) && !io_we))
                    ide_reg_rdata_q <= ide_reg_rdata_comb;
            end

            // Always-live background HPS handshake watcher for both channels
            for (int c = 0; c < 2; c = c + 1) begin
                if (hps_active_q[c]) begin
                    automatic logic [1:0] dc = {c[0], hps_drv_q[c]};
                    if (!hps_ack_seen_q[c]) begin
                        if (ide_blk_i[dc].sd_ack) begin
                            hps_rd_q[dc]      <= 1'b0;
                            hps_wr_q[dc]      <= 1'b0;
                            hps_ack_seen_q[c] <= 1'b1;
                        end
                    end else if (!ide_blk_i[dc].sd_ack) begin
                        hps_active_q[c] <= 1'b0;
                        hps_done_q[c]   <= 1'b1;
                    end
                end
            end

            // Context Swap FSM (ch1 defaults pre-written into ctx_ram[16..26] during SW_INIT)
            case (sw_st_q)
                SW_INIT: begin
                    if (sw_idx_q == 4'd10) begin
                        sw_idx_q <= 4'd0;
                        sw_st_q  <= SW_IDLE;
                    end else begin
                        sw_idx_q <= sw_idx_q + 4'd1;
                    end
                end

                SW_SAVE: begin
                    if (sw_idx_q == 4'd10) begin
                        act_ch_q      <= ~act_ch_q;
                        bm_cmd_q      <= bm_cmd_oth_q;  bm_cmd_oth_q  <= bm_cmd_q;
                        bm_sts_q      <= bm_sts_oth_q;  bm_sts_oth_q  <= bm_sts_q;
                        bm_prdt_q     <= bm_prdt_oth_q; bm_prdt_oth_q <= bm_prdt_q;
                        sw_idx_q      <= 4'd0;
                        sw_st_q       <= SW_LOAD_R0;
                    end else begin
                        sw_idx_q <= sw_idx_q + 4'd1;
                    end
                end

                SW_LOAD_R0: begin
                    sw_idx_q <= 4'd1;
                    sw_st_q  <= SW_LOAD;
                end

                SW_LOAD: begin
                    case (sw_idx_q - 4'd1)
                        4'd0:  {drv_head_q, lba2_q, lba1_q, lba0_q} <= ctx_rdata_q;
                        4'd1:  {err_reg_q, dev_ctl_q, scnt_q, feat_q} <= ctx_rdata_q;
                        4'd2:  {drv_spt_q[1], drv_spt_q[0], lba0_prev_q, scnt_prev_q} <= ctx_rdata_q;
                        4'd3:  {drv_multi_q[1], drv_multi_q[0], drv_heads_q[1], drv_heads_q[0]} <= ctx_rdata_q;
                        4'd4:  ;
                        4'd5:  begin
                            bsy_q         <= ctx_rdata_q[30];
                            drdy_q        <= ctx_rdata_q[29];
                            dsc_q         <= ctx_rdata_q[28];
                            drq_q         <= ctx_rdata_q[27];
                            err_bit_q     <= ctx_rdata_q[26];
                            op_is_dma_q   <= ctx_rdata_q[25];
                            op_is_wr_q    <= ctx_rdata_q[24];
                            op_is_atapi_q <= ctx_rdata_q[23];
                            prd_eot_q     <= ctx_rdata_q[22];
                            prd_loaded_q  <= ctx_rdata_q[21];
                            bm_is32_q     <= ctx_rdata_q[20];
                            cmd_pend_q    <= ctx_rdata_q[19];
                            cmd_byte_q    <= ctx_rdata_q[18:11];
                            fsm_q         <= ide_fsm_e'(ctx_rdata_q[10:6]);
                            hps_sub_q     <= ctx_rdata_q[5:3];
                            hps_tgt4_q    <= ctx_rdata_q[2];
                            op_is_msel_q  <= ctx_rdata_q[1];
                        end
                        4'd6:  cur_lba_q <= ctx_rdata_q;
                        4'd7:  {rem_blks_q, fifo_idx_q} <= ctx_rdata_q[31:4];
                        4'd8:  prd_ptr_q <= ctx_rdata_q[31:6];
                        4'd9:  buf_addr_q <= ctx_rdata_q[31:5];
                        4'd10: {buf_rem_q, fifo_lim_q} <= ctx_rdata_q[31:4];
                        default: ;
                    endcase
                    if (sw_idx_q == 4'd11) begin
                        sw_st_q <= SW_SETTLE;
                    end else begin
                        sw_idx_q <= sw_idx_q + 4'd1;
                    end
                end

                SW_SETTLE: begin
                    ide_reg_rdata_q <= ide_reg_rdata_comb;
                    sw_st_q         <= SW_IDLE;
                end

                SW_IDLE: begin
                    if (start_swap_now) begin
                        ch_saved_busy_q[act_ch_q]     <= (fsm_q == ST_BM_RD_F0) || (fsm_q == ST_BM_MEM_RD) || atapi_cdb_wait;
                        ch_saved_dma_wait_q[act_ch_q] <= (fsm_q == ST_DMA_WAIT_EN) && bm_cmd_q[0];
                        sw_idx_q                      <= 4'd0;
                        sw_st_q                       <= SW_SAVE;
                    end else begin
                        // Active channel execution
                        if (bm_valid && bm_we && bm_io_en) begin
                            if (!bm_off[2]) begin
                                if (bm_be[0]) begin
                                    bm_cmd_q <= {4'h0, bm_wdata[3], 2'b00, bm_wdata[0]};
                                    if (bm_wdata[0] && !bm_cmd_q[0]) begin
                                        bm_sts_q[0]  <= 1'b1;
                                        prd_ptr_q    <= bm_prdt_q;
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
                            irq_ch_q[act_ch_q] <= 1'b0;
                        end

                        if (tf_valid && tf_we && ide_decode_en && !cmd_pend_q) begin
                            if (tf_is_ctl) begin
                                dev_ctl_q           <= tf_wbyte;
                                nien_ch_q[act_ch_q] <= tf_wbyte[1];
                                if (tf_wbyte[2]) begin
                                    fsm_q                         <= ST_IDLE;
                                    hps_rd_q[{act_ch_q, 1'b0}]    <= 1'b0;
                                    hps_rd_q[{act_ch_q, 1'b1}]    <= 1'b0;
                                    hps_wr_q[{act_ch_q, 1'b0}]    <= 1'b0;
                                    hps_wr_q[{act_ch_q, 1'b1}]    <= 1'b0;
                                    hps_active_q[act_ch_q]        <= 1'b0;
                                    hps_ack_seen_q[act_ch_q]      <= 1'b0;
                                    hps_done_q[act_ch_q]          <= 1'b0;
                                    bsy_q                         <= 1'b0;
                                    drq_q                         <= 1'b0;
                                    err_bit_q                     <= 1'b0;
                                    irq_ch_q[act_ch_q]            <= 1'b0;
                                    if (act_ch_q) atapi_cdb_phase_q <= 1'b0;
                                    drv_head_q                    <= 8'hA0;
                                    err_reg_q                     <= 8'h01;
                                    scnt_q                        <= 8'h01;
                                    lba0_q                        <= 8'h01;
                                    lba1_q                        <= act_ch_q ? 8'h14 : 8'h00;
                                    lba2_q                        <= act_ch_q ? 8'hEB : 8'h00;
                                    drdy_q                        <= !act_ch_q && drv_present_m;
                                    dsc_q                         <= !act_ch_q && drv_present_m;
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
                                        if (!drv_present_q[{act_ch_q, tf_wbyte[4]}]) err_bit_q <= 1'b0;
                                        if (act_ch_q && !tf_wbyte[4]) begin
                                            drdy_q <= 1'b0;
                                        end else begin
                                            drdy_q <= drv_present_q[{act_ch_q, tf_wbyte[4]}];
                                            dsc_q  <= drv_present_q[{act_ch_q, tf_wbyte[4]}];
                                        end
                                    end
                                    3'd7: begin
                                        irq_ch_q[act_ch_q] <= 1'b0;
                                        err_bit_q          <= 1'b0;
                                        err_reg_q          <= 8'h00;
                                        drq_q              <= 1'b0;
                                        if (act_ch_q) atapi_cdb_phase_q <= 1'b0;
                                        op_is_atapi_q      <= 1'b0;
                                        if (tf_wbyte == 8'hA0) op_is_msel_q <= 1'b0;
                                        if (!sel_present) begin
                                            bsy_q <= 1'b0;
                                            if (tf_wbyte == 8'h90) begin
                                                err_reg_q <= 8'h01;
                                                scnt_q    <= 8'h01;
                                                lba0_q    <= 8'h01;
                                                lba1_q    <= act_ch_q ? 8'h14 : 8'h00;
                                                lba2_q    <= act_ch_q ? 8'hEB : 8'h00;
                                                if (drv_present_m) irq_ch_q[act_ch_q] <= 1'b1;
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
                            if (!act_ch_q || (bg4_st_q == BG4_IDLE)) begin
                                cmd_pend_q <= 1'b0;
                                if (sel_is_atapi) begin
                                    case (dec_ap_act)
                                        AP_SRST: begin
                                            bsy_q <= 1'b0; drdy_q <= 1'b0; drq_q <= 1'b0;
                                            err_reg_q <= 8'h01; scnt_q <= 8'h01; lba0_q <= 8'h01;
                                            lba1_q <= 8'h14; lba2_q <= 8'hEB; fsm_q <= ST_IDLE;
                                        end
                                        AP_ID: begin
                                            bsy_q <= 1'b1; op_is_wr_q <= 1'b0; op_is_dma_q <= 1'b0;
                                            rem_blks_q <= 17'd0; fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd256;
                                            fill_phase_q <= 2'd0; fsm_q <= ST_ID_FILL;
                                        end
                                        AP_PKT: begin
                                            bsy_q <= 1'b0; drq_q <= 1'b1; scnt_q <= 8'h01;
                                            cdb_cnt_q <= 3'd0; atapi_cdb_phase_q <= 1'b1;
                                            op_is_atapi_q <= 1'b1; op_is_dma_q <= feat_q[0];
                                            op_is_wr_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                        end
                                        AP_NOP: begin bsy_q <= 1'b0; irq_ch_q[act_ch_q] <= 1'b1; end
                                        default: begin
                                            bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04;
                                            scnt_q <= 8'h01; lba0_q <= 8'h01; lba1_q <= 8'h14; lba2_q <= 8'hEB;
                                            irq_ch_q[act_ch_q] <= 1'b1;
                                        end
                                    endcase
                                end else begin
                                    case (dec_ata_act)
                                        ATA_ID: begin
                                            bsy_q <= 1'b1; op_is_wr_q <= 1'b0; op_is_dma_q <= 1'b0;
                                            rem_blks_q <= 17'd0; fifo_idx_q <= 11'd0; fifo_lim_q <= 11'd256;
                                            fill_phase_q <= 2'd0; fsm_q <= ST_ID_FILL;
                                        end
                                        ATA_XFER: begin
                                            op_is_wr_q   <= dec_ata_wr;
                                            op_is_dma_q  <= dec_ata_dma;
                                            prd_loaded_q <= 1'b0;
                                            prd_ptr_q    <= bm_prdt_q;
                                            rem_blks_q   <= dec_ata_l48
                                                            ? (({scnt_prev_q, scnt_q} == 16'd0) ? 17'd65536 : {1'b0, scnt_prev_q, scnt_q})
                                                            : ((scnt_q == 8'd0) ? 17'd256 : {9'd0, scnt_q});
                                            hps_sub_q    <= 3'd0;
                                            hps_tgt4_q   <= 1'b0;
                                            fifo_lim_q   <= 11'd256;
                                            if (dec_ata_wr) fifo_idx_q <= 11'd0;
                                            if (dec_ata_l48 || drv_head_q[6]) begin
                                                cur_lba_q <= dec_ata_l48
                                                             ? {lba0_prev_q, lba2_q, lba1_q, lba0_q}
                                                             : {4'd0, drv_head_q[3:0], lba2_q, lba1_q, lba0_q};
                                                if (!dec_ata_wr) begin
                                                    bsy_q <= 1'b1;
                                                    fsm_q <= dec_ata_dma ? (bm_can_run ? ST_HPS_RD : ST_DMA_WAIT_EN) : ST_HPS_RD;
                                                end else if (dec_ata_dma) begin
                                                    bsy_q <= 1'b1;
                                                    fsm_q <= bm_can_run ? ST_BM_PRD0 : ST_DMA_WAIT_EN;
                                                end else begin
                                                    bsy_q <= 1'b0; drq_q <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                                end
                                            end else begin
                                                bsy_q     <= 1'b1;
                                                mul_acc_q <= {20'd0, drv_head_q[3:0]};
                                                mul_a_q   <= {8'd0, lba2_q, lba1_q};
                                                mul_b_q   <= drv_heads_q[sel_drv];
                                                fsm_q     <= ST_CHS_MUL1;
                                            end
                                        end
                                        ATA_MULT: begin
                                            if (scnt_q <= 8'd1) begin
                                                drv_multi_q[sel_drv] <= scnt_q;
                                                bsy_q <= 1'b0; drdy_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                            end else begin
                                                bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04; irq_ch_q[act_ch_q] <= 1'b1;
                                            end
                                        end
                                        ATA_INIT: begin
                                            drv_heads_q[sel_drv] <= {4'd0, drv_head_q[3:0]} + 8'd1;
                                            drv_spt_q[sel_drv]   <= (scnt_q == 8'd0) ? 8'd63 : scnt_q;
                                            bsy_q <= 1'b0; drdy_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                        end
                                        ATA_DIAG: begin
                                            err_reg_q <= 8'h01; scnt_q <= 8'h01; lba0_q <= 8'h01;
                                            lba1_q <= 8'h00; lba2_q <= 8'h00;
                                            bsy_q <= 1'b0; drdy_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                        end
                                        ATA_NOP: begin
                                            bsy_q <= 1'b0; drdy_q <= 1'b1; dsc_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                        end
                                        default: begin
                                            bsy_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h04; irq_ch_q[act_ch_q] <= 1'b1;
                                        end
                                    endcase
                                end
                            end
                        end else case (fsm_q)
                            ST_IDLE: ;

                            ST_ID_FILL: begin
                                if (fill_phase_q == 2'd0) begin
                                    fill_phase_q <= 2'd1;
                                end else if (fill_phase_q == 2'd1) begin
                                    tmp16_q      <= fill_rom_word;
                                    fill_phase_q <= 2'd2;
                                end else begin
                                    fill_phase_q <= 2'd0;
                                    if (fifo_idx_q == 11'd255) begin
                                        fifo_idx_q <= 11'd0; bsy_q <= 1'b0; drdy_q <= 1'b1;
                                        drq_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                    end else begin
                                        fifo_idx_q <= fifo_idx_p1;
                                    end
                                end
                            end

                            ST_TOC_MSF: begin
                                if (toc_ge_min || msf_res[24]) begin
                                    mul_a_q <= msf_res[23:0];
                                    if (toc_ge_min) msf_min_q <= msf_min_q + 8'd1;
                                    else            msf_sec_q <= msf_sec_q + 8'd1;
                                end else begin
                                    fifo_idx_q   <= 11'd0;
                                    fill_phase_q <= 2'd0;
                                    fsm_q        <= ST_ATAPI_FILL;
                                end
                            end

                            ST_WIN_POST: begin
                                case (dyn_step_q)
                                    3'd0: begin
                                        fifo_idx_q   <= fifo_idx_p1;
                                        fill_phase_q <= 2'd0;
                                        dyn_step_q   <= 3'd1;
                                    end
                                    3'd1: begin
                                        tmp16_q    <= fsec_rdata_q;
                                        fifo_idx_q <= 11'd0;
                                        dyn_step_q <= 3'd2;
                                    end
                                    3'd2: begin
                                        if (!fill_phase_q[0]) begin
                                            fill_phase_q[0] <= 1'b1;
                                        end else begin
                                            automatic logic        has_win = (sec_lat_q == 16'hA55A);
                                            automatic logic [10:0] full_w  = has_win ? tmp16_q[10:0]
                                                                                     : ((win_op_q == 2'd1) ? 11'd10 : 11'd8);
                                            automatic logic [10:0] lim_w   = (dyn_alloc_w_q < full_w) ? dyn_alloc_w_q : full_w;
                                            fill_phase_q[0] <= 1'b0;
                                            if (win_op_q == 2'd3) begin
                                                if (!has_win) begin
                                                    win_op_q       <= 2'd0;
                                                    cdda_cur_lba_q <= 24'd0;
                                                    cdda_end_lba_q <= cd_total_blks[23:0];
                                                    dyn_step_q     <= 3'd4;
                                                    fsm_q          <= ST_PLAY_TRK;
                                                end else begin
                                                    fifo_idx_q <= fifo_idx_p1;
                                                    dyn_step_q <= 3'd3;
                                                end
                                            end else if ((win_op_q == 2'd1) && has_win && (tmp16_q == 16'hFFFF)) begin
                                                win_op_q    <= 2'd0;
                                                sense_key_q <= 4'h5; sense_asc_q <= 8'h24;
                                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h50;
                                                scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                            end else if ((win_op_q == 2'd1) && !has_win && (lim_w != 11'd0)) begin
                                                win_op_q     <= 2'd0;
                                                atapi_tbl_q  <= 3'd2;
                                                fifo_lim_q   <= lim_w;
                                                fill_phase_q <= 2'd0;
                                                if (toc_msf_q) begin
                                                    mul_a_q   <= alu_lo25[23:0];
                                                    msf_min_q <= 8'd0;
                                                    msf_sec_q <= 8'd0;
                                                    fsm_q     <= ST_TOC_MSF;
                                                end else begin
                                                    fsm_q <= ST_ATAPI_FILL;
                                                end
                                            end else begin
                                                if ((win_op_q == 2'd2) && (cdda_state_q == CDDA_DONE))
                                                    cdda_state_q <= CDDA_IDLE;
                                                win_op_q <= 2'd0;
                                                if (lim_w == 11'd0) begin
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                                    scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end else begin
                                                    fifo_lim_q <= lim_w;
                                                    bsy_q <= 1'b0; drq_q <= 1'b1; scnt_q <= 8'h02;
                                                    lba1_q <= {lim_w[6:0], 1'b0}; lba2_q <= {4'd0, lim_w[10:7]};
                                                    irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                                end
                                            end
                                        end
                                    end
                                    3'd3: begin
                                        cdda_cur_lba_q[15:0] <= fsec_rdata_q;
                                        fifo_idx_q           <= fifo_idx_p1;
                                        dyn_step_q           <= 3'd4;
                                    end
                                    3'd4: begin
                                        cdda_cur_lba_q[23:16] <= fsec_rdata_q[7:0];
                                        fifo_idx_q            <= fifo_idx_p1;
                                        dyn_step_q            <= 3'd5;
                                    end
                                    3'd5: begin
                                        cdda_end_lba_q[15:0] <= fsec_rdata_q;
                                        fifo_idx_q           <= 11'd0;
                                        dyn_step_q           <= 3'd6;
                                    end
                                    default: begin
                                        cdda_end_lba_q[23:16] <= fsec_rdata_q[7:0];
                                        win_op_q              <= 2'd0;
                                        dyn_step_q            <= 3'd4;
                                        fsm_q                 <= ST_PLAY_TRK;
                                    end
                                endcase
                            end

                            ST_PLAY_TRK: begin
                                if (!dyn_step_q[2]) begin
                                    if (play_has_m) begin
                                        mul_a_q   <= msf_res[23:0];
                                        msf_min_q <= msf_min_q - 8'd1;
                                    end else if (play_has_s) begin
                                        mul_a_q   <= msf_res[23:0];
                                        msf_sec_q <= msf_sec_q - 8'd1;
                                    end else if (!dyn_step_q[0]) begin
                                        cdda_cur_lba_q <= msf_res[24] ? msf_res[23:0] : 24'd0;
                                        msf_min_q      <= cdb_b6;
                                        msf_sec_q      <= cdb_b7;
                                        mul_a_q        <= {16'd0, cdb_b8};
                                        dyn_step_q     <= 3'd1;
                                    end else begin
                                        cdda_end_lba_q <= msf_res[24] ? msf_res[23:0] : 24'd0;
                                        dyn_step_q     <= 3'd4;
                                    end
                                end else begin
                                    cdda_flush_q <= 1'b1;
                                    cdda_sub_q   <= 3'd0;
                                    if (cdda_cur_lba_q < cdda_end_lba_q) begin
                                        cdda_fetch_done_q <= 1'b0;
                                        cdda_state_q      <= CDDA_PLAY;
                                    end else begin
                                        cdda_state_q <= CDDA_IDLE;
                                    end
                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                    scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                end
                            end

                            ST_MSEL_PARSE: begin
                                automatic logic [10:0] bdw = msel_is10_q
                                    ? {sec_lat_q[3:0], sec_lat_q[15:9]}
                                    : {4'd0, sec_lat_q[15:9]};
                                automatic logic [10:0] msel_jump = fifo_idx_q + ((dyn_step_q == 3'd2) ? bdw : 11'd4);
                                case (dyn_step_q)
                                    3'd0: begin
                                        fifo_idx_q   <= msel_is10_q ? 11'd3 : 11'd1;
                                        fill_phase_q <= 2'd0;
                                        dyn_step_q   <= 3'd1;
                                    end
                                    3'd1: begin
                                        fifo_idx_q <= fifo_idx_p1;
                                        dyn_step_q <= 3'd2;
                                    end
                                    3'd2: begin
                                        if (!fill_phase_q[0]) begin
                                            fill_phase_q[0] <= 1'b1;
                                        end else begin
                                            fill_phase_q[0] <= 1'b0;
                                            fifo_idx_q      <= msel_jump;
                                            dyn_step_q      <= 3'd3;
                                        end
                                    end
                                    3'd3: dyn_step_q <= 3'd4;
                                    3'd4: begin
                                        if (!fill_phase_q[0]) begin
                                            fill_phase_q[0] <= 1'b1;
                                        end else begin
                                            fill_phase_q[0] <= 1'b0;
                                            if (((fifo_idx_q + 11'd5) < fifo_lim_q) &&
                                                ((sec_lat_q[7:0] & 8'h3F) == 8'h0E) &&
                                                (sec_lat_q[15:8] == 8'h0E)) begin
                                                fifo_idx_q <= msel_jump;
                                                dyn_step_q <= 3'd5;
                                            end else begin
                                                op_is_msel_q <= 1'b0;
                                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                                scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                            end
                                        end
                                    end
                                    3'd5: begin
                                        fifo_idx_q <= fifo_idx_p1;
                                        dyn_step_q <= 3'd6;
                                    end
                                    3'd6: begin
                                        if (!fill_phase_q[0]) begin
                                            fill_phase_q[0] <= 1'b1;
                                        end else begin
                                            fill_phase_q[0] <= 1'b0;
                                            cdda_ch_l_q     <= sec_lat_q[3:0];
                                            cdda_vol_l_q    <= (sec_lat_q[3:0] == 4'd0) ? 8'h00 : sec_lat_q[15:8];
                                            dyn_step_q      <= 3'd7;
                                        end
                                    end
                                    default: begin
                                        cdda_ch_r_q  <= sec_lat_q[3:0];
                                        cdda_vol_r_q <= (sec_lat_q[3:0] == 4'd0) ? 8'h00 : sec_lat_q[15:8];
                                        op_is_msel_q <= 1'b0;
                                        bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                        scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                    end
                                endcase
                            end

                            ST_ATAPI_FILL: begin
                                if (fill_phase_q == 2'd0) begin
                                    fill_phase_q <= 2'd1;
                                end else if (fill_phase_q == 2'd1) begin
                                    tmp16_q      <= fill_rom_word;
                                    fill_phase_q <= 2'd2;
                                end else begin
                                    fill_phase_q <= 2'd0;
                                    if (fifo_idx_p1 >= fifo_lim_q) begin
                                        if (atapi_tbl_q == 3'd3) begin
                                            cd_ua_q     <= 1'b0;
                                            sense_key_q <= 4'h0;
                                            sense_asc_q <= 8'h00;
                                        end
                                        fifo_idx_q <= 11'd0; bsy_q <= 1'b0; drq_q <= 1'b1;
                                        scnt_q <= 8'h02; lba1_q <= {fifo_lim_q[6:0], 1'b0};
                                        lba2_q <= {4'd0, fifo_lim_q[10:7]}; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                    end else begin
                                        fifo_idx_q <= fifo_idx_p1;
                                    end
                                end
                            end

                            ST_CHS_MUL1: begin
                                if (mul_b_q != 8'd0) begin
                                    if (mul_b_q[0]) mul_acc_q <= alu_lo25[23:0];
                                    mul_a_q <= {mul_a_q[22:0], 1'b0};
                                    mul_b_q <= {1'b0, mul_b_q[7:1]};
                                end else begin
                                    mul_acc_q <= (lba0_q != 8'd0) ? alu_lo25[23:0] : 24'd0;
                                    mul_a_q   <= mul_acc_q;
                                    mul_b_q   <= drv_spt_q[sel_drv];
                                    fsm_q     <= ST_CHS_MUL2;
                                end
                            end

                            ST_CHS_MUL2: begin
                                if (mul_b_q != 8'd0) begin
                                    if (mul_b_q[0]) mul_acc_q <= alu_lo25[23:0];
                                    mul_a_q <= {mul_a_q[22:0], 1'b0};
                                    mul_b_q <= {1'b0, mul_b_q[7:1]};
                                end else begin
                                    cur_lba_q <= {8'd0, mul_acc_q};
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
                                hps_rd_q[sel_drv_abs]    <= 1'b1;
                                hps_lba_q[act_ch_q]      <= cur_lba_q;
                                hps_drv_q[act_ch_q]      <= sel_drv;
                                if (act_ch_q) hps_sub_ch1_q <= hps_sub_q[1:0];
                                hps_active_q[act_ch_q]   <= 1'b1;
                                hps_is_rd_q[act_ch_q]    <= 1'b1;
                                hps_ack_seen_q[act_ch_q] <= 1'b0;
                                hps_done_q[act_ch_q]     <= 1'b0;
                                fsm_q                    <= ST_HPS_RD_WAIT;
                            end

                            ST_HPS_RD_WAIT: begin
                                if (hps_done_q[act_ch_q]) begin
                                    hps_done_q[act_ch_q] <= 1'b0;
                                    cur_lba_q            <= cur_lba_inc;
                                    if ((hps_sub_q + 3'd1) < hps_tgt_eff) begin
                                        hps_sub_q <= hps_sub_q + 3'd1;
                                        fsm_q     <= ST_HPS_RD;
                                    end else begin
                                        hps_sub_q  <= 3'd0;
                                        fifo_idx_q <= 11'd0;
                                        rem_blks_q <= rem_blks_q - 17'd1;
                                        if (act_ch_q && op_is_atapi_q && (win_op_q != 2'd0)) begin
                                            fifo_idx_q <= (win_op_q == 2'd1) ? 11'd510 : 11'd254;
                                            dyn_step_q <= 3'd0;
                                            fsm_q      <= ST_WIN_POST;
                                        end else if (op_is_dma_q) begin
                                            if (!bm_can_run) begin
                                                fsm_q <= ST_DMA_WAIT_EN;
                                            end else if (!prd_loaded_q) begin
                                                fsm_q <= ST_BM_PRD0;
                                            end else begin
                                                bm_is32_q <= !buf_addr_q[1] && (|buf_rem_q[16:2]);
                                                fsm_q     <= ST_BM_RD_F0;
                                            end
                                        end else begin
                                            bsy_q <= 1'b0; drq_q <= 1'b1;
                                            if (act_ch_q && op_is_atapi_q) begin
                                                scnt_q <= 8'h02; lba1_q <= 8'h00; lba2_q <= 8'h08;
                                            end
                                            irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                        end
                                    end
                                end
                            end

                            ST_HPS_WR: begin
                                hps_wr_q[sel_drv_abs]    <= 1'b1;
                                hps_lba_q[act_ch_q]      <= cur_lba_q;
                                hps_drv_q[act_ch_q]      <= sel_drv;
                                if (act_ch_q) hps_sub_ch1_q <= hps_sub_q[1:0];
                                hps_active_q[act_ch_q]   <= 1'b1;
                                hps_is_rd_q[act_ch_q]    <= 1'b0;
                                hps_ack_seen_q[act_ch_q] <= 1'b0;
                                hps_done_q[act_ch_q]     <= 1'b0;
                                fsm_q                    <= ST_HPS_WR_WAIT;
                            end

                            ST_HPS_WR_WAIT: begin
                                if (hps_done_q[act_ch_q]) begin
                                    hps_done_q[act_ch_q] <= 1'b0;
                                    cur_lba_q            <= cur_lba_inc;
                                    fifo_idx_q           <= 11'd0;
                                    if (rem_blks_q <= 17'd1) begin
                                        rem_blks_q <= 17'd0; bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                        if (op_is_dma_q) begin bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; end
                                        fsm_q <= ST_IDLE;
                                    end else begin
                                        rem_blks_q <= rem_blks_q - 17'd1;
                                        if (op_is_dma_q) begin
                                            if (buf_rem_q == 17'd0) begin
                                                if (prd_eot_q) begin
                                                    bsy_q <= 1'b0; drdy_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1;
                                                    bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; fsm_q <= ST_IDLE;
                                                end else begin
                                                    fsm_q <= ST_BM_PRD0;
                                                end
                                            end else begin
                                                bm_is32_q <= !buf_addr_q[1] && (|buf_rem_q[16:2]);
                                                fsm_q     <= ST_BM_MEM_RD;
                                            end
                                        end else begin
                                            bsy_q <= 1'b0; drq_q <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_PIO_WAIT;
                                        end
                                    end
                                end
                            end

                            ST_PIO_WAIT: begin
                                if (tf_data_rd_hit) begin
                                    pio_is32_q <= (tf_be == 4'b1111);
                                    fsm_q      <= ST_PIO_RD0;
                                end else if (tf_data_wr_hit) begin
                                    if (atapi_cdb_eff) begin
                                        if (cdb_cnt_q < 3'd5) cdb_sr_q <= {tf_wdata[15:0], cdb_sr_q[79:16]};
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
                                        fifo_idx_q <= fifo_idx_p1;
                                        fsm_q      <= ST_PIO_WR1;
                                    end else if (fifo_idx_p1 >= fifo_lim_q) begin
                                        drq_q <= 1'b0; bsy_q <= 1'b1; fifo_idx_q <= 11'd0;
                                        dyn_step_q <= 3'd0;
                                        fsm_q <= op_is_msel_q ? ST_MSEL_PARSE : ST_HPS_WR;
                                    end else begin
                                        fifo_idx_q <= fifo_idx_p1;
                                    end
                                end else if (act_ch_q && op_is_atapi_q && bsy_q && !atapi_cdb_phase_q &&
                                             (bg4_st_q == BG4_IDLE)) begin
                                    automatic logic sc_exempt_ua  = (cdb_b0 == 8'h12) || (cdb_b0 == 8'h03);
                                    automatic logic sc_needs_disc = (cdb_b0 == 8'h00) || (cdb_b0 == 8'h25) ||
                                                                    (cdb_b0 == 8'h42) || (cdb_b0 == 8'h43) ||
                                                                    (dec_sc_act == SC_RD10) || (dec_sc_act == SC_RD12) ||
                                                                    ((dec_sc_act == SC_AUDIO) && (cdb_b0 != 8'h1B) && (cdb_b0 != 8'h4E));
                                    cd_seen_host_q <= 1'b1;
                                    op_is_wr_q     <= 1'b0;
                                    if (!sc_exempt_ua && cd_ua_q) begin
                                        cd_ua_q     <= 1'b0;
                                        sense_key_q <= 4'h6;
                                        sense_asc_q <= 8'h28;
                                        bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h60;
                                        scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                    end else if (!sc_exempt_ua && sc_needs_disc && (cd_total_blks == 30'd0)) begin
                                        sense_key_q <= 4'h2;
                                        sense_asc_q <= 8'h3A;
                                        bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h20;
                                        scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                    end else case (dec_sc_act)
                                        SC_NOP: begin
                                            bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                        end
                                        SC_AUDIO: begin
                                            case (cdb_b0)
                                                8'h1B: begin
                                                    if (!cdb_b4[0]) begin
                                                        cdda_state_q <= CDDA_IDLE;
                                                        cdda_flush_q <= 1'b1;
                                                    end
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end
                                                8'h2B: begin
                                                    cdda_cur_lba_q <= {cdb_b3, cdb_b4, cdb_b5};
                                                    cdda_state_q   <= CDDA_IDLE;
                                                    cdda_flush_q   <= 1'b1;
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end
                                                8'h4E: begin
                                                    cdda_state_q <= CDDA_IDLE;
                                                    cdda_flush_q <= 1'b1;
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end
                                                8'h4B: begin
                                                    if (cdb_b8[0]) begin
                                                        if (cdda_state_q == CDDA_PAUSE) cdda_state_q <= CDDA_PLAY;
                                                    end else begin
                                                        if (cdda_state_q == CDDA_PLAY)  cdda_state_q <= CDDA_PAUSE;
                                                    end
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end
                                                8'h45, 8'hA5: begin
                                                    if (!aud_is_cur) cdda_cur_lba_q <= aud_st_lba;
                                                    if (aud_plen == 24'd0) begin
                                                        bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                                        scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                    end else begin
                                                        cdda_state_q   <= CDDA_IDLE;
                                                        cdda_end_lba_q <= alu_lo25[23:0];
                                                        dyn_step_q     <= 3'd4;
                                                        fsm_q          <= ST_PLAY_TRK;
                                                    end
                                                end
                                                8'h47: begin
                                                    automatic logic is_cur_msf = ({cdb_b3, cdb_b4, cdb_b5} == 24'hFFFFFF);
                                                    cdda_state_q <= CDDA_IDLE;
                                                    msf_min_q    <= is_cur_msf ? cdb_b6 : cdb_b3;
                                                    msf_sec_q    <= is_cur_msf ? cdb_b7 : cdb_b4;
                                                    mul_a_q      <= {16'd0, (is_cur_msf ? cdb_b8 : cdb_b5)};
                                                    dyn_step_q   <= is_cur_msf ? 3'd1 : 3'd0;
                                                    fsm_q        <= ST_PLAY_TRK;
                                                end
                                                default: begin
                                                    cdda_state_q <= CDDA_IDLE;
                                                    cdda_flush_q <= 1'b1;
                                                    win_op_q     <= 2'd3;
                                                    op_is_dma_q  <= 1'b0;
                                                    hps_sub_q    <= 3'd0;
                                                    hps_tgt4_q   <= 1'b0;
                                                    rem_blks_q   <= 17'd1;
                                                    cur_lba_q    <= {4'hE, 12'd0, cdb_b4, cdb_b7};
                                                    fsm_q        <= ST_HPS_RD;
                                                end
                                            endcase
                                        end
                                        SC_MSEL: begin
                                            if (sc_alloc_w == 11'd0) begin
                                                bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                            end else begin
                                                op_is_wr_q   <= 1'b1;
                                                op_is_dma_q  <= 1'b0;
                                                op_is_msel_q <= 1'b1;
                                                msel_is10_q  <= cdb_b0[6];
                                                fifo_idx_q   <= 11'd0;
                                                fifo_lim_q   <= sc_alloc_w;
                                                rem_blks_q   <= 17'd0;
                                                bsy_q        <= 1'b0;
                                                drq_q        <= 1'b1;
                                                scnt_q       <= 8'h00;
                                                lba1_q       <= sc_len_bytes[7:0];
                                                lba2_q       <= sc_len_bytes[15:8];
                                                irq_ch_q[act_ch_q] <= 1'b1;
                                                fsm_q        <= ST_PIO_WAIT;
                                            end
                                        end
                                        SC_DYN: begin
                                            rem_blks_q    <= 17'd0;
                                            op_is_dma_q   <= 1'b0;
                                            dyn_alloc_w_q <= sc_alloc_w;
                                            fifo_idx_q    <= 11'd0;
                                            dyn_step_q    <= 3'd0;
                                            if (cdb_b0 == 8'h43) begin
                                                automatic logic [1:0] tfmt = (cdb_b2[3:0] != 4'd0) ? cdb_b2[1:0] : cdb_b9[7:6];
                                                toc_msf_q  <= cdb_b1[1];
                                                win_op_q   <= 2'd1;
                                                hps_sub_q  <= 3'd0;
                                                hps_tgt4_q <= 1'b0;
                                                rem_blks_q <= 17'd1;
                                                cur_lba_q  <= {4'hC, 16'd0, cdb_b1[1], tfmt, cdb_b6, 1'b0};
                                                fsm_q      <= ST_HPS_RD;
                                            end else if (cdb_b0 == 8'h42) begin
                                                win_op_q   <= 2'd2;
                                                hps_sub_q  <= 3'd0;
                                                hps_tgt4_q <= 1'b0;
                                                rem_blks_q <= 17'd1;
                                                cur_lba_q  <= {4'hD, 1'b0, cdb_b2[6], cdb_b1[1], (cdb_b3 == 8'h01), cdda_cur_lba_q};
                                                fsm_q      <= ST_HPS_RD;
                                            end else begin
                                                automatic logic        is10   = cdb_b0[6];
                                                automatic logic        is_0e  = (cdb_b2[5:0] == 6'h0E);
                                                automatic logic [10:0] full_w = is10 ? 11'd12 : (is_0e ? 11'd10 : 11'd8);
                                                if (sc_alloc_w == 11'd0) begin
                                                    bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                                    scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                                end else begin
                                                    atapi_tbl_q  <= is_0e ? 3'd7 : (is10 ? 3'd5 : 3'd4);
                                                    if (is_0e) begin
                                                        toc_msf_q <= is10;
                                                        msf_min_q <= {6'd0, cdb_b2[7:6]};
                                                    end
                                                    fifo_lim_q   <= (sc_alloc_w < full_w) ? sc_alloc_w : full_w;
                                                    fill_phase_q <= 2'd0;
                                                    fsm_q        <= ST_ATAPI_FILL;
                                                end
                                            end
                                        end
                                        SC_TBL: begin
                                            atapi_tbl_q              <= dec_sc_tbl;
                                            {msf_sec_q[5:0], mul_a_q} <= (cd_total_blks != 30'd0) ? {alu_hi6, alu_lo25[23:0]} : 30'd0;
                                            fifo_idx_q               <= 11'd0;
                                            rem_blks_q               <= 17'd0;
                                            op_is_dma_q              <= 1'b0;
                                            fill_phase_q             <= 2'd0;
                                            fifo_lim_q               <= (dec_sc_inq && (cdb_sr_q[39:32] != 8'd0) && (cdb_sr_q[39:32] < 8'd36))
                                                                        ? {4'd0, cdb_sr_q[39:33]} : {6'd0, dec_sc_lim};
                                            fsm_q                    <= ST_ATAPI_FILL;
                                        end
                                        SC_RD10, SC_RD12: begin
                                            automatic logic [15:0] cd_cnt = (dec_sc_act == SC_RD10) ? {cdb_sr_q[63:56], cdb_sr_q[71:64]}
                                                                                                    : {cdb_sr_q[71:64], cdb_sr_q[79:72]};
                                            if ((cdda_state_q == CDDA_PLAY) || (cdda_state_q == CDDA_PAUSE)) begin
                                                cdda_state_q <= CDDA_IDLE;
                                                cdda_flush_q <= 1'b1;
                                            end
                                            cur_lba_q    <= {cdb_sr_q[21:16], cdb_sr_q[31:24], cdb_sr_q[39:32], cdb_sr_q[47:40], 2'b00};
                                            rem_blks_q   <= {1'b0, cd_cnt};
                                            hps_sub_q    <= 3'd0;
                                            hps_tgt4_q   <= 1'b1;
                                            fifo_lim_q   <= 11'd1024;
                                            prd_loaded_q <= 1'b0;
                                            prd_ptr_q    <= bm_prdt_q;
                                            if (cd_cnt == 16'd0) begin
                                                bsy_q <= 1'b0; drdy_q <= 1'b1; scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                            end else begin
                                                fsm_q <= op_is_dma_q ? (bm_can_run ? ST_HPS_RD : ST_DMA_WAIT_EN) : ST_HPS_RD;
                                            end
                                        end
                                        default: begin
                                            sense_key_q <= 4'h5; sense_asc_q <= 8'h20;
                                            bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1; err_bit_q <= 1'b1; err_reg_q <= 8'h50;
                                            scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                        end
                                    endcase
                                end
                            end

                            ST_PIO_RD0, ST_PIO_RD1: begin
                                automatic logic [10:0] nxt_p = (fsm_q == ST_PIO_RD1) ? fifo_idx_p2 : fifo_idx_p1;
                                if (fsm_q == ST_PIO_RD0) tmp16_q <= eng_fifo_rdata_q;
                                if ((fsm_q == ST_PIO_RD0) && pio_is32_q) begin
                                    fsm_q <= ST_PIO_RD1;
                                end else if (nxt_p >= fifo_lim_q) begin
                                    fifo_idx_q <= 11'd0; drq_q <= 1'b0;
                                    if (rem_blks_q != 17'd0) begin bsy_q <= 1'b1; fsm_q <= ST_HPS_RD; end
                                    else begin
                                        drdy_q <= 1'b1;
                                        if (act_ch_q && op_is_atapi_q) begin scnt_q <= 8'h03; irq_ch_q[act_ch_q] <= 1'b1; end
                                        fsm_q <= ST_IDLE;
                                    end
                                end else begin
                                    fifo_idx_q <= nxt_p; fsm_q <= ST_PIO_WAIT;
                                end
                            end

                            ST_PIO_WR1: begin
                                if (atapi_cdb_eff) begin
                                    if (cdb_cnt_q < 3'd5) cdb_sr_q <= {tmp16_q, cdb_sr_q[79:16]};
                                    if (cdb_cnt_q >= 3'd5) begin
                                        atapi_cdb_phase_q <= 1'b0; drq_q <= 1'b0; bsy_q <= 1'b1;
                                    end else begin
                                        cdb_cnt_q <= cdb_cnt_q + 3'd1;
                                    end
                                    fsm_q <= ST_PIO_WAIT;
                                end else if (fifo_idx_p1 >= fifo_lim_q) begin
                                    drq_q <= 1'b0; bsy_q <= 1'b1; fifo_idx_q <= 11'd0;
                                    dyn_step_q <= 3'd0;
                                    fsm_q <= op_is_msel_q ? ST_MSEL_PARSE : ST_HPS_WR;
                                end else begin
                                    fifo_idx_q <= fifo_idx_p1; fsm_q <= ST_PIO_WAIT;
                                end
                            end

                            ST_BM_PRD0:   if (dma_ready)  fsm_q <= ST_BM_PRD0_W;
                            ST_BM_PRD0_W: if (dma_rvalid) begin buf_addr_q <= dma_rdata[27:1]; prd_ptr_q <= prd_ptr_q + 26'd1; fsm_q <= ST_BM_PRD1; end
                            ST_BM_PRD1:   if (dma_ready)  fsm_q <= ST_BM_PRD1_W;

                            ST_BM_PRD1_W: begin
                                if (dma_rvalid) begin
                                    automatic logic [16:0] cnt = (dma_rdata[15:0] == 16'h0000) ? 17'd65536 : {1'b0, dma_rdata[15:0]};
                                    buf_rem_q    <= cnt;
                                    prd_eot_q    <= dma_rdata[31];
                                    prd_ptr_q    <= prd_ptr_q + 26'd1;
                                    prd_loaded_q <= 1'b1;
                                    bm_is32_q    <= !buf_addr_q[1] && (|cnt[16:2]) && (fifo_idx_p1 < fifo_lim_q);
                                    fsm_q        <= op_is_wr_q ? ST_BM_MEM_RD : ST_BM_RD_F0;
                                end
                            end

                            ST_BM_RD_F0: fsm_q <= ST_BM_RD_F1;
                            ST_BM_RD_F1: begin tmp16_q <= eng_fifo_rdata_q; fsm_q <= ST_BM_MEM_WR; end

                            ST_BM_MEM_WR: begin
                                if (dma_ready) begin
                                    fifo_idx_q <= bm_fidx_done ? 11'd0 : bm_next_fidx;
                                    buf_rem_q  <= bm_next_brem;
                                    buf_addr_q <= bm_next_badr;
                                    bm_is32_q  <= bm_next_can32;

                                    if (bm_fidx_done) begin
                                        if ((rem_blks_q == 17'd0) || (bm_brem_zero && prd_eot_q)) begin
                                            bsy_q <= 1'b0; drq_q <= 1'b0; drdy_q <= 1'b1;
                                            if (act_ch_q && op_is_atapi_q) scnt_q <= 8'h03;
                                            bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                        end else begin
                                            if (bm_brem_zero) prd_loaded_q <= 1'b0;
                                            fsm_q <= ST_HPS_RD;
                                        end
                                    end else if (bm_brem_zero) begin
                                        if (prd_eot_q) begin
                                            bsy_q <= 1'b0; drdy_q <= 1'b1;
                                            if (act_ch_q && op_is_atapi_q) scnt_q <= 8'h03;
                                            bm_sts_q[0] <= 1'b0; bm_sts_q[2] <= 1'b1; irq_ch_q[act_ch_q] <= 1'b1; fsm_q <= ST_IDLE;
                                        end else begin
                                            prd_loaded_q <= 1'b0; fsm_q <= ST_BM_PRD0;
                                        end
                                    end else begin
                                        fsm_q <= ST_BM_RD_F0;
                                    end
                                end
                            end

                            ST_BM_MEM_RD: if (dma_ready) fsm_q <= ST_BM_MEM_RDW;

                            ST_BM_MEM_RDW, ST_BM_WR_F1: begin
                                if ((fsm_q == ST_BM_WR_F1) || dma_rvalid) begin
                                    if ((fsm_q == ST_BM_MEM_RDW) && bm_is32_q) begin
                                        tmp16_q    <= dma_rdata[31:16];
                                        fifo_idx_q <= fifo_idx_p1;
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

                            default: fsm_q <= ST_IDLE;
                        endcase
                    end
                end

                default: sw_st_q <= SW_IDLE;
            endcase
        end
    end

endmodule
