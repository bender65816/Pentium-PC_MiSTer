// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P1F Top-Level Dual-Audio Subsystem:
//   - Shared 90.3168 MHz 64-slot 16-bit GPIO SDRAM controller
//   - Creative Sound Blaster AWE32 PnP (CTL0044): ISA PnP + SB16 DSP v4.05 +
//     CT1745 Mixer + YMF262 OPL3 + 32-voice EMU8000 w/ 24-bit FX Engine
//   - Gravis UltraSound Classic (ICS GF1): 32 voices, 1 MB DRAM, DMA7
//   - OSD aud_mode gating & glitch-free clk_cpu <-> clk_aud CDC.

module audio_subsys
    import isa_pkg::*, aud_sdram_pkg::*;
#(
    parameter bit ENABLE_AWE32 = 1'b1,
    parameter bit ENABLE_GUS   = 1'b0,
    parameter bit USE_MLAB     = 1'b0
) (
    input  logic           clk_cpu,
    input  logic           pci_ce,
    input  logic           clk_aud,
    input  logic           clk_sdram,
    input  logic           rst,
    input  logic           soft_rst,
    input  aud_mode_e      aud_mode,
    input  isa_req_t       isa_req,
    output isa_rsp_t       isa_rsp,
    input  aud_ioctl_rom_t ioctl_rom,
    output logic           ioctl_wait,
    output logic           awe_mfben,
    output logic           mpu_io_en,
    output logic [10:0]    mpu_io_base,
    output logic           game_io_en,
    output logic [11:3]    game_io_base,
    output logic           sb_claims_irq9,
    input  cdda_stream_t   cdda_in,
    output logic           cdda_need_data,
    output logic           cdda_fifo_empty,
    output aud_pcm_t       pcm_out,
    output logic           sdram_cke,
    output logic [12:0]    sdram_a,
    output logic [1:0]     sdram_ba,
    output logic [15:0]    sdram_dq_o,
    output logic           sdram_dq_oe,
    input  logic [15:0]    sdram_dq_i,
    output logic           sdram_dqml,
    output logic           sdram_dqmh,
    output logic           sdram_ncs,
    output logic           sdram_ncas,
    output logic           sdram_nras,
    output logic           sdram_nwe
);

    // ------------------------------------------------------------------------
    // Reset & OSD Mode Synchronizers (all CDC flops named *_meta*)
    // ------------------------------------------------------------------------
    logic rst_aud_meta1, rst_aud_meta2;
    logic dev_rst_aud_meta1, dev_rst_aud_meta2;
    (* dont_merge, maxfan = 128 *) logic dev_rst_cpu_q;
    (* dont_merge, maxfan = 128 *) logic dev_rst_aud_q;
    logic rst_sdr_meta1, rst_sdr_meta2;
    wire  dev_rst_cpu = dev_rst_cpu_q;
    logic en_sb_cpu, en_emu_cpu, en_gus_cpu, en_pnp_cpu;
    logic en_sb_meta1, en_sb_meta2;
    logic en_emu_meta1, en_emu_meta2;
    logic en_gus_meta1, en_gus_meta2;

    always_comb begin
        en_sb_cpu  = 1'b0;
        en_emu_cpu = 1'b0;
        en_gus_cpu = 1'b0;
        en_pnp_cpu = 1'b0;
        if (ENABLE_AWE32 && ENABLE_GUS) begin
            en_sb_cpu  = (aud_mode == AUD_AWE32) || (aud_mode == AUD_BOTH);
            en_emu_cpu = (aud_mode == AUD_AWE32) || (aud_mode == AUD_BOTH);
            en_gus_cpu = (aud_mode == AUD_GUS)   || (aud_mode == AUD_BOTH);
            en_pnp_cpu = en_emu_cpu;
        end else if (ENABLE_AWE32) begin
            en_sb_cpu  = (aud_mode == AUD_AWE32) || (aud_mode == AUD_GUS);
            en_emu_cpu = (aud_mode == AUD_AWE32);
            en_pnp_cpu = en_emu_cpu;
        end else if (ENABLE_GUS) begin
            en_sb_cpu  = (aud_mode == AUD_AWE32) || (aud_mode == AUD_BOTH);
            en_gus_cpu = (aud_mode == AUD_AWE32) || (aud_mode == AUD_GUS);
            en_pnp_cpu = 1'b0;
        end else begin
            // SB16 + OPL3 only build (ENABLE_AWE32=0, ENABLE_GUS=0):
            // 0 = SB16 + OPL3 (PnP CTL0028 + legacy 0x220 active at boot),
            // 1 = SB16 + OPL3 (non-PnP legacy 0x220), 2/3 = Off.
            en_sb_cpu  = (aud_mode == AUD_AWE32) || (aud_mode == AUD_GUS);
            en_pnp_cpu = (aud_mode == AUD_AWE32);
        end
    end

    always_ff @(posedge clk_cpu) begin
        dev_rst_cpu_q <= rst || soft_rst;
    end

    always_ff @(posedge clk_aud) begin
        rst_aud_meta1     <= rst;
        rst_aud_meta2     <= rst_aud_meta1;
        dev_rst_aud_meta1 <= rst || soft_rst;
        dev_rst_aud_meta2 <= dev_rst_aud_meta1;
        dev_rst_aud_q     <= dev_rst_aud_meta2;
        en_sb_meta1       <= en_sb_cpu;
        en_sb_meta2   <= en_sb_meta1;
        en_emu_meta1  <= en_emu_cpu;
        en_emu_meta2  <= en_emu_meta1;
        en_gus_meta1  <= en_gus_cpu;
        en_gus_meta2  <= en_gus_meta1;
    end

    always_ff @(posedge clk_sdram) begin
        rst_sdr_meta1 <= rst;
        rst_sdr_meta2 <= rst_sdr_meta1;
    end

    wire rst_aud     = rst_aud_meta2;
    wire dev_rst_aud = dev_rst_aud_q;
    wire rst_sdram   = rst_sdr_meta2;
    wire en_sb_aud  = en_sb_meta2;
    wire en_emu_aud = en_emu_meta2;
    wire en_gus_aud = en_gus_meta2;

    // ------------------------------------------------------------------------
    // 44.1 kHz 64-Slot TDM Frame Timing (1024 clk_aud cycles / frame)
    // ------------------------------------------------------------------------
    logic [9:0] frame_cnt_q;
    wire  [5:0] slot_idx  = frame_cnt_q[9:4];
    wire  [3:0] slot_sub  = frame_cnt_q[3:0];
    wire        frame_end = (frame_cnt_q == 10'd1023);

    always_ff @(posedge clk_aud) begin
        if (rst_aud) frame_cnt_q <= 10'd0;
        else         frame_cnt_q <= frame_cnt_q + 10'd1;
    end

    // ------------------------------------------------------------------------
    // Byte/Word ISA Payload Lane Extractor (handles aligned & low-lane buses)
    // ------------------------------------------------------------------------
    logic [15:0] isa_w16;
    logic        isa_is16;
    always_comb begin
        isa_is16 = 1'b0;
        if (isa_req.be == 4'b0010) begin
            isa_w16 = {8'h00, isa_req.wdata[15:8]};
        end else if (isa_req.be == 4'b0100) begin
            isa_w16 = {8'h00, isa_req.wdata[23:16]};
        end else if (isa_req.be == 4'b1000) begin
            isa_w16 = {8'h00, isa_req.wdata[31:24]};
        end else if (isa_req.be == 4'b0110) begin
            isa_w16  = isa_req.wdata[23:8];
            isa_is16 = 1'b1;
        end else if (isa_req.be == 4'b1100) begin
            isa_w16  = isa_req.wdata[31:16];
            isa_is16 = 1'b1;
        end else if (isa_req.be == 4'b0011) begin
            isa_w16  = isa_req.wdata[15:0];
            isa_is16 = 1'b1;
        end else begin
            isa_w16 = {8'h00, isa_req.wdata[7:0]};
        end
    end

    // ------------------------------------------------------------------------
    // ISA PnP Controller (CTL0044) - Local clk_cpu Domain (0 Wait States)
    // ------------------------------------------------------------------------
    logic        pnp_claim;
    logic [7:0]  pnp_rdata;
    logic        pnp_ldn0_active, pnp_ldn1_active, pnp_ldn2_active;
    logic [15:0] pnp_sb_base, pnp_mpu_base, pnp_opl_base, pnp_game_base;
    logic [15:0] emu_base0, emu_base1, emu_base2;
    logic        pnp_cfg_tog;
    logic [3:0]  pnp_act_irq;
    logic [2:0]  pnp_act_dma8, pnp_act_dma16;

    generate
        if (ENABLE_AWE32 || !ENABLE_GUS) begin : gen_pnp
            sb16_awe_pnp #(
                .ENABLE_EMU8000 (ENABLE_AWE32),
                .USE_MLAB       (USE_MLAB)
            ) u_pnp (
                .clk_cpu     (clk_cpu),
                .pci_ce      (pci_ce),
                .rst         (dev_rst_cpu),
                .en_awe      (en_pnp_cpu),
                .ior         (isa_req.ior),
                .iow         (isa_req.iow),
                .aen         (isa_req.aen),
                .addr        (isa_req.addr[15:0]),
                .wdata       (isa_w16[7:0]),
                .claim       (pnp_claim),
                .rdata       (pnp_rdata),
                .ldn0_active (pnp_ldn0_active),
                .sb_base     (pnp_sb_base),
                .mpu_base    (pnp_mpu_base),
                .opl_base    (pnp_opl_base),
                .ldn1_active (pnp_ldn1_active),
                .game_base   (pnp_game_base),
                .pnp_cfg_tog (pnp_cfg_tog),
                .act_irq     (pnp_act_irq),
                .act_dma8    (pnp_act_dma8),
                .act_dma16   (pnp_act_dma16),
                .ldn2_active (pnp_ldn2_active),
                .emu_base0   (emu_base0),
                .emu_base1   (emu_base1),
                .emu_base2   (emu_base2)
            );
        end else begin : gen_no_pnp
            assign pnp_claim       = 1'b0;
            assign pnp_rdata       = 8'h00;
            assign pnp_ldn0_active = 1'b0;
            assign pnp_sb_base     = 16'h0220;
            assign pnp_mpu_base    = 16'h0330;
            assign pnp_opl_base    = 16'h0388;
            assign pnp_ldn1_active = 1'b0;
            assign pnp_game_base   = 16'h0200;
            assign pnp_cfg_tog     = 1'b0;
            assign pnp_act_irq     = 4'd5;
            assign pnp_act_dma8    = 3'd1;
            assign pnp_act_dma16   = 3'd5;
            assign pnp_ldn2_active = 1'b0;
            assign emu_base0       = 16'h0620;
            assign emu_base1       = 16'h0A20;
            assign emu_base2       = 16'h0E20;
        end
    endgenerate

    wire        ldn0_active = en_pnp_cpu ? pnp_ldn0_active : en_sb_cpu;
    wire        ldn2_active = en_emu_cpu && pnp_ldn2_active;
    wire [15:0] sb_base     = en_pnp_cpu ? pnp_sb_base  : 16'h0220;
    wire [15:0] opl_base    = en_pnp_cpu ? pnp_opl_base : 16'h0388;
    assign      mpu_io_en   = ldn0_active;
    assign      mpu_io_base = en_pnp_cpu ? pnp_mpu_base[11:1] : 11'h198;
    assign      game_io_en  = en_pnp_cpu ? (pnp_ldn1_active && (pnp_game_base[15:12] == 4'h0)) : 1'b1;
    assign      game_io_base = en_pnp_cpu ? pnp_game_base[11:3] : 9'h040;

    logic [15:0] emu_b0_r_q, emu_b0_p2_q;
    logic [15:0] emu_b1_r_q, emu_b1_p2_q;
    logic [15:0] emu_b2_r_q, emu_b2_p2_q;
    logic [9:0]  e22_cnt_q;
    logic        e22_tog_q;
    always_ff @(posedge clk_cpu) begin
        if (ENABLE_AWE32) begin
            emu_b0_r_q  <= emu_base0;
            emu_b0_p2_q <= emu_base0 + 16'd2;
            emu_b1_r_q  <= emu_base1;
            emu_b1_p2_q <= emu_base1 + 16'd2;
            emu_b2_r_q  <= emu_base2;
            emu_b2_p2_q <= emu_base2 + 16'd2;
        end
        if (dev_rst_cpu) begin
            e22_cnt_q <= 10'd0;
            e22_tog_q <= 1'b0;
        end else if (pci_ce) begin
            e22_cnt_q <= e22_cnt_q + 10'd1;
            if (e22_cnt_q == 10'h3FF) e22_tog_q <= ~e22_tog_q;
        end
    end

    // Non-AWE32 ~39 kHz bit-12 sample-tick responder on port 0x0E22 (emu_base2+2) when
    // EMU8000 mode is disabled so bounded-less WC-tick teardown loops exit cleanly in <30 us
    // while leaving 0x0E20..0x0E23 unmapped during PnP BIOS port-conflict probes.
    wire [15:0] e22_stub_port = ENABLE_AWE32 ? emu_b2_p2_q : 16'h0E22;
    wire e22_stub_rd = !isa_req.aen && isa_req.ior && !pnp_claim &&
                       !en_emu_cpu && (isa_req.addr[15:0] == e22_stub_port);

    // ------------------------------------------------------------------------
    // ISA Address Decode (clk_cpu domain) -> Target Selection
    // ------------------------------------------------------------------------
    typedef enum logic [2:0] {
        TGT_NONE = 3'd0,
        TGT_SB16 = 3'd1,
        TGT_OPL3 = 3'd2,
        TGT_EMU  = 3'd3,
        TGT_GF1  = 3'd4
    } io_tgt_e;

    io_tgt_e    dec_tgt;
    logic [4:0] dec_sub;
    logic       dec_16port;

    always_comb begin
        logic [15:0] a;
        a          = isa_req.addr[15:0];
        dec_tgt    = TGT_NONE;
        dec_sub    = 5'd0;
        dec_16port = 1'b0;

        if (!isa_req.aen && (isa_req.ior || isa_req.iow) && !pnp_claim) begin

            // OPL3 primary (0x388..0x38B) & SB Pro aliases (sb+0..3, sb+8..9)
            if (ldn0_active && (a[15:2] == opl_base[15:2])) begin
                dec_tgt = TGT_OPL3;
                dec_sub = {3'd0, a[1:0]};
            end else if (ldn0_active && (a[15:4] == sb_base[15:4])) begin
                case (a[3:0])
                    4'h0, 4'h1, 4'h2, 4'h3: begin
                        dec_tgt = TGT_OPL3;
                        dec_sub = {3'd0, a[1:0]};
                    end
                    4'h8, 4'h9: begin
                        dec_tgt = TGT_OPL3;
                        dec_sub = {4'd0, a[0]};
                    end
                    4'h4, 4'h5, 4'h6, 4'hA, 4'hC, 4'hE, 4'hF: begin
                        dec_tgt = TGT_SB16;
                        dec_sub = {1'b0, a[3:0]};
                    end
                    default: ;
                endcase
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b0_r_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd0; dec_16port = 1'b1;
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b0_p2_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd1; dec_16port = 1'b1;
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b1_r_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd2; dec_16port = 1'b1;
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b1_p2_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd3; dec_16port = 1'b1;
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b2_r_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd4; dec_16port = 1'b1;
            end else if (ENABLE_AWE32 && ldn2_active && (a == emu_b2_p2_q)) begin
                dec_tgt = TGT_EMU; dec_sub = 5'd5; dec_16port = 1'b1;
            end else if (en_gus_cpu && (a[15:4] == 12'h024)) begin
                dec_tgt = TGT_GF1; dec_sub = {1'b0, a[3:0]};
            end else if (en_gus_cpu && (a[15:4] == 12'h034)) begin
                dec_tgt    = TGT_GF1;
                dec_sub    = {1'b1, a[3:0]};
                dec_16port = (a[3:0] == 4'h4) && isa_is16;
            end
        end
    end

    // ------------------------------------------------------------------------
    // clk_cpu <-> clk_aud ISA I/O Toggle-Handshake Bridge (iochrdy wait-stated)
    // ------------------------------------------------------------------------
    logic        io_busy_cpu_q;
    logic        io_req_tog_cpu_q;
    logic        io_ack_meta1, io_ack_meta2;
    io_tgt_e     io_tgt_cpu_q;
    logic        io_wr_cpu_q;
    logic [4:0]  io_sub_cpu_q;
    logic        io_is16_cpu_q;
    logic        io_16port_cpu_q;
    logic [15:0] io_wdata_cpu_q;

    logic        io_req_meta1, io_req_meta2;
    logic        io_ack_aud_q;
    logic        io_servicing_aud_q;
    logic        io_rd_pend_aud_q;
    logic        io_hi_pend_aud_q;
    logic [3:0]  io_sub_aud_q;
    logic [7:0]  io_wdata_aud_q;
    logic [15:0] io_rdata_aud_q;

    wire io_done_cpu = io_busy_cpu_q && (io_ack_meta2 == io_req_tog_cpu_q);

    always_ff @(posedge clk_cpu) begin
        io_ack_meta1 <= io_ack_aud_q;
        io_ack_meta2 <= io_ack_meta1;
        if (dev_rst_cpu) begin
            io_busy_cpu_q    <= 1'b0;
            io_req_tog_cpu_q <= 1'b0;
            io_tgt_cpu_q     <= TGT_NONE;
            io_wr_cpu_q      <= 1'b0;
            io_sub_cpu_q     <= 5'd0;
            io_is16_cpu_q    <= 1'b0;
            io_16port_cpu_q  <= 1'b0;
            io_wdata_cpu_q   <= 16'd0;
        end else if (pci_ce) begin
            if (!io_busy_cpu_q) begin
                if (dec_tgt != TGT_NONE) begin
                    io_busy_cpu_q    <= 1'b1;
                    io_req_tog_cpu_q <= ~io_req_tog_cpu_q;
                    io_tgt_cpu_q     <= dec_tgt;
                    io_wr_cpu_q      <= isa_req.iow;
                    io_sub_cpu_q     <= dec_sub;
                    io_is16_cpu_q    <= isa_is16;
                    io_16port_cpu_q  <= dec_16port;
                    io_wdata_cpu_q   <= isa_w16;
                end
            end else if (io_done_cpu) begin
                io_busy_cpu_q <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // clk_cpu <-> clk_aud ioctl_rom (boot2.rom) Loader Bridge
    // ------------------------------------------------------------------------
    logic        rom_req_tog_cpu_q;
    logic        rom_ack_meta1, rom_ack_meta2;
    logic [19:0] rom_addr_cpu_q;
    logic [15:0] rom_wdata_cpu_q;
    logic        rom_wide_cpu_q;

    logic        rom_req_meta1, rom_req_meta2;
    logic        rom_ack_aud_q;
    wire         rom_busy_cpu = (rom_req_tog_cpu_q != rom_ack_meta2);
    wire         rom_pend_aud = (rom_req_meta2 != rom_ack_aud_q);

    always_ff @(posedge clk_cpu) begin
        rom_ack_meta1 <= rom_ack_aud_q;
        rom_ack_meta2 <= rom_ack_meta1;
        if (rst) begin
            rom_req_tog_cpu_q <= 1'b0;
            rom_addr_cpu_q    <= 20'd0;
            rom_wdata_cpu_q   <= 16'd0;
            rom_wide_cpu_q    <= 1'b1;
        end else if (ioctl_rom.download && ioctl_rom.wr && !rom_busy_cpu) begin
            rom_req_tog_cpu_q <= ~rom_req_tog_cpu_q;
            rom_addr_cpu_q    <= ioctl_rom.byte_addr;
            rom_wdata_cpu_q   <= ioctl_rom.wdata;
            rom_wide_cpu_q    <= ioctl_rom.wide_16;
        end
    end

    assign ioctl_wait = (ENABLE_AWE32 || ENABLE_GUS) ? rom_busy_cpu : 1'b0;

    // ------------------------------------------------------------------------
    // clk_cpu <-> clk_aud 3-Channel DMA Bridge (0=SB8, 1=SB16, 2=GF1)
    // ------------------------------------------------------------------------
    logic [2:0]  aud_dma_req, aud_dma_req_q;
    logic [2:0]  aud_dma_req_meta1, aud_dma_req_meta2;
    logic [2:0]  dma_req_tog_cpu_q;
    logic [2:0]  dma_ack_meta1, dma_ack_meta2;
    logic [15:0] dma_wdata_cpu_q [0:2];
    logic [2:0]  dma_tc_cpu_q;

    logic [2:0]  dma_req_meta1, dma_req_meta2;
    logic [2:0]  dma_ack_aud_q, dma_ack_d1_q, dma_ack_d2_q, dma_ack_d3_q;
    logic [2:0]  dma_ack_pulse;

    // Active DMA & IRQ channel numbers synchronized from clk_aud -> clk_cpu
    logic [2:0]  sb_dma8_ch_aud, sb_dma16_ch_aud, gf1_dma_ch_aud;
    logic [3:0]  sb_irq_num_aud, gf1_irq_num_aud;
    logic        sb_irq_pend_aud, sb_irq_pend_aud_q;
    logic        gf1_irq_pend_aud, gf1_irq_pend_aud_q;
    logic        sb_dma8_is_rd_aud, gf1_dma_is_rd_aud, gf1_dma_is16_aud;
    logic [7:0]  sb_dma8_rdata_aud;
    logic [15:0] gf1_dma_rdata_aud;
    logic        awe_mfben_aud;

    logic [2:0]  sb_dma8_ch_meta1, sb_dma8_ch_meta2;
    logic [2:0]  sb_dma16_ch_meta1, sb_dma16_ch_meta2;
    logic [2:0]  gf1_dma_ch_meta1, gf1_dma_ch_meta2;
    logic [3:0]  sb_irq_num_meta1, sb_irq_num_meta2;
    logic [3:0]  gf1_irq_num_meta1, gf1_irq_num_meta2;
    logic        sb_irq_meta1, sb_irq_meta2;
    logic        gf1_irq_meta1, gf1_irq_meta2;
    logic        mfben_meta1, mfben_meta2;

    // Coalescing PnP LDN 0 IRQ/DMA -> CT1745 Mixer CDC bridge (clk_cpu -> clk_aud)
    logic        pnp_tog_prev_cpu_q;
    logic        pnp_dirty_cpu_q;
    logic        pnp_sync_tog_cpu_q;
    logic [3:0]  pnp_irq_sync_q;
    logic [2:0]  pnp_dma8_sync_q;
    logic [2:0]  pnp_dma16_sync_q;
    logic        pnp_ack_meta1, pnp_ack_meta2;
    logic        pnp_tog_meta1, pnp_tog_meta2;
    logic        pnp_ack_aud_q;
    logic        pnp_cfg_upd_aud;

    wire [3:0] eff_sb_irq    = sb_irq_num_meta2;
    wire [2:0] eff_sb_dma8   = sb_dma8_ch_meta2;
    wire [2:0] eff_sb_dma16  = sb_dma16_ch_meta2;
    assign     sb_claims_irq9 = en_sb_cpu && ldn0_active && (eff_sb_irq == 4'd9);

    always_ff @(posedge clk_cpu) begin
        aud_dma_req_meta1 <= aud_dma_req_q;
        aud_dma_req_meta2 <= aud_dma_req_meta1;
        dma_ack_meta1     <= dma_ack_d3_q;
        dma_ack_meta2     <= dma_ack_meta1;
        pnp_ack_meta1     <= pnp_ack_aud_q;
        pnp_ack_meta2     <= pnp_ack_meta1;
        sb_dma8_ch_meta1  <= sb_dma8_ch_aud;  sb_dma8_ch_meta2  <= sb_dma8_ch_meta1;
        sb_dma16_ch_meta1 <= sb_dma16_ch_aud; sb_dma16_ch_meta2 <= sb_dma16_ch_meta1;
        gf1_dma_ch_meta1  <= gf1_dma_ch_aud;  gf1_dma_ch_meta2  <= gf1_dma_ch_meta1;
        sb_irq_num_meta1  <= sb_irq_num_aud;  sb_irq_num_meta2  <= sb_irq_num_meta1;
        gf1_irq_num_meta1 <= gf1_irq_num_aud; gf1_irq_num_meta2 <= gf1_irq_num_meta1;
        sb_irq_meta1      <= sb_irq_pend_aud_q; sb_irq_meta2    <= sb_irq_meta1;
        gf1_irq_meta1     <= gf1_irq_pend_aud_q; gf1_irq_meta2  <= gf1_irq_meta1;
        mfben_meta1       <= awe_mfben_aud;   mfben_meta2       <= mfben_meta1;

        if (dev_rst_cpu) begin
            pnp_tog_prev_cpu_q <= 1'b0;
            pnp_dirty_cpu_q    <= 1'b0;
            pnp_sync_tog_cpu_q <= 1'b0;
            pnp_irq_sync_q     <= 4'd5;
            pnp_dma8_sync_q    <= 3'd1;
            pnp_dma16_sync_q   <= 3'd5;
        end else begin
            pnp_tog_prev_cpu_q <= pnp_cfg_tog;
            if ((pnp_dirty_cpu_q || (pnp_cfg_tog != pnp_tog_prev_cpu_q)) &&
                (pnp_sync_tog_cpu_q == pnp_ack_meta2)) begin
                pnp_dirty_cpu_q    <= 1'b0;
                pnp_sync_tog_cpu_q <= ~pnp_sync_tog_cpu_q;
                pnp_irq_sync_q     <= pnp_act_irq;
                pnp_dma8_sync_q    <= pnp_act_dma8;
                pnp_dma16_sync_q   <= pnp_act_dma16;
            end else if (pnp_cfg_tog != pnp_tog_prev_cpu_q) begin
                pnp_dirty_cpu_q <= 1'b1;
            end
        end

        if (dev_rst_cpu) begin
            dma_req_tog_cpu_q <= 3'd0;
            dma_tc_cpu_q      <= 3'd0;
            for (int k = 0; k < 3; k++) dma_wdata_cpu_q[k] <= 16'd0;
        end else if (pci_ce) begin
            // Capture 8237A DMA acknowledges with zero wait states
            if (ldn0_active && (eff_sb_dma8 != 3'd4) && isa_req.dack[eff_sb_dma8] && (isa_req.iow || isa_req.ior) &&
                (dma_req_tog_cpu_q[0] == dma_ack_meta2[0])) begin
                dma_req_tog_cpu_q[0] <= ~dma_req_tog_cpu_q[0];
                dma_wdata_cpu_q[0]   <= {8'h00, isa_w16[7:0]};
                dma_tc_cpu_q[0]      <= isa_req.tc;
            end
            if (ldn0_active && (eff_sb_dma16 != 3'd4) && isa_req.dack[eff_sb_dma16] && (isa_req.iow || isa_req.ior) &&
                (eff_sb_dma16 != eff_sb_dma8) &&
                (dma_req_tog_cpu_q[1] == dma_ack_meta2[1])) begin
                dma_req_tog_cpu_q[1] <= ~dma_req_tog_cpu_q[1];
                dma_wdata_cpu_q[1]   <= isa_req.wdata[15:0];
                dma_tc_cpu_q[1]      <= isa_req.tc;
            end
            if (en_gus_cpu && isa_req.dack[gf1_dma_ch_meta2] && (isa_req.iow || isa_req.ior) &&
                (dma_req_tog_cpu_q[2] == dma_ack_meta2[2])) begin
                dma_req_tog_cpu_q[2] <= ~dma_req_tog_cpu_q[2];
                dma_wdata_cpu_q[2]   <= isa_req.wdata[15:0];
                dma_tc_cpu_q[2]      <= isa_req.tc;
            end
        end
    end

    // ------------------------------------------------------------------------
    // ISA Response Combiner (clk_cpu domain)
    // ------------------------------------------------------------------------
    always_comb begin
        isa_rsp = isa_rsp_idle();

        // Interrupts (gated by aud_mode)
        if (en_sb_cpu && ldn0_active && (eff_sb_irq != 4'd0) && sb_irq_meta2) begin
            isa_rsp.irq[eff_sb_irq] = 1'b1;
        end
        if (en_gus_cpu && gf1_irq_meta2) begin
            isa_rsp.irq[gf1_irq_num_meta2] = 1'b1;
        end

        // DMA Requests (asserted only when channel toggle bridge is idle)
        if (en_sb_cpu && ldn0_active && (eff_sb_dma8 != 3'd4) && aud_dma_req_meta2[0] &&
            (dma_req_tog_cpu_q[0] == dma_ack_meta2[0])) begin
            isa_rsp.drq[eff_sb_dma8] = 1'b1;
        end
        if (en_sb_cpu && ldn0_active && (eff_sb_dma16 != 3'd4) && aud_dma_req_meta2[1] &&
            (dma_req_tog_cpu_q[1] == dma_ack_meta2[1])) begin
            isa_rsp.drq[eff_sb_dma16] = 1'b1;
        end
        if (en_gus_cpu && aud_dma_req_meta2[2] && (dma_req_tog_cpu_q[2] == dma_ack_meta2[2])) begin
            isa_rsp.drq[gf1_dma_ch_meta2] = 1'b1;
        end

        // I/O & DMA Read Responses (DMA branch isolated from I/O decode cones)
        if (isa_req.aen) begin
            if (ldn0_active && (eff_sb_dma8 != 3'd4) && isa_req.dack[eff_sb_dma8] && isa_req.ior) begin
                isa_rsp.claim   = 1'b1;
                isa_rsp.iochrdy = 1'b1;
                isa_rsp.rdata   = {4{sb_dma8_rdata_aud}};
            end else if (en_gus_cpu && isa_req.dack[gf1_dma_ch_meta2] && isa_req.ior) begin
                isa_rsp.claim   = 1'b1;
                isa_rsp.iochrdy = 1'b1;
                isa_rsp.rdata   = {gf1_dma_rdata_aud, gf1_dma_rdata_aud};
            end
        end else if (pnp_claim) begin
            isa_rsp.claim   = 1'b1;
            isa_rsp.iochrdy = 1'b1;
            isa_rsp.rdata   = {4{pnp_rdata}};
        end else if (e22_stub_rd) begin
            isa_rsp.claim   = 1'b1;
            isa_rsp.iochrdy = 1'b1;
            isa_rsp.rdata   = {2{3'b111, e22_tog_q, 12'hFFF}};
        end else if (io_busy_cpu_q) begin
            isa_rsp.claim   = 1'b1;
            isa_rsp.iochrdy = io_done_cpu;
            isa_rsp.rdata   = io_16port_cpu_q ? {io_rdata_aud_q, io_rdata_aud_q} : {4{io_rdata_aud_q[7:0]}};
        end else if (dec_tgt != TGT_NONE) begin
            isa_rsp.claim   = 1'b1;
            isa_rsp.iochrdy = 1'b0;
        end
    end

    assign awe_mfben = en_emu_cpu && mfben_meta2;

    // ------------------------------------------------------------------------
    // clk_aud Domain: Submodule Wiring & CDC Dispatch
    // ------------------------------------------------------------------------
    logic        sb_reg_rd, sb_reg_wr;
    logic [7:0]  sb_reg_rdata;
    logic        opl_reg_rd, opl_reg_wr;
    logic [7:0]  opl_reg_rdata;
    logic        emu_reg_req, emu_reg_ready;
    logic [15:0] emu_reg_rdata;
    logic        gf1_reg_req, gf1_reg_ready;
    logic [15:0] gf1_reg_rdata;

    // Sync incoming toggles from clk_cpu into clk_aud
    always_ff @(posedge clk_aud) begin
        io_req_meta1  <= io_req_tog_cpu_q;
        io_req_meta2  <= io_req_meta1;
        rom_req_meta1 <= rom_req_tog_cpu_q;
        rom_req_meta2 <= rom_req_meta1;
        dma_req_meta1 <= dma_req_tog_cpu_q;
        dma_req_meta2 <= dma_req_meta1;
        pnp_tog_meta1 <= pnp_sync_tog_cpu_q;
        pnp_tog_meta2 <= pnp_tog_meta1;

        if (dev_rst_aud) begin
            aud_dma_req_q      <= 3'd0;
            sb_irq_pend_aud_q  <= 1'b0;
            gf1_irq_pend_aud_q <= 1'b0;
            io_ack_aud_q       <= 1'b0;
            io_servicing_aud_q <= 1'b0;
            io_rd_pend_aud_q   <= 1'b0;
            io_hi_pend_aud_q   <= 1'b0;
            io_sub_aud_q       <= 4'd0;
            io_wdata_aud_q     <= 8'h00;
            io_rdata_aud_q     <= 16'd0;
            dma_ack_aud_q      <= 3'd0;
            dma_ack_d1_q       <= 3'd0;
            dma_ack_d2_q       <= 3'd0;
            dma_ack_d3_q       <= 3'd0;
            dma_ack_pulse      <= 3'd0;
            pnp_ack_aud_q      <= 1'b0;
            pnp_cfg_upd_aud    <= 1'b0;
            sb_reg_rd          <= 1'b0;
            sb_reg_wr          <= 1'b0;
            opl_reg_rd         <= 1'b0;
            opl_reg_wr         <= 1'b0;
            emu_reg_req        <= 1'b0;
            gf1_reg_req        <= 1'b0;
        end else begin
            aud_dma_req_q      <= aud_dma_req;
            sb_irq_pend_aud_q  <= sb_irq_pend_aud;
            gf1_irq_pend_aud_q <= gf1_irq_pend_aud;
            sb_reg_rd       <= 1'b0;
            sb_reg_wr       <= 1'b0;
            opl_reg_rd      <= 1'b0;
            opl_reg_wr      <= 1'b0;
            emu_reg_req     <= 1'b0;
            gf1_reg_req     <= 1'b0;
            dma_ack_pulse   <= 3'd0;
            pnp_cfg_upd_aud <= 1'b0;

            if (pnp_tog_meta2 != pnp_ack_aud_q) begin
                pnp_ack_aud_q   <= pnp_tog_meta2;
                pnp_cfg_upd_aud <= 1'b1;
            end

            // DMA acknowledge pulses in clk_aud (delay ack toggle 3 cycles so aud_dma_req_q settles 1 cycle ahead)
            dma_ack_d1_q <= dma_ack_aud_q;
            dma_ack_d2_q <= dma_ack_d1_q;
            dma_ack_d3_q <= dma_ack_d2_q;
            for (int k = 0; k < 3; k++) begin
                if (dma_req_meta2[k] != dma_ack_aud_q[k]) begin
                    dma_ack_aud_q[k] <= dma_req_meta2[k];
                    dma_ack_pulse[k] <= 1'b1;
                end
            end

            // ISA I/O dispatch in clk_aud
            if (io_rd_pend_aud_q) begin
                io_rdata_aud_q   <= {8'h00, (io_tgt_cpu_q == TGT_SB16) ? sb_reg_rdata : opl_reg_rdata};
                io_rd_pend_aud_q <= 1'b0;
                io_ack_aud_q     <= io_req_meta2;
            end else if (io_hi_pend_aud_q) begin
                io_sub_aud_q     <= io_sub_cpu_q[3:0] + 4'd1;
                io_wdata_aud_q   <= io_wdata_cpu_q[15:8];
                sb_reg_wr        <= (io_tgt_cpu_q == TGT_SB16);
                opl_reg_wr       <= (io_tgt_cpu_q == TGT_OPL3);
                io_hi_pend_aud_q <= 1'b0;
                io_ack_aud_q     <= io_req_meta2;
            end else if (!io_servicing_aud_q) begin
                if (io_req_meta2 != io_ack_aud_q) begin
                    case (io_tgt_cpu_q)
                        TGT_SB16: begin
                            io_sub_aud_q   <= io_sub_cpu_q[3:0];
                            io_wdata_aud_q <= io_wdata_cpu_q[7:0];
                            sb_reg_rd      <= !io_wr_cpu_q;
                            sb_reg_wr      <= io_wr_cpu_q;
                            if (!io_wr_cpu_q)        io_rd_pend_aud_q <= 1'b1;
                            else if (io_is16_cpu_q)  io_hi_pend_aud_q <= 1'b1;
                            else                     io_ack_aud_q     <= io_req_meta2;
                        end
                        TGT_OPL3: begin
                            io_sub_aud_q   <= io_sub_cpu_q[3:0];
                            io_wdata_aud_q <= io_wdata_cpu_q[7:0];
                            opl_reg_rd     <= !io_wr_cpu_q;
                            opl_reg_wr     <= io_wr_cpu_q;
                            if (!io_wr_cpu_q)        io_rd_pend_aud_q <= 1'b1;
                            else if (io_is16_cpu_q)  io_hi_pend_aud_q <= 1'b1;
                            else                     io_ack_aud_q     <= io_req_meta2;
                        end
                        TGT_EMU: begin
                            emu_reg_req        <= 1'b1;
                            io_servicing_aud_q <= 1'b1;
                        end
                        TGT_GF1: begin
                            gf1_reg_req        <= 1'b1;
                            io_servicing_aud_q <= 1'b1;
                        end
                        default: begin
                            io_rdata_aud_q <= 16'hFFFF;
                            io_ack_aud_q   <= io_req_meta2;
                        end
                    endcase
                end
            end else begin
                if ((io_tgt_cpu_q == TGT_EMU) && emu_reg_ready) begin
                    io_rdata_aud_q     <= emu_reg_rdata;
                    io_ack_aud_q       <= io_req_meta2;
                    io_servicing_aud_q <= 1'b0;
                end else if ((io_tgt_cpu_q == TGT_GF1) && gf1_reg_ready) begin
                    io_rdata_aud_q     <= gf1_reg_rdata;
                    io_ack_aud_q       <= io_req_meta2;
                    io_servicing_aud_q <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Submodule 1: Shared 90.3168 MHz 64-Slot 16-Bit GPIO SDRAM Controller
    // ------------------------------------------------------------------------
    logic        sdram_init_done;
    logic        emu_v_valid, emu_v_rvalid;
    logic [25:0] emu_v_a0, emu_v_a1, emu_v_a2, emu_v_a3;
    logic [15:0] emu_v_d0, emu_v_d1, emu_v_d2, emu_v_d3;

    logic        fx_op0_valid, fx_op0_we, fx_op1_valid, fx_op1_we, fx_done;
    logic [25:0] fx_op0_addr, fx_op1_addr;
    logic [15:0] fx_op0_wdata, fx_op1_wdata, fx_rdata0, fx_rdata1;

    logic        gf1_v_valid, gf1_v_rvalid;
    logic [25:0] gf1_v_a0, gf1_v_a1;
    logic [15:0] gf1_v_d0, gf1_v_d1;

    aud_sdram_req_t emu_sm_req, gf1_dram_req, host_sdram_req;
    aud_sdram_rsp_t emu_sm_rsp, gf1_dram_rsp, host_sdram_rsp;
    logic           host_allow_rom_wr;
    logic [1:0]     host_owner_q; // 0=none, 1=ioctl_rom, 2=emu_sm, 3=gf1_dram

    always_comb begin
        host_sdram_req    = AUD_SDRAM_REQ_IDLE;
        host_allow_rom_wr = 1'b0;
        if (rom_pend_aud) begin
            host_sdram_req.valid     = 1'b1;
            host_sdram_req.we        = 1'b1;
            host_sdram_req.word_addr = AUD_EMU_ROM_WORD_BASE + {7'd0, rom_addr_cpu_q[19:1]};
            host_sdram_req.wdata     = rom_wide_cpu_q ? rom_wdata_cpu_q : {rom_wdata_cpu_q[7:0], rom_wdata_cpu_q[7:0]};
            host_sdram_req.be        = rom_wide_cpu_q ? 2'b11 : (rom_addr_cpu_q[0] ? 2'b10 : 2'b01);
            host_allow_rom_wr        = 1'b1;
        end else if (emu_sm_req.valid) begin
            host_sdram_req = emu_sm_req;
        end else if (gf1_dram_req.valid) begin
            host_sdram_req = gf1_dram_req;
        end
    end

    // Track which host client was accepted at slot_sub == 1 of slots 50..61
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            host_owner_q  <= 2'd0;
            rom_ack_aud_q <= 1'b0;
        end else begin
            if ((slot_idx >= 6'(AUD_SLOT_HOST_IO_LO)) && (slot_idx <= 6'(AUD_SLOT_HOST_IO_HI)) &&
                (slot_sub == 4'd1) && sdram_init_done) begin
                if (rom_pend_aud)           host_owner_q <= 2'd1;
                else if (emu_sm_req.valid)  host_owner_q <= 2'd2;
                else if (gf1_dram_req.valid) host_owner_q <= 2'd3;
                else                        host_owner_q <= 2'd0;
            end
            if (host_sdram_rsp.ready && (host_owner_q == 2'd1)) begin
                rom_ack_aud_q <= rom_req_meta2;
                host_owner_q  <= 2'd0;
            end else if (host_sdram_rsp.ready) begin
                host_owner_q  <= 2'd0;
            end
        end
    end

    always_comb begin
        emu_sm_rsp   = AUD_SDRAM_RSP_IDLE;
        gf1_dram_rsp = AUD_SDRAM_RSP_IDLE;
        if (host_owner_q == 2'd2) emu_sm_rsp   = host_sdram_rsp;
        if (host_owner_q == 2'd3) gf1_dram_rsp = host_sdram_rsp;
    end

    localparam bit HAS_AUD_SDRAM = (ENABLE_AWE32 || ENABLE_GUS);

    logic             sdr_init_raw, sdr_emu_rv_raw, sdr_fx_done_raw, sdr_gf1_rv_raw;
    logic [15:0]      sdr_emu_d0_raw, sdr_emu_d1_raw, sdr_emu_d2_raw, sdr_emu_d3_raw;
    logic [15:0]      sdr_fx_d0_raw, sdr_fx_d1_raw, sdr_gf1_d0_raw, sdr_gf1_d1_raw;
    aud_sdram_rsp_t   sdr_host_rsp_raw;
    logic             sdr_cke_raw, sdr_dq_oe_raw, sdr_dqml_raw, sdr_dqmh_raw;
    logic             sdr_ncs_raw, sdr_ncas_raw, sdr_nras_raw, sdr_nwe_raw;
    logic [12:0]      sdr_a_raw;
    logic [1:0]       sdr_ba_raw;
    logic [15:0]      sdr_dq_o_raw;

    // Unwrapped instance preserves exact QSF hierarchy path aud_sdram_ctrl:u_sdram;
    // when HAS_AUD_SDRAM=0, constant-0 clocks & unused outputs sweep 100% of logic/M10Ks.
    aud_sdram_ctrl u_sdram (
        .clk_aud           (HAS_AUD_SDRAM ? clk_aud   : 1'b0),
        .clk_sdram         (HAS_AUD_SDRAM ? clk_sdram : 1'b0),
        .rst_aud           (HAS_AUD_SDRAM ? rst_aud   : 1'b1),
        .rst_sdram         (HAS_AUD_SDRAM ? rst_sdram : 1'b1),
        .slot_idx          (HAS_AUD_SDRAM ? slot_idx  : 6'd0),
        .slot_sub          (HAS_AUD_SDRAM ? slot_sub  : 4'd0),
        .init_done         (sdr_init_raw),
        .emu_v_valid       (HAS_AUD_SDRAM ? emu_v_valid : 1'b0),
        .emu_v_addr0       (emu_v_a0),
        .emu_v_addr1       (emu_v_a1),
        .emu_v_addr2       (emu_v_a2),
        .emu_v_addr3       (emu_v_a3),
        .emu_v_rvalid      (sdr_emu_rv_raw),
        .emu_v_rdata0      (sdr_emu_d0_raw),
        .emu_v_rdata1      (sdr_emu_d1_raw),
        .emu_v_rdata2      (sdr_emu_d2_raw),
        .emu_v_rdata3      (sdr_emu_d3_raw),
        .fx_op0_valid      (HAS_AUD_SDRAM ? fx_op0_valid : 1'b0),
        .fx_op0_we         (fx_op0_we),
        .fx_op0_addr       (fx_op0_addr),
        .fx_op0_wdata      (fx_op0_wdata),
        .fx_op1_valid      (HAS_AUD_SDRAM ? fx_op1_valid : 1'b0),
        .fx_op1_we         (fx_op1_we),
        .fx_op1_addr       (fx_op1_addr),
        .fx_op1_wdata      (fx_op1_wdata),
        .fx_done           (sdr_fx_done_raw),
        .fx_rdata0         (sdr_fx_d0_raw),
        .fx_rdata1         (sdr_fx_d1_raw),
        .gf1_v_valid       (HAS_AUD_SDRAM ? gf1_v_valid : 1'b0),
        .gf1_v_addr0       (gf1_v_a0),
        .gf1_v_addr1       (gf1_v_a1),
        .gf1_v_rvalid      (sdr_gf1_rv_raw),
        .gf1_v_rdata0      (sdr_gf1_d0_raw),
        .gf1_v_rdata1      (sdr_gf1_d1_raw),
        .host_req          (HAS_AUD_SDRAM ? host_sdram_req : AUD_SDRAM_REQ_IDLE),
        .host_allow_rom_wr (HAS_AUD_SDRAM ? host_allow_rom_wr : 1'b0),
        .host_rsp          (sdr_host_rsp_raw),
        .sdram_cke         (sdr_cke_raw),
        .sdram_a           (sdr_a_raw),
        .sdram_ba          (sdr_ba_raw),
        .sdram_dq_o        (sdr_dq_o_raw),
        .sdram_dq_oe       (sdr_dq_oe_raw),
        .sdram_dq_i        (HAS_AUD_SDRAM ? sdram_dq_i : 16'd0),
        .sdram_dqml        (sdr_dqml_raw),
        .sdram_dqmh        (sdr_dqmh_raw),
        .sdram_ncs         (sdr_ncs_raw),
        .sdram_ncas        (sdr_ncas_raw),
        .sdram_nras        (sdr_nras_raw),
        .sdram_nwe         (sdr_nwe_raw)
    );

    assign sdram_init_done = HAS_AUD_SDRAM ? sdr_init_raw     : 1'b0;
    assign emu_v_rvalid    = HAS_AUD_SDRAM ? sdr_emu_rv_raw   : 1'b0;
    assign emu_v_d0        = HAS_AUD_SDRAM ? sdr_emu_d0_raw   : 16'd0;
    assign emu_v_d1        = HAS_AUD_SDRAM ? sdr_emu_d1_raw   : 16'd0;
    assign emu_v_d2        = HAS_AUD_SDRAM ? sdr_emu_d2_raw   : 16'd0;
    assign emu_v_d3        = HAS_AUD_SDRAM ? sdr_emu_d3_raw   : 16'd0;
    assign fx_done         = HAS_AUD_SDRAM ? sdr_fx_done_raw  : 1'b1;
    assign fx_rdata0       = HAS_AUD_SDRAM ? sdr_fx_d0_raw    : 16'd0;
    assign fx_rdata1       = HAS_AUD_SDRAM ? sdr_fx_d1_raw    : 16'd0;
    assign gf1_v_rvalid    = HAS_AUD_SDRAM ? sdr_gf1_rv_raw   : 1'b0;
    assign gf1_v_d0        = HAS_AUD_SDRAM ? sdr_gf1_d0_raw   : 16'd0;
    assign gf1_v_d1        = HAS_AUD_SDRAM ? sdr_gf1_d1_raw   : 16'd0;
    assign host_sdram_rsp  = HAS_AUD_SDRAM ? sdr_host_rsp_raw : AUD_SDRAM_RSP_IDLE;
    assign sdram_cke       = HAS_AUD_SDRAM ? sdr_cke_raw      : 1'b0;
    assign sdram_a         = HAS_AUD_SDRAM ? sdr_a_raw        : 13'd0;
    assign sdram_ba        = HAS_AUD_SDRAM ? sdr_ba_raw       : 2'd0;
    assign sdram_dq_o      = HAS_AUD_SDRAM ? sdr_dq_o_raw     : 16'd0;
    assign sdram_dq_oe     = HAS_AUD_SDRAM ? sdr_dq_oe_raw    : 1'b0;
    assign sdram_dqml      = HAS_AUD_SDRAM ? sdr_dqml_raw     : 1'b1;
    assign sdram_dqmh      = HAS_AUD_SDRAM ? sdr_dqmh_raw     : 1'b1;
    assign sdram_ncs       = HAS_AUD_SDRAM ? sdr_ncs_raw      : 1'b1;
    assign sdram_ncas      = HAS_AUD_SDRAM ? sdr_ncas_raw     : 1'b1;
    assign sdram_nras      = HAS_AUD_SDRAM ? sdr_nras_raw     : 1'b1;
    assign sdram_nwe       = HAS_AUD_SDRAM ? sdr_nwe_raw      : 1'b1;

    // ------------------------------------------------------------------------
    // Submodule 2: Sound Blaster 16 DSP v4.05 + CT1745 Mixer
    // ------------------------------------------------------------------------
    logic [4:0]         mix_master_l, mix_master_r;
    logic [4:0]         mix_voice_l,  mix_voice_r;
    logic [4:0]         mix_midi_l,   mix_midi_r;
    logic [4:0]         mix_cd_l,     mix_cd_r;
    logic               sb_dma16_folded;
    logic signed [15:0] sb_pcm_l, sb_pcm_r;

    sb16_dsp #(
        .USE_MLAB (USE_MLAB)
    ) u_sb16 (
        .clk_aud      (clk_aud),
        .rst_aud      (dev_rst_aud),
        .en_awe       (en_sb_aud),
        .reg_rd       (sb_reg_rd),
        .reg_wr       (sb_reg_wr),
        .reg_off      (io_sub_aud_q),
        .reg_wdata    (io_wdata_aud_q),
        .reg_rdata    (sb_reg_rdata),
        .pnp_cfg_upd  (pnp_cfg_upd_aud),
        .pnp_irq_in   (pnp_irq_sync_q),
        .pnp_dma8_in  (pnp_dma8_sync_q),
        .pnp_dma16_in (pnp_dma16_sync_q),
        .dma8_req     (aud_dma_req[0]),
        .dma8_is_read (sb_dma8_is_rd_aud),
        .dma8_rdata   (sb_dma8_rdata_aud),
        .dma8_ack     (dma_ack_pulse[0]),
        .dma8_wdata   (dma_wdata_cpu_q[0][7:0]),
        .dma16_req    (aud_dma_req[1]),
        .dma16_ack    (dma_ack_pulse[1]),
        .dma16_wdata  (dma_wdata_cpu_q[1]),
        .irq_pending  (sb_irq_pend_aud),
        .irq_num      (sb_irq_num_aud),
        .dma8_ch      (sb_dma8_ch_aud),
        .dma16_ch     (sb_dma16_ch_aud),
        .dma16_folded (sb_dma16_folded),
        .awe_mfben    (awe_mfben_aud),
        .mix_master_l (mix_master_l),
        .mix_master_r (mix_master_r),
        .mix_voice_l  (mix_voice_l),
        .mix_voice_r  (mix_voice_r),
        .mix_midi_l   (mix_midi_l),
        .mix_midi_r   (mix_midi_r),
        .mix_cd_l     (mix_cd_l),
        .mix_cd_r     (mix_cd_r),
        .pcm_l        (sb_pcm_l),
        .pcm_r        (sb_pcm_r)
    );

    // ------------------------------------------------------------------------
    // Submodule 3: Yamaha YMF262 (OPL3) FM Synthesizer
    // ------------------------------------------------------------------------
    logic signed [15:0] opl3_l, opl3_r;

    ymf262_opl3 #(
        .USE_MLAB (USE_MLAB)
    ) u_opl3 (
        .clk_aud   (clk_aud),
        .rst_aud   (dev_rst_aud),
        .en_awe    (en_sb_aud),
        .reg_rd    (opl_reg_rd),
        .reg_wr    (opl_reg_wr),
        .port_off  (io_sub_aud_q[1:0]),
        .reg_wdata (io_wdata_aud_q),
        .reg_rdata (opl_reg_rdata),
        .fm_l      (opl3_l),
        .fm_r      (opl3_r)
    );

    // ------------------------------------------------------------------------
    // Submodule 4: E-mu EMU8000 (CT1971) 32-Voice Wavetable + 24-Bit FX Engine
    // ------------------------------------------------------------------------
    logic               fm_passthrough_active;
    logic signed [23:0] emu_pcm_l, emu_pcm_r;

    generate
        if (ENABLE_AWE32) begin : gen_emu8000
            emu8000 u_emu8000 (
                .clk_aud               (clk_aud),
                .rst_aud               (dev_rst_aud),
                .en_awe                (en_emu_aud),
                .slot_idx              (slot_idx),
                .slot_sub              (slot_sub),
                .frame_end             (frame_end),
                .reg_req               (emu_reg_req),
                .reg_wr                (io_wr_cpu_q),
                .port_sel              (io_sub_cpu_q[2:0]),
                .reg_wdata             (io_wdata_cpu_q),
                .reg_ready             (emu_reg_ready),
                .reg_rdata             (emu_reg_rdata),
                .opl3_l                (opl3_l),
                .opl3_r                (opl3_r),
                .fm_passthrough_active (fm_passthrough_active),
                .v_sdram_valid         (emu_v_valid),
                .v_sdram_addr0         (emu_v_a0),
                .v_sdram_addr1         (emu_v_a1),
                .v_sdram_addr2         (emu_v_a2),
                .v_sdram_addr3         (emu_v_a3),
                .v_sdram_rvalid        (emu_v_rvalid),
                .v_sdram_rdata0        (emu_v_d0),
                .v_sdram_rdata1        (emu_v_d1),
                .v_sdram_rdata2        (emu_v_d2),
                .v_sdram_rdata3        (emu_v_d3),
                .fx_op0_valid          (fx_op0_valid),
                .fx_op0_we             (fx_op0_we),
                .fx_op0_addr           (fx_op0_addr),
                .fx_op0_wdata          (fx_op0_wdata),
                .fx_op1_valid          (fx_op1_valid),
                .fx_op1_we             (fx_op1_we),
                .fx_op1_addr           (fx_op1_addr),
                .fx_op1_wdata          (fx_op1_wdata),
                .fx_done               (fx_done),
                .fx_rdata0             (fx_rdata0),
                .fx_rdata1             (fx_rdata1),
                .sm_sdram_req          (emu_sm_req),
                .sm_sdram_rsp          (emu_sm_rsp),
                .pcm_l                 (emu_pcm_l),
                .pcm_r                 (emu_pcm_r)
            );
        end else begin : gen_no_emu8000
            assign emu_reg_ready         = 1'b1;
            assign emu_reg_rdata         = 16'hFFFF;
            assign fm_passthrough_active = 1'b0;
            assign emu_v_valid           = 1'b0;
            assign emu_v_a0              = 26'd0;
            assign emu_v_a1              = 26'd0;
            assign emu_v_a2              = 26'd0;
            assign emu_v_a3              = 26'd0;
            assign fx_op0_valid          = 1'b0;
            assign fx_op0_we             = 1'b0;
            assign fx_op0_addr           = 26'd0;
            assign fx_op0_wdata          = 16'd0;
            assign fx_op1_valid          = 1'b0;
            assign fx_op1_we             = 1'b0;
            assign fx_op1_addr           = 26'd0;
            assign fx_op1_wdata          = 16'd0;
            assign emu_sm_req            = AUD_SDRAM_REQ_IDLE;
            assign emu_pcm_l             = 24'sd0;
            assign emu_pcm_r             = 24'sd0;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Submodule 5: Gravis UltraSound Classic (ICS GF1)
    // ------------------------------------------------------------------------
    logic signed [23:0] gf1_pcm_l, gf1_pcm_r;

    generate
        if (ENABLE_GUS) begin : gen_gf1
            gus_gf1 u_gf1 (
                .clk_aud        (clk_aud),
                .rst_aud        (dev_rst_aud),
                .en_gus         (en_gus_aud),
                .slot_idx       (slot_idx),
                .slot_sub       (slot_sub),
                .reg_req        (gf1_reg_req),
                .reg_wr         (io_wr_cpu_q),
                .port_hi        (io_sub_cpu_q[4]),
                .port_off       (io_sub_cpu_q[3:0]),
                .is_16bit       (io_is16_cpu_q),
                .reg_wdata      (io_wdata_cpu_q),
                .reg_ready      (gf1_reg_ready),
                .reg_rdata      (gf1_reg_rdata),
                .dma_req        (aud_dma_req[2]),
                .dma_is_read    (gf1_dma_is_rd_aud),
                .dma_is_16bit   (gf1_dma_is16_aud),
                .dma_rdata      (gf1_dma_rdata_aud),
                .dma_ack        (dma_ack_pulse[2]),
                .dma_tc         (dma_tc_cpu_q[2]),
                .dma_wdata      (dma_wdata_cpu_q[2]),
                .irq_pending    (gf1_irq_pend_aud),
                .irq_num        (gf1_irq_num_aud),
                .dma_ch         (gf1_dma_ch_aud),
                .v_sdram_valid  (gf1_v_valid),
                .v_sdram_addr0  (gf1_v_a0),
                .v_sdram_addr1  (gf1_v_a1),
                .v_sdram_rvalid (gf1_v_rvalid),
                .v_sdram_rdata0 (gf1_v_d0),
                .v_sdram_rdata1 (gf1_v_d1),
                .dram_sdram_req (gf1_dram_req),
                .dram_sdram_rsp (gf1_dram_rsp),
                .pcm_l          (gf1_pcm_l),
                .pcm_r          (gf1_pcm_r)
            );
        end else begin : gen_no_gf1
            assign gf1_reg_ready     = 1'b1;
            assign gf1_reg_rdata     = 16'hFFFF;
            assign aud_dma_req[2]    = 1'b0;
            assign gf1_dma_is_rd_aud = 1'b0;
            assign gf1_dma_is16_aud  = 1'b0;
            assign gf1_dma_rdata_aud = 16'd0;
            assign gf1_irq_pend_aud  = 1'b0;
            assign gf1_irq_num_aud   = 4'd0;
            assign gf1_dma_ch_aud    = 3'd0;
            assign gf1_v_valid       = 1'b0;
            assign gf1_v_a0          = 26'd0;
            assign gf1_v_a1          = 26'd0;
            assign gf1_dram_req      = AUD_SDRAM_REQ_IDLE;
            assign gf1_pcm_l         = 24'sd0;
            assign gf1_pcm_r         = 24'sd0;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Red Book CD-DA 256x32 Dual-Clock Ring FIFO (1 M10K, 0 DSPs)
    // ------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [31:0] cdda_ram [0:255];
    logic [31:0]        cdda_rd_data_q;

    logic [8:0]         cdda_wptr_q, cdda_wgray_q;
    logic [8:0]         cdda_rptr_q, cdda_rgray_q;
    logic [8:0]         cdda_rgray_cpu_meta1, cdda_rgray_cpu_meta2;
    logic [8:0]         cdda_wgray_aud_meta1, cdda_wgray_aud_meta2;

    logic               cdda_fl_req_cpu_q;
    logic               cdda_fl_req_aud_meta1, cdda_fl_req_aud_meta2;
    logic               cdda_fl_ack_aud_q;
    logic               cdda_fl_ack_cpu_meta1, cdda_fl_ack_cpu_meta2;

    logic               cdda_play_aud_meta1, cdda_play_aud_meta2;
    logic [5:0]         cdda_att_l_cpu_q, cdda_att_r_cpu_q;
    logic [5:0]         cdda_att_l_meta1, cdda_att_l_meta2;
    logic [5:0]         cdda_att_r_meta1, cdda_att_r_meta2;
    logic               cdda_need_q, cdda_empty_q;

    function automatic logic [8:0] gray2bin9(input logic [8:0] g);
        logic [8:0] b;
        b[8] = g[8];
        for (int k = 7; k >= 0; k = k - 1) b[k] = b[k + 1] ^ g[k];
        return b;
    endfunction

    wire [8:0] cdda_rptr_cpu = gray2bin9(cdda_rgray_cpu_meta2);
    wire [8:0] cdda_used_cpu = cdda_wptr_q - cdda_rptr_cpu;
    wire [8:0] cdda_wptr_inc = cdda_wptr_q + 9'd1;
    wire       cdda_can_push = cdda_in.push && !cdda_fl_req_cpu_q && !cdda_fl_ack_cpu_meta2 &&
                               (cdda_used_cpu < 9'd255);

    always_ff @(posedge clk_cpu) begin
        if (cdda_can_push) begin
            cdda_ram[cdda_wptr_q[7:0]] <= {cdda_in.right, cdda_in.left};
        end
    end

    always_ff @(posedge clk_cpu) begin
        cdda_rgray_cpu_meta1  <= cdda_rgray_q;
        cdda_rgray_cpu_meta2  <= cdda_rgray_cpu_meta1;
        cdda_fl_ack_cpu_meta1 <= cdda_fl_ack_aud_q;
        cdda_fl_ack_cpu_meta2 <= cdda_fl_ack_cpu_meta1;

        if (dev_rst_cpu) begin
            cdda_fl_req_cpu_q <= 1'b1;
            cdda_wptr_q       <= 9'd0;
            cdda_wgray_q      <= 9'd0;
            cdda_need_q       <= 1'b0;
            cdda_empty_q      <= 1'b1;
            cdda_att_l_cpu_q  <= 6'd32;
            cdda_att_r_cpu_q  <= 6'd32;
        end else begin
            cdda_att_l_cpu_q <= (cdda_in.vol_l == 8'hFF) ? 6'd32 : {1'b0, cdda_in.vol_l[7:3]};
            cdda_att_r_cpu_q <= (cdda_in.vol_r == 8'hFF) ? 6'd32 : {1'b0, cdda_in.vol_r[7:3]};

            if (cdda_in.flush) begin
                cdda_fl_req_cpu_q <= 1'b1;
                cdda_wptr_q       <= 9'd0;
                cdda_wgray_q      <= 9'd0;
            end else if (cdda_fl_req_cpu_q && cdda_fl_ack_cpu_meta2) begin
                cdda_fl_req_cpu_q <= 1'b0;
            end else if (cdda_can_push) begin
                cdda_wptr_q  <= cdda_wptr_inc;
                cdda_wgray_q <= (cdda_wptr_inc >> 1) ^ cdda_wptr_inc;
            end

            cdda_need_q  <= !cdda_fl_req_cpu_q && !cdda_fl_ack_cpu_meta2 && !cdda_in.flush &&
                            (cdda_used_cpu <= 9'd126);
            cdda_empty_q <= !cdda_fl_req_cpu_q && !cdda_in.flush && (cdda_used_cpu == 9'd0);
        end
    end

    assign cdda_need_data  = cdda_need_q;
    assign cdda_fifo_empty = cdda_empty_q;

    wire [8:0] cdda_wptr_aud = gray2bin9(cdda_wgray_aud_meta2);
    wire [8:0] cdda_rptr_inc = cdda_rptr_q + 9'd1;

    always_ff @(posedge clk_aud) begin
        cdda_rd_data_q <= cdda_ram[cdda_rptr_q[7:0]];
    end

    logic signed [15:0] cdda_raw_l_q, cdda_raw_r_q;
    logic signed [21:0] cdda_acc_q, cdda_sh_q;
    logic [5:0]         cdda_mul_q;
    logic signed [23:0] cd_l24_q, cd_r24_q;

    wire [4:0] eff_cd_vol_l = en_sb_aud ? mix_cd_l : ((en_emu_aud || en_gus_aud) ? 5'd24 : 5'd0);
    wire [4:0] eff_cd_vol_r = en_sb_aud ? mix_cd_r : ((en_emu_aud || en_gus_aud) ? 5'd24 : 5'd0);

    always_ff @(posedge clk_aud) begin
        cdda_wgray_aud_meta1  <= cdda_wgray_q;
        cdda_wgray_aud_meta2  <= cdda_wgray_aud_meta1;
        cdda_fl_req_aud_meta1 <= cdda_fl_req_cpu_q;
        cdda_fl_req_aud_meta2 <= cdda_fl_req_aud_meta1;
        cdda_play_aud_meta1   <= cdda_in.playing;
        cdda_play_aud_meta2   <= cdda_play_aud_meta1;
        cdda_att_l_meta1      <= cdda_att_l_cpu_q;
        cdda_att_l_meta2      <= cdda_att_l_meta1;
        cdda_att_r_meta1      <= cdda_att_r_cpu_q;
        cdda_att_r_meta2      <= cdda_att_r_meta1;

        if (dev_rst_aud) begin
            cdda_rptr_q       <= 9'd0;
            cdda_rgray_q      <= 9'd0;
            cdda_fl_ack_aud_q <= 1'b0;
            cdda_raw_l_q      <= 16'sd0;
            cdda_raw_r_q      <= 16'sd0;
            cdda_acc_q        <= 22'sd0;
            cdda_sh_q         <= 22'sd0;
            cdda_mul_q        <= 6'd0;
            cd_l24_q          <= 24'sd0;
            cd_r24_q          <= 24'sd0;
        end else begin
            if (cdda_fl_req_aud_meta2) begin
                cdda_rptr_q       <= 9'd0;
                cdda_rgray_q      <= 9'd0;
                cdda_fl_ack_aud_q <= 1'b1;
                cdda_raw_l_q      <= 16'sd0;
                cdda_raw_r_q      <= 16'sd0;
            end else begin
                cdda_fl_ack_aud_q <= 1'b0;
                if (frame_cnt_q == 10'd991) begin
                    if (cdda_play_aud_meta2 && (cdda_rptr_q != cdda_wptr_aud)) begin
                        cdda_raw_l_q <= $signed(cdda_rd_data_q[15:0]);
                        cdda_raw_r_q <= $signed(cdda_rd_data_q[31:16]);
                        cdda_rptr_q  <= cdda_rptr_inc;
                        cdda_rgray_q <= (cdda_rptr_inc >> 1) ^ cdda_rptr_inc;
                    end else begin
                        cdda_raw_l_q <= 16'sd0;
                        cdda_raw_r_q <= 16'sd0;
                    end
                end
            end

            // Time-shared 1-bit/cycle shift-add CD-DA volume scaler in slots 62..63 (0 DSPs, 0 barrel shifters)
            if (&frame_cnt_q[9:5]) begin
                automatic logic is_r   = frame_cnt_q[4];
                automatic logic is_st1 = frame_cnt_q[3];
                if (frame_cnt_q[2:0] == 3'd0) begin
                    automatic logic signed [15:0] src16 = is_st1 ? cdda_acc_q[20:5] : (is_r ? cdda_raw_r_q : cdda_raw_l_q);
                    cdda_acc_q <= 22'sd0;
                    cdda_sh_q  <= {{6{src16[15]}}, src16};
                    cdda_mul_q <= is_st1 ? {1'b0, (is_r ? eff_cd_vol_r : eff_cd_vol_l)}
                                         : (is_r ? cdda_att_r_meta2 : cdda_att_l_meta2);
                end else begin
                    if (cdda_mul_q[0]) cdda_acc_q <= cdda_acc_q + cdda_sh_q;
                    cdda_sh_q  <= {cdda_sh_q[20:0], 1'b0};
                    cdda_mul_q <= {1'b0, cdda_mul_q[5:1]};
                    if (frame_cnt_q[3:0] == 4'd14) begin
                        if (is_r) cd_r24_q <= {cdda_acc_q, 2'b00};
                        else      cd_l24_q <= {cdda_acc_q, 2'b00};
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 24-Bit Signed Stereo 44.1 kHz Master Mixer (2 Cyclone V DSP blocks)
    // ------------------------------------------------------------------------
    (* multstyle = "dsp" *) wire signed [21:0] sb_l_mul  = sb_pcm_l * $signed({1'b0, mix_voice_l});
    (* multstyle = "dsp" *) wire signed [21:0] fm_l_mul  = opl3_l   * $signed({1'b0, mix_midi_l});
    (* multstyle = "dsp" *) wire signed [21:0] sb_r_mul  = sb_pcm_r * $signed({1'b0, mix_voice_r});
    (* multstyle = "dsp" *) wire signed [21:0] fm_r_mul  = opl3_r   * $signed({1'b0, mix_midi_r});

    logic signed [23:0] pcm_l_out_q, pcm_r_out_q;
    logic               pcm_valid_q;

    always_ff @(posedge clk_aud) begin
        if (dev_rst_aud) begin
            pcm_l_out_q <= 24'sd0;
            pcm_r_out_q <= 24'sd0;
            pcm_valid_q <= 1'b0;
        end else begin
            pcm_valid_q <= frame_end;
            if (frame_end) begin
                logic signed [25:0] mix_l, mix_r;
                logic signed [23:0] sb_l24, sb_r24, fm_l24, fm_r24;

                sb_l24 = {sb_l_mul, 2'b00};
                sb_r24 = {sb_r_mul, 2'b00};
                fm_l24 = fm_passthrough_active ? 24'sd0 : {fm_l_mul, 2'b00};
                fm_r24 = fm_passthrough_active ? 24'sd0 : {fm_r_mul, 2'b00};

                mix_l = (en_sb_aud  ? ({{2{sb_l24[23]}}, sb_l24} +
                                       {{2{fm_l24[23]}}, fm_l24}) : 26'sd0) +
                        {{2{cd_l24_q[23]}}, cd_l24_q} +
                        (en_emu_aud ? {{2{emu_pcm_l[23]}}, emu_pcm_l} : 26'sd0) +
                        (en_gus_aud ? {{2{gf1_pcm_l[23]}}, gf1_pcm_l} : 26'sd0);

                mix_r = (en_sb_aud  ? ({{2{sb_r24[23]}}, sb_r24} +
                                       {{2{fm_r24[23]}}, fm_r24}) : 26'sd0) +
                        {{2{cd_r24_q[23]}}, cd_r24_q} +
                        (en_emu_aud ? {{2{emu_pcm_r[23]}}, emu_pcm_r} : 26'sd0) +
                        (en_gus_aud ? {{2{gf1_pcm_r[23]}}, gf1_pcm_r} : 26'sd0);

                if (mix_l > 26'sd8388607)       pcm_l_out_q <= 24'sd8388607;
                else if (mix_l < -26'sd8388608) pcm_l_out_q <= 24'sh800000;
                else                            pcm_l_out_q <= mix_l[23:0];

                if (mix_r > 26'sd8388607)       pcm_r_out_q <= 24'sd8388607;
                else if (mix_r < -26'sd8388608) pcm_r_out_q <= 24'sh800000;
                else                            pcm_r_out_q <= mix_r[23:0];
            end
        end
    end

    assign pcm_out.valid_44k1 = pcm_valid_q;
    assign pcm_out.left       = pcm_l_out_q;
    assign pcm_out.right      = pcm_r_out_q;

endmodule
