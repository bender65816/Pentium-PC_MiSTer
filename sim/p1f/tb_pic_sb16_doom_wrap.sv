// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Coupled PIIX4 8259A/8254/8237A + SB16/OPL3 audio_subsys Verilator wrapper
// exercising async clk_aud <-> clk_cpu CDC, Auto-Init DMA, and HOST_SPEC_INTA
// under concurrent IRQ collisions for both USE_MLAB=0 and USE_MLAB=1.

module tb_pic_sb16_doom_wrap
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*, aud_sdram_pkg::*;
#(
    parameter bit USE_MLAB = 1'b0
) (
    input  logic               clk_cpu,
    input  logic               pci_ce,
    input  logic               clk_aud,
    input  logic               rst,
    input  logic               por_rst,
    input  logic [1:0]         aud_mode,
    input  logic [15:0]        ext_isa_irq,

    // Optional orphaned DMA1 write injection when ISA bus is idle
    input  logic               orphan_dack1_iow,
    input  logic [7:0]         orphan_dack1_data,

    // Host bus
    input  logic               h_valid,
    input  logic               h_is_io,
    input  logic               h_is_special,
    input  logic [2:0]         h_special_cyc,
    input  logic               h_we,
    input  logic [31:0]        h_addr,
    input  logic [63:0]        h_wdata,
    input  logic [7:0]         h_be,
    output logic               h_ready,
    output logic               h_rvalid,
    output logic [63:0]        h_rdata,

    // CPU interrupt line
    output logic               sb_intr,

    // Backing DDR3 RAM
    output logic               ddr_valid,
    output logic               ddr_we,
    output logic [28:0]        ddr_addr,
    output logic [63:0]        ddr_wdata,
    output logic [7:0]         ddr_be,
    output logic [7:0]         ddr_burstcnt,
    input  logic               ddr_ready,
    input  logic               ddr_rvalid,
    input  logic [63:0]        ddr_rdata,

    // 44.1 kHz mixed stereo PCM output
    output logic               pcm_valid,
    output logic signed [23:0] pcm_l,
    output logic signed [23:0] pcm_r,

    // Audio PnP sideband exports
    output logic               game_io_en,
    output logic [11:3]        game_io_base,
    output logic               sb_claims_irq9
);

    blk_hps_i_t [3:0] ide_blk_i;
    blk_hps_o_t [3:0] ide_blk_o_unused;
    host_req_t        host_req;
    host_rsp_t        host_rsp;
    snoop_req_t       snoop_req_unused;
    snoop_rsp_t       snoop_rsp;
    cpu_sideband_t    sideband;
    pci_m2t_t         pci_m2t_unused;
    pci_t2m_t         pci_t2m;
    pci_bm_req_t      pci_bm_req;
    pci_bm_rsp_t      pci_bm_rsp_unused;
    isa_req_t         isa_req_chip, isa_req_aud;
    isa_rsp_t         isa_rsp_aud, isa_rsp_chip;
    ddr3_req_t        ddr3_req;
    ddr3_rsp_t        ddr3_rsp, nic_ddr_rsp_unused;
    vram_fast_req_t   vram_fast_req_unused;
    cdda_stream_t     cdda_stream;
    logic             cdda_need_data, cdda_fifo_empty;
    aud_pcm_t         pcm_out;

    logic             bios_wait_unused;
    logic             pc_spkr_unused;
    logic             acpi_off_unused;
    logic [7:0]       post_unused;
    logic             aud_wait_unused;
    logic             awe_mfben_unused;
    logic             mpu_en_unused;
    logic [10:0]      mpu_base_unused;
    logic             sdram_cke_unused, sdram_oe_unused, sdram_dqml_unused, sdram_dqmh_unused;
    logic             sdram_ncs_unused, sdram_ncas_unused, sdram_nras_unused, sdram_nwe_unused;
    logic [12:0]      sdram_a_unused;
    logic [1:0]       sdram_ba_unused;
    logic [15:0]      sdram_dq_o_unused;

    always_comb begin
        for (int i = 0; i < 4; i = i + 1) ide_blk_i[i] = BLK_HPS_I_IDLE;

        host_req             = '0;
        host_req.valid       = h_valid;
        host_req.is_io       = h_is_io;
        host_req.is_special  = h_is_special;
        host_req.special_cyc = host_special_e'(h_special_cyc);
        host_req.smiact_n    = 1'b1;
        host_req.we          = h_we;
        host_req.addr        = h_addr;
        host_req.wdata       = h_wdata;
        host_req.be          = h_be;

        snoop_rsp           = '0;
        snoop_rsp.ready     = 1'b1;
        pci_t2m             = '0;
        pci_t2m.rdata       = 32'hFFFF_FFFF;
        pci_bm_req          = '0;

        ddr3_rsp.ready      = ddr_ready;
        ddr3_rsp.rvalid     = ddr_rvalid;
        ddr3_rsp.rdata      = ddr_rdata;

        isa_req_aud = isa_req_chip;
        if (orphan_dack1_iow && !isa_req_chip.ior && !isa_req_chip.iow && !isa_req_chip.aen) begin
            isa_req_aud.aen   = 1'b1;
            isa_req_aud.iow   = 1'b1;
            isa_req_aud.dack  = 8'h02;
            isa_req_aud.be    = 4'b0001;
            isa_req_aud.wdata = {24'd0, orphan_dack1_data};
        end

        isa_rsp_chip     = isa_rsp_aud;
        isa_rsp_chip.irq = isa_rsp_aud.irq | ext_isa_irq;
    end

    chipset_430tx_piix4 #(
        .DOS_ULTIMATE (1'b1)
    ) u_chipset (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (rst),
        .por_rst       (por_rst),
        .fdd0_present  (1'b0),
        .fdd1_present  (1'b0),
        .cfg_cpu_freq  (3'd0),
        .cfg_id_440fx  (1'b0),
        .cfg_ram_sz    (3'd3),
        .cfg_sharefs_en(1'b1),
        .hps_rtc       (65'd0),
        .bios_ioctl    (ROM_IOCTL_IDLE),
        .bios_wait     (bios_wait_unused),
        .ide_blk_i     (ide_blk_i),
        .ide_blk_o     (ide_blk_o_unused),
        .host_req      (host_req),
        .host_rsp      (host_rsp),
        .snoop_req     (snoop_req_unused),
        .snoop_rsp     (snoop_rsp),
        .sideband      (sideband),
        .pci_m2t       (pci_m2t_unused),
        .pci_t2m       (pci_t2m),
        .pci_bm_req    (pci_bm_req),
        .pci_bm_rsp    (pci_bm_rsp_unused),
        .pirq_n        (4'hF),
        .isa_req       (isa_req_chip),
        .isa_rsp       (isa_rsp_chip),
        .ddr3_req      (ddr3_req),
        .ddr3_rsp      (ddr3_rsp),
        .kbc_a20_gate  (1'b1),
        .kbc_a20_we    (1'b0),
        .kbc_rc_pulse  (1'b0),
        .pc_spkr_out   (pc_spkr_unused),
        .acpi_soft_off (acpi_off_unused),
        .port80_post   (post_unused),
        .et6k_fast_cfg (ET6K_FAST_CFG_IDLE),
        .vram_fast_req (vram_fast_req_unused),
        .vram_fast_rsp (VRAM_FAST_RSP_IDLE),
        .nic_ddr_req   (DDR3_REQ_IDLE),
        .nic_ddr_rsp   (nic_ddr_rsp_unused),
        .cdda_out      (cdda_stream),
        .cdda_need_data(cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty)
    );

    audio_subsys #(
        .ENABLE_AWE32 (1'b0),
        .ENABLE_GUS   (1'b0),
        .USE_MLAB     (USE_MLAB)
    ) u_audio (
        .clk_cpu     (clk_cpu),
        .pci_ce      (pci_ce),
        .clk_aud     (clk_aud),
        .clk_sdram   (1'b0),
        .rst         (rst),
        .soft_rst    (1'b0),
        .aud_mode    (aud_mode_e'(aud_mode)),
        .isa_req     (isa_req_aud),
        .isa_rsp     (isa_rsp_aud),
        .ioctl_rom   ('0),
        .ioctl_wait  (aud_wait_unused),
        .awe_mfben      (awe_mfben_unused),
        .mpu_io_en      (mpu_en_unused),
        .mpu_io_base    (mpu_base_unused),
        .game_io_en     (game_io_en),
        .game_io_base   (game_io_base),
        .sb_claims_irq9 (sb_claims_irq9),
        .cdda_in        (cdda_stream),
        .cdda_need_data (cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty),
        .pcm_out        (pcm_out),
        .sdram_cke   (sdram_cke_unused),
        .sdram_a     (sdram_a_unused),
        .sdram_ba    (sdram_ba_unused),
        .sdram_dq_o  (sdram_dq_o_unused),
        .sdram_dq_oe (sdram_oe_unused),
        .sdram_dq_i  (16'd0),
        .sdram_dqml  (sdram_dqml_unused),
        .sdram_dqmh  (sdram_dqmh_unused),
        .sdram_ncs   (sdram_ncs_unused),
        .sdram_ncas  (sdram_ncas_unused),
        .sdram_nras  (sdram_nras_unused),
        .sdram_nwe   (sdram_nwe_unused)
    );

    assign h_ready      = host_rsp.ready;
    assign h_rvalid     = host_rsp.rvalid;
    assign h_rdata      = host_rsp.rdata;
    assign sb_intr      = sideband.intr;

    assign ddr_valid    = ddr3_req.valid;
    assign ddr_we       = ddr3_req.we;
    assign ddr_addr     = ddr3_req.addr;
    assign ddr_wdata    = ddr3_req.wdata;
    assign ddr_be       = ddr3_req.be;
    assign ddr_burstcnt = ddr3_req.burstcnt;

    assign pcm_valid    = pcm_out.valid_44k1;
    assign pcm_l        = pcm_out.left;
    assign pcm_r        = pcm_out.right;

endmodule
