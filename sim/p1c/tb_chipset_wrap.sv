// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Testbench wrapper flattening packed structs of chipset_430tx_piix4.

module tb_chipset_wrap
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic        por_rst,
    input  logic        fdd0_present,
    input  logic        cfg_id_440fx,
    input  logic [2:0]  cfg_ram_sz,
    input  logic        cfg_sharefs_en,
    input  logic [64:0] hps_rtc,

    // bios_ioctl
    input  logic        bio_download,
    input  logic [7:0]  bio_index,
    input  logic        bio_wr,
    input  logic [24:0] bio_addr,
    input  logic [15:0] bio_dout,
    output logic        bios_wait,

    // IDE HPS block channels 0 (Pri-M HDD) and 2 (Sec-M ATAPI CD-ROM)
    input  logic [3:0]  ide_img_mounted,
    input  logic [3:0]  ide_img_readonly,
    input  logic [63:0] ide_img_size_0,
    input  logic [63:0] ide_img_size_2,
    input  logic [3:0]  ide_sd_ack,
    input  logic [8:0]  ide_sd_buff_addr_0,
    input  logic [15:0] ide_sd_buff_dout_0,
    input  logic        ide_sd_buff_wr_0,
    input  logic [8:0]  ide_sd_buff_addr_2,
    input  logic [15:0] ide_sd_buff_dout_2,
    input  logic        ide_sd_buff_wr_2,

    output logic [31:0] ide_sd_lba_0,
    output logic [5:0]  ide_sd_blk_cnt_0,
    output logic        ide_sd_rd_0,
    output logic        ide_sd_wr_0,
    output logic [15:0] ide_sd_buff_din_0,
    output logic [31:0] ide_sd_lba_2,
    output logic [5:0]  ide_sd_blk_cnt_2,
    output logic        ide_sd_rd_2,
    output logic        ide_sd_wr_2,
    output logic [15:0] ide_sd_buff_din_2,

    // Host bus
    input  logic        h_valid,
    input  logic        h_is_io,
    input  logic        h_is_code,
    input  logic        h_is_special,
    input  logic [2:0]  h_special_cyc,
    input  logic        h_smiact_n,
    input  logic        h_we,
    input  logic        h_lock,
    input  logic        h_burst4,
    input  logic [31:0] h_addr,
    input  logic [63:0] h_wdata,
    input  logic [7:0]  h_be,
    output logic        h_ready,
    output logic        h_rvalid,
    output logic [63:0] h_rdata,
    output logic        h_ken_n,

    // Snoop
    output logic        sn_valid,
    output logic        sn_inv,
    output logic [26:0] sn_addr,
    input  logic        sn_ready,
    input  logic        sn_hit_dirty,
    input  logic        sn_wb_done,

    // Sideband
    output logic        sb_intr,
    output logic        sb_nmi,
    output logic        sb_smi_n,
    output logic        sb_init_n,
    output logic        sb_a20m_n,
    output logic        sb_cpurst,

    // External PCI
    output logic        pm_valid,
    output logic [1:0]  pm_space,
    output logic        pm_we,
    output logic [15:0] pm_bdf,
    output logic [31:0] pm_addr,
    output logic [31:0] pm_wdata,
    output logic [3:0]  pm_be,
    input  logic        pt_devsel,
    input  logic        pt_ready,
    input  logic [31:0] pt_rdata,

    input  logic        pbm_valid,
    input  logic        pbm_we,
    input  logic [31:0] pbm_addr,
    input  logic [31:0] pbm_wdata,
    input  logic [3:0]  pbm_be,
    output logic        pbm_ready,
    output logic        pbm_rvalid,
    output logic [31:0] pbm_rdata,
    input  logic [3:0]  pirq_n,

    // ISA bus
    output logic        isa_ior,
    output logic        isa_iow,
    output logic        isa_memr,
    output logic        isa_memw,
    output logic        isa_aen,
    output logic [23:0] isa_addr,
    output logic [31:0] isa_wdata,
    output logic [3:0]  isa_be,
    output logic [7:0]  isa_dack,
    output logic        isa_tc,
    input  logic        isa_claim,
    input  logic        isa_iochrdy,
    input  logic        isa_iochk_n,
    input  logic [31:0] isa_rdata,
    input  logic [15:0] isa_irq,
    input  logic [7:0]  isa_drq,

    // DDR3
    output logic        ddr_valid,
    output logic        ddr_we,
    output logic [28:0] ddr_addr,
    output logic [63:0] ddr_wdata,
    output logic [7:0]  ddr_be,
    output logic [7:0]  ddr_burstcnt,
    input  logic        ddr_ready,
    input  logic        ddr_rvalid,
    input  logic [63:0] ddr_rdata,

    // Direct NIC DDR3 mailbox port (active under DOS_ULTIMATE=1)
    input  logic        nic_ddr_valid,
    input  logic        nic_ddr_we,
    input  logic [28:0] nic_ddr_addr,
    input  logic [63:0] nic_ddr_wdata,
    input  logic [7:0]  nic_ddr_be,
    output logic        nic_ddr_ready,
    output logic        nic_ddr_rvalid,
    output logic [63:0] nic_ddr_rdata,

    output logic        pc_spkr_out,
    output logic        acpi_soft_off,
    output logic [7:0]  port80_post,

    // Red Book CD-DA audio stream & FIFO flow-control (for ATAPI CD-DA tests)
    output logic        cdda_flush,
    output logic        cdda_playing,
    output logic        cdda_push,
    output logic [15:0] cdda_left,
    output logic [15:0] cdda_right,
    output logic [7:0]  cdda_vol_l,
    output logic [7:0]  cdda_vol_r,
    input  logic        cdda_need_data,
    input  logic        cdda_fifo_empty
);

    rom_ioctl_t       bios_ioctl;
    cdda_stream_t     cdda_out;
    blk_hps_i_t [3:0] ide_blk_i;
    blk_hps_o_t [3:0] ide_blk_o;
    host_req_t        host_req;
    host_rsp_t        host_rsp;
    snoop_req_t       snoop_req;
    snoop_rsp_t       snoop_rsp;
    cpu_sideband_t    sideband;
    pci_m2t_t         pci_m2t;
    pci_t2m_t         pci_t2m;
    pci_bm_req_t      pci_bm_req;
    pci_bm_rsp_t      pci_bm_rsp;
    isa_req_t         isa_req;
    isa_rsp_t         isa_rsp;
    ddr3_req_t        ddr3_req, nic_ddr_req;
    ddr3_rsp_t        ddr3_rsp, nic_ddr_rsp;
    vram_fast_req_t   vram_fast_req_unused;

    always_comb begin
        bios_ioctl.download = bio_download;
        bios_ioctl.index    = bio_index;
        bios_ioctl.wr       = bio_wr;
        bios_ioctl.addr     = bio_addr;
        bios_ioctl.dout     = bio_dout;

        for (int i = 0; i < 4; i = i + 1) ide_blk_i[i] = BLK_HPS_I_IDLE;
        ide_blk_i[0].img_mounted  = ide_img_mounted[0];
        ide_blk_i[0].img_readonly = ide_img_readonly[0];
        ide_blk_i[0].img_size     = ide_img_size_0;
        ide_blk_i[0].sd_ack       = ide_sd_ack[0];
        ide_blk_i[0].sd_buff_addr = ide_sd_buff_addr_0;
        ide_blk_i[0].sd_buff_dout = ide_sd_buff_dout_0;
        ide_blk_i[0].sd_buff_wr   = ide_sd_buff_wr_0;

        ide_blk_i[2].img_mounted  = ide_img_mounted[2];
        ide_blk_i[2].img_readonly = ide_img_readonly[2];
        ide_blk_i[2].img_size     = ide_img_size_2;
        ide_blk_i[2].sd_ack       = ide_sd_ack[2];
        ide_blk_i[2].sd_buff_addr = ide_sd_buff_addr_2;
        ide_blk_i[2].sd_buff_dout = ide_sd_buff_dout_2;
        ide_blk_i[2].sd_buff_wr   = ide_sd_buff_wr_2;

        host_req.valid       = h_valid;
        host_req.is_io       = h_is_io;
        host_req.is_code     = h_is_code;
        host_req.is_special  = h_is_special;
        host_req.special_cyc = host_special_e'(h_special_cyc);
        host_req.smiact_n    = h_smiact_n;
        host_req.we          = h_we;
        host_req.lock        = h_lock;
        host_req.burst4      = h_burst4;
        host_req.addr        = h_addr;
        host_req.wdata       = h_wdata;
        host_req.be          = h_be;

        snoop_rsp.ready     = sn_ready;
        snoop_rsp.hit_dirty = sn_hit_dirty;
        snoop_rsp.wb_done   = sn_wb_done;

        pci_t2m.devsel = pt_devsel;
        pci_t2m.ready  = pt_ready;
        pci_t2m.rdata  = pt_rdata;

        pci_bm_req.valid      = pbm_valid;
        pci_bm_req.we         = pbm_we;
        pci_bm_req.addr       = pbm_addr;
        pci_bm_req.wdata      = pbm_wdata;
        pci_bm_req.be         = pbm_be;
        pci_bm_req.burst_cont = 1'b0;

        isa_rsp.claim   = isa_claim;
        isa_rsp.iochrdy = isa_iochrdy;
        isa_rsp.iochk_n = isa_iochk_n;
        isa_rsp.rdata   = isa_rdata;
        isa_rsp.irq     = isa_irq;
        isa_rsp.drq     = isa_drq;

        ddr3_rsp.ready  = ddr_ready;
        ddr3_rsp.rvalid = ddr_rvalid;
        ddr3_rsp.rdata  = ddr_rdata;

        nic_ddr_req          = DDR3_REQ_IDLE;
        nic_ddr_req.valid    = nic_ddr_valid;
        nic_ddr_req.we       = nic_ddr_we;
        nic_ddr_req.addr     = nic_ddr_addr;
        nic_ddr_req.wdata    = nic_ddr_wdata;
        nic_ddr_req.be       = nic_ddr_be;
        nic_ddr_req.burstcnt = 8'd1;
    end

    chipset_430tx_piix4 #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_dut (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (rst),
        .por_rst       (por_rst),
        .fdd0_present  (fdd0_present),
        .fdd1_present  (1'b0),
        .cfg_cpu_freq  (3'd0),
        .cfg_id_440fx  (cfg_id_440fx),
        .cfg_ram_sz    (cfg_ram_sz),
        .cfg_sharefs_en(cfg_sharefs_en),
        .hps_rtc       (hps_rtc),
        .bios_ioctl    (bios_ioctl),
        .bios_wait     (bios_wait),
        .ide_blk_i     (ide_blk_i),
        .ide_blk_o     (ide_blk_o),
        .host_req      (host_req),
        .host_rsp      (host_rsp),
        .snoop_req     (snoop_req),
        .snoop_rsp     (snoop_rsp),
        .sideband      (sideband),
        .pci_m2t       (pci_m2t),
        .pci_t2m       (pci_t2m),
        .pci_bm_req    (pci_bm_req),
        .pci_bm_rsp    (pci_bm_rsp),
        .pirq_n        (pirq_n),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp),
        .ddr3_req      (ddr3_req),
        .ddr3_rsp      (ddr3_rsp),
        .kbc_a20_gate  (1'b1),
        .kbc_a20_we    (1'b0),
        .kbc_rc_pulse  (1'b0),
        .pc_spkr_out   (pc_spkr_out),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post),
        .et6k_fast_cfg (ET6K_FAST_CFG_IDLE),
        .vram_fast_req (vram_fast_req_unused),
        .vram_fast_rsp (VRAM_FAST_RSP_IDLE),
        .nic_ddr_req   (nic_ddr_req),
        .nic_ddr_rsp   (nic_ddr_rsp),
        .cdda_out      (cdda_out),
        .cdda_need_data(cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty)
    );

    assign cdda_flush   = cdda_out.flush;
    assign cdda_playing = cdda_out.playing;
    assign cdda_push    = cdda_out.push;
    assign cdda_left    = cdda_out.left;
    assign cdda_right   = cdda_out.right;
    assign cdda_vol_l   = cdda_out.vol_l;
    assign cdda_vol_r   = cdda_out.vol_r;

    assign ide_sd_lba_0      = ide_blk_o[0].sd_lba;
    assign ide_sd_blk_cnt_0  = ide_blk_o[0].sd_blk_cnt;
    assign ide_sd_rd_0       = ide_blk_o[0].sd_rd;
    assign ide_sd_wr_0       = ide_blk_o[0].sd_wr;
    assign ide_sd_buff_din_0 = ide_blk_o[0].sd_buff_din;

    assign ide_sd_lba_2      = ide_blk_o[2].sd_lba;
    assign ide_sd_blk_cnt_2  = ide_blk_o[2].sd_blk_cnt;
    assign ide_sd_rd_2       = ide_blk_o[2].sd_rd;
    assign ide_sd_wr_2       = ide_blk_o[2].sd_wr;
    assign ide_sd_buff_din_2 = ide_blk_o[2].sd_buff_din;

    assign h_ready   = host_rsp.ready;
    assign h_rvalid  = host_rsp.rvalid;
    assign h_rdata   = host_rsp.rdata;
    assign h_ken_n   = host_rsp.ken_n;

    assign sn_valid  = snoop_req.valid;
    assign sn_inv    = snoop_req.inv;
    assign sn_addr   = snoop_req.addr;

    assign sb_intr   = sideband.intr;
    assign sb_nmi    = sideband.nmi;
    assign sb_smi_n  = sideband.smi_n;
    assign sb_init_n = sideband.init_n;
    assign sb_a20m_n = sideband.a20m_n;
    assign sb_cpurst = sideband.cpurst;

    assign pm_valid  = pci_m2t.valid;
    assign pm_space  = pci_m2t.space;
    assign pm_we     = pci_m2t.we;
    assign pm_bdf    = pci_m2t.bdf;
    assign pm_addr   = pci_m2t.addr;
    assign pm_wdata  = pci_m2t.wdata;
    assign pm_be     = pci_m2t.be;

    assign pbm_ready  = pci_bm_rsp.ready;
    assign pbm_rvalid = pci_bm_rsp.rvalid;
    assign pbm_rdata  = pci_bm_rsp.rdata;

    assign isa_ior   = isa_req.ior;
    assign isa_iow   = isa_req.iow;
    assign isa_memr  = isa_req.memr;
    assign isa_memw  = isa_req.memw;
    assign isa_aen   = isa_req.aen;
    assign isa_addr  = isa_req.addr;
    assign isa_wdata = isa_req.wdata;
    assign isa_be    = isa_req.be;
    assign isa_dack  = isa_req.dack;
    assign isa_tc    = isa_req.tc;

    assign ddr_valid    = ddr3_req.valid;
    assign ddr_we       = ddr3_req.we;
    assign ddr_addr     = ddr3_req.addr;
    assign ddr_wdata    = ddr3_req.wdata;
    assign ddr_be       = ddr3_req.be;
    assign ddr_burstcnt = ddr3_req.burstcnt;

    assign nic_ddr_ready  = nic_ddr_rsp.ready;
    assign nic_ddr_rvalid = nic_ddr_rsp.rvalid;
    assign nic_ddr_rdata  = nic_ddr_rsp.rdata;

endmodule
