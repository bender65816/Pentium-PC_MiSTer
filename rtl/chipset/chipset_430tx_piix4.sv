// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P1C Top-Level: Intel 82439TX (430TX) Northbridge + Intel 82371AB (PIIX4)
// Southbridge (Fn 0 PCI-ISA/PIC/PIT/DMA/RTC, Fn 1 Dual Bus-Master IDE/ATAPI,
// Fn 2 UHCI USB stub, Fn 3 ACPI 1.0 PMBA/PMTMR + SMBus SPD ROM).
// Reference: Intel 82439TX (290559-001), Intel PIIX4 (290562-001),
//            SFF-8038i Rev 1.0, ATA/ATAPI-4 (NCITS 317-1998).

module chipset_430tx_piix4
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic             clk_cpu,
    input  logic             pci_ce,
    input  logic             rst,
    input  logic             por_rst,
    input  logic             fdd0_present,
    input  logic             fdd1_present,
    input  logic [2:0]       cfg_cpu_freq,
    input  logic             cfg_id_440fx,
    input  logic [2:0]       cfg_ram_sz,   // 0=256MB, 1=128MB, 2=64MB, 3=32MB, 4=16MB
    input  logic             cfg_sharefs_en,
    input  logic [64:0]      hps_rtc,
    input  rom_ioctl_t       bios_ioctl,   // boot0.rom (index 8'h00) 256 KB BIOS download
    output logic             bios_wait,
    input  blk_hps_i_t [3:0] ide_blk_i,    // [0]=IDE0-M, [1]=IDE0-S, [2]=IDE1-M, [3]=IDE1-S
    output blk_hps_o_t [3:0] ide_blk_o,
    input  host_req_t        host_req,
    output host_rsp_t        host_rsp,
    output snoop_req_t       snoop_req,
    input  snoop_rsp_t       snoop_rsp,
    output cpu_sideband_t    sideband,
    output pci_m2t_t         pci_m2t,
    input  pci_t2m_t         pci_t2m,
    input  pci_bm_req_t      pci_bm_req,
    output pci_bm_rsp_t      pci_bm_rsp,
    input  logic [3:0]       pirq_n,
    output isa_req_t         isa_req,
    input  isa_rsp_t         isa_rsp,
    output ddr3_req_t        ddr3_req,
    input  ddr3_rsp_t        ddr3_rsp,
    input  logic             kbc_a20_gate,
    input  logic             kbc_a20_we,
    input  logic             kbc_rc_pulse,
    output logic             pc_spkr_out,
    output logic             acpi_soft_off,
    output logic [7:0]       port80_post,
    input  et6k_fast_cfg_t   et6k_fast_cfg,
    output vram_fast_req_t   vram_fast_req,
    input  vram_fast_rsp_t   vram_fast_rsp,
    input  ddr3_req_t        nic_ddr_req,
    output ddr3_rsp_t        nic_ddr_rsp,
    output cdda_stream_t     cdda_out,
    input  logic             cdda_need_data,
    input  logic             cdda_fifo_empty
);

    // -------------------------------------------------------------------------
    // 1. Reset-Free 1024x8 M10K PCI Config Space Store (1 M10K)
    //    Initialized by 1024-cycle cold-reset sweep; serves all 5 internal BDFs
    //    directly from M10K so zero large combinational config read muxes exist.
    //    0x000..0x0FF: 430TX 00:00.0 (256B)
    //    0x100..0x1FF: PIIX4 Fn0 00:01.0 (256B)
    //    0x200..0x27F: PIIX4 Fn1 00:01.1 (128B)
    //    0x280..0x2FF: PIIX4 Fn2 00:01.2 (128B)
    //    0x300..0x3FF: PIIX4 Fn3 00:01.3 (256B)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [7:0] pci_cfg_ram [0:1023];
    logic [9:0] cfg_ram_addr;
    logic       cfg_ram_we;
    logic [7:0] cfg_ram_wdata;
    logic [7:0] cfg_ram_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (cfg_ram_we) pci_cfg_ram[cfg_ram_addr] <= cfg_ram_wdata;
        cfg_ram_rdata_q <= pci_cfg_ram[cfg_ram_addr];
    end

    logic       cfg_sweep_q;
    logic [9:0] cfg_sweep_idx_q;

    logic [7:0] pop_ram_4mb;
    logic [7:0] rst_drb0, rst_drb1, rst_drb2, rst_drb3;
    always_comb begin
        case (cfg_ram_sz)
            3'd0: pop_ram_4mb = 8'd64;
            3'd1: pop_ram_4mb = 8'd32;
            3'd2: pop_ram_4mb = 8'd16;
            3'd3: pop_ram_4mb = 8'd8;
            3'd4: pop_ram_4mb = 8'd4;
            default: pop_ram_4mb = 8'd16;
        endcase
        rst_drb0 = (pop_ram_4mb > 8'd16) ? 8'd16 : pop_ram_4mb;
        rst_drb1 = (pop_ram_4mb > 8'd32) ? 8'd32 : pop_ram_4mb;
        rst_drb2 = (pop_ram_4mb > 8'd48) ? 8'd48 : pop_ram_4mb;
        rst_drb3 = pop_ram_4mb;
    end

    // Reset-free 1024x8 M10K ROM holding static PCI Config Space power-on defaults (1 M10K)
    (* romstyle = "M10K" *) logic [7:0] cfg_def_rom [0:1023];
    logic [7:0] cfg_def_rom_q;

    initial begin
        for (int idx = 0; idx < 1024; idx = idx + 1) begin
            logic [2:0] sl;
            logic [7:0] ro;
            logic [7:0] v;
            sl = (idx[9:8] == 2'b10) ? (idx[7] ? 3'd3 : 3'd2)
                                     : ((idx[9:8] == 2'b11) ? 3'd4 : {1'b0, idx[9:8]});
            ro = (idx[9:8] == 2'b10) ? {1'b0, idx[6:0]} : idx[7:0];
            v  = 8'h00;
            case (ro)
                8'h00: v = PCI_VID_INTEL[7:0];
                8'h01: v = PCI_VID_INTEL[15:8];
                8'h02: v = (sl == 3'd0) ? 8'h00 : {4'h1, 1'b0, (sl - 3'd1)};
                8'h03: v = 8'h71;
                8'h04: v = (sl == 3'd0) ? 8'h06 : ((sl == 3'd1) ? 8'h07 : ((sl == 3'd2) ? 8'h01 : 8'h00));
                8'h06: v = 8'h80;
                8'h07: v = 8'h02;
                8'h08: v = ((sl == 3'd1) || (sl == 3'd4)) ? 8'h02 : 8'h01;
                8'h09: v = (sl == 3'd2) ? 8'h80 : 8'h00;
                8'h0A: v = (sl == 3'd1 || sl == 3'd2) ? 8'h01 : ((sl == 3'd3) ? 8'h03 : ((sl == 3'd4) ? 8'h80 : 8'h00));
                8'h0B: v = (sl == 3'd2) ? 8'h01 : ((sl == 3'd3) ? 8'h0C : 8'h06);
                8'h0E: v = (sl == 3'd1) ? 8'h80 : 8'h00;
                8'h20: v = ((sl == 3'd2) || (sl == 3'd3)) ? 8'h01 : 8'h00;
                8'h3D: v = (sl == 3'd3) ? 8'h04 : 8'h00;
                8'h40: v = (sl == 3'd4) ? 8'h01 : 8'h00;
                8'h41, 8'h43: v = (sl == 3'd2) ? 8'h80 : 8'h00;
                8'h4E: v = (sl == 3'd1) ? 8'h43 : 8'h00;
                8'h60: v = (sl == 3'd1) ? 8'h80 : ((sl == 3'd3) ? 8'h10 : 8'h00);
                8'h61, 8'h62, 8'h63: v = (sl == 3'd1) ? 8'h80 : 8'h00;
                8'h72: v = (sl == 3'd0) ? 8'h02 : 8'h00;
                8'h90: v = (sl == 3'd4) ? 8'h01 : 8'h00;
                default: v = 8'h00;
            endcase
            cfg_def_rom[idx] = v;
        end
    end

    always_ff @(posedge clk_cpu) begin
        cfg_def_rom_q <= cfg_def_rom[rst ? 10'd0 : (cfg_sweep_idx_q + 10'd1)];
    end

    logic [7:0] cfg_sweep_val;
    always_comb begin
        case (cfg_sweep_idx_q)
            10'h060: cfg_sweep_val = rst_drb0;
            10'h061: cfg_sweep_val = rst_drb1;
            10'h062: cfg_sweep_val = rst_drb2;
            10'h063, 10'h064, 10'h065: cfg_sweep_val = rst_drb3;
            default: cfg_sweep_val = cfg_def_rom_q;
        endcase
    end

    // -------------------------------------------------------------------------
    // 2. Active Hardware Control Shadow FFs (minimal set needed by live logic)
    // -------------------------------------------------------------------------
    logic [31:0] cfg_addr_q;     // 0xCF8 Type-1 CONFIG_ADDRESS
    logic [7:0]  rc_0cf9_q;      // 0xCF9 Reset Control
    logic [3:0]  cpurst_cnt_q;
    logic [3:0]  soft_init_cnt_q;

    // 430TX live control
    logic [7:0]  pam_q [0:6];    // 0x59..0x5F
    logic [7:0]  drb0_q, drb1_q, drb2_q, drb3_q, drb4_q, drb5_q;
    logic [7:0]  esmramc_q;      // 0x71
    logic [7:0]  smram_q;        // 0x72

    // PIIX4 live control
    logic        xbcs_bioswe_q, xbcs_ebios_q;
    logic [7:0]  pirqrc_q [0:3];
    logic        ide_io_en_q, ide_bm_en_q, ide_pri_en_q, ide_sec_en_q;
    logic [15:4] ide_bar4_q;
    logic        usb_io_en_q;
    logic [15:5] usb_bar4_q;
    logic [15:6] pmba_q;
    logic        devactb_apmc_en_q;
    logic        pm_io_en_q;
    logic [15:4] smbba_q;
    logic        smb_io_en_q;

    // -------------------------------------------------------------------------
    // 3. Submodule Interconnect & Instantiations
    // -------------------------------------------------------------------------
    logic        flash_req_valid, flash_req_we, flash_req_burst4;
    logic [17:0] flash_req_addr;
    logic [63:0] flash_req_wdata;
    logic [7:0]  flash_req_be;
    logic        flash_rsp_ready, flash_rsp_rvalid;
    logic [63:0] flash_rsp_rdata;
    ddr3_req_t   flash_ddr_req;
    ddr3_rsp_t   flash_ddr_rsp;

    logic        int_io_valid, int_io_we;
    logic [15:0] int_io_addr;
    logic [3:0]  int_io_be;
    logic [31:0] int_io_wdata;
    logic [7:0]  int_io_byte_w;
    logic        io_pic_hit_q, io_dma_hit_q, io_rtc_hit_q, io_acpi_hit_q, io_ide_hit_q, io_f0_hit_q, io_any_hit_q;

    logic        pic_claim, pmtmr_tick, pit_tick;
    logic [7:0]  pic_rdata, inta_vec;
    logic        inta_req;
    logic        pic_intr, pic_nmi, pic_a20m_n, pic_init_n;

    logic        dma8237_claim, dma8237_ready, dma8237_bus_active;
    logic [7:0]  dma8237_rdata;
    isa_req_t    dma8237_isa_req, isa_req_q;
    logic        isa_own_host_q, isa_own_dma_q;
    pci_m2t_t    pci_m2t_q;
    logic        pci_m2t_active_q;
    logic        dma8237_mem_valid, dma8237_mem_we, dma8237_mem_ready, dma8237_mem_rvalid;
    logic [31:0] dma8237_mem_addr, dma8237_mem_wdata, dma8237_mem_rdata;
    logic [3:0]  dma8237_mem_be;

    logic        rtc_claim, rtc_ready, nmi_mask_70, rtc_irq;
    logic [7:0]  rtc_rdata;
    logic        spd_rd_req, spd_rd_valid;
    logic [6:0]  spd_rd_addr;
    logic [7:0]  spd_rd_data;

    logic        acpi_claim, acpi_smi_n, acpi_sci, smi_ack_pulse;
    logic [31:0] acpi_rdata;

    logic        ide_claim, ide_ready;
    logic [31:0] ide_rdata;
    logic        ide_dma_valid, ide_dma_we, ide_dma_ready, ide_dma_rvalid;
    logic [31:0] ide_dma_addr, ide_dma_wdata, ide_dma_rdata;
    logic [3:0]  ide_dma_be;
    logic [1:0]  ide_irq;

    chipset_bios_flash u_flash (
        .clk_cpu     (clk_cpu),
        .rst         (rst),
        .por_rst     (por_rst),
        .bios_ioctl  (bios_ioctl),
        .bios_wait   (bios_wait),
        .flash_we_en (xbcs_bioswe_q),
        .req_valid   (flash_req_valid),
        .req_we      (flash_req_we),
        .req_burst4  (flash_req_burst4),
        .req_addr    (flash_req_addr),
        .req_wdata   (flash_req_wdata),
        .req_be      (flash_req_be),
        .rsp_ready   (flash_rsp_ready),
        .rsp_rvalid  (flash_rsp_rvalid),
        .rsp_rdata   (flash_rsp_rdata),
        .ddr_req     (flash_ddr_req),
        .ddr_rsp     (flash_ddr_rsp)
    );

    // Award TX97-X maps 00:0B.0 INTB# -> PIRQC# and 00:09.0 INTA# -> PIRQD# with PIRQA# disabled,
    // whereas SeaBIOS enables PIRQA# for 00:09.0 INTA# and PIRQD# for 00:0B.0 INTB# with PIRQC# disabled.
    wire tx97_pirq_swizzle = pirqrc_q[0][7] && !pirqrc_q[2][7];

    piix4_pic_pit #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_pic_pit (
        .clk_cpu     (clk_cpu),
        .rst         (rst),
        .cfg_cpu_freq(cfg_cpu_freq),
        .io_valid    (int_io_valid && io_pic_hit_q),
        .io_we       (int_io_we),
        .io_addr     (int_io_addr),
        .io_wdata    (int_io_byte_w),
        .io_claim    (pic_claim),
        .io_rdata    (pic_rdata),
        .inta_req    (inta_req),
        .inta_vec    (inta_vec),
        .pirq_route  (pirqrc_q),
        .pirq_n      (tx97_pirq_swizzle ? {pirq_n[0], pirq_n[3], 2'b11} : pirq_n),
        .isa_irq     (isa_rsp.irq),
        .rtc_irq     (rtc_irq),
        .ide_irq     (ide_irq),
        .acpi_sci    (acpi_sci),
        .isa_iochk_n (isa_rsp.iochk_n),
        .nmi_mask_70 (nmi_mask_70),
        .kbc_a20_gate(kbc_a20_gate),
        .kbc_a20_we  (kbc_a20_we),
        .kbc_rc_pulse(kbc_rc_pulse),
        .pmtmr_tick  (pmtmr_tick),
        .pit_tick    (pit_tick),
        .intr_out    (pic_intr),
        .nmi_out     (pic_nmi),
        .a20m_n_out  (pic_a20m_n),
        .init_n_out  (pic_init_n),
        .pc_spkr_out (pc_spkr_out),
        .port80_post (port80_post)
    );

    piix4_dma_8237 u_dma8237 (
        .clk_cpu        (clk_cpu),
        .pci_ce         (pci_ce),
        .rst            (rst),
        .io_valid       (int_io_valid && io_dma_hit_q),
        .io_we          (int_io_we),
        .io_addr        (int_io_addr),
        .io_wdata       (int_io_byte_w),
        .io_claim       (dma8237_claim),
        .io_ready       (dma8237_ready),
        .io_rdata       (dma8237_rdata),
        .isa_drq        (isa_rsp.drq),
        .isa_grant      (isa_own_dma_q),
        .isa_iochrdy    (isa_rsp.iochrdy),
        .isa_rdata      (isa_rsp.rdata),
        .dma_bus_active (dma8237_bus_active),
        .dma_isa_req    (dma8237_isa_req),
        .mem_valid      (dma8237_mem_valid),
        .mem_we         (dma8237_mem_we),
        .mem_addr       (dma8237_mem_addr),
        .mem_wdata      (dma8237_mem_wdata),
        .mem_be         (dma8237_mem_be),
        .mem_ready      (dma8237_mem_ready),
        .mem_rvalid     (dma8237_mem_rvalid),
        .mem_rdata      (dma8237_mem_rdata)
    );

    piix4_rtc_spd #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_rtc_spd (
        .clk_cpu      (clk_cpu),
        .rst          (rst),
        .por_rst      (por_rst),
        .fdd0_present (fdd0_present),
        .fdd1_present (fdd1_present),
        .cfg_ram_sz   (cfg_ram_sz),
        .hps_rtc      (hps_rtc),
        .pit_tick     (pit_tick),
        .io_valid     (int_io_valid && io_rtc_hit_q),
        .io_we        (int_io_we),
        .io_addr      (int_io_addr),
        .io_wdata     (int_io_byte_w),
        .io_claim     (rtc_claim),
        .io_ready     (rtc_ready),
        .io_rdata     (rtc_rdata),
        .spd_rd_req   (spd_rd_req),
        .spd_rd_addr  (spd_rd_addr),
        .spd_rd_valid (spd_rd_valid),
        .spd_rd_data  (spd_rd_data),
        .nmi_mask_70  (nmi_mask_70),
        .rtc_irq      (rtc_irq)
    );

    piix4_acpi_smb #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_acpi_smb (
        .clk_cpu         (clk_cpu),
        .rst             (rst),
        .pmtmr_tick      (pmtmr_tick),
        .pm_io_en        (pm_io_en_q),
        .pmba_base       (pmba_q),
        .devactb_apmc_en (devactb_apmc_en_q),
        .smb_io_en       (smb_io_en_q),
        .smbba_base      (smbba_q),
        .usb_io_en       (usb_io_en_q),
        .usb_base        (usb_bar4_q),
        .io_valid        (int_io_valid && io_acpi_hit_q),
        .io_we           (int_io_we),
        .io_addr         (int_io_addr),
        .io_be           (int_io_be),
        .io_wdata        (int_io_wdata),
        .io_claim        (acpi_claim),
        .io_rdata        (acpi_rdata),
        .smi_ack         (smi_ack_pulse),
        .smm_bus_act     (host_req.valid && !host_req.smiact_n),
        .non_smm_bus_act (host_req.valid &&  host_req.smiact_n),
        .spd_rd_req      (spd_rd_req),
        .spd_rd_addr     (spd_rd_addr),
        .spd_rd_valid    (spd_rd_valid),
        .spd_rd_data     (spd_rd_data),
        .smi_n_out       (acpi_smi_n),
        .acpi_sci        (acpi_sci),
        .acpi_soft_off   (acpi_soft_off)
    );

    piix4_ide_bm u_ide (
        .clk_cpu       (clk_cpu),
        .rst           (rst),
        .por_rst       (por_rst),
        .pri_decode_en (ide_pri_en_q),
        .sec_decode_en (ide_sec_en_q),
        .bm_io_en      (ide_io_en_q),
        .bm_master_en  (ide_bm_en_q),
        .bm_base       (ide_bar4_q),
        .io_valid      (int_io_valid && io_ide_hit_q),
        .io_we         (int_io_we),
        .io_addr       (int_io_addr),
        .io_be         (int_io_be),
        .io_wdata      (int_io_wdata),
        .io_byte_w     (int_io_byte_w),
        .io_claim      (ide_claim),
        .io_ready      (ide_ready),
        .io_rdata      (ide_rdata),
        .ide_blk_i     (ide_blk_i),
        .ide_blk_o     (ide_blk_o),
        .dma_valid     (ide_dma_valid),
        .dma_we        (ide_dma_we),
        .dma_addr      (ide_dma_addr),
        .dma_wdata     (ide_dma_wdata),
        .dma_be        (ide_dma_be),
        .dma_ready     (ide_dma_ready),
        .dma_rvalid    (ide_dma_rvalid),
        .dma_rdata     (ide_dma_rdata),
        .ide_irq       (ide_irq),
        .cdda_out      (cdda_out),
        .cdda_need_data(cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty)
    );

    always_comb begin
        sideband          = cpu_sideband_idle();
        sideband.intr     = pic_intr;
        sideband.nmi      = pic_nmi;
        sideband.smi_n    = acpi_smi_n;
        sideband.init_n   = pic_init_n && (soft_init_cnt_q == 4'd0);
        sideband.a20m_n   = pic_a20m_n;
        sideband.ignne_n  = 1'b1;
        sideband.stpclk_n = 1'b1;
        sideband.cpurst   = rst || (cpurst_cnt_q != 4'd0);
    end

    // -------------------------------------------------------------------------
    // 4. 430TX Address Decode (DRB5, PAM0..6, SMRAM, ESMRAMC, BIOS Flash)
    // -------------------------------------------------------------------------
    (* syn_encoding = "user" *)
    typedef enum logic [3:0] {
        H_IDLE        = 4'd0,
        H_DRAM_REQ    = 4'd1,
        H_DRAM_DAT    = 4'd2,
        H_FLASH_REQ   = 4'd3,
        H_FLASH_DAT   = 4'd4,
        H_CFG_INT     = 4'd5,
        H_PCI_WAIT    = 4'd6,
        H_ISA_WAIT    = 4'd7,
        H_IO_INT      = 4'd8,
        H_RSP_ONE      = 4'd9,
        H_BUS_RD_DONE  = 4'd10,
        H_IO_DEC       = 4'd11,
        H_MEM_DEC      = 4'd12,
        H_VRAM_FAST_RD = 4'd13,
        H_VRAM_FAST_DAT= 4'd14
    } host_fsm_e;

    host_fsm_e   h_fsm_q;
    logic        h_we_q, h_is_io_q, h_burst4_q, h_ken_n_q, h_is_hsmram_q, h_pci_mem_burst_q;
    logic        h_smiact_n_q, h_is_code_q;
    logic        h_drb_hit_q, h_drb_unpop_q;
    logic [5:0]  h_dec_dram_4mb_q;
    logic [5:0]  h_dram_4mb_q;
    logic [1:0]  h_flash_hi2_q;
    logic [31:0] h_addr_q;
    logic [63:0] h_wdata_q;
    logic [7:0]  h_be_q;
    logic [63:0] h_rdata_q;
    logic        h_dw_hi_q;
    logic        h_split_2nd_q;

    typedef enum logic [2:0] {
        TGT_DRAM  = 3'd0,
        TGT_FLOAT = 3'd1,
        TGT_FLASH = 3'd2,
        TGT_PCI   = 3'd3,
        TGT_VGA   = 3'd4
    } mem_tgt_e;

    mem_tgt_e    dec_mem_tgt;
    logic        dec_ken_n;
    logic        dec_is_hsmram;
    logic [1:0]  dec_flash_hi2;

    logic [3:0] pam_nib;
    always_comb begin
        case (h_addr_q[17:14])
            4'h0: pam_nib = pam_q[1][3:0];
            4'h1: pam_nib = pam_q[1][7:4];
            4'h2: pam_nib = pam_q[2][3:0];
            4'h3: pam_nib = pam_q[2][7:4];
            4'h4: pam_nib = pam_q[3][3:0];
            4'h5: pam_nib = pam_q[3][7:4];
            4'h6: pam_nib = pam_q[4][3:0];
            4'h7: pam_nib = pam_q[4][7:4];
            4'h8: pam_nib = pam_q[5][3:0];
            4'h9: pam_nib = pam_q[5][7:4];
            4'hA: pam_nib = pam_q[6][3:0];
            4'hB: pam_nib = pam_q[6][7:4];
            default: pam_nib = pam_q[0][7:4];
        endcase
    end

    logic [11:0] eff_dram_128k, tseg_sz_128k, tseg_base_128k;
    logic [7:0]  eff_dram_4mb;
    assign eff_dram_4mb  = (drb5_q < pop_ram_4mb) ? drb5_q : pop_ram_4mb;
    assign eff_dram_128k = {eff_dram_4mb[6:0], 5'd0};
    always_comb begin
        case (esmramc_q[2:1])
            2'b00: tseg_sz_128k = 12'd1;
            2'b01: tseg_sz_128k = 12'd2;
            2'b10: tseg_sz_128k = 12'd4;
            default: tseg_sz_128k = 12'd8;
        endcase
        tseg_base_128k = (eff_dram_128k > tseg_sz_128k) ? (eff_dram_128k - tseg_sz_128k) : 12'd0;
    end

    // 82439TX per-row DRB0..DRB5 decode (precomputed in H_IDLE from host_req.addr[31:22])
    logic        drb_hit;
    logic [2:0]  drb_row_idx;
    logic [3:0]  drb_prev_lo4, drb_row_off4;
    logic [7:0]  drb_row_cap;
    logic [5:0]  dec_dram_4mb;
    always_comb begin
        automatic logic [7:0] a4m = host_req.addr[29:22];
        drb_hit      = 1'b0;
        drb_row_idx  = 3'd0;
        drb_prev_lo4 = 4'd0;
        if (host_req.addr[31:30] == 2'b00) begin
            if      (a4m < drb0_q) begin drb_hit = 1'b1; drb_row_idx = 3'd0; drb_prev_lo4 = 4'd0;        end
            else if (a4m < drb1_q) begin drb_hit = 1'b1; drb_row_idx = 3'd1; drb_prev_lo4 = drb0_q[3:0]; end
            else if (a4m < drb2_q) begin drb_hit = 1'b1; drb_row_idx = 3'd2; drb_prev_lo4 = drb1_q[3:0]; end
            else if (a4m < drb3_q) begin drb_hit = 1'b1; drb_row_idx = 3'd3; drb_prev_lo4 = drb2_q[3:0]; end
            else if (a4m < drb4_q) begin drb_hit = 1'b1; drb_row_idx = 3'd4; drb_prev_lo4 = drb3_q[3:0]; end
            else if (a4m < drb5_q) begin drb_hit = 1'b1; drb_row_idx = 3'd5; drb_prev_lo4 = drb4_q[3:0]; end
        end
        drb_row_off4 = a4m[3:0] - drb_prev_lo4;
        case (drb_row_idx)
            3'd0: drb_row_cap = rst_drb0;
            3'd1: drb_row_cap = (pop_ram_4mb >= 8'd32) ? 8'd16 : 8'd0;
            3'd2: drb_row_cap = (pop_ram_4mb >= 8'd64) ? 8'd16 : 8'd0;
            3'd3: drb_row_cap = (pop_ram_4mb >= 8'd64) ? 8'd16 : 8'd0;
            default: drb_row_cap = 8'd0;
        endcase
        dec_dram_4mb = {drb_row_idx[1:0], drb_row_off4 & (drb_row_cap[3:0] - 4'd1)};
    end

    always_comb begin
        dec_mem_tgt   = TGT_PCI;
        dec_ken_n     = 1'b1;
        dec_is_hsmram = 1'b0;
        dec_flash_hi2 = h_addr_q[17:16];

        if (h_addr_q[31:18] == 14'h3FFF) begin
            dec_mem_tgt   = TGT_FLASH;
            dec_flash_hi2 = h_addr_q[17:16];
        end else if ((h_addr_q[31:17] == 15'h7F6D) && smram_q[3] && esmramc_q[7] &&
                     ((smram_q[6] && !smram_q[4]) || !h_smiact_n_q)) begin
            dec_mem_tgt   = TGT_DRAM;
            dec_is_hsmram = 1'b1;
            dec_ken_n     = 1'b0;
        end else if (h_addr_q[31:17] == 15'h0005) begin
            if (smram_q[3] && ((smram_q[6] && !smram_q[4]) ||
                               (!h_smiact_n_q && (h_is_code_q || !smram_q[5])))) begin
                dec_mem_tgt = TGT_DRAM;
                dec_ken_n   = 1'b0;
            end else begin
                dec_mem_tgt = TGT_VGA;
            end
        end else if (h_addr_q[31:18] == 14'h0003) begin
            if (cfg_sharefs_en && (h_addr_q[17:13] == 5'b00111)) begin
                // Uncacheable 8 KB HPS shared-folder mailbox (0x000CE000..0x000CFFFF -> DDR3 0x300CE000)
                dec_mem_tgt = TGT_DRAM;
                dec_ken_n   = 1'b1;
            end else if (h_we_q ? pam_nib[1] : pam_nib[0]) begin
                dec_mem_tgt = TGT_DRAM;
                dec_ken_n   = ~pam_nib[2];
            end else if (h_addr_q[17:16] == 2'b11) begin
                dec_mem_tgt   = TGT_FLASH;
                dec_flash_hi2 = 2'b11;
            end else if ((h_addr_q[17:16] == 2'b10) && xbcs_ebios_q) begin
                dec_mem_tgt   = TGT_FLASH;
                dec_flash_hi2 = 2'b10;
            end else begin
                dec_mem_tgt = TGT_PCI;
            end
        end else if (h_drb_hit_q) begin
            if (h_drb_unpop_q) begin
                dec_mem_tgt = TGT_FLOAT;
            end else if (smram_q[3] && esmramc_q[0] &&
                         ({1'b0, h_dec_dram_4mb_q, h_addr_q[21:17]} >= tseg_base_128k) &&
                         ({1'b0, h_dec_dram_4mb_q, h_addr_q[21:17]} <  eff_dram_128k) &&
                         h_smiact_n_q && !(smram_q[6] && !smram_q[4])) begin
                dec_mem_tgt = TGT_FLOAT;
            end else begin
                dec_mem_tgt = TGT_DRAM;
                dec_ken_n   = 1'b0;
            end
        end else begin
            dec_mem_tgt = TGT_PCI;
        end
    end

    // -------------------------------------------------------------------------
    // 5. Internal PCI Config Space M10K Access & Tiny 5-Byte Dynamic Overlay
    // -------------------------------------------------------------------------
    logic       cfg_int_hit;
    logic [2:0] cfg_fn_slot;

    always_comb begin
        cfg_int_hit = 1'b0;
        cfg_fn_slot = 3'd0;
        case (cfg_addr_q[23:8])
            PCI_BDF_430TX:   begin cfg_int_hit = 1'b1; cfg_fn_slot = 3'd0; end
            PCI_BDF_PIIX4_0: begin cfg_int_hit = 1'b1; cfg_fn_slot = 3'd1; end
            PCI_BDF_PIIX4_1: begin cfg_int_hit = 1'b1; cfg_fn_slot = 3'd2; end
            PCI_BDF_PIIX4_2: begin cfg_int_hit = 1'b1; cfg_fn_slot = 3'd3; end
            PCI_BDF_PIIX4_3: begin cfg_int_hit = 1'b1; cfg_fn_slot = 3'd4; end
            default: ;
        endcase
    end

    function automatic logic [9:0] cfg_m10k_addr(input logic [2:0] slot, input logic [7:0] reg_b);
        case (slot)
            3'd0: return {2'b00, reg_b};
            3'd1: return {2'b01, reg_b};
            3'd2: return {3'b100, reg_b[6:0]};
            3'd3: return {3'b101, reg_b[6:0]};
            default: return {2'b11, reg_b};
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // 6. Coherent DMA Snoop + DDR3 Arbiter & Host FSM
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        DMA_IDLE     = 3'd0,
        DMA_SNOOP    = 3'd1,
        DMA_SNOOP_WB = 3'd2,
        DMA_DDR_REQ  = 3'd3,
        DMA_DDR_DAT  = 3'd4
    } dma_arb_e;

    dma_arb_e    dma_fsm_q;
    logic [1:0]  dma_src_q;
    logic        dma_we_q;
    logic [27:0] dma_addr_q;
    logic [31:0] dma_wdata_q;
    logic [3:0]  dma_be_q;

    logic [15:0] cur_io_port_q;
    logic [7:0]  cur_io_byte_w_q;
    logic [31:0] int_io_rd_lat_q;
    (* dont_merge *) logic [31:0] pci_rd_lat_q;
    (* dont_merge *) logic [31:0] isa_rd_lat_q;
    logic [1:0]  bus_rd_src_q;
    logic        bus_rd_from_io_int_q;
    logic [1:0]  h_beat_q;
    logic [1:0]  pci_to_q;
    pci_space_e  h_pci_space_q;
    logic        h_isa_fallback_q;
    logic [2:0]  cfg_byte_step_q;
    logic [23:0] cfg_rd_acc_q;

    function automatic logic [1:0] first_be4(input logic [3:0] b);
        if (b[0])      return 2'd0;
        else if (b[1]) return 2'd1;
        else if (b[2]) return 2'd2;
        else           return 2'd3;
    endfunction

    function automatic logic [7:0] first_wbyte(input logic [3:0] b, input logic [31:0] wd);
        case (first_be4(b))
            2'd0:    return wd[7:0];
            2'd1:    return wd[15:8];
            2'd2:    return wd[23:16];
            default: return wd[31:24];
        endcase
    endfunction

    logic [1:0]  pci_mem_qw;
    logic [3:0]  cur_dw_be;
    logic [31:0] cur_dw_wdata;
    logic [31:0] cur_dw_addr;
    logic [15:0] cur_io_port;
    assign pci_mem_qw   = (!h_is_io_q && h_burst4_q) ? (h_addr_q[4:3] ^ h_beat_q) : h_addr_q[4:3];
    assign cur_dw_be    = h_dw_hi_q ? h_be_q[7:4]       : h_be_q[3:0];
    assign cur_dw_wdata = h_dw_hi_q ? h_wdata_q[63:32]  : h_wdata_q[31:0];
    assign cur_dw_addr  = {h_addr_q[31:5], pci_mem_qw, h_dw_hi_q, 2'b00};
    assign cur_io_port  = cur_io_port_q;

    always_comb begin
        int_io_valid  = (h_fsm_q == H_IO_INT);
        int_io_we     = h_we_q;
        int_io_addr   = cur_io_port_q;
        int_io_be     = cur_dw_be;
        int_io_wdata  = cur_dw_wdata;
        int_io_byte_w = cur_io_byte_w_q;
    end

    logic        int_io_any_claim, int_io_ready, sel_io_f0;
    logic [31:0] int_io_rdata32;
    assign sel_io_f0        = (cur_io_port == 16'h00F0);
    assign int_io_any_claim = pic_claim | dma8237_claim | rtc_claim | acpi_claim | ide_claim | sel_io_f0;

    always_comb begin
        logic [7:0] int_io_rbyte;
        int_io_ready   = (io_dma_hit_q ? dma8237_ready : 1'b1) &&
                         (io_rtc_hit_q ? rtc_ready     : 1'b1) &&
                         (io_ide_hit_q ? ide_ready     : 1'b1);
        int_io_rbyte   = (io_pic_hit_q ? pic_rdata     : 8'd0) |
                         (io_dma_hit_q ? dma8237_rdata : 8'd0) |
                         (io_rtc_hit_q ? rtc_rdata     : 8'd0) |
                         (io_f0_hit_q  ? 8'hFF         : 8'd0);
        int_io_rdata32 = {4{int_io_rbyte}} |
                         (io_acpi_hit_q ? acpi_rdata : 32'd0) |
                         (io_ide_hit_q  ? ide_rdata  : 32'd0);
    end

    assign flash_req_valid  = (h_fsm_q == H_FLASH_REQ);
    assign flash_req_we     = h_we_q;
    assign flash_req_burst4 = h_burst4_q;
    assign flash_req_addr   = {h_flash_hi2_q, h_addr_q[15:0]};
    assign flash_req_wdata  = h_wdata_q;
    assign flash_req_be     = h_be_q;

    // PCI Config M10K write filter (enforces RO headers, BAR masks, SMRAM D_LCK)
    logic [7:0] cfg_cur_off, cfg_raw_wbyte, cfg_masked_wbyte;
    logic       cfg_wr_allowed;
    assign cfg_cur_off   = {cfg_addr_q[7:2], cfg_byte_step_q[1:0]};
    assign cfg_raw_wbyte = cur_dw_wdata[cfg_byte_step_q[1:0] * 8 +: 8];

    always_comb begin
        cfg_wr_allowed   = 1'b1;
        cfg_masked_wbyte = cfg_raw_wbyte;

        // Standard PCI RO header bytes (VID/DID/Status/Rev/Class/HdrType)
        if ((cfg_cur_off < 8'h04) || ((cfg_cur_off >= 8'h06) && (cfg_cur_off <= 8'h0F))) begin
            cfg_wr_allowed = 1'b0;
        end else if (cfg_fn_slot == 3'd0) begin
            if (cfg_cur_off == 8'h59) cfg_masked_wbyte = {1'b0, cfg_raw_wbyte[6:4], 4'h0};
            else if ((cfg_cur_off >= 8'h5A) && (cfg_cur_off <= 8'h5F))
                cfg_masked_wbyte = {1'b0, cfg_raw_wbyte[6:4], 1'b0, cfg_raw_wbyte[2:0]};
            else if (cfg_cur_off == 8'h71) cfg_wr_allowed = !smram_q[4];
            else if (cfg_cur_off == 8'h72) begin
                cfg_wr_allowed   = !smram_q[4];
                cfg_masked_wbyte = cfg_raw_wbyte[4]
                    ? {1'b0, 1'b0, cfg_raw_wbyte[5], 1'b1, cfg_raw_wbyte[3], 3'b010}
                    : {1'b0, cfg_raw_wbyte[6:5], 1'b0, cfg_raw_wbyte[3], 3'b010};
            end
        end else if (cfg_fn_slot == 3'd2) begin
            if (cfg_cur_off == 8'h20) cfg_masked_wbyte = {cfg_raw_wbyte[7:4], 4'b0001};
            else if (cfg_cur_off[7])  cfg_wr_allowed   = 1'b0;
        end else if (cfg_fn_slot == 3'd3) begin
            if (cfg_cur_off == 8'h20) cfg_masked_wbyte = {cfg_raw_wbyte[7:5], 5'b00001};
            else if ((cfg_cur_off == 8'h3D) || (cfg_cur_off == 8'h60) || cfg_cur_off[7]) cfg_wr_allowed = 1'b0;
        end else if (cfg_fn_slot == 3'd4) begin
            if (cfg_cur_off == 8'h40) cfg_masked_wbyte = {cfg_raw_wbyte[7:6], 6'b000001};
            else if ((cfg_cur_off == 8'h42) || (cfg_cur_off == 8'h43)) cfg_masked_wbyte = 8'h00;
            else if (cfg_cur_off == 8'h90) cfg_masked_wbyte = {cfg_raw_wbyte[7:4], 4'b0001};
            else if ((cfg_cur_off == 8'h92) || (cfg_cur_off == 8'h93)) cfg_masked_wbyte = 8'h00;
        end
    end

    // Type-0 header (< 0x40) M10K write filter: only PCICMD (0x04..0x05), MLT (0x0D),
    // INTLN (0x3C), and Fn1/Fn2 BAR4 (0x20..0x23) are writable in cfg_ram.
    wire cfg_hdr_wr_ok = (cfg_cur_off >= 8'h40) ||
                         (cfg_cur_off[5:1] == 5'b00010) ||
                         (cfg_cur_off[5:0] == 6'h0D) ||
                         (cfg_cur_off[5:0] == 6'h3C) ||
                         ((cfg_cur_off[5:2] == 4'h8) && ((cfg_fn_slot == 3'd2) || (cfg_fn_slot == 3'd3)));

    always_comb begin
        cfg_ram_addr  = 10'd0;
        cfg_ram_we    = 1'b0;
        cfg_ram_wdata = 8'h00;

        if (cfg_sweep_q) begin
            cfg_ram_addr  = cfg_sweep_idx_q;
            cfg_ram_we    = 1'b1;
            cfg_ram_wdata = cfg_sweep_val;
        end else if (h_fsm_q == H_CFG_INT) begin
            cfg_ram_addr  = cfg_m10k_addr(cfg_fn_slot, cfg_cur_off);
            cfg_ram_we    = h_we_q && (cfg_byte_step_q < 3'd4) && cur_dw_be[cfg_byte_step_q[1:0]] && cfg_wr_allowed && cfg_hdr_wr_ok;
            cfg_ram_wdata = cfg_masked_wbyte;
        end
    end

    // Minimal 5-byte dynamic overlay on top of M10K PCI config reads
    logic [1:0] cfg_rd_lane;
    logic [7:0] cfg_rd_off, cfg_rd_byte;
    assign cfg_rd_lane = cfg_byte_step_q[1:0] - 2'd1;
    assign cfg_rd_off  = {cfg_addr_q[7:2], cfg_rd_lane};

    always_comb begin
        cfg_rd_byte = cfg_ram_rdata_q;
        if (cfg_id_440fx && (cfg_rd_off == 8'h02)) begin
            case (cfg_fn_slot)
                3'd0:    cfg_rd_byte = PCI_DID_440FX[7:0];
                3'd1:    cfg_rd_byte = PCI_DID_PIIX3_ISA[7:0];
                3'd2:    cfg_rd_byte = PCI_DID_PIIX3_IDE[7:0];
                3'd3:    cfg_rd_byte = PCI_DID_PIIX3_USB[7:0];
                default: ;
            endcase
        end else if (cfg_id_440fx && (cfg_rd_off == 8'h03)) begin
            case (cfg_fn_slot)
                3'd0:    cfg_rd_byte = PCI_DID_440FX[15:8];
                3'd1:    cfg_rd_byte = PCI_DID_PIIX3_ISA[15:8];
                3'd2:    cfg_rd_byte = PCI_DID_PIIX3_IDE[15:8];
                3'd3:    cfg_rd_byte = PCI_DID_PIIX3_USB[15:8];
                default: ;
            endcase
        end else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h60)) cfg_rd_byte = drb0_q;
        else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h61)) cfg_rd_byte = drb1_q;
        else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h62)) cfg_rd_byte = drb2_q;
        else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h63)) cfg_rd_byte = drb3_q;
        else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h64)) cfg_rd_byte = drb4_q;
        else if ((cfg_fn_slot == 3'd0) && (cfg_rd_off == 8'h65)) cfg_rd_byte = drb5_q;
        else if (((cfg_fn_slot == 3'd2) || (cfg_fn_slot == 3'd3)) && cfg_rd_off[7]) cfg_rd_byte = 8'h00;
    end

    // Snoop output
    always_comb begin
        snoop_req = SNOOP_REQ_IDLE;
        if ((dma_fsm_q == DMA_SNOOP) || (dma_fsm_q == DMA_SNOOP_WB)) begin
            snoop_req.valid = (dma_fsm_q == DMA_SNOOP);
            snoop_req.inv   = dma_we_q;
            snoop_req.addr  = {4'd0, dma_addr_q[27:5]};
        end
    end

    // DDR3 Arbiter
    logic        ddr_rd_busy_q;
    logic [1:0]  ddr_rd_owner_q;
    logic [1:0]  ddr_rd_beats_q;
    logic        grant_flash_ddr, grant_host_ddr, grant_dma_ddr, grant_nic_ddr;
    logic        nic_rvalid_q;
    logic [63:0] nic_rdata_q;

    always_comb begin
        grant_flash_ddr = 1'b0;
        grant_host_ddr  = 1'b0;
        grant_dma_ddr   = 1'b0;
        grant_nic_ddr   = 1'b0;
        if (!ddr_rd_busy_q) begin
            if (flash_ddr_req.valid)                                     grant_flash_ddr = 1'b1;
            else if (h_fsm_q == H_DRAM_REQ)                              grant_host_ddr  = 1'b1;
            else if (dma_fsm_q == DMA_DDR_REQ)                           grant_dma_ddr   = 1'b1;
            else if (DOS_ULTIMATE && !nic_rvalid_q && nic_ddr_req.valid) grant_nic_ddr   = 1'b1;
        end
    end

    logic [1:0]  host_dram_qw;
    logic        host_ddr_burst4_lin;
    logic [24:0] host_dram_word;
    assign host_dram_qw        = (!h_we_q && h_burst4_q) ? (h_addr_q[4:3] ^ h_beat_q) : h_addr_q[4:3];
    assign host_ddr_burst4_lin = !h_we_q && h_burst4_q && (h_addr_q[4:3] == 2'b00);
    assign host_dram_word      = h_is_hsmram_q ? {11'h005, h_addr_q[16:5], host_dram_qw}
                                               : {h_dram_4mb_q, h_addr_q[21:5], host_dram_qw};

    always_comb begin
        ddr3_req      = DDR3_REQ_IDLE;
        flash_ddr_rsp = DDR3_RSP_IDLE;
        nic_ddr_rsp   = DDR3_RSP_IDLE;

        ddr3_req.valid    = grant_flash_ddr | grant_host_ddr | grant_dma_ddr | grant_nic_ddr;
        ddr3_req.we       = grant_flash_ddr ? flash_ddr_req.we :
                            grant_host_ddr  ? h_we_q           :
                            grant_dma_ddr   ? dma_we_q         : nic_ddr_req.we;
        ddr3_req.addr     = grant_flash_ddr ? flash_ddr_req.addr :
                            grant_nic_ddr   ? nic_ddr_req.addr   :
                            {DDR3_DRAM_BASE[28:25], (grant_host_ddr ? host_dram_word : dma_addr_q[27:3])};
        ddr3_req.wdata    = grant_flash_ddr ? flash_ddr_req.wdata :
                            grant_host_ddr  ? h_wdata_q           :
                            grant_dma_ddr   ? {dma_wdata_q, dma_wdata_q} : nic_ddr_req.wdata;
        ddr3_req.be       = grant_flash_ddr ? flash_ddr_req.be :
                            grant_host_ddr  ? h_be_q           :
                            grant_dma_ddr   ? (dma_addr_q[2] ? {dma_be_q, 4'h0} : {4'h0, dma_be_q}) : nic_ddr_req.be;
        ddr3_req.burstcnt = grant_flash_ddr ? flash_ddr_req.burstcnt :
                            grant_host_ddr  ? (host_ddr_burst4_lin ? 8'd4 : 8'd1) : 8'd1;

        if (grant_flash_ddr) flash_ddr_rsp.ready = ddr3_rsp.ready;

        if (ddr_rd_busy_q && (ddr_rd_owner_q == 2'd1)) begin
            flash_ddr_rsp.rvalid = ddr3_rsp.rvalid;
            flash_ddr_rsp.rdata  = ddr3_rsp.rdata;
        end

        if (DOS_ULTIMATE) begin
            if (grant_nic_ddr) nic_ddr_rsp.ready = ddr3_rsp.ready;
            nic_ddr_rsp.rvalid = nic_rvalid_q;
            nic_ddr_rsp.rdata  = nic_rdata_q;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (DOS_ULTIMATE && ddr_rd_busy_q && (ddr_rd_owner_q == 2'd3) && ddr3_rsp.rvalid) begin
            nic_rdata_q <= ddr3_rsp.rdata;
        end
    end

    logic [31:0] dma_rdata32;
    logic        dma_ddr_rvalid;
    assign dma_ddr_rvalid = ddr_rd_busy_q && (ddr_rd_owner_q == 2'd2) && ddr3_rsp.rvalid;
    assign dma_rdata32    = dma_addr_q[2] ? ddr3_rsp.rdata[63:32] : ddr3_rsp.rdata[31:0];

    always_comb begin
        pci_bm_rsp         = PCI_BM_RSP_IDLE;
        ide_dma_ready      = 1'b0;
        ide_dma_rvalid     = 1'b0;
        ide_dma_rdata      = dma_rdata32;
        dma8237_mem_ready  = 1'b0;
        dma8237_mem_rvalid = 1'b0;
        dma8237_mem_rdata  = dma_rdata32;

        if ((dma_fsm_q == DMA_DDR_REQ) && grant_dma_ddr && ddr3_rsp.ready) begin
            case (dma_src_q)
                2'd0: pci_bm_rsp.ready  = 1'b1;
                2'd1: ide_dma_ready     = 1'b1;
                2'd2: dma8237_mem_ready = 1'b1;
                default: ;
            endcase
        end
        if (dma_ddr_rvalid) begin
            case (dma_src_q)
                2'd0: begin pci_bm_rsp.rvalid = 1'b1; pci_bm_rsp.rdata = dma_rdata32; end
                2'd1: ide_dma_rvalid     = 1'b1;
                2'd2: dma8237_mem_rvalid = 1'b1;
                default: ;
            endcase
        end
    end

    assign pci_m2t = pci_m2t_q;

    assign isa_req = isa_req_q;

    // Direct 64-bit host-bus -> ET6000 VRAM fastpath (2-entry registered skid pipe + burst4 read)
    logic        vf_wr_valid_q, vf_wr_skid_v_q;
    logic [21:3] vf_wr_qw_q, vf_wr_skid_qw_q, vf_rd_qw_q;
    logic [63:0] vf_wr_wdata_q, vf_wr_skid_wdata_q;
    logic [7:0]  vf_wr_be_q, vf_wr_skid_be_q;

    wire host_smram_a0000_open = smram_q[3] && ((smram_q[6] && !smram_q[4]) ||
                                 (!host_req.smiact_n && (host_req.is_code || !smram_q[5])));
    wire fast_bar0_hit  = DOS_ULTIMATE && (host_req.addr[31:28] != 4'h0) &&
                          et6k_bar0_lfb_hit(et6k_fast_cfg, host_req.addr);
    wire fast_a0000_hit = DOS_ULTIMATE &&
                          et6k_a0000_fast_hit(et6k_fast_cfg, host_req.addr, host_smram_a0000_open);
    wire fast_vram_hit  = DOS_ULTIMATE && !cfg_sweep_q && host_req.valid &&
                          !host_req.is_special && !host_req.is_io && (fast_bar0_hit || fast_a0000_hit);
    wire [21:3] fast_qw_c = fast_a0000_hit
                          ? {(host_req.we ? et6k_fast_cfg.wr_bank : et6k_fast_cfg.rd_bank), host_req.addr[15:3]}
                          : host_req.addr[21:3];

    always_comb begin
        vram_fast_req = VRAM_FAST_REQ_IDLE;
        if (DOS_ULTIMATE) begin
            if (vf_wr_valid_q) begin
                vram_fast_req.valid   = 1'b1;
                vram_fast_req.we      = 1'b1;
                vram_fast_req.qw_addr = vf_wr_qw_q;
                vram_fast_req.wdata   = vf_wr_wdata_q;
                vram_fast_req.be      = vf_wr_be_q;
            end else if (h_fsm_q == H_VRAM_FAST_RD) begin
                vram_fast_req.valid   = 1'b1;
                vram_fast_req.we      = 1'b0;
                vram_fast_req.qw_addr = {vf_rd_qw_q[21:5], h_burst4_q ? (vf_rd_qw_q[4:3] ^ h_beat_q) : vf_rd_qw_q[4:3]};
                vram_fast_req.be      = 8'hFF;
            end
        end
    end

    // Registered backpressure cuts vram_fast_rsp.ready -> host_rsp.ready -> l2_cache -> p55c_l1d
    wire vf_wr_can_accept = !DOS_ULTIMATE || !vf_wr_skid_v_q;
    wire vf_wr_push       = DOS_ULTIMATE && (h_fsm_q == H_IDLE) && !cfg_sweep_q &&
                            vf_wr_can_accept && host_req.valid && fast_vram_hit &&
                            host_req.we && (host_req.be != 8'h00);
    wire vf_wr_pop        = DOS_ULTIMATE && vf_wr_valid_q && vram_fast_rsp.ready;

    always_comb begin
        host_rsp       = host_rsp_idle();
        host_rsp.ready = (h_fsm_q == H_IDLE) && !cfg_sweep_q && vf_wr_can_accept;
        host_rsp.ken_n = h_ken_n_q;

        host_rsp.rvalid = ((h_fsm_q == H_DRAM_DAT) && ddr_rd_busy_q && (ddr_rd_owner_q == 2'd0) && ddr3_rsp.rvalid) ||
                          ((h_fsm_q == H_FLASH_DAT) && flash_rsp_rvalid) ||
                          (DOS_ULTIMATE && (h_fsm_q == H_VRAM_FAST_DAT) && vram_fast_rsp.rvalid) ||
                          (h_fsm_q == H_RSP_ONE);
        host_rsp.rdata  = (h_fsm_q == H_DRAM_DAT)  ? ddr3_rsp.rdata :
                          (h_fsm_q == H_FLASH_DAT) ? flash_rsp_rdata :
                          (DOS_ULTIMATE && (h_fsm_q == H_VRAM_FAST_DAT)) ? vram_fast_rsp.rdata :
                                                                           h_rdata_q;
    end

    // Single shared 32-bit local-register write-back mux for h_rdata_q
    logic        hrd_wr_lo, hrd_wr_hi;
    logic [31:0] hrd_wr_val;
    always_comb begin
        hrd_wr_lo  = 1'b0;
        hrd_wr_hi  = 1'b0;
        hrd_wr_val = 32'hFFFF_FFFF;

        if ((h_fsm_q == H_IDLE) && !cfg_sweep_q && vf_wr_can_accept && host_req.valid) begin
            if (host_req.is_special && (host_req.special_cyc == HOST_SPEC_INTA)) begin
                hrd_wr_lo  = 1'b1;
                hrd_wr_val = {24'd0, inta_vec};
            end else if (!host_req.is_special && !host_req.is_io) begin
                hrd_wr_lo  = 1'b1;
                hrd_wr_hi  = 1'b1;
                hrd_wr_val = 32'hFFFF_FFFF;
            end else if (host_req.is_io && !host_req.we) begin
                automatic logic lo_act = (host_req.be[3:0] != 4'h0);
                automatic logic dw_hi  = !lo_act;
                automatic logic [3:0]  dw_be = dw_hi ? host_req.be[7:4] : host_req.be[3:0];
                automatic logic [15:0] port  = {host_req.addr[15:3], dw_hi, first_be4(dw_be)};
                if ((port[15:2] == 14'h033E) && (dw_be == 4'b1111)) begin
                    hrd_wr_lo = 1'b1; hrd_wr_hi = 1'b1; hrd_wr_val = cfg_addr_q;
                end else if (port == 16'h0CF9) begin
                    hrd_wr_lo = 1'b1; hrd_wr_hi = 1'b1; hrd_wr_val = {4{rc_0cf9_q}};
                end
            end
        end else if ((h_fsm_q == H_CFG_INT) && !h_we_q && (cfg_byte_step_q == 3'd4)) begin
            hrd_wr_lo  = !h_dw_hi_q;
            hrd_wr_hi  =  h_dw_hi_q;
            hrd_wr_val = {cfg_rd_byte, cfg_rd_acc_q[23:0]};
        end else if ((h_fsm_q == H_BUS_RD_DONE) && !h_we_q) begin
            hrd_wr_lo = !h_dw_hi_q;
            hrd_wr_hi =  h_dw_hi_q;
            case (bus_rd_src_q)
                2'd0:    hrd_wr_val = int_io_rd_lat_q;
                2'd1:    hrd_wr_val = pci_rd_lat_q;
                2'd2:    hrd_wr_val = isa_rd_lat_q;
                default: hrd_wr_val = 32'hFFFF_FFFF;
            endcase
        end
    end

    assign smi_ack_pulse = (h_fsm_q == H_IDLE) && !cfg_sweep_q && vf_wr_can_accept && host_req.valid &&
                           host_req.is_special && (host_req.special_cyc == HOST_SPEC_SMIACK);

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            cfg_sweep_q     <= 1'b1;
            cfg_sweep_idx_q <= 10'd0;

            cfg_addr_q      <= 32'h0000_0000;
            rc_0cf9_q       <= 8'h00;
            cpurst_cnt_q    <= 4'd0;
            soft_init_cnt_q <= 4'd0;

            for (int i = 0; i < 7; i = i + 1) pam_q[i] <= 8'h00;
            drb0_q          <= rst_drb0;
            drb1_q          <= rst_drb1;
            drb2_q          <= rst_drb2;
            drb3_q          <= rst_drb3;
            drb4_q          <= rst_drb3;
            drb5_q          <= rst_drb3;
            esmramc_q       <= 8'h00;
            smram_q         <= 8'h02;

            xbcs_bioswe_q   <= 1'b0;
            xbcs_ebios_q    <= 1'b1;
            for (int i = 0; i < 4; i = i + 1) pirqrc_q[i] <= 8'h80;

            ide_io_en_q     <= 1'b1;
            ide_bm_en_q     <= 1'b0;
            ide_pri_en_q    <= 1'b1;
            ide_sec_en_q    <= 1'b1;
            ide_bar4_q      <= 12'd0;

            usb_io_en_q     <= 1'b0;
            usb_bar4_q      <= 11'd0;

            pmba_q            <= 10'd0;
            devactb_apmc_en_q <= 1'b0;
            pm_io_en_q        <= 1'b0;
            smbba_q           <= 12'd0;
            smb_io_en_q       <= 1'b0;

            dma_fsm_q       <= DMA_IDLE;

            ddr_rd_busy_q   <= 1'b0;
            ddr_rd_owner_q  <= 2'd0;
            ddr_rd_beats_q  <= 2'd0;
            nic_rvalid_q    <= 1'b0;

            h_fsm_q              <= H_IDLE;
            h_we_q               <= 1'b0;
            h_is_io_q            <= 1'b0;
            h_burst4_q           <= 1'b0;
            h_ken_n_q            <= 1'b1;
            h_is_hsmram_q        <= 1'b0;
            h_pci_mem_burst_q    <= 1'b0;
            h_smiact_n_q         <= 1'b1;
            h_is_code_q          <= 1'b0;
            h_drb_hit_q          <= 1'b0;
            h_drb_unpop_q        <= 1'b0;
            h_dec_dram_4mb_q     <= 6'd0;
            h_dram_4mb_q         <= 6'd0;
            h_flash_hi2_q        <= 2'b00;
            h_dw_hi_q            <= 1'b0;
            h_split_2nd_q        <= 1'b0;
            bus_rd_src_q         <= 2'd3;
            bus_rd_from_io_int_q <= 1'b0;
            isa_req_q.ior        <= 1'b0;
            isa_req_q.iow        <= 1'b0;
            isa_req_q.memr       <= 1'b0;
            isa_req_q.memw       <= 1'b0;
            isa_req_q.aen        <= 1'b0;
            isa_req_q.dack       <= 8'h00;
            isa_req_q.tc         <= 1'b0;
            isa_own_host_q       <= 1'b0;
            isa_own_dma_q        <= 1'b0;
            pci_m2t_q.valid      <= 1'b0;
            pci_m2t_q.burst_cont <= 1'b0;
            pci_m2t_active_q     <= 1'b0;
            io_pic_hit_q         <= 1'b0;
            io_dma_hit_q         <= 1'b0;
            io_rtc_hit_q         <= 1'b0;
            io_acpi_hit_q        <= 1'b0;
            io_ide_hit_q         <= 1'b0;
            io_f0_hit_q          <= 1'b0;
            io_any_hit_q         <= 1'b0;
            h_beat_q             <= 2'd0;
            pci_to_q             <= 2'd0;
            h_pci_space_q        <= PCI_MEM;
            h_isa_fallback_q     <= 1'b0;
            cfg_byte_step_q      <= 3'd0;
            inta_req             <= 1'b0;
            vf_wr_valid_q        <= 1'b0;
            vf_wr_skid_v_q       <= 1'b0;
        end else begin
            inta_req <= 1'b0;
            if (DOS_ULTIMATE) begin
                case ({vf_wr_valid_q, vf_wr_skid_v_q, vf_wr_pop, vf_wr_push})
                    4'b00_0_1,
                    4'b10_1_1: begin
                        vf_wr_valid_q <= 1'b1;
                        vf_wr_qw_q    <= fast_qw_c;
                        vf_wr_wdata_q <= host_req.wdata;
                        vf_wr_be_q    <= host_req.be;
                    end
                    4'b10_1_0: begin
                        vf_wr_valid_q <= 1'b0;
                    end
                    4'b10_0_1: begin
                        vf_wr_skid_v_q     <= 1'b1;
                        vf_wr_skid_qw_q    <= fast_qw_c;
                        vf_wr_skid_wdata_q <= host_req.wdata;
                        vf_wr_skid_be_q    <= host_req.be;
                    end
                    4'b11_1_0: begin
                        vf_wr_valid_q  <= 1'b1;
                        vf_wr_qw_q     <= vf_wr_skid_qw_q;
                        vf_wr_wdata_q  <= vf_wr_skid_wdata_q;
                        vf_wr_be_q     <= vf_wr_skid_be_q;
                        vf_wr_skid_v_q <= 1'b0;
                    end
                    default: ;
                endcase
            end
            if (cpurst_cnt_q != 4'd0) begin
                cpurst_cnt_q <= cpurst_cnt_q - 4'd1;
                if (cpurst_cnt_q == 4'd1) rc_0cf9_q[2] <= 1'b0;
            end
            if (soft_init_cnt_q != 4'd0) begin
                soft_init_cnt_q <= soft_init_cnt_q - 4'd1;
                if (soft_init_cnt_q == 4'd1) rc_0cf9_q[2] <= 1'b0;
            end

            if (cfg_sweep_q) begin
                if (cfg_sweep_idx_q == 10'd1023) cfg_sweep_q <= 1'b0;
                else cfg_sweep_idx_q <= cfg_sweep_idx_q + 10'd1;
            end

            nic_rvalid_q <= 1'b0;
            if (ddr_rd_busy_q) begin
                if (ddr3_rsp.rvalid) begin
                    if (DOS_ULTIMATE && (ddr_rd_owner_q == 2'd3)) nic_rvalid_q <= 1'b1;
                    if (ddr_rd_beats_q == 2'd0) ddr_rd_busy_q <= 1'b0;
                    else ddr_rd_beats_q <= ddr_rd_beats_q - 2'd1;
                end
            end else if (ddr3_req.valid && !ddr3_req.we && ddr3_rsp.ready) begin
                ddr_rd_busy_q  <= 1'b1;
                ddr_rd_beats_q <= (ddr3_req.burstcnt == 8'd4) ? 2'd3 : 2'd0;
                if (grant_flash_ddr)      ddr_rd_owner_q <= 2'd1;
                else if (grant_host_ddr)  ddr_rd_owner_q <= 2'd0;
                else if (grant_dma_ddr)   ddr_rd_owner_q <= 2'd2;
                else                      ddr_rd_owner_q <= 2'd3;
            end

            // Coherent DMA Snoop + DDR3 FSM
            case (dma_fsm_q)
                DMA_IDLE: begin
                    if (pci_bm_req.valid && pci_ce) begin
                        dma_src_q <= 2'd0; dma_we_q <= pci_bm_req.we; dma_addr_q <= pci_bm_req.addr[27:0];
                        dma_wdata_q <= pci_bm_req.wdata; dma_be_q <= pci_bm_req.be; dma_fsm_q <= DMA_SNOOP;
                    end else if (ide_dma_valid) begin
                        dma_src_q <= 2'd1; dma_we_q <= ide_dma_we; dma_addr_q <= ide_dma_addr[27:0];
                        dma_wdata_q <= ide_dma_wdata; dma_be_q <= ide_dma_be; dma_fsm_q <= DMA_SNOOP;
                    end else if (dma8237_mem_valid) begin
                        dma_src_q <= 2'd2; dma_we_q <= dma8237_mem_we; dma_addr_q <= dma8237_mem_addr[27:0];
                        dma_wdata_q <= dma8237_mem_wdata; dma_be_q <= dma8237_mem_be; dma_fsm_q <= DMA_SNOOP;
                    end
                end
                DMA_SNOOP: begin
                    if (snoop_rsp.ready) begin
                        dma_fsm_q <= (snoop_rsp.hit_dirty && !snoop_rsp.wb_done) ? DMA_SNOOP_WB : DMA_DDR_REQ;
                    end
                end
                DMA_SNOOP_WB: if (snoop_rsp.wb_done) dma_fsm_q <= DMA_DDR_REQ;
                DMA_DDR_REQ:  if (grant_dma_ddr && ddr3_rsp.ready) dma_fsm_q <= dma_we_q ? DMA_IDLE : DMA_DDR_DAT;
                DMA_DDR_DAT:  if (dma_ddr_rvalid) dma_fsm_q <= DMA_IDLE;
                default: dma_fsm_q <= DMA_IDLE;
            endcase

            // Dedicated midpoint read-return capture banks (zero muxing with unrelated domains)
            if (h_fsm_q == H_IO_INT) int_io_rd_lat_q <= int_io_rdata32;
            if (pci_ce) begin
                pci_rd_lat_q <= pci_t2m.rdata;
                isa_rd_lat_q <= isa_rsp.claim ? isa_rsp.rdata : 32'hFFFF_FFFF;
            end

            // Registered PCI target request output (cuts u_chipset -> u_matrox/u_rtl8029 launch cones)
            if (pci_m2t_active_q) begin
                if (pci_ce && ((pci_t2m.devsel && pci_t2m.ready) || (!pci_t2m.devsel && (pci_to_q >= 2'd2)))) begin
                    pci_m2t_q.valid  <= 1'b0;
                    pci_m2t_active_q <= 1'b0;
                end
            end else if ((h_fsm_q == H_PCI_WAIT) && (!DOS_ULTIMATE || !vf_wr_valid_q)) begin
                pci_m2t_q.valid  <= 1'b1;
                pci_m2t_q.space  <= h_pci_space_q;
                pci_m2t_q.we     <= h_we_q;
                pci_m2t_q.bdf    <= cfg_addr_q[23:8];
                pci_m2t_q.addr   <= (h_pci_space_q == PCI_CFG) ? {24'd0, cfg_addr_q[7:2], 2'b00} : cur_dw_addr;
                pci_m2t_q.wdata  <= cur_dw_wdata;
                pci_m2t_q.be     <= cur_dw_be;
                pci_m2t_active_q <= 1'b1;
            end

            // Registered ISA bus arbiter & request output (cuts cross-chip u_chipset/u_dma8237 -> ISA cones)
            if (isa_own_dma_q) begin
                if (pci_ce && isa_rsp.iochrdy) begin
                    isa_req_q.ior  <= 1'b0;
                    isa_req_q.iow  <= 1'b0;
                    isa_req_q.memr <= 1'b0;
                    isa_req_q.memw <= 1'b0;
                    isa_req_q.aen  <= 1'b0;
                    isa_req_q.dack <= 8'h00;
                    isa_req_q.tc   <= 1'b0;
                    isa_own_dma_q  <= 1'b0;
                end
            end else if (isa_own_host_q) begin
                if (pci_ce && isa_rsp.iochrdy) begin
                    isa_req_q.ior  <= 1'b0;
                    isa_req_q.iow  <= 1'b0;
                    isa_req_q.memr <= 1'b0;
                    isa_req_q.memw <= 1'b0;
                    isa_own_host_q <= 1'b0;
                end
            end else if (pci_ce && dma8237_bus_active) begin
                isa_req_q     <= dma8237_isa_req;
                isa_own_dma_q <= 1'b1;
            end else if (pci_ce && (h_fsm_q == H_ISA_WAIT) && (!DOS_ULTIMATE || !vf_wr_valid_q)) begin
                isa_req_q.ior   <=  h_is_io_q && !h_we_q;
                isa_req_q.iow   <=  h_is_io_q &&  h_we_q;
                isa_req_q.memr  <= !h_is_io_q && !h_we_q;
                isa_req_q.memw  <= !h_is_io_q &&  h_we_q;
                isa_req_q.aen   <= 1'b0;
                isa_req_q.dack  <= 8'h00;
                isa_req_q.tc    <= 1'b0;
                isa_req_q.addr  <= h_is_io_q ? {8'h00, cur_io_port_q} : {h_addr_q[23:3], h_dw_hi_q, cur_io_port_q[1:0]};
                isa_req_q.wdata <= cur_dw_wdata;
                isa_req_q.be    <= cur_dw_be;
                isa_own_host_q  <= 1'b1;
            end

            if (hrd_wr_lo) h_rdata_q[31:0]  <= hrd_wr_val;
            if (hrd_wr_hi) h_rdata_q[63:32] <= hrd_wr_val;

            // Host Bus Transaction FSM
            case (h_fsm_q)
                H_IDLE: begin
                    if (!cfg_sweep_q && vf_wr_can_accept && host_req.valid) begin
                        automatic logic        lo_act = (host_req.be[3:0] != 4'h0);
                        automatic logic        hi_act = (host_req.be[7:4] != 4'h0);
                        automatic logic        dw_hi  = !lo_act;
                        automatic logic [3:0]  dw_be  = dw_hi ? host_req.be[7:4] : host_req.be[3:0];
                        automatic logic [31:0] dw_wd  = dw_hi ? host_req.wdata[63:32] : host_req.wdata[31:0];
                        automatic logic [15:0] port   = {host_req.addr[15:3], dw_hi, first_be4(dw_be)};

                        h_we_q            <= host_req.we;
                        h_is_io_q         <= host_req.is_io;
                        h_burst4_q        <= host_req.burst4;
                        h_addr_q          <= host_req.addr;
                        h_drb_hit_q       <= drb_hit;
                        h_drb_unpop_q     <= (drb_row_cap == 8'd0);
                        h_dec_dram_4mb_q  <= dec_dram_4mb;
                        h_smiact_n_q      <= host_req.smiact_n;
                        h_is_code_q       <= host_req.is_code;
                        h_pci_mem_burst_q <= 1'b0;
                        h_wdata_q         <= host_req.wdata;
                        h_be_q            <= host_req.be;
                        h_ken_n_q         <= 1'b1;
                        h_beat_q          <= 2'd0;
                        pci_to_q          <= 2'd0;
                        h_dw_hi_q         <= dw_hi;
                        h_split_2nd_q     <= lo_act && hi_act;
                        cur_io_port_q     <= port;
                        cur_io_byte_w_q   <= first_wbyte(dw_be, dw_wd);

                        if (host_req.is_special) begin
                            case (host_req.special_cyc)
                                HOST_SPEC_INTA: begin
                                    inta_req <= 1'b1; h_fsm_q <= H_RSP_ONE;
                                end
                                HOST_SPEC_SHUTDOWN: soft_init_cnt_q <= 4'd15;
                                default: ;
                            endcase
                        end else if (host_req.is_io) begin
                            if ((port[15:2] == 14'h033E) && (dw_be == 4'b1111)) begin
                                if (host_req.we) cfg_addr_q <= {dw_wd[31:2], 2'b00};
                                else             h_fsm_q    <= H_RSP_ONE;
                            end else if (port == 16'h0CF9) begin
                                if (host_req.we) begin
                                    rc_0cf9_q <= dw_wd[15:8];
                                    if (dw_wd[10] && !rc_0cf9_q[2]) begin
                                        if (dw_wd[9]) cpurst_cnt_q    <= 4'd15;
                                        else          soft_init_cnt_q <= 4'd15;
                                    end
                                end else begin
                                    h_fsm_q <= H_RSP_ONE;
                                end
                            end else if ((port[15:2] == 14'h033F) && cfg_addr_q[31]) begin
                                if (cfg_int_hit) begin
                                    cfg_byte_step_q <= 3'd0; cfg_rd_acc_q <= 24'd0; h_fsm_q <= H_CFG_INT;
                                end else begin
                                    h_pci_space_q <= PCI_CFG; h_isa_fallback_q <= 1'b0; h_fsm_q <= H_PCI_WAIT;
                                end
                            end else begin
                                h_pci_space_q <= PCI_IO; h_isa_fallback_q <= 1'b1; h_fsm_q <= H_IO_DEC;
                            end
                        end else if (fast_vram_hit) begin
                            if (!host_req.we) begin
                                vf_rd_qw_q <= fast_qw_c;
                                h_fsm_q    <= H_VRAM_FAST_RD;
                            end
                        end else begin
                            h_fsm_q <= H_MEM_DEC;
                        end
                    end
                end

                H_MEM_DEC: begin
                    h_dram_4mb_q  <= (h_addr_q[31:19] == 13'h0001) ? 6'd0 : h_dec_dram_4mb_q;
                    h_is_hsmram_q <= dec_is_hsmram;
                    h_flash_hi2_q <= dec_flash_hi2;
                    h_ken_n_q     <= dec_ken_n;
                    case (dec_mem_tgt)
                        TGT_DRAM:  h_fsm_q <= H_DRAM_REQ;
                        TGT_FLOAT: h_fsm_q <= h_we_q ? H_IDLE : H_RSP_ONE;
                        TGT_FLASH: h_fsm_q <= H_FLASH_REQ;
                        default: begin
                            h_pci_space_q     <= PCI_MEM;
                            h_isa_fallback_q  <= (h_addr_q[31:24] == 8'h00);
                            h_pci_mem_burst_q <= h_burst4_q && !h_we_q;
                            h_fsm_q           <= H_PCI_WAIT;
                        end
                    endcase
                end

                H_DRAM_REQ: if (grant_host_ddr && ddr3_rsp.ready) begin h_fsm_q <= h_we_q ? H_IDLE : H_DRAM_DAT; end
                H_DRAM_DAT: if (ddr_rd_busy_q && (ddr_rd_owner_q == 2'd0) && ddr3_rsp.rvalid) begin
                    if (!h_burst4_q || (h_beat_q == 2'd3)) begin
                        h_fsm_q <= H_IDLE;
                    end else begin
                        h_beat_q <= h_beat_q + 2'd1;
                        if (!host_ddr_burst4_lin) h_fsm_q <= H_DRAM_REQ;
                    end
                end

                H_FLASH_REQ: if (flash_rsp_ready) begin h_beat_q <= 2'd0; h_fsm_q <= h_we_q ? H_IDLE : H_FLASH_DAT; end
                H_FLASH_DAT: if (flash_rsp_rvalid) begin
                    if (!h_burst4_q || (h_beat_q == 2'd3)) h_fsm_q <= H_IDLE; else h_beat_q <= h_beat_q + 2'd1;
                end

                H_VRAM_FAST_RD: begin
                    if (!vf_wr_valid_q && vram_fast_rsp.ready) begin
                        h_fsm_q <= H_VRAM_FAST_DAT;
                    end
                end

                H_VRAM_FAST_DAT: begin
                    if (vram_fast_rsp.rvalid) begin
                        if (!h_burst4_q || (h_beat_q == 2'd3)) begin
                            h_fsm_q <= H_IDLE;
                        end else begin
                            h_beat_q <= h_beat_q + 2'd1;
                            h_fsm_q  <= H_VRAM_FAST_RD;
                        end
                    end
                end

                H_CFG_INT: begin
                    if (h_we_q) begin
                        if ((cfg_byte_step_q < 3'd4) && cur_dw_be[cfg_byte_step_q[1:0]] && cfg_wr_allowed) begin
                            case (cfg_fn_slot)
                                3'd0: begin
                                    case (cfg_cur_off)
                                        8'h59: pam_q[0] <= cfg_masked_wbyte;
                                        8'h5A: pam_q[1] <= cfg_masked_wbyte;
                                        8'h5B: pam_q[2] <= cfg_masked_wbyte;
                                        8'h5C: pam_q[3] <= cfg_masked_wbyte;
                                        8'h5D: pam_q[4] <= cfg_masked_wbyte;
                                        8'h5E: pam_q[5] <= cfg_masked_wbyte;
                                        8'h5F: pam_q[6] <= cfg_masked_wbyte;
                                        8'h60: drb0_q <= cfg_masked_wbyte;
                                        8'h61: drb1_q <= cfg_masked_wbyte;
                                        8'h62: drb2_q <= cfg_masked_wbyte;
                                        8'h63: begin drb3_q <= cfg_masked_wbyte; drb4_q <= cfg_masked_wbyte; drb5_q <= cfg_masked_wbyte; end
                                        8'h64: begin drb4_q <= cfg_masked_wbyte; drb5_q <= cfg_masked_wbyte; end
                                        8'h65: drb5_q <= cfg_masked_wbyte;
                                        8'h71: esmramc_q <= cfg_masked_wbyte;
                                        8'h72: smram_q   <= cfg_masked_wbyte;
                                        default: ;
                                    endcase
                                end
                                3'd1: begin
                                    case (cfg_cur_off)
                                        8'h4E: begin xbcs_bioswe_q <= cfg_masked_wbyte[2]; xbcs_ebios_q <= cfg_masked_wbyte[6]; end
                                        8'h60: pirqrc_q[0] <= cfg_masked_wbyte;
                                        8'h61: pirqrc_q[1] <= cfg_masked_wbyte;
                                        8'h62: pirqrc_q[2] <= cfg_masked_wbyte;
                                        8'h63: pirqrc_q[3] <= cfg_masked_wbyte;
                                        default: ;
                                    endcase
                                end
                                3'd2: begin
                                    case (cfg_cur_off)
                                        8'h04: begin ide_io_en_q <= cfg_masked_wbyte[0]; ide_bm_en_q <= cfg_masked_wbyte[2]; end
                                        8'h20: ide_bar4_q[7:4]  <= cfg_masked_wbyte[7:4];
                                        8'h21: ide_bar4_q[15:8] <= cfg_masked_wbyte;
                                        8'h41: ide_pri_en_q     <= cfg_masked_wbyte[7];
                                        8'h43: ide_sec_en_q     <= cfg_masked_wbyte[7];
                                        default: ;
                                    endcase
                                end
                                3'd3: begin
                                    if (!DOS_ULTIMATE) begin
                                        case (cfg_cur_off)
                                            8'h04: usb_io_en_q      <= cfg_masked_wbyte[0];
                                            8'h20: usb_bar4_q[7:5]  <= cfg_masked_wbyte[7:5];
                                            8'h21: usb_bar4_q[15:8] <= cfg_masked_wbyte;
                                            default: ;
                                        endcase
                                    end
                                end
                                default: begin
                                    case (cfg_cur_off)
                                        8'h40: pmba_q[7:6]       <= cfg_masked_wbyte[7:6];
                                        8'h41: pmba_q[15:8]      <= cfg_masked_wbyte;
                                        8'h5B: devactb_apmc_en_q <= cfg_masked_wbyte[1];
                                        8'h80: pm_io_en_q        <= cfg_masked_wbyte[0];
                                        8'h90: if (!DOS_ULTIMATE) smbba_q[7:4]  <= cfg_masked_wbyte[7:4];
                                        8'h91: if (!DOS_ULTIMATE) smbba_q[15:8] <= cfg_masked_wbyte;
                                        8'hD2: if (!DOS_ULTIMATE) smb_io_en_q   <= cfg_masked_wbyte[0];
                                        default: ;
                                    endcase
                                end
                            endcase
                        end
                        if (cfg_byte_step_q == 3'd3) h_fsm_q <= H_IDLE;
                        else cfg_byte_step_q <= cfg_byte_step_q + 3'd1;
                    end else begin
                        if (cfg_byte_step_q >= 3'd1) begin
                            case (cfg_byte_step_q - 3'd1)
                                3'd0: cfg_rd_acc_q[7:0]   <= cfg_rd_byte;
                                3'd1: cfg_rd_acc_q[15:8]  <= cfg_rd_byte;
                                3'd2: cfg_rd_acc_q[23:16] <= cfg_rd_byte;
                                3'd3: h_fsm_q <= H_RSP_ONE;
                                default: ;
                            endcase
                        end
                        if (cfg_byte_step_q < 3'd4) cfg_byte_step_q <= cfg_byte_step_q + 3'd1;
                    end
                end

                H_IO_DEC: begin
                    io_pic_hit_q  <= pic_claim;
                    io_dma_hit_q  <= dma8237_claim;
                    io_rtc_hit_q  <= rtc_claim;
                    io_acpi_hit_q <= acpi_claim;
                    io_ide_hit_q  <= ide_claim;
                    io_f0_hit_q   <= sel_io_f0;
                    io_any_hit_q  <= int_io_any_claim;
                    h_fsm_q       <= H_IO_INT;
                end

                H_IO_INT: begin
                    if (io_any_hit_q) begin
                        if (int_io_ready) begin
                            if (h_we_q && !h_split_2nd_q) begin
                                h_fsm_q <= H_IDLE;
                            end else begin
                                bus_rd_src_q         <= 2'd0;
                                bus_rd_from_io_int_q <= 1'b1;
                                h_fsm_q              <= H_BUS_RD_DONE;
                            end
                        end
                    end else begin
                        pci_to_q <= 2'd0; h_fsm_q <= H_PCI_WAIT;
                    end
                end

                H_PCI_WAIT: begin
                    if (pci_m2t_active_q && pci_ce) begin
                        if (pci_t2m.devsel && pci_t2m.ready) begin
                            if (h_we_q && !h_split_2nd_q) begin
                                h_fsm_q <= H_IDLE;
                            end else begin
                                bus_rd_src_q         <= 2'd1;
                                bus_rd_from_io_int_q <= 1'b0;
                                h_fsm_q              <= H_BUS_RD_DONE;
                            end
                        end else if (!pci_t2m.devsel) begin
                            if (pci_to_q >= 2'd2) begin
                                if (h_isa_fallback_q) begin
                                    h_fsm_q <= H_ISA_WAIT;
                                end else if (h_we_q && !h_split_2nd_q) begin
                                    h_fsm_q <= H_IDLE;
                                end else begin
                                    bus_rd_src_q         <= 2'd3;
                                    bus_rd_from_io_int_q <= 1'b0;
                                    h_fsm_q              <= H_BUS_RD_DONE;
                                end
                            end else begin
                                pci_to_q <= pci_to_q + 2'd1;
                            end
                        end
                    end
                end

                H_ISA_WAIT: begin
                    if (isa_own_host_q && pci_ce && isa_rsp.iochrdy) begin
                        if (h_we_q && !h_split_2nd_q) begin
                            h_fsm_q <= H_IDLE;
                        end else begin
                            bus_rd_src_q         <= 2'd2;
                            bus_rd_from_io_int_q <= 1'b0;
                            h_fsm_q              <= H_BUS_RD_DONE;
                        end
                    end
                end

                H_BUS_RD_DONE: begin
                    if (h_split_2nd_q) begin
                        h_split_2nd_q   <= 1'b0;
                        h_dw_hi_q       <= 1'b1;
                        pci_to_q        <= 2'd0;
                        cur_io_port_q   <= {h_addr_q[15:3], 1'b1, first_be4(h_be_q[7:4])};
                        cur_io_byte_w_q <= first_wbyte(h_be_q[7:4], h_wdata_q[63:32]);
                        h_fsm_q         <= bus_rd_from_io_int_q ? H_IO_DEC : H_PCI_WAIT;
                    end else begin
                        h_fsm_q <= h_we_q ? H_IDLE : H_RSP_ONE;
                    end
                end

                H_RSP_ONE: begin
                    if (!h_burst4_q || (h_beat_q == 2'd3)) begin
                        h_fsm_q <= H_IDLE;
                    end else begin
                        h_beat_q <= h_beat_q + 2'd1;
                        if (h_pci_mem_burst_q) begin
                            h_dw_hi_q     <= 1'b0;
                            h_split_2nd_q <= 1'b1;
                            pci_to_q      <= 2'd0;
                            cur_io_port_q <= {h_addr_q[15:3], 1'b0, first_be4(h_be_q[3:0])};
                            h_fsm_q       <= H_PCI_WAIT;
                        end
                    end
                end

                default: h_fsm_q <= H_IDLE;
            endcase
        end
    end

endmodule
