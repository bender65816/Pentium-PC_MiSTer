// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Top-level Pentium-PC SoC interconnect (Phase 0 compilable skeleton).

module pentium_pc_top
    import ddr3_map_pkg::*, p55c_fpu_mmx_pkg::*, host_bus_pkg::*, pci_pkg::*, et6000_pkg::*, isa_pkg::*, aud_sdram_pkg::*;
#(
    parameter int L2_SIZE_KB     = 256,
    parameter bit ENABLE_AWE32   = 1'b1,
    parameter bit ENABLE_GUS     = 1'b0,
    parameter bit ENABLE_ET6000  = 1'b0,
    parameter bit DOS_ULTIMATE   = ENABLE_ET6000,
    parameter bit ENABLE_NIC     = 1'b1,
    parameter bit DIRECT_L2_DDR3 = ENABLE_ET6000
) (
    input  logic             clk_cpu,
    input  logic             clk_aud,
    input  logic             clk_sdram,
    input  logic             clk_sdram_cap,
    input  logic             clk_vga,
    input  logic             rst,
    input  logic             pc_rst,
    input  logic             por_rst,
    input  logic [2:0]       cfg_cpu_freq,
    input  logic [2:0]       cfg_cpu_throttle,
    input  logic             cfg_pci_div3,
    input  logic             cfg_vga_a0000_wc,
    input  logic             cfg_id_440fx,
    input  logic [2:0]       cfg_ram_sz,
    input  logic [1:0]       cfg_isa_ne2k,
    input  logic             cfg_sharefs_en,
    input  aud_mode_e        aud_mode,
    input  logic [64:0]      hps_rtc,

    // HPS DDR3 64-bit Avalon-MM port (clk_cpu domain)
    output ddr3_req_t        ddr3_req,
    input  ddr3_rsp_t        ddr3_rsp,

    // Block storage channels (0..1 = FDD A:/B:, 2..5 = IDE0-M/S, IDE1-M/S)
    input  blk_hps_i_t [1:0] fdd_blk_i,
    output blk_hps_o_t [1:0] fdd_blk_o,
    input  blk_hps_i_t [3:0] ide_blk_i,
    output blk_hps_o_t [3:0] ide_blk_o,

    // ROM downloads (BIOS boot0.rom 8'h00, VBE boot1.rom 8'h40, Wave boot2.rom 8'h80)
    input  rom_ioctl_t       rom_ioctl,
    input  aud_ioctl_rom_t   ioctl_rom,
    output logic             ioctl_wait,

    // User I/O, PS/2, UART, MIDI & Joysticks
    input  logic [10:0]      ps2_key,
    input  logic [24:0]      ps2_mouse,
    input  logic [15:0]      ps2_mouse_ext,
    input  logic [31:0]      uart_speed,
    input  logic             uart_rxd,
    output logic             uart_txd,
    input  logic             uart_cts,
    input  logic             uart_dsr,
    output logic             uart_rts,
    output logic             uart_dtr,
    input  logic             midi_rxd,
    output logic             midi_txd,
    input  logic [31:0]      joy0,
    input  logic [31:0]      joy1,
    input  logic [15:0]      joy_a0,
    input  logic [15:0]      joy_a1,

    // Video scanout (clk_vga domain)
    output logic             ce_pixel,
    output logic [7:0]       vga_r,
    output logic [7:0]       vga_g,
    output logic [7:0]       vga_b,
    output logic             vga_hs,
    output logic             vga_vs,
    output logic             vga_de,

    // Audio PCM output (clk_aud domain) & speaker/aux
    output aud_pcm_t         pcm_out,
    output logic             pc_spkr_out,
    output logic signed [15:0] aux_pcm_l,
    output logic signed [15:0] aux_pcm_r,

    // External 128 MB GPIO SDRAM interface (clk_sdram domain)
    output logic             sdram_cke,
    output logic [12:0]      sdram_a,
    output logic [1:0]       sdram_ba,
    output logic [15:0]      sdram_dq_o,
    output logic             sdram_dq_oe,
    input  logic [15:0]      sdram_dq_i,
    output logic             sdram_dqml,
    output logic             sdram_dqmh,
    output logic             sdram_ncs,
    output logic             sdram_ncas,
    output logic             sdram_nras,
    output logic             sdram_nwe,

    output logic             acpi_soft_off,
    output logic [7:0]       port80_post
);

    // Register quasi-static HPS OSD/serial configuration inputs into clk_cpu domain
    logic [2:0]  cfg_cpu_freq_q;
    logic [2:0]  cfg_cpu_throttle_q;
    logic        cfg_pci_div3_q;
    logic        cfg_vga_a0000_wc_q;
    logic        cfg_id_440fx_q;
    logic [2:0]  cfg_ram_sz_q;
    logic [1:0]  cfg_isa_ne2k_q;
    logic        cfg_sharefs_en_q;
    aud_mode_e   aud_mode_q;
    logic [31:0] uart_speed_q;

    always_ff @(posedge clk_cpu) begin
        cfg_cpu_freq_q     <= cfg_cpu_freq;
        cfg_cpu_throttle_q <= cfg_cpu_throttle;
        cfg_pci_div3_q     <= cfg_pci_div3;
        cfg_vga_a0000_wc_q <= cfg_vga_a0000_wc;
        cfg_id_440fx_q     <= cfg_id_440fx;
        cfg_ram_sz_q       <= cfg_ram_sz;
        cfg_isa_ne2k_q     <= cfg_isa_ne2k;
        cfg_sharefs_en_q   <= cfg_sharefs_en;
        aud_mode_q         <= aud_mode;
        uart_speed_q       <= uart_speed;
    end

    logic [1:0] pci_div_q;
    logic       pci_ce;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            pci_div_q <= 2'd0;
        end else if (pci_div_q == (cfg_pci_div3_q ? 2'd2 : 2'd1)) begin
            pci_div_q <= 2'd0;
        end else begin
            pci_div_q <= pci_div_q + 2'd1;
        end
    end

    assign pci_ce = (pci_div_q == 2'd0);

    host_req_t     cpu_core_req, cpu_l2_req, l2_host_req;
    host_rsp_t     cpu_core_rsp, cpu_l2_rsp, l2_host_rsp;
    logic          io_rd_pend_q, io_rd_rvalid_q;
    logic [2:0]    io_rd_sh_q;
    logic [31:0]   io_rd_data_q;
    snoop_req_t    host_snoop_req, cpu_snoop_req, l2_snoop_req;
    snoop_rsp_t    l2_snoop_rsp, cpu_snoop_rsp, snoop_rsp_all;
    logic          cpu_snp_done_q, cpu_snp_dirty_q;
    cpu_sideband_t cpu_sideband;

    fpu_cmd_t      fpu_cmd;
    fpu_rsp_t      fpu_rsp;

    pci_m2t_t      pci_m2t;
    pci_t2m_t      pci_t2m_mga, pci_t2m_nic, pci_t2m_merged;
    pci_bm_req_t   pci_bm_req;
    pci_bm_rsp_t   pci_bm_rsp;
    logic          mga_inta_n, nic_intb_n;
    logic [3:0]    pirq_n;

    isa_req_t      isa_req;
    isa_rsp_t      isa_rsp_sio, isa_rsp_vga, isa_rsp_aud, isa_rsp_nic, isa_rsp_merged;
    logic          awe_mfben, mpu_io_en, game_io_en, sb_claims_irq9;
    logic [10:0]   mpu_io_base;
    logic [11:3]   game_io_base;
    logic          fdd0_present_q;
    logic          bios_wait, vbe_wait, aud_wait;
    logic          kbc_a20_gate, kbc_a20_we, kbc_rc_pulse;

    always_ff @(posedge clk_cpu) begin
        if (por_rst) begin
            fdd0_present_q <= 1'b0;
        end else if (fdd_blk_i[0].img_mounted) begin
            fdd0_present_q <= (fdd_blk_i[0].img_size != 64'd0);
        end
    end

    // Hold CPU/L2 in reset while HPS downloads BIOS/VBE/Wave ROMs, while keeping
    // DDR3/SDRAM download targets active even when Main_MiSTer asserts status[0]=1.
    rom_ioctl_t     rom_ioctl_eff;
    aud_ioctl_rom_t aud_ioctl_eff;
    always_comb begin
        rom_ioctl_eff = rom_ioctl;
        aud_ioctl_eff = ioctl_rom;
        if (ENABLE_ET6000) begin
            if (rom_ioctl.index != 8'h00) begin
                rom_ioctl_eff.download = 1'b0;
                rom_ioctl_eff.wr       = 1'b0;
            end
            aud_ioctl_eff = '0;
        end
    end

    logic       et6k_bios_ready;
    wire        et6k_hold_cpu = ENABLE_ET6000 && !et6k_bios_ready;
    wire        dl_active     = rom_ioctl_eff.download | aud_ioctl_eff.download;
    wire        dl_busy       = dl_active | ioctl_wait;
    logic       dl_prev_q;
    logic [3:0] post_dl_rst_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            dl_prev_q     <= 1'b0;
            post_dl_rst_q <= 4'd0;
        end else begin
            dl_prev_q <= dl_busy;
            if (!dl_busy && dl_prev_q) begin
                post_dl_rst_q <= 4'd15;
            end else if (dl_busy) begin
                post_dl_rst_q <= 4'd0;
            end else if (post_dl_rst_q != 4'd0) begin
                post_dl_rst_q <= post_dl_rst_q - 4'd1;
            end
        end
    end

    // Replicate synchronous resets per physical block so combinational HPS download
    // nets never fan out across 6,000+ sclr pins in a single clk_cpu cycle.
    (* preserve, dont_merge *) logic core_rst_cpu_q;
    (* preserve, dont_merge *) logic core_rst_fpu_q;
    (* preserve, dont_merge *) logic core_rst_l2_q;
    (* preserve, dont_merge *) logic dev_rst_chip_q;
    (* preserve, dont_merge *) logic sub_rst_other_q;
    (* preserve, dont_merge *) logic sub_rst_aud_q;
    (* preserve, dont_merge *) logic sub_rst_arb_q;

    always_ff @(posedge clk_cpu) begin
        core_rst_cpu_q  <= rst | pc_rst | dl_busy | (post_dl_rst_q != 4'd0) | et6k_hold_cpu;
        core_rst_fpu_q  <= rst | pc_rst | dl_busy | (post_dl_rst_q != 4'd0) | et6k_hold_cpu;
        core_rst_l2_q   <= rst | pc_rst | dl_busy | (post_dl_rst_q != 4'd0) | et6k_hold_cpu;
        dev_rst_chip_q  <= rst | (!dl_busy & (pc_rst | (post_dl_rst_q != 4'd0)));
        sub_rst_other_q <= rst | (!dl_busy & (pc_rst | (post_dl_rst_q != 4'd0)));
        sub_rst_aud_q   <= rst | (!dl_busy & (pc_rst | (post_dl_rst_q != 4'd0)));
        sub_rst_arb_q   <= rst | (!dl_busy & (pc_rst | (post_dl_rst_q != 4'd0)));
    end

    ddr3_req_t      ddr3_req_scan, ddr3_req_chipset, ddr3_req_draw, ddr3_req_nic, ddr3_req_arb;
    ddr3_rsp_t      ddr3_rsp_scan, ddr3_rsp_chipset, ddr3_rsp_draw, ddr3_rsp_nic, ddr3_rsp_nic_chip;
    ddr3_rsp_t      ddr3_rsp_scan_arb, ddr3_rsp_chipset_arb, ddr3_rsp_draw_arb, ddr3_rsp_nic_arb;
    et6k_fast_cfg_t et6k_fast_cfg;
    vram_fast_req_t vram_fast_req;
    cdda_stream_t   cdda_stream;
    logic           cdda_need_data, cdda_fifo_empty;
    vram_fast_rsp_t vram_fast_rsp;

    logic [31:0]   dbg_eip;

    p55c_core #(
        .ALIGN_IO_BUS (1'b1),
        .DOS_ULTIMATE (DOS_ULTIMATE),
        .L1I_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .L1D_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .BTB_ENTRIES  (DOS_ULTIMATE ? 1024 : 512)
    ) u_p55c_core (
        .clk_cpu          (clk_cpu),
        .rst              (core_rst_cpu_q),
        .cfg_cpu_throttle (cfg_cpu_throttle_q),
        .host_req         (cpu_core_req),
        .host_rsp         (cpu_core_rsp),
        .snoop_req        (cpu_snoop_req),
        .snoop_rsp        (cpu_snoop_rsp),
        .sideband         (cpu_sideband),
        .fpu_cmd          (fpu_cmd),
        .fpu_rsp          (fpu_rsp),
        .dbg_eip          (dbg_eip)
    );

    function automatic host_req_t gate_l2_req(input host_req_t r, input logic hold_off);
        host_req_t o;
        o       = r;
        o.valid = r.valid && !hold_off;
        return o;
    endfunction

    assign cpu_l2_req = gate_l2_req(cpu_core_req, io_rd_rvalid_q);

    always_comb begin
        cpu_core_rsp        = cpu_l2_rsp;
        cpu_core_rsp.ready  = cpu_l2_rsp.ready && !io_rd_rvalid_q;
        cpu_core_rsp.rvalid = io_rd_rvalid_q || (cpu_l2_rsp.rvalid && !io_rd_pend_q);
        if (io_rd_rvalid_q) begin
            cpu_core_rsp.rdata = {32'd0, io_rd_data_q};
            cpu_core_rsp.ken_n = 1'b1;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (core_rst_cpu_q) begin
            io_rd_pend_q   <= 1'b0;
            io_rd_rvalid_q <= 1'b0;
            io_rd_sh_q     <= 3'd0;
            io_rd_data_q   <= 32'd0;
        end else begin
            io_rd_rvalid_q <= 1'b0;
            if (io_rd_pend_q && cpu_l2_rsp.rvalid) begin
                automatic logic [63:0] io_sh_rdata = cpu_l2_rsp.rdata >> {io_rd_sh_q, 3'b000};
                io_rd_data_q   <= io_sh_rdata[31:0];
                io_rd_rvalid_q <= 1'b1;
                io_rd_pend_q   <= 1'b0;
            end else if (cpu_core_req.valid && !io_rd_rvalid_q && !cpu_core_req.we && cpu_l2_rsp.ready) begin
                io_rd_pend_q <= cpu_core_req.is_io && !cpu_core_req.is_special;
                io_rd_sh_q   <= cpu_core_req.addr[2:0];
            end
        end
    end

    p55c_fpu_mmx #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_p55c_fpu_mmx (
        .clk_cpu (clk_cpu),
        .rst     (core_rst_fpu_q),
        .cmd     (fpu_cmd),
        .rsp     (fpu_rsp)
    );

    l2_cache #(
        .L2_SIZE_KB   (L2_SIZE_KB),
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_l2_cache (
        .clk_cpu   (clk_cpu),
        .rst       (core_rst_l2_q),
        .cpu_req   (cpu_l2_req),
        .cpu_rsp   (cpu_l2_rsp),
        .mem_req   (l2_host_req),
        .mem_rsp   (l2_host_rsp),
        .snoop_req (l2_snoop_req),
        .snoop_rsp (l2_snoop_rsp)
    );

    isa_rsp_t      isa_rsp_sio_lat;
    logic          sio_claim_lat_q;
    logic [7:0]    sio_rbyte_lat_q;

    always_ff @(posedge clk_cpu) begin
        if (sub_rst_other_q) begin
            sio_claim_lat_q <= 1'b0;
            sio_rbyte_lat_q <= 8'd0;
        end else if (!pci_ce) begin
            sio_claim_lat_q <= isa_rsp_sio.claim;
            sio_rbyte_lat_q <= isa_rsp_sio.rdata[7:0];
        end
    end

    always_comb begin
        isa_rsp_sio_lat       = isa_rsp_sio;
        isa_rsp_sio_lat.claim = sio_claim_lat_q;
        isa_rsp_sio_lat.rdata = sio_claim_lat_q ? {4{sio_rbyte_lat_q}} : 32'd0;
    end

    assign pirq_n         = {nic_intb_n, 2'b11, mga_inta_n};
    assign pci_t2m_merged = pci_t2m_merge(pci_t2m_mga, pci_t2m_nic);
    assign isa_rsp_merged = isa_rsp_merge(isa_rsp_merge(isa_rsp_sio_lat, isa_rsp_vga), isa_rsp_merge(isa_rsp_aud, isa_rsp_nic));
    assign pci_bm_req     = PCI_BM_REQ_IDLE;
    assign ioctl_wait     = bios_wait | vbe_wait | aud_wait;

    // Hierarchical L1D -> L2 DMA snoop sequencer: flush/invalidate L1D into L2 first,
    // then snoop/flush/invalidate L2 to DDR3 before releasing DMA to DDR3.
    always_ff @(posedge clk_cpu) begin
        if (core_rst_l2_q || !host_snoop_req.valid) begin
            cpu_snp_done_q  <= 1'b0;
            cpu_snp_dirty_q <= 1'b0;
        end else if (!cpu_snp_done_q && cpu_snoop_rsp.ready &&
                     (!cpu_snoop_rsp.hit_dirty || cpu_snoop_rsp.wb_done)) begin
            cpu_snp_done_q  <= 1'b1;
            cpu_snp_dirty_q <= cpu_snoop_rsp.hit_dirty;
        end
    end

    always_comb begin
        cpu_snoop_req       = host_snoop_req;
        cpu_snoop_req.valid = host_snoop_req.valid && !cpu_snp_done_q;

        l2_snoop_req        = host_snoop_req;
        l2_snoop_req.valid  = host_snoop_req.valid &&  cpu_snp_done_q;

        snoop_rsp_all       = SNOOP_RSP_IDLE;
        if (cpu_snp_done_q && l2_snoop_rsp.ready &&
            (!l2_snoop_rsp.hit_dirty || l2_snoop_rsp.wb_done)) begin
            snoop_rsp_all.ready     = 1'b1;
            snoop_rsp_all.hit_dirty = cpu_snp_dirty_q | l2_snoop_rsp.hit_dirty;
            snoop_rsp_all.wb_done   = cpu_snp_dirty_q | l2_snoop_rsp.wb_done;
        end
    end

    chipset_430tx_piix4 #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_chipset (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (dev_rst_chip_q),
        .por_rst       (por_rst),
        .fdd0_present  (fdd0_present_q),
        .cfg_cpu_freq  (cfg_cpu_freq_q),
        .cfg_id_440fx  (cfg_id_440fx_q),
        .cfg_ram_sz    (cfg_ram_sz_q),
        .cfg_sharefs_en(cfg_sharefs_en_q),
        .hps_rtc       (hps_rtc),
        .bios_ioctl    (rom_ioctl_eff),
        .bios_wait     (bios_wait),
        .ide_blk_i     (ide_blk_i),
        .ide_blk_o     (ide_blk_o),
        .host_req      (l2_host_req),
        .host_rsp      (l2_host_rsp),
        .snoop_req     (host_snoop_req),
        .snoop_rsp     (snoop_rsp_all),
        .sideband      (cpu_sideband),
        .pci_m2t       (pci_m2t),
        .pci_t2m       (pci_t2m_merged),
        .pci_bm_req    (pci_bm_req),
        .pci_bm_rsp    (pci_bm_rsp),
        .pirq_n        (pirq_n),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp_merged),
        .ddr3_req      (ddr3_req_chipset),
        .ddr3_rsp      (ddr3_rsp_chipset),
        .kbc_a20_gate  (kbc_a20_gate),
        .kbc_a20_we    (kbc_a20_we),
        .kbc_rc_pulse  (kbc_rc_pulse),
        .pc_spkr_out   (pc_spkr_out),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post),
        .et6k_fast_cfg (et6k_fast_cfg),
        .vram_fast_req (vram_fast_req),
        .vram_fast_rsp (vram_fast_rsp),
        .nic_ddr_req   (DIRECT_L2_DDR3 ? ddr3_req_nic : DDR3_REQ_IDLE),
        .nic_ddr_rsp   (ddr3_rsp_nic_chip),
        .cdda_out      (cdda_stream),
        .cdda_need_data(cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty)
    );

    superio_w83977tf #(
        .USE_MLAB (DOS_ULTIMATE)
    ) u_superio (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .cfg_cpu_freq  (cfg_cpu_freq_q),
        .cfg_pci_div3  (cfg_pci_div3_q),
        .rst           (sub_rst_other_q),
        .por_rst       (por_rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp_sio),
        .fdd_blk_i     (fdd_blk_i),
        .fdd_blk_o     (fdd_blk_o),
        .awe_mfben      (awe_mfben),
        .mpu_io_en      (mpu_io_en),
        .mpu_io_base    (mpu_io_base),
        .game_io_en     (game_io_en),
        .game_io_base   (game_io_base),
        .sb_claims_irq9 (sb_claims_irq9),
        .ps2_key        (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_speed    (uart_speed_q),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd),
        .uart_cts      (uart_cts),
        .uart_dsr      (uart_dsr),
        .uart_rts      (uart_rts),
        .uart_dtr      (uart_dtr),
        .midi_rxd      (midi_rxd),
        .midi_txd      (midi_txd),
        .joy0          (joy0),
        .joy1          (joy1),
        .joy_a0        (joy_a0),
        .joy_a1        (joy_a1),
        .aux_pcm_l     (aux_pcm_l),
        .aux_pcm_r     (aux_pcm_r),
        .a20_state_i   (cpu_sideband.a20m_n),
        .kbc_a20_gate  (kbc_a20_gate),
        .kbc_a20_we    (kbc_a20_we),
        .kbc_rc_pulse  (kbc_rc_pulse)
    );

    logic       vbe_wait_mga, mga_inta_n_raw;
    pci_t2m_t   pci_t2m_mga_raw;
    isa_rsp_t   isa_rsp_vga_mga;
    ddr3_req_t  ddr3_req_scan_mga, ddr3_req_draw_mga;
    logic       ce_pixel_mga, vga_hs_mga, vga_vs_mga, vga_de_mga;
    logic [7:0] vga_r_mga, vga_g_mga, vga_b_mga;

    // Unwrapped u_matrox preserves exact QSF & sim hierarchy paths under ENABLE_ET6000=0;
    // when ENABLE_ET6000=1, constant-0 clocks & disconnected outputs sweep 100% of MGA logic/M10Ks.
    mga2064w_top u_matrox (
        .clk_cpu          (!ENABLE_ET6000 ? clk_cpu            : 1'b0),
        .pci_ce           (!ENABLE_ET6000 ? pci_ce             : 1'b0),
        .clk_vga          (!ENABLE_ET6000 ? clk_vga            : 1'b0),
        .rst              (!ENABLE_ET6000 ? sub_rst_other_q    : 1'b1),
        .cfg_vga_a0000_wc (!ENABLE_ET6000 ? cfg_vga_a0000_wc_q : 1'b0),
        .vbe_ioctl        (!ENABLE_ET6000 ? rom_ioctl          : '0),
        .vbe_wait         (vbe_wait_mga),
        .pci_m2t          (!ENABLE_ET6000 ? pci_m2t            : PCI_M2T_IDLE),
        .pci_t2m          (pci_t2m_mga_raw),
        .inta_n           (mga_inta_n_raw),
        .isa_req          (!ENABLE_ET6000 ? isa_req            : ISA_REQ_IDLE),
        .isa_rsp          (isa_rsp_vga_mga),
        .ddr3_scan_req    (ddr3_req_scan_mga),
        .ddr3_scan_rsp    (!ENABLE_ET6000 ? ddr3_rsp_scan      : DDR3_RSP_IDLE),
        .ddr3_draw_req    (ddr3_req_draw_mga),
        .ddr3_draw_rsp    (!ENABLE_ET6000 ? ddr3_rsp_draw      : DDR3_RSP_IDLE),
        .ce_pixel         (ce_pixel_mga),
        .vga_r            (vga_r_mga),
        .vga_g            (vga_g_mga),
        .vga_b            (vga_b_mga),
        .vga_hs           (vga_hs_mga),
        .vga_vs           (vga_vs_mga),
        .vga_de           (vga_de_mga)
    );

    // Tseng ET6000 PCI/ISA + 64-bit host fastpath + 120 MHz 12-M10K MDRAM GPIO SDRAM engine
    logic           vbe_wait_et6k, et6k_inta_n;
    pci_t2m_t       pci_t2m_et6k;
    isa_rsp_t       isa_rsp_vga_et6k;
    et6k_fast_cfg_t et6k_fast_cfg_raw;
    vram_fast_rsp_t vram_fast_rsp_raw;
    logic           ce_pixel_et6k, vga_hs_et6k, vga_vs_et6k, vga_de_et6k;
    logic [7:0]     vga_r_et6k, vga_g_et6k, vga_b_et6k;

    logic           et6k_sdram_cke, et6k_sdram_dq_oe, et6k_sdram_dqml, et6k_sdram_dqmh;
    logic           et6k_sdram_ncs, et6k_sdram_ncas, et6k_sdram_nras, et6k_sdram_nwe;
    logic [12:0]    et6k_sdram_a;
    logic [1:0]     et6k_sdram_ba;
    logic [15:0]    et6k_sdram_dq_o;

    logic           aud_sdram_cke, aud_sdram_dq_oe, aud_sdram_dqml, aud_sdram_dqmh;
    logic           aud_sdram_ncs, aud_sdram_ncas, aud_sdram_nras, aud_sdram_nwe;
    logic [12:0]    aud_sdram_a;
    logic [1:0]     aud_sdram_ba;
    logic [15:0]    aud_sdram_dq_o;

    generate
        if (ENABLE_ET6000) begin : gen_et6000
            logic         et6k_mdram_init_done;
            logic         et6k_host_valid, et6k_host_we, et6k_host_bypass_wc;
            logic [22:3]  et6k_host_qw_addr;
            logic [63:0]  et6k_host_wdata, et6k_host_rdata;
            logic [7:0]   et6k_host_be;
            logic         et6k_host_ready, et6k_host_rvalid;
            logic         et6k_wc_flush_req, et6k_wc_busy;

            logic         et6k_acl_valid, et6k_acl_we, et6k_acl_ready, et6k_acl_rvalid;
            logic [21:3]  et6k_acl_qw_addr;
            logic [63:0]  et6k_acl_wdata, et6k_acl_rdata;
            logic [7:0]   et6k_acl_be;

            logic         et6k_scan_valid, et6k_scan_is_spr, et6k_scan_ready;
            logic [18:0]  et6k_scan_qw_addr;
            logic [3:0]   et6k_scan_len_qw;
            logic         et6k_scan_rst_vram;
            logic [8:0]   et6k_scan_used_vram;

            logic         et6k_fifo_rd_en, et6k_fifo_rst_vga, et6k_fifo_not_empty;
            logic [63:0]  et6k_fifo_rdata;
            logic [127:0] et6k_spr_line_data;

            et6000_top u_et6000 (
                .clk_cpu             (clk_cpu),
                .pci_ce              (pci_ce),
                .clk_vram            (clk_sdram),
                .clk_vga             (clk_vga),
                .rst                 (sub_rst_other_q),
                .por_rst             (rst | por_rst),
                .cfg_vga_a0000_wc    (cfg_vga_a0000_wc_q),
                .vbe_ioctl           (ROM_IOCTL_IDLE),
                .vbe_wait            (vbe_wait_et6k),
                .bios_ready          (et6k_bios_ready),
                .et6k_fast_cfg       (et6k_fast_cfg_raw),
                .vram_fast_req       (vram_fast_req),
                .vram_fast_rsp       (vram_fast_rsp_raw),
                .pci_m2t             (pci_m2t),
                .pci_t2m             (pci_t2m_et6k),
                .inta_n              (et6k_inta_n),
                .isa_req             (isa_req),
                .isa_rsp             (isa_rsp_vga_et6k),
                .mdram_init_done     (et6k_mdram_init_done),
                .host_mem_valid      (et6k_host_valid),
                .host_mem_we         (et6k_host_we),
                .host_mem_bypass_wc  (et6k_host_bypass_wc),
                .host_mem_qw_addr    (et6k_host_qw_addr),
                .host_mem_wdata      (et6k_host_wdata),
                .host_mem_be         (et6k_host_be),
                .host_mem_ready      (et6k_host_ready),
                .host_mem_rvalid     (et6k_host_rvalid),
                .host_mem_rdata      (et6k_host_rdata),
                .wc_flush_req        (et6k_wc_flush_req),
                .wc_busy             (et6k_wc_busy),
                .acl_mem_valid       (et6k_acl_valid),
                .acl_mem_we          (et6k_acl_we),
                .acl_mem_qw_addr     (et6k_acl_qw_addr),
                .acl_mem_wdata       (et6k_acl_wdata),
                .acl_mem_be          (et6k_acl_be),
                .acl_mem_ready       (et6k_acl_ready),
                .acl_mem_rvalid      (et6k_acl_rvalid),
                .acl_mem_rdata       (et6k_acl_rdata),
                .scan_req_valid      (et6k_scan_valid),
                .scan_req_is_spr     (et6k_scan_is_spr),
                .scan_req_qw_addr    (et6k_scan_qw_addr),
                .scan_req_len_qw     (et6k_scan_len_qw),
                .scan_req_ready      (et6k_scan_ready),
                .scan_fifo_rst_vram  (et6k_scan_rst_vram),
                .scan_fifo_used_vram (et6k_scan_used_vram),
                .scan_fifo_rd_en     (et6k_fifo_rd_en),
                .scan_fifo_rst_vga   (et6k_fifo_rst_vga),
                .scan_fifo_rdata     (et6k_fifo_rdata),
                .scan_fifo_not_empty (et6k_fifo_not_empty),
                .spr_line_data       (et6k_spr_line_data),
                .ce_pixel            (ce_pixel_et6k),
                .vga_r               (vga_r_et6k),
                .vga_g               (vga_g_et6k),
                .vga_b               (vga_b_et6k),
                .vga_hs              (vga_hs_et6k),
                .vga_vs              (vga_vs_et6k),
                .vga_de              (vga_de_et6k)
            );

            et6000_mdram_ctrl #(
                .REF_PERIOD_CLKS     (840)
            ) u_et6000_mdram (
                .clk_cpu             (clk_cpu),
                .clk_vram            (clk_sdram),
                .clk_vram_cap        (clk_sdram_cap),
                .clk_vga             (clk_vga),
                .rst                 (rst),
                .init_done           (et6k_mdram_init_done),
                .host_mem_valid      (et6k_host_valid),
                .host_mem_we         (et6k_host_we),
                .host_mem_bypass_wc  (et6k_host_bypass_wc),
                .host_mem_qw_addr    (et6k_host_qw_addr),
                .host_mem_wdata      (et6k_host_wdata),
                .host_mem_be         (et6k_host_be),
                .wc_flush_req        (et6k_wc_flush_req),
                .host_mem_ready      (et6k_host_ready),
                .host_mem_rvalid     (et6k_host_rvalid),
                .host_mem_rdata      (et6k_host_rdata),
                .wc_busy             (et6k_wc_busy),
                .acl_mem_valid       (et6k_acl_valid),
                .acl_mem_we          (et6k_acl_we),
                .acl_mem_qw_addr     (et6k_acl_qw_addr),
                .acl_mem_wdata       (et6k_acl_wdata),
                .acl_mem_be          (et6k_acl_be),
                .acl_mem_ready       (et6k_acl_ready),
                .acl_mem_rvalid      (et6k_acl_rvalid),
                .acl_mem_rdata       (et6k_acl_rdata),
                .scan_req_valid      (et6k_scan_valid),
                .scan_req_is_spr     (et6k_scan_is_spr),
                .scan_req_qw_addr    (et6k_scan_qw_addr),
                .scan_req_len_qw     (et6k_scan_len_qw),
                .scan_fifo_rst_vram  (et6k_scan_rst_vram),
                .scan_req_ready      (et6k_scan_ready),
                .scan_fifo_used_vram (et6k_scan_used_vram),
                .scan_fifo_rd_en     (et6k_fifo_rd_en),
                .scan_fifo_rst_vga   (et6k_fifo_rst_vga),
                .scan_fifo_rdata     (et6k_fifo_rdata),
                .scan_fifo_not_empty (et6k_fifo_not_empty),
                .spr_line_data       (et6k_spr_line_data),
                .sdram_cke           (et6k_sdram_cke),
                .sdram_a             (et6k_sdram_a),
                .sdram_ba            (et6k_sdram_ba),
                .sdram_dq_o          (et6k_sdram_dq_o),
                .sdram_dq_oe         (et6k_sdram_dq_oe),
                .sdram_dq_i          (sdram_dq_i),
                .sdram_dqml          (et6k_sdram_dqml),
                .sdram_dqmh          (et6k_sdram_dqmh),
                .sdram_ncs           (et6k_sdram_ncs),
                .sdram_ncas          (et6k_sdram_ncas),
                .sdram_nras          (et6k_sdram_nras),
                .sdram_nwe           (et6k_sdram_nwe)
            );
        end else begin : gen_no_et6000
            assign vbe_wait_et6k     = 1'b0;
            assign et6k_bios_ready   = 1'b1;
            assign et6k_fast_cfg_raw = ET6K_FAST_CFG_IDLE;
            assign vram_fast_rsp_raw = VRAM_FAST_RSP_IDLE;
            assign pci_t2m_et6k      = PCI_T2M_IDLE;
            assign et6k_inta_n       = 1'b1;
            assign isa_rsp_vga_et6k  = isa_rsp_idle();
            assign ce_pixel_et6k     = 1'b0;
            assign vga_r_et6k        = 8'd0;
            assign vga_g_et6k        = 8'd0;
            assign vga_b_et6k        = 8'd0;
            assign vga_hs_et6k       = 1'b0;
            assign vga_vs_et6k       = 1'b0;
            assign vga_de_et6k       = 1'b0;
            assign et6k_sdram_cke    = 1'b0;
            assign et6k_sdram_a      = 13'd0;
            assign et6k_sdram_ba     = 2'd0;
            assign et6k_sdram_dq_o   = 16'd0;
            assign et6k_sdram_dq_oe  = 1'b0;
            assign et6k_sdram_dqml   = 1'b1;
            assign et6k_sdram_dqmh   = 1'b1;
            assign et6k_sdram_ncs    = 1'b1;
            assign et6k_sdram_ncas   = 1'b1;
            assign et6k_sdram_nras   = 1'b1;
            assign et6k_sdram_nwe    = 1'b1;
        end
    endgenerate

    assign vbe_wait      = ENABLE_ET6000 ? vbe_wait_et6k     : vbe_wait_mga;
    assign pci_t2m_mga   = ENABLE_ET6000 ? pci_t2m_et6k      : pci_t2m_mga_raw;
    assign mga_inta_n    = ENABLE_ET6000 ? et6k_inta_n       : mga_inta_n_raw;
    assign isa_rsp_vga   = ENABLE_ET6000 ? isa_rsp_vga_et6k  : isa_rsp_vga_mga;
    assign ddr3_req_scan = ENABLE_ET6000 ? DDR3_REQ_IDLE     : ddr3_req_scan_mga;
    assign ddr3_req_draw = ENABLE_ET6000 ? DDR3_REQ_IDLE     : ddr3_req_draw_mga;
    assign ce_pixel      = ENABLE_ET6000 ? ce_pixel_et6k     : ce_pixel_mga;
    assign vga_r         = ENABLE_ET6000 ? vga_r_et6k        : vga_r_mga;
    assign vga_g         = ENABLE_ET6000 ? vga_g_et6k        : vga_g_mga;
    assign vga_b         = ENABLE_ET6000 ? vga_b_et6k        : vga_b_mga;
    assign vga_hs        = ENABLE_ET6000 ? vga_hs_et6k       : vga_hs_mga;
    assign vga_vs        = ENABLE_ET6000 ? vga_vs_et6k       : vga_vs_mga;
    assign vga_de        = ENABLE_ET6000 ? vga_de_et6k       : vga_de_mga;
    assign et6k_fast_cfg = ENABLE_ET6000 ? et6k_fast_cfg_raw : ET6K_FAST_CFG_IDLE;
    assign vram_fast_rsp = ENABLE_ET6000 ? vram_fast_rsp_raw : VRAM_FAST_RSP_IDLE;

    audio_subsys #(
        .ENABLE_AWE32 (ENABLE_AWE32),
        .ENABLE_GUS   (ENABLE_GUS),
        .USE_MLAB     (DOS_ULTIMATE)
    ) u_audio (
        .clk_cpu     (clk_cpu),
        .pci_ce      (pci_ce),
        .clk_aud     (clk_aud),
        .clk_sdram   (!ENABLE_ET6000 ? clk_sdram : 1'b0),
        .rst         (rst),
        .soft_rst    (sub_rst_aud_q),
        .aud_mode    (aud_mode_q),
        .isa_req     (isa_req),
        .isa_rsp     (isa_rsp_aud),
        .ioctl_rom   (aud_ioctl_eff),
        .ioctl_wait  (aud_wait),
        .awe_mfben      (awe_mfben),
        .mpu_io_en      (mpu_io_en),
        .mpu_io_base    (mpu_io_base),
        .game_io_en     (game_io_en),
        .game_io_base   (game_io_base),
        .sb_claims_irq9 (sb_claims_irq9),
        .cdda_in        (cdda_stream),
        .cdda_need_data (cdda_need_data),
        .cdda_fifo_empty(cdda_fifo_empty),
        .pcm_out        (pcm_out),
        .sdram_cke   (aud_sdram_cke),
        .sdram_a     (aud_sdram_a),
        .sdram_ba    (aud_sdram_ba),
        .sdram_dq_o  (aud_sdram_dq_o),
        .sdram_dq_oe (aud_sdram_dq_oe),
        .sdram_dq_i  (!ENABLE_ET6000 ? sdram_dq_i : 16'd0),
        .sdram_dqml  (aud_sdram_dqml),
        .sdram_dqmh  (aud_sdram_dqmh),
        .sdram_ncs   (aud_sdram_ncs),
        .sdram_ncas  (aud_sdram_ncas),
        .sdram_nras  (aud_sdram_nras),
        .sdram_nwe   (aud_sdram_nwe)
    );

    assign sdram_cke   = ENABLE_ET6000 ? et6k_sdram_cke   : aud_sdram_cke;
    assign sdram_a     = ENABLE_ET6000 ? et6k_sdram_a     : aud_sdram_a;
    assign sdram_ba    = ENABLE_ET6000 ? et6k_sdram_ba    : aud_sdram_ba;
    assign sdram_dq_o  = ENABLE_ET6000 ? et6k_sdram_dq_o  : aud_sdram_dq_o;
    assign sdram_dq_oe = ENABLE_ET6000 ? et6k_sdram_dq_oe : aud_sdram_dq_oe;
    assign sdram_dqml  = ENABLE_ET6000 ? et6k_sdram_dqml  : aud_sdram_dqml;
    assign sdram_dqmh  = ENABLE_ET6000 ? et6k_sdram_dqmh  : aud_sdram_dqmh;
    assign sdram_ncs   = ENABLE_ET6000 ? et6k_sdram_ncs   : aud_sdram_ncs;
    assign sdram_ncas  = ENABLE_ET6000 ? et6k_sdram_ncas  : aud_sdram_ncas;
    assign sdram_nras  = ENABLE_ET6000 ? et6k_sdram_nras  : aud_sdram_nras;
    assign sdram_nwe   = ENABLE_ET6000 ? et6k_sdram_nwe   : aud_sdram_nwe;

    pci_t2m_t  pci_t2m_nic_raw;
    isa_rsp_t  isa_rsp_nic_raw;
    logic      nic_intb_n_raw;
    ddr3_req_t ddr3_req_nic_raw;

    rtl8029_pci u_rtl8029 (
        .clk_cpu      (ENABLE_NIC ? clk_cpu         : 1'b0),
        .pci_ce       (ENABLE_NIC ? pci_ce          : 1'b0),
        .rst          (ENABLE_NIC ? sub_rst_other_q : 1'b1),
        .cfg_isa_ne2k (ENABLE_NIC ? cfg_isa_ne2k_q  : 2'd0),
        .pci_m2t      (ENABLE_NIC ? pci_m2t         : PCI_M2T_IDLE),
        .pci_t2m      (pci_t2m_nic_raw),
        .intb_n       (nic_intb_n_raw),
        .isa_req      (ENABLE_NIC ? isa_req         : ISA_REQ_IDLE),
        .isa_rsp      (isa_rsp_nic_raw),
        .ddr3_req     (ddr3_req_nic_raw),
        .ddr3_rsp     (ENABLE_NIC ? ddr3_rsp_nic    : DDR3_RSP_IDLE)
    );

    assign pci_t2m_nic  = ENABLE_NIC ? pci_t2m_nic_raw  : PCI_T2M_IDLE;
    assign isa_rsp_nic  = ENABLE_NIC ? isa_rsp_nic_raw  : isa_rsp_idle();
    assign nic_intb_n   = ENABLE_NIC ? nic_intb_n_raw   : 1'b1;
    assign ddr3_req_nic = ENABLE_NIC ? ddr3_req_nic_raw : DDR3_REQ_IDLE;

    // Zero-arbiter direct L2 + BIOS flash -> DDRAM_* path when DIRECT_L2_DDR3=1 (-2 clk_cpu L2 miss latency)
    ddr3_burst_arb u_ddr3_arb (
        .clk_cpu     (!DIRECT_L2_DDR3 ? clk_cpu          : 1'b0),
        .rst         (!DIRECT_L2_DDR3 ? rst              : 1'b1),
        .soft_rst    (!DIRECT_L2_DDR3 ? sub_rst_arb_q    : 1'b1),
        .req_scan    (!DIRECT_L2_DDR3 ? ddr3_req_scan    : DDR3_REQ_IDLE),
        .rsp_scan    (ddr3_rsp_scan_arb),
        .req_chipset (!DIRECT_L2_DDR3 ? ddr3_req_chipset : DDR3_REQ_IDLE),
        .rsp_chipset (ddr3_rsp_chipset_arb),
        .req_draw    (!DIRECT_L2_DDR3 ? ddr3_req_draw    : DDR3_REQ_IDLE),
        .rsp_draw    (ddr3_rsp_draw_arb),
        .req_nic     (!DIRECT_L2_DDR3 ? ddr3_req_nic     : DDR3_REQ_IDLE),
        .rsp_nic     (ddr3_rsp_nic_arb),
        .ddr3_req    (ddr3_req_arb),
        .ddr3_rsp    (!DIRECT_L2_DDR3 ? ddr3_rsp         : DDR3_RSP_IDLE)
    );

    assign ddr3_req         = DIRECT_L2_DDR3 ? ddr3_req_chipset : ddr3_req_arb;
    assign ddr3_rsp_chipset = DIRECT_L2_DDR3 ? ddr3_rsp         : ddr3_rsp_chipset_arb;
    assign ddr3_rsp_scan    = DIRECT_L2_DDR3 ? DDR3_RSP_IDLE    : ddr3_rsp_scan_arb;
    assign ddr3_rsp_draw    = DIRECT_L2_DDR3 ? DDR3_RSP_IDLE     : ddr3_rsp_draw_arb;
    assign ddr3_rsp_nic     = DIRECT_L2_DDR3 ? ddr3_rsp_nic_chip : ddr3_rsp_nic_arb;

endmodule
