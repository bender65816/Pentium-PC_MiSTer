// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Top-level Pentium-PC SoC interconnect (Phase 0 compilable skeleton).

module pentium_pc_top
    import ddr3_map_pkg::*, p55c_fpu_mmx_pkg::*, host_bus_pkg::*, pci_pkg::*, isa_pkg::*, aud_sdram_pkg::*;
#(
    parameter int L2_SIZE_KB = 256
) (
    input  logic             clk_cpu,
    input  logic             clk_aud,
    input  logic             clk_sdram,
    input  logic             clk_vga,
    input  logic             rst,
    input  logic             cfg_pci_div3,
    input  logic             cfg_id_440fx,
    input  logic [2:0]       cfg_ram_sz,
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

    logic [1:0] pci_div_q;
    logic       pci_ce;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            pci_div_q <= 2'd0;
        end else if (pci_div_q == (cfg_pci_div3 ? 2'd2 : 2'd1)) begin
            pci_div_q <= 2'd0;
        end else begin
            pci_div_q <= pci_div_q + 2'd1;
        end
    end

    assign pci_ce = (pci_div_q == 2'd0);

    host_req_t     cpu_l2_req, l2_host_req;
    host_rsp_t     cpu_l2_rsp, l2_host_rsp;
    snoop_req_t    host_snoop_req;
    snoop_rsp_t    l2_snoop_rsp, cpu_snoop_rsp, snoop_rsp_all;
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
    isa_rsp_t      isa_rsp_sio, isa_rsp_vga, isa_rsp_aud, isa_rsp_merged;
    logic          awe_mfben;
    logic          bios_wait, vbe_wait, aud_wait;

    ddr3_req_t     ddr3_req_scan, ddr3_req_chipset, ddr3_req_draw, ddr3_req_nic;
    ddr3_rsp_t     ddr3_rsp_scan, ddr3_rsp_chipset, ddr3_rsp_draw, ddr3_rsp_nic;

    logic [31:0]   dbg_eip;

    p55c_core u_p55c_core (
        .clk_cpu   (clk_cpu),
        .rst       (rst),
        .host_req  (cpu_l2_req),
        .host_rsp  (cpu_l2_rsp),
        .snoop_req (host_snoop_req),
        .snoop_rsp (cpu_snoop_rsp),
        .sideband  (cpu_sideband),
        .fpu_cmd   (fpu_cmd),
        .fpu_rsp   (fpu_rsp),
        .dbg_eip   (dbg_eip)
    );

    p55c_fpu_mmx u_p55c_fpu_mmx (
        .clk_cpu (clk_cpu),
        .rst     (rst),
        .cmd     (fpu_cmd),
        .rsp     (fpu_rsp)
    );

    l2_cache #(
        .L2_SIZE_KB (L2_SIZE_KB)
    ) u_l2_cache (
        .clk_cpu   (clk_cpu),
        .rst       (rst),
        .cpu_req   (cpu_l2_req),
        .cpu_rsp   (cpu_l2_rsp),
        .mem_req   (l2_host_req),
        .mem_rsp   (l2_host_rsp),
        .snoop_req (host_snoop_req),
        .snoop_rsp (l2_snoop_rsp)
    );

    assign pirq_n         = {2'b11, nic_intb_n, mga_inta_n};
    assign pci_t2m_merged = pci_t2m_merge(pci_t2m_mga, pci_t2m_nic);
    assign isa_rsp_merged = isa_rsp_merge(isa_rsp_merge(isa_rsp_sio, isa_rsp_vga), isa_rsp_aud);
    assign pci_bm_req     = PCI_BM_REQ_IDLE;
    assign ioctl_wait     = bios_wait | vbe_wait | aud_wait;

    always_comb begin
        snoop_rsp_all.ready     = l2_snoop_rsp.ready & cpu_snoop_rsp.ready;
        snoop_rsp_all.hit_dirty = l2_snoop_rsp.hit_dirty | cpu_snoop_rsp.hit_dirty;
        snoop_rsp_all.wb_done   = l2_snoop_rsp.wb_done | cpu_snoop_rsp.wb_done;
    end

    chipset_430tx_piix4 u_chipset (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (rst),
        .cfg_id_440fx  (cfg_id_440fx),
        .cfg_ram_sz    (cfg_ram_sz),
        .hps_rtc       (hps_rtc),
        .bios_ioctl    (rom_ioctl),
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
        .pc_spkr_out   (pc_spkr_out),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post)
    );

    superio_w83977tf u_superio (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp_sio),
        .fdd_blk_i     (fdd_blk_i),
        .fdd_blk_o     (fdd_blk_o),
        .awe_mfben     (awe_mfben),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_speed    (uart_speed),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd),
        .uart_cts      (uart_cts),
        .uart_dsr      (uart_dsr),
        .uart_rts      (uart_rts),
        .uart_dtr      (uart_dtr),
        .midi_txd      (midi_txd),
        .joy0          (joy0),
        .joy1          (joy1),
        .joy_a0        (joy_a0),
        .joy_a1        (joy_a1),
        .aux_pcm_l     (aux_pcm_l),
        .aux_pcm_r     (aux_pcm_r)
    );

    mga2064w_top u_matrox (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .clk_vga       (clk_vga),
        .rst           (rst),
        .vbe_ioctl     (rom_ioctl),
        .vbe_wait      (vbe_wait),
        .pci_m2t       (pci_m2t),
        .pci_t2m       (pci_t2m_mga),
        .inta_n        (mga_inta_n),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp_vga),
        .ddr3_scan_req (ddr3_req_scan),
        .ddr3_scan_rsp (ddr3_rsp_scan),
        .ddr3_draw_req (ddr3_req_draw),
        .ddr3_draw_rsp (ddr3_rsp_draw),
        .ce_pixel      (ce_pixel),
        .vga_r         (vga_r),
        .vga_g         (vga_g),
        .vga_b         (vga_b),
        .vga_hs        (vga_hs),
        .vga_vs        (vga_vs),
        .vga_de        (vga_de)
    );

    audio_subsys u_audio (
        .clk_cpu     (clk_cpu),
        .pci_ce      (pci_ce),
        .clk_aud     (clk_aud),
        .clk_sdram   (clk_sdram),
        .rst         (rst),
        .aud_mode    (aud_mode),
        .isa_req     (isa_req),
        .isa_rsp     (isa_rsp_aud),
        .ioctl_rom   (ioctl_rom),
        .ioctl_wait  (aud_wait),
        .awe_mfben   (awe_mfben),
        .pcm_out     (pcm_out),
        .sdram_cke   (sdram_cke),
        .sdram_a     (sdram_a),
        .sdram_ba    (sdram_ba),
        .sdram_dq_o  (sdram_dq_o),
        .sdram_dq_oe (sdram_dq_oe),
        .sdram_dq_i  (sdram_dq_i),
        .sdram_dqml  (sdram_dqml),
        .sdram_dqmh  (sdram_dqmh),
        .sdram_ncs   (sdram_ncs),
        .sdram_ncas  (sdram_ncas),
        .sdram_nras  (sdram_nras),
        .sdram_nwe   (sdram_nwe)
    );

    rtl8029_pci u_rtl8029 (
        .clk_cpu  (clk_cpu),
        .pci_ce   (pci_ce),
        .rst      (rst),
        .pci_m2t  (pci_m2t),
        .pci_t2m  (pci_t2m_nic),
        .intb_n   (nic_intb_n),
        .ddr3_req (ddr3_req_nic),
        .ddr3_rsp (ddr3_rsp_nic)
    );

    // Phase 0 placeholder 4-port DDR3 mux (replaced by burst-locked arbiter in Track P2B)
    always_comb begin
        ddr3_rsp_scan    = DDR3_RSP_IDLE;
        ddr3_rsp_chipset = DDR3_RSP_IDLE;
        ddr3_rsp_draw    = DDR3_RSP_IDLE;
        ddr3_rsp_nic     = DDR3_RSP_IDLE;
        if (ddr3_req_scan.valid) begin
            ddr3_req      = ddr3_req_scan;
            ddr3_rsp_scan = ddr3_rsp;
        end else if (ddr3_req_chipset.valid) begin
            ddr3_req         = ddr3_req_chipset;
            ddr3_rsp_chipset = ddr3_rsp;
        end else if (ddr3_req_draw.valid) begin
            ddr3_req      = ddr3_req_draw;
            ddr3_rsp_draw = ddr3_rsp;
        end else begin
            ddr3_req     = ddr3_req_nic;
            ddr3_rsp_nic = ddr3_rsp;
        end
    end

endmodule
