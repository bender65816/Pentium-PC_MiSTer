// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Top-level Pentium-PC SoC interconnect (Phase 0 compilable skeleton).

module pentium_pc_top
    import ddr3_map_pkg::*, p55c_fpu_mmx_pkg::*, host_bus_pkg::*, pci_pkg::*, isa_pkg::*, aud_sdram_pkg::*;
#(
    parameter int L2_SIZE_KB = 256
) (
    input  logic           clk_cpu,
    input  logic           clk_aud,
    input  logic           clk_sdram,
    input  logic           clk_vga,
    input  logic           rst,
    input  logic           cfg_pci_div3,
    input  logic           cfg_id_440fx,
    input  aud_mode_e      aud_mode,

    // HPS DDR3 64-bit Avalon-MM port (clk_cpu domain)
    output ddr3_req_t      ddr3_req,
    input  ddr3_rsp_t      ddr3_rsp,

    // User I/O, PS/2, UART & Wave ROM download
    input  logic [10:0]    ps2_key,
    input  logic [24:0]    ps2_mouse,
    input  logic [15:0]    ps2_mouse_ext,
    input  logic           uart_rxd,
    output logic           uart_txd,
    input  aud_ioctl_rom_t ioctl_rom,
    output logic           ioctl_wait,

    // Video scanout (clk_vga domain)
    output logic           ce_pixel,
    output logic [7:0]     vga_r,
    output logic [7:0]     vga_g,
    output logic [7:0]     vga_b,
    output logic           vga_hs,
    output logic           vga_vs,
    output logic           vga_de,

    // Audio PCM output (clk_aud domain)
    output aud_pcm_t       pcm_out,

    // External 128 MB GPIO SDRAM interface (clk_sdram domain)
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
    output logic           sdram_nwe,

    output logic [7:0]     port80_post
);

    // Synchronous pci_ce divider: 2:1 (40 MHz @ 80 MHz) or 3:1 (30/33 MHz @ 90/99 MHz)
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

    // Inter-track buses
    host_req_t     cpu_l2_req, l2_host_req;
    host_rsp_t     cpu_l2_rsp, l2_host_rsp;
    snoop_req_t    host_snoop_req;
    snoop_rsp_t    l2_snoop_rsp, cpu_snoop_rsp;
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

    ddr3_req_t     ddr3_req_chipset, ddr3_req_mga, ddr3_req_nic;
    ddr3_rsp_t     ddr3_rsp_chipset, ddr3_rsp_mga, ddr3_rsp_nic;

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

    snoop_rsp_t snoop_rsp_all;
    always_comb begin
        snoop_rsp_all.ready     = l2_snoop_rsp.ready & cpu_snoop_rsp.ready;
        snoop_rsp_all.hit_dirty = l2_snoop_rsp.hit_dirty | cpu_snoop_rsp.hit_dirty;
        snoop_rsp_all.wb_done   = l2_snoop_rsp.wb_done | cpu_snoop_rsp.wb_done;
    end

    chipset_430tx_piix4 u_chipset (
        .clk_cpu      (clk_cpu),
        .pci_ce       (pci_ce),
        .rst          (rst),
        .cfg_id_440fx (cfg_id_440fx),
        .host_req     (l2_host_req),
        .host_rsp     (l2_host_rsp),
        .snoop_req    (host_snoop_req),
        .snoop_rsp    (snoop_rsp_all),
        .sideband     (cpu_sideband),
        .pci_m2t      (pci_m2t),
        .pci_t2m      (pci_t2m_merged),
        .pci_bm_req   (pci_bm_req),
        .pci_bm_rsp   (pci_bm_rsp),
        .pirq_n       (pirq_n),
        .isa_req      (isa_req),
        .isa_rsp      (isa_rsp_merged),
        .ddr3_req     (ddr3_req_chipset),
        .ddr3_rsp     (ddr3_rsp_chipset),
        .port80_post  (port80_post)
    );

    superio_w83977tf u_superio (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp_sio),
        .awe_mfben     (awe_mfben),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd)
    );

    mga2064w_top u_matrox (
        .clk_cpu  (clk_cpu),
        .pci_ce   (pci_ce),
        .clk_vga  (clk_vga),
        .rst      (rst),
        .pci_m2t  (pci_m2t),
        .pci_t2m  (pci_t2m_mga),
        .inta_n   (mga_inta_n),
        .isa_req  (isa_req),
        .isa_rsp  (isa_rsp_vga),
        .ddr3_req (ddr3_req_mga),
        .ddr3_rsp (ddr3_rsp_mga),
        .ce_pixel (ce_pixel),
        .vga_r    (vga_r),
        .vga_g    (vga_g),
        .vga_b    (vga_b),
        .vga_hs   (vga_hs),
        .vga_vs   (vga_vs),
        .vga_de   (vga_de)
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
        .ioctl_wait  (ioctl_wait),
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

    // Phase 0 placeholder DDR3 mux (replaced by 4-port burst arbiter in Track P2B)
    always_comb begin
        ddr3_rsp_mga     = DDR3_RSP_IDLE;
        ddr3_rsp_chipset = DDR3_RSP_IDLE;
        ddr3_rsp_nic     = DDR3_RSP_IDLE;
        if (ddr3_req_mga.valid) begin
            ddr3_req     = ddr3_req_mga;
            ddr3_rsp_mga = ddr3_rsp;
        end else if (ddr3_req_chipset.valid) begin
            ddr3_req         = ddr3_req_chipset;
            ddr3_rsp_chipset = ddr3_rsp;
        end else begin
            ddr3_req     = ddr3_req_nic;
            ddr3_rsp_nic = ddr3_rsp;
        end
    end

endmodule
