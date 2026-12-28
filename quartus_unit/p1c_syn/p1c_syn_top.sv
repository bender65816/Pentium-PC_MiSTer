// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1C (430TX + PIIX4).

module p1c_syn_top #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*;

    localparam int IN_W  = 3 + 1 + 3 + 1 + 65 + $bits(rom_ioctl_t) + 4*$bits(blk_hps_i_t) +
                           $bits(host_req_t) + $bits(snoop_rsp_t) + $bits(pci_t2m_t) +
                           $bits(pci_bm_req_t) + 4 + $bits(isa_rsp_t) + $bits(ddr3_rsp_t) + 3;
    localparam int OUT_W = 1 + 4*$bits(blk_hps_o_t) + $bits(host_rsp_t) + $bits(snoop_req_t) +
                           $bits(cpu_sideband_t) + $bits(pci_m2t_t) + $bits(pci_bm_rsp_t) +
                           $bits(isa_req_t) + $bits(ddr3_req_t) + 2 + 8;

    logic [IN_W-1:0]   in_sr_q;
    logic [2:0]        cfg_cpu_freq;
    logic              cfg_id_440fx;
    logic [2:0]        cfg_ram_sz;
    logic              cfg_sharefs_en;
    logic [64:0]       hps_rtc;
    rom_ioctl_t        bios_ioctl;
    blk_hps_i_t [3:0]  ide_blk_i;
    host_req_t         host_req;
    snoop_rsp_t        snoop_rsp;
    pci_t2m_t          pci_t2m;
    pci_bm_req_t       pci_bm_req;
    logic [3:0]        pirq_n;
    isa_rsp_t          isa_rsp;
    ddr3_rsp_t         ddr3_rsp;
    logic              kbc_a20_gate, kbc_a20_we, kbc_rc_pulse;

    logic              bios_wait;
    blk_hps_o_t [3:0]  ide_blk_o;
    host_rsp_t         host_rsp;
    snoop_req_t        snoop_req;
    cpu_sideband_t     sideband;
    pci_m2t_t          pci_m2t;
    pci_bm_rsp_t       pci_bm_rsp;
    isa_req_t          isa_req;
    ddr3_req_t         ddr3_req;
    logic              pc_spkr_out;
    logic              acpi_soft_off;
    logic [7:0]        port80_post;
    vram_fast_req_t    vram_fast_req_unused;
    ddr3_rsp_t         nic_ddr_rsp_unused;
    cdda_stream_t      cdda_out_unused;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {cfg_cpu_freq, cfg_id_440fx, cfg_ram_sz, cfg_sharefs_en, hps_rtc, bios_ioctl, ide_blk_i,
            host_req, snoop_rsp, pci_t2m, pci_bm_req, pirq_n, isa_rsp, ddr3_rsp,
            kbc_a20_gate, kbc_a20_we, kbc_rc_pulse} = in_sr_q;

    chipset_430tx_piix4 #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_dut (
        .clk_cpu       (clk_cpu),
        .pci_ce        (1'b1),
        .rst           (rst),
        .por_rst       (rst),
        .fdd0_present  (in_sr_q[0]),
        .cfg_cpu_freq  (cfg_cpu_freq),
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
        .kbc_a20_gate  (kbc_a20_gate),
        .kbc_a20_we    (kbc_a20_we),
        .kbc_rc_pulse  (kbc_rc_pulse),
        .pc_spkr_out   (pc_spkr_out),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post),
        .et6k_fast_cfg (ET6K_FAST_CFG_IDLE),
        .vram_fast_req (vram_fast_req_unused),
        .vram_fast_rsp (VRAM_FAST_RSP_IDLE),
        .nic_ddr_req   (DDR3_REQ_IDLE),
        .nic_ddr_rsp   (nic_ddr_rsp_unused),
        .cdda_out      (cdda_out_unused),
        .cdda_need_data(1'b0),
        .cdda_fifo_empty(1'b1)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {bios_wait, ide_blk_o, host_rsp, snoop_req, sideband,
                      pci_m2t, pci_bm_rsp, isa_req, ddr3_req, pc_spkr_out, acpi_soft_off, port80_post};

    always_comb begin
        out_fold = 8'd0;
        for (int i = 0; i < OUT_W; i = i + 1) begin
            out_fold[i & 7] ^= out_bus[i];
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            out_digest <= 8'd0;
        end else begin
            out_digest <= out_fold;
        end
    end

endmodule
