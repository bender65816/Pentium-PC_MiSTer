// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1C: Intel 430TX Northbridge & PIIX4 Southbridge.

module chipset_430tx_piix4
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic             clk_cpu,
    input  logic             pci_ce,
    input  logic             rst,
    input  logic             cfg_id_440fx,
    input  logic [2:0]       cfg_ram_sz,   // 0=256MB, 1=128MB, 2=64MB, 3=32MB, 4=16MB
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
    output logic             pc_spkr_out,
    output logic             acpi_soft_off,
    output logic [7:0]       port80_post
);

    logic [7:0] post_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            post_q <= 8'h00;
        end else if (pci_ce && host_req.valid && host_req.is_io && host_req.we && (host_req.addr[15:0] == 16'h0080)) begin
            post_q <= host_req.wdata[7:0];
        end
    end

    always_comb begin
        bios_wait       = 1'b0;
        ide_blk_o       = '0;

        host_rsp        = host_rsp_idle();
        host_rsp.ready  = ddr3_rsp.ready;
        host_rsp.rvalid = ddr3_rsp.rvalid;
        host_rsp.rdata  = ddr3_rsp.rdata;

        snoop_req       = SNOOP_REQ_IDLE;
        sideband        = cpu_sideband_idle();
        sideband.cpurst = rst;
        sideband.intr   = |isa_rsp.irq | ~(&pirq_n);

        pci_m2t          = PCI_M2T_IDLE;
        pci_bm_rsp       = PCI_BM_RSP_IDLE;
        pci_bm_rsp.ready = 1'b1;

        isa_req          = ISA_REQ_IDLE;

        ddr3_req          = DDR3_REQ_IDLE;
        ddr3_req.valid    = host_req.valid && !host_req.is_io && !host_req.is_special;
        ddr3_req.we       = host_req.we;
        ddr3_req.addr     = DDR3_DRAM_BASE + {4'd0, host_req.addr[27:3]};
        ddr3_req.wdata    = host_req.wdata;
        ddr3_req.be       = host_req.be;
        ddr3_req.burstcnt = host_req.burst4 ? 8'd4 : 8'd1;

        pc_spkr_out       = 1'b0;
        acpi_soft_off     = 1'b0;
        port80_post       = post_q ^ {5'd0, cfg_ram_sz} ^ {7'd0, cfg_id_440fx};
    end

endmodule
