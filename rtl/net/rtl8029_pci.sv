// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P2B: Realtek RTL8029AS PCI NE2000 NIC.

module rtl8029_pci
    import pci_pkg::*, ddr3_map_pkg::*;
(
    input  logic      clk_cpu,
    input  logic      pci_ce,
    input  logic      rst,
    input  pci_m2t_t  pci_m2t,
    output pci_t2m_t  pci_t2m,
    output logic      intb_n,
    output ddr3_req_t ddr3_req,
    input  ddr3_rsp_t ddr3_rsp
);

    logic cfg_hit;

    assign cfg_hit = pci_m2t.valid && (pci_m2t.space == PCI_CFG) && (pci_m2t.bdf == PCI_BDF_RTL8029);

    always_comb begin
        pci_t2m = PCI_T2M_IDLE;
        if (cfg_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = 1'b1;
            pci_t2m.rdata  = (pci_m2t.addr[7:2] == 6'd0) ? {PCI_DID_RTL8029, PCI_VID_REALTEK} : 32'h0000_0000;
        end
        intb_n   = 1'b1;
        ddr3_req = DDR3_REQ_IDLE;
    end

endmodule
