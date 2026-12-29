// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Synchronous pci_ce (40 MHz) PCI 2.1 transaction bus, Bus-Master DMA,
// PIRQ routing, and Bus 0 BDF constants.
// Reference: PCI Local Bus Specification Rev 2.1, Intel 430TX (290559-001),
//            Intel PIIX4 (290562-001), Matrox MGA-2064W (10470-MS-0300),
//            and Realtek RTL8029AS Datasheet.

package pci_pkg;

    typedef enum logic [1:0] {
        PCI_CFG = 2'd0,
        PCI_MEM = 2'd1,
        PCI_IO  = 2'd2
    } pci_space_e;

    // PCI Bus 0 BDF constants: {bus[7:0], dev[4:0], fn[2:0]}
    localparam logic [15:0] PCI_BDF_430TX   = 16'h0000; // 00:00.0
    localparam logic [15:0] PCI_BDF_PIIX4_0 = 16'h0008; // 00:01.0 PCI-ISA
    localparam logic [15:0] PCI_BDF_PIIX4_1 = 16'h0009; // 00:01.1 IDE
    localparam logic [15:0] PCI_BDF_PIIX4_2 = 16'h000A; // 00:01.2 USB
    localparam logic [15:0] PCI_BDF_PIIX4_3 = 16'h000B; // 00:01.3 ACPI/SMBus
    localparam logic [15:0] PCI_BDF_MATROX  = 16'h0048; // 00:09.0 MGA-2064W
    localparam logic [15:0] PCI_BDF_RTL8029 = 16'h0058; // 00:0B.0 RTL8029AS

    // PCI Vendor / Device IDs
    localparam logic [15:0] PCI_VID_INTEL     = 16'h8086;
    localparam logic [15:0] PCI_DID_430TX     = 16'h7100;
    localparam logic [15:0] PCI_DID_440FX     = 16'h1237;
    localparam logic [15:0] PCI_DID_PIIX3_ISA = 16'h7000;
    localparam logic [15:0] PCI_DID_PIIX3_IDE = 16'h7010;
    localparam logic [15:0] PCI_DID_PIIX3_USB = 16'h7020;
    localparam logic [15:0] PCI_DID_PIIX4_ISA = 16'h7110;
    localparam logic [15:0] PCI_DID_PIIX4_IDE = 16'h7111;
    localparam logic [15:0] PCI_DID_PIIX4_USB = 16'h7112;
    localparam logic [15:0] PCI_DID_PIIX4_PM  = 16'h7113;

    localparam logic [15:0] PCI_VID_MATROX    = 16'h102B;
    localparam logic [15:0] PCI_DID_MGA2064W  = 16'h0519;

    localparam logic [15:0] PCI_VID_REALTEK   = 16'h10EC;
    localparam logic [15:0] PCI_DID_RTL8029   = 16'h8029;

    // Master -> Target transaction (430TX host bridge -> PCI devices)
    typedef struct packed {
        logic        valid;
        pci_space_e  space;
        logic        we;
        logic [15:0] bdf;           // Target {bus[7:0], dev[4:0], fn[2:0]} for PCI_CFG
        logic [31:0] addr;          // Config offset [7:0] or 32-bit MEM/IO address
        logic [31:0] wdata;
        logic [3:0]  be;            // Active-high byte enables
        logic        burst_cont;    // 1 = burst continues on next pci_ce beat
    } pci_m2t_t;

    // Target -> Master response
    typedef struct packed {
        logic        devsel;        // 1 = target claims address/BDF
        logic        ready;         // 1 = data phase complete
        logic [31:0] rdata;
    } pci_t2m_t;

    // PCI Bus-Master DMA (IDE / NIC / MGA -> 430TX coherent DRAM/L2 snoop)
    typedef struct packed {
        logic        valid;
        logic        we;
        logic [31:0] addr;
        logic [31:0] wdata;
        logic [3:0]  be;
        logic        burst_cont;
    } pci_bm_req_t;

    typedef struct packed {
        logic        ready;
        logic        rvalid;
        logic [31:0] rdata;
    } pci_bm_rsp_t;

    localparam pci_m2t_t    PCI_M2T_IDLE    = '0;
    localparam pci_t2m_t    PCI_T2M_IDLE    = '0;
    localparam pci_bm_req_t PCI_BM_REQ_IDLE = '0;
    localparam pci_bm_rsp_t PCI_BM_RSP_IDLE = '0;

    // Active-low PIRQ[3:0] = {PIRQD#, PIRQC#, PIRQB#, PIRQA#}
    localparam logic [3:0] PIRQ_N_IDLE = 4'b1111;

    function automatic pci_t2m_t pci_t2m_merge(input pci_t2m_t a, input pci_t2m_t b);
        pci_t2m_t r;
        r.devsel = a.devsel | b.devsel;
        r.ready  = (a.devsel & a.ready) | (b.devsel & b.ready);
        r.rdata  = (a.devsel ? a.rdata : 32'h0) | (b.devsel ? b.rdata : 32'h0);
        return r;
    endfunction

endpackage
