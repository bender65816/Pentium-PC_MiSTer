// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 64-bit clk_cpu P55C/L2 <-> Intel 430TX host bus, DMA snoop, and sideband contract.
// Reference: Intel Pentium Processor Family Developer's Manual (241428)
//            and Intel 82439TX System Controller Datasheet (290559-001).

package host_bus_pkg;

    typedef enum logic [2:0] {
        HOST_SPEC_NONE     = 3'd0,
        HOST_SPEC_INTA     = 3'd1, // Interrupt Acknowledge (vector in rdata[7:0])
        HOST_SPEC_SHUTDOWN = 3'd2, // Triple-fault Shutdown special cycle
        HOST_SPEC_HALT     = 3'd3, // HLT special cycle
        HOST_SPEC_SMIACK   = 3'd4, // SMM entry acknowledge
        HOST_SPEC_FLUSH    = 3'd5, // INVD/WBINVD cache flush cycle
        HOST_SPEC_WB       = 3'd6, // WBINVD write-back acknowledge
        HOST_SPEC_STOPGRNT = 3'd7  // STPCLK# Stop Grant acknowledge
    } host_special_e;

    typedef struct packed {
        logic          valid;
        logic          is_io;       // 1 = I/O space (addr[15:0]), 0 = memory space
        logic          is_code;     // 1 = instruction fetch, 0 = data access
        logic          is_special;  // 1 = special bus cycle encoded in special_cyc
        host_special_e special_cyc;
        logic          smiact_n;    // Active-low SMM active (opens SMRAM window)
        logic          we;          // 1 = write, 0 = read
        logic          lock;        // 1 = atomic locked bus transaction
        logic          burst4;      // 1 = 4-beat x 64-bit (32-byte) line burst
        logic [31:0]   addr;        // 32-bit physical address
        logic [63:0]   wdata;       // 64-bit write payload
        logic [7:0]    be;          // Active-high byte enables
    } host_req_t;

    typedef struct packed {
        logic        ready;
        logic        rvalid;
        logic [63:0] rdata;
        logic        ken_n;         // Active-low cacheable indicator (0 = cacheable)
    } host_rsp_t;

    // Coherent DMA snoop interface (430TX -> L2/L1)
    typedef struct packed {
        logic        valid;
        logic        inv;           // 1 = invalidate line (DMA write), 0 = read snoop
        logic [31:5] addr;          // 32-byte cache line address
    } snoop_req_t;

    typedef struct packed {
        logic        ready;
        logic        hit_dirty;
        logic        wb_done;
    } snoop_rsp_t;

    // P55C processor sideband pins (PIIX4/430TX -> CPU)
    typedef struct packed {
        logic intr;                 // Active-high maskable IRQ from 8259A
        logic nmi;                  // Active-high NMI
        logic smi_n;                // Active-low System Management Interrupt
        logic init_n;               // Active-low soft INIT
        logic a20m_n;               // Active-low A20 mask
        logic ignne_n;              // Active-low ignore numeric error
        logic stpclk_n;             // Active-low stop-clock throttle
        logic cpurst;               // Active-high hard CPU reset
    } cpu_sideband_t;

    function automatic host_req_t host_req_idle();
        host_req_t r;
        r          = '0;
        r.smiact_n = 1'b1;
        return r;
    endfunction

    function automatic host_rsp_t host_rsp_idle();
        host_rsp_t r;
        r       = '0;
        r.ken_n = 1'b1;
        return r;
    endfunction

    function automatic cpu_sideband_t cpu_sideband_idle();
        cpu_sideband_t s;
        s          = '0;
        s.smi_n    = 1'b1;
        s.init_n   = 1'b1;
        s.a20m_n   = 1'b1;
        s.ignne_n  = 1'b1;
        s.stpclk_n = 1'b1;
        return s;
    endfunction

    localparam snoop_req_t SNOOP_REQ_IDLE = '0;
    localparam snoop_rsp_t SNOOP_RSP_IDLE = '0;

endpackage
