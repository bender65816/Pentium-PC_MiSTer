// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Tseng Labs ET6000 PCI Graphics & Multimedia Accelerator Top-Level
// (PCI 00:09.0, 100C:3208 Rev 0x10, Class 0x030000):
//   - Unified 256-byte PCI Config Space & BAR1 PCI I/O (1 M10K + live control FFs)
//   - BAR0 16 MB aperture (4 MB linear MDRAM + optional upper 8 KB VGA/ACL MMIO)
//   - Expansion ROM BAR 0x30 (64 KB) + legacy 0xC0000..0xC7FFF shadow serving
//     the 16-M10K baked authentic 32 KB retail ET6000 VBE 2.0 BIOS (plus vbe_ioctl)
//   - Direct 64-bit 1.0-cyc/beat Host-Bus <-> MDRAM Fastpath (vram_fast_req/rsp)
//   - Integrated 135 MHz TrueColor CLKDAC, 64x64x2 Sprite, Scanout & ACL 2D Engine.
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            MoSys MD908 Multibank DRAM Datasheet (1996), PCI Spec Rev 2.1.

module et6000_top
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*;
(
    input  logic           clk_cpu,
    input  logic           pci_ce,
    input  logic           clk_vram,
    input  logic           clk_vga,
    input  logic           rst,
    input  logic           por_rst,

    input  logic           cfg_vga_a0000_wc,
    input  rom_ioctl_t     vbe_ioctl,
    output logic           vbe_wait,
    output logic           bios_ready,

    // Direct 64-bit Host-Bus <-> MDRAM Fastpath (chipset_430tx_piix4, clk_cpu)
    output et6k_fast_cfg_t et6k_fast_cfg,
    input  vram_fast_req_t vram_fast_req,
    output vram_fast_rsp_t vram_fast_rsp,

    // PCI 00:09.0 Target & Legacy ISA VGA Slave
    input  pci_m2t_t       pci_m2t,
    output pci_t2m_t       pci_t2m,
    output logic           inta_n,
    input  isa_req_t       isa_req,
    output isa_rsp_t       isa_rsp,

    // Dedicated et6000_mdram_ctrl Interface
    input  logic           mdram_init_done,

    output logic           host_mem_valid,
    output logic           host_mem_we,
    output logic           host_mem_bypass_wc,
    output logic [22:3]    host_mem_qw_addr,
    output logic [63:0]    host_mem_wdata,
    output logic [7:0]     host_mem_be,
    input  logic           host_mem_ready,
    input  logic           host_mem_rvalid,
    input  logic [63:0]    host_mem_rdata,
    output logic           wc_flush_req,
    input  logic           wc_busy,

    output logic           acl_mem_valid,
    output logic           acl_mem_we,
    output logic [21:3]    acl_mem_qw_addr,
    output logic [63:0]    acl_mem_wdata,
    output logic [7:0]     acl_mem_be,
    input  logic           acl_mem_ready,
    input  logic           acl_mem_rvalid,
    input  logic [63:0]    acl_mem_rdata,

    output logic           scan_req_valid,
    output logic           scan_req_is_spr,
    output logic [18:0]    scan_req_qw_addr,
    output logic [3:0]     scan_req_len_qw,
    input  logic           scan_req_ready,
    output logic           scan_fifo_rst_vram,
    input  logic [8:0]     scan_fifo_used_vram,

    output logic           scan_fifo_rd_en,
    output logic           scan_fifo_rst_vga,
    input  logic [63:0]    scan_fifo_rdata,
    input  logic           scan_fifo_not_empty,
    input  logic [127:0]   spr_line_data,

    // Video Output (clk_vga)
    output logic           ce_pixel,
    output logic [7:0]     vga_r,
    output logic [7:0]     vga_g,
    output logic [7:0]     vga_b,
    output logic           vga_hs,
    output logic           vga_vs,
    output logic           vga_de
);

    import et6000_00_pkg::*;

    // -------------------------------------------------------------------------
    // Unified 128 x 32 (512-Byte) M10K Register File:
    //   0x00..0x3F : 256-Byte PCI Config & BAR1 I/O Space
    //   0x40..0x7F : 256-Byte MMU & ACL MMIO Register Readback Shadow
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [31:0] pci_cfg_ram [0:127];
    logic        cfg_init_done_q;
    logic [1:0]  cfg_pend_st_q;
    logic [6:0]  cfg_init_idx_q;
    logic        cfg_wr_en;
    logic [6:0]  cfg_wr_addr, cfg_rd_addr_comb, cfg_m10k_raddr;
    logic [31:0] cfg_wr_data, cfg_ram_raw_q, cfg_rd_q;

    // Unified Registered PCI/ISA Target Transaction State Machine
    typedef enum logic [1:0] {
        BUS_IDLE = 2'd0,
        BUS_EXEC = 2'd1,
        BUS_RESP = 2'd2
    } bus_st_e;

    typedef enum logic [2:0] {
        TGT_CFGRAM   = 3'd0,
        TGT_BSEQ     = 3'd1,
        TGT_ACL_REG  = 3'd2,
        TGT_ACL_STRM = 3'd3,
        TGT_VMEM     = 3'd4
    } bus_tgt_e;

    typedef enum logic [2:0] {
        VMK_VGA_WIN   = 3'd0,
        VMK_BAR0_LFB  = 3'd1,
        VMK_LEG_MMU   = 3'd2,
        VMK_ROM_BAR   = 3'd3,
        VMK_ROM_C0000 = 3'd4
    } vmem_kind_e;

    bus_st_e     bus_st_q;
    bus_tgt_e    bus_tgt_q;
    vmem_kind_e  bus_vm_kind_q;
    logic        bus_is_isa_q;
    logic        bus_we_q;
    logic [23:0] bus_addr_q;
    logic [31:0] bus_wdata_q;
    logic [3:0]  bus_be_q;
    logic [31:0] bus_rdata_q;
    logic        fast_3da_clr_q;

    assign cfg_m10k_raddr = (bus_st_q == BUS_IDLE) ? cfg_rd_addr_comb
                                                   : {(bus_tgt_q == TGT_ACL_REG), bus_addr_q[7:2]};

    always_ff @(posedge clk_cpu) begin
        if (cfg_wr_en) pci_cfg_ram[cfg_wr_addr] <= cfg_wr_data;
        cfg_ram_raw_q <= pci_cfg_ram[cfg_m10k_raddr];
        cfg_rd_q      <= cfg_ram_raw_q;
    end

    // Live PCI & Extended ET6000 Control FFs (mirrored across CFG & BAR1 I/O)
    logic        pci_io_en_q;    // PCI_CMD[0]
    logic        pci_mem_en_q;   // PCI_CMD[1]
    logic [7:0]  bar0_hi_q;      // BAR0[31:24] <-> CFG/BAR1 + 0x13 (16 MB aligned)
    logic [15:0] bar1_hi16_q;    // BAR1[31:16] (for 32-bit PCI 2.1 sizing probe)
    logic [7:0]  bar1_hi_q;      // BAR1[15:8]  (256-byte I/O base -> mirrored in CR21!)
    logic [15:0] rombase_q;      // ROM_BAR[31:16] (64 KB aperture)
    logic        rom_en_q;       // ROM_BAR[0]
    logic        opt_vgaen_q;    // VGA decode enable (reset 1)

    logic [7:0]  io_40_q;        // SYS_CONF: [0]=LIN_EN, [1]=MMIO_EN, [2]=MMU_B8000_EN, [3]=REL_EN
    logic [7:0]  io_42_q;        // Pixel unpacker mode
    logic [7:0]  io_46_q;        // [0]=SPRITE_EN
    logic [7:0]  io_58_q;        // [0]=DAC_8BIT, [1]=RGB565_EN
    logic [5:0]  spr_x_preset_q, spr_y_preset_q;
    logic [11:0] spr_x_q, spr_y_q;
    logic        bar0_flush_pulse_q;

    // Submodule interconnect wires
    logic           unpack_busy, unpack_done;
    logic           rom_mem_valid, rom_mem_we, rom_mem_ready, rom_mem_rvalid;
    logic [22:3]    rom_mem_qw_addr;
    logic [63:0]    rom_mem_wdata, rom_mem_rdata;
    logic [7:0]     rom_mem_be;

    logic           disp_de_cpu, disp_vsync_cpu, disp_vline_cpu;
    logic [11:0]    disp_vcount_cpu;
    et6k_scan_cfg_t scan_cfg;
    logic           ega_pal_wr;
    logic [3:0]     ega_pal_addr;
    logic [5:0]     ega_pal_data;

    logic [11:0]    vga_font_addr;
    logic [7:0]     vga_font_data;
    logic [7:0]     vga_lut_r_addr, vga_lut_g_addr, vga_lut_b_addr;
    logic [7:0]     vga_lut_r_data, vga_lut_g_data, vga_lut_b_data;

    logic           vmem_ram_en;
    logic [1:0]     vmem_win_mode;
    logic           vga_io_color_sel;
    logic           vga_a0000_flat_ok;
    logic [5:0]     wr_bank, rd_bank;
    logic           bank_flush_pulse;
    logic           cr36_mmu_en, cr36_lin_en, sr07_rom_en;
    logic           vblank_irq;

    logic           clkdac_valid, clkdac_we, clkdac_ready;
    logic [1:0]     clkdac_reg;
    logic [7:0]     clkdac_wdata, clkdac_rdata;

    logic           vga_io_valid, vga_io_we, vga_io_ready;
    logic [6:0]     vga_io_port;
    logic [7:0]     vga_io_wdata, vga_io_rdata;
    logic           fast_3da_clr;
    logic [7:0]     fast_3da_rdata;

    logic           vmem_valid, vmem_we, vmem_direct, vmem_is_rom, vmem_ready;
    logic [21:0]    vmem_addr;
    logic [31:0]    vmem_wdata, vmem_rdata;
    logic [3:0]     vmem_be;

    logic           vga_mem_valid, vga_mem_we, vga_mem_bypass_wc, vga_mem_ready, vga_mem_rvalid;
    logic [22:3]    vga_mem_qw_addr;
    logic [63:0]    vga_mem_wdata, vga_mem_rdata;
    logic [7:0]     vga_mem_be;

    logic           acl_reg_valid, acl_reg_we, acl_reg_ready;
    logic [7:0]     acl_reg_addr;
    logic [31:0]    acl_reg_wdata, acl_reg_rdata;
    logic [3:0]     acl_reg_be;
    logic           host_stream_active, host_data_valid, host_data_ready;
    logic [31:0]    host_data_wdata;
    logic [3:0]     host_data_be;
    logic [21:0]    mmu_mbp0, mmu_mbp1, mmu_mbp2;
    logic [2:0]     mmu_apt;
    logic           acl_busy, acl_start_flush, acl_irq;

    function automatic logic [31:0] merge_be32(
        input logic [31:0] old_v,
        input logic [31:0] new_v,
        input logic [3:0]  be
    );
        return {
            be[3] ? new_v[31:24] : old_v[31:24],
            be[2] ? new_v[23:16] : old_v[23:16],
            be[1] ? new_v[15:8]  : old_v[15:8],
            be[0] ? new_v[7:0]   : old_v[7:0]
        };
    endfunction

    function automatic logic addr_in_vga_win(
        input logic [31:15] addr_hi,
        input logic [1:0]   wmode
    );
        if (addr_hi[31:17] != 15'h0005) return 1'b0;
        case (wmode)
            2'b00: return 1'b1;                      // 0xA0000..0xBFFFF (128 KB)
            2'b01: return (addr_hi[16] == 1'b0);     // 0xA0000..0xAFFFF (64 KB)
            2'b10: return (addr_hi[16:15] == 2'b10); // 0xB0000..0xB7FFF (32 KB)
            2'b11: return (addr_hi[16:15] == 2'b11); // 0xB8000..0xBFFFF (32 KB)
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // PCI Target & Legacy ISA Address Decode
    // -------------------------------------------------------------------------
    wire bar0_mapped        = (bar0_hi_q != 8'h00) && (bar0_hi_q != 8'hFF);
    wire bar1_mapped        = pci_io_en_q && (bar1_hi16_q == 16'h0000) &&
                              (bar1_hi_q != 8'h00) && (bar1_hi_q != 8'hFF);
    wire legacy_mmu_en      = io_40_q[2] || cr36_mmu_en;
    wire legacy_mmu_a8000   = legacy_mmu_en && (vmem_win_mode == 2'b10);
    wire lin_mmio_en        = io_40_q[1];

    // Export quasi-static fastpath configuration to chipset_430tx_piix4
    assign et6k_fast_cfg.lfb_en      = opt_vgaen_q && pci_mem_en_q && bar0_mapped && !unpack_busy;
    assign et6k_fast_cfg.lin_mmio_en = lin_mmio_en;
    assign et6k_fast_cfg.bar0_base   = bar0_hi_q;
    assign et6k_fast_cfg.a0000_en    = opt_vgaen_q && vga_a0000_flat_ok && !legacy_mmu_a8000 &&
                                       !unpack_busy && (cfg_vga_a0000_wc || scan_cfg.svga_mode);
    assign et6k_fast_cfg.wr_bank     = wr_bank;
    assign et6k_fast_cfg.rd_bank     = rd_bank;

    function automatic logic addr_in_legacy_mmu(input logic [31:15] addr_hi);
        if (!legacy_mmu_en) return 1'b0;
        if (vmem_win_mode == 2'b10) return (addr_hi == 17'h0_0015); // 0xA8000..0xAFFFF
        else                        return (addr_hi == 17'h0_0017); // 0xB8000..0xBFFFF
    endfunction

    function automatic logic is_clkdac_slice(input logic [7:2] dw_idx, input logic [3:0] be);
        if (be[2]) begin end
        return ((dw_idx == 6'h19) && be[3]) || ((dw_idx == 6'h1A) && (|be[1:0]));
    endfunction

    // PCI Configuration Space (00:09.0)
    wire pci_cfg_hit        = pci_m2t.valid && (pci_m2t.space == PCI_CFG) &&
                              (pci_m2t.bdf == PCI_BDF_ET6000);
    wire pci_cfg_clkdac_hit = pci_cfg_hit && is_clkdac_slice(pci_m2t.addr[7:2], pci_m2t.be);
    wire pci_cfg_ram_hit    = pci_cfg_hit && !pci_cfg_clkdac_hit;

    // PCI Expansion ROM BAR (0x30, 64 KB) + Legacy 0xC0000..0xC7FFF Option ROM Read Shadow
    wire pci_rom_bar_hit    = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && pci_mem_en_q &&
                              rom_en_q && (rombase_q != 16'd0) &&
                              (pci_m2t.addr[31:16] == rombase_q);
    wire pci_c0000_rom_hit  = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && !pci_m2t.we &&
                              pci_mem_en_q && opt_vgaen_q && sr07_rom_en &&
                              (pci_m2t.addr[31:15] == 17'h0_0018); // 0x000C_0000..0x000C_7FFF
    wire pci_rom_hit        = pci_rom_bar_hit || pci_c0000_rom_hit;

    // PCI Legacy 0xA0000..0xBFFFF (parallel decode, disjoint from 0xC0000 & 16 MB-aligned BAR0)
    wire pci_leg_mmu_hit    = pci_m2t.valid && (pci_m2t.space == PCI_MEM) &&
                              opt_vgaen_q && vmem_ram_en && addr_in_legacy_mmu(pci_m2t.addr[31:15]);
    wire pci_vga_mem_hit    = !pci_leg_mmu_hit &&
                              pci_m2t.valid && (pci_m2t.space == PCI_MEM) &&
                              opt_vgaen_q && vmem_ram_en && addr_in_vga_win(pci_m2t.addr[31:15], vmem_win_mode);

    // PCI BAR0 (16 MB: lower 4 MB MDRAM + optional 0x3FE000..0x3FFFFF MMIO, upper 12 MB unmapped 0xFFFFFFFF)
    wire pci_bar0_hit       = !pci_rom_bar_hit &&
                              pci_m2t.valid && (pci_m2t.space == PCI_MEM) && pci_mem_en_q &&
                              bar0_mapped && (pci_m2t.addr[31:24] == bar0_hi_q);
    wire bar0_unpop_hi12m   = pci_bar0_hit && (pci_m2t.addr[23:22] != 2'b00);
    wire bar0_acl_mmio_hit  = pci_bar0_hit && lin_mmio_en && (pci_m2t.addr[23:8] == 16'h00_3FFF);
    wire bar0_vga_mmio_hit  = pci_bar0_hit && lin_mmio_en && (pci_m2t.addr[23:13] == 11'h0_1FF) &&
                              (pci_m2t.addr[12:8] != 5'h1F);
    wire bar0_mmu2_strm_hit = pci_bar0_hit && pci_m2t.we && host_stream_active && mmu_apt[2] &&
                              (pci_m2t.addr[23:13] == 11'h0_100);
    wire bar0_lfb_pci_hit   = pci_bar0_hit && !bar0_unpop_hi12m && !bar0_acl_mmio_hit &&
                              !bar0_vga_mmio_hit && !bar0_mmu2_strm_hit;

    // PCI BAR1 I/O (IOBase + 0x00..0xFF, or 0xF100..0xF1FF fallback when BAR1 unassigned)
    wire pci_bar1_io_hit    = pci_m2t.valid && (pci_m2t.space == PCI_IO) &&
                              (pci_m2t.addr[31:16] == 16'd0) &&
                              ((pci_io_en_q && bar1_mapped && (pci_m2t.addr[15:8] == bar1_hi_q)) ||
                               (opt_vgaen_q && !bar1_mapped && (pci_m2t.addr[15:8] == 8'hF1)));
    wire pci_bar1_clkdac    = pci_bar1_io_hit && is_clkdac_slice(pci_m2t.addr[7:2], pci_m2t.be);
    wire pci_bar1_ram_hit   = pci_bar1_io_hit && !pci_bar1_clkdac;

    // PCI Legacy VGA I/O (0x3B0..0x3DF + 0x217A..0x217B)
    function automatic logic is_vga_io_addr(input logic [15:0] a, input logic color_sel);
        logic hit_3bx, hit_3cx, hit_3dx, hit_217x;
        hit_3bx  = (a[15:4] == 12'h03B) && ((a[3:0] == 4'hF) || !color_sel);
        hit_3cx  = (a[15:4] == 12'h03C);
        hit_3dx  = (a[15:4] == 12'h03D) && color_sel;
        hit_217x = (a[15:2] == 14'h085E) && a[1]; // 0x217A..0x217B
        return hit_3bx || hit_3cx || hit_3dx || hit_217x;
    endfunction

    wire pci_io_vga_hit     = !pci_bar1_io_hit && pci_m2t.valid && (pci_m2t.space == PCI_IO) &&
                              (pci_m2t.addr[31:16] == 16'd0) && opt_vgaen_q &&
                              is_vga_io_addr(pci_m2t.addr[15:0], vga_io_color_sel);

    // ISA Legacy I/O & Memory (including BAR1 / 0xC0000 fallback when driven directly on ISA)
    wire isa_bar1_io_hit    = !pci_m2t.valid && !isa_req.aen && (isa_req.ior || isa_req.iow) &&
                              ((pci_io_en_q && bar1_mapped && (isa_req.addr[15:8] == bar1_hi_q)) ||
                               (opt_vgaen_q && !bar1_mapped && (isa_req.addr[15:8] == 8'hF1)));
    wire isa_bar1_clkdac    = isa_bar1_io_hit && is_clkdac_slice(isa_req.addr[7:2], isa_req.be);
    wire isa_bar1_ram_hit   = isa_bar1_io_hit && !isa_bar1_clkdac;

    wire isa_io_vga_hit     = !isa_bar1_io_hit && opt_vgaen_q && !isa_req.aen &&
                              (isa_req.ior || isa_req.iow) &&
                              is_vga_io_addr(isa_req.addr[15:0], vga_io_color_sel);

    wire isa_c0000_rom_hit  = pci_mem_en_q && opt_vgaen_q && sr07_rom_en && !isa_req.aen &&
                              isa_req.memr && (isa_req.addr[23:15] == 9'h018);
    wire isa_leg_mmu_hit    = !isa_c0000_rom_hit && opt_vgaen_q && vmem_ram_en &&
                              !isa_req.aen && (isa_req.memr || isa_req.memw) &&
                              addr_in_legacy_mmu({8'd0, isa_req.addr[23:15]});
    wire isa_vga_mem_hit    = !isa_c0000_rom_hit && !isa_leg_mmu_hit && opt_vgaen_q && vmem_ram_en &&
                              !isa_req.aen && (isa_req.memr || isa_req.memw) &&
                              addr_in_vga_win({8'd0, isa_req.addr[23:15]}, vmem_win_mode);

    // Sub-classify Legacy MMU 32 KB window (+0x0000..0x1FFF MMU0, +0x2000..0x3FFF MMU1,
    // +0x4000..0x5FFF MMU2, +0x6000..0x7EFF unmapped, +0x7F00..0x7FFF ACL/MMU Regs)
    wire        any_pci_hit      = pci_cfg_hit || pci_rom_hit || pci_leg_mmu_hit || pci_vga_mem_hit ||
                                   pci_bar0_hit || pci_bar1_io_hit || pci_io_vga_hit;
    wire        any_isa_hit      = isa_bar1_io_hit || isa_io_vga_hit || isa_c0000_rom_hit ||
                                   isa_leg_mmu_hit || isa_vga_mem_hit;

    wire [14:8] leg_mmu_hi       = any_pci_hit ? pci_m2t.addr[14:8] : isa_req.addr[14:8];
    wire        leg_mmu_we       = any_pci_hit ? pci_m2t.we         : isa_req.memw;
    wire        leg_mmu_is_acl   = (leg_mmu_hi == 7'h7F);
    wire        leg_mmu_is_unmap = (leg_mmu_hi[14:13] == 2'b11) && !leg_mmu_is_acl;
    wire        leg_mmu_is_strm  = (leg_mmu_hi[14:13] == 2'b10) && leg_mmu_we &&
                                   (host_stream_active || mmu_apt[2]);
    wire        leg_mmu_is_vram  = !leg_mmu_is_acl && !leg_mmu_is_unmap && !leg_mmu_is_strm;

    // Computed in BUS_EXEC from registered bus_addr_q[14:0]
    logic [21:0] leg_mmu_vram_addr;
    always_comb begin
        case (bus_addr_q[14:13])
            2'b00:   leg_mmu_vram_addr = mmu_mbp0 + {9'd0, bus_addr_q[12:0]};
            2'b01:   leg_mmu_vram_addr = mmu_mbp1 + {9'd0, bus_addr_q[12:0]};
            default: leg_mmu_vram_addr = mmu_mbp2 + {9'd0, bus_addr_q[12:0]};
        endcase
    end

    // -------------------------------------------------------------------------
    // Byte-Lane Sequencer for VGA I/O & Integrated CLKDAC (runs in BUS_EXEC)
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        BS_IDLE = 2'd0,
        BS_RUN  = 2'd1,
        BS_DONE = 2'd2
    } bseq_st_e;

    bseq_st_e    bs_st_q;
    logic        bs_is_clkdac_q;
    logic [6:0]  bs_base_q;
    logic [1:0]  bs_lane_q;
    logic [31:0] bs_rdata_q;

    wire pci_fast_3da_hit = pci_io_vga_hit && !pci_m2t.we && (pci_m2t.be == 4'b0100) &&
                            (vga_io_color_sel ? (pci_m2t.addr[15:2] == 14'h00F6)
                                              : (pci_m2t.addr[15:2] == 14'h00EE));
    assign fast_3da_clr   = fast_3da_clr_q;

    logic [6:0] bs_exec_base;
    always_comb begin
        if (bs_is_clkdac_q) begin
            bs_exec_base = bus_addr_q[6:0]; // 0x64 or 0x68
        end else if (bus_addr_q[15:2] == 14'h085E) begin
            bs_exec_base = 7'h38;           // 0x2178 -> lanes 2,3 = 0x217A, 0x217B
        end else begin
            bs_exec_base = {(bus_addr_q[6:4] - 3'b011), bus_addr_q[3:2], 2'b00};
        end

        vga_io_valid = (bs_st_q == BS_RUN) && !bs_is_clkdac_q;
        vga_io_we    = bus_we_q;
        vga_io_port  = {bs_base_q[6:2], bs_lane_q};
        vga_io_wdata = bus_wdata_q[{bs_lane_q, 3'b000} +: 8];

        clkdac_valid = (bs_st_q == BS_RUN) && bs_is_clkdac_q &&
                       (({bs_base_q[6:2], bs_lane_q} >= 7'h67) && ({bs_base_q[6:2], bs_lane_q} <= 7'h69));
        clkdac_we    = bus_we_q;
        case ({bs_base_q[6:2], bs_lane_q})
            7'h67:   clkdac_reg = 2'd0;
            7'h68:   clkdac_reg = 2'd1;
            default: clkdac_reg = 2'd2;
        endcase
        clkdac_wdata = bus_wdata_q[{bs_lane_q, 3'b000} +: 8];
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            bs_st_q    <= BS_IDLE;
            bs_base_q  <= 7'd0;
            bs_lane_q  <= 2'd0;
            bs_rdata_q <= 32'd0;
        end else begin
            case (bs_st_q)
                BS_IDLE: begin
                    if ((bus_st_q == BUS_EXEC) && (bus_tgt_q == TGT_BSEQ)) begin
                        bs_base_q  <= bs_exec_base;
                        bs_rdata_q <= 32'd0;
                        if (bus_be_q == 4'b0000) begin
                            bs_st_q <= BS_DONE;
                        end else begin
                            if (bus_be_q[0])      bs_lane_q <= 2'd0;
                            else if (bus_be_q[1]) bs_lane_q <= 2'd1;
                            else if (bus_be_q[2]) bs_lane_q <= 2'd2;
                            else                  bs_lane_q <= 2'd3;
                            bs_st_q <= BS_RUN;
                        end
                    end
                end
                BS_RUN: begin
                    logic step_rdy;
                    logic [7:0] step_rd;
                    step_rdy = bs_is_clkdac_q ? (!clkdac_valid || clkdac_ready) : vga_io_ready;
                    step_rd  = bs_is_clkdac_q ? (clkdac_valid ? clkdac_rdata : 8'h00) : vga_io_rdata;
                    if (step_rdy) begin
                        if (!bus_we_q) bs_rdata_q[{bs_lane_q, 3'b000} +: 8] <= step_rd;
                        if ((bs_lane_q < 2'd1) && bus_be_q[1])      bs_lane_q <= 2'd1;
                        else if ((bs_lane_q < 2'd2) && bus_be_q[2]) bs_lane_q <= 2'd2;
                        else if ((bs_lane_q < 2'd3) && bus_be_q[3]) bs_lane_q <= 2'd3;
                        else                                        bs_st_q   <= BS_DONE;
                    end
                end
                default: bs_st_q <= BS_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Optional VBE Option ROM ioctl Override Downloader (index == 8'h40)
    // -------------------------------------------------------------------------
    logic        vbe_pend_q;
    logic [14:0] vbe_addr_q;
    logic [15:0] vbe_data_q;
    assign vbe_wait = vbe_pend_q || unpack_busy;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            vbe_pend_q <= 1'b0;
            vbe_addr_q <= 15'd0;
            vbe_data_q <= 16'd0;
        end else if (vbe_pend_q) begin
            if (!unpack_busy && !((bus_st_q == BUS_EXEC) && (bus_tgt_q == TGT_VMEM)) && vmem_ready) begin
                vbe_pend_q <= 1'b0;
            end
        end else if (vbe_ioctl.download && (vbe_ioctl.index == 8'h40) && vbe_ioctl.wr) begin
            vbe_pend_q <= 1'b1;
            vbe_addr_q <= vbe_ioctl.addr[15:1];
            vbe_data_q <= vbe_ioctl.dout;
        end
    end

    // -------------------------------------------------------------------------
    // Unified PCI Config, BAR1 & ACL MMIO Register M10K + Target Sequencer
    // -------------------------------------------------------------------------
    wire         cfgram_we      = bus_we_q;
    wire [5:0]   cfgram_dw      = bus_addr_q[7:2];
    wire [31:0]  cfgram_wdata   = bus_wdata_q;
    wire [3:0]   cfgram_be      = bus_be_q;
    wire         in_acl_reg_hit = any_pci_hit ? (bar0_acl_mmio_hit || (pci_leg_mmu_hit && leg_mmu_is_acl))
                                              : (isa_leg_mmu_hit && leg_mmu_is_acl);

    assign cfg_rd_addr_comb     = {in_acl_reg_hit, (any_pci_hit ? pci_m2t.addr[7:2] : isa_req.addr[7:2])};

    function automatic logic [31:0] acl_reg_wmask(input logic [5:0] dw);
        case (dw)
            6'h00, 6'h01, 6'h02,
            6'h20, 6'h21, 6'h28: return 32'h003F_FFFF;
            6'h04:               return 32'h7000_0000;
            6'h0C:               return 32'h00FF_0000;
            6'h0D:               return 32'hFF00_0000;
            6'h0E, 6'h22, 6'h25,
            6'h26, 6'h2B, 6'h2D: return 32'h0FFF_0FFF;
            6'h23:               return 32'hFF30_0FFF;
            6'h24:               return 32'hFF7F_FF7F;
            6'h27:               return 32'hFFFF_0FFF;
            6'h29:               return 32'h01FF_FFFF;
            6'h2A:               return 32'hFFFF_7FFF;
            6'h2C:               return 32'hFFFF_0000;
            default:             return 32'h0000_0000;
        endcase
    endfunction

    logic [31:0] cfg_merged_wv, cfg_masked_wv;
    logic        cfg_reg_writable;
    assign cfg_merged_wv = merge_be32(cfg_rd_q, cfgram_wdata, cfgram_be);

    always_comb begin
        cfg_reg_writable = 1'b0;
        cfg_masked_wv    = cfg_merged_wv;
        case (cfgram_dw)
            6'h01: begin // 0x04 COMMAND ([5] PAL_SNOOP, [1] MEM_EN, [0] IO_EN), 0x06 STATUS
                cfg_reg_writable = 1'b1;
                cfg_masked_wv    = {16'h0400, 10'd0, cfg_merged_wv[5], 3'b000, cfg_merged_wv[1:0]};
            end
            6'h04: begin // 0x10 BAR0 (16 MB prefetchable: [31:24] RW, [23:0] = 24'h000008)
                cfg_reg_writable = 1'b1;
                cfg_masked_wv    = {cfg_merged_wv[31:24], 24'h00_0008};
            end
            6'h05: begin // 0x14 BAR1 (256-byte PCI I/O: [31:8] RW, [7:0] = 8'h01)
                cfg_reg_writable = 1'b1;
                cfg_masked_wv    = {cfg_merged_wv[31:8], 8'h01};
            end
            6'h0C: begin // 0x30 ROM_BAR (64 KB Option ROM: [31:16] RW, [0] ROM_EN)
                cfg_reg_writable = 1'b1;
                cfg_masked_wv    = {cfg_merged_wv[31:16], 15'd0, cfg_merged_wv[0]};
            end
            6'h0F: begin // 0x3C INTERRUPT_LINE RW, 0x3D INTERRUPT_PIN = 8'h01
                cfg_reg_writable = 1'b1;
                cfg_masked_wv    = {16'h0000, 8'h01, cfg_merged_wv[7:0]};
            end
            default: begin
                // Extended ET6000 registers 0x40..0xFF are full R/W across CFG & BAR1!
                if (cfgram_dw >= 6'h10) begin
                    cfg_reg_writable = 1'b1;
                    cfg_masked_wv    = cfg_merged_wv;
                end
            end
        endcase

        cfg_wr_en   = 1'b0;
        cfg_wr_addr = {(bus_tgt_q == TGT_ACL_REG), cfgram_dw};
        cfg_wr_data = (bus_tgt_q == TGT_ACL_REG) ? (cfg_merged_wv & acl_reg_wmask(cfgram_dw))
                                                 : cfg_masked_wv;
        if (!cfg_init_done_q) begin
            cfg_wr_en   = 1'b1;
            cfg_wr_addr = cfg_init_idx_q;
            case (cfg_init_idx_q)
                7'h00:   cfg_wr_data = {PCI_DID_ET6000, PCI_VID_TSENG};
                7'h01:   cfg_wr_data = 32'h0400_0000;
                7'h02:   cfg_wr_data = 32'h0300_0010; // Class 0x030000, Rev 0x10
                7'h04:   cfg_wr_data = 32'h0000_0008; // BAR0 prefetchable
                7'h05:   cfg_wr_data = 32'h0000_0001; // BAR1 I/O
                7'h0B:   cfg_wr_data = {PCI_DID_ET6000, PCI_VID_TSENG};
                7'h0F:   cfg_wr_data = 32'h0000_0100; // INTA#
                7'h11:   cfg_wr_data = 32'h0700_0515; // 0x44=0x15, 0x45=0x05 (4MB MDRAM), 0x47=0x07
                7'h16:   cfg_wr_data = 32'h0000_0400; // 0x58=0x00, 0x59=0x04
                7'h64:   cfg_wr_data = 32'h0077_0077; // ACL 0x90..0x93 PAT_WRAP/SRC_WRAP reset
                7'h67:   cfg_wr_data = 32'hCCAA_0033; // ACL 0x9C..0x9F MIX_CTRL/BG_ROP/FG_ROP reset
                default: cfg_wr_data = 32'd0;
            endcase
        end else if ((bus_st_q == BUS_EXEC) && (cfg_pend_st_q == 2'd2) && cfgram_we) begin
            if (bus_tgt_q == TGT_CFGRAM) begin
                cfg_wr_en = cfg_reg_writable;
            end else if (bus_tgt_q == TGT_ACL_REG) begin
                cfg_wr_en = acl_reg_ready;
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        bar0_flush_pulse_q <= 1'b0;
        fast_3da_clr_q     <= 1'b0;

        if (rst) begin
            cfg_init_done_q   <= 1'b0;
            cfg_init_idx_q    <= 7'd0;
            cfg_pend_st_q     <= 2'd0;

            bus_st_q          <= BUS_IDLE;
            bus_tgt_q         <= TGT_CFGRAM;
            bus_vm_kind_q     <= VMK_VGA_WIN;
            bus_is_isa_q      <= 1'b0;
            bus_we_q          <= 1'b0;
            bs_is_clkdac_q    <= 1'b0;

            pci_io_en_q       <= 1'b0;
            pci_mem_en_q      <= 1'b0;
            bar0_hi_q         <= 8'h00;
            bar1_hi16_q       <= 16'h0000;
            bar1_hi_q         <= 8'h00;
            rombase_q         <= 16'h0000;
            rom_en_q          <= 1'b0;
            opt_vgaen_q       <= 1'b1;

            io_40_q           <= 8'h00;
            io_42_q           <= 8'h00;
            io_46_q           <= 8'h00;
            io_58_q           <= 8'h00;
            spr_x_preset_q    <= 6'd0;
            spr_y_preset_q    <= 6'd0;
            spr_x_q           <= 12'd0;
            spr_y_q           <= 12'd0;
        end else if (!cfg_init_done_q) begin
            if (cfg_init_idx_q == 7'd127) cfg_init_done_q <= 1'b1;
            else cfg_init_idx_q <= cfg_init_idx_q + 7'd1;
        end else begin
            case (bus_st_q)
                BUS_IDLE: begin
                    if (pci_ce && !unpack_busy && !vbe_pend_q && (any_pci_hit || any_isa_hit)) begin
                        logic take_isa;
                        take_isa     = !any_pci_hit;
                        bus_is_isa_q <= take_isa;
                        bus_we_q     <= take_isa ? (isa_req.iow || isa_req.memw) : pci_m2t.we;
                        bus_addr_q   <= take_isa ? isa_req.addr[23:0]            : pci_m2t.addr[23:0];
                        bus_wdata_q  <= take_isa ? isa_req.wdata                 : pci_m2t.wdata;
                        bus_be_q     <= take_isa ? isa_req.be                    : pci_m2t.be;

                        if (!take_isa && pci_fast_3da_hit) begin
                            bus_rdata_q    <= {8'd0, fast_3da_rdata, 16'd0};
                            fast_3da_clr_q <= 1'b1;
                            bus_st_q       <= BUS_RESP;
                        end else if ((!take_isa && (bar0_unpop_hi12m || (pci_leg_mmu_hit && leg_mmu_is_unmap))) ||
                                     ( take_isa && (isa_leg_mmu_hit && leg_mmu_is_unmap))) begin
                            bus_rdata_q    <= 32'hFFFF_FFFF;
                            bus_st_q       <= BUS_RESP;
                        end else if (take_isa ? isa_bar1_ram_hit : (pci_cfg_ram_hit || pci_bar1_ram_hit)) begin
                            bus_tgt_q     <= TGT_CFGRAM;
                            cfg_pend_st_q <= 2'd1;
                            bus_st_q      <= BUS_EXEC;
                        end else if (take_isa ? (isa_bar1_clkdac || isa_io_vga_hit)
                                              : (pci_cfg_clkdac_hit || pci_bar1_clkdac || bar0_vga_mmio_hit || pci_io_vga_hit)) begin
                            bus_tgt_q      <= TGT_BSEQ;
                            bs_is_clkdac_q <= take_isa ? isa_bar1_clkdac : (pci_cfg_clkdac_hit || pci_bar1_clkdac);
                            bus_st_q       <= BUS_EXEC;
                        end else if (take_isa ? (isa_leg_mmu_hit && leg_mmu_is_acl)
                                              : (bar0_acl_mmio_hit || (pci_leg_mmu_hit && leg_mmu_is_acl))) begin
                            bus_tgt_q     <= TGT_ACL_REG;
                            cfg_pend_st_q <= 2'd1;
                            bus_st_q      <= BUS_EXEC;
                        end else if (take_isa ? (isa_leg_mmu_hit && leg_mmu_is_strm)
                                              : (bar0_mmu2_strm_hit || (pci_leg_mmu_hit && leg_mmu_is_strm))) begin
                            bus_tgt_q <= TGT_ACL_STRM;
                            bus_st_q  <= BUS_EXEC;
                        end else begin
                            bus_tgt_q <= TGT_VMEM;
                            if (!take_isa && bar0_lfb_pci_hit) begin
                                bus_vm_kind_q <= VMK_BAR0_LFB;
                            end else if (take_isa ? (isa_leg_mmu_hit && leg_mmu_is_vram)
                                                  : (pci_leg_mmu_hit && leg_mmu_is_vram)) begin
                                bus_vm_kind_q <= VMK_LEG_MMU;
                            end else if (!take_isa && pci_rom_bar_hit) begin
                                bus_vm_kind_q <= VMK_ROM_BAR;
                            end else if (take_isa ? isa_c0000_rom_hit : pci_c0000_rom_hit) begin
                                bus_vm_kind_q <= VMK_ROM_C0000;
                            end else begin
                                bus_vm_kind_q <= VMK_VGA_WIN;
                            end
                            bus_st_q <= BUS_EXEC;
                        end
                    end
                end

                BUS_EXEC: begin
                    case (bus_tgt_q)
                        TGT_CFGRAM: begin
                            if (cfg_pend_st_q == 2'd1) begin
                                cfg_pend_st_q <= 2'd2;
                            end else begin
                                cfg_pend_st_q <= 2'd0;
                                bus_rdata_q   <= cfg_rd_q;
                                bus_st_q      <= BUS_RESP;
                                if (cfgram_we) begin
                                    case (cfgram_dw)
                                        6'h01: begin
                                            pci_io_en_q  <= cfg_masked_wv[0];
                                            pci_mem_en_q <= cfg_masked_wv[1];
                                        end
                                        6'h04: begin
                                            bar0_hi_q          <= cfg_masked_wv[31:24];
                                            bar0_flush_pulse_q <= 1'b1;
                                        end
                                        6'h05: begin
                                            bar1_hi16_q <= cfg_masked_wv[31:16];
                                            bar1_hi_q   <= cfg_masked_wv[15:8];
                                        end
                                        6'h0C: begin
                                            rombase_q <= cfg_masked_wv[31:16];
                                            rom_en_q  <= cfg_masked_wv[0];
                                        end
                                        6'h10: begin
                                            io_40_q <= cfg_masked_wv[7:0];
                                            io_42_q <= cfg_masked_wv[23:16];
                                        end
                                        6'h11: begin
                                            io_46_q <= cfg_masked_wv[23:16];
                                        end
                                        6'h16: begin
                                            io_58_q <= cfg_masked_wv[7:0];
                                        end
                                        6'h20: begin
                                            spr_x_preset_q <= cfg_masked_wv[21:16];
                                            spr_y_preset_q <= cfg_masked_wv[29:24];
                                        end
                                        6'h21: begin
                                            spr_x_q <= {cfg_masked_wv[11:8], cfg_masked_wv[7:0]};
                                            spr_y_q <= {cfg_masked_wv[27:24], cfg_masked_wv[23:16]};
                                        end
                                        default: ;
                                    endcase
                                end
                            end
                        end
                        TGT_BSEQ: begin
                            if (bs_st_q == BS_DONE) begin
                                bus_rdata_q <= bs_rdata_q;
                                bus_st_q    <= BUS_RESP;
                            end
                        end
                        TGT_ACL_REG: begin
                            if (cfg_pend_st_q == 2'd1) begin
                                cfg_pend_st_q <= 2'd2;
                            end else if (acl_reg_ready) begin
                                cfg_pend_st_q <= 2'd0;
                                bus_rdata_q   <= (cfgram_dw == 6'h0C) ? {cfg_rd_q[31:16], acl_reg_rdata[15:0]} :
                                                 (cfgram_dw == 6'h0D) ? {cfg_rd_q[31:24], acl_reg_rdata[23:0]} :
                                                                        cfg_rd_q;
                                bus_st_q      <= BUS_RESP;
                            end
                        end
                        TGT_ACL_STRM: begin
                            if (host_data_ready) begin
                                bus_rdata_q <= 32'd0;
                                bus_st_q    <= BUS_RESP;
                            end
                        end
                        default: begin // TGT_VMEM
                            if (vmem_ready) begin
                                bus_rdata_q <= vmem_rdata;
                                bus_st_q    <= BUS_RESP;
                            end
                        end
                    endcase
                end

                default: begin // BUS_RESP
                    if (pci_ce || (!bus_is_isa_q && !any_pci_hit) || (bus_is_isa_q && !any_isa_hit)) begin
                        bus_st_q <= BUS_IDLE;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Registered Routing to ACL Registers, ACL Host-Stream FIFO, and VGA vmem
    // -------------------------------------------------------------------------
    assign acl_reg_valid   = (bus_st_q == BUS_EXEC) && (bus_tgt_q == TGT_ACL_REG) && (cfg_pend_st_q == 2'd2);
    assign acl_reg_we      = bus_we_q;
    assign acl_reg_addr    = bus_addr_q[7:0];
    assign acl_reg_wdata   = bus_wdata_q;
    assign acl_reg_be      = bus_be_q;

    assign host_data_valid = (bus_st_q == BUS_EXEC) && (bus_tgt_q == TGT_ACL_STRM);
    assign host_data_wdata = bus_wdata_q;
    assign host_data_be    = bus_be_q;

    wire bus_vmem_exec     = (bus_st_q == BUS_EXEC) && (bus_tgt_q == TGT_VMEM);

    // Flush posted fastpath WC buffer on bank switch, BAR0 remap, or ACL launch!
    // host_mem_* natively maintains WC write-combining & RAW coherency inside
    // et6000_mdram_ctrl, while u_acl waits on wc_busy_i before SDRAM access.
    wire uncached_mem_req = !unpack_busy && (bus_vmem_exec || vbe_pend_q);
    assign wc_flush_req   = rst || bank_flush_pulse || bar0_flush_pulse_q || acl_start_flush;
    assign bios_ready     = mdram_init_done && cfg_init_done_q && unpack_done;

    always_comb begin
        logic is_rom_k;
        is_rom_k    = 1'b0;
        vmem_valid  = uncached_mem_req && !acl_busy;
        vmem_direct = 1'b0;
        vmem_is_rom = 1'b0;
        vmem_we     = 1'b0;
        vmem_addr   = 22'd0;
        vmem_wdata  = 32'd0;
        vmem_be     = 4'h0;

        if (bus_vmem_exec) begin
            is_rom_k    = (bus_vm_kind_q == VMK_ROM_BAR) || (bus_vm_kind_q == VMK_ROM_C0000);
            vmem_direct = is_rom_k || (bus_vm_kind_q == VMK_BAR0_LFB) || (bus_vm_kind_q == VMK_LEG_MMU);
            vmem_is_rom = is_rom_k;
            vmem_we     = bus_we_q && !is_rom_k;
            case (bus_vm_kind_q)
                VMK_BAR0_LFB:  vmem_addr = bus_addr_q[21:0];
                VMK_LEG_MMU:   vmem_addr = leg_mmu_vram_addr;
                VMK_ROM_BAR:   vmem_addr = {6'd0, bus_addr_q[15:0]};
                VMK_ROM_C0000: vmem_addr = {7'd0, bus_addr_q[14:0]};
                default:       vmem_addr = {5'd0, bus_addr_q[16:0]};
            endcase
            vmem_wdata  = bus_wdata_q;
            vmem_be     = (is_rom_k && bus_we_q) ? 4'b0000 :
                          ((bus_vm_kind_q == VMK_ROM_C0000) && bus_is_isa_q) ? 4'hF : bus_be_q;
        end else if (vbe_pend_q) begin
            vmem_direct = 1'b1;
            vmem_is_rom = 1'b1;
            vmem_we     = 1'b1;
            vmem_addr   = {6'd0, vbe_addr_q, 1'b0};
            vmem_wdata  = {vbe_data_q, vbe_data_q};
            vmem_be     = vbe_addr_q[0] ? 4'b1100 : 4'b0011;
        end
    end

    // -------------------------------------------------------------------------
    // Zero-Wait 1.0-cyc/beat Host Memory Arbiter -> et6000_mdram_ctrl
    // Priority: 0 = POR BIOS Unpacker, 1 = Uncached VGA/ROM vmem, 2 = vram_fast_req
    // Tracks in-flight read owner so host_mem_rvalid never cross-talks!
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        HOWN_NONE = 2'd0,
        HOWN_ROM  = 2'd1,
        HOWN_VGA  = 2'd2,
        HOWN_FAST = 2'd3
    } host_rd_owner_e;

    host_rd_owner_e rd_owner_q;
    wire rd_busy_other_for_rom  = (rd_owner_q != HOWN_NONE) && (rd_owner_q != HOWN_ROM);
    wire rd_busy_other_for_vga  = (rd_owner_q != HOWN_NONE) && (rd_owner_q != HOWN_VGA);

    wire allow_fast = !unpack_busy && !vbe_pend_q && !vga_mem_valid && !uncached_mem_req &&
                      !acl_busy && (rd_owner_q == HOWN_NONE);

    // 1-stage registered request slice decoupling u_et6000 arbiter from u_et6000_mdram MLAB tag lookup
    logic        hm_valid_q, hm_we_q, hm_bypass_q;
    logic [22:3] hm_qw_addr_q;
    logic [63:0] hm_wdata_q;
    logic [7:0]  hm_be_q;

    logic           hm_req_valid, hm_req_we, hm_req_bypass;
    logic [22:3]    hm_req_qw_addr;
    logic [63:0]    hm_req_wdata;
    logic [7:0]     hm_req_be;
    host_rd_owner_e hm_req_owner;

    wire hm_can_load = !hm_valid_q || host_mem_ready;

    assign host_mem_valid     = hm_valid_q;
    assign host_mem_we        = hm_we_q;
    assign host_mem_bypass_wc = hm_bypass_q;
    assign host_mem_qw_addr   = hm_qw_addr_q;
    assign host_mem_wdata     = hm_wdata_q;
    assign host_mem_be        = hm_be_q;

    always_comb begin
        rom_mem_ready  = 1'b0;
        rom_mem_rvalid = (rd_owner_q == HOWN_ROM) && host_mem_rvalid;
        rom_mem_rdata  = host_mem_rdata;

        vga_mem_ready  = 1'b0;
        vga_mem_rvalid = (rd_owner_q == HOWN_VGA) && host_mem_rvalid;
        vga_mem_rdata  = host_mem_rdata;

        vram_fast_rsp        = VRAM_FAST_RSP_IDLE;
        vram_fast_rsp.rvalid = (rd_owner_q == HOWN_FAST) && host_mem_rvalid;
        vram_fast_rsp.rdata  = host_mem_rdata;

        hm_req_valid   = 1'b0;
        hm_req_we      = 1'b0;
        hm_req_bypass  = 1'b0;
        hm_req_qw_addr = 20'd0;
        hm_req_wdata   = 64'd0;
        hm_req_be      = 8'h00;
        hm_req_owner   = HOWN_NONE;

        if (unpack_busy) begin
            hm_req_valid   = rom_mem_valid && !rd_busy_other_for_rom;
            hm_req_we      = rom_mem_we;
            hm_req_bypass  = 1'b1;
            hm_req_qw_addr = rom_mem_qw_addr;
            hm_req_wdata   = rom_mem_wdata;
            hm_req_be      = rom_mem_be;
            hm_req_owner   = HOWN_ROM;
            rom_mem_ready  = hm_can_load && !rd_busy_other_for_rom;
        end else if (vga_mem_valid) begin
            hm_req_valid   = !rd_busy_other_for_vga && (rd_owner_q == HOWN_NONE || vga_mem_we);
            hm_req_we      = vga_mem_we;
            hm_req_bypass  = vga_mem_bypass_wc;
            hm_req_qw_addr = vga_mem_qw_addr;
            hm_req_wdata   = vga_mem_wdata;
            hm_req_be      = vga_mem_be;
            hm_req_owner   = HOWN_VGA;
            vga_mem_ready  = hm_can_load && !rd_busy_other_for_vga &&
                             (rd_owner_q == HOWN_NONE || vga_mem_we);
        end else begin
            hm_req_valid        = vram_fast_req.valid && allow_fast;
            hm_req_we           = vram_fast_req.we;
            hm_req_bypass       = 1'b0;
            hm_req_qw_addr      = {1'b0, vram_fast_req.qw_addr};
            hm_req_wdata        = vram_fast_req.wdata;
            hm_req_be           = vram_fast_req.be;
            hm_req_owner        = HOWN_FAST;
            vram_fast_rsp.ready = hm_can_load && allow_fast;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            rd_owner_q   <= HOWN_NONE;
            hm_valid_q   <= 1'b0;
            hm_we_q      <= 1'b0;
            hm_bypass_q  <= 1'b0;
            hm_qw_addr_q <= 20'd0;
            hm_wdata_q   <= 64'd0;
            hm_be_q      <= 8'h00;
        end else begin
            if (hm_can_load) begin
                hm_valid_q <= hm_req_valid;
                if (hm_req_valid) begin
                    hm_we_q      <= hm_req_we;
                    hm_bypass_q  <= hm_req_bypass;
                    hm_qw_addr_q <= hm_req_qw_addr;
                    hm_wdata_q   <= hm_req_wdata;
                    hm_be_q      <= hm_req_be;
                end
            end

            if (hm_req_valid && hm_can_load && !hm_req_we) begin
                rd_owner_q <= hm_req_owner;
            end else if (host_mem_rvalid) begin
                rd_owner_q <= HOWN_NONE;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Registered PCI Target & Legacy ISA Response Outputs
    // -------------------------------------------------------------------------
    assign inta_n = ~(acl_irq || vblank_irq);

    always_comb begin
        pci_t2m        = PCI_T2M_IDLE;
        pci_t2m.devsel = any_pci_hit;
        pci_t2m.ready  = any_pci_hit && (bus_st_q == BUS_RESP) && !bus_is_isa_q;
        pci_t2m.rdata  = bus_rdata_q;
    end

    always_comb begin
        isa_rsp         = isa_rsp_idle();
        isa_rsp.claim   = any_isa_hit;
        isa_rsp.iochrdy = any_isa_hit ? ((bus_st_q == BUS_RESP) && bus_is_isa_q) : 1'b1;
        isa_rsp.rdata   = bus_rdata_q;
    end

    // -------------------------------------------------------------------------
    // Submodule Instantiations
    // -------------------------------------------------------------------------
    wire rst_bios = por_rst || (rst && unpack_busy);

    et6000_bios_rom u_bios_rom (
        .clk_cpu         (clk_cpu),
        .rst             (rst_bios),
        .mdram_init_done (mdram_init_done),
        .unpack_busy     (unpack_busy),
        .unpack_done     (unpack_done),
        .rom_mem_valid   (rom_mem_valid),
        .rom_mem_we      (rom_mem_we),
        .rom_mem_qw_addr (rom_mem_qw_addr),
        .rom_mem_wdata   (rom_mem_wdata),
        .rom_mem_be      (rom_mem_be),
        .rom_mem_ready   (rom_mem_ready),
        .rom_mem_rvalid  (rom_mem_rvalid),
        .rom_mem_rdata   (rom_mem_rdata)
    );

    et6000_vga_dac u_vga_dac (
        .clk_cpu           (clk_cpu),
        .pci_ce            (1'b1),
        .clk_vga           (clk_vga),
        .rst               (rst),
        .disp_de_cpu       (disp_de_cpu),
        .disp_vsync_cpu    (disp_vsync_cpu),
        .bar1_hi_i         (bar1_mapped ? bar1_hi_q : 8'h00),
        .io_40_i           (io_40_q),
        .io_42_i           (io_42_q),
        .io_46_i           (io_46_q),
        .io_58_i           (io_58_q),
        .spr_x_preset_i    (spr_x_preset_q),
        .spr_y_preset_i    (spr_y_preset_q),
        .spr_x_i           (spr_x_q),
        .spr_y_i           (spr_y_q),
        .clkdac_valid      (clkdac_valid),
        .clkdac_we         (clkdac_we),
        .clkdac_reg        (clkdac_reg),
        .clkdac_wdata      (clkdac_wdata),
        .clkdac_rdata      (clkdac_rdata),
        .clkdac_ready      (clkdac_ready),
        .fast_3da_clr      (fast_3da_clr),
        .fast_3da_rdata    (fast_3da_rdata),
        .vga_io_valid      (vga_io_valid),
        .vga_io_we         (vga_io_we),
        .vga_io_port       (vga_io_port),
        .vga_io_wdata      (vga_io_wdata),
        .vga_io_rdata      (vga_io_rdata),
        .vga_io_ready      (vga_io_ready),
        .vmem_valid        (vmem_valid),
        .vmem_we           (vmem_we),
        .vmem_direct       (vmem_direct),
        .vmem_is_rom       (vmem_is_rom),
        .vmem_addr         (vmem_addr),
        .vmem_wdata        (vmem_wdata),
        .vmem_be           (vmem_be),
        .vmem_rdata        (vmem_rdata),
        .vmem_ready        (vmem_ready),
        .vga_mem_valid     (vga_mem_valid),
        .vga_mem_we        (vga_mem_we),
        .vga_mem_bypass_wc (vga_mem_bypass_wc),
        .vga_mem_qw_addr   (vga_mem_qw_addr),
        .vga_mem_wdata     (vga_mem_wdata),
        .vga_mem_be        (vga_mem_be),
        .vga_mem_ready     (vga_mem_ready),
        .vga_mem_rvalid    (vga_mem_rvalid),
        .vga_mem_rdata     (vga_mem_rdata),
        .vmem_ram_en       (vmem_ram_en),
        .vmem_win_mode     (vmem_win_mode),
        .vga_io_color_sel  (vga_io_color_sel),
        .vga_a0000_flat_ok (vga_a0000_flat_ok),
        .wr_bank_o         (wr_bank),
        .rd_bank_o         (rd_bank),
        .bank_flush_pulse  (bank_flush_pulse),
        .cr36_mmu_en_o     (cr36_mmu_en),
        .cr36_lin_en_o     (cr36_lin_en),
        .sr07_rom_en_o     (sr07_rom_en),
        .vblank_irq_o      (vblank_irq),
        .scan_cfg          (scan_cfg),
        .ega_pal_wr        (ega_pal_wr),
        .ega_pal_addr      (ega_pal_addr),
        .ega_pal_data      (ega_pal_data),
        .vga_font_addr     (vga_font_addr),
        .vga_font_data     (vga_font_data),
        .vga_lut_r_addr    (vga_lut_r_addr),
        .vga_lut_g_addr    (vga_lut_g_addr),
        .vga_lut_b_addr    (vga_lut_b_addr),
        .vga_lut_r_data    (vga_lut_r_data),
        .vga_lut_g_data    (vga_lut_g_data),
        .vga_lut_b_data    (vga_lut_b_data)
    );

    et6000_scanout u_scanout (
        .clk_cpu             (clk_cpu),
        .clk_vram            (clk_vram),
        .clk_vga             (clk_vga),
        .rst                 (rst),
        .scan_cfg            (scan_cfg),
        .ega_pal_wr          (ega_pal_wr),
        .ega_pal_addr        (ega_pal_addr),
        .ega_pal_data        (ega_pal_data),
        .disp_de_cpu         (disp_de_cpu),
        .disp_vsync_cpu      (disp_vsync_cpu),
        .disp_vline_cpu      (disp_vline_cpu),
        .disp_vcount_cpu     (disp_vcount_cpu),
        .scan_req_valid      (scan_req_valid),
        .scan_req_is_spr     (scan_req_is_spr),
        .scan_req_qw_addr    (scan_req_qw_addr),
        .scan_req_len_qw     (scan_req_len_qw),
        .scan_req_ready      (scan_req_ready),
        .scan_fifo_rst_vram  (scan_fifo_rst_vram),
        .scan_fifo_used_vram (scan_fifo_used_vram),
        .scan_fifo_rd_en     (scan_fifo_rd_en),
        .scan_fifo_rst_vga   (scan_fifo_rst_vga),
        .scan_fifo_rdata     (scan_fifo_rdata),
        .scan_fifo_not_empty (scan_fifo_not_empty),
        .spr_line_data       (spr_line_data),
        .vga_font_addr       (vga_font_addr),
        .vga_font_data       (vga_font_data),
        .vga_lut_r_addr      (vga_lut_r_addr),
        .vga_lut_g_addr      (vga_lut_g_addr),
        .vga_lut_b_addr      (vga_lut_b_addr),
        .vga_lut_r_data      (vga_lut_r_data),
        .vga_lut_g_data      (vga_lut_g_data),
        .vga_lut_b_data      (vga_lut_b_data),
        .ce_pixel            (ce_pixel),
        .vga_r               (vga_r),
        .vga_g               (vga_g),
        .vga_b               (vga_b),
        .vga_hs              (vga_hs),
        .vga_vs              (vga_vs),
        .vga_de              (vga_de)
    );

    et6000_acl u_acl (
        .clk_cpu            (clk_cpu),
        .pci_ce             (1'b1),
        .rst                (rst),
        .reg_valid          (acl_reg_valid),
        .reg_we             (acl_reg_we),
        .reg_addr           (acl_reg_addr),
        .reg_wdata          (acl_reg_wdata),
        .reg_be             (acl_reg_be),
        .reg_rdata          (acl_reg_rdata),
        .reg_ready          (acl_reg_ready),
        .host_stream_active (host_stream_active),
        .host_data_valid    (host_data_valid),
        .host_data_wdata    (host_data_wdata),
        .host_data_be       (host_data_be),
        .host_data_ready    (host_data_ready),
        .mmu_mbp0_o         (mmu_mbp0),
        .mmu_mbp1_o         (mmu_mbp1),
        .mmu_mbp2_o         (mmu_mbp2),
        .mmu_apt_o          (mmu_apt),
        .acl_busy_o         (acl_busy),
        .acl_start_flush_o  (acl_start_flush),
        .wc_busy_i          (wc_busy || hm_valid_q),
        .acl_irq_o          (acl_irq),
        .acl_mem_valid      (acl_mem_valid),
        .acl_mem_we         (acl_mem_we),
        .acl_mem_qw_addr    (acl_mem_qw_addr),
        .acl_mem_wdata      (acl_mem_wdata),
        .acl_mem_be         (acl_mem_be),
        .acl_mem_ready      (acl_mem_ready),
        .acl_mem_rvalid     (acl_mem_rvalid),
        .acl_mem_rdata      (acl_mem_rdata)
    );

    // Suppress unused-signal warnings on diagnostic status wires
    always_comb begin
        if (&{1'b0, unpack_done, cr36_lin_en, disp_vline_cpu, disp_vcount_cpu,
              vbe_ioctl.addr[24:16], vbe_ioctl.addr[0], pci_m2t.burst_cont,
              isa_req.dack, isa_req.tc, mmu_apt[1:0], bs_base_q[1:0], bus_addr_q[23:22]}) begin
        end
    end

endmodule
