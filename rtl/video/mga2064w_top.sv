// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1E: Matrox Millennium MGA-2064W & TI TVP3026.

module mga2064w_top
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       pci_ce,
    input  logic       clk_vga,
    input  logic       rst,
    input  rom_ioctl_t vbe_ioctl,      // boot1.rom (index 8'h40) 64 KB VBE ROM download
    output logic       vbe_wait,
    input  pci_m2t_t   pci_m2t,
    output pci_t2m_t   pci_t2m,
    output logic       inta_n,
    input  isa_req_t   isa_req,
    output isa_rsp_t   isa_rsp,
    output ddr3_req_t  ddr3_scan_req,  // Priority-0 TVP3026 dual-line burst scanout
    input  ddr3_rsp_t  ddr3_scan_rsp,
    output ddr3_req_t  ddr3_draw_req,  // Priority-2 STORM 64-bit engine / VGA / VBE ROM
    input  ddr3_rsp_t  ddr3_draw_rsp,
    output logic       ce_pixel,
    output logic [7:0] vga_r,
    output logic [7:0] vga_g,
    output logic [7:0] vga_b,
    output logic       vga_hs,
    output logic       vga_vs,
    output logic       vga_de
);

    logic       cfg_hit;
    logic [9:0] hcnt_q;
    logic [9:0] vcnt_q;
    logic [1:0] pix_div_q;
    logic       pix_ce_q;
    logic       rst_vga_meta1, rst_vga_meta2;

    always_ff @(posedge clk_vga) begin
        rst_vga_meta1 <= rst;
        rst_vga_meta2 <= rst_vga_meta1;
        if (rst_vga_meta2) begin
            pix_div_q <= 2'd0;
            pix_ce_q  <= 1'b0;
            hcnt_q    <= 10'd0;
            vcnt_q    <= 10'd0;
        end else begin
            pix_div_q <= pix_div_q + 2'd1;
            pix_ce_q  <= (pix_div_q == 2'd3);
            if (pix_div_q == 2'd3) begin
                if (hcnt_q == 10'd799) begin
                    hcnt_q <= 10'd0;
                    if (vcnt_q == 10'd524) begin
                        vcnt_q <= 10'd0;
                    end else begin
                        vcnt_q <= vcnt_q + 10'd1;
                    end
                end else begin
                    hcnt_q <= hcnt_q + 10'd1;
                end
            end
        end
    end

    assign cfg_hit = pci_m2t.valid && (pci_m2t.space == PCI_CFG) && (pci_m2t.bdf == PCI_BDF_MATROX);

    always_comb begin
        vbe_wait = 1'b0;
        pci_t2m  = PCI_T2M_IDLE;
        if (cfg_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = 1'b1;
            pci_t2m.rdata  = (pci_m2t.addr[7:2] == 6'd0) ? {PCI_DID_MGA2064W, PCI_VID_MATROX} : 32'h0000_0000;
        end

        inta_n        = 1'b1;
        isa_rsp       = isa_rsp_idle();
        ddr3_scan_req = DDR3_REQ_IDLE;
        ddr3_draw_req = DDR3_REQ_IDLE;

        ce_pixel = pix_ce_q;
        vga_de   = (hcnt_q < 10'd640) && (vcnt_q < 10'd480);
        vga_hs   = ~((hcnt_q >= 10'd656) && (hcnt_q < 10'd752));
        vga_vs   = ~((vcnt_q >= 10'd490) && (vcnt_q < 10'd492));
        vga_r    = vga_de ? hcnt_q[7:0] : 8'h00;
        vga_g    = vga_de ? vcnt_q[7:0] : 8'h00;
        vga_b    = vga_de ? 8'h40       : 8'h00;
    end

endmodule
