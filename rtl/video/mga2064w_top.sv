// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P1E top-level: Matrox Millennium MGA-2064W PCI graphics controller
// (00:09.0, 102B:0519 Rev 0x01, Class 0x030000) & TI TVP3026 220 MHz RAMDAC.
// Reference: Matrox MGA-2064W Developer Specification (10470-MS-0300),
//            TI TVP3026 Data Manual (SLAS098B).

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

    import mga2064w_00_pkg::*;

    // -------------------------------------------------------------------------
    // PCI Configuration Space (1 M10K shadow + minimal live decode FFs)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [31:0] pci_cfg_ram [0:31];
    logic        cfg_init_done_q, cfg_pend_q;
    logic [4:0]  cfg_init_idx_q;
    logic        cfg_wr_en;
    logic [4:0]  cfg_wr_addr;
    logic [31:0] cfg_wr_data, cfg_rd_q;

    always_ff @(posedge clk_cpu) begin
        if (cfg_wr_en) pci_cfg_ram[cfg_wr_addr] <= cfg_wr_data;
        if (!cfg_pend_q) cfg_rd_q <= pci_cfg_ram[pci_m2t.addr[6:2]];
    end

    logic        pci_mem_en_q;  // PCI_CMD[1]
    logic [17:0] bar0_q;        // MGABASE1: 16 KB non-prefetchable [31:14]
    logic [8:0]  bar1_q;        // MGABASE2: 8 MB prefetchable [31:23]
    logic [15:0] rombase_q;     // ROMBASE: 64 KB [31:16]
    logic        rom_en_q;      // ROMBASE[0]
    logic        opt_biosen_q;  // OPTION[30] (reset 1)
    logic        opt_vgaen_q;   // OPTION[8]  (reset 1)
    logic [13:0] mga_index_q;   // 0x44 MGA_INDEX

    // HSTREG registers (0x1E10..0x1E54)
    logic        vsyncpen_q, vlinepen_q;
    logic        vsyncien_q, vlineien_q;
    logic        vsync_prev_q, vline_prev_q;
    logic [1:0]  opmode_dma_q;
    logic        opmode_wr_pulse_q;
    logic        soft_rst_q;

    // Submodule interconnect wires
    logic        disp_de_cpu, disp_vsync_cpu, disp_vline_cpu;
    logic [11:0] disp_vcount_cpu;
    scan_cfg_t   scan_cfg;
    logic        ega_pal_wr;
    logic [3:0]  ega_pal_addr;
    logic [5:0]  ega_pal_data;
    logic        cur_pal_wr;
    logic [1:0]  cur_pal_addr;
    logic [23:0] cur_pal_data;

    logic [11:0] vga_font_addr;
    logic [7:0]  vga_font_data;
    logic [7:0]  vga_lut_r_addr, vga_lut_g_addr, vga_lut_b_addr;
    logic [7:0]  vga_lut_r_data, vga_lut_g_data, vga_lut_b_data;
    logic [8:0]  vga_cur_addr;
    logic [7:0]  vga_cur_p0_data, vga_cur_p1_data;

    logic        vmem_ram_en;
    logic [1:0]  vmem_win_mode;
    logic        vga_mgamode;
    logic        vga_io_color_sel;

    logic        vga_io_valid, vga_io_we, vga_io_ready;
    logic [6:0]  vga_io_port;
    logic [7:0]  vga_io_wdata, vga_io_rdata;

    logic        dac_valid, dac_we, dac_ready;
    logic [3:0]  dac_addr;
    logic [7:0]  dac_wdata, dac_rdata;

    logic        vmem_valid, vmem_we, vmem_direct, vmem_is_vbe, vmem_ready;
    logic [22:0] vmem_addr;
    logic [31:0] vmem_wdata, vmem_rdata;
    logic [3:0]  vmem_be;

    logic        storm_wr_valid, storm_wr_is_dmawin, storm_wr_exec, storm_wr_ready;
    logic [5:0]  storm_wr_reg;
    logic [31:0] storm_wr_data;
    logic        idump_rd_valid, idump_rd_ready;
    logic [31:0] idump_rd_data;
    logic [5:0]  bfifo_free;
    logic        bfifo_full, bfifo_empty, dwg_busy;

    ddr3_req_t   vga_ddr_req, storm_ddr_req;
    ddr3_rsp_t   vga_ddr_rsp, storm_ddr_rsp;

    function automatic logic addr_in_vga_win(
        input logic [31:0] addr,
        input logic [1:0]  wmode,
        input logic        mgamode
    );
        if (addr[31:17] != 15'h0005) return 1'b0;
        if (mgamode) return (addr[16] == 1'b0);
        case (wmode)
            2'b00: return 1'b1;
            2'b01: return (addr[16] == 1'b0);
            2'b10: return (addr[16:15] == 2'b10);
            2'b11: return (addr[16:15] == 2'b11);
        endcase
    endfunction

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

    // -------------------------------------------------------------------------
    // PCI Target & ISA Address Decode (Priority: ROMBASE > MGABASE1 > 0xA0000 > MGABASE2)
    // -------------------------------------------------------------------------
    logic pci_cfg_hit, pci_cfg_mgadata_hit;
    logic pci_mem_en;
    logic rom_hit, bar0_hit, vga_pci_hit, bar1_hit;
    logic sel_rom, sel_bar0, sel_vga_pci, sel_bar1;
    logic pci_io_vga_hit;

    assign pci_cfg_hit         = pci_m2t.valid && (pci_m2t.space == PCI_CFG) && (pci_m2t.bdf == PCI_BDF_MATROX);
    assign pci_cfg_mgadata_hit = pci_cfg_hit && (pci_m2t.addr[7:2] == 6'h12);
    assign pci_mem_en          = pci_mem_en_q;

    assign rom_hit     = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && pci_mem_en &&
                         rom_en_q && opt_biosen_q && (rombase_q != 16'd0) &&
                         (pci_m2t.addr[31:16] == rombase_q);
    assign bar0_hit    = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && pci_mem_en &&
                         (bar0_q != 18'd0) && (pci_m2t.addr[31:14] == bar0_q);
    assign vga_pci_hit = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && opt_vgaen_q &&
                         vmem_ram_en && addr_in_vga_win(pci_m2t.addr, vmem_win_mode, vga_mgamode);
    assign bar1_hit    = pci_m2t.valid && (pci_m2t.space == PCI_MEM) && pci_mem_en &&
                         (bar1_q != 9'd0) && (pci_m2t.addr[31:23] == bar1_q);

    assign sel_rom     = rom_hit;
    assign sel_bar0    = !rom_hit && bar0_hit;
    assign sel_vga_pci = !rom_hit && !bar0_hit && vga_pci_hit;
    assign sel_bar1    = !rom_hit && !bar0_hit && !vga_pci_hit && bar1_hit;

    // Honor MISC[0] (IOAS) for 0x3Bx vs 0x3Dx while keeping 0x3Cx and 0x3DE..0x3DF active
    wire pci_io_3bx = (pci_m2t.addr[15:4] == 12'h03B) && !vga_io_color_sel;
    wire pci_io_3cx = (pci_m2t.addr[15:4] == 12'h03C);
    wire pci_io_3dx = (pci_m2t.addr[15:4] == 12'h03D) && (vga_io_color_sel || (pci_m2t.addr[3:1] == 3'b111));
    assign pci_io_vga_hit = pci_m2t.valid && (pci_m2t.space == PCI_IO) && opt_vgaen_q &&
                            (pci_io_3bx || pci_io_3cx || pci_io_3dx);

    logic isa_io_hit, isa_mem_hit;
    wire isa_io_3bx = (isa_req.addr[15:4] == 12'h03B) && !vga_io_color_sel;
    wire isa_io_3cx = (isa_req.addr[15:4] == 12'h03C);
    wire isa_io_3dx = (isa_req.addr[15:4] == 12'h03D) && (vga_io_color_sel || (isa_req.addr[3:1] == 3'b111));
    assign isa_io_hit  = opt_vgaen_q && !isa_req.aen && (isa_req.ior || isa_req.iow) &&
                         (isa_io_3bx || isa_io_3cx || isa_io_3dx);
    assign isa_mem_hit = opt_vgaen_q && !isa_req.aen && (isa_req.memr || isa_req.memw) &&
                         vmem_ram_en && addr_in_vga_win({8'd0, isa_req.addr}, vmem_win_mode, vga_mgamode);

    logic        mgab1_valid, mgab1_we;
    logic [13:0] mgab1_off;
    logic [31:0] mgab1_wdata;
    logic [3:0]  mgab1_be;

    assign mgab1_valid = sel_bar0 || pci_cfg_mgadata_hit;
    assign mgab1_we    = pci_m2t.we;
    assign mgab1_off   = (pci_m2t.space == PCI_CFG) ? mga_index_q : pci_m2t.addr[13:0];
    assign mgab1_wdata = pci_m2t.wdata;
    assign mgab1_be    = pci_m2t.be;

    logic mgab1_is_dmawin, mgab1_is_dwgreg, mgab1_is_hstreg, mgab1_is_vgareg, mgab1_is_dac;
    assign mgab1_is_dmawin = !mgab1_off[13] && (mgab1_off[12:10] != 3'b111); // 0x0000..0x1BFF
    assign mgab1_is_dwgreg = (mgab1_off[13:9] == 5'h0E);                      // 0x1C00..0x1DFF
    assign mgab1_is_hstreg = (mgab1_off[13:8] == 6'h1E);                      // 0x1E00..0x1EFF
    assign mgab1_is_vgareg = (mgab1_off[13:4] == 10'h1FB) || (mgab1_off[13:5] == 9'h0FE); // 0x1FB0..0x1FDF
    assign mgab1_is_dac    = (mgab1_off[13:4] == 10'h3C0);                    // 0x3C00..0x3C0F

    // -------------------------------------------------------------------------
    // Byte-Lane Sequencer for VGA I/O & TVP3026 Direct Registers
    // (Uses steady bus addr/wdata/be while !ready -> zero duplicate payload FFs)
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        BS_IDLE = 2'd0,
        BS_RUN  = 2'd1,
        BS_DONE = 2'd2
    } bseq_st_e;

    bseq_st_e    bs_st_q;
    logic        bs_src_isa_q;
    logic        bs_is_dac_q;
    logic        bs_we_q;
    logic [3:0]  bs_be_q;
    logic [6:0]  bs_base_q;
    logic [31:0] bs_wdata_q;
    logic [1:0]  bs_lane_q;
    logic [31:0] bs_rdata_q;

    logic        pci_wants_bseq, isa_wants_bseq;
    logic [3:0]  bs_cur_be;
    logic        bs_cur_we;
    logic [31:0] bs_cur_wdata;
    logic [6:0]  bs_cur_base;

    assign pci_wants_bseq = (mgab1_valid && (mgab1_is_vgareg || mgab1_is_dac)) || pci_io_vga_hit;
    assign isa_wants_bseq = isa_io_hit;

    always_comb begin
        logic       use_isa;
        logic [6:0] raw_base;
        use_isa      = !pci_wants_bseq && isa_wants_bseq;
        bs_cur_be    = use_isa ? isa_req.be    : pci_m2t.be;
        bs_cur_we    = use_isa ? isa_req.iow   : pci_m2t.we;
        bs_cur_wdata = use_isa ? isa_req.wdata : pci_m2t.wdata;
        raw_base     = use_isa ? isa_req.addr[6:0] :
                       (mgab1_valid ? mgab1_off[6:0] : pci_m2t.addr[6:0]);
        if (!use_isa && mgab1_valid && mgab1_is_dac)
            bs_cur_base = {3'd0, raw_base[3:0]};
        else
            bs_cur_base = {(raw_base[6:4] - 3'b011), raw_base[3:0]};

        vga_io_valid = (bs_st_q == BS_RUN) && !bs_is_dac_q;
        vga_io_we    = bs_we_q;
        vga_io_port  = {bs_base_q[6:2], bs_lane_q};
        vga_io_wdata = bs_wdata_q[bs_lane_q*8 +: 8];

        dac_valid    = (bs_st_q == BS_RUN) && bs_is_dac_q;
        dac_we       = bs_we_q;
        dac_addr     = {bs_base_q[3:2], bs_lane_q};
        dac_wdata    = bs_wdata_q[bs_lane_q*8 +: 8];
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            bs_st_q      <= BS_IDLE;
            bs_src_isa_q <= 1'b0;
            bs_is_dac_q  <= 1'b0;
            bs_we_q      <= 1'b0;
            bs_be_q      <= 4'h0;
            bs_base_q    <= 7'd0;
            bs_wdata_q   <= 32'd0;
            bs_lane_q    <= 2'd0;
            bs_rdata_q   <= 32'd0;
        end else if (pci_ce) begin
            case (bs_st_q)
                BS_IDLE: begin
                    if (pci_wants_bseq || isa_wants_bseq) begin
                        bs_src_isa_q <= !pci_wants_bseq;
                        bs_is_dac_q  <= pci_wants_bseq && mgab1_valid && mgab1_is_dac;
                        bs_we_q      <= bs_cur_we;
                        bs_be_q      <= bs_cur_be;
                        bs_base_q    <= bs_cur_base;
                        bs_wdata_q   <= bs_cur_wdata;
                        if (bs_cur_be == 4'b0000) bs_st_q <= BS_DONE;
                        else begin
                            if (bs_cur_be[0])      bs_lane_q <= 2'd0;
                            else if (bs_cur_be[1]) bs_lane_q <= 2'd1;
                            else if (bs_cur_be[2]) bs_lane_q <= 2'd2;
                            else                   bs_lane_q <= 2'd3;
                            bs_st_q <= BS_RUN;
                        end
                    end
                end
                BS_RUN: begin
                    if (bs_is_dac_q ? dac_ready : vga_io_ready) begin
                        if (!bs_we_q)
                            bs_rdata_q[{bs_lane_q, 3'b000} +: 8] <= bs_is_dac_q ? dac_rdata : vga_io_rdata;
                        if ((bs_lane_q < 2'd1) && bs_be_q[1])      bs_lane_q <= 2'd1;
                        else if ((bs_lane_q < 2'd2) && bs_be_q[2]) bs_lane_q <= 2'd2;
                        else if ((bs_lane_q < 2'd3) && bs_be_q[3]) bs_lane_q <= 2'd3;
                        else                                       bs_st_q   <= BS_DONE;
                    end
                end
                default: bs_st_q <= BS_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // VBE Option ROM ioctl Downloader (index == 8'h40 -> shared vmem engine)
    // -------------------------------------------------------------------------
    logic        vbe_pend_q;
    logic [14:0] vbe_addr_q; // [15:1] word address
    logic [15:0] vbe_data_q;
    assign vbe_wait = vbe_pend_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            vbe_pend_q <= 1'b0;
            vbe_addr_q <= 15'd0;
            vbe_data_q <= 16'd0;
        end else if (vbe_pend_q) begin
            if (vmem_ready) vbe_pend_q <= 1'b0;
        end else if (vbe_ioctl.download && (vbe_ioctl.index == 8'h40) && vbe_ioctl.wr) begin
            vbe_pend_q <= 1'b1;
            vbe_addr_q <= vbe_ioctl.addr[15:1];
            vbe_data_q <= vbe_ioctl.dout;
        end
    end

    // 2-Way Priority-2 DDR3 Draw Arbiter (0 = vbe/host/vga_dac > 1 = storm)
    logic       arb_locked_q;
    logic       arb_is_rd_q;
    logic       arb_owner_q;
    logic [3:0] arb_rem_q;
    logic       arb_sel;

    always_comb begin
        arb_sel       = arb_locked_q ? arb_owner_q : !vga_ddr_req.valid;
        ddr3_draw_req = arb_sel ? storm_ddr_req : vga_ddr_req;
        if (arb_locked_q && arb_is_rd_q) ddr3_draw_req.valid = 1'b0;
    end

    always_comb begin
        logic req_rdy;
        req_rdy       = ddr3_draw_rsp.ready && !(arb_locked_q && arb_is_rd_q);
        vga_ddr_rsp   = DDR3_RSP_IDLE; vga_ddr_rsp.rdata   = ddr3_draw_rsp.rdata;
        storm_ddr_rsp = DDR3_RSP_IDLE; storm_ddr_rsp.rdata = ddr3_draw_rsp.rdata;

        vga_ddr_rsp.ready   = req_rdy && !arb_sel;
        storm_ddr_rsp.ready = req_rdy &&  arb_sel;

        if (ddr3_draw_rsp.rvalid && arb_locked_q && arb_is_rd_q) begin
            vga_ddr_rsp.rvalid   = !arb_owner_q;
            storm_ddr_rsp.rvalid =  arb_owner_q;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            arb_locked_q <= 1'b0;
            arb_is_rd_q  <= 1'b0;
            arb_owner_q  <= 1'b0;
            arb_rem_q    <= 4'd0;
        end else if (!arb_locked_q) begin
            if (ddr3_draw_req.valid && ddr3_draw_rsp.ready) begin
                if (ddr3_draw_req.we) begin
                    if (ddr3_draw_req.burstcnt[3:0] > 4'd1) begin
                        arb_locked_q <= 1'b1;
                        arb_is_rd_q  <= 1'b0;
                        arb_owner_q  <= arb_sel;
                        arb_rem_q    <= ddr3_draw_req.burstcnt[3:0] - 4'd1;
                    end
                end else begin
                    arb_locked_q <= 1'b1;
                    arb_is_rd_q  <= 1'b1;
                    arb_owner_q  <= arb_sel;
                    arb_rem_q    <= (ddr3_draw_req.burstcnt[3:0] == 4'd0) ? 4'd1 : ddr3_draw_req.burstcnt[3:0];
                end
            end
        end else if (!arb_is_rd_q) begin
            if (ddr3_draw_req.valid && ddr3_draw_rsp.ready) begin
                arb_rem_q <= arb_rem_q - 4'd1;
                if (arb_rem_q == 4'd1) arb_locked_q <= 1'b0;
            end
        end else begin
            if (ddr3_draw_rsp.rvalid) begin
                arb_rem_q <= arb_rem_q - 4'd1;
                if (arb_rem_q == 4'd1) arb_locked_q <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // PCI Config M10K Write/Init & HSTREG Sequential Updates
    // -------------------------------------------------------------------------
    logic        pci_cfg_std_hit, pci_cfg_std_lo;
    logic [31:0] cfg_merged_wv, cfg_masked_wv;
    logic        cfg_reg_writable;

    assign pci_cfg_std_hit = pci_cfg_hit && !pci_cfg_mgadata_hit;
    assign pci_cfg_std_lo  = pci_cfg_std_hit && !pci_m2t.addr[7];
    assign cfg_merged_wv   = merge_be32(cfg_rd_q, pci_m2t.wdata, pci_m2t.be);

    always_comb begin
        cfg_reg_writable = 1'b0;
        cfg_masked_wv    = cfg_merged_wv;
        case (pci_m2t.addr[6:2])
            5'h01: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {16'h0280, 6'd0, cfg_merged_wv[9:0]}; end
            5'h03: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {16'h0000, cfg_merged_wv[15:0]}; end
            5'h04: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {cfg_merged_wv[31:14], 14'd0}; end
            5'h05: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {cfg_merged_wv[31:23], 19'd0, 4'b1000}; end
            5'h0C: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {cfg_merged_wv[31:16], 15'd0, cfg_merged_wv[0]}; end
            5'h0F: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {16'h0000, 8'h01, cfg_merged_wv[7:0]}; end
            5'h10: begin cfg_reg_writable = 1'b1; cfg_masked_wv = cfg_merged_wv; end
            5'h11: begin cfg_reg_writable = 1'b1; cfg_masked_wv = {18'd0, cfg_merged_wv[13:0]}; end
            default: ;
        endcase

        cfg_wr_en   = 1'b0;
        cfg_wr_addr = pci_m2t.addr[6:2];
        cfg_wr_data = cfg_masked_wv;
        if (!cfg_init_done_q) begin
            cfg_wr_en   = 1'b1;
            cfg_wr_addr = cfg_init_idx_q;
            case (cfg_init_idx_q)
                5'h00:   cfg_wr_data = {PCI_DID_MGA2064W, PCI_VID_MATROX};
                5'h01:   cfg_wr_data = 32'h0280_0000;
                5'h02:   cfg_wr_data = 32'h0300_0001;
                5'h05:   cfg_wr_data = 32'h0000_0008;
                5'h0F:   cfg_wr_data = 32'h0000_0100;
                5'h10:   cfg_wr_data = 32'h402C_1100;
                default: cfg_wr_data = 32'd0;
            endcase
        end else if (pci_ce && cfg_pend_q && pci_cfg_std_lo && pci_m2t.we && cfg_reg_writable) begin
            cfg_wr_en = 1'b1;
        end
    end

    always_ff @(posedge clk_cpu) begin
        opmode_wr_pulse_q <= 1'b0;
        soft_rst_q        <= 1'b0;

        if (rst) begin
            cfg_init_done_q <= 1'b0;
            cfg_init_idx_q  <= 5'd0;
            cfg_pend_q      <= 1'b0;

            pci_mem_en_q    <= 1'b0;
            bar0_q          <= 18'd0;
            bar1_q          <= 9'd0;
            rombase_q       <= 16'd0;
            rom_en_q        <= 1'b0;
            opt_biosen_q    <= 1'b1;
            opt_vgaen_q     <= 1'b1;
            mga_index_q     <= 14'd0;

            vsyncpen_q      <= 1'b0;
            vlinepen_q      <= 1'b0;
            vsyncien_q      <= 1'b0;
            vlineien_q      <= 1'b0;
            vsync_prev_q    <= 1'b0;
            vline_prev_q    <= 1'b0;
            opmode_dma_q    <= 2'd0;
        end else begin
            vsync_prev_q <= disp_vsync_cpu;
            vline_prev_q <= disp_vline_cpu;
            if (disp_vsync_cpu && !vsync_prev_q) vsyncpen_q <= 1'b1;
            if (disp_vline_cpu && !vline_prev_q) vlinepen_q <= 1'b1;

            if (!cfg_init_done_q) begin
                if (cfg_init_idx_q == 5'd31) cfg_init_done_q <= 1'b1;
                else cfg_init_idx_q <= cfg_init_idx_q + 5'd1;
            end else if (pci_ce) begin
                if (cfg_pend_q) begin
                    cfg_pend_q <= 1'b0;
                    if (pci_cfg_std_lo && pci_m2t.we) begin
                        case (pci_m2t.addr[6:2])
                            5'h01: pci_mem_en_q <= cfg_masked_wv[1];
                            5'h04: bar0_q       <= cfg_masked_wv[31:14];
                            5'h05: bar1_q       <= cfg_masked_wv[31:23];
                            5'h0C: begin rombase_q <= cfg_masked_wv[31:16]; rom_en_q <= cfg_masked_wv[0]; end
                            5'h10: begin opt_biosen_q <= cfg_masked_wv[30]; opt_vgaen_q <= cfg_masked_wv[8]; end
                            5'h11: mga_index_q  <= cfg_masked_wv[13:0];
                            default: ;
                        endcase
                    end
                end else if (pci_cfg_std_lo) begin
                    cfg_pend_q <= 1'b1;
                end

                if (mgab1_valid && mgab1_we && mgab1_is_hstreg) begin
                    case (mgab1_off[7:2])
                        6'h06: begin
                            if (mgab1_wdata[4]) vsyncpen_q <= 1'b0;
                            if (mgab1_wdata[5]) vlinepen_q <= 1'b0;
                        end
                        6'h07: begin
                            vsyncien_q <= mgab1_wdata[4];
                            vlineien_q <= mgab1_wdata[5];
                        end
                        6'h10: if (mgab1_wdata[0]) soft_rst_q <= 1'b1;
                        6'h15: begin
                            if (mgab1_be[0]) opmode_dma_q <= mgab1_wdata[3:2];
                            opmode_wr_pulse_q <= 1'b1;
                        end
                        default: ;
                    endcase
                end
            end
        end
    end

    assign inta_n = ~((vsyncpen_q && vsyncien_q) || (vlinepen_q && vlineien_q));

    assign storm_wr_valid     = mgab1_valid && mgab1_we && (mgab1_is_dmawin || mgab1_is_dwgreg);
    assign storm_wr_is_dmawin = mgab1_is_dmawin;
    assign storm_wr_exec      = mgab1_off[8];
    assign storm_wr_reg       = mgab1_off[7:2];
    assign storm_wr_data      = mgab1_wdata;
    assign idump_rd_valid     = mgab1_valid && !mgab1_we && mgab1_is_dmawin;

    logic pci_vmem_hit;
    assign pci_vmem_hit = sel_rom || sel_bar1 || sel_vga_pci;

    always_comb begin
        vmem_valid  = vbe_pend_q || pci_vmem_hit || isa_mem_hit;
        vmem_direct = vbe_pend_q || sel_rom || sel_bar1;
        vmem_is_vbe = vbe_pend_q || sel_rom;
        if (vbe_pend_q) begin
            vmem_we    = 1'b1;
            vmem_addr  = {7'd0, vbe_addr_q, 1'b0};
            vmem_wdata = {vbe_data_q, vbe_data_q};
            vmem_be    = vbe_addr_q[0] ? 4'b1100 : 4'b0011;
        end else if (pci_vmem_hit) begin
            vmem_we    = pci_m2t.we && !sel_rom;
            vmem_addr  = sel_bar1 ? pci_m2t.addr[22:0] :
                         sel_rom  ? {7'd0, pci_m2t.addr[15:0]} :
                                    {6'd0, pci_m2t.addr[16:0]};
            vmem_wdata = pci_m2t.wdata;
            vmem_be    = (sel_rom && pci_m2t.we) ? 4'b0000 : pci_m2t.be;
        end else begin
            vmem_we    = isa_req.memw;
            vmem_addr  = {6'd0, isa_req.addr[16:0]};
            vmem_wdata = isa_req.wdata;
            vmem_be    = isa_req.be;
        end
    end

    // Flat 5-way PCI target read mux
    logic [16:0] hstreg_lo;
    logic        mgab1_ready;

    always_comb begin
        logic [2:0] rd_sel;
        hstreg_lo = 17'd0;
        case (mgab1_off[7:2])
            6'h04: hstreg_lo = {7'd0, bfifo_empty, bfifo_full, 2'b00, bfifo_free};
            6'h05: hstreg_lo = {dwg_busy, 7'd0, disp_vsync_cpu, 2'b00, vlinepen_q, vsyncpen_q, 4'd0};
            6'h07: hstreg_lo = {11'd0, vlineien_q, vsyncien_q, 4'd0};
            6'h08: hstreg_lo = {5'd0, disp_vcount_cpu};
            6'h15: hstreg_lo = {13'd0, opmode_dma_q, 2'd0};
            default: ;
        endcase

        mgab1_ready = 1'b1;
        if (mgab1_is_dmawin)
            mgab1_ready = mgab1_we ? storm_wr_ready : (idump_rd_ready || !dwg_busy);
        else if (mgab1_is_dwgreg)
            mgab1_ready = mgab1_we ? storm_wr_ready : 1'b1;
        else if (mgab1_is_vgareg || mgab1_is_dac)
            mgab1_ready = (bs_st_q == BS_DONE) && !bs_src_isa_q;

        rd_sel = 3'd5;
        pci_t2m = PCI_T2M_IDLE;
        if (mgab1_valid) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = mgab1_ready;
            if (mgab1_is_dmawin)                      rd_sel = 3'd3;
            else if (mgab1_is_hstreg)                 rd_sel = 3'd4;
            else if (mgab1_is_vgareg || mgab1_is_dac) rd_sel = 3'd2;
        end else if (pci_cfg_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = cfg_init_done_q && (pci_m2t.addr[7] ? 1'b1 : cfg_pend_q);
            rd_sel         = pci_m2t.addr[7] ? 3'd5 : 3'd0;
        end else if (pci_vmem_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = vmem_ready && !vbe_pend_q;
            rd_sel         = 3'd1;
        end else if (pci_io_vga_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = (bs_st_q == BS_DONE) && !bs_src_isa_q;
            rd_sel         = 3'd2;
        end

        case (rd_sel)
            3'd0:    pci_t2m.rdata = cfg_rd_q;
            3'd1:    pci_t2m.rdata = vmem_rdata;
            3'd2:    pci_t2m.rdata = bs_rdata_q;
            3'd3:    pci_t2m.rdata = idump_rd_data;
            3'd4:    pci_t2m.rdata = {15'd0, hstreg_lo};
            default: pci_t2m.rdata = 32'd0;
        endcase

        isa_rsp = isa_rsp_idle();
        isa_rsp.claim   = isa_io_hit | isa_mem_hit;
        isa_rsp.iochrdy = isa_io_hit ? ((bs_st_q == BS_DONE) && bs_src_isa_q) :
                          isa_mem_hit ? (vmem_ready && !vbe_pend_q && !pci_vmem_hit) : 1'b1;
        isa_rsp.rdata   = isa_io_hit ? bs_rdata_q : vmem_rdata;
    end

    mga2064w_vga_dac u_vga_dac (
        .clk_cpu          (clk_cpu),
        .pci_ce           (pci_ce),
        .clk_vga          (clk_vga),
        .rst              (rst),
        .disp_de_cpu      (disp_de_cpu),
        .disp_vsync_cpu   (disp_vsync_cpu),
        .vga_io_valid     (vga_io_valid),
        .vga_io_we        (vga_io_we),
        .vga_io_port      (vga_io_port),
        .vga_io_wdata     (vga_io_wdata),
        .vga_io_rdata     (vga_io_rdata),
        .vga_io_ready     (vga_io_ready),
        .dac_valid        (dac_valid),
        .dac_we           (dac_we),
        .dac_addr         (dac_addr),
        .dac_wdata        (dac_wdata),
        .dac_rdata        (dac_rdata),
        .dac_ready        (dac_ready),
        .vmem_valid       (vmem_valid),
        .vmem_we          (vmem_we),
        .vmem_direct      (vmem_direct),
        .vmem_is_vbe      (vmem_is_vbe),
        .vmem_addr        (vmem_addr),
        .vmem_wdata       (vmem_wdata),
        .vmem_be          (vmem_be),
        .vmem_rdata       (vmem_rdata),
        .vmem_ready       (vmem_ready),
        .vmem_ram_en      (vmem_ram_en),
        .vmem_win_mode    (vmem_win_mode),
        .vga_mgamode      (vga_mgamode),
        .vga_io_color_sel (vga_io_color_sel),
        .vga_ddr_req      (vga_ddr_req),
        .vga_ddr_rsp      (vga_ddr_rsp),
        .scan_cfg         (scan_cfg),
        .ega_pal_wr       (ega_pal_wr),
        .ega_pal_addr     (ega_pal_addr),
        .ega_pal_data     (ega_pal_data),
        .cur_pal_wr       (cur_pal_wr),
        .cur_pal_addr     (cur_pal_addr),
        .cur_pal_data     (cur_pal_data),
        .vga_font_addr    (vga_font_addr),
        .vga_font_data    (vga_font_data),
        .vga_lut_r_addr   (vga_lut_r_addr),
        .vga_lut_g_addr   (vga_lut_g_addr),
        .vga_lut_b_addr   (vga_lut_b_addr),
        .vga_lut_r_data   (vga_lut_r_data),
        .vga_lut_g_data   (vga_lut_g_data),
        .vga_lut_b_data   (vga_lut_b_data),
        .vga_cur_addr     (vga_cur_addr),
        .vga_cur_p0_data  (vga_cur_p0_data),
        .vga_cur_p1_data  (vga_cur_p1_data)
    );

    mga2064w_scanout u_scanout (
        .clk_cpu         (clk_cpu),
        .clk_vga         (clk_vga),
        .rst             (rst),
        .scan_cfg        (scan_cfg),
        .ega_pal_wr      (ega_pal_wr),
        .ega_pal_addr    (ega_pal_addr),
        .ega_pal_data    (ega_pal_data),
        .cur_pal_wr      (cur_pal_wr),
        .cur_pal_addr    (cur_pal_addr),
        .cur_pal_data    (cur_pal_data),
        .ddr3_scan_req   (ddr3_scan_req),
        .ddr3_scan_rsp   (ddr3_scan_rsp),
        .disp_de_cpu     (disp_de_cpu),
        .disp_vsync_cpu  (disp_vsync_cpu),
        .disp_vline_cpu  (disp_vline_cpu),
        .disp_vcount_cpu (disp_vcount_cpu),
        .vga_font_addr   (vga_font_addr),
        .vga_font_data   (vga_font_data),
        .vga_lut_r_addr  (vga_lut_r_addr),
        .vga_lut_g_addr  (vga_lut_g_addr),
        .vga_lut_b_addr  (vga_lut_b_addr),
        .vga_lut_r_data  (vga_lut_r_data),
        .vga_lut_g_data  (vga_lut_g_data),
        .vga_lut_b_data  (vga_lut_b_data),
        .vga_cur_addr    (vga_cur_addr),
        .vga_cur_p0_data (vga_cur_p0_data),
        .vga_cur_p1_data (vga_cur_p1_data),
        .ce_pixel        (ce_pixel),
        .vga_r           (vga_r),
        .vga_g           (vga_g),
        .vga_b           (vga_b),
        .vga_hs          (vga_hs),
        .vga_vs          (vga_vs),
        .vga_de          (vga_de)
    );

    mga2064w_storm u_storm (
        .clk_cpu           (clk_cpu),
        .pci_ce            (pci_ce),
        .rst               (rst),
        .soft_rst          (soft_rst_q),
        .opmode_dma        (opmode_dma_q),
        .opmode_wr_pulse   (opmode_wr_pulse_q),
        .host_wr_valid     (storm_wr_valid),
        .host_wr_is_dmawin (storm_wr_is_dmawin),
        .host_wr_exec      (storm_wr_exec),
        .host_wr_reg       (storm_wr_reg),
        .host_wr_data      (storm_wr_data),
        .host_wr_ready     (storm_wr_ready),
        .idump_rd_valid    (idump_rd_valid),
        .idump_rd_data     (idump_rd_data),
        .idump_rd_ready    (idump_rd_ready),
        .bfifo_free        (bfifo_free),
        .bfifo_full        (bfifo_full),
        .bfifo_empty       (bfifo_empty),
        .dwg_busy          (dwg_busy),
        .storm_ddr_req     (storm_ddr_req),
        .storm_ddr_rsp     (storm_ddr_rsp)
    );

endmodule
