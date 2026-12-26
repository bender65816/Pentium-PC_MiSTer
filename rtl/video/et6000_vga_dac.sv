// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Tseng Labs ET6000 IBM VGA + Extended Register Core (KEY unlock, 0x3CD/0x3CB
// independent 4 MB banking, CR21/CR22 BAR1 mirror, CR30..CR3F, SR06/SR07,
// AR16/AR17), 1-cycle 4-plane parallel VGA Planar ALU, 4 KB M10K font cache,
// and Integrated 135 MHz TrueColor CLKDAC (8-slot pixel PLL + MCLK + sprite
// colors + 6/8-bit R/G/B M10K LUTs + 10-bit fractional pixel NCO on clk_vga).
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            Tseng Labs ET4000/W32p Data Book (1994), IBM VGA Technical Reference.

module et6000_vga_dac
    import et6000_pkg::*, et6000_00_pkg::*;
(
    input  logic           clk_cpu,
    input  logic           pci_ce,
    input  logic           clk_vga,
    input  logic           rst,

    input  logic           disp_de_cpu,
    input  logic           disp_vsync_cpu,

    // Live PCI / BAR1 extended config mirrors from et6000_top
    input  logic [7:0]     bar1_hi_i,
    input  logic [7:0]     io_40_i,
    input  logic [7:0]     io_42_i,
    input  logic [7:0]     io_46_i,
    input  logic [7:0]     io_58_i,
    input  logic [5:0]     spr_x_preset_i,
    input  logic [5:0]     spr_y_preset_i,
    input  logic [11:0]    spr_x_i,
    input  logic [11:0]    spr_y_i,

    // Integrated CLKDAC indirect ports (IOBase / CFG + 0x67, 0x68, 0x69)
    input  logic           clkdac_valid,
    input  logic           clkdac_we,
    input  logic [1:0]     clkdac_reg,   // 0=0x67, 1=0x68, 2=0x69
    input  logic [7:0]     clkdac_wdata,
    output logic [7:0]     clkdac_rdata,
    output logic           clkdac_ready,

    // Zero-wait 0x3DA / 0x3BA fast read strobe + VGA I/O ports (0x3B0..0x3DF, 0x217A..0x217B)
    input  logic           fast_3da_clr,
    output logic [7:0]     fast_3da_rdata,

    input  logic           vga_io_valid,
    input  logic           vga_io_we,
    input  logic [6:0]     vga_io_port,  // 0x00..0x2F = 0x3B0..0x3DF, 0x3A..0x3B = 0x217A..0x217B
    input  logic [7:0]     vga_io_wdata,
    output logic [7:0]     vga_io_rdata,
    output logic           vga_io_ready,

    // Uncached VGA planar / banked / MMU / BAR0-fallback / Option ROM memory port
    input  logic           vmem_valid,
    input  logic           vmem_we,
    input  logic           vmem_direct,  // 1 = linear 22-bit VRAM or 16-bit ROM byte addr
    input  logic           vmem_is_rom,  // 1 = Option ROM (0x40_0000..0x40_FFFF)
    input  logic [21:0]    vmem_addr,
    input  logic [31:0]    vmem_wdata,
    input  logic [3:0]     vmem_be,
    output logic [31:0]    vmem_rdata,
    output logic           vmem_ready,

    // Connection to et6000_mdram_ctrl host_mem_* arbiter in et6000_top
    output logic           vga_mem_valid,
    output logic           vga_mem_we,
    output logic           vga_mem_bypass_wc,
    output logic [22:3]    vga_mem_qw_addr,
    output logic [63:0]    vga_mem_wdata,
    output logic [7:0]     vga_mem_be,
    input  logic           vga_mem_ready,
    input  logic           vga_mem_rvalid,
    input  logic [63:0]    vga_mem_rdata,

    // Exported decode / banking / IRQ status
    output logic           vmem_ram_en,
    output logic [1:0]     vmem_win_mode,
    output logic           vga_io_color_sel,
    output logic           vga_a0000_flat_ok,
    output logic [5:0]     wr_bank_o,
    output logic [5:0]     rd_bank_o,
    output logic           bank_flush_pulse,
    output logic           cr36_mmu_en_o,
    output logic           cr36_lin_en_o,
    output logic           sr07_rom_en_o,
    output logic           vblank_irq_o,

    // Scanout configuration & reset-free M10K / MLAB ports
    output et6k_scan_cfg_t scan_cfg,
    output logic           ega_pal_wr,
    output logic [3:0]     ega_pal_addr,
    output logic [5:0]     ega_pal_data,

    input  logic [11:0]    vga_font_addr,
    output logic [7:0]     vga_font_data,
    input  logic [7:0]     vga_lut_r_addr,
    input  logic [7:0]     vga_lut_g_addr,
    input  logic [7:0]     vga_lut_b_addr,
    output logic [7:0]     vga_lut_r_data,
    output logic [7:0]     vga_lut_g_data,
    output logic [7:0]     vga_lut_b_data
);

    // -------------------------------------------------------------------------
    // Reset-free M10K memories:
    //   font_ram       : 4096 x 8  (4 M10Ks, clk_cpu write, clk_vga read)
    //   pal_r/g/b_ram  : 3 x 256x8 (3 M10Ks, clk_cpu write, clk_vga read)
    //   pal_cpu_ram    : 256 x 24  (1 M10K,  clk_cpu read/write)
    //   reg_shadow_ram : 256 x 8   (1 M10K,  clk_cpu read/write)
    //   Total          : 9 M10Ks, 0 async/sync resets on RAM outputs
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [7:0] font_ram [0:4095];
    logic        font_wr_en;
    logic [11:0] font_wr_addr;
    logic [7:0]  font_wr_data;
    logic [7:0]  vga_font_q;

    always_ff @(posedge clk_cpu) begin
        if (font_wr_en) font_ram[font_wr_addr] <= font_wr_data;
    end
    always_ff @(posedge clk_vga) begin
        vga_font_q <= font_ram[vga_font_addr];
    end
    assign vga_font_data = vga_font_q;

    logic [1:0]  io_rd_st_q;
    logic        io_rd_is_clkdac_q;
    logic [7:0]  dac_widx_q, dac_ridx_q, lat_dac_ridx_q, dac_tmp_r_q, dac_tmp_g_q, dac_pixmask_q;

    (* ramstyle = "M10K" *) logic [7:0]  pal_r_ram   [0:255];
    (* ramstyle = "M10K" *) logic [7:0]  pal_g_ram   [0:255];
    (* ramstyle = "M10K" *) logic [7:0]  pal_b_ram   [0:255];
    (* ramstyle = "M10K" *) logic [23:0] pal_cpu_ram [0:255];

    logic        pal_wr_en;
    logic [7:0]  pal_wr_addr, pal_wr_r, pal_wr_g, pal_wr_b;
    logic [23:0] pal_cpu_raw_q, pal_cpu_q;
    logic [7:0]  vga_lut_r_q, vga_lut_g_q, vga_lut_b_q;
    wire  [7:0]  pal_m10k_raddr = (io_rd_st_q == 2'd0) ? dac_ridx_q : lat_dac_ridx_q;

    always_ff @(posedge clk_cpu) begin
        if (pal_wr_en) begin
            pal_r_ram[pal_wr_addr]   <= pal_wr_r;
            pal_g_ram[pal_wr_addr]   <= pal_wr_g;
            pal_b_ram[pal_wr_addr]   <= pal_wr_b;
            pal_cpu_ram[pal_wr_addr] <= {pal_wr_r, pal_wr_g, pal_wr_b};
        end
        pal_cpu_raw_q <= pal_cpu_ram[pal_m10k_raddr];
        pal_cpu_q     <= pal_cpu_raw_q;
    end
    always_ff @(posedge clk_vga) begin
        vga_lut_r_q <= pal_r_ram[vga_lut_r_addr];
        vga_lut_g_q <= pal_g_ram[vga_lut_g_addr];
        vga_lut_b_q <= pal_b_ram[vga_lut_b_addr];
    end
    assign vga_lut_r_data = vga_lut_r_q;
    assign vga_lut_g_data = vga_lut_g_q;
    assign vga_lut_b_data = vga_lut_b_q;

    // 256 x 8 reset-free M10K indirect shadow RAM:
    //   0x00..0x3F : CRTC CR00..CR3F
    //   0x40..0x47 : SEQ  SR00..SR07
    //   0x50..0x5F : GC   GR00..GR0F
    //   0x60..0x7F : ATTR AR00..AR1F
    //   0x80..0xFF : W32p sprite / scratch shadow
    (* ramstyle = "M10K" *) logic [7:0] reg_shadow_ram [0:255];
    logic       shd_init_done_q;
    logic [7:0] shd_init_idx_q;
    logic       shd_wr_en;
    logic [7:0] shd_wr_addr, shd_wr_data, shd_rd_addr_comb, lat_shd_raddr_q, shd_raw_q, shd_rd_q;
    wire  [7:0] shd_m10k_raddr = (io_rd_st_q == 2'd0) ? shd_rd_addr_comb : lat_shd_raddr_q;

    always_ff @(posedge clk_cpu) begin
        if (shd_wr_en) reg_shadow_ram[shd_wr_addr] <= shd_wr_data;
        shd_raw_q <= reg_shadow_ram[shd_m10k_raddr];
        shd_rd_q  <= shd_raw_q;
    end

    // -------------------------------------------------------------------------
    // Live IBM VGA, Tseng Extended, and Integrated CLKDAC Control Registers
    // -------------------------------------------------------------------------
    logic [7:0] misc_q;
    logic [1:0] fc_q;          // Feature Control [1:0]; bits [7:2] read 0 (PCI + 135 MHz strap)
    logic [7:0] port_3bf_q;    // Hercules compat / KEY arm
    logic [7:0] port_3d8_q;    // Display Mode Control / KEY lock-unlock
    logic       tseng_key_q;   // 1 = extended CR30..3F, SR06..07, AR16..17 writable
    logic [7:0] port_3cb_q;    // Extended bank select [5:4]
    logic [7:0] port_3cd_q;    // Segment bank select [3:0]

    logic [5:0] crtc_idx_q;
    logic [2:0] seq_idx_q;
    logic [3:0] gc_idx_q;
    logic [4:0] attr_idx_q;
    logic       attr_pas_q, attr_ff_q;
    logic [7:0] spr_217a_idx_q;
    logic       spr_217b_en_q;

    logic [5:0] sr01_q;        // Full SR01 [5:0] (bit5=screen_off, bit3=div2, bit0=dot8)
    logic [3:0] sr02_q;
    logic [5:0] sr03_q;
    logic [3:0] sr04_q;        // [3]=chain4, [2]=oe_dis, [1]=ext_mem
    logic [7:0] sr06_q;
    logic [7:0] sr07_q;        // Reset 8'hBC (bits [5,3]=11 legacy C0000 ROM enable)

    logic [3:0] gr00_q, gr01_q, gr02_q, gr06_q, gr07_q;
    logic [4:0] gr03_q;
    logic [1:0] gr04_q;
    logic [6:0] gr05_q;        // [6]=256shift, [5]=cga_shift2, [4]=host_oe, [3]=rmode, [1:0]=wmode
    logic [7:0] gr08_q;

    logic [7:0] ar10_q;
    logic [3:0] ar12_q;        // Color Plane Enable (reset 4'hF)
    logic [3:0] ar13_q;
    logic [3:0] ar14_q;
    logic [7:0] ar16_q;        // [7]=hires_bypass, [5:4]=BytesPerPixel-1
    logic [7:0] ar17_q;

    logic [7:0] cr00_q, cr01_q, cr04_q, cr06_q, cr07_q;
    logic [6:0] cr08_q;
    logic [4:0] cr05_q, cr0b_q;
    logic [5:0] cr0a_q;
    logic [7:0] cr09_q, cr0c_q, cr0d_q, cr0e_q, cr0f_q;
    logic [7:0] cr10_q, cr12_q, cr13_q, cr14_q, cr17_q, cr18_q;
    logic [7:0] cr11_q;        // [7]=protect, [5]=irq_dis, [4]=irq_clr_n, [3:0]=vse

    logic [7:0] cr30_q, cr31_q, cr32_q, cr33_q, cr34_q, cr35_q, cr36_q, cr37_q, cr3f_q;

    logic        vsync_prev_q, vblank_irq_pend_q;

    // VGA DAC + 4-read 0x3C6 hidden command + Integrated CLKDAC (0x67/0x68/0x69)
    logic [1:0]  dac_wphase_q, dac_rphase_q;
    logic        dac_state_q;
    logic [2:0]  dac_cmd_cnt_q;
    logic [7:0]  hidden_dac_cmd_q;

    logic [3:0]  clkdac_idx_q;
    logic        clkdac_phase_q;
    logic [7:0]  clkdac_m_q [0:7]; // Byte 0 (M_reg) for DCLK0..DCLK7
    logic [7:0]  clkdac_n_q [0:7]; // Byte 1 (N_reg) for DCLK0..DCLK7
    logic [7:0]  clkdac_08_q;      // [7] = 8-bit DAC LUT mode
    logic [5:0]  clkdac_spr_c0_q;  // 0x09 byte 0: {R[1:0], G[1:0], B[1:0]}
    logic [5:0]  clkdac_spr_c1_q;  // 0x09 byte 1: {R[1:0], G[1:0], B[1:0]}
    logic [7:0]  clkdac_mclk_m_q;  // 0x0A byte 0 (reset 8'h25)
    logic [7:0]  clkdac_mclk_n_q;  // 0x0A byte 1 (reset 8'h21 -> 93.07 MHz, &0xF800==0x2000)
    logic [7:0]  clkdac_0d_q, clkdac_0e_q;

    wire dac_mode8 = io_58_i[0] | clkdac_08_q[7] | hidden_dac_cmd_q[1];

    // -------------------------------------------------------------------------
    // Zero-DSP 18-Cycle Restoring Divider for 108.0 MHz Fractional Pixel NCO
    //   f_pclk = 14.31818 MHz * (M_reg[6:0] + 2) / ((N_reg[4:0] + 2) * 2^N_reg[6:5] * (SR01[3]?2:1))
    //   step   = round(f_pclk / 108.0 MHz * 1024)
    //          = round((543 * M * 2 / N1) >> (3 + N2 + SR01[3]))  [55 ppm accuracy, 0 DSPs!]
    // -------------------------------------------------------------------------
    logic [9:0]  pix_clk_step_q;
    logic        pix_clk_full_q;
    logic        pll_calc_trig_q, pll_prep_q;
    logic [6:0]  pll_m_lat_q;
    logic [7:0]  pll_n_lat_q;
    logic        pll_div_busy_q;
    logic [4:0]  pll_div_cnt_q;
    logic [5:0]  pll_div_den_q;
    logic [2:0]  pll_div_sh_q;
    logic [6:0]  pll_div_rem_q;
    logic [17:0] pll_div_quot_q;

    wire [2:0] active_clk_sel = {cr34_q[1], misc_q[3:2]};
    logic [17:0] pll_num_init;
    logic [5:0]  pll_den_init;
    logic [2:0]  pll_sh_init;

    always_comb begin
        logic [7:0]  m_val;
        logic [17:0] m_543;
        m_val        = {1'b0, pll_m_lat_q} + 8'd2;
        // 543 * m_val = (m_val << 9) + (m_val << 5) - m_val
        m_543        = {1'b0, m_val, 9'd0} + {5'd0, m_val, 5'd0} - {10'd0, m_val};
        pll_num_init = {m_543[16:0], 1'b0}; // * 2 for pre-shift rounding bit
        pll_den_init = {1'b0, pll_n_lat_q[4:0]} + 6'd2;
        pll_sh_init  = 3'd2 + {1'b0, pll_n_lat_q[6:5]} + {2'd0, sr01_q[3]};
        if (m_543[17] || pll_n_lat_q[7]) begin end
    end

    // -------------------------------------------------------------------------
    // Register I/O Read/Write Muxing
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        RDSRC_IMM = 2'd0,
        RDSRC_SHD = 2'd1,
        RDSRC_PAL = 2'd2
    } rd_src_e;

    rd_src_e    io_rd_src_q;
    logic [1:0] io_rd_pal_ch_q;
    logic [7:0] io_rd_imm_q;

    function automatic logic [7:0] dac_scale_in(input logic [7:0] v, input logic mode8);
        return mode8 ? v : {v[5:0], v[5:4]};
    endfunction

    function automatic logic [7:0] dac_scale_out(input logic [7:0] v, input logic mode8);
        return mode8 ? v : {2'b00, v[7:2]};
    endfunction

    function automatic logic [7:0] shd_por_default(input logic [7:0] idx);
        case (idx)
            // CRTC defaults (Mode 03h + ET6000 4 MB MDRAM straps)
            8'h00: return 8'd95;
            8'h01: return 8'd79;
            8'h04: return 8'd82;
            8'h05: return 8'h12;
            8'h06: return 8'hBF;
            8'h07: return 8'h1F;
            8'h09: return 8'h4F;
            8'h0A: return 8'h0D;
            8'h0B: return 8'h0E;
            8'h10: return 8'h9C;
            8'h11: return 8'h9E;
            8'h12: return 8'h8F;
            8'h13: return 8'd40;
            8'h14: return 8'h1F;
            8'h17: return 8'hA3;
            8'h18: return 8'hFF;
            8'h32: return 8'h80;
            8'h34: return 8'h08;
            8'h36: return 8'h53;
            8'h37: return 8'h83;
            // SEQ defaults (0x40..0x47)
            8'h40: return 8'h03;
            8'h41: return 8'h21;
            8'h42: return 8'h0F;
            8'h44: return 8'h02;
            8'h47: return 8'hBC;
            // GC defaults (0x50..0x58)
            8'h55: return 8'h10;
            8'h56: return 8'h0E;
            8'h57: return 8'h0F;
            8'h58: return 8'hFF;
            // ATTR defaults (0x60..0x77)
            8'h70: return 8'h0C;
            8'h72: return 8'h0F;
            8'h73: return 8'h08;
            default: return (idx >= 8'h60 && idx <= 8'h6F) ? {4'd0, idx[3:0]} : 8'h00;
        endcase
    endfunction

    always_comb begin
        if (vga_io_port == 7'h3B) begin
            shd_rd_addr_comb = {1'b1, spr_217a_idx_q[6:0]};
        end else if ((vga_io_port == 7'h10) || (vga_io_port == 7'h11)) begin
            shd_rd_addr_comb = {3'b011, attr_idx_q};
        end else if (vga_io_port == 7'h15) begin
            shd_rd_addr_comb = {5'b01000, seq_idx_q};
        end else if (vga_io_port == 7'h1F) begin
            shd_rd_addr_comb = {4'b0101, gc_idx_q};
        end else begin
            shd_rd_addr_comb = {2'b00, crtc_idx_q};
        end
    end

    wire cr_low_prot  = cr11_q[7] && (crtc_idx_q < 6'h08) && (crtc_idx_q != 6'h07);
    wire cr_35_prot   = cr11_q[7] && (crtc_idx_q == 6'h35);
    // Per Tseng ET4000/W32p & ET6000 spec (and retail BIOS VBE 4F07h!), CR33
    // (Extended Start/Cursor Addr) & CR35 (Vertical Overflow) are NOT KEY-locked!
    wire cr_ext_lock  = !tseng_key_q && (crtc_idx_q >= 6'h30) &&
                        (crtc_idx_q != 6'h33) && (crtc_idx_q != 6'h35);
    wire sr_ext_lock  = !tseng_key_q && (seq_idx_q >= 3'd6);
    wire ar_ext_lock  = !tseng_key_q && ((attr_idx_q == 5'h16) || (attr_idx_q == 5'h17));

    always_comb begin
        logic wr_fire;
        wr_fire = shd_init_done_q && pci_ce && !rst && (io_rd_st_q == 2'd0) && !clkdac_valid;

        pal_wr_en   = wr_fire && vga_io_valid && vga_io_we &&
                      (vga_io_port == 7'h19) && (dac_wphase_q == 2'd2);
        pal_wr_addr = dac_widx_q;
        pal_wr_r    = dac_tmp_r_q;
        pal_wr_g    = dac_tmp_g_q;
        pal_wr_b    = dac_scale_in(vga_io_wdata, dac_mode8);

        shd_wr_en   = 1'b0;
        shd_wr_addr = shd_rd_addr_comb;
        shd_wr_data = vga_io_wdata;
        if (!shd_init_done_q) begin
            shd_wr_en   = 1'b1;
            shd_wr_addr = shd_init_idx_q;
            shd_wr_data = shd_por_default(shd_init_idx_q);
        end else if (wr_fire && vga_io_valid && vga_io_we) begin
            case (vga_io_port)
                7'h10: shd_wr_en = attr_ff_q && !ar_ext_lock;
                7'h15: shd_wr_en = !sr_ext_lock;
                7'h1F: shd_wr_en = 1'b1;
                7'h05, 7'h25: begin
                    if ((vga_io_port[5] == misc_q[0]) && !cr_low_prot && !cr_35_prot && !cr_ext_lock &&
                        (crtc_idx_q != 6'h21) && (crtc_idx_q != 6'h22)) begin
                        shd_wr_en = 1'b1;
                        if (cr11_q[7] && (crtc_idx_q == 6'h07)) begin
                            shd_wr_data = {cr07_q[7:5], vga_io_wdata[4], cr07_q[3:0]};
                        end
                    end
                end
                7'h3B: shd_wr_en = 1'b1;
                default: shd_wr_en = 1'b0;
            endcase
        end

        ega_pal_wr   = wr_fire && vga_io_valid && vga_io_we &&
                       (vga_io_port == 7'h10) && attr_ff_q && !attr_idx_q[4];
        ega_pal_addr = attr_idx_q[3:0];
        ega_pal_data = vga_io_wdata[5:0];
    end

    logic [7:0] rd_mux_val;
    always_comb begin
        logic [7:0] pal_ch_raw;
        case (io_rd_pal_ch_q)
            2'd0:    pal_ch_raw = pal_cpu_q[23:16];
            2'd1:    pal_ch_raw = pal_cpu_q[15:8];
            default: pal_ch_raw = pal_cpu_q[7:0];
        endcase
        case (io_rd_src_q)
            RDSRC_SHD: rd_mux_val = shd_rd_q;
            RDSRC_PAL: rd_mux_val = dac_scale_out(pal_ch_raw, dac_mode8);
            default:   rd_mux_val = io_rd_imm_q;
        endcase
    end

    assign vga_io_rdata   = rd_mux_val;
    assign clkdac_rdata   = rd_mux_val;
    assign vga_io_ready   = shd_init_done_q && (vga_io_we ? 1'b1 : ((io_rd_st_q == 2'd2) && !io_rd_is_clkdac_q));
    assign clkdac_ready   = shd_init_done_q && (clkdac_we ? 1'b1 : ((io_rd_st_q == 2'd2) &&  io_rd_is_clkdac_q));
    assign fast_3da_rdata = {4'd0, disp_vsync_cpu, 2'b00, ~disp_de_cpu};

    // -------------------------------------------------------------------------
    // Main VGA, Tseng Extended & CLKDAC Register Sequential Block
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_cpu) begin
        bank_flush_pulse <= 1'b0;

        if (rst) begin
            shd_init_done_q   <= 1'b0;
            shd_init_idx_q    <= 8'd0;

            misc_q            <= 8'h63;
            fc_q              <= 2'b00;
            port_3bf_q        <= 8'h03;
            port_3d8_q        <= 8'h00;
            tseng_key_q       <= 1'b0;
            port_3cb_q        <= 8'h00;
            port_3cd_q        <= 8'h00;

            crtc_idx_q        <= 6'd0;
            seq_idx_q         <= 3'd0;
            gc_idx_q          <= 4'd0;
            attr_idx_q        <= 5'd0;
            attr_pas_q        <= 1'b1;
            attr_ff_q         <= 1'b0;
            spr_217a_idx_q    <= 8'h00;
            spr_217b_en_q     <= 1'b0;

            sr01_q            <= 6'h21; // screen_off=1 until BIOS enables display
            sr02_q            <= 4'hF;
            sr03_q            <= 6'h00;
            sr04_q            <= 4'h2;
            sr06_q            <= 8'h00;
            sr07_q            <= 8'hBC;

            gr00_q            <= 4'h0;
            gr01_q            <= 4'h0;
            gr02_q            <= 4'h0;
            gr03_q            <= 5'h0;
            gr04_q            <= 2'd0;
            gr05_q            <= 7'h10;
            gr06_q            <= 4'hE;
            gr07_q            <= 4'hF;
            gr08_q            <= 8'hFF;

            ar10_q            <= 8'h0C;
            ar12_q            <= 4'hF;
            ar13_q            <= 4'h8;
            ar14_q            <= 4'h0;
            ar16_q            <= 8'h00;
            ar17_q            <= 8'h00;

            cr00_q            <= 8'd95;
            cr01_q            <= 8'd79;
            cr04_q            <= 8'd82;
            cr05_q            <= 5'h12;
            cr06_q            <= 8'hBF;
            cr07_q            <= 8'h1F;
            cr08_q            <= 7'h00;
            cr09_q            <= 8'h4F;
            cr0a_q            <= 6'h0D;
            cr0b_q            <= 5'h0E;
            cr0c_q            <= 8'h00;
            cr0d_q            <= 8'h00;
            cr0e_q            <= 8'h00;
            cr0f_q            <= 8'h00;
            cr10_q            <= 8'h9C;
            cr11_q            <= 8'h9E;
            cr12_q            <= 8'h8F;
            cr13_q            <= 8'd40;
            cr14_q            <= 8'h1F;
            cr17_q            <= 8'hA3;
            cr18_q            <= 8'hFF;

            cr30_q            <= 8'h00;
            cr31_q            <= 8'h00;
            cr32_q            <= 8'h80;
            cr33_q            <= 8'h00;
            cr34_q            <= 8'h08;
            cr35_q            <= 8'h00;
            cr36_q            <= 8'h53;
            cr37_q            <= 8'h83;
            cr3f_q            <= 8'h00;

            vsync_prev_q      <= 1'b0;
            vblank_irq_pend_q <= 1'b0;

            dac_widx_q        <= 8'h00;
            dac_ridx_q        <= 8'h00;
            dac_wphase_q      <= 2'd0;
            dac_rphase_q      <= 2'd0;
            dac_state_q       <= 1'b0;
            dac_pixmask_q     <= 8'hFF;
            dac_cmd_cnt_q     <= 3'd0;
            hidden_dac_cmd_q  <= 8'h00;

            clkdac_idx_q      <= 4'h0;
            clkdac_phase_q    <= 1'b0;
            // Authentic ET6000 POST default DCLK0..DCLK7 & MCLK (93.07 MHz)
            clkdac_m_q[0]     <= 8'h7D; clkdac_n_q[0] <= 8'h67; // 25.25 MHz
            clkdac_m_q[1]     <= 8'h5D; clkdac_n_q[1] <= 8'h64; // 28.34 MHz
            clkdac_m_q[2]     <= 8'h56; clkdac_n_q[2] <= 8'h63; // 31.50 MHz
            clkdac_m_q[3]     <= 8'h36; clkdac_n_q[3] <= 8'h2A; // 40.09 MHz
            clkdac_m_q[4]     <= 8'h79; clkdac_n_q[4] <= 8'h49; // 40.03 MHz
            clkdac_m_q[5]     <= 8'h6F; clkdac_n_q[5] <= 8'h47; // 44.94 MHz
            clkdac_m_q[6]     <= 8'h28; clkdac_n_q[6] <= 8'h41; // 50.11 MHz
            clkdac_m_q[7]     <= 8'h6B; clkdac_n_q[7] <= 8'h44; // 65.03 MHz
            clkdac_08_q       <= 8'h00;
            clkdac_spr_c0_q   <= 6'h00; // Black
            clkdac_spr_c1_q   <= 6'h3F; // White
            clkdac_mclk_m_q   <= 8'h25;
            clkdac_mclk_n_q   <= 8'h21;
            clkdac_0d_q       <= 8'h00;
            clkdac_0e_q       <= 8'h00;

            pix_clk_step_q    <= 10'd239;
            pix_clk_full_q    <= 1'b0;
            pll_calc_trig_q   <= 1'b0;
            pll_prep_q        <= 1'b0;
            pll_m_lat_q       <= 7'h7D;
            pll_n_lat_q       <= 8'h67;
            pll_div_busy_q    <= 1'b0;
            pll_div_cnt_q     <= 5'd0;
            pll_div_den_q     <= 6'd2;
            pll_div_sh_q      <= 3'd2;
            pll_div_rem_q     <= 7'd0;
            pll_div_quot_q    <= 18'd0;

            io_rd_st_q        <= 2'd0;
            io_rd_is_clkdac_q <= 1'b0;
            io_rd_src_q       <= RDSRC_IMM;
            io_rd_pal_ch_q    <= 2'd0;
            io_rd_imm_q       <= 8'h00;
            lat_dac_ridx_q    <= 8'h00;
            lat_shd_raddr_q   <= 8'h00;
        end else begin
            // POR 256-cycle shadow RAM sweep
            if (!shd_init_done_q) begin
                if (shd_init_idx_q == 8'hFF) shd_init_done_q <= 1'b1;
                else shd_init_idx_q <= shd_init_idx_q + 8'd1;
            end

            // Vertical Retrace Interrupt (CR11[4]=0 clears, rising VSYNC sets)
            vsync_prev_q <= disp_vsync_cpu;
            if (!cr11_q[4]) begin
                vblank_irq_pend_q <= 1'b0;
            end else if (disp_vsync_cpu && !vsync_prev_q) begin
                vblank_irq_pend_q <= 1'b1;
            end

            // 18-cycle 0-DSP restoring divider for programmable CLKDAC NCO
            if (pll_calc_trig_q) begin
                pll_calc_trig_q <= 1'b0;
                pll_prep_q      <= 1'b1;
                pll_m_lat_q     <= clkdac_m_q[active_clk_sel][6:0];
                pll_n_lat_q     <= clkdac_n_q[active_clk_sel];
            end else if (pll_prep_q) begin
                pll_prep_q      <= 1'b0;
                pll_div_busy_q  <= 1'b1;
                pll_div_cnt_q   <= 5'd18;
                pll_div_den_q   <= pll_den_init;
                pll_div_sh_q    <= pll_sh_init;
                pll_div_rem_q   <= 7'd0;
                pll_div_quot_q  <= pll_num_init;
            end else if (pll_div_busy_q) begin
                logic [7:0]  rem_s;
                logic [17:0] next_q;
                rem_s = {pll_div_rem_q, pll_div_quot_q[17]};
                if (rem_s >= {2'b00, pll_div_den_q}) begin
                    pll_div_rem_q  <= rem_s[6:0] - {1'b0, pll_div_den_q};
                    next_q         = {pll_div_quot_q[16:0], 1'b1};
                end else begin
                    pll_div_rem_q  <= rem_s[6:0];
                    next_q         = {pll_div_quot_q[16:0], 1'b0};
                end
                pll_div_quot_q <= next_q;
                if (pll_div_cnt_q == 5'd1) begin
                    logic [17:0] sh_v;
                    logic [17:0] rnd_v;
                    pll_div_busy_q <= 1'b0;
                    sh_v  = next_q >> pll_div_sh_q;
                    rnd_v = (sh_v + 18'd1) >> 1;
                    if (|rnd_v[17:10]) begin
                        pix_clk_full_q <= 1'b1;
                        pix_clk_step_q <= 10'h3FF;
                    end else begin
                        pix_clk_full_q <= 1'b0;
                        pix_clk_step_q <= (rnd_v[9:0] == 10'd0) ? 10'd1 : rnd_v[9:0];
                    end
                end else begin
                    pll_div_cnt_q <= pll_div_cnt_q - 5'd1;
                end
            end

            if (fast_3da_clr) attr_ff_q <= 1'b0;

            if (shd_init_done_q && (io_rd_st_q == 2'd1)) begin
                io_rd_st_q <= 2'd2;
            end else if (shd_init_done_q && pci_ce) begin
                if (io_rd_st_q == 2'd2) begin
                    io_rd_st_q <= 2'd0;
                end else if (clkdac_valid) begin
                    if (clkdac_we) begin
                        case (clkdac_reg)
                            2'd0, 2'd1: begin // 0x67 / 0x68 CLKDAC Index
                                clkdac_idx_q   <= clkdac_wdata[3:0];
                                clkdac_phase_q <= 1'b0;
                            end
                            default: begin // 0x69 CLKDAC Data
                                if (clkdac_idx_q < 4'h8) begin
                                    if (!clkdac_phase_q) begin
                                        clkdac_m_q[clkdac_idx_q[2:0]] <= clkdac_wdata;
                                        clkdac_phase_q <= 1'b1;
                                    end else begin
                                        clkdac_n_q[clkdac_idx_q[2:0]] <= clkdac_wdata;
                                        clkdac_phase_q  <= 1'b0;
                                        pll_calc_trig_q <= 1'b1;
                                    end
                                end else begin
                                    case (clkdac_idx_q)
                                        4'h8: clkdac_08_q <= clkdac_wdata;
                                        4'h9: begin
                                            if (!clkdac_phase_q) begin
                                                clkdac_spr_c0_q <= clkdac_wdata[5:0];
                                                clkdac_phase_q  <= 1'b1;
                                            end else begin
                                                clkdac_spr_c1_q <= clkdac_wdata[5:0];
                                                clkdac_phase_q  <= 1'b0;
                                            end
                                        end
                                        4'hA: begin
                                            if (!clkdac_phase_q) begin
                                                clkdac_mclk_m_q <= clkdac_wdata;
                                                clkdac_phase_q  <= 1'b1;
                                            end else begin
                                                clkdac_mclk_n_q <= clkdac_wdata;
                                                clkdac_phase_q  <= 1'b0;
                                            end
                                        end
                                        4'hD: clkdac_0d_q <= clkdac_wdata;
                                        4'hE: clkdac_0e_q <= clkdac_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                        endcase
                    end else begin
                        io_rd_st_q        <= 2'd1;
                        io_rd_is_clkdac_q <= 1'b1;
                        io_rd_src_q       <= RDSRC_IMM;
                        case (clkdac_reg)
                            2'd0, 2'd1: begin
                                io_rd_imm_q    <= {4'd0, clkdac_idx_q};
                                clkdac_phase_q <= 1'b0;
                            end
                            default: begin
                                if (clkdac_idx_q < 4'h8) begin
                                    io_rd_imm_q    <= clkdac_phase_q ? clkdac_n_q[clkdac_idx_q[2:0]]
                                                                     : clkdac_m_q[clkdac_idx_q[2:0]];
                                    clkdac_phase_q <= ~clkdac_phase_q;
                                end else begin
                                    case (clkdac_idx_q)
                                        4'h8: io_rd_imm_q <= clkdac_08_q;
                                        4'h9: begin
                                            io_rd_imm_q    <= {2'b00, clkdac_phase_q ? clkdac_spr_c1_q : clkdac_spr_c0_q};
                                            clkdac_phase_q <= ~clkdac_phase_q;
                                        end
                                        4'hA: begin
                                            io_rd_imm_q    <= clkdac_phase_q ? clkdac_mclk_n_q : clkdac_mclk_m_q;
                                            clkdac_phase_q <= ~clkdac_phase_q;
                                        end
                                        4'hD: io_rd_imm_q <= clkdac_0d_q;
                                        4'hE: io_rd_imm_q <= clkdac_0e_q;
                                        4'hF: io_rd_imm_q <= 8'h10;
                                        default: io_rd_imm_q <= 8'h00;
                                    endcase
                                end
                            end
                        endcase
                    end
                end else if (vga_io_valid) begin
                    if (vga_io_we) begin
                        case (vga_io_port)
                            // 0x3B8 (IOAS=0) / 0x3D8 (IOAS=1): Tseng Display Mode Control & KEY Unlock
                            7'h08, 7'h28: if (vga_io_port[5] == misc_q[0]) begin
                                port_3d8_q <= vga_io_wdata;
                                if (vga_io_wdata[7] && vga_io_wdata[5]) tseng_key_q <= 1'b1;
                                else if (!vga_io_wdata[7])              tseng_key_q <= 1'b0;
                            end
                            // 0x3BA (IOAS=0) / 0x3DA (IOAS=1) Write: Feature Control
                            7'h0A, 7'h2A: if (vga_io_port[5] == misc_q[0]) begin
                                fc_q <= vga_io_wdata[1:0];
                            end
                            // 0x3BF: Hercules Compatibility / KEY Arm
                            7'h0F: begin
                                port_3bf_q <= vga_io_wdata;
                                if (!vga_io_wdata[1]) tseng_key_q <= 1'b0;
                            end
                            // 0x3C0: Attribute Controller Index / Data
                            7'h10: begin
                                if (!attr_ff_q) begin
                                    attr_idx_q <= vga_io_wdata[4:0];
                                    attr_pas_q <= vga_io_wdata[5];
                                    attr_ff_q  <= 1'b1;
                                end else begin
                                    attr_ff_q <= 1'b0;
                                    case (attr_idx_q)
                                        5'h10: ar10_q <= vga_io_wdata;
                                        5'h12: ar12_q <= vga_io_wdata[3:0];
                                        5'h13: ar13_q <= vga_io_wdata[3:0];
                                        5'h14: ar14_q <= vga_io_wdata[3:0];
                                        5'h16: if (tseng_key_q) ar16_q <= vga_io_wdata;
                                        5'h17: if (tseng_key_q) ar17_q <= vga_io_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                            // 0x3C2: Miscellaneous Output
                            7'h12: begin
                                misc_q          <= vga_io_wdata;
                                pll_calc_trig_q <= 1'b1;
                            end
                            // 0x3C4 / 0x3C5: Sequencer
                            7'h14: seq_idx_q <= vga_io_wdata[2:0];
                            7'h15: begin
                                case (seq_idx_q)
                                    3'd1: begin
                                        sr01_q          <= vga_io_wdata[5:0];
                                        pll_calc_trig_q <= 1'b1;
                                    end
                                    3'd2: sr02_q <= vga_io_wdata[3:0];
                                    3'd3: sr03_q <= vga_io_wdata[5:0];
                                    3'd4: sr04_q <= vga_io_wdata[3:0];
                                    3'd6: if (tseng_key_q) sr06_q <= vga_io_wdata;
                                    3'd7: if (tseng_key_q) sr07_q <= vga_io_wdata;
                                    default: ;
                                endcase
                            end
                            // 0x3C6: PEL Mask / 4-read Hidden DAC Command
                            7'h16: begin
                                if (dac_cmd_cnt_q == 3'd4) hidden_dac_cmd_q <= vga_io_wdata;
                                else                       dac_pixmask_q    <= vga_io_wdata;
                                dac_cmd_cnt_q <= 3'd0;
                            end
                            // 0x3C7: DAC Read Index
                            7'h17: begin
                                dac_ridx_q    <= vga_io_wdata;
                                dac_rphase_q  <= 2'd0;
                                dac_state_q   <= 1'b0;
                                dac_cmd_cnt_q <= 3'd0;
                            end
                            // 0x3C8: DAC Write Index
                            7'h18: begin
                                dac_widx_q    <= vga_io_wdata;
                                dac_wphase_q  <= 2'd0;
                                dac_state_q   <= 1'b1;
                                dac_cmd_cnt_q <= 3'd0;
                            end
                            // 0x3C9: DAC RGB Data
                            7'h19: begin
                                logic [7:0] sc;
                                sc = dac_scale_in(vga_io_wdata, dac_mode8);
                                dac_cmd_cnt_q <= 3'd0;
                                case (dac_wphase_q)
                                    2'd0: begin dac_tmp_r_q <= sc; dac_wphase_q <= 2'd1; end
                                    2'd1: begin dac_tmp_g_q <= sc; dac_wphase_q <= 2'd2; end
                                    default: begin
                                        dac_widx_q   <= dac_widx_q + 8'd1;
                                        dac_wphase_q <= 2'd0;
                                    end
                                endcase
                            end
                            // 0x3CB: Tseng Extended Segment Select (ALWAYS writable!)
                            7'h1B: begin
                                port_3cb_q       <= vga_io_wdata;
                                bank_flush_pulse <= 1'b1;
                            end
                            // 0x3CD: Tseng Segment Select (ALWAYS writable!)
                            7'h1D: begin
                                port_3cd_q       <= vga_io_wdata;
                                bank_flush_pulse <= 1'b1;
                            end
                            // 0x3CE / 0x3CF: Graphics Controller
                            7'h1E: gc_idx_q <= vga_io_wdata[3:0];
                            7'h1F: begin
                                case (gc_idx_q)
                                    4'h0: gr00_q <= vga_io_wdata[3:0];
                                    4'h1: gr01_q <= vga_io_wdata[3:0];
                                    4'h2: gr02_q <= vga_io_wdata[3:0];
                                    4'h3: gr03_q <= vga_io_wdata[4:0];
                                    4'h4: gr04_q <= vga_io_wdata[1:0];
                                    4'h5: gr05_q <= vga_io_wdata[6:0];
                                    4'h6: gr06_q <= vga_io_wdata[3:0];
                                    4'h7: gr07_q <= vga_io_wdata[3:0];
                                    4'h8: gr08_q <= vga_io_wdata;
                                    default: ;
                                endcase
                            end
                            // 0x3B4/0x3D4 & 0x3B5/0x3D5: CRTC (0x00..0x3F)
                            7'h04, 7'h24: if (vga_io_port[5] == misc_q[0]) crtc_idx_q <= vga_io_wdata[5:0];
                            7'h05, 7'h25: begin
                                if ((vga_io_port[5] == misc_q[0]) && !cr_low_prot && !cr_35_prot && !cr_ext_lock) begin
                                    case (crtc_idx_q)
                                        6'h00: cr00_q <= vga_io_wdata;
                                        6'h01: cr01_q <= vga_io_wdata;
                                        6'h04: cr04_q <= vga_io_wdata;
                                        6'h05: cr05_q <= vga_io_wdata[4:0];
                                        6'h06: cr06_q <= vga_io_wdata;
                                        6'h07: cr07_q <= cr11_q[7] ? {cr07_q[7:5], vga_io_wdata[4], cr07_q[3:0]} : vga_io_wdata;
                                        6'h08: cr08_q <= vga_io_wdata[6:0];
                                        6'h09: cr09_q <= vga_io_wdata;
                                        6'h0A: cr0a_q <= vga_io_wdata[5:0];
                                        6'h0B: cr0b_q <= vga_io_wdata[4:0];
                                        6'h0C: cr0c_q <= vga_io_wdata;
                                        6'h0D: cr0d_q <= vga_io_wdata;
                                        6'h0E: cr0e_q <= vga_io_wdata;
                                        6'h0F: cr0f_q <= vga_io_wdata;
                                        6'h10: cr10_q <= vga_io_wdata;
                                        6'h11: cr11_q <= vga_io_wdata;
                                        6'h12: cr12_q <= vga_io_wdata;
                                        6'h13: cr13_q <= vga_io_wdata;
                                        6'h14: cr14_q <= vga_io_wdata;
                                        6'h17: cr17_q <= vga_io_wdata;
                                        6'h18: cr18_q <= vga_io_wdata;
                                        6'h30: cr30_q <= vga_io_wdata;
                                        6'h31: cr31_q <= vga_io_wdata;
                                        6'h32: cr32_q <= vga_io_wdata;
                                        6'h33: cr33_q <= vga_io_wdata;
                                        6'h34: begin
                                            cr34_q          <= vga_io_wdata;
                                            pll_calc_trig_q <= 1'b1;
                                        end
                                        6'h35: cr35_q <= vga_io_wdata;
                                        6'h36: cr36_q <= vga_io_wdata;
                                        6'h37: cr37_q <= vga_io_wdata;
                                        6'h3F: cr3f_q <= vga_io_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                            // 0x217A / 0x217B: Legacy W32p sprite alias
                            7'h3A: spr_217a_idx_q <= vga_io_wdata;
                            7'h3B: if (spr_217a_idx_q == 8'hF7) spr_217b_en_q <= vga_io_wdata[7];
                            default: ;
                        endcase
                    end else begin
                        io_rd_st_q        <= 2'd1;
                        io_rd_is_clkdac_q <= 1'b0;
                        lat_dac_ridx_q    <= dac_ridx_q;
                        lat_shd_raddr_q   <= shd_rd_addr_comb;
                        io_rd_src_q       <= RDSRC_IMM;
                        io_rd_imm_q       <= 8'h00;
                        case (vga_io_port)
                            7'h04, 7'h24: io_rd_imm_q <= (vga_io_port[5] == misc_q[0]) ? {2'd0, crtc_idx_q} : 8'hFF;
                            7'h05, 7'h25: begin
                                if (vga_io_port[5] != misc_q[0]) begin
                                    io_rd_imm_q <= 8'hFF;
                                end else if (crtc_idx_q == 6'h21) begin
                                    io_rd_imm_q <= bar1_hi_i; // CRITICAL ET6000 BAR1[15:8] mirror!
                                end else if (crtc_idx_q == 6'h22) begin
                                    io_rd_imm_q <= 8'h00;
                                end else begin
                                    io_rd_src_q <= RDSRC_SHD;
                                end
                            end
                            7'h08, 7'h28: io_rd_imm_q <= (vga_io_port[5] == misc_q[0]) ? port_3d8_q : 8'hFF;
                            7'h0A, 7'h2A: begin
                                if (vga_io_port[5] == misc_q[0]) begin
                                    attr_ff_q   <= 1'b0;
                                    io_rd_imm_q <= {4'd0, disp_vsync_cpu, 2'b00, ~disp_de_cpu};
                                end else begin
                                    io_rd_imm_q <= 8'hFF;
                                end
                            end
                            7'h0F: io_rd_imm_q <= port_3bf_q;
                            7'h10: io_rd_imm_q <= {2'b00, attr_pas_q, attr_idx_q};
                            7'h11, 7'h15, 7'h1F, 7'h3B: io_rd_src_q <= RDSRC_SHD;
                            // 0x3C2 Read (ST00): [7]=VBlank IRQ, [4]=1 Color Monitor Sense, [1:0]=2'b11 MDRAM Strap!
                            7'h12: io_rd_imm_q <= {vblank_irq_pend_q, 7'h13};
                            7'h13: io_rd_imm_q <= 8'h01; // 0x3C3 (disabled by CR34[3]=1, never sleeps VGA!)
                            7'h14: io_rd_imm_q <= {5'd0, seq_idx_q};
                            7'h16: begin
                                if (dac_cmd_cnt_q == 3'd4) begin
                                    io_rd_imm_q   <= hidden_dac_cmd_q;
                                    dac_cmd_cnt_q <= 3'd0;
                                end else begin
                                    io_rd_imm_q   <= dac_pixmask_q;
                                    dac_cmd_cnt_q <= dac_cmd_cnt_q + 3'd1;
                                end
                            end
                            7'h17: begin
                                io_rd_imm_q   <= dac_state_q ? 8'h00 : 8'h03;
                                dac_cmd_cnt_q <= 3'd0;
                            end
                            7'h18: begin
                                io_rd_imm_q   <= dac_widx_q;
                                dac_cmd_cnt_q <= 3'd0;
                            end
                            7'h19: begin
                                io_rd_src_q    <= RDSRC_PAL;
                                io_rd_pal_ch_q <= dac_rphase_q;
                                dac_cmd_cnt_q  <= 3'd0;
                                if (dac_rphase_q == 2'd2) begin
                                    dac_rphase_q <= 2'd0;
                                    dac_ridx_q   <= dac_ridx_q + 8'd1;
                                end else begin
                                    dac_rphase_q <= dac_rphase_q + 2'd1;
                                end
                            end
                            // 0x3CA Read (Feature Control): bits [7:5] MUST be 3'b000 (PCI + 135 MHz CLKDAC!)
                            7'h1A: io_rd_imm_q <= {6'b00_0000, fc_q};
                            7'h1B: io_rd_imm_q <= port_3cb_q;
                            7'h1C: io_rd_imm_q <= misc_q;
                            7'h1D: io_rd_imm_q <= port_3cd_q;
                            7'h1E: io_rd_imm_q <= {4'd0, gc_idx_q};
                            7'h3A: io_rd_imm_q <= spr_217a_idx_q;
                            default: io_rd_imm_q <= 8'hFF;
                        endcase
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 1-Cycle 4-Plane Parallel VGA Planar ALU + Banked/Direct Memory Engine
    // Evaluates Write Modes 0..3, Rotate, ALU (NOP/AND/OR/XOR), Set/Reset, and
    // BitMask across all 4 planes simultaneously in 1 clk_cpu cycle!
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        VM_IDLE     = 3'd0,
        VM_DIR_REQ  = 3'd1,
        VM_DIR_RSP  = 3'd2,
        VM_PLN_PREP = 3'd3,
        VM_PLN_REQ  = 3'd4,
        VM_PLN_RSP  = 3'd5,
        VM_DONE     = 3'd6
    } vmem_st_e;

    vmem_st_e    vm_st_q;
    logic [31:0] vm_rdata_q, vm_wdata_q, vm_pln_dw_q;
    logic [21:0] vm_addr_q;
    logic [3:0]  vm_be_q;
    logic        vm_we_q, vm_direct_q, vm_is_rom_q;
    logic [1:0]  vm_lane_q;
    logic [31:0] vga_latch_q;

    assign wr_bank_o = {port_3cb_q[1:0], port_3cd_q[3:0]};
    assign rd_bank_o = {port_3cb_q[5:4], port_3cd_q[7:4]};

    wire vm_is_svga_flat = ar16_q[7];
    wire vm_is_chain4    = !vm_is_svga_flat && sr04_q[3];
    wire vm_is_text_oe   = !vm_is_svga_flat && !sr04_q[3] && gr05_q[4] && !sr04_q[2];
    wire vm_dir_text_oe  = !vm_direct_q && !vm_is_rom_q && vm_is_text_oe;

    wire [7:0]  vm_cpu_byte = vm_wdata_q[{vm_lane_q, 3'b000} +: 8];
    // Subtract 0xB0000 / 0xB8000 window base when GR06[3] == 1 (32 KB window)
    wire [15:0] pln_off     = {gr06_q[3] ? 1'b0 : vm_addr_q[15], vm_addr_q[14:2], vm_lane_q};
    wire [19:0] pln_dw_addr = {(vm_we_q ? wr_bank_o[3:0] : rd_bank_o[3:0]), pln_off};

    logic [31:0] pln_calc_dw;
    always_comb begin
        logic [15:0] rot16;
        logic [7:0]  rot_b, m3;
        rot16 = {vm_cpu_byte, vm_cpu_byte} >> gr03_q[2:0];
        rot_b = rot16[7:0];
        if (|rot16[15:8]) begin end
        m3    = rot_b & gr08_q;
        for (int p = 0; p < 4; p = p + 1) begin
            logic [7:0] lp, sp, alup;
            lp = vga_latch_q[p*8 +: 8];
            case (gr05_q[1:0])
                2'd0:    sp = gr01_q[p] ? {8{gr00_q[p]}} : rot_b;
                2'd2:    sp = {8{vm_cpu_byte[p]}};
                default: sp = {8{gr00_q[p]}};
            endcase
            case (gr03_q[4:3])
                2'b00: alup = sp;
                2'b01: alup = sp & lp;
                2'b10: alup = sp | lp;
                2'b11: alup = sp ^ lp;
            endcase
            case (gr05_q[1:0])
                2'd1:    pln_calc_dw[p*8 +: 8] = lp;
                2'd3:    pln_calc_dw[p*8 +: 8] = (alup & m3) | (lp & ~m3);
                default: pln_calc_dw[p*8 +: 8] = (alup & gr08_q) | (lp & ~gr08_q);
            endcase
        end
    end

    function automatic logic [7:0] vga_planar_read(
        input logic [31:0] dw,
        input logic        rmode,
        input logic [1:0]  rmap,
        input logic [3:0]  ccmp,
        input logic [3:0]  cdc
    );
        logic [7:0] res;
        if (!rmode) begin
            res = dw[{rmap, 3'b000} +: 8];
        end else begin
            for (int b = 0; b < 8; b = b + 1) begin
                logic [3:0] px;
                px = {dw[24+b], dw[16+b], dw[8+b], dw[b]};
                res[b] = &(~cdc | ~(px ^ ccmp));
            end
        end
        return res;
    endfunction

    logic [21:0] vm_baddr_c;
    logic [3:0]  vm_eff_be_c;
    always_comb begin
        logic [5:0] act_bank;
        act_bank = vm_we_q ? wr_bank_o : rd_bank_o;
        if (vm_direct_q) begin
            vm_baddr_c = vm_addr_q;
        end else if (gr06_q[3:2] == 2'b00) begin
            vm_baddr_c = {act_bank[5:1], vm_addr_q[16:0]};
        end else begin
            vm_baddr_c = {act_bank, vm_addr_q[15:0]};
        end

        vm_eff_be_c = (!vm_direct_q && !vm_is_rom_q && vm_is_chain4) ? (vm_be_q & sr02_q) : vm_be_q;

        vga_mem_valid     = (vm_st_q == VM_DIR_REQ) || (vm_st_q == VM_PLN_REQ);
        vga_mem_we        = vm_we_q;
        vga_mem_bypass_wc = vm_is_rom_q;
        if (vm_st_q == VM_PLN_REQ) begin
            vga_mem_qw_addr = {1'b0, pln_dw_addr[19:1]};
            vga_mem_wdata   = {vm_pln_dw_q, vm_pln_dw_q};
            vga_mem_be      = pln_dw_addr[0] ? {sr02_q, 4'b0000} : {4'b0000, sr02_q};
        end else begin
            vga_mem_qw_addr = vm_is_rom_q    ? {1'b1, 6'd0, vm_addr_q[15:3]} :
                              vm_dir_text_oe ? {1'b0, 6'd0, vm_addr_q[14:2]} :
                                               {1'b0, vm_baddr_c[21:3]};
            vga_mem_wdata   = {vm_wdata_q[31:16],
                               vm_dir_text_oe ? vm_wdata_q[31:16] : vm_wdata_q[15:0],
                               vm_wdata_q};
            vga_mem_be      = vm_dir_text_oe ? {2'b00, vm_be_q[3:2], 2'b00, vm_be_q[1:0]} :
                              (vm_baddr_c[2] ? {vm_eff_be_c, 4'b0000} : {4'b0000, vm_eff_be_c});
        end
    end

    assign vmem_rdata = vm_rdata_q;
    assign vmem_ready = (vm_st_q == VM_DONE);

    always_ff @(posedge clk_cpu) begin
        font_wr_en <= 1'b0;
        if (rst) begin
            vm_st_q     <= VM_IDLE;
            vm_rdata_q  <= 32'd0;
            vm_wdata_q  <= 32'd0;
            vm_pln_dw_q <= 32'd0;
            vm_addr_q   <= 22'd0;
            vm_be_q     <= 4'd0;
            vm_we_q     <= 1'b0;
            vm_direct_q <= 1'b0;
            vm_is_rom_q <= 1'b0;
            vm_lane_q   <= 2'd0;
            vga_latch_q <= 32'd0;
        end else begin
            case (vm_st_q)
                VM_IDLE: begin
                    vm_rdata_q  <= 32'd0;
                    vm_wdata_q  <= vmem_wdata;
                    vm_addr_q   <= vmem_addr;
                    vm_be_q     <= vmem_be;
                    vm_we_q     <= vmem_we;
                    vm_direct_q <= vmem_direct;
                    vm_is_rom_q <= vmem_is_rom;
                    if (vmem_valid) begin
                        if (vmem_be == 4'b0000) begin
                            vm_st_q <= VM_DONE;
                        end else if (vmem_direct || vmem_is_rom || vm_is_svga_flat || vm_is_chain4 || vm_is_text_oe) begin
                            vm_st_q <= VM_DIR_REQ;
                        end else begin
                            if (vmem_be[0])      vm_lane_q <= 2'd0;
                            else if (vmem_be[1]) vm_lane_q <= 2'd1;
                            else if (vmem_be[2]) vm_lane_q <= 2'd2;
                            else                 vm_lane_q <= 2'd3;
                            vm_st_q <= vmem_we ? VM_PLN_PREP : VM_PLN_REQ;
                        end
                    end
                end

                VM_PLN_PREP: begin
                    vm_pln_dw_q <= pln_calc_dw;
                    vm_st_q     <= VM_PLN_REQ;
                end

                VM_DIR_REQ: if (vga_mem_ready) begin
                    if (vm_we_q && !vm_is_rom_q && !vm_direct_q && !vm_dir_text_oe &&
                        vm_eff_be_c[2] && (vm_baddr_c[21:15] == 7'd0) && !vm_baddr_c[6]) begin
                        font_wr_en   <= 1'b1;
                        font_wr_addr <= {vm_baddr_c[14:7], vm_baddr_c[5:2]};
                        font_wr_data <= vm_wdata_q[23:16];
                    end
                    vm_st_q <= vm_we_q ? VM_DONE : VM_DIR_RSP;
                end

                VM_DIR_RSP: if (vga_mem_rvalid) begin
                    vm_rdata_q <= vm_dir_text_oe
                                  ? {vga_mem_rdata[47:32], vga_mem_rdata[15:0]}
                                  : (vm_baddr_c[2] ? vga_mem_rdata[63:32] : vga_mem_rdata[31:0]);
                    vm_st_q <= VM_DONE;
                end

                VM_PLN_REQ: if (vga_mem_ready) begin
                    if (vm_we_q) begin
                        if (sr02_q[2] && (pln_dw_addr[19:15] == 5'd0) &&
                            (pln_dw_addr[14:13] == sr03_q[1:0]) && !pln_dw_addr[4]) begin
                            font_wr_en   <= 1'b1;
                            font_wr_addr <= {pln_dw_addr[12:5], pln_dw_addr[3:0]};
                            font_wr_data <= vm_pln_dw_q[23:16];
                        end
                        if ((vm_lane_q < 2'd1) && vm_be_q[1])      begin vm_lane_q <= 2'd1; vm_st_q <= VM_PLN_PREP; end
                        else if ((vm_lane_q < 2'd2) && vm_be_q[2]) begin vm_lane_q <= 2'd2; vm_st_q <= VM_PLN_PREP; end
                        else if ((vm_lane_q < 2'd3) && vm_be_q[3]) begin vm_lane_q <= 2'd3; vm_st_q <= VM_PLN_PREP; end
                        else                                       vm_st_q <= VM_DONE;
                    end else begin
                        vm_st_q <= VM_PLN_RSP;
                    end
                end

                VM_PLN_RSP: if (vga_mem_rvalid) begin
                    logic [31:0] dw;
                    dw = pln_dw_addr[0] ? vga_mem_rdata[63:32] : vga_mem_rdata[31:0];
                    vga_latch_q <= dw;
                    vm_rdata_q[{vm_lane_q, 3'b000} +: 8] <= vga_planar_read(dw, gr05_q[3], gr04_q, gr02_q, gr07_q);
                    if ((vm_lane_q < 2'd1) && vm_be_q[1])      begin vm_lane_q <= 2'd1; vm_st_q <= VM_PLN_REQ; end
                    else if ((vm_lane_q < 2'd2) && vm_be_q[2]) begin vm_lane_q <= 2'd2; vm_st_q <= VM_PLN_REQ; end
                    else if ((vm_lane_q < 2'd3) && vm_be_q[3]) begin vm_lane_q <= 2'd3; vm_st_q <= VM_PLN_REQ; end
                    else                                       vm_st_q <= VM_DONE;
                end

                VM_DONE: vm_st_q <= VM_IDLE;

                default: vm_st_q <= VM_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Exported Decode Flags & Quasi-Static Scanout Configuration
    // -------------------------------------------------------------------------
    assign vmem_ram_en      = misc_q[1];
    assign vmem_win_mode    = gr06_q[3:2];
    assign vga_io_color_sel = misc_q[0];
    assign cr36_mmu_en_o    = cr36_q[3];
    assign cr36_lin_en_o    = cr36_q[4];
    assign sr07_rom_en_o    = sr07_q[5] && sr07_q[3];
    assign vblank_irq_o     = vblank_irq_pend_q && !cr11_q[5];

    // Registered flat 0xA0000 fastpath eligibility (coherency-safe across Chain-4 & Tseng banked SVGA)
    logic vga_a0000_flat_ok_q;
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            vga_a0000_flat_ok_q <= 1'b0;
        end else begin
            vga_a0000_flat_ok_q <= misc_q[1] && (gr06_q[3:2] == 2'b01) && gr06_q[0] &&
                                   (ar16_q[7] ||
                                    (sr04_q[3] && (sr02_q == 4'hF) && (gr05_q[1:0] == 2'd0) &&
                                     (gr03_q == 5'd0) && (gr01_q == 4'h0) && (gr08_q == 8'hFF)));
        end
    end
    assign vga_a0000_flat_ok = vga_a0000_flat_ok_q;

    function automatic logic [23:0] exp_spr_rgb(input logic [5:0] c6);
        return {{4{c6[5:4]}}, {4{c6[3:2]}}, {4{c6[1:0]}}};
    endfunction

    et6k_scan_cfg_t scan_cfg_c, scan_cfg_q;
    always_ff @(posedge clk_cpu) begin
        if (rst) scan_cfg_q <= '0;
        else     scan_cfg_q <= scan_cfg_c;
    end
    assign scan_cfg = scan_cfg_q;

    always_comb begin
        logic [9:0]  htot_c, hdisp_c, hss_c, hse_c;
        logic [4:0]  hse_delta;
        logic [11:0] vtot_l, vdisp_l, vss_l, lc_l;
        logic [3:0]  vse_delta;
        logic        is_9dot, is_svga;

        is_svga = ar16_q[7] || hidden_dac_cmd_q[7];

        scan_cfg_c = '0;
        scan_cfg_c.svga_mode       = is_svga;
        scan_cfg_c.cga_shift2      = !ar16_q[7] && gr05_q[5];
        scan_cfg_c.cga_row_ma13    = !ar16_q[7] && !cr17_q[0];
        scan_cfg_c.herc_row_ma14   = !ar16_q[7] && !cr17_q[1];
        scan_cfg_c.byte_addr_mode  = cr17_q[6];
        scan_cfg_c.plane_enable    = ar12_q;
        scan_cfg_c.screen_off      = sr01_q[5];
        scan_cfg_c.dot8_mode       = sr01_q[0];
        scan_cfg_c.line_gfx_en     = ar10_q[2];
        scan_cfg_c.blink_en        = ar10_q[3];
        scan_cfg_c.ppm_en          = ar10_q[5];
        scan_cfg_c.char_max_scan   = cr09_q[4:0];
        scan_cfg_c.preset_row_scan = cr08_q[4:0];
        scan_cfg_c.byte_pan        = cr08_q[6:5];
        scan_cfg_c.pel_pan         = ar13_q;

        if (!ar16_q[7]) begin
            if (!gr06_q[0] && !ar10_q[0]) begin
                scan_cfg_c.scan_fmt = ET6K_SCAN_TEXT;
            end else if (hidden_dac_cmd_q[7]) begin
                case (hidden_dac_cmd_q[6:5])
                    2'b00, 2'b01: scan_cfg_c.scan_fmt = ET6K_SCAN_1555;
                    2'b10:        scan_cfg_c.scan_fmt = ET6K_SCAN_565;
                    default:      scan_cfg_c.scan_fmt = ET6K_SCAN_24;
                endcase
            end else if (ar10_q[6]) begin
                scan_cfg_c.scan_fmt = ET6K_SCAN_VGA256;
            end else begin
                scan_cfg_c.scan_fmt = ET6K_SCAN_PLANAR;
            end
        end else begin
            case (ar16_q[5:4])
                2'b00: scan_cfg_c.scan_fmt = ET6K_SCAN_LIN8;
                2'b01: scan_cfg_c.scan_fmt = io_58_i[1] ? ET6K_SCAN_565 : ET6K_SCAN_1555;
                2'b10: scan_cfg_c.scan_fmt = ET6K_SCAN_24;
                2'b11: scan_cfg_c.scan_fmt = ET6K_SCAN_32;
            endcase
        end

        is_9dot   = (scan_cfg_c.scan_fmt == ET6K_SCAN_TEXT) && !sr01_q[0];
        htot_c    = {1'b0, cr3f_q[0], cr00_q} + 10'd5;
        hdisp_c   = {1'b0, cr3f_q[1], cr01_q} + 10'd1;
        hss_c     = {1'b0, cr3f_q[4], cr04_q};
        hse_delta = cr05_q - hss_c[4:0];
        if (hse_delta == 5'd0) hse_delta = 5'd8;
        hse_c     = hss_c + {5'd0, hse_delta};

        scan_cfg_c.h_chars       = hdisp_c[8:0];
        scan_cfg_c.vga_wrap_mode = (is_svga || (cr33_q[3:0] != 4'd0) ||
                                    (wr_bank_o != 6'd0) || (rd_bank_o != 6'd0))
                                   ? 2'b00
                                   : ((vm_is_chain4 || (vm_is_text_oe && (scan_cfg_c.scan_fmt == ET6K_SCAN_TEXT))) ? 2'b11 : 2'b01);
        scan_cfg_c.double_horiz  = (scan_cfg_c.scan_fmt == ET6K_SCAN_VGA256);
        scan_cfg_c.double_scan   = cr09_q[7];
        scan_cfg_c.interlace_en  = cr35_q[7];

        scan_cfg_c.h_total      = {htot_c[8:0],  3'b000} + (is_9dot ? {2'd0, htot_c}  : 12'd0);
        scan_cfg_c.h_disp       = {hdisp_c[8:0], 3'b000} + (is_9dot ? {2'd0, hdisp_c} : 12'd0);
        scan_cfg_c.h_sync_start = {hss_c[8:0],   3'b000} + (is_9dot ? {2'd0, hss_c}   : 12'd0);
        scan_cfg_c.h_sync_end   = {hse_c[8:0],   3'b000} + (is_9dot ? {2'd0, hse_c}   : 12'd0);

        vtot_l    = {1'b0, cr35_q[1], cr07_q[5], cr07_q[0], cr06_q} + 12'd2;
        vdisp_l   = {1'b0, cr35_q[2], cr07_q[6], cr07_q[1], cr12_q} + 12'd1;
        vss_l     = {1'b0, cr35_q[3], cr07_q[7], cr07_q[2], cr10_q};
        vse_delta = cr11_q[3:0] - vss_l[3:0];
        if (vse_delta == 4'd0) vse_delta = 4'd2;
        lc_l      = {1'b0, cr35_q[4], cr09_q[6], cr07_q[4], cr18_q};

        scan_cfg_c.v_total        = (vtot_l < 12'd16) ? 12'd525 : vtot_l;
        scan_cfg_c.v_disp         = (vdisp_l < 12'd8) ? 12'd480 : vdisp_l;
        scan_cfg_c.v_sync_start   = vss_l;
        scan_cfg_c.v_sync_end     = vss_l + {8'd0, vse_delta};
        scan_cfg_c.line_compare   = lc_l;
        scan_cfg_c.hsync_pol      = misc_q[6];
        scan_cfg_c.vsync_pol      = misc_q[7];
        scan_cfg_c.dpms_hs_off    = cr34_q[0];
        scan_cfg_c.dpms_vs_off    = cr34_q[5];
        scan_cfg_c.start_addr     = {cr33_q[3:0], cr0c_q, cr0d_q};
        scan_cfg_c.pitch_units    = {cr3f_q[6], cr3f_q[7], cr13_q};
        scan_cfg_c.text_cur_pos   = {cr0e_q, cr0f_q};
        scan_cfg_c.text_cur_start = cr0a_q[4:0];
        scan_cfg_c.text_cur_end   = cr0b_q;
        scan_cfg_c.text_cur_dis   = cr0a_q[5] || io_46_i[0] || spr_217b_en_q;

        scan_cfg_c.pix_clk_full   = pix_clk_full_q;
        scan_cfg_c.pix_clk_step   = pix_clk_step_q;
        scan_cfg_c.pix_mask       = dac_pixmask_q;
        scan_cfg_c.color_sel      = ar14_q;
        scan_cfg_c.pal_p54s       = ar10_q[7];

        scan_cfg_c.spr_en         = io_46_i[0] || spr_217b_en_q;
        scan_cfg_c.spr_base_1kb   = {cr0e_q[3:0], cr0f_q};
        scan_cfg_c.spr_x_preset   = spr_x_preset_i;
        scan_cfg_c.spr_y_preset   = spr_y_preset_i;
        scan_cfg_c.spr_x          = spr_x_i;
        scan_cfg_c.spr_y          = spr_y_i;
        scan_cfg_c.spr_col0_rgb   = exp_spr_rgb(clkdac_spr_c0_q);
        scan_cfg_c.spr_col1_rgb   = exp_spr_rgb(clkdac_spr_c1_q);

        // Suppress unused-signal warnings on shadow-only control bits
        if (&{1'b0, pci_ce, io_40_i, io_42_i, io_46_i[7:1], io_58_i[7:2],
              sr01_q[4], sr01_q[2:1], sr03_q[5:2], sr04_q[1:0], sr06_q, sr07_q[7:6], sr07_q[4], sr07_q[2:0],
              gr05_q[6], gr05_q[2], gr06_q[1],
              ar10_q[4], ar10_q[1], ar16_q[6], ar16_q[3:0], ar17_q,
              cr09_q[5], cr11_q[6], cr14_q, cr17_q[7], cr17_q[5:2],
              cr30_q, cr31_q, cr32_q, cr33_q[7:4], cr34_q[7:6], cr34_q[4:2], cr35_q[6:5], cr35_q[0],
              cr36_q[7:5], cr36_q[2:0], cr37_q, cr3f_q[5], cr3f_q[3:2],
              hidden_dac_cmd_q[4:2], hidden_dac_cmd_q[0], clkdac_08_q[6:0], spr_217a_idx_q[7],
              vm_baddr_c[1:0]}) begin
        end
    end

endmodule
