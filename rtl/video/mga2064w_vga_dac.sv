// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// IBM VGA register core, CRTCEXT0..5, 1-plane-per-cycle 4-plane VGA memory engine,
// 4 KB M10K font cache, and TI TVP3026 220 MHz RAMDAC with DDC2B EDID, M10K R/G/B LUTs
// & 64x64 hardware cursor.
// Reference: Matrox MGA-2064W Developer Specification (10470-MS-0300),
//            TI TVP3026 Data Manual (SLAS098B).

module mga2064w_vga_dac
    import ddr3_map_pkg::*, mga2064w_00_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        clk_vga,
    input  logic        rst,

    input  logic        disp_de_cpu,
    input  logic        disp_vsync_cpu,

    input  logic        fast_3da_clr,
    output logic [7:0]  fast_3da_rdata,

    input  logic        vga_io_valid,
    input  logic        vga_io_we,
    input  logic [6:0]  vga_io_port,
    input  logic [7:0]  vga_io_wdata,
    output logic [7:0]  vga_io_rdata,
    output logic        vga_io_ready,

    input  logic        dac_valid,
    input  logic        dac_we,
    input  logic [3:0]  dac_addr,
    input  logic [7:0]  dac_wdata,
    output logic [7:0]  dac_rdata,
    output logic        dac_ready,

    input  logic        vmem_valid,
    input  logic        vmem_we,
    input  logic        vmem_direct,
    input  logic        vmem_is_vbe,
    input  logic [22:0] vmem_addr,
    input  logic [31:0] vmem_wdata,
    input  logic [3:0]  vmem_be,
    output logic [31:0] vmem_rdata,
    output logic        vmem_ready,

    output logic        vmem_ram_en,
    output logic [1:0]  vmem_win_mode,
    output logic        vga_mgamode,
    output logic        vga_io_color_sel,
    output logic        vga_a0000_flat_ok,
    output logic [6:0]  vga_a0000_bank,

    output ddr3_req_t   vga_ddr_req,
    input  ddr3_rsp_t   vga_ddr_rsp,

    output scan_cfg_t   scan_cfg,

    // EGA 16-entry & TVP3026 3-entry cursor palette write ports -> mga2064w_scanout
    output logic        ega_pal_wr,
    output logic [3:0]  ega_pal_addr,
    output logic [5:0]  ega_pal_data,
    output logic        cur_pal_wr,
    output logic [1:0]  cur_pal_addr,
    output logic [23:0] cur_pal_data,

    // clk_vga read ports for reset-free M10Ks
    input  logic [11:0] vga_font_addr,
    output logic [7:0]  vga_font_data,
    input  logic [7:0]  vga_lut_r_addr,
    input  logic [7:0]  vga_lut_g_addr,
    input  logic [7:0]  vga_lut_b_addr,
    output logic [7:0]  vga_lut_r_data,
    output logic [7:0]  vga_lut_g_data,
    output logic [7:0]  vga_lut_b_data,
    input  logic [8:0]  vga_cur_addr,
    output logic [7:0]  vga_cur_p0_data,
    output logic [7:0]  vga_cur_p1_data
);

    // -------------------------------------------------------------------------
    // Reset-free M10K memories
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [7:0] font_ram [0:4095];
    logic        font_wr_en;
    logic [11:0] font_wr_addr;
    logic [7:0]  font_wr_data, vga_font_q;

    always_ff @(posedge clk_cpu) if (font_wr_en) font_ram[font_wr_addr] <= font_wr_data;
    always_ff @(posedge clk_vga) vga_font_q <= font_ram[vga_font_addr];
    assign vga_font_data = vga_font_q;

    logic        io_rd_pend_q, io_rd_is_dac_q, io_rd_lock6_q;
    logic [7:0]  dac_widx_q, dac_ridx_q, dac_tmp_r_q, dac_tmp_g_q, dac_pixmask_q;
    logic [9:0]  cur_ram_ptr_q;

    (* ramstyle = "M10K" *) logic [7:0]  pal_r_ram   [0:255];
    (* ramstyle = "M10K" *) logic [7:0]  pal_g_ram   [0:255];
    (* ramstyle = "M10K" *) logic [7:0]  pal_b_ram   [0:255];
    (* ramstyle = "M10K" *) logic [23:0] pal_cpu_ram [0:255];

    logic        pal_wr_en;
    logic [7:0]  pal_wr_addr, pal_wr_r, pal_wr_g, pal_wr_b, pal_rd_addr;
    logic [23:0] pal_cpu_q;
    logic [7:0]  vga_lut_r_q, vga_lut_g_q, vga_lut_b_q;

    always_ff @(posedge clk_cpu) begin
        if (pal_wr_en) begin
            pal_r_ram[pal_wr_addr]   <= pal_wr_r;
            pal_g_ram[pal_wr_addr]   <= pal_wr_g;
            pal_b_ram[pal_wr_addr]   <= pal_wr_b;
            pal_cpu_ram[pal_wr_addr] <= {pal_wr_r, pal_wr_g, pal_wr_b};
        end
        if (!io_rd_pend_q) pal_cpu_q <= pal_cpu_ram[dac_ridx_q];
    end
    always_ff @(posedge clk_vga) begin
        vga_lut_r_q <= pal_r_ram[vga_lut_r_addr];
        vga_lut_g_q <= pal_g_ram[vga_lut_g_addr];
        vga_lut_b_q <= pal_b_ram[vga_lut_b_addr];
    end
    assign vga_lut_r_data = vga_lut_r_q;
    assign vga_lut_g_data = vga_lut_g_q;
    assign vga_lut_b_data = vga_lut_b_q;

    (* ramstyle = "M10K" *) logic [7:0] cur_p0_ram  [0:511];
    (* ramstyle = "M10K" *) logic [7:0] cur_p1_ram  [0:511];
    (* ramstyle = "M10K" *) logic [7:0] cur_cpu_ram [0:1023];

    logic        cur_wr_en;
    logic [9:0]  cur_wr_addr;
    logic [7:0]  cur_wr_data, cur_cpu_q, vga_cur_p0_q, vga_cur_p1_q;

    always_ff @(posedge clk_cpu) begin
        if (cur_wr_en) begin
            if (!cur_wr_addr[9]) cur_p0_ram[cur_wr_addr[8:0]] <= cur_wr_data;
            else                 cur_p1_ram[cur_wr_addr[8:0]] <= cur_wr_data;
            cur_cpu_ram[cur_wr_addr] <= cur_wr_data;
        end
        if (!io_rd_pend_q) cur_cpu_q <= cur_cpu_ram[cur_ram_ptr_q];
    end
    always_ff @(posedge clk_vga) begin
        vga_cur_p0_q <= cur_p0_ram[vga_cur_addr];
        vga_cur_p1_q <= cur_p1_ram[vga_cur_addr];
    end
    assign vga_cur_p0_data = vga_cur_p0_q;
    assign vga_cur_p1_data = vga_cur_p1_q;

    // 256 x 8 reset-free M10K indirect shadow for VGA & TVP3026 readback (1 M10K)
    (* ramstyle = "M10K" *) logic [7:0] reg_shadow_ram [0:255];
    logic       shd_wr_en;
    logic [7:0] shd_wr_addr, shd_wr_data, shd_rd_addr_comb, shd_rd_q;

    always_ff @(posedge clk_cpu) begin
        if (shd_wr_en) reg_shadow_ram[shd_wr_addr] <= shd_wr_data;
        if (!io_rd_pend_q) shd_rd_q <= reg_shadow_ram[shd_rd_addr_comb];
    end

    // -------------------------------------------------------------------------
    // Live VGA, CRTCEXT & TI TVP3026 registers
    // -------------------------------------------------------------------------
    logic [7:0] misc_q;
    logic [4:0] crtc_idx_q, attr_idx_q;
    logic [2:0] seq_idx_q, crtcext_idx_q;
    logic [3:0] gc_idx_q;
    logic       attr_pas_q, attr_ff_q;

    logic [1:0] sr01_q; // {bit5: screen_off, bit0: dot8}
    logic [3:0] sr02_q;
    logic [1:0] sr04_q; // {bit3: chain4, bit2: oe_dis}
    logic [3:0] gr00_q, gr01_q, gr02_q, gr06_q, gr07_q;
    logic [4:0] gr03_q;
    logic [1:0] gr04_q;
    logic [3:0] gr05_q; // {bit4: host_oe, bit3: rmode, bit1:0: wmode}
    logic [7:0] gr08_q;
    logic [4:0] ar10_q; // {bit7: p54s, bit6: 8bit, bit5: ppm, bit3: blink, bit2: line_gfx}
    logic [3:0] ar13_q;
    logic [3:0] ar14_q;

    logic [7:0] cr00_q, cr01_q, cr04_q, cr06_q, cr07_q;
    logic [6:0] cr08_q;
    logic [4:0] cr05_q, cr0b_q;
    logic [5:0] cr0a_q;
    logic [7:0] cr09_q, cr0c_q, cr0d_q, cr0e_q, cr0f_q;
    logic [7:0] cr10_q, cr12_q, cr13_q, cr18_q;
    logic [4:0] cr11_q; // {bit7: protect, bit3:0: vse}
    logic [5:0] crtcext0_q; // {offset[9:8], startadd[19:16]}
    logic [1:0] crtcext1_q; // {hsyncstr[8], htotal[8]}
    logic [5:0] crtcext2_q; // {lc[10], vsyncstr[11:10], vdispend[10], vtotal[11:10]}
    logic [3:0] crtcext3_q; // {mgamode, scale[2:0]}
    logic [6:0] crtcext4_q;

    logic [1:0]  dac_wphase_q, dac_rphase_q, dac_cwidx_q, dac_cridx_q, dac_cwphase_q, dac_crphase_q;
    logic        dac_state_q;
    logic [11:0] cur_x_q, cur_y_q;

    logic [3:0]  xcurctrl_q;
    logic [6:0]  xtruecolor_q; // {bit7, bit6, bit5, bit3:0}
    logic        xmux_is24_q;
    logic [1:0]  xgenctrl_q;
    logic        xmisc_dac8_q;
    logic [1:0]  xgenio_ctl_q, xgenio_dat_q; // {bit4: SCL, bit2: SDA}
    logic [5:0]  xplladdr_q;
    logic [5:0]  pix_pll_q [0:2];

    // Compact 10-bit NCO fractional pixel-clock divider (0 DSPs)
    logic [9:0]  pix_clk_step_q;
    logic        pix_clk_full_q;
    logic        pll_div_busy_q;
    logic [4:0]  pll_div_cnt_q;
    logic [6:0]  pll_div_rem_q;
    logic [17:0] pll_div_quot_q;

    // -------------------------------------------------------------------------
    // DDC2B 128-byte EDID 1.3 I2C slave responder (bit 2=SDA, bit 4=SCL)
    // -------------------------------------------------------------------------
    logic       i2c_scl_prev_q, i2c_sda_prev_q, i2c_sda_low_q;
    logic [2:0] i2c_state_q;
    logic [3:0] i2c_bit_q;
    logic [7:0] i2c_shift_q;
    logic [6:0] i2c_edid_ptr_q;

    localparam logic [2:0] I2C_IDLE    = 3'd0;
    localparam logic [2:0] I2C_ADDR    = 3'd1;
    localparam logic [2:0] I2C_ADDR_AK = 3'd2;
    localparam logic [2:0] I2C_WR_OFF  = 3'd3;
    localparam logic [2:0] I2C_WR_AK   = 3'd4;
    localparam logic [2:0] I2C_RD_DATA = 3'd5;
    localparam logic [2:0] I2C_RD_AK   = 3'd6;

    // Reset-free synchronous M10K DDC2B EDID ROM (128 x 8 = 1 M10K)
    (* romstyle = "M10K" *) logic [7:0] edid_mem [0:127];
    logic [6:0] edid_rd_addr;
    logic [7:0] edid_rd_byte;

    initial begin
        for (int i = 0; i < 128; i = i + 1) edid_mem[i] = 8'h00;
        for (int i = 1; i <= 6; i = i + 1) edid_mem[i] = 8'hFF;
        edid_mem[7'd8]   = 8'h36; edid_mem[7'd9]   = 8'h98;
        edid_mem[7'd10]  = 8'h64; edid_mem[7'd11]  = 8'h20;
        edid_mem[7'd16]  = 8'd1;  edid_mem[7'd17]  = 8'd7;
        edid_mem[7'd18]  = 8'd1;  edid_mem[7'd19]  = 8'd3;
        edid_mem[7'd20]  = 8'h0E; edid_mem[7'd21]  = 8'd34;
        edid_mem[7'd22]  = 8'd27; edid_mem[7'd23]  = 8'd120;
        edid_mem[7'd24]  = 8'hEA; edid_mem[7'd35]  = 8'hBF;
        edid_mem[7'd36]  = 8'hEF;
        edid_mem[7'd38]  = 8'h81; edid_mem[7'd39]  = 8'h80;
        edid_mem[7'd40]  = 8'h61; edid_mem[7'd41]  = 8'h40;
        edid_mem[7'd42]  = 8'h45; edid_mem[7'd43]  = 8'h40;
        edid_mem[7'd44]  = 8'h31; edid_mem[7'd45]  = 8'h40;
        for (int i = 46; i <= 53; i = i + 1) edid_mem[i] = 8'h01;
        edid_mem[7'd54]  = 8'h30; edid_mem[7'd55]  = 8'h2A;
        edid_mem[7'd56]  = 8'h00; edid_mem[7'd57]  = 8'h98;
        edid_mem[7'd58]  = 8'h51; edid_mem[7'd59]  = 8'h00;
        edid_mem[7'd60]  = 8'h2A; edid_mem[7'd61]  = 8'h40;
        edid_mem[7'd62]  = 8'h30; edid_mem[7'd63]  = 8'h70;
        edid_mem[7'd64]  = 8'h13; edid_mem[7'd66]  = 8'h54;
        edid_mem[7'd67]  = 8'h0E; edid_mem[7'd68]  = 8'h11;
        edid_mem[7'd71]  = 8'h1E; edid_mem[7'd127] = 8'hBC;
    end

    assign edid_rd_addr = (i2c_state_q == I2C_RD_AK) ? (i2c_edid_ptr_q + 7'd1) : i2c_edid_ptr_q;
    always_ff @(posedge clk_cpu) begin
        edid_rd_byte <= edid_mem[edid_rd_addr];
    end

    logic i2c_scl_line, i2c_sda_line;
    assign i2c_scl_line = ~(xgenio_ctl_q[1] & ~xgenio_dat_q[1]);
    assign i2c_sda_line = ~(xgenio_ctl_q[0] & ~xgenio_dat_q[0]) & ~i2c_sda_low_q;

    // -------------------------------------------------------------------------
    // Register I/O read/write muxing
    // -------------------------------------------------------------------------
    logic [1:0] io_rd_src_q, io_rd_pal_ch_q;
    logic [7:0] io_rd_imm_q;

    localparam logic [1:0] RDSRC_IMM = 2'd0;
    localparam logic [1:0] RDSRC_SHD = 2'd1;
    localparam logic [1:0] RDSRC_PAL = 2'd2;
    localparam logic [1:0] RDSRC_CUR = 2'd3;

    logic       vga_is_dac_port, any_dac_valid, any_dac_we;
    logic [3:0] vga_to_dac_addr, any_dac_addr;
    logic [7:0] any_dac_wdata;

    always_comb begin
        vga_is_dac_port = (vga_io_port >= 7'h16) && (vga_io_port <= 7'h19);
        case (vga_io_port[1:0])
            2'd2: vga_to_dac_addr = 4'h2; // 0x3C6
            2'd3: vga_to_dac_addr = 4'h3; // 0x3C7
            2'd0: vga_to_dac_addr = 4'h0; // 0x3C8
            2'd1: vga_to_dac_addr = 4'h1; // 0x3C9
        endcase
        any_dac_valid = dac_valid | (vga_io_valid & vga_is_dac_port);
        any_dac_we    = dac_valid ? dac_we    : vga_io_we;
        any_dac_addr  = dac_valid ? dac_addr  : vga_to_dac_addr;
        any_dac_wdata = dac_valid ? dac_wdata : vga_io_wdata;
    end

    function automatic logic [7:0] dac_scale_in(input logic [7:0] v, input logic mode8);
        return mode8 ? v : {v[5:0], v[5:4]};
    endfunction
    function automatic logic [7:0] dac_scale_out(input logic [7:0] v, input logic mode8);
        return mode8 ? v : {2'b00, v[7:2]};
    endfunction

    // Power-of-2 aligned indirect shadow banks (0 adders!):
    // 0x00=CRTC, 0x20=SEQ, 0x30=GC, 0x40=ATTR, 0x60=CRTCEXT, 0x80=TVP3026, 0xC0=CUR_PAL
    always_comb begin
        logic [2:0] bank_sel;
        if (dac_valid && (dac_addr == 4'h5))      bank_sel = 3'd6;
        else if (dac_valid)                       bank_sel = 3'd5;
        else if (vga_io_port == 7'h10 || vga_io_port == 7'h11) bank_sel = 3'd3;
        else if (vga_io_port == 7'h15)            bank_sel = 3'd1;
        else if (vga_io_port == 7'h1F)            bank_sel = 3'd2;
        else if (vga_io_port == 7'h2F)            bank_sel = 3'd4;
        else                                      bank_sel = 3'd0;

        case (bank_sel)
            3'd0:    shd_rd_addr_comb = {3'b000, crtc_idx_q};
            3'd1:    shd_rd_addr_comb = {5'b00100, seq_idx_q};
            3'd2:    shd_rd_addr_comb = {4'b0011, gc_idx_q};
            3'd3:    shd_rd_addr_comb = {3'b010, attr_idx_q};
            3'd4:    shd_rd_addr_comb = {5'b01100, crtcext_idx_q};
            3'd5:    shd_rd_addr_comb = {2'b10, dac_widx_q[5:0]};
            default: shd_rd_addr_comb = {4'b1100, dac_we ? dac_cwidx_q : dac_cridx_q,
                                                  dac_we ? dac_cwphase_q : dac_crphase_q};
        endcase
    end

    // Combinational M10K & EGA palette write strobes (eliminates ~88 FFs!)
    always_comb begin
        logic wr_fire, cr_prot;
        wr_fire = pci_ce && !rst && !io_rd_pend_q;
        cr_prot = cr11_q[4] && (crtc_idx_q < 5'h08) && (crtc_idx_q != 5'h07);

        pal_wr_en   = wr_fire && any_dac_valid && any_dac_we && (any_dac_addr == 4'h1) && (dac_wphase_q == 2'd2);
        pal_wr_addr = dac_widx_q;
        pal_wr_r    = dac_tmp_r_q;
        pal_wr_g    = dac_tmp_g_q;
        pal_wr_b    = dac_scale_in(any_dac_wdata, xmisc_dac8_q);

        cur_wr_en   = wr_fire && any_dac_valid && any_dac_we && (any_dac_addr == 4'hB);
        cur_wr_addr = cur_ram_ptr_q;
        cur_wr_data = any_dac_wdata;

        shd_wr_en   = 1'b0;
        shd_wr_addr = shd_rd_addr_comb;
        shd_wr_data = (any_dac_valid && (any_dac_addr == 4'h5))
                      ? dac_scale_in(any_dac_wdata, xmisc_dac8_q)
                      : (any_dac_valid ? any_dac_wdata : vga_io_wdata);
        if (wr_fire) begin
            if (any_dac_valid && any_dac_we && ((any_dac_addr == 4'hA) || (any_dac_addr == 4'h5))) begin
                shd_wr_en = 1'b1;
            end else if (!any_dac_valid && vga_io_valid && vga_io_we) begin
                case (vga_io_port)
                    7'h10:        shd_wr_en = attr_ff_q;
                    7'h15, 7'h1F: shd_wr_en = 1'b1;
                    7'h2F:        shd_wr_en = (crtcext_idx_q < 3'd6);
                    7'h05, 7'h25: shd_wr_en = !cr_prot && (vga_io_port[5] == misc_q[0]);
                    default:      shd_wr_en = 1'b0;
                endcase
            end
        end

        ega_pal_wr   = wr_fire && !any_dac_valid && vga_io_valid && vga_io_we &&
                       (vga_io_port == 7'h10) && attr_ff_q && !attr_idx_q[4];
        ega_pal_addr = attr_idx_q[3:0];
        ega_pal_data = vga_io_wdata[5:0];

        cur_pal_wr   = wr_fire && any_dac_valid && any_dac_we && (any_dac_addr == 4'h5) &&
                       (dac_cwphase_q == 2'd2) && (dac_cwidx_q != 2'd0);
        cur_pal_addr = dac_cwidx_q;
        cur_pal_data = {dac_tmp_r_q, dac_tmp_g_q, dac_scale_in(any_dac_wdata, xmisc_dac8_q)};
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
            RDSRC_SHD: rd_mux_val = io_rd_lock6_q ? (shd_rd_q | 8'h40) : shd_rd_q;
            RDSRC_PAL: rd_mux_val = dac_scale_out((io_rd_pal_ch_q == 2'd3) ? shd_rd_q : pal_ch_raw, xmisc_dac8_q);
            RDSRC_CUR: rd_mux_val = cur_cpu_q;
            default:   rd_mux_val = io_rd_imm_q;
        endcase
    end

    assign vga_io_rdata   = rd_mux_val;
    assign dac_rdata      = rd_mux_val;
    assign vga_io_ready   = vga_io_we ? 1'b1 : (io_rd_pend_q && !io_rd_is_dac_q);
    assign dac_ready      = dac_we    ? 1'b1 : (io_rd_pend_q &&  io_rd_is_dac_q);
    assign fast_3da_rdata = {4'd0, disp_vsync_cpu, 2'b00, ~disp_de_cpu};

    // -------------------------------------------------------------------------
    // Register, TVP3026, DDC2B I2C & 10-bit PLL NCO Sequential Block
    // -------------------------------------------------------------------------
    logic        pll_calc_trig;
    logic [17:0] pll_num_init;

    always_comb begin
        logic [6:0]  m_val;
        logic [17:0] m_mul;
        m_val        = 7'd65 - {1'b0, pix_pll_q[1]};
        // 1086 ≈ 1024 + 64 = (m_val << 10) + (m_val << 6) (0.18% of 8*14.318/108*1024)
        m_mul        = {1'b0, m_val, 10'd0} + {5'd0, m_val, 6'd0};
        pll_num_init = m_mul >> pix_pll_q[2][1:0];
    end

    always_ff @(posedge clk_cpu) begin
        pll_calc_trig <= 1'b0;

        if (rst) begin
            misc_q         <= 8'h63;
            crtc_idx_q     <= 5'd0;
            seq_idx_q      <= 3'd0;
            gc_idx_q       <= 4'd0;
            attr_idx_q     <= 5'd0;
            attr_pas_q     <= 1'b1;
            attr_ff_q      <= 1'b0;
            crtcext_idx_q  <= 3'd0;

            sr01_q         <= 2'b11; // Reset screen_off=1 (SR01[5]=1) until VGA BIOS enables display
            sr02_q         <= 4'hF;
            sr04_q         <= 2'b00;
            gr00_q         <= 4'h0;
            gr01_q         <= 4'h0;
            gr02_q         <= 4'h0;
            gr03_q         <= 5'h0;
            gr04_q         <= 2'd0;
            gr05_q         <= 4'b1000;
            gr06_q         <= 4'hE;
            gr07_q         <= 4'hF;
            gr08_q         <= 8'hFF;
            ar10_q         <= 5'b00011;
            ar13_q         <= 4'h8;
            ar14_q         <= 4'h0;

            cr00_q         <= 8'd95;
            cr01_q         <= 8'd79;
            cr04_q         <= 8'd82;
            cr05_q         <= 5'h12;
            cr06_q         <= 8'hBF;
            cr07_q         <= 8'h1F;
            cr08_q         <= 7'h00;
            cr09_q         <= 8'h4F;
            cr0a_q         <= 6'h0D;
            cr0b_q         <= 5'h0E;
            cr0c_q         <= 8'h00;
            cr0d_q         <= 8'h00;
            cr0e_q         <= 8'h00;
            cr0f_q         <= 8'h00;
            cr10_q         <= 8'h9C;
            cr11_q         <= 5'h1E;
            cr12_q         <= 8'h8F;
            cr13_q         <= 8'd40;
            cr18_q         <= 8'hFF;

            crtcext0_q     <= 6'h00;
            crtcext1_q     <= 2'h0;
            crtcext2_q     <= 6'h00;
            crtcext3_q     <= 4'h0;
            crtcext4_q     <= 7'h00;

            dac_widx_q     <= 8'h00;
            dac_ridx_q     <= 8'h00;
            dac_wphase_q   <= 2'd0;
            dac_rphase_q   <= 2'd0;
            dac_state_q    <= 1'b0;
            dac_pixmask_q  <= 8'hFF;
            dac_cwidx_q    <= 2'd0;
            dac_cridx_q    <= 2'd0;
            dac_cwphase_q  <= 2'd0;
            dac_crphase_q  <= 2'd0;
            cur_x_q        <= 12'd0;
            cur_y_q        <= 12'd0;
            cur_ram_ptr_q  <= 10'd0;

            xcurctrl_q     <= 4'h0;
            xtruecolor_q   <= 7'h40;
            xmux_is24_q    <= 1'b0;
            xgenctrl_q     <= 2'h0;
            xmisc_dac8_q   <= 1'b0;
            xgenio_ctl_q   <= 2'b00;
            xgenio_dat_q   <= 2'b11;
            xplladdr_q     <= 6'h00;
            pix_pll_q[0]   <= 6'd54;
            pix_pll_q[1]   <= 6'd55;
            pix_pll_q[2]   <= 6'd2;

            pix_clk_step_q <= 10'd239;
            pix_clk_full_q <= 1'b0;
            pll_div_busy_q <= 1'b0;
            pll_div_cnt_q  <= 5'd0;

            i2c_scl_prev_q <= 1'b1;
            i2c_sda_prev_q <= 1'b1;
            i2c_state_q    <= I2C_IDLE;
            i2c_bit_q      <= 4'd0;
            i2c_edid_ptr_q <= 7'd0;
            i2c_sda_low_q  <= 1'b0;

            io_rd_pend_q    <= 1'b0;
            io_rd_is_dac_q  <= 1'b0;
            io_rd_lock6_q   <= 1'b0;
            io_rd_src_q     <= RDSRC_IMM;
            io_rd_pal_ch_q  <= 2'd0;
        end else begin
            // Compact 18-bit / 7-bit restoring divider -> 10-bit NCO step
            if (pll_calc_trig) begin
                pll_div_busy_q <= 1'b1;
                pll_div_cnt_q  <= 5'd18;
                pll_div_rem_q  <= 7'd0;
                pll_div_quot_q <= pll_num_init;
            end else if (pll_div_busy_q) begin
                logic [6:0] pll_den;
                logic [7:0] rem_s;
                pll_den = 7'd65 - {1'b0, pix_pll_q[0]};
                rem_s   = {pll_div_rem_q, pll_div_quot_q[17]};
                if (rem_s >= {1'b0, pll_den}) begin
                    pll_div_rem_q  <= rem_s[6:0] - pll_den;
                    pll_div_quot_q <= {pll_div_quot_q[16:0], 1'b1};
                end else begin
                    pll_div_rem_q  <= rem_s[6:0];
                    pll_div_quot_q <= {pll_div_quot_q[16:0], 1'b0};
                end
                if (pll_div_cnt_q == 5'd1) begin
                    pll_div_busy_q <= 1'b0;
                    if (|pll_div_quot_q[16:9]) begin
                        pix_clk_full_q <= 1'b1;
                        pix_clk_step_q <= 10'h3FF;
                    end else begin
                        pix_clk_full_q <= 1'b0;
                        pix_clk_step_q <= {pll_div_quot_q[8:0], (rem_s >= {1'b0, pll_den})};
                    end
                end else begin
                    pll_div_cnt_q <= pll_div_cnt_q - 5'd1;
                end
            end

            // DDC2B I2C slave FSM
            i2c_scl_prev_q <= i2c_scl_line;
            i2c_sda_prev_q <= i2c_sda_line;
            if (i2c_scl_line && i2c_scl_prev_q && i2c_sda_prev_q && !i2c_sda_line) begin
                i2c_state_q   <= I2C_ADDR;
                i2c_bit_q     <= 4'd0;
                i2c_sda_low_q <= 1'b0;
            end else if (i2c_scl_line && i2c_scl_prev_q && !i2c_sda_prev_q && i2c_sda_line) begin
                i2c_state_q   <= I2C_IDLE;
                i2c_sda_low_q <= 1'b0;
            end else begin
                if (i2c_scl_line && !i2c_scl_prev_q) begin
                    if ((i2c_state_q == I2C_ADDR) || (i2c_state_q == I2C_WR_OFF)) begin
                        i2c_shift_q <= {i2c_shift_q[6:0], i2c_sda_line};
                        i2c_bit_q   <= i2c_bit_q + 4'd1;
                    end else if (i2c_state_q == I2C_RD_AK) begin
                        if (i2c_sda_line) begin
                            i2c_state_q <= I2C_IDLE;
                        end else begin
                            i2c_edid_ptr_q <= i2c_edid_ptr_q + 7'd1;
                            i2c_shift_q    <= edid_rd_byte;
                            i2c_bit_q      <= 4'd0;
                            i2c_state_q    <= I2C_RD_DATA;
                        end
                    end
                end
                if (!i2c_scl_line && i2c_scl_prev_q) begin
                    case (i2c_state_q)
                        I2C_ADDR: if (i2c_bit_q == 4'd8) begin
                            i2c_sda_low_q <= (i2c_shift_q[7:1] == 7'h50);
                            i2c_state_q   <= (i2c_shift_q[7:1] == 7'h50) ? I2C_ADDR_AK : I2C_IDLE;
                        end
                        I2C_ADDR_AK: begin
                            if (i2c_shift_q[0]) begin
                                i2c_shift_q   <= {edid_rd_byte[6:0], 1'b0};
                                i2c_sda_low_q <= ~edid_rd_byte[7];
                                i2c_bit_q     <= 4'd1;
                                i2c_state_q   <= I2C_RD_DATA;
                            end else begin
                                i2c_sda_low_q <= 1'b0;
                                i2c_bit_q     <= 4'd0;
                                i2c_state_q   <= I2C_WR_OFF;
                            end
                        end
                        I2C_WR_OFF: if (i2c_bit_q == 4'd8) begin
                            i2c_edid_ptr_q <= i2c_shift_q[6:0];
                            i2c_sda_low_q  <= 1'b1;
                            i2c_state_q    <= I2C_WR_AK;
                        end
                        I2C_WR_AK: begin
                            i2c_sda_low_q <= 1'b0;
                            i2c_bit_q     <= 4'd0;
                            i2c_state_q   <= I2C_WR_OFF;
                        end
                        I2C_RD_DATA: begin
                            if (i2c_bit_q == 4'd8) begin
                                i2c_sda_low_q <= 1'b0;
                                i2c_state_q   <= I2C_RD_AK;
                            end else begin
                                i2c_sda_low_q <= ~i2c_shift_q[7];
                                i2c_shift_q   <= {i2c_shift_q[6:0], 1'b0};
                                i2c_bit_q     <= i2c_bit_q + 4'd1;
                            end
                        end
                        default: i2c_sda_low_q <= 1'b0;
                    endcase
                end
            end

            if (pci_ce) begin
                if (fast_3da_clr) attr_ff_q <= 1'b0;
                if (io_rd_pend_q) begin
                    io_rd_pend_q <= 1'b0;
                end else if (any_dac_valid) begin
                    if (any_dac_we) begin
                        case (any_dac_addr)
                            4'h0: begin
                                dac_widx_q    <= any_dac_wdata;
                                dac_wphase_q  <= 2'd0;
                                dac_state_q   <= 1'b1;
                                cur_ram_ptr_q <= {xcurctrl_q[3:2], any_dac_wdata};
                            end
                            4'h1: begin
                                logic [7:0] sc;
                                sc = dac_scale_in(any_dac_wdata, xmisc_dac8_q);
                                case (dac_wphase_q)
                                    2'd0: begin dac_tmp_r_q <= sc; dac_wphase_q <= 2'd1; end
                                    2'd1: begin dac_tmp_g_q <= sc; dac_wphase_q <= 2'd2; end
                                    default: begin
                                        dac_widx_q   <= dac_widx_q + 8'd1;
                                        dac_wphase_q <= 2'd0;
                                    end
                                endcase
                            end
                            4'h2: dac_pixmask_q <= any_dac_wdata;
                            4'h3: begin dac_ridx_q <= any_dac_wdata; dac_rphase_q <= 2'd0; dac_state_q <= 1'b0; end
                            4'h4: begin dac_cwidx_q <= any_dac_wdata[1:0]; dac_cwphase_q <= 2'd0; end
                            4'h5: begin
                                logic [7:0] sc;
                                sc = dac_scale_in(any_dac_wdata, xmisc_dac8_q);
                                case (dac_cwphase_q)
                                    2'd0: begin dac_tmp_r_q <= sc; dac_cwphase_q <= 2'd1; end
                                    2'd1: begin dac_tmp_g_q <= sc; dac_cwphase_q <= 2'd2; end
                                    default: begin
                                        dac_cwidx_q   <= dac_cwidx_q + 2'd1;
                                        dac_cwphase_q <= 2'd0;
                                    end
                                endcase
                            end
                            4'h7: begin dac_cridx_q <= any_dac_wdata[1:0]; dac_crphase_q <= 2'd0; end
                            4'hA: begin
                                case (dac_widx_q[5:0])
                                    6'h06: begin xcurctrl_q <= any_dac_wdata[3:0]; cur_ram_ptr_q[9:8] <= any_dac_wdata[3:2]; end
                                    6'h18: xtruecolor_q <= {any_dac_wdata[7:5], any_dac_wdata[3:0]};
                                    6'h19: xmux_is24_q  <= (any_dac_wdata == 8'h5C);
                                    6'h1D: xgenctrl_q   <= any_dac_wdata[1:0];
                                    6'h1E: xmisc_dac8_q <= any_dac_wdata[3];
                                    6'h2A: xgenio_ctl_q <= {any_dac_wdata[4], any_dac_wdata[2]};
                                    6'h2B: xgenio_dat_q <= {any_dac_wdata[4], any_dac_wdata[2]};
                                    6'h2C: xplladdr_q   <= any_dac_wdata[5:0];
                                    6'h2D: begin
                                        if (xplladdr_q[1:0] <= 2'd2) pix_pll_q[xplladdr_q[1:0]] <= any_dac_wdata[5:0];
                                        if (xplladdr_q[1:0] == 2'd2) pll_calc_trig <= 1'b1;
                                        if (xplladdr_q[1:0] != 2'd3) xplladdr_q[1:0] <= xplladdr_q[1:0] + 2'd1;
                                    end
                                    6'h2E: if (xplladdr_q[3:2] != 2'd3) xplladdr_q[3:2] <= xplladdr_q[3:2] + 2'd1;
                                    6'h2F: if (xplladdr_q[5:4] != 2'd3) xplladdr_q[5:4] <= xplladdr_q[5:4] + 2'd1;
                                    default: ;
                                endcase
                            end
                            4'hB: cur_ram_ptr_q <= cur_ram_ptr_q + 10'd1;
                            4'hC: cur_x_q[7:0]  <= any_dac_wdata;
                            4'hD: cur_x_q[11:8] <= any_dac_wdata[3:0];
                            4'hE: cur_y_q[7:0]  <= any_dac_wdata;
                            4'hF: cur_y_q[11:8] <= any_dac_wdata[3:0];
                            default: ;
                        endcase
                    end else begin
                        io_rd_pend_q    <= 1'b1;
                        io_rd_is_dac_q  <= dac_valid;
                        io_rd_lock6_q   <= 1'b0;
                        io_rd_src_q     <= RDSRC_IMM;
                        io_rd_imm_q     <= 8'h00;
                        case (any_dac_addr)
                            4'h0: io_rd_imm_q <= dac_widx_q;
                            4'h1: begin
                                io_rd_src_q    <= RDSRC_PAL;
                                io_rd_pal_ch_q <= dac_rphase_q;
                                if (dac_rphase_q == 2'd2) begin dac_rphase_q <= 2'd0; dac_ridx_q <= dac_ridx_q + 8'd1; end
                                else dac_rphase_q <= dac_rphase_q + 2'd1;
                            end
                            4'h2: io_rd_imm_q <= dac_pixmask_q;
                            4'h3: io_rd_imm_q <= dac_valid ? dac_ridx_q : (dac_state_q ? 8'h00 : 8'h03);
                            4'h4: io_rd_imm_q <= {6'd0, dac_cwidx_q};
                            4'h5: begin
                                io_rd_src_q    <= (dac_cridx_q == 2'd0) ? RDSRC_IMM : RDSRC_PAL;
                                io_rd_pal_ch_q <= 2'd3;
                                if (dac_crphase_q == 2'd2) begin dac_crphase_q <= 2'd0; dac_cridx_q <= dac_cridx_q + 2'd1; end
                                else dac_crphase_q <= dac_crphase_q + 2'd1;
                            end
                            4'h7: io_rd_imm_q <= {6'd0, dac_cridx_q};
                            4'hA: begin
                                case (dac_widx_q[5:0])
                                    6'h01: io_rd_imm_q <= 8'h21;
                                    6'h2B: io_rd_imm_q <= {3'b000, i2c_scl_line, 1'b0, i2c_sda_line, 2'b00};
                                    6'h2D: io_rd_imm_q <= {1'b0, xplladdr_q[1],
                                                           (xplladdr_q[1:0] <= 2'd2) ? pix_pll_q[xplladdr_q[1:0]] : 6'd0};
                                    6'h2E: begin io_rd_src_q <= RDSRC_SHD; io_rd_lock6_q <= xplladdr_q[3]; end
                                    6'h2F: begin io_rd_src_q <= RDSRC_SHD; io_rd_lock6_q <= xplladdr_q[5]; end
                                    6'h39: begin io_rd_src_q <= RDSRC_SHD; io_rd_lock6_q <= 1'b1; end
                                    6'h3A: io_rd_imm_q <= 8'h00;
                                    6'h3F: io_rd_imm_q <= 8'h26;
                                    default: io_rd_src_q <= RDSRC_SHD;
                                endcase
                            end
                            4'hB: begin io_rd_src_q <= RDSRC_CUR; cur_ram_ptr_q <= cur_ram_ptr_q + 10'd1; end
                            4'hC: io_rd_imm_q <= cur_x_q[7:0];
                            4'hD: io_rd_imm_q <= {4'd0, cur_x_q[11:8]};
                            4'hE: io_rd_imm_q <= cur_y_q[7:0];
                            4'hF: io_rd_imm_q <= {4'd0, cur_y_q[11:8]};
                            default: ;
                        endcase
                    end
                end else if (vga_io_valid) begin
                    if (vga_io_we) begin
                        case (vga_io_port)
                            7'h10: begin
                                if (!attr_ff_q) begin
                                    attr_idx_q <= vga_io_wdata[4:0];
                                    attr_pas_q <= vga_io_wdata[5];
                                    attr_ff_q  <= 1'b1;
                                end else begin
                                    attr_ff_q <= 1'b0;
                                    if (attr_idx_q == 5'h10)      ar10_q <= {vga_io_wdata[7:5], vga_io_wdata[3:2]};
                                    else if (attr_idx_q == 5'h13) ar13_q <= vga_io_wdata[3:0];
                                    else if (attr_idx_q == 5'h14) ar14_q <= vga_io_wdata[3:0];
                                end
                            end
                            7'h12: misc_q    <= vga_io_wdata;
                            7'h14: seq_idx_q <= vga_io_wdata[2:0];
                            7'h15: begin
                                case (seq_idx_q)
                                    3'd1: sr01_q <= {vga_io_wdata[5], vga_io_wdata[0]};
                                    3'd2: sr02_q <= vga_io_wdata[3:0];
                                    3'd4: sr04_q <= vga_io_wdata[3:2];
                                    default: ;
                                endcase
                            end
                            7'h1E: gc_idx_q <= vga_io_wdata[3:0];
                            7'h1F: begin
                                case (gc_idx_q)
                                    4'h0: gr00_q <= vga_io_wdata[3:0];
                                    4'h1: gr01_q <= vga_io_wdata[3:0];
                                    4'h2: gr02_q <= vga_io_wdata[3:0];
                                    4'h3: gr03_q <= vga_io_wdata[4:0];
                                    4'h4: gr04_q <= vga_io_wdata[1:0];
                                    4'h5: gr05_q <= {vga_io_wdata[4:3], vga_io_wdata[1:0]};
                                    4'h6: gr06_q <= vga_io_wdata[3:0];
                                    4'h7: gr07_q <= vga_io_wdata[3:0];
                                    4'h8: gr08_q <= vga_io_wdata;
                                    default: ;
                                endcase
                            end
                            7'h04, 7'h24: if (vga_io_port[5] == misc_q[0]) crtc_idx_q <= vga_io_wdata[4:0];
                            7'h05, 7'h25: begin
                                if ((vga_io_port[5] == misc_q[0]) &&
                                    !(cr11_q[4] && (crtc_idx_q < 5'h08) && (crtc_idx_q != 5'h07))) begin
                                    case (crtc_idx_q)
                                        5'h00: cr00_q <= vga_io_wdata;
                                        5'h01: cr01_q <= vga_io_wdata;
                                        5'h04: cr04_q <= vga_io_wdata;
                                        5'h05: cr05_q <= vga_io_wdata[4:0];
                                        5'h06: cr06_q <= vga_io_wdata;
                                        5'h07: cr07_q <= cr11_q[4] ? {cr07_q[7:5], vga_io_wdata[4], cr07_q[3:0]} : vga_io_wdata;
                                        5'h08: cr08_q <= vga_io_wdata[6:0];
                                        5'h09: cr09_q <= vga_io_wdata;
                                        5'h0A: cr0a_q <= vga_io_wdata[5:0];
                                        5'h0B: cr0b_q <= vga_io_wdata[4:0];
                                        5'h0C: cr0c_q <= vga_io_wdata;
                                        5'h0D: cr0d_q <= vga_io_wdata;
                                        5'h0E: cr0e_q <= vga_io_wdata;
                                        5'h0F: cr0f_q <= vga_io_wdata;
                                        5'h10: cr10_q <= vga_io_wdata;
                                        5'h11: cr11_q <= {vga_io_wdata[7], vga_io_wdata[3:0]};
                                        5'h12: cr12_q <= vga_io_wdata;
                                        5'h13: cr13_q <= vga_io_wdata;
                                        5'h18: cr18_q <= vga_io_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                            7'h2E: crtcext_idx_q <= vga_io_wdata[2:0];
                            7'h2F: begin
                                case (crtcext_idx_q)
                                    3'd0: crtcext0_q <= vga_io_wdata[5:0];
                                    3'd1: crtcext1_q <= {vga_io_wdata[2], vga_io_wdata[0]};
                                    3'd2: crtcext2_q <= {vga_io_wdata[7:5], vga_io_wdata[2:0]};
                                    3'd3: crtcext3_q <= {vga_io_wdata[7], vga_io_wdata[2:0]};
                                    3'd4: crtcext4_q <= vga_io_wdata[6:0];
                                    default: ;
                                endcase
                            end
                            default: ;
                        endcase
                    end else begin
                        io_rd_pend_q    <= 1'b1;
                        io_rd_is_dac_q  <= 1'b0;
                        io_rd_lock6_q   <= 1'b0;
                        io_rd_src_q     <= RDSRC_IMM;
                        io_rd_imm_q     <= 8'h00;
                        case (vga_io_port)
                            7'h10: io_rd_imm_q <= {2'b00, attr_pas_q, attr_idx_q};
                            7'h11, 7'h15, 7'h1F: io_rd_src_q <= RDSRC_SHD;
                            7'h2F: begin
                                // MGA-2064W only implements CRTCEXT0..5; CRTCEXT6..7 are unimplemented
                                // (VBE 2.0 BIOS probes CRTCEXT7 with 0xA5 and aborts 4F02h if it latches)
                                if (crtcext_idx_q < 3'd6) io_rd_src_q <= RDSRC_SHD;
                            end
                            7'h05, 7'h25: begin
                                if (vga_io_port[5] == misc_q[0]) io_rd_src_q <= RDSRC_SHD;
                                else                             io_rd_imm_q <= 8'hFF;
                            end
                            7'h12: io_rd_imm_q <= 8'h10;
                            7'h14: io_rd_imm_q <= {5'd0, seq_idx_q};
                            7'h1C: io_rd_imm_q <= misc_q;
                            7'h1E: io_rd_imm_q <= {4'd0, gc_idx_q};
                            7'h04, 7'h24: io_rd_imm_q <= (vga_io_port[5] == misc_q[0]) ? {3'd0, crtc_idx_q} : 8'hFF;
                            7'h0A, 7'h2A: begin
                                if (vga_io_port[5] == misc_q[0]) begin
                                    attr_ff_q   <= 1'b0;
                                    io_rd_imm_q <= {4'd0, disp_vsync_cpu, 2'b00, ~disp_de_cpu};
                                end else begin
                                    io_rd_imm_q <= 8'hFF;
                                end
                            end
                            7'h2E: io_rd_imm_q <= {5'd0, crtcext_idx_q};
                            default: io_rd_imm_q <= 8'hFF;
                        endcase
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Compact 1-Plane-Per-Cycle VGA 4-Plane Memory Aperture Engine
    // (1/4 the ALU/WMODE logic vs 4 parallel planes!)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        VM_IDLE    = 3'd0,
        VM_DIR_REQ = 3'd1,
        VM_DIR_RSP = 3'd2,
        VM_PLN_CALC= 3'd3,
        VM_PLN_REQ = 3'd4,
        VM_PLN_RSP = 3'd5,
        VM_DONE    = 3'd6
    } vmem_st_e;

    vmem_st_e    vm_st_q;
    logic [31:0] vm_rdata_q, vm_pln_dw_q, vm_wdata_q;
    logic [22:0] vm_addr_q;
    logic [3:0]  vm_be_q;
    logic        vm_we_q, vm_direct_q, vm_is_vbe_q;
    logic [1:0]  vm_lane_q, vm_plane_q;
    logic [31:0] vga_latch_q;

    wire  [7:0]  vm_cpu_b_c = vm_wdata_q[{vm_lane_q, 3'b000} +: 8];

    logic vm_is_banked, vm_is_chain4, vm_is_text_oe, vm_dir_text_oe;
    assign vm_is_banked   = crtcext3_q[3];
    assign vm_is_chain4   = !crtcext3_q[3] && sr04_q[1];
    assign vm_is_text_oe  = !crtcext3_q[3] && !sr04_q[1] && gr05_q[3] && !sr04_q[0];
    assign vm_dir_text_oe = !vm_direct_q && vm_is_text_oe;

    logic [15:0] pln_off;
    assign pln_off = {vm_addr_q[15:2], vm_lane_q};

    // Single-plane Write Mode 0..3 + Rotate + ALU + Set/Reset + BitMask (1 plane/cycle!)
    logic [7:0] pln_calc_byte;
    always_comb begin
        logic [15:0] rot16;
        logic [7:0]  rot_b, lp, sp, alup, m3;
        logic [3:0]  cpu_lo;
        rot16  = {vm_cpu_b_c, vm_cpu_b_c} >> gr03_q[2:0];
        rot_b  = rot16[7:0];
        lp     = vga_latch_q[{vm_plane_q, 3'b000} +: 8];
        sp     = 8'd0;
        alup   = 8'd0;
        m3     = rot_b & gr08_q;
        cpu_lo = vm_cpu_b_c[3:0];
        case (gr05_q[1:0])
            2'd0: sp = gr01_q[vm_plane_q] ? {8{gr00_q[vm_plane_q]}} : rot_b;
            2'd2: sp = {8{cpu_lo[vm_plane_q]}};
            default: sp = {8{gr00_q[vm_plane_q]}};
        endcase
        case (gr03_q[4:3])
            2'b00: alup = sp;
            2'b01: alup = sp & lp;
            2'b10: alup = sp | lp;
            2'b11: alup = sp ^ lp;
        endcase
        case (gr05_q[1:0])
            2'd1:    pln_calc_byte = lp;
            2'd3:    pln_calc_byte = (alup & m3) | (lp & ~m3);
            default: pln_calc_byte = (alup & gr08_q) | (lp & ~gr08_q);
        endcase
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

    logic [22:0] vm_baddr_c;
    logic [3:0]  vm_eff_be_c;
    always_comb begin
        vm_baddr_c  = vm_direct_q ? vm_addr_q : {(vm_is_banked ? crtcext4_q : 7'd0), vm_addr_q[15:0]};
        vm_eff_be_c = (!vm_direct_q && vm_is_chain4) ? (vm_be_q & sr02_q) : vm_be_q;

        vga_ddr_req.valid    = (vm_st_q == VM_DIR_REQ) || (vm_st_q == VM_PLN_REQ);
        vga_ddr_req.we       = vm_we_q;
        vga_ddr_req.burstcnt = 8'd1;
        if (vm_st_q == VM_PLN_REQ) begin
            vga_ddr_req.addr  = {DDR3_WRAM_BASE[28:20], 5'd0, pln_off[15:1]};
            vga_ddr_req.wdata = {vm_pln_dw_q, vm_pln_dw_q};
            vga_ddr_req.be    = pln_off[0] ? {sr02_q, 4'b0000} : {4'b0000, sr02_q};
        end else begin
            vga_ddr_req.addr  = vm_is_vbe_q    ? {DDR3_VBE_BASE[28:13], vm_addr_q[15:3]} :
                                vm_dir_text_oe ? {DDR3_WRAM_BASE[28:20], 7'd0, vm_addr_q[14:2]} :
                                                 {DDR3_WRAM_BASE[28:20], vm_baddr_c[22:3]};
            vga_ddr_req.wdata = {vm_wdata_q[31:16],
                                 vm_dir_text_oe ? vm_wdata_q[31:16] : vm_wdata_q[15:0],
                                 vm_wdata_q};
            vga_ddr_req.be    = vm_dir_text_oe ? {2'b00, vm_be_q[3:2], 2'b00, vm_be_q[1:0]} :
                                (vm_baddr_c[2] ? {vm_eff_be_c, 4'b0000} : {4'b0000, vm_eff_be_c});
        end
    end

    assign vmem_rdata = vm_rdata_q;
    assign vmem_ready = (vm_st_q == VM_DONE);

    // Reset-free planar byte-enabled write buffer (avoids 13:1 mux on vm_rdata_q)
    always_ff @(posedge clk_cpu) begin
        if (vm_st_q == VM_PLN_CALC)
            vm_pln_dw_q[{vm_plane_q, 3'b000} +: 8] <= pln_calc_byte;
    end

    always_ff @(posedge clk_cpu) begin
        font_wr_en <= 1'b0;
        if (rst) begin
            vm_st_q     <= VM_IDLE;
            vm_rdata_q  <= 32'd0;
            vm_wdata_q  <= 32'd0;
            vm_addr_q   <= 23'd0;
            vm_be_q     <= 4'd0;
            vm_we_q     <= 1'b0;
            vm_direct_q <= 1'b0;
            vm_is_vbe_q <= 1'b0;
            vm_lane_q   <= 2'd0;
            vm_plane_q  <= 2'd0;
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
                    vm_is_vbe_q <= vmem_is_vbe;
                    if (vmem_valid) begin
                        if (vmem_be == 4'b0000) begin
                            vm_st_q <= VM_DONE;
                        end else if (vmem_direct || vm_is_banked || vm_is_chain4 || vm_is_text_oe) begin
                            vm_st_q <= VM_DIR_REQ;
                        end else begin
                            if (vmem_be[0])      vm_lane_q <= 2'd0;
                            else if (vmem_be[1]) vm_lane_q <= 2'd1;
                            else if (vmem_be[2]) vm_lane_q <= 2'd2;
                            else                 vm_lane_q <= 2'd3;
                            vm_plane_q <= 2'd0;
                            vm_st_q    <= vmem_we ? VM_PLN_CALC : VM_PLN_REQ;
                        end
                    end
                end

                VM_DIR_REQ: if (vga_ddr_rsp.ready) begin
                    if (vm_we_q && !vm_is_vbe_q && !vm_direct_q && !vm_is_banked && !vm_dir_text_oe &&
                        vm_eff_be_c[2] && (vm_baddr_c[22:15] == 8'd0) && !vm_baddr_c[6]) begin
                        font_wr_en   <= 1'b1;
                        font_wr_addr <= {vm_baddr_c[14:7], vm_baddr_c[5:2]};
                        font_wr_data <= vm_wdata_q[23:16];
                    end
                    vm_st_q <= vm_we_q ? VM_DONE : VM_DIR_RSP;
                end

                VM_DIR_RSP: if (vga_ddr_rsp.rvalid) begin
                    vm_rdata_q <= vm_dir_text_oe
                                  ? {vga_ddr_rsp.rdata[47:32], vga_ddr_rsp.rdata[15:0]}
                                  : (vm_addr_q[2] ? vga_ddr_rsp.rdata[63:32] : vga_ddr_rsp.rdata[31:0]);
                    vm_st_q <= VM_DONE;
                end

                VM_PLN_CALC: begin
                    if (vm_plane_q == 2'd3) begin
                        vm_plane_q <= 2'd0;
                        vm_st_q    <= VM_PLN_REQ;
                    end else begin
                        vm_plane_q <= vm_plane_q + 2'd1;
                    end
                end

                VM_PLN_REQ: if (vga_ddr_rsp.ready) begin
                    if (vm_we_q) begin
                        if (sr02_q[2] && (pln_off[15:13] == 3'd0) && !pln_off[4]) begin
                            font_wr_en   <= 1'b1;
                            font_wr_addr <= {pln_off[12:5], pln_off[3:0]};
                            font_wr_data <= vm_pln_dw_q[23:16];
                        end
                        if ((vm_lane_q < 2'd1) && vm_be_q[1])      begin vm_lane_q <= 2'd1; vm_plane_q <= 2'd0; vm_st_q <= VM_PLN_CALC; end
                        else if ((vm_lane_q < 2'd2) && vm_be_q[2]) begin vm_lane_q <= 2'd2; vm_plane_q <= 2'd0; vm_st_q <= VM_PLN_CALC; end
                        else if ((vm_lane_q < 2'd3) && vm_be_q[3]) begin vm_lane_q <= 2'd3; vm_plane_q <= 2'd0; vm_st_q <= VM_PLN_CALC; end
                        else                                       vm_st_q <= VM_DONE;
                    end else begin
                        vm_st_q <= VM_PLN_RSP;
                    end
                end

                VM_PLN_RSP: if (vga_ddr_rsp.rvalid) begin
                    logic [31:0] dw;
                    dw = pln_off[0] ? vga_ddr_rsp.rdata[63:32] : vga_ddr_rsp.rdata[31:0];
                    vga_latch_q <= dw;
                    vm_rdata_q[{vm_lane_q, 3'b000} +: 8] <= vga_planar_read(dw, gr05_q[2], gr04_q, gr02_q, gr07_q);
                    if ((vm_lane_q < 2'd1) && vm_be_q[1])      begin vm_lane_q <= 2'd1; vm_st_q <= VM_PLN_REQ; end
                    else if ((vm_lane_q < 2'd2) && vm_be_q[2]) begin vm_lane_q <= 2'd2; vm_st_q <= VM_PLN_REQ; end
                    else if ((vm_lane_q < 2'd3) && vm_be_q[3]) begin vm_lane_q <= 2'd3; vm_st_q <= VM_PLN_REQ; end
                    else                                       vm_st_q <= VM_DONE;
                end

                VM_DONE: if (pci_ce || (vm_is_vbe_q && vm_we_q)) vm_st_q <= VM_IDLE;

                default: vm_st_q <= VM_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Export decoded scanout configuration
    // -------------------------------------------------------------------------
    assign vmem_ram_en       = misc_q[1];
    assign vmem_win_mode     = gr06_q[3:2];
    assign vga_mgamode       = crtcext3_q[3];
    assign vga_io_color_sel  = misc_q[0];
    // Register static VGA Mode-13h/flat-A0000 WC eligibility (updated by slow I/O writes)
    // to break the 27-bit CRTC/GC/SEQ -> mga2064w_top WC slot_len_q 11-LUT critical path.
    logic vga_a0000_flat_ok_q;
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            vga_a0000_flat_ok_q <= 1'b0;
        end else begin
            vga_a0000_flat_ok_q <= misc_q[1] && (crtcext3_q[3] ||
                                   (sr04_q[1] && gr06_q[0] && (gr06_q[3:2] == 2'b01) &&
                                    (sr02_q == 4'hF) && (gr05_q[1:0] == 2'd0) &&
                                    (gr03_q == 5'd0) && (gr01_q == 4'h0) && (gr08_q == 8'hFF)));
        end
    end
    assign vga_a0000_flat_ok = vga_a0000_flat_ok_q;
    assign vga_a0000_bank    = crtcext3_q[3] ? crtcext4_q : 7'd0;

    always_comb begin
        logic [8:0]  htot_c, hdisp_c, hss_c, hse_c;
        logic [4:0]  hse_delta;
        logic [11:0] vtot_l, vdisp_l, vss_l, lc_l;
        logic [3:0]  vse_delta;
        logic        is_9dot, is_24bpp;

        scan_cfg = '0;
        scan_cfg.mgamode       = crtcext3_q[3];
        scan_cfg.bgr_order     = xtruecolor_q[4];
        scan_cfg.direct_color  = ~xtruecolor_q[5];
        scan_cfg.screen_off    = sr01_q[1];
        scan_cfg.dot8_mode     = sr01_q[0];
        scan_cfg.line_gfx_en     = ar10_q[0];
        scan_cfg.blink_en        = ar10_q[1];
        scan_cfg.ppm_en          = ar10_q[2];
        scan_cfg.char_max_scan   = cr09_q[4:0];
        scan_cfg.preset_row_scan = cr08_q[4:0];
        scan_cfg.byte_pan        = cr08_q[6:5];
        scan_cfg.pel_pan         = ar13_q;

        is_24bpp = (xtruecolor_q[3:0] == 4'h7) || xmux_is24_q ||
                   (crtcext3_q[2:0] == 3'd2)   || (crtcext3_q[2:0] == 3'd5);
        if (!crtcext3_q[3]) begin
            if (!gr06_q[0])      scan_cfg.scan_fmt = SCAN_VGA_TEXT;
            else if (ar10_q[3])  scan_cfg.scan_fmt = SCAN_VGA_256;
            else                 scan_cfg.scan_fmt = SCAN_VGA_PLANAR;
        end else if (xtruecolor_q[6]) begin
            scan_cfg.scan_fmt = SCAN_MGA_8;
        end else if (is_24bpp) begin
            scan_cfg.scan_fmt = SCAN_MGA_24;
        end else begin
            case (xtruecolor_q[3:0])
                4'h4:    scan_cfg.scan_fmt = SCAN_MGA_1555;
                4'h5:    scan_cfg.scan_fmt = SCAN_MGA_565;
                4'h6:    scan_cfg.scan_fmt = SCAN_MGA_32;
                default: scan_cfg.scan_fmt = SCAN_MGA_8;
            endcase
        end

        is_9dot   = !crtcext3_q[3] && !gr06_q[0] && !sr01_q[0];
        htot_c    = {crtcext1_q[0], cr00_q} + 9'd5;
        hdisp_c   = {1'b0, cr01_q} + 9'd1;
        hss_c     = {crtcext1_q[1], cr04_q};
        hse_delta = (cr05_q - hss_c[4:0]);
        if (hse_delta == 5'd0) hse_delta = 5'd8;
        hse_c     = hss_c + {4'd0, hse_delta};

        scan_cfg.h_chars       = hdisp_c;
        scan_cfg.vga_wrap_mode = (crtcext3_q[3] || (crtcext0_q[3:0] != 4'd0)) ? 2'b00
                                 : ((vm_is_chain4 || (vm_is_text_oe && (scan_cfg.scan_fmt == SCAN_VGA_TEXT))) ? 2'b11 : 2'b01);
        scan_cfg.double_horiz  = (!crtcext3_q[3]) && gr06_q[0] && ar10_q[3] && (cr01_q >= 8'd64);
        scan_cfg.double_scan   = (!crtcext3_q[3]) && cr09_q[7];

        scan_cfg.h_total      = {htot_c,  3'b000} + (is_9dot ? {3'd0, htot_c}  : 12'd0);
        scan_cfg.h_disp       = {hdisp_c, 3'b000} + (is_9dot ? {3'd0, hdisp_c} : 12'd0);
        scan_cfg.h_sync_start = {hss_c,   3'b000};
        scan_cfg.h_sync_end   = {hse_c,   3'b000};

        vtot_l    = {crtcext2_q[1:0], cr07_q[5], cr07_q[0], cr06_q} + 12'd2;
        vdisp_l   = {1'b0, crtcext2_q[2], cr07_q[6], cr07_q[1], cr12_q} + 12'd1;
        vss_l     = {crtcext2_q[4:3], cr07_q[7], cr07_q[2], cr10_q};
        vse_delta = cr11_q[3:0] - vss_l[3:0];
        if (vse_delta == 4'd0) vse_delta = 4'd2;
        lc_l      = {1'b0, crtcext2_q[5], cr09_q[6], cr07_q[4], cr18_q};

        scan_cfg.v_total        = (vtot_l < 12'd16) ? 12'd525 : vtot_l;
        scan_cfg.v_disp         = (vdisp_l < 12'd8) ? 12'd480 : vdisp_l;
        scan_cfg.v_sync_start   = vss_l;
        scan_cfg.v_sync_end     = vss_l + {8'd0, vse_delta};
        scan_cfg.line_compare   = lc_l;
        scan_cfg.hsync_pol      = crtcext3_q[3] ? xgenctrl_q[0] : misc_q[6];
        scan_cfg.vsync_pol      = crtcext3_q[3] ? xgenctrl_q[1] : misc_q[7];
        scan_cfg.start_addr     = {crtcext0_q[3:0], cr0c_q, cr0d_q};
        scan_cfg.pitch_units    = {crtcext0_q[5:4], cr13_q};
        scan_cfg.text_cur_pos   = {cr0e_q, cr0f_q};
        scan_cfg.text_cur_start = cr0a_q[4:0];
        scan_cfg.text_cur_end   = cr0b_q;
        scan_cfg.text_cur_dis   = cr0a_q[5];

        if (!crtcext3_q[3] && (misc_q[3:2] == 2'b00)) begin
            scan_cfg.pix_clk_full = 1'b0;
            scan_cfg.pix_clk_step = 10'd239;
        end else if (!crtcext3_q[3] && (misc_q[3:2] == 2'b01)) begin
            scan_cfg.pix_clk_full = 1'b0;
            scan_cfg.pix_clk_step = 10'd269;
        end else begin
            scan_cfg.pix_clk_full = pix_clk_full_q;
            scan_cfg.pix_clk_step = pix_clk_step_q;
        end

        scan_cfg.pix_mask  = dac_pixmask_q;
        scan_cfg.cur_mode  = xcurctrl_q[1:0];
        scan_cfg.cur_x     = cur_x_q;
        scan_cfg.cur_y     = cur_y_q;
        scan_cfg.color_sel = ar14_q;
        scan_cfg.pal_p54s  = ar10_q[4];
    end

endmodule
