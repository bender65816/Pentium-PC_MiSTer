// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P2B Verilator wrapper instantiating pentium_pc_top + audio_out_resampler
// with flattened ports and a host-bus BFM hook driving u_soc.cpu_l2_req.

module tb_motherboard_wrap
    import ddr3_map_pkg::*, host_bus_pkg::*, isa_pkg::*, aud_sdram_pkg::*;
#(
    parameter bit ENABLE_AWE32  = 1'b1,
    parameter bit ENABLE_GUS    = 1'b1,
    parameter bit ENABLE_ET6000 = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        clk_aud,
    input  logic        clk_sdram,
    input  logic        clk_vga,
    input  logic        clk_audio,
    input  logic        rst,
    input  logic        cfg_pci_div3,
    input  logic        cfg_id_440fx,
    input  logic [2:0]  cfg_ram_sz,
    input  logic [1:0]  cfg_isa_ne2k,
    input  logic [1:0]  aud_mode,
    input  logic [64:0] hps_rtc,

    // Host bus BFM (drives u_soc.cpu_l2_req -> u_l2_cache -> u_chipset)
    input  logic        h_valid,
    input  logic        h_is_io,
    input  logic        h_is_code,
    input  logic        h_is_special,
    input  logic [2:0]  h_special_cyc,
    input  logic        h_smiact_n,
    input  logic        h_we,
    input  logic        h_lock,
    input  logic        h_burst4,
    input  logic [31:0] h_addr,
    input  logic [63:0] h_wdata,
    input  logic [7:0]  h_be,
    output logic        h_ready,
    output logic        h_rvalid,
    output logic [63:0] h_rdata,
    output logic        h_ken_n,

    // CPU sideband observation
    output logic        sb_intr,
    output logic        sb_nmi,
    output logic        sb_smi_n,
    output logic        sb_init_n,
    output logic        sb_a20m_n,
    output logic        sb_cpurst,

    // HPS DDR3 64-bit Avalon-MM port
    output logic        ddr3_valid,
    output logic        ddr3_we,
    output logic [28:0] ddr3_addr,
    output logic [63:0] ddr3_wdata,
    output logic [7:0]  ddr3_be,
    output logic [7:0]  ddr3_burstcnt,
    input  logic        ddr3_ready,
    input  logic        ddr3_rvalid,
    input  logic [63:0] ddr3_rdata,

    // Debug visibility into 4-port DDR3 arbiter activity
    output logic        arb_scan_req_v,
    output logic        arb_chip_req_v,
    output logic        arb_draw_req_v,
    output logic        arb_nic_req_v,

    // Floppy A: block channel (0)
    input  logic        fdd0_mounted,
    input  logic        fdd0_readonly,
    input  logic [63:0] fdd0_size,
    input  logic        fdd0_sd_ack,
    input  logic [8:0]  fdd0_sd_buff_addr,
    input  logic [15:0] fdd0_sd_buff_dout,
    input  logic        fdd0_sd_buff_wr,
    output logic [31:0] fdd0_sd_lba,
    output logic [5:0]  fdd0_sd_blk_cnt,
    output logic        fdd0_sd_rd,
    output logic        fdd0_sd_wr,
    output logic [15:0] fdd0_sd_buff_din,

    // IDE0-M (0) & IDE1-M ATAPI (2) block channels
    input  logic [3:0]  ide_mounted,
    input  logic [3:0]  ide_readonly,
    input  logic [63:0] ide0_size,
    input  logic [63:0] ide2_size,
    input  logic [3:0]  ide_sd_ack,
    input  logic [8:0]  ide0_sd_buff_addr,
    input  logic [15:0] ide0_sd_buff_dout,
    input  logic        ide0_sd_buff_wr,
    input  logic [8:0]  ide2_sd_buff_addr,
    input  logic [15:0] ide2_sd_buff_dout,
    input  logic        ide2_sd_buff_wr,
    output logic [31:0] ide0_sd_lba,
    output logic [5:0]  ide0_sd_blk_cnt,
    output logic        ide0_sd_rd,
    output logic        ide0_sd_wr,
    output logic [15:0] ide0_sd_buff_din,
    output logic [31:0] ide2_sd_lba,
    output logic [5:0]  ide2_sd_blk_cnt,
    output logic        ide2_sd_rd,
    output logic        ide2_sd_wr,
    output logic [15:0] ide2_sd_buff_din,

    // ROM downloads
    input  logic        rom_download,
    input  logic [7:0]  rom_index,
    input  logic        rom_wr,
    input  logic [24:0] rom_addr,
    input  logic [15:0] rom_dout,

    input  logic        aud_rom_download,
    input  logic        aud_rom_wr,
    input  logic [19:0] aud_rom_baddr,
    input  logic [15:0] aud_rom_wdata,
    input  logic        aud_rom_wide16,
    output logic        ioctl_wait,

    // PS/2 & UART
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse,
    input  logic [15:0] ps2_mouse_ext,
    input  logic [31:0] uart_speed,
    input  logic        uart_rxd,
    output logic        uart_txd,

    // Video scanout (clk_vga)
    output logic        ce_pixel,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de,

    // Audio outputs (44.1 kHz clk_aud & 48 kHz clk_audio)
    output logic               pcm_valid_44k1,
    output logic signed [23:0] pcm_l_44k1,
    output logic signed [23:0] pcm_r_44k1,
    output logic signed [15:0] audio_l_48k,
    output logic signed [15:0] audio_r_48k,

    // External 16-bit GPIO SDRAM
    output logic        sdram_cke,
    output logic [12:0] sdram_a,
    output logic [1:0]  sdram_ba,
    output logic [15:0] sdram_dq_o,
    output logic        sdram_dq_oe,
    input  logic [15:0] sdram_dq_i,
    output logic        sdram_dqml,
    output logic        sdram_dqmh,
    output logic        sdram_ncs,
    output logic        sdram_ncas,
    output logic        sdram_nras,
    output logic        sdram_nwe,

    output logic        acpi_soft_off,
    output logic [7:0]  port80_post
);

    ddr3_req_t        ddr3_req_s;
    ddr3_rsp_t        ddr3_rsp_s;
    blk_hps_i_t [1:0] fdd_blk_i;
    blk_hps_o_t [1:0] fdd_blk_o;
    blk_hps_i_t [3:0] ide_blk_i;
    blk_hps_o_t [3:0] ide_blk_o;
    rom_ioctl_t       rom_ioctl;
    aud_ioctl_rom_t   ioctl_rom;
    aud_pcm_t         soc_pcm;
    logic             pc_spkr_out;
    logic signed [15:0] aux_pcm_l, aux_pcm_r;
    logic             uart_rts_unused, uart_dtr_unused, midi_txd_unused;
    logic [15:0]      sdram_dq_model;
    wire  [15:0]      sdram_dq_mux = ENABLE_ET6000 ? sdram_dq_model : sdram_dq_i;

    always_comb begin
        ddr3_rsp_s.ready  = ddr3_ready;
        ddr3_rsp_s.rvalid = ddr3_rvalid;
        ddr3_rsp_s.rdata  = ddr3_rdata;

        ddr3_valid    = ddr3_req_s.valid;
        ddr3_we       = ddr3_req_s.we;
        ddr3_addr     = ddr3_req_s.addr;
        ddr3_wdata    = ddr3_req_s.wdata;
        ddr3_be       = ddr3_req_s.be;
        ddr3_burstcnt = ddr3_req_s.burstcnt;

        fdd_blk_i[0] = BLK_HPS_I_IDLE;
        fdd_blk_i[1] = BLK_HPS_I_IDLE;
        fdd_blk_i[0].img_mounted  = fdd0_mounted;
        fdd_blk_i[0].img_readonly = fdd0_readonly;
        fdd_blk_i[0].img_size     = fdd0_size;
        fdd_blk_i[0].sd_ack       = fdd0_sd_ack;
        fdd_blk_i[0].sd_buff_addr = fdd0_sd_buff_addr;
        fdd_blk_i[0].sd_buff_dout = fdd0_sd_buff_dout;
        fdd_blk_i[0].sd_buff_wr   = fdd0_sd_buff_wr;

        fdd0_sd_lba      = fdd_blk_o[0].sd_lba;
        fdd0_sd_blk_cnt  = fdd_blk_o[0].sd_blk_cnt;
        fdd0_sd_rd       = fdd_blk_o[0].sd_rd;
        fdd0_sd_wr       = fdd_blk_o[0].sd_wr;
        fdd0_sd_buff_din = fdd_blk_o[0].sd_buff_din;

        for (int k = 0; k < 4; k = k + 1) ide_blk_i[k] = BLK_HPS_I_IDLE;
        ide_blk_i[0].img_mounted  = ide_mounted[0];
        ide_blk_i[0].img_readonly = ide_readonly[0];
        ide_blk_i[0].img_size     = ide0_size;
        ide_blk_i[0].sd_ack       = ide_sd_ack[0];
        ide_blk_i[0].sd_buff_addr = ide0_sd_buff_addr;
        ide_blk_i[0].sd_buff_dout = ide0_sd_buff_dout;
        ide_blk_i[0].sd_buff_wr   = ide0_sd_buff_wr;

        ide_blk_i[2].img_mounted  = ide_mounted[2];
        ide_blk_i[2].img_readonly = ide_readonly[2];
        ide_blk_i[2].img_size     = ide2_size;
        ide_blk_i[2].sd_ack       = ide_sd_ack[2];
        ide_blk_i[2].sd_buff_addr = ide2_sd_buff_addr;
        ide_blk_i[2].sd_buff_dout = ide2_sd_buff_dout;
        ide_blk_i[2].sd_buff_wr   = ide2_sd_buff_wr;

        ide0_sd_lba      = ide_blk_o[0].sd_lba;
        ide0_sd_blk_cnt  = ide_blk_o[0].sd_blk_cnt;
        ide0_sd_rd       = ide_blk_o[0].sd_rd;
        ide0_sd_wr       = ide_blk_o[0].sd_wr;
        ide0_sd_buff_din = ide_blk_o[0].sd_buff_din;

        ide2_sd_lba      = ide_blk_o[2].sd_lba;
        ide2_sd_blk_cnt  = ide_blk_o[2].sd_blk_cnt;
        ide2_sd_rd       = ide_blk_o[2].sd_rd;
        ide2_sd_wr       = ide_blk_o[2].sd_wr;
        ide2_sd_buff_din = ide_blk_o[2].sd_buff_din;

        rom_ioctl.download = rom_download;
        rom_ioctl.index    = rom_index;
        rom_ioctl.wr       = rom_wr;
        rom_ioctl.addr     = rom_addr;
        rom_ioctl.dout     = rom_dout;

        ioctl_rom.download  = aud_rom_download;
        ioctl_rom.wr        = aud_rom_wr;
        ioctl_rom.byte_addr = aud_rom_baddr;
        ioctl_rom.wdata     = aud_rom_wdata;
        ioctl_rom.wide_16   = aud_rom_wide16;
    end

    pentium_pc_top #(
        .L2_SIZE_KB    (256),
        .ENABLE_AWE32  (ENABLE_AWE32),
        .ENABLE_GUS    (ENABLE_GUS),
        .ENABLE_ET6000 (ENABLE_ET6000)
    ) u_soc (
        .clk_cpu       (clk_cpu),
        .clk_aud       (clk_aud),
        .clk_sdram     (clk_sdram),
        .clk_sdram_cap (clk_sdram),
        .clk_vga       (clk_vga),
        .rst           (rst),
        .pc_rst        (1'b0),
        .por_rst       (rst),
        .cfg_cpu_freq     (3'd0),
        .cfg_cpu_throttle (3'd0),
        .cfg_pci_div3     (cfg_pci_div3),
        .cfg_vga_a0000_wc (1'b0),
        .cfg_id_440fx     (cfg_id_440fx),
        .cfg_ram_sz       (cfg_ram_sz),
        .cfg_isa_ne2k     (cfg_isa_ne2k),
        .cfg_sharefs_en   (1'b1),
        .aud_mode         (aud_mode_e'(aud_mode)),
        .hps_rtc       (hps_rtc),
        .ddr3_req      (ddr3_req_s),
        .ddr3_rsp      (ddr3_rsp_s),
        .fdd_blk_i     (fdd_blk_i),
        .fdd_blk_o     (fdd_blk_o),
        .ide_blk_i     (ide_blk_i),
        .ide_blk_o     (ide_blk_o),
        .rom_ioctl     (rom_ioctl),
        .ioctl_rom     (ioctl_rom),
        .ioctl_wait    (ioctl_wait),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_speed    (uart_speed),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd),
        .uart_cts      (1'b0),
        .uart_dsr      (1'b0),
        .uart_rts      (uart_rts_unused),
        .uart_dtr      (uart_dtr_unused),
        .midi_rxd      (1'b1),
        .midi_txd      (midi_txd_unused),
        .joy0          (32'd0),
        .joy1          (32'd0),
        .joy_a0        (16'd0),
        .joy_a1        (16'd0),
        .ce_pixel      (ce_pixel),
        .vga_r         (vga_r),
        .vga_g         (vga_g),
        .vga_b         (vga_b),
        .vga_hs        (vga_hs),
        .vga_vs        (vga_vs),
        .vga_de        (vga_de),
        .pcm_out       (soc_pcm),
        .pc_spkr_out   (pc_spkr_out),
        .aux_pcm_l     (aux_pcm_l),
        .aux_pcm_r     (aux_pcm_r),
        .sdram_cke     (sdram_cke),
        .sdram_a       (sdram_a),
        .sdram_ba      (sdram_ba),
        .sdram_dq_o    (sdram_dq_o),
        .sdram_dq_oe   (sdram_dq_oe),
        .sdram_dq_i    (sdram_dq_mux),
        .sdram_dqml    (sdram_dqml),
        .sdram_dqmh    (sdram_dqmh),
        .sdram_ncs     (sdram_ncs),
        .sdram_ncas    (sdram_ncas),
        .sdram_nras    (sdram_nras),
        .sdram_nwe     (sdram_nwe),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post)
    );

    audio_out_resampler u_resamp (
        .clk_aud     (clk_aud),
        .clk_cpu     (clk_cpu),
        .clk_audio   (clk_audio),
        .rst         (rst),
        .soc_pcm     (soc_pcm),
        .pc_spkr_out (pc_spkr_out),
        .aux_pcm_l   (aux_pcm_l),
        .aux_pcm_r   (aux_pcm_r),
        .audio_l     (audio_l_48k),
        .audio_r     (audio_r_48k)
    );

    // Host-bus BFM injection into u_soc.cpu_l2_req (placeholder p55c_core is idle)
    host_req_t bfm_req;
    always_comb begin
        bfm_req.valid       = h_valid;
        bfm_req.is_io       = h_is_io;
        bfm_req.is_code     = h_is_code;
        bfm_req.is_special  = h_is_special;
        bfm_req.special_cyc = host_special_e'(h_special_cyc);
        bfm_req.smiact_n    = h_smiact_n;
        bfm_req.we          = h_we;
        bfm_req.lock        = h_lock;
        bfm_req.burst4      = h_burst4;
        bfm_req.addr        = h_addr;
        bfm_req.wdata       = h_wdata;
        bfm_req.be          = h_be;
    end

    always @(*) begin
        force u_soc.u_p55c_core.rst = 1'b1;
        force u_soc.cpu_l2_req      = bfm_req;
        force u_soc.cpu_snoop_rsp   = '{ready: 1'b1, hit_dirty: 1'b0, wb_done: 1'b0};
    end

    assign h_ready   = u_soc.cpu_l2_rsp.ready;
    assign h_rvalid  = u_soc.cpu_l2_rsp.rvalid;
    assign h_rdata   = u_soc.cpu_l2_rsp.rdata;
    assign h_ken_n   = u_soc.cpu_l2_rsp.ken_n;

    assign sb_intr   = u_soc.cpu_sideband.intr;
    assign sb_nmi    = u_soc.cpu_sideband.nmi;
    assign sb_smi_n  = u_soc.cpu_sideband.smi_n;
    assign sb_init_n = u_soc.cpu_sideband.init_n;
    assign sb_a20m_n = u_soc.cpu_sideband.a20m_n;
    assign sb_cpurst = u_soc.cpu_sideband.cpurst;

    assign arb_scan_req_v = u_soc.ddr3_req_scan.valid;
    assign arb_chip_req_v = u_soc.ddr3_req_chipset.valid;
    assign arb_draw_req_v = u_soc.ddr3_req_draw.valid;
    assign arb_nic_req_v  = u_soc.ddr3_req_nic.valid;

    assign pcm_valid_44k1 = soc_pcm.valid_44k1;
    assign pcm_l_44k1     = soc_pcm.left;
    assign pcm_r_44k1     = soc_pcm.right;

    // 4-bank dual-rank JEDEC SDR SDRAM model (BL=8 read, WB=1 write, CL=2/3) when ENABLE_ET6000=1
    generate
        if (ENABLE_ET6000) begin : gen_et6k_sdram
            logic [15:0] vram_mem [0:4194303];
            logic [3:0]  rk_bank_open [0:1];
            logic [10:0] rk_open_row  [0:1][0:3];
            logic [2:0]  rk_cas_lat   [0:1];
            logic [3:0]  rk_burst_len [0:1];
            logic [15:0] rd_q_data    [0:11];
            logic        rd_q_valid   [0:11];
            logic [15:0] dq_drv_q;

            initial begin
                for (int r = 0; r < 2; r = r + 1) begin
                    rk_bank_open[r] = 4'b0000;
                    rk_cas_lat[r]   = 3'd3;
                    rk_burst_len[r] = 4'd8;
                    for (int b = 0; b < 4; b = b + 1) rk_open_row[r][b] = 11'd0;
                end
                for (int k = 0; k < 12; k = k + 1) begin
                    rd_q_data[k]  = 16'd0;
                    rd_q_valid[k] = 1'b0;
                end
                dq_drv_q = 16'hFFFF;
            end

            always @(posedge clk_sdram) begin
                if (!sdram_cke) begin
                    for (int r = 0; r < 2; r = r + 1) rk_bank_open[r] <= 4'b0000;
                    for (int k = 0; k < 12; k = k + 1) begin
                        rd_q_data[k]  <= 16'd0;
                        rd_q_valid[k] <= 1'b0;
                    end
                    dq_drv_q <= 16'hFFFF;
                end else begin
                    dq_drv_q <= rd_q_valid[0] ? rd_q_data[0] : 16'hFFFF;
                    for (int k = 0; k < 11; k = k + 1) begin
                        rd_q_data[k]  <= rd_q_data[k + 1];
                        rd_q_valid[k] <= rd_q_valid[k + 1];
                    end
                    rd_q_data[11]  <= 16'd0;
                    rd_q_valid[11] <= 1'b0;

                    begin
                        automatic logic       rk  = sdram_ncs;
                        automatic logic [2:0] cmd = {sdram_nras, sdram_ncas, sdram_nwe};
                        case (cmd)
                            3'b010: begin
                                if (sdram_a[10]) rk_bank_open[rk] <= 4'b0000;
                                else             rk_bank_open[rk][sdram_ba] <= 1'b0;
                            end
                            3'b000: begin
                                rk_cas_lat[rk]   <= sdram_a[6:4];
                                rk_burst_len[rk] <= (sdram_a[2:0] == 3'b011) ? 4'd8 :
                                                    (sdram_a[2:0] == 3'b010) ? 4'd4 :
                                                    (sdram_a[2:0] == 3'b001) ? 4'd2 : 4'd1;
                            end
                            3'b011: begin
                                rk_bank_open[rk][sdram_ba] <= 1'b1;
                                rk_open_row[rk][sdram_ba]  <= sdram_a[10:0];
                            end
                            3'b100: begin
                                if (!rk && rk_bank_open[0][sdram_ba] && sdram_dq_oe) begin
                                    automatic logic [10:0] r    = rk_open_row[0][sdram_ba];
                                    automatic logic [8:0]  c    = sdram_a[8:0];
                                    automatic logic [21:0] widx = {r, c[8:5], sdram_ba, c[4:0]};
                                    automatic logic [15:0] cur  = vram_mem[widx];
                                    if (!sdram_dqml) cur[7:0]  = sdram_dq_o[7:0];
                                    if (!sdram_dqmh) cur[15:8] = sdram_dq_o[15:8];
                                    vram_mem[widx] <= cur;
                                    if (sdram_a[10]) rk_bank_open[0][sdram_ba] <= 1'b0;
                                end
                            end
                            3'b101: begin
                                if (!rk && rk_bank_open[0][sdram_ba]) begin
                                    automatic logic [10:0] r      = rk_open_row[0][sdram_ba];
                                    automatic logic [8:0]  base_c = sdram_a[8:0];
                                    automatic int          slot0  = (rk_cas_lat[0] >= 3'd2) ? (int'(rk_cas_lat[0]) - 2) : 0;
                                    for (int b = 0; b < 8; b = b + 1) begin
                                        if (b < int'(rk_burst_len[0])) begin
                                            automatic logic [8:0] bc = {base_c[8:3], base_c[2:0] + b[2:0]};
                                            rd_q_valid[slot0 + b] <= 1'b1;
                                            rd_q_data[slot0 + b]  <= vram_mem[{r, bc[8:5], sdram_ba, bc[4:0]}];
                                        end
                                    end
                                    if (sdram_a[10]) rk_bank_open[0][sdram_ba] <= 1'b0;
                                end
                            end
                            default: ;
                        endcase
                    end
                end
            end
            assign sdram_dq_model = dq_drv_q;
        end else begin : gen_no_et6k_sdram
            assign sdram_dq_model = 16'd0;
        end
    endgenerate

endmodule
