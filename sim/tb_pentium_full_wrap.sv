// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-system Verilator harness wrapper around pentium_pc_top (unforced P55C + x87/MMX + 256 KB L2 + SoC).

module tb_pentium_full_wrap
    import ddr3_map_pkg::*, host_bus_pkg::*, isa_pkg::*, aud_sdram_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        clk_aud,
    input  logic        clk_audio,
    input  logic        clk_sdram,
    input  logic        clk_vga,
    input  logic        rst,
    input  logic        pc_rst,
    input  logic        por_rst,
    input  logic        cfg_pci_div3,
    input  logic        cfg_vga_a0000_wc,
    input  logic        cfg_id_440fx,
    input  logic [2:0]  cfg_ram_sz,
    input  logic [1:0]  aud_mode,
    input  logic [64:0] hps_rtc,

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

    // ROM download channels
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

    // Video scanout
    output logic        ce_pixel,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de,

    // Native PC speaker & 48 kHz resampled stereo audio output
    output logic               pc_spkr_out,
    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,
    output logic               aud_sample_tick,

    // External 128 MB GPIO SDRAM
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
    output logic [7:0]  port80_post,

    // Read-only non-intrusive debug observation taps
    output logic [31:0] dbg_eip,
    output logic [15:0] dbg_cs,
    output logic [31:0] dbg_cr0,
    output logic [31:0] dbg_eax,
    output logic        dbg_in_smm,
    output logic [31:0] dbg_smbase,
    output logic        dbg_halted,
    output logic        dbg_shutdown,
    output logic        dbg_a20m_n,
    output logic        dbg_init_n,
    output logic        dbg_smi_n,
    output logic        dbg_intr,
    output logic        dbg_exc_fire,
    output logic [7:0]  dbg_exc_vec,
    output logic        dbg_io_wr,
    output logic [15:0] dbg_io_port,
    output logic [7:0]  dbg_io_wbyte,
    output logic        dbg_com1_dlab,
    output logic [7:0]  dbg_pam0,
    output logic [7:0]  dbg_drb5,
    output logic        dbg_vs_raw
);

    ddr3_req_t        soc_ddr3_req;
    ddr3_rsp_t        soc_ddr3_rsp;
    blk_hps_i_t [1:0] fdd_blk_i;
    blk_hps_o_t [1:0] fdd_blk_o;
    blk_hps_i_t [3:0] ide_blk_i;
    blk_hps_o_t [3:0] ide_blk_o;
    rom_ioctl_t         rom_ioctl;
    aud_ioctl_rom_t     ioctl_rom;
    aud_pcm_t           soc_pcm;
    logic signed [15:0] aux_pcm_l, aux_pcm_r;
    logic               uart_rts_unused, uart_dtr_unused, midi_txd_unused;

    assign ddr3_valid    = soc_ddr3_req.valid;
    assign ddr3_we       = soc_ddr3_req.we;
    assign ddr3_addr     = soc_ddr3_req.addr;
    assign ddr3_wdata    = soc_ddr3_req.wdata;
    assign ddr3_be       = soc_ddr3_req.be;
    assign ddr3_burstcnt = soc_ddr3_req.burstcnt;

    always_comb begin
        soc_ddr3_rsp.ready  = ddr3_ready;
        soc_ddr3_rsp.rvalid = ddr3_rvalid;
        soc_ddr3_rsp.rdata  = ddr3_rdata;
    end

    always_comb begin
        fdd_blk_i = '0;
        fdd_blk_i[0].img_mounted  = fdd0_mounted;
        fdd_blk_i[0].img_readonly = fdd0_readonly;
        fdd_blk_i[0].img_size     = fdd0_size;
        fdd_blk_i[0].sd_ack       = fdd0_sd_ack;
        fdd_blk_i[0].sd_buff_addr = fdd0_sd_buff_addr;
        fdd_blk_i[0].sd_buff_dout = fdd0_sd_buff_dout;
        fdd_blk_i[0].sd_buff_wr   = fdd0_sd_buff_wr;

        ide_blk_i = '0;
        for (int i = 0; i < 4; i = i + 1) begin
            ide_blk_i[i].img_mounted  = ide_mounted[i];
            ide_blk_i[i].img_readonly = ide_readonly[i];
            ide_blk_i[i].sd_ack       = ide_sd_ack[i];
        end
        ide_blk_i[0].img_size     = ide0_size;
        ide_blk_i[0].sd_buff_addr = ide0_sd_buff_addr;
        ide_blk_i[0].sd_buff_dout = ide0_sd_buff_dout;
        ide_blk_i[0].sd_buff_wr   = ide0_sd_buff_wr;

        ide_blk_i[2].img_size     = ide2_size;
        ide_blk_i[2].sd_buff_addr = ide2_sd_buff_addr;
        ide_blk_i[2].sd_buff_dout = ide2_sd_buff_dout;
        ide_blk_i[2].sd_buff_wr   = ide2_sd_buff_wr;
    end

    assign fdd0_sd_lba      = fdd_blk_o[0].sd_lba;
    assign fdd0_sd_blk_cnt  = fdd_blk_o[0].sd_blk_cnt;
    assign fdd0_sd_rd       = fdd_blk_o[0].sd_rd;
    assign fdd0_sd_wr       = fdd_blk_o[0].sd_wr;
    assign fdd0_sd_buff_din = fdd_blk_o[0].sd_buff_din;

    assign ide0_sd_lba      = ide_blk_o[0].sd_lba;
    assign ide0_sd_blk_cnt  = ide_blk_o[0].sd_blk_cnt;
    assign ide0_sd_rd       = ide_blk_o[0].sd_rd;
    assign ide0_sd_wr       = ide_blk_o[0].sd_wr;
    assign ide0_sd_buff_din = ide_blk_o[0].sd_buff_din;

    assign ide2_sd_lba      = ide_blk_o[2].sd_lba;
    assign ide2_sd_blk_cnt  = ide_blk_o[2].sd_blk_cnt;
    assign ide2_sd_rd       = ide_blk_o[2].sd_rd;
    assign ide2_sd_wr       = ide_blk_o[2].sd_wr;
    assign ide2_sd_buff_din = ide_blk_o[2].sd_buff_din;

    always_comb begin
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
        .L2_SIZE_KB   (256),
        .ENABLE_AWE32 (1'b1),
        .ENABLE_GUS   (1'b0)
    ) u_soc (
        .clk_cpu       (clk_cpu),
        .clk_aud       (clk_aud),
        .clk_sdram     (clk_sdram),
        .clk_vga       (clk_vga),
        .rst           (rst),
        .pc_rst        (pc_rst),
        .por_rst       (por_rst),
        .cfg_cpu_freq     (2'd0),
        .cfg_pci_div3     (cfg_pci_div3),
        .cfg_vga_a0000_wc (cfg_vga_a0000_wc),
        .cfg_id_440fx     (cfg_id_440fx),
        .cfg_ram_sz    (cfg_ram_sz),
        .aud_mode      (aud_mode_e'(aud_mode)),
        .hps_rtc       (hps_rtc),
        .ddr3_req      (soc_ddr3_req),
        .ddr3_rsp      (soc_ddr3_rsp),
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
        .sdram_dq_i    (sdram_dq_i),
        .sdram_dqml    (sdram_dqml),
        .sdram_dqmh    (sdram_dqmh),
        .sdram_ncs     (sdram_ncs),
        .sdram_ncas    (sdram_ncas),
        .sdram_nras    (sdram_nras),
        .sdram_nwe     (sdram_nwe),
        .acpi_soft_off (acpi_soft_off),
        .port80_post   (port80_post)
    );

    audio_out_resampler u_audio_out_resampler (
        .clk_aud     (clk_aud),
        .clk_cpu     (clk_cpu),
        .clk_audio   (clk_audio),
        .rst         (rst | pc_rst),
        .soc_pcm     (soc_pcm),
        .pc_spkr_out (pc_spkr_out),
        .aux_pcm_l   ((aud_mode >= 2'd2) ? 16'sd0 : aux_pcm_l),
        .aux_pcm_r   ((aud_mode >= 2'd2) ? 16'sd0 : aux_pcm_r),
        .audio_l     (audio_l),
        .audio_r     (audio_r)
    );

    assign aud_sample_tick = u_audio_out_resampler.interp_busy_q &&
                             u_audio_out_resampler.interp_ch_q &&
                             (u_audio_out_resampler.interp_bit_q == 3'd7);

    assign dbg_eip      = u_soc.dbg_eip;
    assign dbg_cs       = u_soc.u_p55c_core.seg_q[1].sel;
    assign dbg_cr0      = u_soc.u_p55c_core.cr0_q;
    assign dbg_eax      = u_soc.u_p55c_core.gpr_q[0];
    assign dbg_in_smm   = u_soc.u_p55c_core.in_smm_q;
    assign dbg_smbase   = u_soc.u_p55c_core.smbase_q;
    assign dbg_halted   = u_soc.u_p55c_core.halted_q;
    assign dbg_shutdown = u_soc.u_p55c_core.shutdown_q;
    assign dbg_a20m_n   = u_soc.cpu_sideband.a20m_n;
    assign dbg_init_n   = u_soc.cpu_sideband.init_n;
    assign dbg_smi_n    = u_soc.cpu_sideband.smi_n;
    assign dbg_intr     = u_soc.cpu_sideband.intr;
    assign dbg_exc_fire = u_soc.u_p55c_core.ex_wb_q.valid && u_soc.u_p55c_core.ex_wb_q.fault_valid;
    assign dbg_exc_vec  = u_soc.u_p55c_core.ex_wb_q.fault_vec;

    assign dbg_io_wr     = u_soc.pci_ce && !u_soc.isa_req.aen && u_soc.isa_req.iow;
    assign dbg_io_port   = u_soc.isa_req.addr[15:0];
    assign dbg_io_wbyte  = u_soc.isa_req.be[3] ? u_soc.isa_req.wdata[31:24] :
                           u_soc.isa_req.be[2] ? u_soc.isa_req.wdata[23:16] :
                           u_soc.isa_req.be[1] ? u_soc.isa_req.wdata[15:8]  :
                                                 u_soc.isa_req.wdata[7:0];
    assign dbg_com1_dlab = u_soc.u_superio.u_com1.lcr_q[7];
    assign dbg_pam0      = u_soc.u_chipset.pam_q[0];
    assign dbg_drb5      = u_soc.u_chipset.drb5_q;
    assign dbg_vs_raw    = u_soc.u_matrox.u_scanout.vga_vs_int_q;

endmodule
