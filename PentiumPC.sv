// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// MiSTer FPGA Top-Level Wrapper for Pentium-PC (P55C / 430TX / PIIX4 / MGA-2064W / AWE32+GUS).

module emu
(
    `include "sys/emu_ports.vh"
);

import ddr3_map_pkg::*;
import aud_sdram_pkg::*;

assign {SD_SCK, SD_MOSI, SD_CS} = 3'bZZZ;

assign VGA_SL         = 2'b00;
assign VGA_F1         = 1'b0;
assign VGA_SCALER     = 1'b0;
assign VGA_DISABLE    = 1'b0;
assign HDMI_FREEZE    = 1'b0;
assign HDMI_BLACKOUT  = 1'b0;
assign HDMI_BOB_DEINT = 1'b0;

assign AUDIO_S   = 1'b1;
assign AUDIO_MIX = status[20:19];
assign LED_POWER = 2'b00;
assign LED_DISK  = 2'b00;
assign BUTTONS   = 2'b00;
assign USER_OUT  = 7'h7F;
assign UART_RTS  = 1'b0;
assign UART_DTR  = 1'b0;

`include "build_id.v"
localparam CONF_STR = {
    "Pentium-PC;UART115200:230400:460800,MIDI;",
    "-;",
    "SC0,IMGIMAFLP,Floppy A:;",
    "SC1,IMGIMAFLP,Floppy B:;",
    "SC2,VHDIMG,IDE 0 Master (HDD);",
    "SC3,VHDIMG,IDE 0 Slave (HDD);",
    "SC4,ISOCUEBINCHD,IDE 1 Master (CD-ROM);",
    "SC5,VHDIMG,IDE 1 Slave (HDD);",
    "-;",
    "O[2:1],Audio Card,AWE32,GUS,Both,Off;",
    "O[3],Chipset ID,430TX (7100),440FX (1237);",
    "O[9:8],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
    "O[20:19],Stereo Mix,None,25%,50%,100% (Mono);",
    "-;",
    "T[0],Reset PC;",
    "V,v",`BUILD_DATE
};

wire clk_cpu;
wire clk_aud;
wire clk_sdram;
wire sdram_clk_pin;
wire clk_vga;
wire pll_sys_locked;
wire pll_aud_locked;
wire pll_vga_locked;

pll_sys pll_sys_inst (
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_cpu),
    .locked   (pll_sys_locked)
);

pll_aud pll_aud_inst (
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_aud),
    .outclk_1 (clk_sdram),
    .outclk_2 (sdram_clk_pin),
    .locked   (pll_aud_locked)
);

pll_vga pll_vga_inst (
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_vga),
    .locked   (pll_vga_locked)
);

assign SDRAM_CLK = sdram_clk_pin;
assign CLK_VIDEO = clk_vga;
assign DDRAM_CLK = clk_cpu;

localparam int VDNUM = 6;

wire [127:0] status;
wire   [1:0] buttons;
wire         forced_scandoubler;
wire         direct_video;
wire  [21:0] gamma_bus;

wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;
wire  [15:0] ps2_mouse_ext;

wire [VDNUM-1:0] img_mounted;
wire             img_readonly;
wire      [63:0] img_size;
wire      [31:0] sd_lba[VDNUM];
wire       [5:0] sd_blk_cnt[VDNUM];
wire [VDNUM-1:0] sd_rd;
wire [VDNUM-1:0] sd_wr;
wire [VDNUM-1:0] sd_ack;
wire       [8:0] sd_buff_addr;
wire      [15:0] sd_buff_dout;
wire      [15:0] sd_buff_din[VDNUM];
wire             sd_buff_wr;

wire        ioctl_download;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire [15:0] ioctl_dout;
wire        ioctl_wait;

genvar g;
generate
    for (g = 0; g < VDNUM; g = g + 1) begin : gen_sd_idle
        assign sd_lba[g]      = 32'd0;
        assign sd_blk_cnt[g]  = 6'd0;
        assign sd_buff_din[g] = 16'd0;
    end
endgenerate
assign sd_rd = {VDNUM{1'b0}};
assign sd_wr = {VDNUM{1'b0}};

hps_io #(.CONF_STR(CONF_STR), .VDNUM(VDNUM), .BLKSZ(2), .PS2DIV(0), .WIDE(1)) hps_io (
    .clk_sys            (clk_cpu),
    .HPS_BUS            (HPS_BUS),

    .buttons            (buttons),
    .status             (status),
    .status_menumask    (16'h0000),
    .forced_scandoubler (forced_scandoubler),
    .direct_video       (direct_video),
    .gamma_bus          (gamma_bus),
    .video_rotated      (1'b0),
    .new_vmode          (1'b0),

    .ps2_key            (ps2_key),
    .ps2_mouse          (ps2_mouse),
    .ps2_mouse_ext      (ps2_mouse_ext),

    .img_mounted        (img_mounted),
    .img_readonly       (img_readonly),
    .img_size           (img_size),
    .sd_lba             (sd_lba),
    .sd_blk_cnt         (sd_blk_cnt),
    .sd_rd              (sd_rd),
    .sd_wr              (sd_wr),
    .sd_ack             (sd_ack),
    .sd_buff_addr       (sd_buff_addr),
    .sd_buff_dout       (sd_buff_dout),
    .sd_buff_din        (sd_buff_din),
    .sd_buff_wr         (sd_buff_wr),

    .ioctl_download     (ioctl_download),
    .ioctl_index        (ioctl_index),
    .ioctl_wr           (ioctl_wr),
    .ioctl_addr         (ioctl_addr),
    .ioctl_dout         (ioctl_dout),
    .ioctl_wait         (ioctl_wait)
);

wire sys_rst = RESET | ~pll_sys_locked | ~pll_aud_locked | ~pll_vga_locked | status[0] | buttons[1];

wire [1:0] ar = status[9:8];
assign VIDEO_ARX = (!ar) ? 13'd4 : {11'd0, ar - 2'd1};
assign VIDEO_ARY = (!ar) ? 13'd3 : 13'd0;

ddr3_req_t      soc_ddr3_req;
ddr3_rsp_t      soc_ddr3_rsp;
aud_ioctl_rom_t aud_ioctl_rom;
aud_pcm_t       soc_pcm;
wire [15:0]     sdram_dq_o;
wire            sdram_dq_oe;
wire  [7:0]     port80_post;

assign DDRAM_ADDR     = soc_ddr3_req.addr;
assign DDRAM_BURSTCNT = soc_ddr3_req.burstcnt;
assign DDRAM_DIN      = soc_ddr3_req.wdata;
assign DDRAM_BE       = soc_ddr3_req.be;
assign DDRAM_WE       = soc_ddr3_req.valid &&  soc_ddr3_req.we && !ddr3_addr_is_forbidden(soc_ddr3_req.addr);
assign DDRAM_RD       = soc_ddr3_req.valid && !soc_ddr3_req.we && !ddr3_addr_is_forbidden(soc_ddr3_req.addr);

assign soc_ddr3_rsp.ready  = ~DDRAM_BUSY;
assign soc_ddr3_rsp.rvalid = DDRAM_DOUT_READY;
assign soc_ddr3_rsp.rdata  = DDRAM_DOUT;

assign aud_ioctl_rom.download  = ioctl_download && (ioctl_index[7:0] == 8'h80);
assign aud_ioctl_rom.wr        = ioctl_wr && (ioctl_index[7:0] == 8'h80);
assign aud_ioctl_rom.byte_addr = ioctl_addr[19:0];
assign aud_ioctl_rom.wdata     = ioctl_dout;
assign aud_ioctl_rom.wide_16   = 1'b1;

pentium_pc_top u_pentium_pc (
    .clk_cpu       (clk_cpu),
    .clk_aud       (clk_aud),
    .clk_sdram     (clk_sdram),
    .clk_vga       (clk_vga),
    .rst           (sys_rst),
    .cfg_pci_div3  (1'b0),
    .cfg_id_440fx  (status[3]),
    .aud_mode      (aud_mode_e'(status[2:1])),

    .ddr3_req      (soc_ddr3_req),
    .ddr3_rsp      (soc_ddr3_rsp),

    .ps2_key       (ps2_key),
    .ps2_mouse     (ps2_mouse),
    .ps2_mouse_ext (ps2_mouse_ext),
    .uart_rxd      (UART_RXD),
    .uart_txd      (UART_TXD),
    .ioctl_rom     (aud_ioctl_rom),
    .ioctl_wait    (ioctl_wait),

    .ce_pixel      (CE_PIXEL),
    .vga_r         (VGA_R),
    .vga_g         (VGA_G),
    .vga_b         (VGA_B),
    .vga_hs        (VGA_HS),
    .vga_vs        (VGA_VS),
    .vga_de        (VGA_DE),

    .pcm_out       (soc_pcm),

    .sdram_cke     (SDRAM_CKE),
    .sdram_a       (SDRAM_A),
    .sdram_ba      (SDRAM_BA),
    .sdram_dq_o    (sdram_dq_o),
    .sdram_dq_oe   (sdram_dq_oe),
    .sdram_dq_i    (SDRAM_DQ),
    .sdram_dqml    (SDRAM_DQML),
    .sdram_dqmh    (SDRAM_DQMH),
    .sdram_ncs     (SDRAM_nCS),
    .sdram_ncas    (SDRAM_nCAS),
    .sdram_nras    (SDRAM_nRAS),
    .sdram_nwe     (SDRAM_nWE),

    .port80_post   (port80_post)
);

assign SDRAM_DQ = sdram_dq_oe ? sdram_dq_o : 16'hZZZZ;

// Phase 0 audio output sync (replaced by 44.1 -> 48 kHz resampler in Track P2B)
logic [15:0] aud_l_meta1, aud_l_meta2;
logic [15:0] aud_r_meta1, aud_r_meta2;
always_ff @(posedge CLK_AUDIO) begin
    aud_l_meta1 <= soc_pcm.left[23:8];
    aud_l_meta2 <= aud_l_meta1;
    aud_r_meta1 <= soc_pcm.right[23:8];
    aud_r_meta2 <= aud_r_meta1;
end
assign AUDIO_L  = aud_l_meta2;
assign AUDIO_R  = aud_r_meta2;
assign LED_USER = port80_post[0];

endmodule
