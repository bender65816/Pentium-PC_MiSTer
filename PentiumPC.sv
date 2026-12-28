// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// MiSTer FPGA Top-Level Wrapper for Pentium-PC (P55C / 430TX / PIIX4 / MGA-2064W / AWE32+GUS).

module emu
(
    `include "sys/emu_ports.vh"
);

import ddr3_map_pkg::*;
import isa_pkg::*;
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
assign LED_POWER = {1'b1, ~acpi_soft_off};
assign LED_DISK  = {1'b1, (|sd_rd) | (|sd_wr)};
assign BUTTONS   = 2'b00;

`ifdef PENTIUM_VIDEO_ET6000
localparam bit CFG_ENABLE_AWE32  = 1'b0;
localparam bit CFG_ENABLE_GUS    = 1'b0;
localparam bit CFG_ENABLE_ET6000 = 1'b1;

`ifndef PENTIUM_ET6K_DEF_MHZ
`define PENTIUM_ET6K_DEF_MHZ 80
`endif

localparam int CFG_DEF_CPU_MHZ = `PENTIUM_ET6K_DEF_MHZ;
localparam logic [2:0] CFG_DEF_FREQ_CODE =
    (CFG_DEF_CPU_MHZ == 100) ? 3'd3 :
    (CFG_DEF_CPU_MHZ == 95)  ? 3'd6 :
    (CFG_DEF_CPU_MHZ == 90)  ? 3'd2 :
    (CFG_DEF_CPU_MHZ == 85)  ? 3'd1 : 3'd0;
localparam PLL_SYS_OUT_STR =
    (CFG_DEF_CPU_MHZ == 100) ? "100.000000 MHz" :
    (CFG_DEF_CPU_MHZ == 95)  ? "95.000000 MHz"  :
    (CFG_DEF_CPU_MHZ == 90)  ? "90.000000 MHz"  :
    (CFG_DEF_CPU_MHZ == 85)  ? "85.000000 MHz"  : "80.000000 MHz";
localparam PLL_SYS_VCO_STR =
    (CFG_DEF_CPU_MHZ == 100) ? "1000.0 MHz" :
    (CFG_DEF_CPU_MHZ == 95)  ? "950.0 MHz"  :
    (CFG_DEF_CPU_MHZ == 90)  ? "900.0 MHz"  :
    (CFG_DEF_CPU_MHZ == 85)  ? "850.0 MHz"  : "800.0 MHz";
localparam int PLL_SYS_M_HI =
    (CFG_DEF_CPU_MHZ == 100) ? 10 :
    (CFG_DEF_CPU_MHZ == 95)  ? 10 :
    (CFG_DEF_CPU_MHZ == 90)  ? 9  :
    (CFG_DEF_CPU_MHZ == 85)  ? 9  : 8;
localparam int PLL_SYS_M_LO =
    (CFG_DEF_CPU_MHZ == 100) ? 10 :
    (CFG_DEF_CPU_MHZ == 95)  ? 9  :
    (CFG_DEF_CPU_MHZ == 90)  ? 9  :
    (CFG_DEF_CPU_MHZ == 85)  ? 8  : 8;
localparam PLL_SYS_M_ODD_STR =
    (CFG_DEF_CPU_MHZ == 95 || CFG_DEF_CPU_MHZ == 85) ? "true" : "false";
`elsif PENTIUM_SOUND_GUS
localparam bit CFG_ENABLE_AWE32  = 1'b0;
localparam bit CFG_ENABLE_GUS    = 1'b1;
localparam bit CFG_ENABLE_ET6000 = 1'b0;
localparam logic [2:0] CFG_DEF_FREQ_CODE = 3'd0;
localparam PLL_SYS_OUT_STR   = "80.000000 MHz";
localparam PLL_SYS_VCO_STR   = "800.0 MHz";
localparam int PLL_SYS_M_HI  = 8;
localparam int PLL_SYS_M_LO  = 8;
localparam PLL_SYS_M_ODD_STR = "false";
`else
localparam bit CFG_ENABLE_AWE32  = 1'b1;
localparam bit CFG_ENABLE_GUS    = 1'b0;
localparam bit CFG_ENABLE_ET6000 = 1'b0;
localparam logic [2:0] CFG_DEF_FREQ_CODE = 3'd0;
localparam PLL_SYS_OUT_STR   = "80.000000 MHz";
localparam PLL_SYS_VCO_STR   = "800.0 MHz";
localparam int PLL_SYS_M_HI  = 8;
localparam int PLL_SYS_M_LO  = 8;
localparam PLL_SYS_M_ODD_STR = "false";
`endif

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
`ifdef PENTIUM_VIDEO_ET6000
    "O[1],Audio Card,SB16 + OPL3,Off;",
    (CFG_DEF_CPU_MHZ == 100) ?
        "O[18:16],CPU Frequency,100 MHz,105 MHz (Turbo),110 MHz (Turbo),120 MHz (Turbo),80 MHz,85 MHz,90 MHz,95 MHz;" :
    (CFG_DEF_CPU_MHZ == 95) ?
        "O[18:16],CPU Frequency,95 MHz,100 MHz (Turbo),105 MHz (Turbo),110 MHz (Turbo),120 MHz (Turbo),80 MHz,85 MHz,90 MHz;" :
    (CFG_DEF_CPU_MHZ == 90) ?
        "O[18:16],CPU Frequency,90 MHz,95 MHz (Turbo),100 MHz (Turbo),105 MHz (Turbo),110 MHz (Turbo),120 MHz (Turbo),80 MHz,85 MHz;" :
    (CFG_DEF_CPU_MHZ == 85) ?
        "O[18:16],CPU Frequency,85 MHz,90 MHz (Turbo),95 MHz (Turbo),100 MHz (Turbo),105 MHz (Turbo),110 MHz (Turbo),120 MHz (Turbo),80 MHz;" :
        "O[18:16],CPU Frequency,80 MHz,85 MHz (Turbo),90 MHz (Turbo),95 MHz (Turbo),100 MHz (Turbo),105 MHz (Turbo),110 MHz (Turbo),120 MHz (Turbo);",
    "O[23:21],CPU Throttle,Full Speed,486DX2-66,486DX-33,386DX-25,XT 4.77 MHz;",
    "O[6:4],Memory,256MB,128MB,64MB,32MB,16MB;",
    "O[3],Chipset ID,440FX (1237),430TX (7100);",
    "O[7],PCI Ratio,2:1 (Auto),Force 3:1;",
    "O[15],Fast VGA A0000 WC,Off,On;",
    "O[12:10],Ethernet Link,Shared (eth0),Off,Dedicated (eth1),MACVLAN,TAP;",
    "O[25:24],ISA NE2000 (0x300),Off,IRQ 10,IRQ 9,IRQ 3;",
    "O[27],Shared Folder,On,Off;",
    "O[9:8],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
    "O[20:19],Stereo Mix,None,25%,50%,100% (Mono);",
`else
`ifdef PENTIUM_SOUND_GUS
    "O[2:1],Audio Card,GUS + SB16,GUS Only,SB16 + OPL3 Only,Off;",
`else
    "O[2:1],Audio Card,AWE32 + SB16,SB16 + OPL3 Only,Off;",
`endif
    "O[14:13],CPU Frequency,80 MHz,85 MHz (Turbo),90 MHz (Turbo),100 MHz (Turbo);",
    "O[6:4],Memory,256MB,128MB,64MB,32MB,16MB;",
    "O[3],Chipset ID,440FX (1237),430TX (7100);",
    "O[7],PCI Ratio,2:1 (Auto),Force 3:1;",
    "O[15],Fast VGA A0000 WC,Off,On;",
    "O[12:10],Ethernet Link,Shared (eth0),Off,Dedicated (eth1),MACVLAN,TAP;",
    "O[25:24],ISA NE2000 (0x300),Off,IRQ 10,IRQ 9,IRQ 3;",
    "O[27],Shared Folder,On,Off;",
    "O[9:8],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
    "O[20:19],Stereo Mix,None,25%,50%,100% (Mono);",
`endif
    "h0-;",
    "h0O[26],MT32-pi,On,Off;",
    "h1O[28],Synth,Munt,FluidSynth;",
    "h1H2O[30:29],Munt ROM,MT-32 v1,MT-32 v2,CM-32L;",
    "h1h2O[33:31],SoundFont,0,1,2,3,4,5,6,7;",
    "h1T[34],Reset Notes;",
    "-;",
    "T[0],Reset PC;",
    "V,v",`BUILD_DATE
};

wire        clk_cpu;
wire        clk_aud;
wire        clk_sdram;
wire        clk_sdram_cap;
wire        sdram_clk_pin;
wire        clk_vga;
wire        pll_sys_locked;
wire        pll_aud_locked;
wire        pll_vga_locked;
wire        pll_vram_locked;
wire [63:0] pll_sys_reconfig_to;
wire [63:0] pll_sys_reconfig_from;
wire        pll_reconfig_rst;

pll_sys #(
    .OUT_FREQ_STR (PLL_SYS_OUT_STR),
    .VCO_FREQ_STR (PLL_SYS_VCO_STR),
    .M_HI         (PLL_SYS_M_HI),
    .M_LO         (PLL_SYS_M_LO),
    .M_ODD_STR    (PLL_SYS_M_ODD_STR)
) pll_sys_inst (
    .refclk            (CLK_50M),
    .rst               (1'b0),
    .reconfig_to_pll   (pll_sys_reconfig_to),
    .reconfig_from_pll (pll_sys_reconfig_from),
    .outclk_0          (clk_cpu),
    .locked            (pll_sys_locked)
);

`ifdef PENTIUM_VIDEO_ET6000
wire aud_sdram_unused1, aud_sdram_unused2;

// Single 50 MHz -> 540 MHz VCO integer PLL for 108 MHz SDRAM (+189 deg altddio_out SDRAM_CLK,
// 0 deg dedicated DQ IOE capture clock outclk_3) + 108 MHz VGA (5/6 PLLs). 108.0 MHz (9.259 ns > 9.01 ns
// Cyclone V I7 4-corner round-trip window at -max 6.35/-min 2.95 ns) closes all 4 corners cleanly.
pll_vram #(
    .FREQ_MHZ           ("108.000000 MHz"),
    .PHASE_SHIFT_PS     ("4861 ps"),
    .CAP_PHASE_SHIFT_PS ("0 ps"),
    .ENABLE_DDIO        (1'b1),
    .ENABLE_VGA_CLK     (1'b1)
) pll_vram_inst (
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_sdram),
    .outclk_1 (sdram_clk_pin),
    .outclk_2 (clk_vga),
    .outclk_3 (clk_sdram_cap),
    .locked   (pll_vram_locked)
);
assign pll_vga_locked = pll_vram_locked;

pll_aud #(
    .ENABLE_SDRAM_CLK (1'b0)
) pll_aud_inst (
    .refclk   (clk_vga),
    .rst      (~pll_vga_locked),
    .outclk_0 (clk_aud),
    .outclk_1 (aud_sdram_unused1),
    .outclk_2 (aud_sdram_unused2),
    .locked   (pll_aud_locked)
);
`else
pll_vga pll_vga_inst (
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_vga),
    .locked   (pll_vga_locked)
);
assign pll_vram_locked = 1'b1;
assign clk_sdram_cap   = clk_sdram;

pll_aud pll_aud_inst (
    .refclk   (clk_vga),
    .rst      (~pll_vga_locked),
    .outclk_0 (clk_aud),
    .outclk_1 (clk_sdram),
    .outclk_2 (sdram_clk_pin),
    .locked   (pll_aud_locked)
);
`endif

assign SDRAM_CLK = sdram_clk_pin;
assign CLK_VIDEO = clk_vga;
assign DDRAM_CLK = clk_cpu;

localparam int VDNUM = 6;

wire [127:0] status;
wire   [1:0] buttons;
wire         forced_scandoubler;
wire         direct_video;
wire  [21:0] gamma_bus;
wire  [64:0] hps_rtc;

wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;
wire  [15:0] ps2_mouse_ext;
wire  [31:0] joy0, joy1;
wire  [15:0] joy_a0, joy_a1;
wire   [7:0] uart_mode;
wire  [31:0] uart_speed;

logic        mt32_avail_meta1_q, mt32_avail_meta2_q;
wire         mt32_disable = status[26];
wire         mt32_use     = mt32_avail_meta2_q & ~mt32_disable;
wire         mt32_mute    = mt32_avail_meta2_q &  mt32_disable;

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

blk_hps_i_t [1:0] fdd_blk_i;
blk_hps_o_t [1:0] fdd_blk_o;
blk_hps_i_t [3:0] ide_blk_i;
blk_hps_o_t [3:0] ide_blk_o;

// hps_io runs directly on clk_cpu (sys_top synchronizes h2f_gp into clk_sys)
logic [VDNUM-1:0] img_mounted_prev_q;

always_ff @(posedge clk_cpu) begin
    img_mounted_prev_q <= img_mounted;
end

wire [VDNUM-1:0] img_mounted_pulse = img_mounted & ~img_mounted_prev_q;

genvar g;
generate
    for (g = 0; g < 2; g = g + 1) begin : gen_fdd_blk
        assign fdd_blk_i[g].img_mounted  = img_mounted_pulse[g];
        assign fdd_blk_i[g].img_readonly = img_readonly;
        assign fdd_blk_i[g].img_size     = img_size;
        assign fdd_blk_i[g].sd_ack       = sd_ack[g];
        assign fdd_blk_i[g].sd_buff_addr = sd_buff_addr;
        assign fdd_blk_i[g].sd_buff_dout = sd_buff_dout;
        assign fdd_blk_i[g].sd_buff_wr   = sd_buff_wr;

        assign sd_lba[g]      = fdd_blk_o[g].sd_lba;
        assign sd_blk_cnt[g]  = fdd_blk_o[g].sd_blk_cnt;
        assign sd_rd[g]       = fdd_blk_o[g].sd_rd;
        assign sd_wr[g]       = fdd_blk_o[g].sd_wr;
        assign sd_buff_din[g] = fdd_blk_o[g].sd_buff_din;
    end
    for (g = 0; g < 4; g = g + 1) begin : gen_ide_blk
        assign ide_blk_i[g].img_mounted  = img_mounted_pulse[g + 2];
        assign ide_blk_i[g].img_readonly = img_readonly;
        assign ide_blk_i[g].img_size     = img_size;
        assign ide_blk_i[g].sd_ack       = sd_ack[g + 2];
        assign ide_blk_i[g].sd_buff_addr = sd_buff_addr;
        assign ide_blk_i[g].sd_buff_dout = sd_buff_dout;
        assign ide_blk_i[g].sd_buff_wr   = sd_buff_wr;

        assign sd_lba[g + 2]      = ide_blk_o[g].sd_lba;
        assign sd_blk_cnt[g + 2]  = ide_blk_o[g].sd_blk_cnt;
        assign sd_rd[g + 2]       = ide_blk_o[g].sd_rd;
        assign sd_wr[g + 2]       = ide_blk_o[g].sd_wr;
        assign sd_buff_din[g + 2] = ide_blk_o[g].sd_buff_din;
    end
endgenerate

hps_io #(.CONF_STR(CONF_STR), .CONF_STR_BRAM(1), .VDNUM(VDNUM), .BLKSZ(2), .PS2DIV(0), .WIDE(1)) hps_io (
    .clk_sys            (clk_cpu),
    .HPS_BUS            (HPS_BUS),

    .buttons            (buttons),
    .status             (status),
    .status_menumask    ({13'd0, status[28], mt32_use, mt32_avail_meta2_q}),
    .forced_scandoubler (forced_scandoubler),
    .direct_video       (direct_video),
    .gamma_bus          (gamma_bus),
    .video_rotated      (1'b0),
    .new_vmode          (1'b0),
    .RTC                (hps_rtc),

    .ps2_key            (ps2_key),
    .ps2_mouse          (ps2_mouse),
    .ps2_mouse_ext      (ps2_mouse_ext),

    .joystick_0         (joy0),
    .joystick_1         (joy1),
    .joystick_l_analog_0(joy_a0),
    .joystick_l_analog_1(joy_a1),

    .uart_mode          (uart_mode),
    .uart_speed         (uart_speed),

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

logic [2:0] cfg_cpu_freq;
logic [2:0] cfg_cpu_throttle;
aud_mode_e  cfg_aud_mode;

`ifdef PENTIUM_VIDEO_ET6000
always_comb begin
    if (CFG_DEF_CPU_MHZ == 100) begin
        case (status[18:16])
            3'd0: cfg_cpu_freq = 3'd3; // 100 MHz (default)
            3'd1: cfg_cpu_freq = 3'd7; // 105 MHz
            3'd2: cfg_cpu_freq = 3'd4; // 110 MHz
            3'd3: cfg_cpu_freq = 3'd5; // 120 MHz
            3'd4: cfg_cpu_freq = 3'd0; //  80 MHz
            3'd5: cfg_cpu_freq = 3'd1; //  85 MHz
            3'd6: cfg_cpu_freq = 3'd2; //  90 MHz
            3'd7: cfg_cpu_freq = 3'd6; //  95 MHz
        endcase
    end else if (CFG_DEF_CPU_MHZ == 95) begin
        case (status[18:16])
            3'd0: cfg_cpu_freq = 3'd6; //  95 MHz (default)
            3'd1: cfg_cpu_freq = 3'd3; // 100 MHz
            3'd2: cfg_cpu_freq = 3'd7; // 105 MHz
            3'd3: cfg_cpu_freq = 3'd4; // 110 MHz
            3'd4: cfg_cpu_freq = 3'd5; // 120 MHz
            3'd5: cfg_cpu_freq = 3'd0; //  80 MHz
            3'd6: cfg_cpu_freq = 3'd1; //  85 MHz
            3'd7: cfg_cpu_freq = 3'd2; //  90 MHz
        endcase
    end else if (CFG_DEF_CPU_MHZ == 90) begin
        case (status[18:16])
            3'd0: cfg_cpu_freq = 3'd2; //  90 MHz (default)
            3'd1: cfg_cpu_freq = 3'd6; //  95 MHz
            3'd2: cfg_cpu_freq = 3'd3; // 100 MHz
            3'd3: cfg_cpu_freq = 3'd7; // 105 MHz
            3'd4: cfg_cpu_freq = 3'd4; // 110 MHz
            3'd5: cfg_cpu_freq = 3'd5; // 120 MHz
            3'd6: cfg_cpu_freq = 3'd0; //  80 MHz
            3'd7: cfg_cpu_freq = 3'd1; //  85 MHz
        endcase
    end else if (CFG_DEF_CPU_MHZ == 85) begin
        case (status[18:16])
            3'd0: cfg_cpu_freq = 3'd1; //  85 MHz (default)
            3'd1: cfg_cpu_freq = 3'd2; //  90 MHz
            3'd2: cfg_cpu_freq = 3'd6; //  95 MHz
            3'd3: cfg_cpu_freq = 3'd3; // 100 MHz
            3'd4: cfg_cpu_freq = 3'd7; // 105 MHz
            3'd5: cfg_cpu_freq = 3'd4; // 110 MHz
            3'd6: cfg_cpu_freq = 3'd5; // 120 MHz
            3'd7: cfg_cpu_freq = 3'd0; //  80 MHz
        endcase
    end else begin
        case (status[18:16])
            3'd0: cfg_cpu_freq = 3'd0; //  80 MHz (default)
            3'd1: cfg_cpu_freq = 3'd1; //  85 MHz
            3'd2: cfg_cpu_freq = 3'd2; //  90 MHz
            3'd3: cfg_cpu_freq = 3'd6; //  95 MHz
            3'd4: cfg_cpu_freq = 3'd3; // 100 MHz
            3'd5: cfg_cpu_freq = 3'd7; // 105 MHz
            3'd6: cfg_cpu_freq = 3'd4; // 110 MHz
            3'd7: cfg_cpu_freq = 3'd5; // 120 MHz
        endcase
    end

    case (status[23:21])
        3'd0:    cfg_cpu_throttle = 3'd0; // Full Speed (8/8)
        3'd1:    cfg_cpu_throttle = 3'd3; // 486DX2-66  (5/8)
        3'd2:    cfg_cpu_throttle = 3'd5; // 486DX-33   (3/8)
        3'd3:    cfg_cpu_throttle = 3'd6; // 386DX-25   (2/8)
        default: cfg_cpu_throttle = 3'd7; // XT 4.77 MHz (1/8)
    endcase

    cfg_aud_mode = status[1] ? AUD_OFF : AUD_AWE32;
end
`else
always_comb begin
    cfg_cpu_freq     = {1'b0, status[14:13]};
    cfg_cpu_throttle = 3'd0;
    cfg_aud_mode     = aud_mode_e'(status[2:1]);
end
`endif

wire cfg_pci_div3 = status[7] | (cfg_cpu_freq >= 3'd2);

cpu_pll_reconfig #(
    .DEFAULT_FREQ_CODE (CFG_DEF_FREQ_CODE)
) u_cpu_pll_reconfig (
    .clk_50m           (CLK_50M),
    .rst               (RESET),
    .cfg_cpu_freq      (cfg_cpu_freq),
    .pll_locked        (pll_sys_locked),
    .reconfig_to_pll   (pll_sys_reconfig_to),
    .reconfig_from_pll (pll_sys_reconfig_from),
    .reconfig_rst      (pll_reconfig_rst)
);

wire  raw_async_rst = RESET | ~pll_sys_locked | ~pll_aud_locked | ~pll_vga_locked | ~pll_vram_locked | pll_reconfig_rst;
logic rst_sync_meta1_q, rst_sync_meta2_q;
logic por_sync_meta1_q, por_sync_meta2_q;
always_ff @(posedge clk_cpu) begin
    rst_sync_meta1_q <= raw_async_rst;
    rst_sync_meta2_q <= rst_sync_meta1_q;
    por_sync_meta1_q <= RESET;
    por_sync_meta2_q <= por_sync_meta1_q;
end

wire hard_rst = raw_async_rst | rst_sync_meta2_q;
wire pc_rst   = status[0] | buttons[1];
wire por_rst  = RESET | por_sync_meta2_q;

wire [1:0] ar = status[9:8];
assign VIDEO_ARX = (!ar) ? 13'd4 : {11'd0, ar - 2'd1};
assign VIDEO_ARY = (!ar) ? 13'd3 : 13'd0;

ddr3_req_t          soc_ddr3_req;
ddr3_rsp_t          soc_ddr3_rsp;
rom_ioctl_t         rom_ioctl;
aud_ioctl_rom_t     aud_ioctl_rom;
aud_pcm_t           soc_pcm;
wire                pc_spkr_out;
wire signed  [15:0] aux_pcm_l, aux_pcm_r;
wire                midi_txd;
wire                mt32_midi_rx;
wire                com1_txd, com1_rts, com1_dtr;
wire                uart_is_midi = (uart_mode == 8'd3);
wire                ext_midi_rxd = (uart_is_midi ? UART_RXD : 1'b1) &
                                   ((mt32_use || !mt32_avail_meta2_q) ? mt32_midi_rx : 1'b1);
wire                acpi_soft_off;

assign UART_TXD = uart_is_midi ? midi_txd : com1_txd;
assign UART_RTS = uart_is_midi ? 1'b0     : com1_rts;
assign UART_DTR = uart_is_midi ? 1'b0     : com1_dtr;
wire         [15:0] sdram_dq_o;
wire                sdram_dq_oe;
wire          [7:0] port80_post;

assign DDRAM_ADDR     = soc_ddr3_req.addr;
assign DDRAM_BURSTCNT = soc_ddr3_req.burstcnt;
assign DDRAM_DIN      = soc_ddr3_req.wdata;
assign DDRAM_BE       = soc_ddr3_req.be;
assign DDRAM_WE       = soc_ddr3_req.valid &&  soc_ddr3_req.we;
assign DDRAM_RD       = soc_ddr3_req.valid && !soc_ddr3_req.we;

assign soc_ddr3_rsp.ready  = ~DDRAM_BUSY;
assign soc_ddr3_rsp.rvalid = DDRAM_DOUT_READY;
assign soc_ddr3_rsp.rdata  = DDRAM_DOUT;

`ifdef PENTIUM_VIDEO_ET6000
assign rom_ioctl.download = ioctl_download && (ioctl_index[7:0] == 8'h00);
assign rom_ioctl.index    = ioctl_index[7:0];
assign rom_ioctl.wr       = ioctl_wr && (ioctl_index[7:0] == 8'h00);
assign rom_ioctl.addr     = ioctl_addr[24:0];
assign rom_ioctl.dout     = ioctl_dout;

assign aud_ioctl_rom.download  = 1'b0;
assign aud_ioctl_rom.wr        = 1'b0;
assign aud_ioctl_rom.byte_addr = 20'd0;
assign aud_ioctl_rom.wdata     = 16'd0;
assign aud_ioctl_rom.wide_16   = 1'b1;
`else
assign rom_ioctl.download = ioctl_download && ((ioctl_index[7:0] == 8'h00) || (ioctl_index[7:0] == 8'h40));
assign rom_ioctl.index    = ioctl_index[7:0];
assign rom_ioctl.wr       = ioctl_wr && ((ioctl_index[7:0] == 8'h00) || (ioctl_index[7:0] == 8'h40));
assign rom_ioctl.addr     = ioctl_addr[24:0];
assign rom_ioctl.dout     = ioctl_dout;

assign aud_ioctl_rom.download  = ioctl_download && (ioctl_index[7:0] == 8'h80);
assign aud_ioctl_rom.wr        = ioctl_wr && (ioctl_index[7:0] == 8'h80);
assign aud_ioctl_rom.byte_addr = ioctl_addr[19:0];
assign aud_ioctl_rom.wdata     = ioctl_dout;
assign aud_ioctl_rom.wide_16   = 1'b1;
`endif

pentium_pc_top #(
    .L2_SIZE_KB    (256),
    .ENABLE_AWE32  (CFG_ENABLE_AWE32),
    .ENABLE_GUS    (CFG_ENABLE_GUS),
    .ENABLE_ET6000 (CFG_ENABLE_ET6000)
) u_pentium_pc (
    .clk_cpu       (clk_cpu),
    .clk_aud       (clk_aud),
    .clk_sdram     (clk_sdram),
    .clk_sdram_cap (clk_sdram_cap),
    .clk_vga       (clk_vga),
    .rst           (hard_rst),
    .pc_rst        (pc_rst),
    .por_rst       (por_rst),
    .cfg_cpu_freq     (cfg_cpu_freq),
    .cfg_cpu_throttle (cfg_cpu_throttle),
    .cfg_pci_div3     (cfg_pci_div3),
    .cfg_vga_a0000_wc (status[15]),
    .cfg_id_440fx     (~status[3]),
    .cfg_ram_sz       (status[6:4]),
    .cfg_isa_ne2k     (status[25:24]),
    .cfg_sharefs_en   (~status[27]),
    .aud_mode         (cfg_aud_mode),
    .hps_rtc       (hps_rtc),

    .ddr3_req      (soc_ddr3_req),
    .ddr3_rsp      (soc_ddr3_rsp),

    .fdd_blk_i     (fdd_blk_i),
    .fdd_blk_o     (fdd_blk_o),
    .ide_blk_i     (ide_blk_i),
    .ide_blk_o     (ide_blk_o),

    .rom_ioctl     (rom_ioctl),
    .ioctl_rom     (aud_ioctl_rom),
    .ioctl_wait    (ioctl_wait),

    .ps2_key       (ps2_key),
    .ps2_mouse     (ps2_mouse),
    .ps2_mouse_ext (ps2_mouse_ext),
    .uart_speed    (uart_speed),
    .uart_rxd      (uart_is_midi ? 1'b1 : UART_RXD),
    .uart_txd      (com1_txd),
    .uart_cts      (uart_is_midi ? 1'b0 : UART_CTS),
    .uart_dsr      (uart_is_midi ? 1'b0 : UART_DSR),
    .uart_rts      (com1_rts),
    .uart_dtr      (com1_dtr),
    .midi_rxd      (ext_midi_rxd),
    .midi_txd      (midi_txd),
    .joy0          (joy0),
    .joy1          (joy1),
    .joy_a0        (joy_a0),
    .joy_a1        (joy_a1),

    .ce_pixel      (CE_PIXEL),
    .vga_r         (VGA_R),
    .vga_g         (VGA_G),
    .vga_b         (VGA_B),
    .vga_hs        (VGA_HS),
    .vga_vs        (VGA_VS),
    .vga_de        (VGA_DE),

    .pcm_out       (soc_pcm),
    .pc_spkr_out   (pc_spkr_out),
    .aux_pcm_l     (aux_pcm_l),
    .aux_pcm_r     (aux_pcm_r),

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

    .acpi_soft_off (acpi_soft_off),
    .port80_post   (port80_post)
);

assign SDRAM_DQ = sdram_dq_oe ? sdram_dq_o : 16'hZZZZ;

`ifdef PENTIUM_VIDEO_ET6000
wire aud_card_off = status[1];
`elsif PENTIUM_SOUND_GUS
wire aud_card_off = (status[2:1] == 2'd3);
`else
wire aud_card_off = (status[2:1] >= 2'd2);
`endif

wire signed [15:0] resamp_audio_l, resamp_audio_r;
wire        [15:0] mt32_i2s_l, mt32_i2s_r;
wire               mt32_available;

logic              mt32_rst_meta1_q, mt32_rst_meta2_q;
logic              mt32_aud_en_meta1_q, mt32_aud_en_meta2_q;
logic        [5:0] mt32_cfg_meta1_q, mt32_cfg_meta2_q;
logic signed [15:0] final_audio_l_q, final_audio_r_q;

initial begin
    mt32_avail_meta1_q   = 1'b0;
    mt32_avail_meta2_q   = 1'b0;
    mt32_rst_meta1_q     = 1'b1;
    mt32_rst_meta2_q     = 1'b1;
    mt32_aud_en_meta1_q  = 1'b0;
    mt32_aud_en_meta2_q  = 1'b0;
    mt32_cfg_meta1_q     = 6'd0;
    mt32_cfg_meta2_q     = 6'd0;
    final_audio_l_q      = 16'sd0;
    final_audio_r_q      = 16'sd0;
end

always @(posedge clk_cpu) begin
    mt32_avail_meta1_q <= mt32_available;
    mt32_avail_meta2_q <= mt32_avail_meta1_q;
end

mt32pi u_mt32pi (
    .CLK_AUDIO       (CLK_AUDIO),
    .CLK_VIDEO       (CLK_VIDEO),
    .CE_PIXEL        (CE_PIXEL),
    .VGA_VS          (VGA_VS),
    .VGA_DE          (VGA_DE),
    .USER_IN         (USER_IN),
    .USER_OUT        (USER_OUT),
    .reset           (mt32_rst_meta2_q),
    .midi_tx         (midi_txd | mt32_mute),
    .midi_rx         (mt32_midi_rx),
    .mt32_i2s_r      (mt32_i2s_r),
    .mt32_i2s_l      (mt32_i2s_l),
    .mt32_available  (mt32_available),
    .mt32_mode_req   (mt32_cfg_meta2_q[5]),
    .mt32_rom_req    (mt32_cfg_meta2_q[4:3]),
    .mt32_sf_req     ({5'd0, mt32_cfg_meta2_q[2:0]}),
    .mt32_mode       (),
    .mt32_rom        (),
    .mt32_sf         (),
    .mt32_newmode    (),
    .mt32_lcd_en     (),
    .mt32_lcd_pix    (),
    .mt32_lcd_update ()
);

audio_out_resampler u_audio_out_resampler (
    .clk_aud     (clk_aud),
    .clk_cpu     (clk_cpu),
    .clk_audio   (CLK_AUDIO),
    .rst         (hard_rst | pc_rst),
    .soc_pcm     (soc_pcm),
    .pc_spkr_out (pc_spkr_out),
    .aux_pcm_l   (aud_card_off ? 16'sd0 : aux_pcm_l),
    .aux_pcm_r   (aud_card_off ? 16'sd0 : aux_pcm_r),
    .audio_l     (resamp_audio_l),
    .audio_r     (resamp_audio_r)
);

wire signed [16:0] mix_mt32_l = $signed({resamp_audio_l[15], resamp_audio_l}) +
                                (mt32_aud_en_meta2_q ? $signed({mt32_i2s_l[15], mt32_i2s_l}) : 17'sd0);
wire signed [16:0] mix_mt32_r = $signed({resamp_audio_r[15], resamp_audio_r}) +
                                (mt32_aud_en_meta2_q ? $signed({mt32_i2s_r[15], mt32_i2s_r}) : 17'sd0);

always @(posedge CLK_AUDIO) begin
    mt32_rst_meta1_q    <= hard_rst | pc_rst | status[34];
    mt32_rst_meta2_q    <= mt32_rst_meta1_q;
    mt32_aud_en_meta1_q <= mt32_use;
    mt32_aud_en_meta2_q <= mt32_aud_en_meta1_q;
    mt32_cfg_meta1_q    <= {status[28], status[30:29], status[33:31]};
    mt32_cfg_meta2_q    <= mt32_cfg_meta1_q;
    final_audio_l_q     <= (mix_mt32_l > 17'sd32767)  ? 16'sd32767  :
                           (mix_mt32_l < -17'sd32768) ? -16'sd32768 : mix_mt32_l[15:0];
    final_audio_r_q     <= (mix_mt32_r > 17'sd32767)  ? 16'sd32767  :
                           (mix_mt32_r < -17'sd32768) ? -16'sd32768 : mix_mt32_r[15:0];
end

assign AUDIO_L = final_audio_l_q;
assign AUDIO_R = final_audio_r_q;
assign LED_USER = port80_post[0];

endmodule
