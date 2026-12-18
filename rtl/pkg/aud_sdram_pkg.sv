// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 45.1584 MHz / 90.3168 MHz dual-audio subsystem & 128 MB GPIO SDRAM contract.
// Reference: E-mu AWE32/EMU8000 Programmer's Guide Rev 1.00,
//            Advanced Gravis UltraSound GF1 Lowlevel ToolKit v2.22.

package aud_sdram_pkg;

    // 128 MB GPIO SDRAM byte and 16-bit word address map
    localparam logic [26:0] AUD_EMU_ROM_BYTE_BASE = 27'h000_0000; // 4 MB window (1 MB CT1972 ROM)
    localparam logic [25:0] AUD_EMU_ROM_WORD_BASE = 26'h000_0000;
    localparam logic [26:0] AUD_EMU_ROM_BYTES     = 27'h010_0000; // 1 MB active ROM

    localparam logic [26:0] AUD_EMU_RAM_BYTE_BASE = 27'h040_0000; // 28 MB EMU8000 SIMM DRAM
    localparam logic [25:0] AUD_EMU_RAM_WORD_BASE = 26'h020_0000;
    localparam logic [26:0] AUD_EMU_RAM_BYTES     = 27'h1C0_0000;

    localparam logic [26:0] AUD_EMU_FX_BYTE_BASE  = 27'h200_0000; // 64 KB window (32 KB FX tank)
    localparam logic [25:0] AUD_EMU_FX_WORD_BASE  = 26'h100_0000;
    localparam logic [26:0] AUD_EMU_FX_BYTES      = 27'h000_8000;

    localparam logic [26:0] AUD_GF1_RAM_BYTE_BASE = 27'h210_0000; // 1 MB GF1 DRAM (4 x 256 KB)
    localparam logic [25:0] AUD_GF1_RAM_WORD_BASE = 26'h108_0000;
    localparam logic [26:0] AUD_GF1_RAM_BYTES     = 27'h010_0000;

    // Deterministic 64-slot TDM schedule per 44.1 kHz frame (1024 clk_aud cycles)
    localparam int unsigned AUD_FRAME_CLKS        = 1024;
    localparam int unsigned AUD_SLOTS_PER_FRAME   = 64;
    localparam int unsigned AUD_CLKS_PER_SLOT     = 16;

    localparam int unsigned AUD_SLOT_EMU_VOICE_LO = 0;  // 32 EMU8000 voices
    localparam int unsigned AUD_SLOT_EMU_VOICE_HI = 31;
    localparam int unsigned AUD_SLOT_EMU_FX_LO    = 32; // 4 EMU8000 FX tank R/W slots
    localparam int unsigned AUD_SLOT_EMU_FX_HI    = 35;
    localparam int unsigned AUD_SLOT_GF1_VOICE_LO = 36; // 14 GF1 voice fetches
    localparam int unsigned AUD_SLOT_GF1_VOICE_HI = 49;
    localparam int unsigned AUD_SLOT_HOST_IO_LO   = 50; // 12 host PIO/DMA/ROM loader slots
    localparam int unsigned AUD_SLOT_HOST_IO_HI   = 61;
    localparam int unsigned AUD_SLOT_REFRESH_LO   = 62; // 2 SDRAM auto-refresh slots
    localparam int unsigned AUD_SLOT_REFRESH_HI   = 63;

    // OSD-selectable sound card configuration
    typedef enum logic [1:0] {
        AUD_AWE32 = 2'd0,
        AUD_GUS   = 2'd1,
        AUD_BOTH  = 2'd2,
        AUD_OFF   = 2'd3
    } aud_mode_e;

    // 24-bit signed stereo PCM stream at 44.1 kHz (clk_aud domain)
    typedef struct packed {
        logic               valid_44k1;
        logic signed [23:0] left;
        logic signed [23:0] right;
    } aud_pcm_t;

    // Internal 16-bit GPIO SDRAM client request/response
    typedef struct packed {
        logic        valid;
        logic        we;
        logic [25:0] word_addr;
        logic [15:0] wdata;
        logic [1:0]  be;
    } aud_sdram_req_t;

    typedef struct packed {
        logic        ready;
        logic        rvalid;
        logic [15:0] rdata;
    } aud_sdram_rsp_t;

    // Wave ROM (boot2.rom, ioctl_index == 8'h80) download interface
    typedef struct packed {
        logic        download;
        logic        wr;
        logic [19:0] byte_addr;     // 1 MB CT1972 ROM byte offset
        logic [15:0] wdata;         // 16-bit (wide_16=1) or low-byte payload
        logic        wide_16;
    } aud_ioctl_rom_t;

    localparam aud_pcm_t       AUD_PCM_IDLE       = '0;
    localparam aud_sdram_req_t AUD_SDRAM_REQ_IDLE = '0;
    localparam aud_sdram_rsp_t AUD_SDRAM_RSP_IDLE = '0;
    localparam aud_ioctl_rom_t AUD_IOCTL_ROM_IDLE = '0;

endpackage
