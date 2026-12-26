// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Synchronous pci_ce ISA + dual 8237A DMA bus contract.
// Reference: Intel PIIX4 Datasheet (290562-001) and Winbond W83977TF Datasheet.

package isa_pkg;

    typedef struct packed {
        logic        ior;           // Active-high ISA I/O read
        logic        iow;           // Active-high ISA I/O write
        logic        memr;          // Active-high ISA memory read
        logic        memw;          // Active-high ISA memory write
        logic        aen;           // Active-high DMA Address Enable (masks I/O decode)
        logic [23:0] addr;          // 24-bit ISA address (low 16b for I/O)
        logic [31:0] wdata;         // Write payload (byte-lane aligned)
        logic [3:0]  be;            // Active-high byte enables
        logic [7:0]  dack;          // Active-high 8237A DMA acknowledge [7:0]
        logic        tc;            // Active-high 8237A Terminal Count pulse
    } isa_req_t;

    typedef struct packed {
        logic        claim;         // 1 = slave decodes/claims current cycle
        logic        iochrdy;       // 1 = cycle ready, 0 = extend wait states
        logic        iochk_n;       // Active-low ISA channel check (NMI source)
        logic [31:0] rdata;         // Read payload (valid when claim = 1)
        logic [15:0] irq;           // Active-high ISA IRQ lines 0..15
        logic [7:0]  drq;           // Active-high 8237A DMA request lines 0..7
    } isa_rsp_t;

    localparam isa_req_t ISA_REQ_IDLE = '0;

    function automatic isa_rsp_t isa_rsp_idle();
        isa_rsp_t r;
        r         = '0;
        r.iochrdy = 1'b1;
        r.iochk_n = 1'b1;
        return r;
    endfunction

    // Tri-state-free combiner for multiple ISA slaves (P1D Super I/O, P1F Audio, VGA)
    function automatic isa_rsp_t isa_rsp_merge(input isa_rsp_t a, input isa_rsp_t b);
        isa_rsp_t r;
        r.claim   = a.claim | b.claim;
        r.iochrdy = a.iochrdy & b.iochrdy;
        r.iochk_n = a.iochk_n & b.iochk_n;
        r.rdata   = (a.claim ? a.rdata : 32'h0) | (b.claim ? b.rdata : 32'h0);
        r.irq     = a.irq | b.irq;
        r.drq     = a.drq | b.drq;
        return r;
    endfunction

    // MiSTer hps_io WIDE=1 (16-bit) virtual block device channel contract
    typedef struct packed {
        logic        img_mounted;
        logic        img_readonly;
        logic [63:0] img_size;
        logic        sd_ack;
        logic [8:0]  sd_buff_addr;
        logic [15:0] sd_buff_dout;
        logic        sd_buff_wr;
    } blk_hps_i_t;

    typedef struct packed {
        logic [31:0] sd_lba;
        logic [5:0]  sd_blk_cnt;
        logic        sd_rd;
        logic        sd_wr;
        logic [15:0] sd_buff_din;
    } blk_hps_o_t;

    // BIOS (index 8'h00) & Option ROM (index 8'h40) ioctl download contract
    typedef struct packed {
        logic        download;
        logic [7:0]  index;
        logic        wr;
        logic [24:0] addr;
        logic [15:0] dout;
    } rom_ioctl_t;

    // ATAPI Red Book CD-DA 44.1 kHz stereo stream (clk_cpu -> audio_subsys clk_aud FIFO)
    typedef struct packed {
        logic        flush;         // Clear CD-DA playback FIFO
        logic        playing;       // 1 = active playback (unpaused), 0 = paused/stopped
        logic        push;          // 1-cycle clk_cpu strobe pushing one stereo 16-bit sample
        logic [15:0] left;          // Signed 16-bit left sample
        logic [15:0] right;         // Signed 16-bit right sample
        logic [7:0]  vol_l;         // ATAPI Mode Page 0x0E port 0 volume (0x00..0xFF)
        logic [7:0]  vol_r;         // ATAPI Mode Page 0x0E port 1 volume (0x00..0xFF)
    } cdda_stream_t;

    localparam blk_hps_i_t   BLK_HPS_I_IDLE   = '0;
    localparam blk_hps_o_t   BLK_HPS_O_IDLE   = '0;
    localparam rom_ioctl_t   ROM_IOCTL_IDLE   = '0;
    localparam cdda_stream_t CDDA_STREAM_IDLE = '0;

endpackage
