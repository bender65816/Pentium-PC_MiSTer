// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-system Verilator integration wrapper pairing p55c_core (Pentium MMX)
// with et6000_top (PCI 00:09.0 100C:3208, baked 32 KB retail ET6000 VBE 2.0
// BIOS, 1.0-cyc/beat 64-bit vram_fast_req/rsp sideband, 135 MHz CLKDAC,
// 64x64x2 sprite, scanout, and ACL 2D engine) and a behavioral 4 MB MDRAM +
// 64 KB Option ROM controller with 4-entry WC buffer and 256x64 scanout FIFO.
// Reference: Tseng Labs ET6000 Data Book (1996), PCI Local Bus Spec Rev 2.1.

module tb_et6000_wrap
    import host_bus_pkg::*, p55c_fpu_mmx_pkg::*, pci_pkg::*, isa_pkg::*,
           ddr3_map_pkg::*, et6000_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        clk_vram,
    input  logic        clk_vga,
    input  logic        rst,

    input  logic        cfg_vga_a0000_wc,

    // Startup 64 KB System Test BIOS loader (0xFFFF_0000 / 0x000F_0000)
    input  logic        rom_load_we,
    input  logic [15:0] rom_load_addr,
    input  logic [7:0]  rom_load_data,

    // Zero-cycle memory inspection port for C++ golden pixel/struct checks
    input  logic        dbg_mem_is_vram,
    input  logic [21:0] dbg_mem_addr,
    output logic [31:0] dbg_mem_rdata,

    // Frame-capture milestone handshake (out 0x500, al pauses CPU until frame_ack)
    input  logic        frame_ack,
    output logic        milestone_valid,
    output logic [7:0]  milestone_id,

    // Self-check status & telemetry outputs
    output logic        test_pass_pulse,
    output logic [15:0] test_pass_id,
    output logic        test_fail_pulse,
    output logic [31:0] test_fail_code,
    output logic [7:0]  post_code,
    output logic [31:0] dbg_eip,
    output logic [31:0] fast_wr_beats,
    output logic [31:0] fast_rd_beats,
    output logic        unpack_done_o,

    // Video output (clk_vga)
    output logic        inta_n,
    output logic        ce_pixel,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de
);

    // -------------------------------------------------------------------------
    // Backing System DRAM (4 MB), System BIOS ROM (64 KB), MDRAM (4 MB), OptROM (64 KB)
    // -------------------------------------------------------------------------
    logic [63:0] sys_ram    [0:524287]; // 4 MB System RAM (0x0000_0000..0x003F_FFFF)
    logic [63:0] sys_rom    [0:8191];   // 64 KB System BIOS (0x000F_0000 & 0xFFFF_0000)
    logic [63:0] mdram_mem  [0:524287]; // 4 MB ET6000 MDRAM (0x00_0000..0x3F_FFFF)
    logic [63:0] optrom_mem [0:8191];   // 64 KB Option ROM region (0x40_0000..0x40_FFFF)

    always_ff @(posedge clk_cpu) begin
        if (rom_load_we) begin
            sys_rom[rom_load_addr[15:3]][{rom_load_addr[2:0], 3'b000} +: 8] <= rom_load_data;
        end
    end

    always_comb begin
        logic [63:0] qw;
        qw = dbg_mem_is_vram ? mdram_mem[dbg_mem_addr[21:3]]
                             : sys_ram[dbg_mem_addr[21:3]];
        dbg_mem_rdata = dbg_mem_addr[2] ? qw[63:32] : qw[31:0];
    end

    // -------------------------------------------------------------------------
    // P55C Pentium MMX Core Instance
    // -------------------------------------------------------------------------
    host_req_t     cpu_req;
    host_rsp_t     cpu_rsp;
    snoop_req_t    snoop_req;
    snoop_rsp_t    snoop_rsp;
    cpu_sideband_t sideband;
    fpu_cmd_t      fpu_cmd;
    fpu_rsp_t      fpu_rsp;

    assign snoop_req = '0;
    assign sideband  = cpu_sideband_idle();
    assign fpu_rsp   = fpu_rsp_idle();

    p55c_core #(
        .ALIGN_IO_BUS (1'b0)
    ) u_cpu (
        .clk_cpu          (clk_cpu),
        .rst              (rst),
        .cfg_cpu_throttle (3'd0),
        .host_req  (cpu_req),
        .host_rsp  (cpu_rsp),
        .snoop_req (snoop_req),
        .snoop_rsp (snoop_rsp),
        .sideband  (sideband),
        .fpu_cmd   (fpu_cmd),
        .fpu_rsp   (fpu_rsp),
        .dbg_eip   (dbg_eip)
    );

    // -------------------------------------------------------------------------
    // ET6000 Top-Level & Interconnect Wires
    // -------------------------------------------------------------------------
    et6k_fast_cfg_t et6k_fast_cfg;
    vram_fast_req_t vram_fast_req;
    vram_fast_rsp_t vram_fast_rsp;
    pci_m2t_t       pci_m2t_q;
    pci_t2m_t       pci_t2m;
    isa_req_t       isa_req_q;
    isa_rsp_t       isa_rsp;
    rom_ioctl_t     vbe_ioctl;
    logic           vbe_wait, et6k_bios_ready;

    logic           mdram_init_done_q;
    logic           host_mem_valid, host_mem_we, host_mem_bypass_wc;
    logic [22:3]    host_mem_qw_addr;
    logic [63:0]    host_mem_wdata, host_mem_rdata;
    logic [7:0]     host_mem_be;
    logic           host_mem_ready, host_mem_rvalid;
    logic           wc_flush_req, wc_busy;

    logic           acl_mem_valid, acl_mem_we, acl_mem_ready, acl_mem_rvalid;
    logic [21:3]    acl_mem_qw_addr;
    logic [63:0]    acl_mem_wdata, acl_mem_rdata;
    logic [7:0]     acl_mem_be;

    logic           scan_req_valid, scan_req_is_spr, scan_req_ready;
    logic [18:0]    scan_req_qw_addr;
    logic [3:0]     scan_req_len_qw;
    logic           scan_fifo_rst_vram;
    logic [8:0]     scan_fifo_used_vram;

    logic           scan_fifo_rd_en, scan_fifo_rst_vga, scan_fifo_not_empty;
    logic [63:0]    scan_fifo_rdata;
    logic [127:0]   spr_line_data;

    assign vbe_ioctl     = ROM_IOCTL_IDLE;
    assign unpack_done_o = et6k_bios_ready || et6k_fast_cfg.lfb_en;

    logic a0000_wc_sw_q;

    et6000_top u_et6000 (
        .clk_cpu             (clk_cpu),
        .pci_ce              (pci_ce),
        .clk_vram            (clk_vram),
        .clk_vga             (clk_vga),
        .rst                 (rst),
        .por_rst             (rst),
        .cfg_vga_a0000_wc    (cfg_vga_a0000_wc || a0000_wc_sw_q),
        .vbe_ioctl           (vbe_ioctl),
        .vbe_wait            (vbe_wait),
        .bios_ready          (et6k_bios_ready),
        .et6k_fast_cfg       (et6k_fast_cfg),
        .vram_fast_req       (vram_fast_req),
        .vram_fast_rsp       (vram_fast_rsp),
        .pci_m2t             (pci_m2t_q),
        .pci_t2m             (pci_t2m),
        .inta_n              (inta_n),
        .isa_req             (isa_req_q),
        .isa_rsp             (isa_rsp),
        .mdram_init_done     (mdram_init_done_q),
        .host_mem_valid      (host_mem_valid),
        .host_mem_we         (host_mem_we),
        .host_mem_bypass_wc  (host_mem_bypass_wc),
        .host_mem_qw_addr    (host_mem_qw_addr),
        .host_mem_wdata      (host_mem_wdata),
        .host_mem_be         (host_mem_be),
        .host_mem_ready      (host_mem_ready),
        .host_mem_rvalid     (host_mem_rvalid),
        .host_mem_rdata      (host_mem_rdata),
        .wc_flush_req        (wc_flush_req),
        .wc_busy             (wc_busy),
        .acl_mem_valid       (acl_mem_valid),
        .acl_mem_we          (acl_mem_we),
        .acl_mem_qw_addr     (acl_mem_qw_addr),
        .acl_mem_wdata       (acl_mem_wdata),
        .acl_mem_be          (acl_mem_be),
        .acl_mem_ready       (acl_mem_ready),
        .acl_mem_rvalid      (acl_mem_rvalid),
        .acl_mem_rdata       (acl_mem_rdata),
        .scan_req_valid      (scan_req_valid),
        .scan_req_is_spr     (scan_req_is_spr),
        .scan_req_qw_addr    (scan_req_qw_addr),
        .scan_req_len_qw     (scan_req_len_qw),
        .scan_req_ready      (scan_req_ready),
        .scan_fifo_rst_vram  (scan_fifo_rst_vram),
        .scan_fifo_used_vram (scan_fifo_used_vram),
        .scan_fifo_rd_en     (scan_fifo_rd_en),
        .scan_fifo_rst_vga   (scan_fifo_rst_vga),
        .scan_fifo_rdata     (scan_fifo_rdata),
        .scan_fifo_not_empty (scan_fifo_not_empty),
        .spr_line_data       (spr_line_data),
        .ce_pixel            (ce_pixel),
        .vga_r               (vga_r),
        .vga_g               (vga_g),
        .vga_b               (vga_b),
        .vga_hs              (vga_hs),
        .vga_vs              (vga_vs),
        .vga_de              (vga_de)
    );

    // -------------------------------------------------------------------------
    // Behavioral 430TX + PIIX4 Host Bridge (64-bit RAM/ROM + 1.0-cyc/beat
    // vram_fast_req + PCI Type-1 0xCF8/0xCFC + PCI MEM/IO + ISA Fallback)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        HB_IDLE     = 3'd0,
        HB_RAM_RD   = 3'd1,
        HB_FAST_RD  = 3'd2,
        HB_INT_IO   = 3'd3,
        HB_PCI_WAIT = 3'd4,
        HB_ISA_WAIT = 3'd5,
        HB_BUS_DONE = 3'd6
    } hb_st_e;

    hb_st_e      hb_st_q;
    logic [31:0] cfg_addr_q;
    logic [1:0]  pam_c0000_q;      // [0]=RE Shadow RAM, [1]=WE Shadow RAM
    logic        force_isa_mode_q; // 1 = route legacy VGA I/O & mem via isa_req
    logic        milestone_valid_q;
    logic [7:0]  milestone_id_q;
    logic [7:0]  post_code_q;
    logic        refresh_tog_q;
    logic [7:0]  pit_cnt_q;
    logic [31:0] fast_wr_beats_q, fast_rd_beats_q;

    logic        req_is_io_q, req_we_q, req_burst4_q, req_ken_n_q;
    logic [31:0] req_addr_q;
    logic [1:0]  req_beat_q;
    logic [31:0] int_io_rdata_q;

    // 2-dword split sequencer for 64-bit uncached PCI/ISA or cross-dword I/O
    logic        bus_has_dw1_q, bus_in_dw1_q, bus_isa_fb_q;
    pci_space_e  bus_space_q;
    logic [31:0] bus_dw0_addr_q,  bus_dw1_addr_q;
    logic [31:0] bus_dw0_wdata_q, bus_dw1_wdata_q;
    logic [3:0]  bus_dw0_be_q,    bus_dw1_be_q;
    logic [31:0] bus_rd_lo_q,     bus_rd_hi_q;
    logic [1:0]  pci_to_q;

    assign milestone_valid = milestone_valid_q;
    assign milestone_id    = milestone_id_q;
    assign post_code       = post_code_q;
    assign fast_wr_beats   = fast_wr_beats_q;
    assign fast_rd_beats   = fast_rd_beats_q;

    function automatic logic is_sys_rom_addr(input logic [31:0] a);
        return (a[31:16] == 16'hFFFF) || (a[31:16] == 16'h000F);
    endfunction

    function automatic logic is_c0000_win(input logic [31:0] a);
        return (a[31:15] == 17'h0_0018); // 0x000C_0000..0x000C_7FFF
    endfunction

    function automatic logic is_vga_legacy_mem(input logic [31:0] a);
        return (a[31:17] == 15'h0005);   // 0x000A_0000..0x000B_FFFF
    endfunction

    function automatic logic is_sys_ram_hit(input logic [31:0] a, input logic we, input logic [1:0] pam);
        if (is_sys_rom_addr(a))   return 1'b0;
        if (is_vga_legacy_mem(a)) return 1'b0;
        if (is_c0000_win(a))      return we ? pam[1] : pam[0];
        return (a < 32'h0040_0000);
    endfunction

    function automatic logic [63:0] read_sys_qw(input logic [31:0] a);
        if (is_sys_rom_addr(a)) return sys_rom[a[15:3]];
        if (a < 32'h0040_0000)  return sys_ram[a[21:3]];
        return 64'hFFFF_FFFF_FFFF_FFFF;
    endfunction

    wire cpu_mem_valid  = cpu_req.valid && !cpu_req.is_io && !cpu_req.is_special;
    wire fast_lfb_hit_c = cpu_mem_valid && !cpu_req.burst4 &&
                          et6k_bar0_lfb_hit(et6k_fast_cfg, cpu_req.addr);
    wire fast_a0_hit_c  = cpu_mem_valid && !cpu_req.burst4 && !fast_lfb_hit_c &&
                          et6k_a0000_fast_hit(et6k_fast_cfg, cpu_req.addr, 1'b0);
    wire fast_hit_c     = fast_lfb_hit_c || fast_a0_hit_c;

    always_comb begin
        logic [1:0]  cur_qw;
        logic [63:0] raw64;
        cur_qw        = 2'd0;
        raw64         = 64'd0;
        vram_fast_req = VRAM_FAST_REQ_IDLE;
        cpu_rsp       = host_rsp_idle();

        if ((hb_st_q == HB_IDLE) && !milestone_valid_q) begin
            if (fast_hit_c) begin
                vram_fast_req.valid   = 1'b1;
                vram_fast_req.we      = cpu_req.we;
                vram_fast_req.qw_addr = fast_lfb_hit_c
                                        ? cpu_req.addr[21:3]
                                        : {(cpu_req.we ? et6k_fast_cfg.wr_bank : et6k_fast_cfg.rd_bank),
                                           cpu_req.addr[15:3]};
                vram_fast_req.wdata   = cpu_req.wdata;
                vram_fast_req.be      = cpu_req.be;
                cpu_rsp.ready         = vram_fast_rsp.ready;
            end else begin
                cpu_rsp.ready = 1'b1;
            end
        end else if (hb_st_q == HB_RAM_RD) begin
            cur_qw         = req_burst4_q ? (req_addr_q[4:3] ^ req_beat_q) : req_addr_q[4:3];
            cpu_rsp.rvalid = 1'b1;
            cpu_rsp.ken_n  = req_ken_n_q;
            cpu_rsp.rdata  = read_sys_qw({req_addr_q[31:5], cur_qw, 3'b000});
        end else if (hb_st_q == HB_FAST_RD) begin
            cpu_rsp.rvalid = vram_fast_rsp.rvalid;
            cpu_rsp.ken_n  = 1'b1;
            cpu_rsp.rdata  = vram_fast_rsp.rdata;
        end else if (hb_st_q == HB_INT_IO) begin
            cpu_rsp.rvalid = 1'b1;
            cpu_rsp.ken_n  = 1'b1;
            cpu_rsp.rdata  = {32'd0, int_io_rdata_q};
        end else if (hb_st_q == HB_BUS_DONE) begin
            raw64          = {bus_rd_hi_q, bus_rd_lo_q};
            cpu_rsp.rvalid = 1'b1;
            cpu_rsp.ken_n  = 1'b1;
            if (req_is_io_q) begin
                cpu_rsp.rdata = {32'd0, raw64[{1'b0, req_addr_q[1:0], 3'b000} +: 32]};
            end else begin
                cpu_rsp.rdata = raw64;
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        test_pass_pulse <= 1'b0;
        test_fail_pulse <= 1'b0;
        pit_cnt_q       <= pit_cnt_q - 8'd1;

        if (rst) begin
            hb_st_q           <= HB_IDLE;
            cfg_addr_q        <= 32'd0;
            pam_c0000_q       <= 2'b00;
            a0000_wc_sw_q     <= 1'b0;
            force_isa_mode_q  <= 1'b0;
            milestone_valid_q <= 1'b0;
            milestone_id_q    <= 8'h00;
            post_code_q       <= 8'h00;
            refresh_tog_q     <= 1'b0;
            pit_cnt_q         <= 8'hFF;
            fast_wr_beats_q   <= 32'd0;
            fast_rd_beats_q   <= 32'd0;
            test_pass_id      <= 16'd0;
            test_fail_code    <= 32'd0;
            pci_m2t_q         <= PCI_M2T_IDLE;
            isa_req_q         <= ISA_REQ_IDLE;
            req_is_io_q       <= 1'b0;
            req_we_q          <= 1'b0;
            req_burst4_q      <= 1'b0;
            req_ken_n_q       <= 1'b1;
            req_addr_q        <= 32'd0;
            req_beat_q        <= 2'd0;
            int_io_rdata_q    <= 32'd0;
            bus_has_dw1_q     <= 1'b0;
            bus_in_dw1_q      <= 1'b0;
            bus_isa_fb_q      <= 1'b0;
            bus_space_q       <= PCI_MEM;
            bus_dw0_addr_q    <= 32'd0;
            bus_dw1_addr_q    <= 32'd0;
            bus_dw0_wdata_q   <= 32'd0;
            bus_dw1_wdata_q   <= 32'd0;
            bus_dw0_be_q      <= 4'h0;
            bus_dw1_be_q      <= 4'h0;
            bus_rd_lo_q       <= 32'd0;
            bus_rd_hi_q       <= 32'd0;
            pci_to_q          <= 2'd0;
        end else begin
            if (frame_ack) milestone_valid_q <= 1'b0;

            case (hb_st_q)
                HB_IDLE: begin
                    if (!milestone_valid_q && cpu_req.valid && cpu_rsp.ready) begin
                        req_is_io_q  <= cpu_req.is_io;
                        req_we_q     <= cpu_req.we;
                        req_burst4_q <= cpu_req.burst4;
                        req_addr_q   <= cpu_req.addr;
                        req_beat_q   <= 2'd0;

                        if (cpu_req.is_special) begin
                            if (cpu_req.special_cyc == HOST_SPEC_SHUTDOWN) begin
                                test_fail_pulse <= 1'b1;
                                test_fail_code  <= 32'hDEAD_FA17;
                            end
                        end else if (fast_hit_c) begin
                            if (cpu_req.we) begin
                                fast_wr_beats_q <= fast_wr_beats_q + 32'd1;
                            end else begin
                                fast_rd_beats_q <= fast_rd_beats_q + 32'd1;
                                hb_st_q         <= HB_FAST_RD;
                            end
                        end else if (cpu_req.is_io) begin
                            logic [15:0] p;
                            logic [31:0] wv;
                            p  = cpu_req.addr[15:0];
                            wv = cpu_req.wdata[31:0];

                            if ((p >= 16'h0CF8) && (p <= 16'h0CFB)) begin
                                logic [7:0]  sh_be;
                                logic [63:0] sh_wd;
                                sh_be = {4'd0, cpu_req.be[3:0]} << p[1:0];
                                sh_wd = {32'd0, wv} << {p[1:0], 3'b000};
                                if (cpu_req.we) begin
                                    for (int b = 0; b < 4; b = b + 1) begin
                                        if (sh_be[b]) cfg_addr_q[b*8 +: 8] <= sh_wd[b*8 +: 8];
                                    end
                                end else begin
                                    int_io_rdata_q <= cfg_addr_q >> {p[1:0], 3'b000};
                                    hb_st_q        <= HB_INT_IO;
                                end
                            end else if ((p >= 16'h0CFC) && (p <= 16'h0CFF) && cfg_addr_q[31]) begin
                                logic [7:0]  sh_be;
                                logic [63:0] sh_wd;
                                sh_be = {4'd0, cpu_req.be[3:0]} << p[1:0];
                                sh_wd = {32'd0, wv} << {p[1:0], 3'b000};
                                bus_space_q     <= PCI_CFG;
                                bus_isa_fb_q    <= 1'b0;
                                bus_has_dw1_q   <= 1'b0;
                                bus_in_dw1_q    <= 1'b0;
                                bus_dw0_addr_q  <= {24'd0, cfg_addr_q[7:2], 2'b00};
                                bus_dw0_wdata_q <= sh_wd[31:0];
                                bus_dw0_be_q    <= sh_be[3:0];
                                pci_m2t_q       <= '{valid: 1'b1, space: PCI_CFG, we: cpu_req.we,
                                                     bdf: cfg_addr_q[23:8],
                                                     addr: {24'd0, cfg_addr_q[7:2], 2'b00},
                                                     wdata: sh_wd[31:0], be: sh_be[3:0],
                                                     burst_cont: 1'b0};
                                pci_to_q        <= 2'd0;
                                hb_st_q         <= HB_PCI_WAIT;
                            end else if ((p == 16'h0080) || (p == 16'h0084) ||
                                         (p == 16'h0500) || (p == 16'h0501) ||
                                         (p == 16'h0502) || (p == 16'h0503) ||
                                         (p == 16'h0504) || (p == 16'h0508) ||
                                         (p == 16'h0061) || (p == 16'h0040)) begin
                                if (cpu_req.we) begin
                                    case (p)
                                        16'h0080: post_code_q <= wv[7:0];
                                        16'h0084: begin
                                            if (wv[31:16] == 16'hCAFE) begin
                                                test_pass_pulse <= 1'b1;
                                                test_pass_id    <= wv[15:0];
                                            end else if (wv[31:16] == 16'hDEAD) begin
                                                test_fail_pulse <= 1'b1;
                                                test_fail_code  <= wv;
                                            end
                                        end
                                        16'h0500: begin
                                            milestone_id_q    <= wv[7:0];
                                            milestone_valid_q <= 1'b1;
                                        end
                                        16'h0501: pam_c0000_q      <= wv[1:0];
                                        16'h0502: a0000_wc_sw_q    <= wv[0];
                                        16'h0503: force_isa_mode_q <= wv[0];
                                        16'h0504: fast_wr_beats_q  <= 32'd0;
                                        16'h0508: fast_rd_beats_q  <= 32'd0;
                                        default: ;
                                    endcase
                                end else begin
                                    case (p)
                                        16'h0061: begin
                                            refresh_tog_q  <= ~refresh_tog_q;
                                            int_io_rdata_q <= {24'd0, 3'b000, refresh_tog_q, 4'b0000};
                                        end
                                        16'h0040: int_io_rdata_q <= {24'd0, pit_cnt_q};
                                        16'h0501: int_io_rdata_q <= {30'd0, pam_c0000_q};
                                        16'h0504: int_io_rdata_q <= fast_wr_beats_q;
                                        16'h0508: int_io_rdata_q <= fast_rd_beats_q;
                                        default:  int_io_rdata_q <= 32'hFFFF_FFFF;
                                    endcase
                                    hb_st_q <= HB_INT_IO;
                                end
                            end else begin
                                // External PCI_IO (with optional cross-dword split & ISA fallback)
                                logic [7:0]  sh_be;
                                logic [63:0] sh_wd;
                                sh_be = {4'd0, cpu_req.be[3:0]} << p[1:0];
                                sh_wd = {32'd0, wv} << {p[1:0], 3'b000};
                                bus_space_q     <= PCI_IO;
                                bus_isa_fb_q    <= 1'b1;
                                bus_has_dw1_q   <= (|sh_be[7:4]);
                                bus_in_dw1_q    <= 1'b0;
                                bus_dw0_addr_q  <= {16'd0, p[15:2], 2'b00};
                                bus_dw1_addr_q  <= {16'd0, p[15:2] + 14'd1, 2'b00};
                                bus_dw0_wdata_q <= sh_wd[31:0];
                                bus_dw1_wdata_q <= sh_wd[63:32];
                                bus_dw0_be_q    <= sh_be[3:0];
                                bus_dw1_be_q    <= sh_be[7:4];
                                bus_rd_lo_q     <= 32'hFFFF_FFFF;
                                bus_rd_hi_q     <= 32'hFFFF_FFFF;
                                if (force_isa_mode_q) begin
                                    isa_req_q <= '{ior: !cpu_req.we, iow: cpu_req.we,
                                                   memr: 1'b0, memw: 1'b0, aen: 1'b0,
                                                   dack: 8'h00, tc: 1'b0,
                                                   addr: {8'd0, p[15:2], 2'b00},
                                                   wdata: sh_wd[31:0], be: sh_be[3:0]};
                                    hb_st_q   <= HB_ISA_WAIT;
                                end else begin
                                    pci_m2t_q <= '{valid: 1'b1, space: PCI_IO, we: cpu_req.we,
                                                   bdf: 16'd0, addr: {16'd0, p[15:2], 2'b00},
                                                   wdata: sh_wd[31:0], be: sh_be[3:0],
                                                   burst_cont: 1'b0};
                                    pci_to_q  <= 2'd0;
                                    hb_st_q   <= HB_PCI_WAIT;
                                end
                            end
                        end else begin
                            // Memory space: System RAM / System BIOS ROM / PCI + ISA MMIO & Option ROM
                            if (is_sys_rom_addr(cpu_req.addr)) begin
                                if (!cpu_req.we) begin
                                    req_ken_n_q <= 1'b0;
                                    hb_st_q     <= HB_RAM_RD;
                                end
                            end else if (is_sys_ram_hit(cpu_req.addr, cpu_req.we, pam_c0000_q)) begin
                                if (cpu_req.we) begin
                                    for (int b = 0; b < 8; b = b + 1) begin
                                        if (cpu_req.be[b]) begin
                                            sys_ram[cpu_req.addr[21:3]][b*8 +: 8] <= cpu_req.wdata[b*8 +: 8];
                                        end
                                    end
                                end else begin
                                    req_ken_n_q <= is_c0000_win(cpu_req.addr); // Uncached while shadowing 0xC0000
                                    hb_st_q     <= HB_RAM_RD;
                                end
                            end else begin
                                // Route 64-bit uncached memory transaction as 1 or 2 32-bit PCI_MEM / ISA beats
                                logic        has_lo, has_hi, start_hi;
                                logic [31:0] qbase, a0;
                                logic [31:0] w0;
                                logic [3:0]  b0;
                                qbase    = {cpu_req.addr[31:3], 3'b000};
                                has_lo   = (|cpu_req.be[3:0]);
                                has_hi   = (|cpu_req.be[7:4]);
                                start_hi = !has_lo && has_hi;
                                a0       = start_hi ? (qbase + 32'd4) : qbase;
                                w0       = start_hi ? cpu_req.wdata[63:32] : cpu_req.wdata[31:0];
                                b0       = start_hi ? cpu_req.be[7:4]      : cpu_req.be[3:0];

                                bus_space_q     <= PCI_MEM;
                                bus_isa_fb_q    <= (qbase < 32'h0100_0000);
                                bus_has_dw1_q   <= has_lo && has_hi;
                                bus_in_dw1_q    <= start_hi;
                                bus_dw0_addr_q  <= a0;
                                bus_dw1_addr_q  <= qbase + 32'd4;
                                bus_dw0_wdata_q <= w0;
                                bus_dw1_wdata_q <= cpu_req.wdata[63:32];
                                bus_dw0_be_q    <= b0;
                                bus_dw1_be_q    <= cpu_req.be[7:4];
                                bus_rd_lo_q     <= 32'hFFFF_FFFF;
                                bus_rd_hi_q     <= 32'hFFFF_FFFF;

                                if (force_isa_mode_q && (qbase < 32'h0100_0000)) begin
                                    isa_req_q <= '{ior: 1'b0, iow: 1'b0,
                                                   memr: !cpu_req.we, memw: cpu_req.we, aen: 1'b0,
                                                   dack: 8'h00, tc: 1'b0,
                                                   addr: a0[23:0], wdata: w0, be: b0};
                                    hb_st_q   <= HB_ISA_WAIT;
                                end else begin
                                    pci_m2t_q <= '{valid: 1'b1, space: PCI_MEM, we: cpu_req.we,
                                                   bdf: 16'd0, addr: a0, wdata: w0, be: b0,
                                                   burst_cont: 1'b0};
                                    pci_to_q  <= 2'd0;
                                    hb_st_q   <= HB_PCI_WAIT;
                                end
                            end
                        end
                    end
                end

                HB_RAM_RD: begin
                    if (!req_burst4_q || (req_beat_q == 2'd3)) begin
                        hb_st_q <= HB_IDLE;
                    end else begin
                        req_beat_q <= req_beat_q + 2'd1;
                    end
                end

                HB_FAST_RD: begin
                    if (vram_fast_rsp.rvalid) hb_st_q <= HB_IDLE;
                end

                HB_INT_IO: begin
                    hb_st_q <= HB_IDLE;
                end

                HB_PCI_WAIT: begin
                    if (pci_ce) begin
                        if (pci_t2m.devsel && pci_t2m.ready) begin
                            if (bus_in_dw1_q) bus_rd_hi_q <= pci_t2m.rdata;
                            else              bus_rd_lo_q <= pci_t2m.rdata;

                            if (bus_has_dw1_q && !bus_in_dw1_q) begin
                                bus_in_dw1_q <= 1'b1;
                                pci_m2t_q    <= '{valid: 1'b1, space: bus_space_q, we: req_we_q,
                                                  bdf: cfg_addr_q[23:8], addr: bus_dw1_addr_q,
                                                  wdata: bus_dw1_wdata_q, be: bus_dw1_be_q,
                                                  burst_cont: 1'b0};
                                pci_to_q     <= 2'd0;
                            end else begin
                                pci_m2t_q <= PCI_M2T_IDLE;
                                hb_st_q   <= req_we_q ? HB_IDLE : HB_BUS_DONE;
                            end
                        end else if (!pci_t2m.devsel) begin
                            if (pci_to_q >= 2'd2) begin
                                pci_m2t_q <= PCI_M2T_IDLE;
                                if (bus_isa_fb_q) begin
                                    logic [31:0] cur_a, cur_w;
                                    logic [3:0]  cur_b;
                                    cur_a = bus_in_dw1_q ? bus_dw1_addr_q  : bus_dw0_addr_q;
                                    cur_w = bus_in_dw1_q ? bus_dw1_wdata_q : bus_dw0_wdata_q;
                                    cur_b = bus_in_dw1_q ? bus_dw1_be_q    : bus_dw0_be_q;
                                    isa_req_q <= '{ior: req_is_io_q && !req_we_q,
                                                   iow: req_is_io_q &&  req_we_q,
                                                   memr: !req_is_io_q && !req_we_q,
                                                   memw: !req_is_io_q &&  req_we_q,
                                                   aen: 1'b0, dack: 8'h00, tc: 1'b0,
                                                   addr: cur_a[23:0], wdata: cur_w, be: cur_b};
                                    hb_st_q <= HB_ISA_WAIT;
                                end else begin
                                    hb_st_q <= req_we_q ? HB_IDLE : HB_BUS_DONE;
                                end
                            end else begin
                                pci_to_q <= pci_to_q + 2'd1;
                            end
                        end
                    end
                end

                HB_ISA_WAIT: begin
                    if (pci_ce && isa_rsp.iochrdy) begin
                        logic [31:0] rdat;
                        rdat = isa_rsp.claim ? isa_rsp.rdata : 32'hFFFF_FFFF;
                        if (bus_in_dw1_q) bus_rd_hi_q <= rdat;
                        else              bus_rd_lo_q <= rdat;

                        if (bus_has_dw1_q && !bus_in_dw1_q) begin
                            bus_in_dw1_q <= 1'b1;
                            isa_req_q    <= '{ior: req_is_io_q && !req_we_q,
                                              iow: req_is_io_q &&  req_we_q,
                                              memr: !req_is_io_q && !req_we_q,
                                              memw: !req_is_io_q &&  req_we_q,
                                              aen: 1'b0, dack: 8'h00, tc: 1'b0,
                                              addr: bus_dw1_addr_q[23:0],
                                              wdata: bus_dw1_wdata_q, be: bus_dw1_be_q};
                        end else begin
                            isa_req_q <= ISA_REQ_IDLE;
                            hb_st_q   <= req_we_q ? HB_IDLE : HB_BUS_DONE;
                        end
                    end
                end

                default: begin // HB_BUS_DONE
                    if (!req_burst4_q || (req_beat_q == 2'd3)) begin
                        hb_st_q <= HB_IDLE;
                    end else begin
                        req_beat_q <= req_beat_q + 2'd1;
                    end
                end
            endcase
        end
    end

    // Bus-stall watchdog & 16-entry circular bus history buffer
    logic [15:0] stall_bus_cnt_q;
    logic [31:0] trc_eip_q  [0:15];
    logic [31:0] trc_addr_q [0:15];
    logic [63:0] trc_data_q [0:15];
    logic [11:0] trc_meta_q [0:15]; // {is_io, we, burst4, hb_fast, be[7:0]}
    logic [3:0]  trc_ptr_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            stall_bus_cnt_q <= 16'd0;
            trc_ptr_q       <= 4'd0;
        end else if (!milestone_valid_q && unpack_done_o) begin
            if ((hb_st_q == HB_IDLE) && cpu_req.valid && cpu_rsp.ready) begin
                trc_eip_q[trc_ptr_q]  <= dbg_eip;
                trc_addr_q[trc_ptr_q] <= cpu_req.addr;
                trc_data_q[trc_ptr_q] <= cpu_req.wdata;
                trc_meta_q[trc_ptr_q] <= {cpu_req.is_io, cpu_req.we, cpu_req.burst4, fast_hit_c, cpu_req.be};
                trc_ptr_q             <= trc_ptr_q + 4'd1;
            end else if ((hb_st_q == HB_BUS_DONE) && !req_we_q) begin
                trc_data_q[trc_ptr_q - 4'd1] <= cpu_rsp.rdata;
            end

            if ((hb_st_q != HB_IDLE) || (cpu_req.valid && !cpu_rsp.ready)) begin
                stall_bus_cnt_q <= stall_bus_cnt_q + 16'd1;
            end else begin
                stall_bus_cnt_q <= 16'd0;
            end

            if (stall_bus_cnt_q == 16'd5000) begin
                $display("[STALL] bus_cnt=%0d EIP=%08x hb_st=%0d", stall_bus_cnt_q, dbg_eip, hb_st_q);
                $display("  cpu_req: v=%b io=%b we=%b b4=%b a=%08x be=%02x rdy=%b rv=%b",
                         cpu_req.valid, cpu_req.is_io, cpu_req.we, cpu_req.burst4,
                         cpu_req.addr, cpu_req.be, cpu_rsp.ready, cpu_rsp.rvalid);
                $display("  pci_m2t: v=%b sp=%0d we=%b a=%08x be=%x | pci_t2m: dev=%b rdy=%b rd=%08x",
                         pci_m2t_q.valid, pci_m2t_q.space, pci_m2t_q.we, pci_m2t_q.addr, pci_m2t_q.be,
                         pci_t2m.devsel, pci_t2m.ready, pci_t2m.rdata);
                $display("  et6k: bus_st=%0d tgt=%0d vmk=%0d bs_st=%0d vm_st=%0d wc_busy=%b acl_busy=%b rd_own=%0d",
                         u_et6000.bus_st_q, u_et6000.bus_tgt_q, u_et6000.bus_vm_kind_q,
                         u_et6000.bs_st_q, u_et6000.u_vga_dac.vm_st_q,
                         wc_busy, u_et6000.acl_busy, u_et6000.rd_owner_q);
                for (int k = 0; k < 16; k = k + 1) begin
                    logic [3:0] idx;
                    idx = trc_ptr_q + k[3:0];
                    $display("  trc[%02d] eip=%08x io=%b we=%b b4=%b fast=%b be=%02x addr=%08x data=%016x",
                             k, trc_eip_q[idx], trc_meta_q[idx][11], trc_meta_q[idx][10],
                             trc_meta_q[idx][9], trc_meta_q[idx][8], trc_meta_q[idx][7:0],
                             trc_addr_q[idx], trc_data_q[idx]);
                end
                $finish;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral et6000_mdram_ctrl:
    //   - 4-entry posted WC buffer (held up to 32 idle cycles to exercise wc_flush_req!)
    //   - 1.0 cyc/beat host_mem_ready & acl_mem_ready
    //   - Dual-clock 256 x 64 scanout FIFO + 128-bit spr_line_data buffer
    // -------------------------------------------------------------------------
    logic [4:0]  init_cnt_q;
    logic [3:0]  wc_valid_q;
    logic [18:0] wc_addr_q [0:3];
    logic [63:0] wc_data_q [0:3];
    logic [7:0]  wc_be_q   [0:3];
    logic [1:0]  wc_rr_q;
    logic [5:0]  wc_age_q;
    logic        wc_flushing_q;

    assign host_mem_ready = 1'b1;
    assign acl_mem_ready  = 1'b1;
    assign wc_busy        = (|wc_valid_q);

    always_ff @(posedge clk_cpu) begin
        host_mem_rvalid <= 1'b0;
        acl_mem_rvalid  <= 1'b0;

        if (rst) begin
            mdram_init_done_q <= 1'b0;
            init_cnt_q        <= 5'd0;
            wc_valid_q        <= 4'b0000;
            wc_rr_q           <= 2'd0;
            wc_age_q          <= 6'd0;
            wc_flushing_q     <= 1'b0;
            host_mem_rdata    <= 64'd0;
            acl_mem_rdata     <= 64'd0;
        end else begin
            if (!mdram_init_done_q) begin
                if (init_cnt_q == 5'd16) mdram_init_done_q <= 1'b1;
                else init_cnt_q <= init_cnt_q + 5'd1;
            end

            if (wc_flush_req && (|wc_valid_q)) begin
                wc_flushing_q <= 1'b1;
            end else if (!(|wc_valid_q)) begin
                wc_flushing_q <= 1'b0;
            end

            // Host memory port (Option ROM + MDRAM + 4-entry WC coalescer)
            if (host_mem_valid) begin
                wc_age_q <= 6'd0;
                if (host_mem_we) begin
                    if (host_mem_qw_addr[22]) begin
                        for (int b = 0; b < 8; b = b + 1) begin
                            if (host_mem_be[b]) begin
                                optrom_mem[host_mem_qw_addr[15:3]][b*8 +: 8] <= host_mem_wdata[b*8 +: 8];
                            end
                        end
                    end else if (host_mem_bypass_wc) begin
                        for (int s = 0; s < 4; s = s + 1) begin
                            if (wc_valid_q[s] && (wc_addr_q[s] == host_mem_qw_addr[21:3])) begin
                                for (int b = 0; b < 8; b = b + 1) begin
                                    if (wc_be_q[s][b] && !host_mem_be[b]) begin
                                        mdram_mem[host_mem_qw_addr[21:3]][b*8 +: 8] <= wc_data_q[s][b*8 +: 8];
                                    end
                                end
                                wc_valid_q[s] <= 1'b0;
                            end
                        end
                        for (int b = 0; b < 8; b = b + 1) begin
                            if (host_mem_be[b]) begin
                                mdram_mem[host_mem_qw_addr[21:3]][b*8 +: 8] <= host_mem_wdata[b*8 +: 8];
                            end
                        end
                    end else begin
                        // WC write-combining check: hit existing entry, fill free entry, or evictwc_rr_q
                        logic       hit_wc, found_free;
                        logic [1:0] hit_idx, free_idx;
                        hit_wc     = 1'b0;
                        found_free = 1'b0;
                        hit_idx    = 2'd0;
                        free_idx   = 2'd0;
                        for (int s = 0; s < 4; s = s + 1) begin
                            if (wc_valid_q[s] && (wc_addr_q[s] == host_mem_qw_addr[21:3])) begin
                                hit_wc  = 1'b1;
                                hit_idx = s[1:0];
                            end else if (!wc_valid_q[s] && !found_free) begin
                                found_free = 1'b1;
                                free_idx   = s[1:0];
                            end
                        end

                        if (hit_wc) begin
                            for (int b = 0; b < 8; b = b + 1) begin
                                if (host_mem_be[b]) begin
                                    wc_data_q[hit_idx][b*8 +: 8] <= host_mem_wdata[b*8 +: 8];
                                    wc_be_q[hit_idx][b]          <= 1'b1;
                                end
                            end
                        end else if (found_free) begin
                            wc_valid_q[free_idx] <= 1'b1;
                            wc_addr_q[free_idx]  <= host_mem_qw_addr[21:3];
                            wc_data_q[free_idx]  <= host_mem_wdata;
                            wc_be_q[free_idx]    <= host_mem_be;
                        end else begin
                            // Evict wc_rr_q to mdram_mem in 1 cycle while allocating new beat!
                            for (int b = 0; b < 8; b = b + 1) begin
                                if (wc_be_q[wc_rr_q][b]) begin
                                    mdram_mem[wc_addr_q[wc_rr_q]][b*8 +: 8] <= wc_data_q[wc_rr_q][b*8 +: 8];
                                end
                            end
                            wc_valid_q[wc_rr_q] <= 1'b1;
                            wc_addr_q[wc_rr_q]  <= host_mem_qw_addr[21:3];
                            wc_data_q[wc_rr_q]  <= host_mem_wdata;
                            wc_be_q[wc_rr_q]    <= host_mem_be;
                            wc_rr_q             <= wc_rr_q + 2'd1;
                        end
                    end
                end else begin
                    // Host read with full WC forwarding
                    logic [63:0] rd_v;
                    if (host_mem_qw_addr[22]) begin
                        rd_v = optrom_mem[host_mem_qw_addr[15:3]];
                    end else begin
                        rd_v = mdram_mem[host_mem_qw_addr[21:3]];
                        for (int s = 0; s < 4; s = s + 1) begin
                            if (wc_valid_q[s] && (wc_addr_q[s] == host_mem_qw_addr[21:3])) begin
                                for (int b = 0; b < 8; b = b + 1) begin
                                    if (wc_be_q[s][b]) rd_v[b*8 +: 8] = wc_data_q[s][b*8 +: 8];
                                end
                            end
                        end
                    end
                    host_mem_rvalid <= 1'b1;
                    host_mem_rdata  <= rd_v;
                end
            end else if ((|wc_valid_q) && (wc_flushing_q || wc_flush_req || (wc_age_q >= 6'd32))) begin
                // Drain one WC slot per cycle
                logic       drained;
                drained = 1'b0;
                for (int s = 0; s < 4; s = s + 1) begin
                    if (!drained && wc_valid_q[s]) begin
                        for (int b = 0; b < 8; b = b + 1) begin
                            if (wc_be_q[s][b]) begin
                                mdram_mem[wc_addr_q[s]][b*8 +: 8] <= wc_data_q[s][b*8 +: 8];
                            end
                        end
                        wc_valid_q[s] <= 1'b0;
                        drained       = 1'b1;
                    end
                end
            end else if (|wc_valid_q) begin
                wc_age_q <= wc_age_q + 6'd1;
            end

            // ACL 2D Accelerator memory port
            if (acl_mem_valid) begin
                if (acl_mem_we) begin
                    for (int b = 0; b < 8; b = b + 1) begin
                        if (acl_mem_be[b]) begin
                            mdram_mem[acl_mem_qw_addr][b*8 +: 8] <= acl_mem_wdata[b*8 +: 8];
                        end
                    end
                end else begin
                    acl_mem_rvalid <= 1'b1;
                    acl_mem_rdata  <= mdram_mem[acl_mem_qw_addr];
                end
            end
        end
    end

    // Scanout Burst Engine (clk_vram) & 256 x 64 Dual-Clock FIFO -> clk_vga
    logic [63:0]  sfifo_mem [0:255];
    logic [8:0]   sfifo_wptr_q, sfifo_rptr_q;
    logic [8:0]   sfifo_rptr_vram_m1, sfifo_rptr_vram_m2;
    logic [8:0]   sfifo_wptr_vga_m1,  sfifo_wptr_vga_m2;
    logic         sburst_is_spr_q;
    logic [18:0]  sburst_addr_q;
    logic [3:0]   sburst_rem_q;
    logic [63:0]  spr_lo64_q;

    assign scan_fifo_used_vram = sfifo_wptr_q - sfifo_rptr_vram_m2;
    assign scan_req_ready      = (sburst_rem_q == 4'd0) && !scan_fifo_rst_vram;

    always_ff @(posedge clk_vram) begin
        if (rst || scan_fifo_rst_vram) begin
            sfifo_wptr_q       <= 9'd0;
            sfifo_rptr_vram_m1 <= 9'd0;
            sfifo_rptr_vram_m2 <= 9'd0;
            sburst_rem_q       <= 4'd0;
            sburst_is_spr_q    <= 1'b0;
            sburst_addr_q      <= 19'd0;
        end else begin
            sfifo_rptr_vram_m1 <= sfifo_rptr_q;
            sfifo_rptr_vram_m2 <= sfifo_rptr_vram_m1;

            if (sburst_rem_q != 4'd0) begin
                if (sburst_is_spr_q) begin
                    if (sburst_rem_q == 4'd2) begin
                        spr_lo64_q <= mdram_mem[sburst_addr_q];
                    end else begin
                        spr_line_data <= {mdram_mem[sburst_addr_q], spr_lo64_q};
                    end
                end else begin
                    sfifo_mem[sfifo_wptr_q[7:0]] <= mdram_mem[sburst_addr_q];
                    sfifo_wptr_q                 <= sfifo_wptr_q + 9'd1;
                end
                sburst_addr_q <= sburst_addr_q + 19'd1;
                sburst_rem_q  <= sburst_rem_q - 4'd1;
            end else if (scan_req_valid && scan_req_ready) begin
                sburst_is_spr_q <= scan_req_is_spr;
                sburst_addr_q   <= scan_req_qw_addr;
                sburst_rem_q    <= scan_req_is_spr ? 4'd2 : scan_req_len_qw;
            end
        end
    end

    assign scan_fifo_not_empty = (sfifo_rptr_q != sfifo_wptr_vga_m2);

    always_ff @(posedge clk_vga) begin
        if (rst || scan_fifo_rst_vga) begin
            sfifo_rptr_q      <= 9'd0;
            sfifo_wptr_vga_m1 <= 9'd0;
            sfifo_wptr_vga_m2 <= 9'd0;
            scan_fifo_rdata   <= 64'd0;
        end else begin
            sfifo_wptr_vga_m1 <= sfifo_wptr_q;
            sfifo_wptr_vga_m2 <= sfifo_wptr_vga_m1;
            if (scan_fifo_rd_en && scan_fifo_not_empty) begin
                scan_fifo_rdata <= sfifo_mem[sfifo_rptr_q[7:0]];
                sfifo_rptr_q    <= sfifo_rptr_q + 9'd1;
            end
        end
    end

endmodule
