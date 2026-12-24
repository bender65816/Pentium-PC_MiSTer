// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P1D: Winbond W83977TF Super I/O (FDC 82077AA, LPT1 IEEE-1284 + Covox/DSS,
// Dual 16550A UARTs, 8042 PS/2 KBC + ImPS/2 Wheel Mouse), Intelligent MPU-401
// (+ AWE32 MFBEN loopback), Dual Gameport (0x201), and LM78 stub (0x295/0x296).
// Reference: Winbond W83977TF Super I/O Datasheet.

module superio_w83977tf
    import isa_pkg::*;
(
    input  logic               clk_cpu,
    input  logic               pci_ce,
    input  logic [1:0]         cfg_cpu_freq,
    input  logic               rst,
    input  logic               por_rst,
    input  isa_req_t           isa_req,
    output isa_rsp_t           isa_rsp,
    input  blk_hps_i_t [1:0]   fdd_blk_i,    // [0]=Floppy A:, [1]=Floppy B:
    output blk_hps_o_t [1:0]   fdd_blk_o,
    input  logic               awe_mfben,
    input  logic               mpu_io_en,
    input  logic [10:0]        mpu_io_base,
    input  logic [10:0]        ps2_key,
    input  logic [24:0]        ps2_mouse,
    input  logic [15:0]        ps2_mouse_ext,
    input  logic [31:0]        uart_speed,
    input  logic               uart_rxd,
    output logic               uart_txd,
    input  logic               uart_cts,
    input  logic               uart_dsr,
    output logic               uart_rts,
    output logic               uart_dtr,
    output logic               midi_txd,
    input  logic [31:0]        joy0,
    input  logic [31:0]        joy1,
    input  logic [15:0]        joy_a0,
    input  logic [15:0]        joy_a1,
    output logic signed [15:0] aux_pcm_l,
    output logic signed [15:0] aux_pcm_r,
    input  logic               a20_state_i,
    output logic               kbc_a20_gate,
    output logic               kbc_a20_we,
    output logic               kbc_rc_pulse
);

    // -------------------------------------------------------------------------
    // Winbond W83977TF PnP Configuration Registers (0x3F0 Index / 0x3F1 Data)
    // -------------------------------------------------------------------------
    localparam logic [7:0] W83977TF_DEV_ID  = 8'h97; // CR20
    localparam logic [7:0] W83977TF_DEV_REV = 8'h73; // CR21

    logic       cfg_unlocked_q;
    logic       cfg_key_half_q;
    logic [7:0] cfg_idx_q;
    logic [3:0] cfg_ldn_q;      // CR07 (LDN 0..15)

    // LDN 0: 82077AA FDC (default 0x3F0, IRQ6, DMA2)
    logic        ldn0_en_q;
    logic [11:3] ldn0_base_q;
    logic [3:0]  ldn0_irq_q;
    logic [2:0]  ldn0_dma_q;

    // LDN 1: LPT1 IEEE-1284 (default 0x378, IRQ7, DMA3)
    logic        ldn1_en_q;
    logic [11:2] ldn1_base_q;
    logic [3:0]  ldn1_irq_q;
    logic [2:0]  ldn1_dma_q;
    logic [7:0]  ldn1_crf0_q;

    // LDN 2: COM1 16550A (default 0x3F8, IRQ4)
    logic        ldn2_en_q;
    logic [11:3] ldn2_base_q;
    logic [3:0]  ldn2_irq_q;

    // LDN 3: COM2 16550A (default 0x2F8, IRQ3)
    logic        ldn3_en_q;
    logic [11:3] ldn3_base_q;
    logic [3:0]  ldn3_irq_q;

    // LDN 5: 8042 KBC + PS/2 Mouse (default 0x60/0x64, IRQ1/IRQ12)
    logic        ldn5_en_q;
    logic [11:0] ldn5_base0_q;
    logic [11:0] ldn5_base1_q;
    logic [3:0]  ldn5_irq1_q;
    logic [3:0]  ldn5_irq12_q;

    logic        sio_soft_rst_q;
    wire         sub_rst = rst || sio_soft_rst_q;

    // Byte-lane extract for ISA writes.
    logic [7:0] io_wbyte;
    always_comb begin
        case (isa_req.be)
            4'b0010: io_wbyte = isa_req.wdata[15:8];
            4'b0100: io_wbyte = isa_req.wdata[23:16];
            4'b1000: io_wbyte = isa_req.wdata[31:24];
            default: io_wbyte = isa_req.wdata[7:0];
        endcase
    end

    wire        io_page0  = !isa_req.aen && (isa_req.addr[15:12] == 4'h0);
    wire [11:0] io_addr   = isa_req.addr[11:0];
    wire        io_active = !isa_req.aen && (isa_req.ior || isa_req.iow);
    wire        io_rd     = !isa_req.aen && isa_req.ior;
    wire        io_wr     = !isa_req.aen && isa_req.iow;

    wire cfg_port0_hit = io_page0 && (io_addr == 12'h3F0);
    wire cfg_port1_hit = io_page0 && (io_addr == 12'h3F1);
    wire cfg_sel       = cfg_unlocked_q && (cfg_port0_hit || cfg_port1_hit);
    wire cfg_unlock_wr = !cfg_unlocked_q && cfg_port0_hit && io_wr;

    // PnP Configuration register readback.
    logic [7:0] cfg_rdata;
    always_comb begin
        if (cfg_port0_hit) begin
            cfg_rdata = cfg_idx_q;
        end else begin
            cfg_rdata = 8'h00;
            case (cfg_idx_q)
                8'h07: cfg_rdata = {4'd0, cfg_ldn_q};
                8'h20: cfg_rdata = W83977TF_DEV_ID;
                8'h21: cfg_rdata = W83977TF_DEV_REV;
                8'h22: cfg_rdata = 8'hFF;
                8'h24: cfg_rdata = 8'h84;
                8'h30: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = {7'd0, ldn0_en_q};
                        4'd1: cfg_rdata = {7'd0, ldn1_en_q};
                        4'd2: cfg_rdata = {7'd0, ldn2_en_q};
                        4'd3: cfg_rdata = {7'd0, ldn3_en_q};
                        4'd5: cfg_rdata = {7'd0, ldn5_en_q};
                        default: cfg_rdata = 8'h00;
                    endcase
                end
                8'h60: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = {4'd0, ldn0_base_q[11:8]};
                        4'd1: cfg_rdata = {4'd0, ldn1_base_q[11:8]};
                        4'd2: cfg_rdata = {4'd0, ldn2_base_q[11:8]};
                        4'd3: cfg_rdata = {4'd0, ldn3_base_q[11:8]};
                        4'd5: cfg_rdata = {4'd0, ldn5_base0_q[11:8]};
                        default: cfg_rdata = 8'h00;
                    endcase
                end
                8'h61: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = {ldn0_base_q[7:3], 3'b000};
                        4'd1: cfg_rdata = {ldn1_base_q[7:2], 2'b00};
                        4'd2: cfg_rdata = {ldn2_base_q[7:3], 3'b000};
                        4'd3: cfg_rdata = {ldn3_base_q[7:3], 3'b000};
                        4'd5: cfg_rdata = ldn5_base0_q[7:0];
                        default: cfg_rdata = 8'h00;
                    endcase
                end
                8'h62: cfg_rdata = (cfg_ldn_q == 4'd5) ? {4'd0, ldn5_base1_q[11:8]} : 8'h00;
                8'h63: cfg_rdata = (cfg_ldn_q == 4'd5) ? ldn5_base1_q[7:0] : 8'h00;
                8'h70: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = {4'd0, ldn0_irq_q};
                        4'd1: cfg_rdata = {4'd0, ldn1_irq_q};
                        4'd2: cfg_rdata = {4'd0, ldn2_irq_q};
                        4'd3: cfg_rdata = {4'd0, ldn3_irq_q};
                        4'd5: cfg_rdata = {4'd0, ldn5_irq1_q};
                        default: cfg_rdata = 8'h00;
                    endcase
                end
                8'h72: cfg_rdata = (cfg_ldn_q == 4'd5) ? {4'd0, ldn5_irq12_q} : 8'h00;
                8'h74: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = {5'd0, ldn0_dma_q};
                        4'd1: cfg_rdata = {5'd0, ldn1_dma_q};
                        default: cfg_rdata = 8'h04;
                    endcase
                end
                8'hF0: begin
                    case (cfg_ldn_q)
                        4'd0: cfg_rdata = 8'h0E;
                        4'd1: cfg_rdata = ldn1_crf0_q;
                        4'd5: cfg_rdata = 8'h83;
                        default: cfg_rdata = 8'h00;
                    endcase
                end
                8'hF2: cfg_rdata = (cfg_ldn_q == 4'd0) ? 8'hFF : 8'h00;
                default: cfg_rdata = 8'h00;
            endcase
        end
    end

    // W83977TF PnP state machine & register writes.
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            cfg_unlocked_q <= 1'b0;
            cfg_key_half_q <= 1'b0;
            cfg_idx_q      <= 8'h00;
            cfg_ldn_q      <= 4'd0;
            ldn0_en_q      <= 1'b1;
            ldn0_base_q    <= 9'h07E; // 0x3F0 >> 3
            ldn0_irq_q     <= 4'd6;
            ldn0_dma_q     <= 3'd2;
            ldn1_en_q      <= 1'b1;
            ldn1_base_q    <= 10'h0DE; // 0x378 >> 2
            ldn1_irq_q     <= 4'd7;
            ldn1_dma_q     <= 3'd3;
            ldn1_crf0_q    <= 8'h3B;
            ldn2_en_q      <= 1'b1;
            ldn2_base_q    <= 9'h07F; // 0x3F8 >> 3
            ldn2_irq_q     <= 4'd4;
            ldn3_en_q      <= 1'b1;
            ldn3_base_q    <= 9'h05F; // 0x2F8 >> 3
            ldn3_irq_q     <= 4'd3;
            ldn5_en_q      <= 1'b1;
            ldn5_base0_q   <= 12'h060;
            ldn5_base1_q   <= 12'h064;
            ldn5_irq1_q    <= 4'd1;
            ldn5_irq12_q   <= 4'd12;
            sio_soft_rst_q <= 1'b0;
        end else begin
            sio_soft_rst_q <= 1'b0;

            if (pci_ce && io_wr) begin
                if (!cfg_unlocked_q) begin
                    if (cfg_port0_hit) begin
                        if (io_wbyte == 8'h87) begin
                            if (cfg_key_half_q) begin
                                cfg_unlocked_q <= 1'b1;
                                cfg_key_half_q <= 1'b0;
                            end else begin
                                cfg_key_half_q <= 1'b1;
                            end
                        end else begin
                            cfg_key_half_q <= 1'b0;
                        end
                    end
                end else if (cfg_port0_hit) begin
                    if (io_wbyte == 8'hAA) begin
                        cfg_unlocked_q <= 1'b0;
                        cfg_key_half_q <= 1'b0;
                    end else begin
                        cfg_idx_q <= io_wbyte;
                    end
                end else if (cfg_port1_hit) begin
                    case (cfg_idx_q)
                        8'h02: if (io_wbyte[0]) sio_soft_rst_q <= 1'b1;
                        8'h07: cfg_ldn_q <= io_wbyte[3:0];
                        8'h30: begin
                            case (cfg_ldn_q)
                                4'd0: ldn0_en_q <= io_wbyte[0];
                                4'd1: ldn1_en_q <= io_wbyte[0];
                                4'd2: ldn2_en_q <= io_wbyte[0];
                                4'd3: ldn3_en_q <= io_wbyte[0];
                                4'd5: ldn5_en_q <= io_wbyte[0];
                                default: ;
                            endcase
                        end
                        8'h60: begin
                            case (cfg_ldn_q)
                                4'd0: ldn0_base_q[11:8]  <= io_wbyte[3:0];
                                4'd1: ldn1_base_q[11:8]  <= io_wbyte[3:0];
                                4'd2: ldn2_base_q[11:8]  <= io_wbyte[3:0];
                                4'd3: ldn3_base_q[11:8]  <= io_wbyte[3:0];
                                4'd5: ldn5_base0_q[11:8] <= io_wbyte[3:0];
                                default: ;
                            endcase
                        end
                        8'h61: begin
                            case (cfg_ldn_q)
                                4'd0: ldn0_base_q[7:3]  <= io_wbyte[7:3];
                                4'd1: ldn1_base_q[7:2]  <= io_wbyte[7:2];
                                4'd2: ldn2_base_q[7:3]  <= io_wbyte[7:3];
                                4'd3: ldn3_base_q[7:3]  <= io_wbyte[7:3];
                                4'd5: ldn5_base0_q[7:0] <= io_wbyte;
                                default: ;
                            endcase
                        end
                        8'h62: if (cfg_ldn_q == 4'd5) ldn5_base1_q[11:8] <= io_wbyte[3:0];
                        8'h63: if (cfg_ldn_q == 4'd5) ldn5_base1_q[7:0]  <= io_wbyte;
                        8'h70: begin
                            case (cfg_ldn_q)
                                4'd0: ldn0_irq_q  <= io_wbyte[3:0];
                                4'd1: ldn1_irq_q  <= io_wbyte[3:0];
                                4'd2: ldn2_irq_q  <= io_wbyte[3:0];
                                4'd3: ldn3_irq_q  <= io_wbyte[3:0];
                                4'd5: ldn5_irq1_q <= io_wbyte[3:0];
                                default: ;
                            endcase
                        end
                        8'h72: if (cfg_ldn_q == 4'd5) ldn5_irq12_q <= io_wbyte[3:0];
                        8'h74: begin
                            case (cfg_ldn_q)
                                4'd0: ldn0_dma_q <= io_wbyte[2:0];
                                4'd1: ldn1_dma_q <= io_wbyte[2:0];
                                default: ;
                            endcase
                        end
                        8'hF0: if (cfg_ldn_q == 4'd1) ldn1_crf0_q <= io_wbyte;
                        default: ;
                    endcase
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Dynamic I/O Address Decode (12-bit ISA I/O space with shared io_page0)
    // -------------------------------------------------------------------------
    wire [9:0] lpt_ecp_base = ldn1_base_q + 10'h100; // +0x400 >> 2

    wire sel_fdc      = io_page0 && !cfg_sel && ldn0_en_q && (io_addr[11:3] == ldn0_base_q);
    wire sel_lpt_base = io_page0 && !cfg_sel && ldn1_en_q && (io_addr[11:3] == ldn1_base_q[11:3]);
    wire sel_lpt_ecp  = io_page0 && !cfg_sel && ldn1_en_q && (io_addr[11:2] == lpt_ecp_base) && (io_addr[1:0] != 2'b11);
    wire sel_com1     = io_page0 && !cfg_sel && ldn2_en_q && (io_addr[11:3] == ldn2_base_q);
    wire sel_com2     = io_page0 && !cfg_sel && ldn3_en_q && (io_addr[11:3] == ldn3_base_q);
    wire sel_kbc_data = io_page0 && !cfg_sel && ldn5_en_q && (io_addr == ldn5_base0_q);
    wire sel_kbc_cmd  = io_page0 && !cfg_sel && ldn5_en_q && (io_addr == ldn5_base1_q);
    wire sel_mpu      = io_page0 && !cfg_sel && mpu_io_en && (io_addr[11:1] == mpu_io_base);
    wire sel_game     = io_page0 && !cfg_sel && (io_addr == 12'h201);
    wire sel_lm78     = io_page0 && !cfg_sel && ((io_addr == 12'h295) || (io_addr == 12'h296));

    wire fdc_dma_en = ldn0_en_q && !ldn0_dma_q[2];
    wire lpt_dma_en = ldn1_en_q && !ldn1_dma_q[2];
    wire fdc_dack   = isa_req.aen && fdc_dma_en && isa_req.dack[ldn0_dma_q];
    wire lpt_dack   = isa_req.aen && lpt_dma_en && isa_req.dack[ldn1_dma_q];

    // -------------------------------------------------------------------------
    // Peripheral Submodule Instances
    // -------------------------------------------------------------------------
    logic [7:0] fdc_rdata, fdc_dma_rdata;
    logic       fdc_drq, fdc_irq;

    fdc_82077aa u_fdc (
        .clk_cpu   (clk_cpu),
        .pci_ce    (pci_ce),
        .rst       (sub_rst),
        .por_rst   (por_rst),
        .io_sel    (sel_fdc),
        .io_addr   (io_addr[2:0]),
        .io_rd     (io_rd),
        .io_wr     (io_wr),
        .io_wdata  (io_wbyte),
        .io_rdata  (fdc_rdata),
        .dma_dack  (fdc_dack),
        .dma_ior   (isa_req.ior),
        .dma_iow   (isa_req.iow),
        .dma_tc    (isa_req.tc),
        .dma_wdata (io_wbyte),
        .dma_rdata (fdc_dma_rdata),
        .dma_drq   (fdc_drq),
        .irq_o     (fdc_irq),
        .fdd_blk_i (fdd_blk_i),
        .fdd_blk_o (fdd_blk_o)
    );

    logic [7:0] lpt_rdata, lpt_dma_rdata;
    logic       lpt_drq, lpt_irq;

    lpt_ieee1284 u_lpt (
        .clk_cpu     (clk_cpu),
        .pci_ce      (pci_ce),
        .cfg_cpu_freq(cfg_cpu_freq),
        .rst         (sub_rst),
        .io_sel_base (sel_lpt_base),
        .io_sel_ecp  (sel_lpt_ecp),
        .io_addr     (io_addr[2:0]),
        .io_rd       (io_rd),
        .io_wr       (io_wr),
        .io_wdata    (io_wbyte),
        .io_rdata    (lpt_rdata),
        .cfg_irq     (ldn1_irq_q),
        .cfg_dma     (ldn1_dma_q),
        .dma_dack    (lpt_dack),
        .dma_ior     (isa_req.ior),
        .dma_iow     (isa_req.iow),
        .dma_wdata   (io_wbyte),
        .dma_rdata   (lpt_dma_rdata),
        .dma_drq     (lpt_drq),
        .irq_o       (lpt_irq),
        .aux_pcm_l   (aux_pcm_l),
        .aux_pcm_r   (aux_pcm_r)
    );

    logic [7:0] com1_rdata, com2_rdata;
    logic       com1_irq, com2_irq;
    logic       com2_txd_unused, com2_rts_unused, com2_dtr_unused;

    // Shared exact 1.8432 MHz UART clock tick on pci_ce (modulus 15625 across 40/37.5/30/33.33 MHz).
    logic [13:0] uart_std_dds_q;
    logic [14:0] uart_std_inc;
    always_comb begin
        case (cfg_cpu_freq)
            2'd0: uart_std_inc = 15'd720; // 40.00 MHz * 720 / 15625 = 1,843,200.0 Hz
            2'd1: uart_std_inc = 15'd768; // 37.50 MHz * 768 / 15625 = 1,843,200.0 Hz
            2'd2: uart_std_inc = 15'd960; // 30.00 MHz * 960 / 15625 = 1,843,200.0 Hz
            2'd3: uart_std_inc = 15'd864; // 33.33 MHz * 864 / 15625 = 1,843,200.0 Hz
        endcase
    end
    wire  [14:0] uart_std_dds_next = {1'b0, uart_std_dds_q} + uart_std_inc;
    wire         uart_18432_ovf    = (uart_std_dds_next >= 15'd15625);
    logic        uart_18432_tick;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            uart_std_dds_q  <= 14'd0;
            uart_18432_tick <= 1'b0;
        end else if (pci_ce) begin
            uart_std_dds_q  <= uart_18432_ovf ? (uart_std_dds_next[13:0] - 14'd15625) : uart_std_dds_next[13:0];
            uart_18432_tick <= uart_18432_ovf;
        end
    end

    uart_16550a #(
        .USE_EXT_SPEED (1'b1)
    ) u_com1 (
        .clk_cpu        (clk_cpu),
        .pci_ce         (pci_ce),
        .cfg_cpu_freq   (cfg_cpu_freq),
        .std_18432_tick (uart_18432_tick),
        .rst            (sub_rst),
        .io_sel     (sel_com1),
        .io_addr    (io_addr[2:0]),
        .io_rd      (io_rd),
        .io_wr      (io_wr),
        .io_wdata   (io_wbyte),
        .io_rdata   (com1_rdata),
        .irq_o      (com1_irq),
        .uart_speed (uart_speed),
        .uart_rxd   (uart_rxd),
        .uart_txd   (uart_txd),
        .uart_cts   (uart_cts),
        .uart_dsr   (uart_dsr),
        .uart_rts   (uart_rts),
        .uart_dtr   (uart_dtr)
    );

    uart_16550a #(
        .USE_EXT_SPEED (1'b0)
    ) u_com2 (
        .clk_cpu        (clk_cpu),
        .pci_ce         (pci_ce),
        .cfg_cpu_freq   (cfg_cpu_freq),
        .std_18432_tick (uart_18432_tick),
        .rst            (sub_rst),
        .io_sel     (sel_com2),
        .io_addr    (io_addr[2:0]),
        .io_rd      (io_rd),
        .io_wr      (io_wr),
        .io_wdata   (io_wbyte),
        .io_rdata   (com2_rdata),
        .irq_o      (com2_irq),
        .uart_speed (32'd0),
        .uart_rxd   (1'b1),
        .uart_txd   (com2_txd_unused),
        .uart_cts   (1'b0),
        .uart_dsr   (1'b0),
        .uart_rts   (com2_rts_unused),
        .uart_dtr   (com2_dtr_unused)
    );

    logic [7:0] kbc_rdata;
    logic       kbc_irq1, kbc_irq12;

    kbc_8042 u_kbc (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .rst           (sub_rst),
        .io_sel_data   (sel_kbc_data),
        .io_sel_cmd    (sel_kbc_cmd),
        .io_rd         (io_rd),
        .io_wr         (io_wr),
        .io_wdata      (io_wbyte),
        .io_rdata      (kbc_rdata),
        .irq1_o        (kbc_irq1),
        .irq12_o       (kbc_irq12),
        .a20_state_i   (a20_state_i),
        .kbc_a20_gate  (kbc_a20_gate),
        .kbc_a20_we    (kbc_a20_we),
        .kbc_rc_pulse  (kbc_rc_pulse),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext)
    );

    logic [7:0] mpu_game_lm78_rdata;
    logic       mpu_irq9;
    logic       mpu_iochk_n;

    wire mpu_lm78_lsb = sel_lm78 ? (io_addr == 12'h296) : io_addr[0];

    mpu401_game_lm78 u_mpu_game_lm78 (
        .clk_cpu     (clk_cpu),
        .pci_ce      (pci_ce),
        .cfg_cpu_freq(cfg_cpu_freq),
        .rst         (sub_rst),
        .io_sel_mpu  (sel_mpu),
        .io_sel_game (sel_game),
        .io_sel_lm78 (sel_lm78),
        .io_addr_lsb (mpu_lm78_lsb),
        .io_rd       (io_rd),
        .io_wr       (io_wr),
        .io_wdata    (io_wbyte),
        .io_rdata    (mpu_game_lm78_rdata),
        .irq9_o      (mpu_irq9),
        .iochk_n_o   (mpu_iochk_n),
        .awe_mfben   (awe_mfben),
        .midi_txd    (midi_txd),
        .joy0        (joy0),
        .joy1        (joy1),
        .joy_a0      (joy_a0),
        .joy_a1      (joy_a1)
    );

    // -------------------------------------------------------------------------
    // ISA Response Assembly
    // -------------------------------------------------------------------------
    logic       any_claim;
    logic [7:0] mux_rbyte;

    always_comb begin
        any_claim = 1'b0;
        mux_rbyte = 8'hFF;

        if (fdc_dack && (isa_req.ior || isa_req.iow)) begin
            any_claim = 1'b1;
            mux_rbyte = fdc_dma_rdata;
        end else if (lpt_dack && (isa_req.ior || isa_req.iow)) begin
            any_claim = 1'b1;
            mux_rbyte = lpt_dma_rdata;
        end else if (io_active) begin
            if (cfg_sel) begin
                any_claim = 1'b1;
                mux_rbyte = cfg_rdata;
            end else if (sel_fdc) begin
                any_claim = 1'b1;
                mux_rbyte = fdc_rdata;
            end else if (sel_lpt_base || sel_lpt_ecp) begin
                any_claim = 1'b1;
                mux_rbyte = lpt_rdata;
            end else if (sel_com1) begin
                any_claim = 1'b1;
                mux_rbyte = com1_rdata;
            end else if (sel_com2) begin
                any_claim = 1'b1;
                mux_rbyte = com2_rdata;
            end else if (sel_kbc_data || sel_kbc_cmd) begin
                any_claim = 1'b1;
                mux_rbyte = kbc_rdata;
            end else if (sel_mpu || sel_game || sel_lm78) begin
                any_claim = 1'b1;
                mux_rbyte = mpu_game_lm78_rdata;
            end else if (cfg_unlock_wr) begin
                any_claim = 1'b1;
                mux_rbyte = 8'hFF;
            end
        end
    end

    wire [31:0] packed_rdata = {
        isa_req.be[3] ? mux_rbyte : 8'd0,
        isa_req.be[2] ? mux_rbyte : 8'd0,
        isa_req.be[1] ? mux_rbyte : 8'd0,
        (isa_req.be[0] || !(|isa_req.be)) ? mux_rbyte : 8'd0
    };

    always_comb begin
        isa_rsp         = isa_rsp_idle();
        isa_rsp.claim   = any_claim;
        isa_rsp.iochrdy = 1'b1;
        isa_rsp.iochk_n = mpu_iochk_n;
        isa_rsp.rdata   = any_claim ? packed_rdata : 32'h0;

        if (ldn0_en_q && fdc_irq && (ldn0_irq_q != 4'd0))     isa_rsp.irq[ldn0_irq_q]   = 1'b1;
        if (ldn1_en_q && lpt_irq && (ldn1_irq_q != 4'd0))     isa_rsp.irq[ldn1_irq_q]   = 1'b1;
        if (ldn2_en_q && com1_irq && (ldn2_irq_q != 4'd0))    isa_rsp.irq[ldn2_irq_q]   = 1'b1;
        if (ldn3_en_q && com2_irq && (ldn3_irq_q != 4'd0))    isa_rsp.irq[ldn3_irq_q]   = 1'b1;
        if (ldn5_en_q && kbc_irq1 && (ldn5_irq1_q != 4'd0))   isa_rsp.irq[ldn5_irq1_q]  = 1'b1;
        if (ldn5_en_q && kbc_irq12 && (ldn5_irq12_q != 4'd0)) isa_rsp.irq[ldn5_irq12_q] = 1'b1;
        if (mpu_irq9)                                          isa_rsp.irq[9]            = 1'b1;

        if (fdc_dma_en && fdc_drq) isa_rsp.drq[ldn0_dma_q] = 1'b1;
        if (lpt_dma_en && lpt_drq) isa_rsp.drq[ldn1_dma_q] = 1'b1;
    end

endmodule
