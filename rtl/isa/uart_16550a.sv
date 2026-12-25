// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// National Semiconductor PC16550D UART with 16-byte M10K TX/RX FIFOs, loopback,
// and automatic HPS uart_speed baud scaling (up to 4 Mbps).
// Reference: PC16550D Datasheet and Winbond W83977TF Datasheet.

module uart_16550a #(
    parameter bit USE_EXT_SPEED = 1'b1,
    parameter bit USE_MLAB      = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic [2:0]  cfg_cpu_freq,
    input  logic        cfg_pci_div3,
    input  logic        std_18432_tick,
    input  logic        rst,
    input  logic        io_sel,
    input  logic [2:0]  io_addr,
    input  logic        io_rd,
    input  logic        io_wr,
    input  logic [7:0]  io_wdata,
    output logic [7:0]  io_rdata,
    output logic        irq_o,
    input  logic [31:0] uart_speed,
    input  logic        uart_rxd,
    output logic        uart_txd,
    input  logic        uart_cts,
    input  logic        uart_dsr,
    output logic        uart_rts,
    output logic        uart_dtr
);

    // PC16550D registers.
    logic [7:0] dll_q, dlm_q;
    logic [3:0] ier_q;
    logic       fcr_en_q;
    logic [1:0] fcr_trig_q;
    logic [7:0] lcr_q;
    logic [4:0] mcr_q;
    logic [7:0] scr_q;

    // Line/modem status latches and THRE interrupt pending flag.
    logic       lsr_oe_q;
    logic       lsr_pe_q, lsr_fe_q, lsr_bi_q;
    logic       thre_ip_q;
    logic       rx_timeout_q;
    logic [9:0] rx_to_cnt_q;
    logic [4:0] rx_err_cnt_q;

    // Synchronizers for external serial/modem inputs.
    logic [1:0] rxd_sync_q, cts_sync_q, dsr_sync_q;
    logic [3:0] modem_prev_q;
    logic [3:0] msr_delta_q;

    // Baud generator: shared 1.8432 MHz (16x) or HPS uart_speed (8x, up to 4 Mbps).
    logic [22:0] ext_dds_q, ext_dds_mod, ext_dds_mod_q, ext_inc_q;
    logic        fast_8x_mode, ext_base_tick_q;
    logic [15:0] dl_cnt_q;

    always_comb begin
        case ({cfg_pci_div3, cfg_cpu_freq})
            4'b0_000: ext_dds_mod = 23'd5000000; // 40.00 MHz (80/2) / 8
            4'b1_000: ext_dds_mod = 23'd3333333; // 26.67 MHz (80/3) / 8
            4'b0_001: ext_dds_mod = 23'd5312500; // 42.50 MHz (85/2) / 8
            4'b1_001: ext_dds_mod = 23'd3541667; // 28.33 MHz (85/3) / 8
            4'b0_010,
            4'b1_010: ext_dds_mod = 23'd3750000; // 30.00 MHz (90/3) / 8
            4'b0_100,
            4'b1_100: ext_dds_mod = 23'd4583333; // 36.67 MHz (110/3) / 8
            4'b0_101,
            4'b1_101: ext_dds_mod = 23'd5000000; // 40.00 MHz (120/3) / 8
            4'b0_110,
            4'b1_110: ext_dds_mod = 23'd3958333; // 31.67 MHz (95/3) / 8
            4'b0_111,
            4'b1_111: ext_dds_mod = 23'd4375000; // 35.00 MHz (105/3) / 8
            default:  ext_dds_mod = 23'd4166667; // 33.33 MHz (100/3) / 8
        endcase
    end

    wire [23:0] ext_dds_next = {1'b0, ext_dds_q} + {1'b0, ext_inc_q};
    wire        ext_dds_ovf  = (ext_dds_next >= {1'b0, ext_dds_mod_q});

    wire        base_tick  = pci_ce && (fast_8x_mode ? ext_base_tick_q : std_18432_tick);
    wire [15:0] dl_eff     = ({dlm_q, dll_q} == 16'd0) ? 16'd1 : {dlm_q, dll_q};
    wire        baud_tick  = base_tick && (dl_cnt_q <= 16'd1);

    wire [3:0]  sub_max    = fast_8x_mode ? 4'd7 : 4'd15;
    wire [3:0]  rx_mid     = fast_8x_mode ? 4'd3 : 4'd7;
    wire [3:0]  rx_stop_pt = fast_8x_mode ? 4'd5 : 4'd11;
    wire [9:0]  to_limit   = fast_8x_mode ? 10'd320 : 10'd640;
    wire [3:0]  data_bits  = 4'd5 + {2'b00, lcr_q[1:0]};

    typedef enum logic [2:0] {
        TX_IDLE  = 3'd0,
        TX_START = 3'd1,
        TX_DATA  = 3'd2,
        TX_PAR   = 3'd3,
        TX_STOP  = 3'd4
    } tx_state_e;

    tx_state_e  tx_st_q;
    logic [7:0] tx_shreg_q;
    logic [3:0] tx_sub_q;
    logic [3:0] tx_bit_q;
    logic       tx_par_q;
    logic       tx_stop2_q;
    logic       tx_out_q;

    typedef enum logic [2:0] {
        RX_IDLE  = 3'd0,
        RX_START = 3'd1,
        RX_DATA  = 3'd2,
        RX_PAR   = 3'd3,
        RX_STOP  = 3'd4
    } rx_state_e;

    rx_state_e  rx_st_q;
    logic [7:0] rx_shreg_q;
    logic [3:0] rx_sub_q;
    logic [3:0] rx_bit_q;
    logic       rx_par_q;
    logic       rx_pe_q;
    logic       rx_all_zero_q;
    logic       rx_prev_line_q;

    // Internal serial & modem line routing (supports MCR[4] loopback).
    wire tx_line_int = lcr_q[6] ? 1'b0 : tx_out_q;
    wire rx_line_int = mcr_q[4] ? tx_line_int : rxd_sync_q[1];

    wire cts_in = mcr_q[4] ? mcr_q[1] : cts_sync_q[1];
    wire dsr_in = mcr_q[4] ? mcr_q[0] : dsr_sync_q[1];
    wire ri_in  = mcr_q[4] ? mcr_q[2] : 1'b0;
    wire dcd_in = mcr_q[4] ? mcr_q[3] : 1'b0;
    wire [3:0] modem_cur = {dcd_in, ri_in, dsr_in, cts_in};

    assign uart_txd = mcr_q[4] ? 1'b1 : tx_line_int;
    assign uart_rts = mcr_q[4] ? 1'b0 : mcr_q[1];
    assign uart_dtr = mcr_q[4] ? 1'b0 : mcr_q[0];

    // Decode ISA read/write events.
    wire reg_rd    = pci_ce && io_sel && io_rd;
    wire reg_wr    = pci_ce && io_sel && io_wr;
    wire rbr_rd_ev = reg_rd && (io_addr == 3'd0) && !lcr_q[7];
    wire thr_wr_ev = reg_wr && (io_addr == 3'd0) && !lcr_q[7];
    wire iir_rd_ev = reg_rd && (io_addr == 3'd2);
    wire fcr_wr_ev = reg_wr && (io_addr == 3'd2);
    wire lsr_rd_ev = reg_rd && (io_addr == 3'd5);
    wire msr_rd_ev = reg_rd && (io_addr == 3'd6);

    wire fcr_clr_rx = fcr_wr_ev && (io_wdata[1] || (io_wdata[0] != fcr_en_q));
    wire fcr_clr_tx = fcr_wr_ev && (io_wdata[2] || (io_wdata[0] != fcr_en_q));

    // M10K TX and RX FIFOs (2 M10Ks total per UART).
    logic [7:0]  tx_head;
    logic [4:0]  tx_cnt;
    logic        tx_empty, tx_full;
    wire         tx_pop_ev  = (tx_st_q == TX_IDLE) && !tx_empty;
    wire         tx_push_ev = thr_wr_ev && (!tx_full || !fcr_en_q);

    sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_tx_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (fcr_clr_tx),
        .single_mode (!fcr_en_q),
        .push        (tx_push_ev),
        .wdata       (io_wdata),
        .pop         (tx_pop_ev),
        .rdata       (tx_head),
        .cnt         (tx_cnt),
        .empty       (tx_empty),
        .full        (tx_full)
    );

    logic [10:0] rx_head;
    logic [4:0]  rx_cnt;
    logic        rx_empty, rx_full;
    wire         rx_pop_ev = rbr_rd_ev && !rx_empty;

    // Mask received data to configured word length (5..8 bits).
    logic [7:0] rx_masked_data;
    always_comb begin
        case (lcr_q[1:0])
            2'b00: rx_masked_data = {3'b000, rx_shreg_q[7:3]};
            2'b01: rx_masked_data = {2'b00,  rx_shreg_q[7:2]};
            2'b10: rx_masked_data = {1'b0,   rx_shreg_q[7:1]};
            2'b11: rx_masked_data = rx_shreg_q;
        endcase
    end

    logic rx_exp_par;
    always_comb begin
        if (lcr_q[5]) begin
            rx_exp_par = ~lcr_q[4];
        end else begin
            rx_exp_par = lcr_q[4] ? rx_par_q : ~rx_par_q;
        end
    end

    logic tx_par_bit;
    always_comb begin
        if (lcr_q[5]) begin
            tx_par_bit = ~lcr_q[4];
        end else begin
            tx_par_bit = lcr_q[4] ? tx_par_q : ~tx_par_q;
        end
    end

    wire        rx_stop_sample = (rx_st_q == RX_STOP) && baud_tick && (rx_sub_q == rx_stop_pt);
    wire        rx_fe_cur      = !rx_line_int;
    wire        rx_bi_cur      = rx_all_zero_q && !rx_line_int;
    wire        rx_push_ev     = rx_stop_sample;
    wire [10:0] rx_push_word   = {rx_bi_cur, rx_fe_cur, rx_pe_q, rx_masked_data};

    sio_fifo_m10k #(.WIDTH(11), .USE_MLAB(USE_MLAB)) u_rx_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (fcr_clr_rx),
        .single_mode (!fcr_en_q),
        .push        (rx_push_ev),
        .wdata       (rx_push_word),
        .pop         (rx_pop_ev),
        .rdata       (rx_head),
        .cnt         (rx_cnt),
        .empty       (rx_empty),
        .full        (rx_full)
    );

    // RX trigger level decode.
    logic [4:0] rx_trig_val;
    always_comb begin
        if (!fcr_en_q) begin
            rx_trig_val = 5'd1;
        end else begin
            case (fcr_trig_q)
                2'b00: rx_trig_val = 5'd1;
                2'b01: rx_trig_val = 5'd4;
                2'b10: rx_trig_val = 5'd8;
                2'b11: rx_trig_val = 5'd14;
            endcase
        end
    end

    wire lsr_err_head = !rx_empty && (|rx_head[10:8]);
    wire lsr_any_err  = lsr_oe_q || lsr_pe_q || lsr_fe_q || lsr_bi_q || lsr_err_head;
    wire rx_trig_hit  = (rx_cnt >= rx_trig_val);
    wire rx_to_hit    = fcr_en_q && !rx_empty && rx_timeout_q;

    logic [3:0] iir_id;
    always_comb begin
        if (ier_q[2] && lsr_any_err) begin
            iir_id = 4'b0110;
        end else if (ier_q[0] && rx_trig_hit) begin
            iir_id = 4'b0100;
        end else if (ier_q[0] && rx_to_hit) begin
            iir_id = 4'b1100;
        end else if (ier_q[1] && thre_ip_q) begin
            iir_id = 4'b0010;
        end else if (ier_q[3] && (msr_delta_q != 4'b0000)) begin
            iir_id = 4'b0000;
        end else begin
            iir_id = 4'b0001;
        end
    end

    wire [7:0] iir_val = {fcr_en_q, fcr_en_q, 2'b00, iir_id};
    wire [7:0] lsr_val = {
        fcr_en_q && (rx_err_cnt_q != 5'd0),
        tx_empty && (tx_st_q == TX_IDLE),
        tx_empty,
        lsr_bi_q || (!rx_empty && rx_head[10]),
        lsr_fe_q || (!rx_empty && rx_head[9]),
        lsr_pe_q || (!rx_empty && rx_head[8]),
        lsr_oe_q,
        !rx_empty
    };
    wire [7:0] msr_val = {modem_cur, msr_delta_q};

    assign irq_o = (~iir_id[0]) && mcr_q[3];

    always_comb begin
        case (io_addr)
            3'd0:    io_rdata = lcr_q[7] ? dll_q : rx_head[7:0];
            3'd1:    io_rdata = lcr_q[7] ? dlm_q : {4'b0000, ier_q};
            3'd2:    io_rdata = iir_val;
            3'd3:    io_rdata = lcr_q;
            3'd4:    io_rdata = {3'b000, mcr_q};
            3'd5:    io_rdata = lsr_val;
            3'd6:    io_rdata = msr_val;
            3'd7:    io_rdata = scr_q;
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            dll_q          <= 8'h0C;
            dlm_q          <= 8'h00;
            ier_q          <= 4'h0;
            fcr_en_q       <= 1'b0;
            fcr_trig_q     <= 2'b00;
            lcr_q          <= 8'h03;
            mcr_q          <= 5'h00;
            scr_q          <= 8'h00;
            rx_err_cnt_q   <= 5'd0;
            lsr_oe_q       <= 1'b0;
            lsr_pe_q       <= 1'b0;
            lsr_fe_q       <= 1'b0;
            lsr_bi_q       <= 1'b0;
            thre_ip_q      <= 1'b1;
            rx_timeout_q   <= 1'b0;
            rx_to_cnt_q    <= 10'd0;
            rxd_sync_q     <= 2'b11;
            cts_sync_q     <= 2'b00;
            dsr_sync_q     <= 2'b00;
            modem_prev_q   <= 4'b0000;
            msr_delta_q    <= 4'b0000;
            ext_dds_q       <= 23'd0;
            ext_dds_mod_q   <= 23'd5000000;
            ext_inc_q       <= 23'd0;
            fast_8x_mode    <= 1'b0;
            ext_base_tick_q <= 1'b0;
            dl_cnt_q       <= 16'd1;
            tx_st_q        <= TX_IDLE;
            tx_shreg_q     <= 8'hFF;
            tx_sub_q       <= 4'd0;
            tx_bit_q       <= 4'd0;
            tx_par_q       <= 1'b0;
            tx_stop2_q     <= 1'b0;
            tx_out_q       <= 1'b1;
            rx_st_q        <= RX_IDLE;
            rx_shreg_q     <= 8'h00;
            rx_sub_q       <= 4'd0;
            rx_bit_q       <= 4'd0;
            rx_par_q       <= 1'b0;
            rx_pe_q        <= 1'b0;
            rx_all_zero_q  <= 1'b0;
            rx_prev_line_q <= 1'b1;
        end else begin
            rxd_sync_q <= {rxd_sync_q[0], uart_rxd};
            cts_sync_q <= {cts_sync_q[0], uart_cts};
            dsr_sync_q <= {dsr_sync_q[0], uart_dsr};

            modem_prev_q <= modem_cur;
            if (msr_rd_ev) begin
                msr_delta_q <= 4'b0000;
            end else begin
                if (modem_cur[0] != modem_prev_q[0]) msr_delta_q[0] <= 1'b1;
                if (modem_cur[1] != modem_prev_q[1]) msr_delta_q[1] <= 1'b1;
                if (!modem_cur[2] && modem_prev_q[2]) msr_delta_q[2] <= 1'b1;
                if (modem_cur[3] != modem_prev_q[3]) msr_delta_q[3] <= 1'b1;
            end

            fast_8x_mode  <= USE_EXT_SPEED && (uart_speed != 32'd0);
            ext_dds_mod_q <= ext_dds_mod;
            ext_inc_q     <= (uart_speed > {9'd0, ext_dds_mod_q}) ? ext_dds_mod_q : uart_speed[22:0];

            if (pci_ce && fast_8x_mode) begin
                ext_dds_q       <= ext_dds_ovf ? (ext_dds_next[22:0] - ext_dds_mod_q) : ext_dds_next[22:0];
                ext_base_tick_q <= ext_dds_ovf;
            end

            if (base_tick) begin
                if (dl_cnt_q <= 16'd1) begin
                    dl_cnt_q <= dl_eff;
                end else begin
                    dl_cnt_q <= dl_cnt_q - 16'd1;
                end
            end

            if (reg_wr) begin
                case (io_addr)
                    3'd0: if (lcr_q[7]) dll_q <= io_wdata;
                    3'd1: begin
                        if (lcr_q[7]) begin
                            dlm_q <= io_wdata;
                        end else begin
                            ier_q <= io_wdata[3:0];
                            if (!ier_q[1] && io_wdata[1] && tx_empty) begin
                                thre_ip_q <= 1'b1;
                            end
                        end
                    end
                    3'd2: begin
                        fcr_en_q   <= io_wdata[0];
                        fcr_trig_q <= io_wdata[7:6];
                    end
                    3'd3: lcr_q <= io_wdata;
                    3'd4: mcr_q <= io_wdata[4:0];
                    3'd7: scr_q <= io_wdata;
                    default: ;
                endcase
            end

            // THRE interrupt flag lifecycle per PC16550D spec.
            if (thr_wr_ev) begin
                thre_ip_q <= 1'b0;
            end else if (fcr_clr_tx) begin
                thre_ip_q <= 1'b1;
            end else if (iir_rd_ev && (iir_id == 4'b0010)) begin
                thre_ip_q <= 1'b0;
            end else if (tx_pop_ev && (tx_cnt == 5'd1) && !tx_push_ev) begin
                thre_ip_q <= 1'b1;
            end

            // TX bit-serial state machine.
            case (tx_st_q)
                TX_IDLE: begin
                    tx_out_q <= 1'b1;
                    if (tx_pop_ev) begin
                        tx_shreg_q <= tx_head;
                        tx_par_q   <= 1'b0;
                        tx_sub_q   <= 4'd0;
                        tx_bit_q   <= 4'd0;
                        tx_stop2_q <= 1'b0;
                        tx_out_q   <= 1'b0;
                        tx_st_q    <= TX_START;
                    end
                end
                TX_START: begin
                    if (baud_tick) begin
                        if (tx_sub_q == sub_max) begin
                            tx_sub_q <= 4'd0;
                            tx_bit_q <= 4'd0;
                            tx_out_q <= tx_shreg_q[0];
                            tx_par_q <= tx_shreg_q[0];
                            tx_st_q  <= TX_DATA;
                        end else begin
                            tx_sub_q <= tx_sub_q + 4'd1;
                        end
                    end
                end
                TX_DATA: begin
                    if (baud_tick) begin
                        if (tx_sub_q == sub_max) begin
                            tx_sub_q <= 4'd0;
                            if (tx_bit_q == (data_bits - 4'd1)) begin
                                if (lcr_q[3]) begin
                                    tx_out_q <= tx_par_bit;
                                    tx_st_q  <= TX_PAR;
                                end else begin
                                    tx_out_q   <= 1'b1;
                                    tx_stop2_q <= 1'b0;
                                    tx_st_q    <= TX_STOP;
                                end
                            end else begin
                                tx_bit_q   <= tx_bit_q + 4'd1;
                                tx_shreg_q <= {1'b0, tx_shreg_q[7:1]};
                                tx_out_q   <= tx_shreg_q[1];
                                tx_par_q   <= tx_par_q ^ tx_shreg_q[1];
                            end
                        end else begin
                            tx_sub_q <= tx_sub_q + 4'd1;
                        end
                    end
                end
                TX_PAR: begin
                    if (baud_tick) begin
                        if (tx_sub_q == sub_max) begin
                            tx_sub_q   <= 4'd0;
                            tx_out_q   <= 1'b1;
                            tx_stop2_q <= 1'b0;
                            tx_st_q    <= TX_STOP;
                        end else begin
                            tx_sub_q <= tx_sub_q + 4'd1;
                        end
                    end
                end
                TX_STOP: begin
                    if (baud_tick) begin
                        if (tx_sub_q == sub_max) begin
                            tx_sub_q <= 4'd0;
                            if (lcr_q[2] && !tx_stop2_q) begin
                                tx_stop2_q <= 1'b1;
                            end else begin
                                tx_st_q <= TX_IDLE;
                            end
                        end else begin
                            tx_sub_q <= tx_sub_q + 4'd1;
                        end
                    end
                end
                default: tx_st_q <= TX_IDLE;
            endcase

            // RX bit-serial state machine.
            if (baud_tick) begin
                rx_prev_line_q <= rx_line_int;
                case (rx_st_q)
                    RX_IDLE: begin
                        if (rx_prev_line_q && !rx_line_int) begin
                            rx_sub_q      <= 4'd0;
                            rx_bit_q      <= 4'd0;
                            rx_shreg_q    <= 8'h00;
                            rx_par_q      <= 1'b0;
                            rx_pe_q       <= 1'b0;
                            rx_all_zero_q <= 1'b1;
                            rx_st_q       <= RX_START;
                        end
                    end
                    RX_START: begin
                        if (rx_sub_q == rx_mid) begin
                            if (!rx_line_int) begin
                                rx_sub_q <= 4'd0;
                                rx_st_q  <= RX_DATA;
                            end else begin
                                rx_st_q <= RX_IDLE;
                            end
                        end else begin
                            rx_sub_q <= rx_sub_q + 4'd1;
                        end
                    end
                    RX_DATA: begin
                        if (rx_sub_q == sub_max) begin
                            rx_sub_q      <= 4'd0;
                            rx_shreg_q    <= {rx_line_int, rx_shreg_q[7:1]};
                            rx_par_q      <= rx_par_q ^ rx_line_int;
                            rx_all_zero_q <= rx_all_zero_q && !rx_line_int;
                            if (rx_bit_q == (data_bits - 4'd1)) begin
                                rx_st_q <= lcr_q[3] ? RX_PAR : RX_STOP;
                            end else begin
                                rx_bit_q <= rx_bit_q + 4'd1;
                            end
                        end else begin
                            rx_sub_q <= rx_sub_q + 4'd1;
                        end
                    end
                    RX_PAR: begin
                        if (rx_sub_q == sub_max) begin
                            rx_sub_q      <= 4'd0;
                            rx_pe_q       <= (rx_line_int != rx_exp_par);
                            rx_all_zero_q <= rx_all_zero_q && !rx_line_int;
                            rx_st_q       <= RX_STOP;
                        end else begin
                            rx_sub_q <= rx_sub_q + 4'd1;
                        end
                    end
                    RX_STOP: begin
                        if (rx_sub_q == rx_stop_pt) begin
                            rx_st_q <= RX_IDLE;
                        end else begin
                            rx_sub_q <= rx_sub_q + 4'd1;
                        end
                    end
                    default: rx_st_q <= RX_IDLE;
                endcase
            end

            // LSR error flags (cleared on LSR read).
            if (lsr_rd_ev) begin
                lsr_oe_q <= 1'b0;
                lsr_pe_q <= 1'b0;
                lsr_fe_q <= 1'b0;
                lsr_bi_q <= 1'b0;
            end
            if (rx_push_ev && rx_full && !rx_pop_ev && !fcr_clr_rx) begin
                lsr_oe_q <= 1'b1;
            end
            if (!fcr_en_q && rx_push_ev && !fcr_clr_rx) begin
                lsr_pe_q <= rx_push_word[8];
                lsr_fe_q <= rx_push_word[9];
                lsr_bi_q <= rx_push_word[10];
            end

            // RX FIFO error count & character timeout.
            if (fcr_clr_rx || !fcr_en_q) begin
                rx_err_cnt_q <= 5'd0;
                rx_timeout_q <= 1'b0;
                rx_to_cnt_q  <= 10'd0;
            end else begin
                case ({(rx_push_ev && (!rx_full || rx_pop_ev) && (|rx_push_word[10:8])),
                       (rx_pop_ev && (|rx_head[10:8]))})
                    2'b10:   rx_err_cnt_q <= rx_err_cnt_q + 5'd1;
                    2'b01:   rx_err_cnt_q <= rx_err_cnt_q - 5'd1;
                    default: ;
                endcase

                if (rx_push_ev || rx_pop_ev || rx_empty) begin
                    rx_to_cnt_q  <= 10'd0;
                    rx_timeout_q <= 1'b0;
                end else if (baud_tick) begin
                    if (rx_to_cnt_q >= to_limit) begin
                        rx_timeout_q <= 1'b1;
                    end else begin
                        rx_to_cnt_q <= rx_to_cnt_q + 10'd1;
                    end
                end
            end
        end
    end

endmodule
