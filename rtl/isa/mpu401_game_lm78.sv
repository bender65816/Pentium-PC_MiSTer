// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Intelligent-mode Roland MPU-401 (0x330/0x331, IRQ9, M10K FIFOs) + AWE32 MFBEN,
// Dual Gameport (0x201), and LM78 Hardware Monitor Stub (0x295/0x296).
// Reference: Roland MPU-401 Technical Reference, Creative AWE32 Dev Info,
//            IBM PC Game Control Adapter Tech Ref, National Semiconductor LM78 Datasheet.

module mpu401_game_lm78 (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic [1:0]  cfg_cpu_freq,
    input  logic        rst,
    input  logic        io_sel_mpu,    // 0x330..0x331
    input  logic        io_sel_game,   // 0x201
    input  logic        io_sel_lm78,   // 0x295..0x296
    input  logic        io_addr_lsb,   // 0=0x330/0x295, 1=0x331/0x296
    input  logic        io_rd,
    input  logic        io_wr,
    input  logic [7:0]  io_wdata,
    output logic [7:0]  io_rdata,
    output logic        irq9_o,
    output logic        iochk_n_o,
    input  logic        awe_mfben,
    output logic        midi_txd,
    input  logic [31:0] joy0,
    input  logic [31:0] joy1,
    input  logic [15:0] joy_a0,
    input  logic [15:0] joy_a1
);

    // -------------------------------------------------------------------------
    // 1. MPU-401 (0x330/0x331) + AWE32 MFBEN Loopback + 31,250-baud MIDI TX
    // -------------------------------------------------------------------------
    logic [10:0] midi_bit_max;
    logic [7:0]  dds_pre_max;
    logic [6:0]  usec_div_max;
    logic        dds_half_q;

    always_comb begin
        case (cfg_cpu_freq)
            2'd0: begin //  80 MHz clk_cpu / 40.00 MHz pci_ce
                midi_bit_max = 11'd1279;
                dds_pre_max  = 8'd199;
                usec_div_max = 7'd79;
            end
            2'd1: begin //  75 MHz clk_cpu / 37.50 MHz pci_ce
                midi_bit_max = 11'd1199;
                dds_pre_max  = dds_half_q ? 8'd187 : 8'd186;
                usec_div_max = 7'd74;
            end
            2'd2: begin //  90 MHz clk_cpu / 30.00 MHz pci_ce
                midi_bit_max = 11'd959;
                dds_pre_max  = 8'd224;
                usec_div_max = 7'd89;
            end
            2'd3: begin // 100 MHz clk_cpu / 33.33 MHz pci_ce
                midi_bit_max = 11'd1066;
                dds_pre_max  = 8'd249;
                usec_div_max = 7'd99;
            end
        endcase
    end

    logic [7:0] mfben_data_q;
    logic [7:0] mfben_cmd_q;
    logic       mfben_nmi_q;

    logic       uart_mode_q;
    logic       play_active_q;
    logic       rec_active_q;
    logic       cond_en_q;
    logic       c2h_en_q;
    logic [7:0] tempo_q;
    logic [3:0] timebase_k_q;    // 2..8 -> 48..192 PPQN (k * 24)
    logic [7:0] c2h_rate_q;
    logic [7:0] c2h_cnt_q;
    logic [7:0] active_tracks_q;

    // 8 play tracks in reset-free 8x10 M10K ({dlen[1:0], cnt[7:0]}) + conductor + overflow.
    (* ramstyle = "M10K" *) logic [9:0] trk_ram [0:7];
    logic [9:0] trk_ram_q;
    logic [2:0] trk_raddr_c, trk_waddr_c;
    logic       trk_we_c;
    logic [9:0] trk_wdata_c;
    logic [7:0] trk_req_q;
    logic [7:0] trk_wait_q;
    logic [7:0] trk_ended_q;
    logic       all_end_sent_q;
    logic       trk_scan_busy_q;
    logic       trk_scan_ph_q;
    logic       trk_clr_q;
    logic       trk_clr_dlen_q;
    logic [2:0] trk_scan_idx_q;
    logic       resp_load_trk_q;

    logic [7:0] cond_cnt_q;
    logic       cond_req_q;
    logic       cond_wait_q;
    logic [7:0] ovf_cnt_q;
    logic       ovf_req_q;
    logic       c2h_req_q;

    // Zero-DSP 192-PPQN tempo DDS: exact 400 kHz prescaler on clk_cpu, acc mod 1,000,000.
    logic [7:0]  dds_pre_q;
    logic [19:0] dds_acc_q;
    logic        tempo_pend_q;

    wire [10:0] tempo_x_k = (timebase_k_q[3] ? {tempo_q, 3'b000} : 11'd0) +
                            (timebase_k_q[2] ? {1'b0, tempo_q, 2'b00} : 11'd0) +
                            (timebase_k_q[1] ? {2'b00, tempo_q, 1'b0} : 11'd0) +
                            (timebase_k_q[0] ? {3'b000, tempo_q} : 11'd0);

    wire        dds_pre_hit    = (dds_pre_q >= dds_pre_max);
    wire [20:0] dds_acc_next   = {1'b0, dds_acc_q} + {10'd0, tempo_x_k};
    wire        tempo_tick_raw = dds_pre_hit && (dds_acc_next >= 21'd1000000);
    wire        tempo_tick     = tempo_tick_raw || tempo_pend_q;

    typedef enum logic [2:0] {
        HEXP_NONE       = 3'd0,
        HEXP_CMD_PARAM  = 3'd1,
        HEXP_TRK_TIME   = 3'd2,
        HEXP_MIDI_STAT  = 3'd3,
        HEXP_MIDI_DATA  = 3'd4,
        HEXP_COND_TIME  = 3'd5,
        HEXP_COND_CMD   = 3'd6,
        HEXP_SYSEX      = 3'd7
    } mpu_hexp_e;

    mpu_hexp_e  hexp_q;
    logic       send_only_q;     // 1 = 0xD0..0xD7/0xDF direct send (does not re-arm track counter)
    logic [7:0] pending_cmd_q;
    logic [2:0] cur_trk_q;
    logic [7:0] cur_next_time_q;
    logic [1:0] midi_rem_q;

    logic [7:0] resp_stg_q [0:1];
    logic [1:0] resp_stg_cnt_q;

    // 31,250-baud 8N1 MIDI TX shift register.
    logic [9:0]  midi_shreg_q;
    logic [3:0]  midi_bits_q;
    logic [10:0] midi_div_q;
    logic        midi_busy_q;

    assign midi_txd = midi_busy_q ? midi_shreg_q[0] : 1'b1;

    function automatic logic [1:0] midi_data_len(input logic [7:0] st);
        case (st[7:4])
            4'hC, 4'hD: return 2'd1;
            4'h8, 4'h9,
            4'hA, 4'hB,
            4'hE:       return 2'd2;
            default:    return 2'd0;
        endcase
    endfunction

    logic       any_trk_req;
    logic [2:0] first_trk_req;
    always_comb begin
        any_trk_req   = 1'b0;
        first_trk_req = 3'd0;
        for (int t = 7; t >= 0; t = t - 1) begin
            if (trk_req_q[t]) begin
                any_trk_req   = 1'b1;
                first_trk_req = t[2:0];
            end
        end
    end

    wire all_tracks_done = !uart_mode_q && play_active_q && (active_tracks_q != 8'h00) &&
                           ((trk_ended_q & active_tracks_q) == active_tracks_q) && !all_end_sent_q;

    wire mpu_rd_data        = pci_ce && io_sel_mpu && io_rd && !io_addr_lsb;
    wire mpu_wr_data        = pci_ce && io_sel_mpu && io_wr && !io_addr_lsb;
    wire mpu_wr_cmd         = pci_ce && io_sel_mpu && io_wr &&  io_addr_lsb;
    wire mpu_rd_any         = pci_ce && io_sel_mpu && io_rd;
    wire mpu_wr_any         = pci_ce && io_sel_mpu && io_wr;
    wire mpu_normal_rd_data = mpu_rd_data && !awe_mfben;

    logic       mpu_normal_wr_data, mpu_normal_wr_cmd;
    logic [7:0] mpu_wr_byte_q;
    wire        mpu_reset_cmd = mpu_normal_wr_cmd && (mpu_wr_byte_q == 8'hFF);

    // 16-byte M10K TX FIFO.
    logic [7:0] tx_head;
    logic [4:0] tx_cnt_unused;
    logic       tx_empty, tx_full;
    logic       tx_push_ev;
    wire        tx_pop_ev = !midi_busy_q && !tx_empty;

    always_comb begin
        tx_push_ev = 1'b0;
        if (mpu_normal_wr_data && !tx_full) begin
            if (uart_mode_q) begin
                tx_push_ev = 1'b1;
            end else if ((hexp_q == HEXP_MIDI_DATA) || (hexp_q == HEXP_SYSEX)) begin
                tx_push_ev = 1'b1;
            end else if (hexp_q == HEXP_MIDI_STAT) begin
                tx_push_ev = send_only_q || ((mpu_wr_byte_q != 8'hFC) && (mpu_wr_byte_q != 8'hF8) && (mpu_wr_byte_q != 8'hF9));
            end
        end
    end

    sio_fifo_m10k #(.WIDTH(8)) u_tx_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (tx_push_ev),
        .wdata       (mpu_wr_byte_q),
        .pop         (tx_pop_ev),
        .rdata       (tx_head),
        .cnt         (tx_cnt_unused),
        .empty       (tx_empty),
        .full        (tx_full)
    );

    // 16-byte M10K RX FIFO.
    logic [7:0] rx_head;
    logic [4:0] rx_cnt_unused;
    logic       rx_empty, rx_full;
    logic       rx_push_ev;
    logic [7:0] rx_push_byte;
    logic [2:0] rx_src;

    always_comb begin
        rx_push_ev   = 1'b0;
        rx_push_byte = 8'hFE;
        rx_src       = 3'd0;
        if (!rx_full && !mpu_normal_wr_cmd && !mpu_normal_wr_data) begin
            if (resp_stg_cnt_q != 2'd0) begin
                rx_push_ev   = 1'b1;
                rx_push_byte = resp_stg_q[0];
                rx_src       = 3'd1;
            end else if (!uart_mode_q && (hexp_q == HEXP_NONE)) begin
                if (all_tracks_done) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = 8'hFC;
                    rx_src       = 3'd2;
                end else if (ovf_req_q) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = 8'hF8;
                    rx_src       = 3'd3;
                end else if (cond_req_q) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = 8'hF9;
                    rx_src       = 3'd4;
                end else if (c2h_req_q) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = 8'hFD;
                    rx_src       = 3'd5;
                end else if (any_trk_req) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = {4'hF, 1'b0, first_trk_req};
                    rx_src       = 3'd6;
                end
            end
        end
    end

    wire rx_pop_ev = mpu_normal_rd_data && !rx_empty;

    sio_fifo_m10k #(.WIDTH(8)) u_rx_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (mpu_reset_cmd),
        .single_mode (1'b0),
        .push        (rx_push_ev),
        .wdata       (rx_push_byte),
        .pop         (rx_pop_ev),
        .rdata       (rx_head),
        .cnt         (rx_cnt_unused),
        .empty       (rx_empty),
        .full        (rx_full)
    );

    wire [7:0] mpu_status_val = {rx_empty, tx_full, 6'b00_0000};
    wire [7:0] mpu_rdata      = awe_mfben ? (io_addr_lsb ? mfben_cmd_q : mfben_data_q) :
                                            (io_addr_lsb ? mpu_status_val : rx_head);

    assign irq9_o    = !awe_mfben && !rx_empty;
    assign iochk_n_o = ~(awe_mfben && (mfben_nmi_q || (io_sel_mpu && io_wr)));

    logic [6:0]  usec_div_q;
    logic [10:0] rc_cnt_q [0:3];
    wire [1:0]   rc_idx_w = usec_div_q[1:0];
    wire         rc_step  = (usec_div_q[6:2] == 5'd0);
    wire [10:0]  rc_cur_w = rc_cnt_q[rc_idx_w];

    function automatic logic [7:0] map_axis(
        input logic [7:0] analog_s8,
        input logic       dig_min,
        input logic       dig_max
    );
        if (analog_s8 != 8'h00) return analog_s8 ^ 8'h80;
        else if (dig_min)       return 8'd0;
        else if (dig_max)       return 8'd255;
        else                    return 8'd128;
    endfunction

    wire [7:0] axis_u0 = map_axis(joy_a0[7:0],  joy0[1], joy0[0]);
    wire [7:0] axis_u1 = map_axis(joy_a0[15:8], joy0[3], joy0[2]);
    wire [7:0] axis_u2 = map_axis(joy_a1[7:0],  joy1[1], joy1[0]);
    wire [7:0] axis_u3 = map_axis(joy_a1[15:8], joy1[3], joy1[2]);

    wire [3:0] game_btns_n    = {~(joy1[5] | joy0[7]), ~(joy1[4] | joy0[6]), ~joy0[5], ~joy0[4]};
    wire [3:0] game_axes_busy = {(rc_cnt_q[3] != 11'd0), (rc_cnt_q[2] != 11'd0),
                                 (rc_cnt_q[1] != 11'd0), (rc_cnt_q[0] != 11'd0)};
    wire [7:0] game_rdata     = {game_btns_n, game_axes_busy};

    // -------------------------------------------------------------------------
    // 3. LM78 Hardware Monitor Stub (0x295 Index / 0x296 Data)
    // -------------------------------------------------------------------------
    logic [7:0] lm78_idx_q;
    logic [7:0] lm78_cfg_q;
    logic [7:0] lm78_fandiv_q;
    logic [7:0] lm78_sba_q;

    (* romstyle = "M10K" *) logic [7:0] lm78_rom [0:255];
    logic [7:0] lm78_rom_q;

    initial begin
        for (int i = 0; i < 256; i = i + 1) lm78_rom[i] = 8'h00;
        lm78_rom[8'h20] = 8'hAF; lm78_rom[8'h21] = 8'h9C;
        lm78_rom[8'h22] = 8'hCE; lm78_rom[8'h23] = 8'hBA;
        lm78_rom[8'h24] = 8'hBC; lm78_rom[8'h25] = 8'h48;
        lm78_rom[8'h26] = 8'h78; lm78_rom[8'h27] = 8'h23;
        lm78_rom[8'h28] = 8'hE1; lm78_rom[8'h29] = 8'hE1;
        lm78_rom[8'h2A] = 8'hFF; lm78_rom[8'h49] = 8'h40;
    end

    always_ff @(posedge clk_cpu) begin
        lm78_rom_q <= lm78_rom[lm78_idx_q];
    end

    wire [7:0] lm78_data_val = (lm78_idx_q == 8'h40) ? lm78_cfg_q    :
                               (lm78_idx_q == 8'h47) ? lm78_fandiv_q :
                               (lm78_idx_q == 8'h48) ? lm78_sba_q    : lm78_rom_q;

    wire [7:0] lm78_rdata = io_addr_lsb ? lm78_data_val : lm78_idx_q;

    always_comb begin
        if (io_sel_mpu)       io_rdata = mpu_rdata;
        else if (io_sel_game) io_rdata = game_rdata;
        else if (io_sel_lm78) io_rdata = lm78_rdata;
        else                  io_rdata = 8'hFF;
    end

    wire [1:0] cur_stat_dlen  = midi_data_len(mpu_wr_byte_q);
    wire [1:0] cur_rstat_dlen = trk_ram_q[9:8];
    wire [7:0] scan_cnt_val   = trk_ram_q[7:0];
    wire       scan_trk_elig  = play_active_q && active_tracks_q[trk_scan_idx_q] &&
                                !trk_ended_q[trk_scan_idx_q] && !trk_wait_q[trk_scan_idx_q] &&
                                !trk_req_q[trk_scan_idx_q];

    always_comb begin
        if (mpu_normal_wr_cmd && !uart_mode_q && (mpu_wr_byte_q[7:3] == 5'b10100))
            trk_raddr_c = mpu_wr_byte_q[2:0];
        else if (trk_scan_busy_q)
            trk_raddr_c = trk_scan_idx_q;
        else if (!mpu_normal_wr_cmd && !mpu_normal_wr_data && (rx_src == 3'd6))
            trk_raddr_c = first_trk_req;
        else
            trk_raddr_c = cur_trk_q;

        trk_we_c    = 1'b0;
        trk_waddr_c = cur_trk_q;
        trk_wdata_c = {trk_ram_q[9:8], cur_next_time_q};

        if (!rst) begin
            if (mpu_normal_wr_cmd) begin
                // Clear sweeps triggered on next cycle via trk_clr_q
            end else if (mpu_normal_wr_data && !uart_mode_q) begin
                case (hexp_q)
                    HEXP_TRK_TIME: if (mpu_wr_byte_q == 8'hF8) begin
                        trk_we_c    = 1'b1;
                        trk_wdata_c = {trk_ram_q[9:8], 8'd240};
                    end
                    HEXP_MIDI_STAT: if (!(!send_only_q && (mpu_wr_byte_q == 8'hFC)) && (mpu_wr_byte_q != 8'hF0)) begin
                        if (mpu_wr_byte_q[7]) begin
                            if (!send_only_q) begin
                                trk_we_c    = 1'b1;
                                trk_wdata_c = {cur_stat_dlen, (cur_stat_dlen == 2'd0) ? cur_next_time_q : trk_ram_q[7:0]};
                            end
                        end else if (!send_only_q && (cur_rstat_dlen <= 2'd1)) begin
                            trk_we_c = 1'b1;
                        end
                    end
                    HEXP_MIDI_DATA: if ((midi_rem_q <= 2'd1) && !send_only_q) begin
                        trk_we_c = 1'b1;
                    end
                    HEXP_SYSEX: if ((mpu_wr_byte_q == 8'hF7) && !send_only_q) begin
                        trk_we_c = 1'b1;
                    end
                    default: ;
                endcase
            end else if (trk_scan_busy_q && trk_scan_ph_q) begin
                trk_waddr_c = trk_scan_idx_q;
                if (trk_clr_q) begin
                    trk_we_c    = 1'b1;
                    trk_wdata_c = {trk_clr_dlen_q ? 2'd2 : trk_ram_q[9:8], 8'd0};
                end else if (scan_trk_elig && (scan_cnt_val != 8'd0)) begin
                    trk_we_c    = 1'b1;
                    trk_wdata_c = {trk_ram_q[9:8], scan_cnt_val - 8'd1};
                end
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (trk_we_c) trk_ram[trk_waddr_c] <= trk_wdata_c;
        trk_ram_q <= trk_ram[trk_raddr_c];
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            mfben_data_q    <= 8'h00;
            mfben_cmd_q     <= 8'h00;
            mfben_nmi_q     <= 1'b0;
            uart_mode_q     <= 1'b0;
            play_active_q   <= 1'b0;
            rec_active_q    <= 1'b0;
            cond_en_q       <= 1'b0;
            c2h_en_q        <= 1'b0;
            tempo_q         <= 8'd100;
            timebase_k_q    <= 4'd5;
            c2h_rate_q      <= 8'd4;
            c2h_cnt_q       <= 8'd4;
            active_tracks_q <= 8'h00;
            trk_req_q       <= 8'h00;
            trk_wait_q      <= 8'h00;
            trk_ended_q     <= 8'h00;
            all_end_sent_q  <= 1'b0;
            trk_scan_busy_q <= 1'b1;
            trk_scan_ph_q   <= 1'b0;
            trk_clr_q       <= 1'b1;
            trk_clr_dlen_q  <= 1'b1;
            trk_scan_idx_q  <= 3'd0;
            resp_load_trk_q <= 1'b0;
            cond_cnt_q      <= 8'd0;
            cond_req_q      <= 1'b0;
            cond_wait_q     <= 1'b0;
            ovf_cnt_q       <= 8'd0;
            ovf_req_q       <= 1'b0;
            c2h_req_q       <= 1'b0;
            dds_pre_q       <= 8'd0;
            dds_half_q      <= 1'b0;
            dds_acc_q       <= 20'd0;
            tempo_pend_q    <= 1'b0;
            hexp_q          <= HEXP_NONE;
            send_only_q     <= 1'b0;
            pending_cmd_q   <= 8'h00;
            cur_trk_q       <= 3'd0;
            cur_next_time_q <= 8'd0;
            midi_rem_q      <= 2'd0;
            resp_stg_q[0]   <= 8'h00;
            resp_stg_q[1]   <= 8'h00;
            resp_stg_cnt_q  <= 2'd0;
            midi_shreg_q    <= 10'h3FF;
            midi_bits_q     <= 4'd0;
            midi_div_q      <= 11'd0;
            midi_busy_q     <= 1'b0;
            usec_div_q      <= 7'd0;
            lm78_idx_q      <= 8'h00;
            lm78_cfg_q      <= 8'h01;
            lm78_fandiv_q   <= 8'h50;
            lm78_sba_q      <= 8'h2D;
            mpu_normal_wr_data <= 1'b0;
            mpu_normal_wr_cmd  <= 1'b0;
            mpu_wr_byte_q      <= 8'h00;
            for (int i = 0; i < 4; i = i + 1) rc_cnt_q[i] <= 11'd0;
        end else begin
            mpu_normal_wr_data <= mpu_wr_data && !awe_mfben;
            mpu_normal_wr_cmd  <= mpu_wr_cmd  && !awe_mfben;
            if (mpu_wr_any && !awe_mfben) mpu_wr_byte_q <= io_wdata;
            resp_load_trk_q <= 1'b0;
            if (resp_load_trk_q) begin
                if (!mpu_normal_wr_cmd && !mpu_normal_wr_data && (rx_src == 3'd1))
                    resp_stg_q[0] <= trk_ram_q[7:0];
                else
                    resp_stg_q[1] <= trk_ram_q[7:0];
            end
            // ---- AWE32 MFBEN Loopback ----
            if (!awe_mfben) begin
                mfben_nmi_q <= 1'b0;
            end else if (mpu_wr_any) begin
                if (io_addr_lsb) mfben_cmd_q  <= io_wdata;
                else             mfben_data_q <= io_wdata;
                mfben_nmi_q <= 1'b1;
            end else if (mpu_rd_any) begin
                mfben_nmi_q <= 1'b0;
            end

            // ---- 31,250-baud MIDI TX Serializer ----
            if (tx_pop_ev) begin
                midi_shreg_q <= {1'b1, tx_head, 1'b0};
                midi_bits_q  <= 4'd10;
                midi_div_q   <= 11'd0;
                midi_busy_q  <= 1'b1;
            end else if (midi_busy_q && pci_ce) begin
                if (midi_div_q >= midi_bit_max) begin
                    midi_div_q   <= 11'd0;
                    midi_shreg_q <= {1'b1, midi_shreg_q[9:1]};
                    if (midi_bits_q == 4'd1) midi_busy_q <= 1'b0;
                    else                     midi_bits_q <= midi_bits_q - 4'd1;
                end else begin
                    midi_div_q <= midi_div_q + 11'd1;
                end
            end

            // ---- Tempo DDS ----
            if (dds_pre_hit) begin
                dds_pre_q  <= 8'd0;
                dds_half_q <= ~dds_half_q;
                dds_acc_q  <= (dds_acc_next >= 21'd1000000) ?
                              (dds_acc_next[19:0] - 20'd1000000) : dds_acc_next[19:0];
            end else begin
                dds_pre_q <= dds_pre_q + 8'd1;
            end
            if (tempo_tick_raw && (mpu_normal_wr_cmd || (mpu_normal_wr_data && !uart_mode_q))) begin
                tempo_pend_q <= 1'b1;
            end

            // ---- Mutually-exclusive MPU-401 control updates ----
            if (mpu_normal_wr_cmd) begin
                if (mpu_wr_byte_q == 8'hFF) begin
                    uart_mode_q     <= 1'b0;
                    play_active_q   <= 1'b0;
                    rec_active_q    <= 1'b0;
                    cond_en_q       <= 1'b0;
                    c2h_en_q        <= 1'b0;
                    tempo_q         <= 8'd100;
                    timebase_k_q    <= 4'd5;
                    active_tracks_q <= 8'h00;
                    trk_req_q       <= 8'h00;
                    trk_wait_q      <= 8'h00;
                    trk_ended_q     <= 8'h00;
                    all_end_sent_q  <= 1'b0;
                    trk_scan_busy_q <= 1'b1;
                    trk_scan_ph_q   <= 1'b0;
                    trk_clr_q       <= 1'b1;
                    trk_clr_dlen_q  <= 1'b0;
                    trk_scan_idx_q  <= 3'd0;
                    cond_cnt_q      <= 8'd0;
                    cond_req_q      <= 1'b0;
                    cond_wait_q     <= 1'b0;
                    ovf_cnt_q       <= 8'd0;
                    ovf_req_q       <= 1'b0;
                    c2h_req_q       <= 1'b0;
                    hexp_q          <= HEXP_NONE;
                    send_only_q     <= 1'b0;
                    resp_stg_q[0]   <= 8'hFE;
                    resp_stg_cnt_q  <= 2'd1;
                end else if (!uart_mode_q) begin
                    resp_stg_q[0]  <= 8'hFE;
                    resp_stg_cnt_q <= 2'd1;
                    if (mpu_wr_byte_q == 8'h3F) begin
                        uart_mode_q     <= 1'b1;
                        play_active_q   <= 1'b0;
                        rec_active_q    <= 1'b0;
                        trk_scan_busy_q <= 1'b0;
                        trk_clr_q       <= 1'b0;
                        hexp_q          <= HEXP_NONE;
                    end else begin
                        case (mpu_wr_byte_q)
                            8'h05: play_active_q <= 1'b0;
                            8'h0A: begin
                                play_active_q   <= 1'b1;
                                trk_ended_q     <= 8'h00;
                                trk_wait_q      <= 8'h00;
                                trk_req_q       <= active_tracks_q;
                                all_end_sent_q  <= 1'b0;
                                trk_scan_busy_q <= 1'b1;
                                trk_scan_ph_q   <= 1'b0;
                                trk_clr_q       <= 1'b1;
                                trk_clr_dlen_q  <= 1'b0;
                                trk_scan_idx_q  <= 3'd0;
                                cond_wait_q     <= 1'b0;
                                cond_req_q      <= cond_en_q;
                                cond_cnt_q      <= 8'd0;
                            end
                            8'h0B: play_active_q <= 1'b1;
                            8'h22: begin rec_active_q <= 1'b1; ovf_cnt_q <= 8'd0; end
                            8'h11, 8'h12: rec_active_q <= 1'b0;
                            8'h8E: cond_en_q <= 1'b0;
                            8'h8F: cond_en_q <= 1'b1;
                            8'h94: c2h_en_q  <= 1'b0;
                            8'h95: begin c2h_en_q <= 1'b1; c2h_cnt_q <= (c2h_rate_q == 8'd0) ? 8'd1 : c2h_rate_q; end
                            8'hA0, 8'hA1, 8'hA2, 8'hA3,
                            8'hA4, 8'hA5, 8'hA6, 8'hA7: begin
                                resp_load_trk_q <= 1'b1;
                                resp_stg_cnt_q  <= 2'd2;
                            end
                            8'hAB: begin resp_stg_q[1] <= ovf_cnt_q; resp_stg_cnt_q <= 2'd2; ovf_cnt_q <= 8'd0; end
                            8'hAC: begin resp_stg_q[1] <= 8'h15;     resp_stg_cnt_q <= 2'd2; end
                            8'hAD: begin resp_stg_q[1] <= 8'h01;     resp_stg_cnt_q <= 2'd2; end
                            8'hAF: begin resp_stg_q[1] <= tempo_q;   resp_stg_cnt_q <= 2'd2; end
                            8'hB8: begin
                                cond_cnt_q      <= 8'd0;
                                trk_scan_busy_q <= 1'b1;
                                trk_scan_ph_q   <= 1'b0;
                                trk_clr_q       <= 1'b1;
                                trk_clr_dlen_q  <= 1'b0;
                                trk_scan_idx_q  <= 3'd0;
                            end
                            8'hBA: ovf_cnt_q <= 8'd0;
                            8'hD0, 8'hD1, 8'hD2, 8'hD3,
                            8'hD4, 8'hD5, 8'hD6, 8'hD7: begin
                                cur_trk_q   <= mpu_wr_byte_q[2:0];
                                send_only_q <= 1'b1;
                                hexp_q      <= HEXP_MIDI_STAT;
                            end
                            8'hDF: begin send_only_q <= 1'b1; hexp_q <= HEXP_SYSEX; end
                            8'hE0, 8'hE1, 8'hE2, 8'hE4, 8'hE6,
                            8'hE7, 8'hEC, 8'hED, 8'hEE, 8'hEF: begin
                                pending_cmd_q <= mpu_wr_byte_q;
                                hexp_q        <= HEXP_CMD_PARAM;
                            end
                            default: ;
                        endcase
                        if ((mpu_wr_byte_q >= 8'hC2) && (mpu_wr_byte_q <= 8'hC8))
                            timebase_k_q <= mpu_wr_byte_q[3:0];
                    end
                end
            end else if (mpu_normal_wr_data && !uart_mode_q) begin
                case (hexp_q)
                    HEXP_CMD_PARAM: begin
                        case (pending_cmd_q)
                            8'hE0: tempo_q         <= (mpu_wr_byte_q == 8'd0) ? 8'd8 : mpu_wr_byte_q;
                            8'hE7: c2h_rate_q      <= mpu_wr_byte_q;
                            8'hEC: active_tracks_q <= mpu_wr_byte_q;
                            default: ;
                        endcase
                        hexp_q <= HEXP_NONE;
                    end
                    HEXP_TRK_TIME: begin
                        if (mpu_wr_byte_q == 8'hF8) begin
                            trk_wait_q[cur_trk_q] <= 1'b0;
                            hexp_q                <= HEXP_NONE;
                        end else if (mpu_wr_byte_q == 8'hFC) begin
                            trk_ended_q[cur_trk_q] <= 1'b1;
                            trk_wait_q[cur_trk_q]  <= 1'b0;
                            hexp_q                 <= HEXP_NONE;
                        end else begin
                            cur_next_time_q <= mpu_wr_byte_q;
                            send_only_q     <= 1'b0;
                            hexp_q          <= HEXP_MIDI_STAT;
                        end
                    end
                    HEXP_MIDI_STAT: begin
                        if (!send_only_q && (mpu_wr_byte_q == 8'hFC)) begin
                            trk_ended_q[cur_trk_q] <= 1'b1;
                            trk_wait_q[cur_trk_q]  <= 1'b0;
                            hexp_q                 <= HEXP_NONE;
                        end else if (mpu_wr_byte_q == 8'hF0) begin
                            hexp_q <= HEXP_SYSEX;
                        end else if (mpu_wr_byte_q[7]) begin
                            if (cur_stat_dlen == 2'd0) begin
                                if (!send_only_q) begin
                                    trk_wait_q[cur_trk_q] <= 1'b0;
                                    if (cur_next_time_q == 8'd0) trk_req_q[cur_trk_q] <= 1'b1;
                                end
                                hexp_q <= HEXP_NONE;
                            end else begin
                                midi_rem_q <= cur_stat_dlen;
                                hexp_q     <= HEXP_MIDI_DATA;
                            end
                        end else if (!send_only_q) begin
                            if (cur_rstat_dlen <= 2'd1) begin
                                trk_wait_q[cur_trk_q] <= 1'b0;
                                if (cur_next_time_q == 8'd0) trk_req_q[cur_trk_q] <= 1'b1;
                                hexp_q <= HEXP_NONE;
                            end else begin
                                midi_rem_q <= cur_rstat_dlen - 2'd1;
                                hexp_q     <= HEXP_MIDI_DATA;
                            end
                        end else begin
                            hexp_q <= HEXP_NONE;
                        end
                    end
                    HEXP_MIDI_DATA: begin
                        if (midi_rem_q <= 2'd1) begin
                            if (!send_only_q) begin
                                trk_wait_q[cur_trk_q] <= 1'b0;
                                if (cur_next_time_q == 8'd0) trk_req_q[cur_trk_q] <= 1'b1;
                            end
                            hexp_q <= HEXP_NONE;
                        end else begin
                            midi_rem_q <= midi_rem_q - 2'd1;
                        end
                    end
                    HEXP_COND_TIME: begin
                        if (mpu_wr_byte_q == 8'hF8) begin
                            cond_cnt_q  <= 8'd240;
                            cond_wait_q <= 1'b0;
                            hexp_q      <= HEXP_NONE;
                        end else if (mpu_wr_byte_q == 8'hFC) begin
                            cond_en_q   <= 1'b0;
                            cond_wait_q <= 1'b0;
                            hexp_q      <= HEXP_NONE;
                        end else begin
                            cur_next_time_q <= mpu_wr_byte_q;
                            hexp_q          <= HEXP_COND_CMD;
                        end
                    end
                    HEXP_COND_CMD: begin
                        if (mpu_wr_byte_q == 8'hFC) begin
                            cond_en_q   <= 1'b0;
                            cond_wait_q <= 1'b0;
                            hexp_q      <= HEXP_NONE;
                        end else if (mpu_wr_byte_q == 8'hE0) begin
                            pending_cmd_q <= 8'hE0;
                            cond_cnt_q    <= cur_next_time_q;
                            cond_wait_q   <= 1'b0;
                            hexp_q        <= HEXP_CMD_PARAM;
                        end else begin
                            cond_cnt_q  <= cur_next_time_q;
                            cond_wait_q <= 1'b0;
                            hexp_q      <= HEXP_NONE;
                        end
                    end
                    HEXP_SYSEX: begin
                        if (mpu_wr_byte_q == 8'hF7) begin
                            if (!send_only_q) begin
                                trk_wait_q[cur_trk_q] <= 1'b0;
                            end
                            hexp_q <= HEXP_NONE;
                        end
                    end
                    default: ;
                endcase
            end else begin
                // RX FIFO dispatch state updates.
                case (rx_src)
                    3'd1: begin
                        if (!resp_load_trk_q) resp_stg_q[0] <= resp_stg_q[1];
                        resp_stg_cnt_q <= resp_stg_cnt_q - 2'd1;
                    end
                    3'd2: begin all_end_sent_q <= 1'b1; play_active_q <= 1'b0; end
                    3'd3: ovf_req_q <= 1'b0;
                    3'd4: begin cond_req_q <= 1'b0; cond_wait_q <= 1'b1; hexp_q <= HEXP_COND_TIME; end
                    3'd5: c2h_req_q <= 1'b0;
                    3'd6: begin
                        trk_req_q[first_trk_req]  <= 1'b0;
                        trk_wait_q[first_trk_req] <= 1'b1;
                        cur_trk_q                 <= first_trk_req;
                        hexp_q                    <= HEXP_TRK_TIME;
                    end
                    default: ;
                endcase

                // Serialized 1-subtractor play-track M10K scanner (2 phases x 8 tracks = 16 cycles).
                if (trk_scan_busy_q) begin
                    if (!trk_scan_ph_q) begin
                        trk_scan_ph_q <= 1'b1;
                    end else begin
                        trk_scan_ph_q <= 1'b0;
                        if (!trk_clr_q && scan_trk_elig && (scan_cnt_val == 8'd0)) begin
                            trk_req_q[trk_scan_idx_q] <= 1'b1;
                        end
                        if (trk_scan_idx_q == 3'd7) begin
                            trk_scan_busy_q <= 1'b0;
                            trk_clr_q       <= 1'b0;
                            trk_clr_dlen_q  <= 1'b0;
                        end else begin
                            trk_scan_idx_q <= trk_scan_idx_q + 3'd1;
                        end
                    end
                end

                tempo_pend_q <= 1'b0;
                if (tempo_tick && !uart_mode_q) begin
                    if (c2h_en_q) begin
                        if (c2h_cnt_q <= 8'd1) begin
                            c2h_cnt_q <= (c2h_rate_q == 8'd0) ? 8'd1 : c2h_rate_q;
                            c2h_req_q <= 1'b1;
                        end else begin
                            c2h_cnt_q <= c2h_cnt_q - 8'd1;
                        end
                    end
                    if (play_active_q) begin
                        if (cond_en_q && !cond_wait_q && !cond_req_q) begin
                            if (cond_cnt_q == 8'd0) cond_req_q <= 1'b1;
                            else                    cond_cnt_q <= cond_cnt_q - 8'd1;
                        end
                        trk_scan_busy_q <= 1'b1;
                        trk_scan_ph_q   <= 1'b0;
                        trk_clr_q       <= 1'b0;
                        trk_scan_idx_q  <= 3'd0;
                    end
                    if (rec_active_q) begin
                        if (ovf_cnt_q == 8'd239) begin
                            ovf_cnt_q <= 8'd0;
                            ovf_req_q <= 1'b1;
                        end else begin
                            ovf_cnt_q <= ovf_cnt_q + 8'd1;
                        end
                    end
                end
            end

            // ---- Dual Gameport (0x201) Microsecond One-Shots ----
            usec_div_q <= (usec_div_q >= usec_div_max) ? 7'd0 : (usec_div_q + 7'd1);
            if (pci_ce && io_sel_game && io_wr) begin
                rc_cnt_q[0] <= 11'd24 + {1'b0, axis_u0, 2'b00};
                rc_cnt_q[1] <= 11'd24 + {1'b0, axis_u1, 2'b00};
                rc_cnt_q[2] <= 11'd24 + {1'b0, axis_u2, 2'b00};
                rc_cnt_q[3] <= 11'd24 + {1'b0, axis_u3, 2'b00};
            end else if (rc_step && (rc_cur_w != 11'd0)) begin
                rc_cnt_q[rc_idx_w] <= rc_cur_w - 11'd1;
            end

            // ---- LM78 Hardware Monitor Stub (0x295/0x296) ----
            if (pci_ce && io_sel_lm78 && io_wr) begin
                if (!io_addr_lsb) begin
                    lm78_idx_q <= io_wdata;
                end else begin
                    case (lm78_idx_q)
                        8'h40: lm78_cfg_q    <= io_wdata[7] ? 8'h01 : io_wdata;
                        8'h47: lm78_fandiv_q <= io_wdata;
                        8'h48: lm78_sba_q    <= io_wdata;
                        default: ;
                    endcase
                end
            end
        end
    end

endmodule
