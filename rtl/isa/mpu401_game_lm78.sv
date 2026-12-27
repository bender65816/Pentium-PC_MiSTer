// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Intelligent-mode Roland MPU-401 (0x330/0x331, IRQ9, M10K FIFOs) + AWE32 MFBEN,
// Dual Gameport (0x201), and LM78 Hardware Monitor Stub (0x295/0x296).
// Reference: Roland MPU-401 Technical Reference, Creative AWE32 Dev Info,
//            IBM PC Game Control Adapter Tech Ref, National Semiconductor LM78 Datasheet.

module mpu401_game_lm78 #(
    parameter bit USE_MLAB = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic [2:0]  cfg_cpu_freq,
    input  logic        cfg_pci_div3,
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
    input  logic        midi_rxd,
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
    logic [8:0]  dds_pre_max;
    logic [6:0]  usec_div_max;
    logic        dds_half_q;

    always_comb begin
        case (cfg_cpu_freq)
            3'd0: begin //  80 MHz clk_cpu / 40.00 or 26.67 MHz pci_ce
                midi_bit_max = cfg_pci_div3 ? 11'd852  : 11'd1279;
                dds_pre_max  = 9'd199;
                usec_div_max = 7'd79;
            end
            3'd1: begin //  85 MHz clk_cpu / 42.50 or 28.33 MHz pci_ce
                midi_bit_max = cfg_pci_div3 ? 11'd906  : 11'd1359;
                dds_pre_max  = dds_half_q   ? 9'd212   : 9'd211;
                usec_div_max = 7'd84;
            end
            3'd2: begin //  90 MHz clk_cpu / 30.00 MHz pci_ce
                midi_bit_max = 11'd959;
                dds_pre_max  = 9'd224;
                usec_div_max = 7'd89;
            end
            3'd4: begin // 110 MHz clk_cpu / 36.67 MHz pci_ce
                midi_bit_max = 11'd1172;
                dds_pre_max  = 9'd274;
                usec_div_max = 7'd109;
            end
            3'd5: begin // 120 MHz clk_cpu / 40.00 MHz pci_ce
                midi_bit_max = 11'd1279;
                dds_pre_max  = 9'd299;
                usec_div_max = 7'd119;
            end
            3'd6: begin //  95 MHz clk_cpu / 31.67 MHz pci_ce
                midi_bit_max = 11'd1012;
                dds_pre_max  = dds_half_q ? 9'd237 : 9'd236;
                usec_div_max = 7'd94;
            end
            3'd7: begin // 105 MHz clk_cpu / 35.00 MHz pci_ce
                midi_bit_max = 11'd1119;
                dds_pre_max  = dds_half_q ? 9'd262 : 9'd261;
                usec_div_max = 7'd104;
            end
            default: begin // 100 MHz clk_cpu / 33.33 MHz pci_ce
                midi_bit_max = 11'd1066;
                dds_pre_max  = 9'd249;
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

    // 8 play tracks in reset-free 8x10 RAM ({dlen[1:0], cnt[7:0]}) + conductor + overflow.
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

    // DSP-backed 192-PPQN tempo DDS: exact 400 kHz prescaler on clk_cpu, acc mod 1,000,000.
    logic [8:0]  dds_pre_q;
    logic [19:0] dds_acc_q;
    logic        tempo_pend_q;
    logic [10:0] tempo_x_k_q;

    // DSP-backed tempo_q * timebase_k_q (registered into tempo_x_k_q).
    (* multstyle = "dsp" *) wire [11:0] tempo_mul_w = tempo_q * timebase_k_q;
    wire [10:0] tempo_x_k = tempo_x_k_q;

    wire        dds_pre_hit    = (dds_pre_q >= dds_pre_max);
    wire [20:0] dds_acc_next   = {1'b0, dds_acc_q} + {10'd0, tempo_x_k};
    wire [20:0] dds_acc_sub    = dds_acc_next - 21'd1000000;
    wire        dds_acc_ovf    = ~dds_acc_sub[20];
    wire        tempo_tick_raw = dds_pre_hit && dds_acc_ovf;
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

    mpu_hexp_e   hexp_q;
    logic       send_only_q;     // 1 = 0xD0..0xD7/0xDF direct send (does not re-arm track counter)
    logic [7:0] pending_cmd_q;
    logic [2:0] cur_trk_q;
    logic [7:0] cur_next_time_q;
    logic [1:0] midi_rem_q;

    logic [7:0] resp_stg_q [0:1];
    logic [1:0] resp_stg_cnt_q;

    // 31,250-baud 8N1 MIDI TX shift register & RX deserializer.
    logic [9:0]  midi_shreg_q;
    logic [3:0]  midi_bits_q;
    logic [10:0] midi_div_q;
    logic        midi_busy_q;

    logic        midi_rx_meta1_q, midi_rx_meta2_q;
    logic [7:0]  mrx_shreg_q;
    logic [7:0]  mrx_byte_q;
    logic [3:0]  mrx_bits_q;
    logic [10:0] mrx_div_q;
    logic        mrx_pend_q;
    logic        mrx_sysex_q;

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

    sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_tx_fifo (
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
                end else if (mrx_pend_q) begin
                    rx_push_ev   = 1'b1;
                    rx_push_byte = mrx_byte_q;
                    rx_src       = 3'd7;
                end
            end else if (uart_mode_q && mrx_pend_q) begin
                rx_push_ev   = 1'b1;
                rx_push_byte = mrx_byte_q;
                rx_src       = 3'd7;
            end
        end
    end

    wire rx_pop_ev = mpu_normal_rd_data && !rx_empty;

    sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_rx_fifo (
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
    logic [3:0]  rc_busy_q;
    logic [2:0]  rc_load_q;
    wire [1:0]   rc_idx_w      = usec_div_q[1:0];
    wire         rc_step       = (usec_div_q[6:2] == 5'd0);
    wire [10:0]  rc_cur_w      = rc_cnt_q[rc_idx_w];
    wire [1:0]   rc_load_idx_w = rc_load_q[1:0];

    logic [7:0]  rc_an_mux;
    logic        rc_dmin_mux, rc_dmax_mux;
    always_comb begin
        case (rc_load_idx_w)
            2'd0:    begin rc_an_mux = joy_a0[7:0];  rc_dmin_mux = joy0[1]; rc_dmax_mux = joy0[0]; end
            2'd1:    begin rc_an_mux = joy_a0[15:8]; rc_dmin_mux = joy0[3]; rc_dmax_mux = joy0[2]; end
            2'd2:    begin rc_an_mux = joy_a1[7:0];  rc_dmin_mux = joy1[1]; rc_dmax_mux = joy1[0]; end
            default: begin rc_an_mux = joy_a1[15:8]; rc_dmin_mux = joy1[3]; rc_dmax_mux = joy1[2]; end
        endcase
    end

    wire [7:0]  axis_u_mux   = (rc_an_mux != 8'h00) ? (rc_an_mux ^ 8'h80) :
                               rc_dmin_mux ? 8'd0 : (rc_dmax_mux ? 8'd255 : 8'd128);
    wire [10:0] rc_load_val  = {({1'b0, axis_u_mux} + 9'd6), 2'b00};

    wire [3:0] game_btns_n    = {~(joy1[5] | joy0[7]), ~(joy1[4] | joy0[6]), ~joy0[5], ~joy0[4]};
    wire [7:0] game_rdata     = {game_btns_n, rc_busy_q};

    // -------------------------------------------------------------------------
    // 3. LM78 Hardware Monitor Stub (0x295/0x296) + MPU-401 Command Decode ROM
    //    Shared 512x8 True-Dual-Port M10K (1 M10K total: 0..255 LM78, 256..511 MPU)
    // -------------------------------------------------------------------------
    logic [7:0] lm78_idx_q;
    logic [7:0] lm78_cfg_q;
    logic [7:0] lm78_fandiv_q;
    logic [7:0] lm78_sba_q;

    localparam logic [4:0]
        MC_NONE  = 5'd0,  MC_FF    = 5'd1,  MC_3F    = 5'd2,  MC_05    = 5'd3,
        MC_0A    = 5'd4,  MC_0B    = 5'd5,  MC_22    = 5'd6,  MC_REC0  = 5'd7,
        MC_8E    = 5'd8,  MC_8F    = 5'd9,  MC_94    = 5'd10, MC_95    = 5'd11,
        MC_A0A7  = 5'd12, MC_AB    = 5'd13, MC_AC    = 5'd14, MC_AD    = 5'd15,
        MC_AF    = 5'd16, MC_B8    = 5'd17, MC_BA    = 5'd18, MC_D0D7  = 5'd19,
        MC_DF    = 5'd20, MC_PARAM = 5'd21, MC_TB    = 5'd22;

    function automatic logic [7:0] mpu_cmd_rom_fn(input logic [7:0] b);
        logic [4:0] act;
        logic       clr_t;
        act   = MC_NONE;
        clr_t = 1'b0;
        case (b)
            8'hFF: begin act = MC_FF; clr_t = 1'b1; end
            8'h3F: act = MC_3F;
            8'h05: act = MC_05;
            8'h0A: begin act = MC_0A; clr_t = 1'b1; end
            8'h0B: act = MC_0B;
            8'h22: act = MC_22;
            8'h11, 8'h12: act = MC_REC0;
            8'h8E: act = MC_8E;
            8'h8F: act = MC_8F;
            8'h94: act = MC_94;
            8'h95: act = MC_95;
            8'hA0, 8'hA1, 8'hA2, 8'hA3,
            8'hA4, 8'hA5, 8'hA6, 8'hA7: act = MC_A0A7;
            8'hAB: act = MC_AB;
            8'hAC: act = MC_AC;
            8'hAD: act = MC_AD;
            8'hAF: act = MC_AF;
            8'hB8: begin act = MC_B8; clr_t = 1'b1; end
            8'hBA: act = MC_BA;
            8'hD0, 8'hD1, 8'hD2, 8'hD3,
            8'hD4, 8'hD5, 8'hD6, 8'hD7: act = MC_D0D7;
            8'hDF: act = MC_DF;
            8'hE0, 8'hE1, 8'hE2, 8'hE4, 8'hE6,
            8'hE7, 8'hEC, 8'hED, 8'hEE, 8'hEF: act = MC_PARAM;
            default: if ((b >= 8'hC2) && (b <= 8'hC8)) act = MC_TB;
        endcase
        return {2'b00, clr_t, act};
    endfunction

    logic [7:0] lm78_rom_q, mpu_cmd_dec_q;

    generate
        if (!USE_MLAB) begin : gen_mpu_lm78_rom
            (* romstyle = "M10K" *) logic [7:0] mpu_lm78_rom [0:511];
            initial begin
                for (int i = 0; i < 256; i = i + 1) mpu_lm78_rom[i] = 8'h00;
                mpu_lm78_rom[9'h020] = 8'hAF; mpu_lm78_rom[9'h021] = 8'h9C;
                mpu_lm78_rom[9'h022] = 8'hCE; mpu_lm78_rom[9'h023] = 8'hBA;
                mpu_lm78_rom[9'h024] = 8'hBC; mpu_lm78_rom[9'h025] = 8'h48;
                mpu_lm78_rom[9'h026] = 8'h78; mpu_lm78_rom[9'h027] = 8'h23;
                mpu_lm78_rom[9'h028] = 8'hE1; mpu_lm78_rom[9'h029] = 8'hE1;
                mpu_lm78_rom[9'h02A] = 8'hFF; mpu_lm78_rom[9'h049] = 8'h40;
                for (int i = 0; i < 256; i = i + 1) mpu_lm78_rom[{1'b1, i[7:0]}] = mpu_cmd_rom_fn(i[7:0]);
            end
            always_ff @(posedge clk_cpu) begin
                lm78_rom_q    <= mpu_lm78_rom[{1'b0, lm78_idx_q}];
                mpu_cmd_dec_q <= mpu_lm78_rom[{1'b1, io_wdata}];
            end
        end else begin : gen_mpu_only_rom
            (* romstyle = "M10K" *) logic [7:0] mpu_only_rom [0:255];
            initial begin
                for (int i = 0; i < 256; i = i + 1) mpu_only_rom[i] = mpu_cmd_rom_fn(i[7:0]);
            end
            assign lm78_rom_q = 8'hFF;
            always_ff @(posedge clk_cpu) begin
                mpu_cmd_dec_q <= mpu_only_rom[io_wdata];
            end
        end
    endgenerate

    wire [4:0] mpu_cmd_act = mpu_cmd_dec_q[4:0];
    wire       mpu_cmd_clr = mpu_cmd_dec_q[5];

    wire [7:0] lm78_data_val = (lm78_idx_q == 8'h40) ? lm78_cfg_q    :
                               (lm78_idx_q == 8'h47) ? lm78_fandiv_q :
                               (lm78_idx_q == 8'h48) ? lm78_sba_q    : lm78_rom_q;

    wire [7:0] lm78_rdata = io_addr_lsb ? lm78_data_val : lm78_idx_q;

    always_comb begin
        if (io_sel_mpu)                      io_rdata = mpu_rdata;
        else if (io_sel_game)                io_rdata = game_rdata;
        else if (!USE_MLAB && io_sel_lm78)   io_rdata = lm78_rdata;
        else                                 io_rdata = 8'hFF;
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

    generate
        if (!USE_MLAB) begin : gen_trk_m10k
            (* ramstyle = "M10K" *) logic [9:0] trk_ram [0:7];
            always_ff @(posedge clk_cpu) begin
                if (trk_we_c) trk_ram[trk_waddr_c] <= trk_wdata_c;
                trk_ram_q <= trk_ram[trk_raddr_c];
            end
        end else begin : gen_trk_mlab
            (* ramstyle = "MLAB, no_rw_check" *) logic [9:0] trk_ram [0:7];
            logic       trk_wp_q;
            logic [2:0] trk_wa_q;
            logic [9:0] trk_wd_q;

            always_ff @(posedge clk_cpu) begin
                if (trk_wp_q) trk_ram[trk_wa_q] <= trk_wd_q;
                if (trk_we_c) begin
                    trk_wa_q <= trk_waddr_c;
                    trk_wd_q <= trk_wdata_c;
                end
                trk_ram_q <= (trk_we_c && (trk_waddr_c == trk_raddr_c)) ? trk_wdata_c :
                             (trk_wp_q && (trk_wa_q    == trk_raddr_c)) ? trk_wd_q    :
                                                                          trk_ram[trk_raddr_c];
            end

            always_ff @(posedge clk_cpu) begin
                if (rst) trk_wp_q <= 1'b0;
                else     trk_wp_q <= trk_we_c;
            end
        end
    endgenerate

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
            dds_pre_q       <= 9'd0;
            dds_half_q      <= 1'b0;
            dds_acc_q       <= 20'd0;
            tempo_pend_q    <= 1'b0;
            tempo_x_k_q     <= 11'd500;
            hexp_q          <= HEXP_NONE;
            send_only_q     <= 1'b0;
            cur_trk_q       <= 3'd0;
            midi_rem_q      <= 2'd0;
            resp_stg_cnt_q  <= 2'd0;
            midi_shreg_q    <= 10'h3FF;
            midi_bits_q     <= 4'd0;
            midi_div_q      <= 11'd0;
            midi_busy_q     <= 1'b0;
            midi_rx_meta1_q <= 1'b1;
            midi_rx_meta2_q <= 1'b1;
            mrx_shreg_q     <= 8'h00;
            mrx_byte_q      <= 8'h00;
            mrx_bits_q      <= 4'd0;
            mrx_div_q       <= 11'd0;
            mrx_pend_q      <= 1'b0;
            mrx_sysex_q     <= 1'b0;
            usec_div_q      <= 7'd0;
            lm78_idx_q      <= 8'h00;
            lm78_cfg_q      <= 8'h01;
            lm78_fandiv_q   <= 8'h50;
            lm78_sba_q      <= 8'h2D;
            mpu_normal_wr_data <= 1'b0;
            mpu_normal_wr_cmd  <= 1'b0;
            rc_busy_q          <= 4'h0;
            rc_load_q          <= 3'd0;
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

            // ---- 31,250-baud MIDI RX Deserializer ----
            midi_rx_meta1_q <= midi_rxd;
            midi_rx_meta2_q <= midi_rx_meta1_q;
            if (mpu_reset_cmd) begin
                mrx_pend_q  <= 1'b0;
                mrx_sysex_q <= 1'b0;
            end else if (rx_push_ev && (rx_src == 3'd7)) begin
                mrx_pend_q <= 1'b0;
            end
            if (mrx_bits_q == 4'd0) begin
                if (!midi_rx_meta2_q) begin
                    mrx_bits_q <= 4'd1;
                    mrx_div_q  <= {1'b0, midi_bit_max[10:1]};
                end
            end else if (pci_ce) begin
                if (mrx_div_q != 11'd0) begin
                    mrx_div_q <= mrx_div_q - 11'd1;
                end else begin
                    mrx_div_q <= midi_bit_max;
                    if (mrx_bits_q == 4'd1) begin
                        mrx_bits_q <= midi_rx_meta2_q ? 4'd0 : 4'd2;
                    end else if (mrx_bits_q <= 4'd9) begin
                        mrx_shreg_q <= {midi_rx_meta2_q, mrx_shreg_q[7:1]};
                        mrx_bits_q  <= mrx_bits_q + 4'd1;
                    end else begin
                        mrx_bits_q <= 4'd0;
                        if (midi_rx_meta2_q && !mpu_reset_cmd) begin
                            if (mrx_shreg_q == 8'hF0) begin
                                mrx_sysex_q <= 1'b1;
                            end else if (mrx_shreg_q[7] && (mrx_shreg_q < 8'hF8)) begin
                                mrx_sysex_q <= 1'b0;
                            end
                            if (uart_mode_q || rec_active_q || mrx_sysex_q || (mrx_shreg_q == 8'hF0)) begin
                                mrx_byte_q <= mrx_shreg_q;
                                mrx_pend_q <= 1'b1;
                            end
                        end
                    end
                end
            end

            // ---- Tempo DDS ----
            tempo_x_k_q <= tempo_mul_w[10:0];
            if (dds_pre_hit) begin
                dds_pre_q  <= 9'd0;
                dds_half_q <= ~dds_half_q;
                dds_acc_q  <= dds_acc_ovf ? dds_acc_sub[19:0] : dds_acc_next[19:0];
            end else begin
                dds_pre_q <= dds_pre_q + 9'd1;
            end
            if (tempo_tick_raw && (mpu_normal_wr_cmd || (mpu_normal_wr_data && !uart_mode_q))) begin
                tempo_pend_q <= 1'b1;
            end

            // ---- Mutually-exclusive MPU-401 control updates (pre-decoded via mpu_lm78_rom) ----
            if (mpu_normal_wr_cmd) begin
                if (mpu_cmd_clr && (!uart_mode_q || (mpu_cmd_act == MC_FF))) begin
                    trk_scan_busy_q <= 1'b1;
                    trk_scan_ph_q   <= 1'b0;
                    trk_clr_q       <= 1'b1;
                    trk_clr_dlen_q  <= 1'b0;
                    trk_scan_idx_q  <= 3'd0;
                end
                if (mpu_cmd_act == MC_FF) begin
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
                    case (mpu_cmd_act)
                        MC_3F: begin
                            uart_mode_q     <= 1'b1;
                            play_active_q   <= 1'b0;
                            rec_active_q    <= 1'b0;
                            trk_scan_busy_q <= 1'b0;
                            trk_clr_q       <= 1'b0;
                            hexp_q          <= HEXP_NONE;
                        end
                        MC_05: play_active_q <= 1'b0;
                        MC_0A: begin
                            play_active_q  <= 1'b1;
                            trk_ended_q    <= 8'h00;
                            trk_wait_q     <= 8'h00;
                            trk_req_q      <= active_tracks_q;
                            all_end_sent_q <= 1'b0;
                            cond_wait_q    <= 1'b0;
                            cond_req_q     <= cond_en_q;
                            cond_cnt_q     <= 8'd0;
                        end
                        MC_0B:   play_active_q <= 1'b1;
                        MC_22:   begin rec_active_q <= 1'b1; ovf_cnt_q <= 8'd0; end
                        MC_REC0: rec_active_q <= 1'b0;
                        MC_8E:   cond_en_q <= 1'b0;
                        MC_8F:   cond_en_q <= 1'b1;
                        MC_94:   c2h_en_q  <= 1'b0;
                        MC_95:   begin c2h_en_q <= 1'b1; c2h_cnt_q <= (c2h_rate_q == 8'd0) ? 8'd1 : c2h_rate_q; end
                        MC_A0A7: begin resp_load_trk_q <= 1'b1; resp_stg_cnt_q <= 2'd2; end
                        MC_AB:   begin resp_stg_q[1] <= ovf_cnt_q; resp_stg_cnt_q <= 2'd2; ovf_cnt_q <= 8'd0; end
                        MC_AC:   begin resp_stg_q[1] <= 8'h15;     resp_stg_cnt_q <= 2'd2; end
                        MC_AD:   begin resp_stg_q[1] <= 8'h01;     resp_stg_cnt_q <= 2'd2; end
                        MC_AF:   begin resp_stg_q[1] <= tempo_q;   resp_stg_cnt_q <= 2'd2; end
                        MC_B8:   cond_cnt_q <= 8'd0;
                        MC_BA:   ovf_cnt_q  <= 8'd0;
                        MC_D0D7: begin cur_trk_q <= mpu_wr_byte_q[2:0]; send_only_q <= 1'b1; hexp_q <= HEXP_MIDI_STAT; end
                        MC_DF:   begin send_only_q <= 1'b1; hexp_q <= HEXP_SYSEX; end
                        MC_PARAM: begin pending_cmd_q <= mpu_wr_byte_q; hexp_q <= HEXP_CMD_PARAM; end
                        MC_TB:   timebase_k_q <= mpu_wr_byte_q[3:0];
                        default: ;
                    endcase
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

            // ---- Dual Gameport (0x201) Microsecond One-Shots (serialized 4-cycle load) ----
            usec_div_q <= (usec_div_q >= usec_div_max) ? 7'd0 : (usec_div_q + 7'd1);
            if (pci_ce && io_sel_game && io_wr) begin
                rc_load_q <= 3'd4;
                rc_busy_q <= 4'hF;
            end else if (rc_load_q != 3'd0) begin
                rc_cnt_q[rc_load_idx_w] <= rc_load_val;
                rc_load_q               <= rc_load_q - 3'd1;
            end else if (rc_step && rc_busy_q[rc_idx_w]) begin
                if (rc_cur_w <= 11'd1) begin
                    rc_cnt_q[rc_idx_w]  <= 11'd0;
                    rc_busy_q[rc_idx_w] <= 1'b0;
                end else begin
                    rc_cnt_q[rc_idx_w] <= rc_cur_w - 11'd1;
                end
            end

            // ---- LM78 Hardware Monitor Stub (0x295/0x296) ----
            if (!USE_MLAB && pci_ce && io_sel_lm78 && io_wr) begin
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
