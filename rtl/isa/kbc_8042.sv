// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// IBM 8042 PS/2 Keyboard & Microsoft IntelliMouse (ImPS/2 / ImExPS/2) Controller (LDN 5).
// Uses 2 reset-free M10K FIFOs (KBD + AUX) and 1 M10K Set-2->Set-1 translation ROM.
// Reference: IBM PS/2 Technical Reference, Winbond W83977TF Datasheet,
//            and Microsoft IntelliMouse PS/2 Extensions Specification.

module kbc_8042 (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic        io_sel_data,   // 0x60 (default)
    input  logic        io_sel_cmd,    // 0x64 (default)
    input  logic        io_rd,
    input  logic        io_wr,
    input  logic [7:0]  io_wdata,
    output logic [7:0]  io_rdata,
    output logic        irq1_o,
    output logic        irq12_o,
    input  logic        a20_state_i,
    output logic        kbc_a20_gate,
    output logic        kbc_a20_we,
    output logic        kbc_rc_pulse,
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse,
    input  logic [15:0] ps2_mouse_ext
);

    logic [7:0] ccb_q;
    logic [7:0] out_port_q;
    logic       status_a2_q;
    logic       obf_q;
    logic       auxb_q;
    logic [7:0] out_data_q;
    logic       kbc_a20_we_q;
    logic       kbc_rc_pulse_q;

    typedef enum logic [2:0] {
        PEND_NONE     = 3'd0,
        PEND_WR_CCB   = 3'd1,
        PEND_WR_RAM   = 3'd2,
        PEND_WR_OUTP  = 3'd3,
        PEND_WR_KBD_O = 3'd4,
        PEND_WR_AUX_O = 3'd5,
        PEND_WR_AUX_D = 3'd6
    } host_pend_e;

    host_pend_e host_pend_q;

    // Keyboard device state.
    logic       kbd_scan_en_q;
    logic [7:0] kbd_scset_q;
    logic [7:0] kbd_last_byte_q;
    logic [1:0] kbd_arg_q;

    // PS/2 Mouse & IntelliMouse state.
    logic [7:0] mouse_id_q;
    logic [7:0] mouse_rate_q;
    logic [7:0] mouse_rate_h0_q;
    logic [7:0] mouse_rate_h1_q;
    logic [1:0] mouse_res_q;
    logic       mouse_scale21_q;
    logic       mouse_stream_q;
    logic       mouse_report_en_q;
    logic [1:0] mouse_arg_q;
    logic [7:0] mouse_last_byte_q;
    logic [2:0] mouse_btns_q;

    // 1-cycle pipelined ps2_key aligned with synchronous M10K Set-2->Set-1 ROM output.
    logic [10:0] ps2_key_d1_q;
    logic        ps2_key_tog_q;
    logic        ps2_mouse_tog_q;

    // Multi-byte staging shift buffers draining 1 byte/clk into M10K FIFOs.
    logic [7:0] kbd_stg_q [0:2];
    logic [1:0] kbd_stg_cnt_q;
    logic [7:0] aux_stg_q [0:4];
    logic [2:0] aux_stg_cnt_q;

    wire raw_cmd_wr  = pci_ce && io_sel_cmd  && io_wr;
    wire raw_data_wr = pci_ce && io_sel_data && io_wr;
    wire data_rd_ev  = pci_ce && io_sel_data && io_rd;
    logic       cmd_wr_ev, data_wr_ev;
    logic [7:0] wr_byte_q;

    // 16-byte M10K KBD and AUX FIFOs.
    logic [7:0] kbd_head, aux_head;
    logic [4:0] kbd_cnt_unused, aux_cnt_unused;
    logic       kbd_empty, kbd_full;
    logic       aux_empty, aux_full;

    wire kbd_push_ev = (kbd_stg_cnt_q != 2'd0) && !kbd_full;
    wire aux_push_ev = (aux_stg_cnt_q != 3'd0) && !aux_full;
    wire obf_pop_kbd = !obf_q && !data_rd_ev && !kbd_empty;
    wire obf_pop_aux = !obf_q && !data_rd_ev &&  kbd_empty && !aux_empty;

    sio_fifo_m10k #(.WIDTH(8)) u_kbd_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (kbd_push_ev),
        .wdata       (kbd_stg_q[0]),
        .pop         (obf_pop_kbd),
        .rdata       (kbd_head),
        .cnt         (kbd_cnt_unused),
        .empty       (kbd_empty),
        .full        (kbd_full)
    );

    sio_fifo_m10k #(.WIDTH(8)) u_aux_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (aux_push_ev),
        .wdata       (aux_stg_q[0]),
        .pop         (obf_pop_aux),
        .rdata       (aux_head),
        .cnt         (aux_cnt_unused),
        .empty       (aux_empty),
        .full        (aux_full)
    );

    // Reset-free synchronous M10K ROM for IBM PS/2 Set-2 -> XT Set-1 translation.
    (* romstyle = "M10K" *) logic [7:0] set1_rom [0:255];
    logic [7:0] key_set1_q;

    initial begin
        for (int i = 0; i < 256; i = i + 1) set1_rom[i] = i[7:0];
        set1_rom[8'h01] = 8'h43; set1_rom[8'h03] = 8'h3F; set1_rom[8'h04] = 8'h3D;
        set1_rom[8'h05] = 8'h3B; set1_rom[8'h06] = 8'h3C; set1_rom[8'h07] = 8'h58;
        set1_rom[8'h09] = 8'h44; set1_rom[8'h0A] = 8'h42; set1_rom[8'h0B] = 8'h40;
        set1_rom[8'h0C] = 8'h3E; set1_rom[8'h0D] = 8'h0F; set1_rom[8'h0E] = 8'h29;
        set1_rom[8'h11] = 8'h38; set1_rom[8'h12] = 8'h2A; set1_rom[8'h14] = 8'h1D;
        set1_rom[8'h15] = 8'h10; set1_rom[8'h16] = 8'h02; set1_rom[8'h1A] = 8'h2C;
        set1_rom[8'h1B] = 8'h1F; set1_rom[8'h1C] = 8'h1E; set1_rom[8'h1D] = 8'h11;
        set1_rom[8'h1E] = 8'h03; set1_rom[8'h1F] = 8'h5B; set1_rom[8'h21] = 8'h2E;
        set1_rom[8'h22] = 8'h2D; set1_rom[8'h23] = 8'h20; set1_rom[8'h24] = 8'h12;
        set1_rom[8'h25] = 8'h05; set1_rom[8'h26] = 8'h04; set1_rom[8'h27] = 8'h5C;
        set1_rom[8'h29] = 8'h39; set1_rom[8'h2A] = 8'h2F; set1_rom[8'h2B] = 8'h21;
        set1_rom[8'h2C] = 8'h14; set1_rom[8'h2D] = 8'h13; set1_rom[8'h2E] = 8'h06;
        set1_rom[8'h2F] = 8'h5D; set1_rom[8'h31] = 8'h31; set1_rom[8'h32] = 8'h30;
        set1_rom[8'h33] = 8'h23; set1_rom[8'h34] = 8'h22; set1_rom[8'h35] = 8'h15;
        set1_rom[8'h36] = 8'h07; set1_rom[8'h3A] = 8'h32; set1_rom[8'h3B] = 8'h24;
        set1_rom[8'h3C] = 8'h16; set1_rom[8'h3D] = 8'h08; set1_rom[8'h3E] = 8'h09;
        set1_rom[8'h41] = 8'h33; set1_rom[8'h42] = 8'h25; set1_rom[8'h43] = 8'h17;
        set1_rom[8'h44] = 8'h18; set1_rom[8'h45] = 8'h0B; set1_rom[8'h46] = 8'h0A;
        set1_rom[8'h49] = 8'h34; set1_rom[8'h4A] = 8'h35; set1_rom[8'h4B] = 8'h26;
        set1_rom[8'h4C] = 8'h27; set1_rom[8'h4D] = 8'h19; set1_rom[8'h4E] = 8'h0C;
        set1_rom[8'h52] = 8'h28; set1_rom[8'h54] = 8'h1A; set1_rom[8'h55] = 8'h0D;
        set1_rom[8'h58] = 8'h3A; set1_rom[8'h59] = 8'h36; set1_rom[8'h5A] = 8'h1C;
        set1_rom[8'h5B] = 8'h1B; set1_rom[8'h5D] = 8'h2B; set1_rom[8'h61] = 8'h56;
        set1_rom[8'h66] = 8'h0E; set1_rom[8'h69] = 8'h4F; set1_rom[8'h6B] = 8'h4B;
        set1_rom[8'h6C] = 8'h47; set1_rom[8'h70] = 8'h52; set1_rom[8'h71] = 8'h53;
        set1_rom[8'h72] = 8'h50; set1_rom[8'h73] = 8'h4C; set1_rom[8'h74] = 8'h4D;
        set1_rom[8'h75] = 8'h48; set1_rom[8'h76] = 8'h01; set1_rom[8'h77] = 8'h45;
        set1_rom[8'h78] = 8'h57; set1_rom[8'h79] = 8'h4E; set1_rom[8'h7A] = 8'h51;
        set1_rom[8'h7B] = 8'h4A; set1_rom[8'h7C] = 8'h37; set1_rom[8'h7D] = 8'h49;
        set1_rom[8'h7E] = 8'h46; set1_rom[8'h83] = 8'h41;
    end

    always_ff @(posedge clk_cpu) begin
        key_set1_q <= set1_rom[ps2_key[7:0]];
    end

    wire [7:0] status_val = {1'b0, 1'b0, auxb_q, 1'b1, status_a2_q, ccb_q[2], 1'b0, obf_q};

    always_comb begin
        if (io_sel_cmd)       io_rdata = status_val;
        else if (io_sel_data) io_rdata = out_data_q;
        else                  io_rdata = 8'hFF;
    end

    assign irq1_o       = obf_q && !auxb_q && ccb_q[0];
    assign irq12_o      = obf_q &&  auxb_q && ccb_q[1];
    assign kbc_a20_gate = out_port_q[1];
    assign kbc_a20_we   = kbc_a20_we_q;
    assign kbc_rc_pulse = kbc_rc_pulse_q;

    wire [7:0] key_set1_mb_w = ps2_key_d1_q[9] ? key_set1_q : (key_set1_q | 8'h80);
    wire       ps2_key_ev    = (ps2_key_d1_q[10] != ps2_key_tog_q);
    wire       ps2_mouse_ev  = (ps2_mouse[24] != ps2_mouse_tog_q);

    wire [7:0] mouse_pkt_b0  = {ps2_mouse[7:4], 1'b1, ps2_mouse[2:0]};
    wire [7:0] mouse_pkt_b1  = ps2_mouse[15:8];
    wire [7:0] mouse_pkt_b2  = ps2_mouse[23:16];
    wire [7:0] mouse_pkt_b3  = (mouse_id_q == 8'h04) ?
                               {2'b00, ps2_mouse_ext[9:8], ps2_mouse_ext[3:0]} :
                               ps2_mouse_ext[7:0];
    wire [7:0] mouse_stat_b0 = {1'b0, ~mouse_stream_q, mouse_report_en_q, mouse_scale21_q, 1'b0, mouse_btns_q};

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            ccb_q             <= 8'h41;
            out_port_q        <= 8'hDF;
            status_a2_q       <= 1'b0;
            obf_q             <= 1'b0;
            auxb_q            <= 1'b0;
            out_data_q        <= 8'h00;
            kbc_a20_we_q      <= 1'b0;
            kbc_rc_pulse_q    <= 1'b0;
            host_pend_q       <= PEND_NONE;
            kbd_scan_en_q     <= 1'b1;
            kbd_scset_q       <= 8'h02;
            kbd_last_byte_q   <= 8'hFA;
            kbd_arg_q         <= 2'd0;
            mouse_id_q        <= 8'h00;
            mouse_rate_q      <= 8'd100;
            mouse_rate_h0_q   <= 8'd0;
            mouse_rate_h1_q   <= 8'd0;
            mouse_res_q       <= 2'd2;
            mouse_scale21_q   <= 1'b0;
            mouse_stream_q    <= 1'b1;
            mouse_report_en_q <= 1'b0;
            mouse_arg_q       <= 2'd0;
            mouse_last_byte_q <= 8'hFA;
            mouse_btns_q      <= 3'b000;
            ps2_key_d1_q      <= 11'd0;
            ps2_key_tog_q     <= 1'b0;
            ps2_mouse_tog_q   <= 1'b0;
            kbd_stg_cnt_q     <= 2'd0;
            aux_stg_cnt_q     <= 3'd0;
            cmd_wr_ev         <= 1'b0;
            data_wr_ev        <= 1'b0;
            wr_byte_q         <= 8'h00;
            for (int i = 0; i < 3; i = i + 1) kbd_stg_q[i] <= 8'h00;
            for (int i = 0; i < 5; i = i + 1) aux_stg_q[i] <= 8'h00;
        end else begin
            ps2_key_d1_q   <= ps2_key;
            kbc_a20_we_q   <= 1'b0;
            kbc_rc_pulse_q <= 1'b0;
            cmd_wr_ev      <= raw_cmd_wr;
            data_wr_ev     <= raw_data_wr;
            if (raw_cmd_wr || raw_data_wr) wr_byte_q <= io_wdata;

            // 1. Drain staging buffers into M10K FIFOs.
            if (kbd_push_ev) begin
                kbd_last_byte_q <= kbd_stg_q[0];
                kbd_stg_q[0]    <= kbd_stg_q[1];
                kbd_stg_q[1]    <= kbd_stg_q[2];
                kbd_stg_cnt_q   <= kbd_stg_cnt_q - 2'd1;
            end
            if (aux_push_ev) begin
                mouse_last_byte_q <= aux_stg_q[0];
                aux_stg_q[0]      <= aux_stg_q[1];
                aux_stg_q[1]      <= aux_stg_q[2];
                aux_stg_q[2]      <= aux_stg_q[3];
                aux_stg_q[3]      <= aux_stg_q[4];
                aux_stg_cnt_q     <= aux_stg_cnt_q - 3'd1;
            end

            // 2. Output buffer pop/refill.
            if (data_rd_ev) begin
                obf_q <= 1'b0;
            end else if (obf_pop_kbd) begin
                out_data_q <= kbd_head;
                obf_q      <= 1'b1;
                auxb_q     <= 1'b0;
            end else if (obf_pop_aux) begin
                out_data_q <= aux_head;
                obf_q      <= 1'b1;
                auxb_q     <= 1'b1;
            end

            // 3. 8042 command port (0x64) writes.
            if (cmd_wr_ev) begin
                status_a2_q <= 1'b1;
                host_pend_q <= PEND_NONE;
                if ((wr_byte_q >= 8'h20 && wr_byte_q <= 8'h3F) ||
                    (wr_byte_q == 8'hA1) || (wr_byte_q == 8'hA9) ||
                    (wr_byte_q == 8'hAA) || (wr_byte_q == 8'hAB) ||
                    (wr_byte_q == 8'hC0) || (wr_byte_q == 8'hD0)) begin
                    kbd_stg_cnt_q <= 2'd1;
                    kbd_stg_q[0]  <= (wr_byte_q == 8'h20) ? ccb_q :
                                     (wr_byte_q == 8'hAA) ? 8'h55 :
                                     (wr_byte_q == 8'hC0) ? 8'h80 :
                                     (wr_byte_q == 8'hD0) ? {out_port_q[7:2], a20_state_i, 1'b1} :
                                                            8'h00;
                end
                case (wr_byte_q)
                    8'h60: host_pend_q <= PEND_WR_CCB;
                    8'hA7: ccb_q[5] <= 1'b1;
                    8'hA8: ccb_q[5] <= 1'b0;
                    8'hAA: ccb_q[2] <= 1'b1;
                    8'hAD: ccb_q[4] <= 1'b1;
                    8'hAE: ccb_q[4] <= 1'b0;
                    8'hD1: host_pend_q <= PEND_WR_OUTP;
                    8'hD2: host_pend_q <= PEND_WR_KBD_O;
                    8'hD3: host_pend_q <= PEND_WR_AUX_O;
                    8'hD4: host_pend_q <= PEND_WR_AUX_D;
                    8'hDD: begin out_port_q[1] <= 1'b0; kbc_a20_we_q <= 1'b1; end
                    8'hDF: begin out_port_q[1] <= 1'b1; kbc_a20_we_q <= 1'b1; end
                    default: begin
                        if ((wr_byte_q >= 8'h61) && (wr_byte_q <= 8'h7F)) begin
                            host_pend_q <= PEND_WR_RAM;
                        end else if ((wr_byte_q[7:4] == 4'hF) && !wr_byte_q[0]) begin
                            kbc_rc_pulse_q <= 1'b1;
                        end
                    end
                endcase
            end else if (data_wr_ev) begin
                status_a2_q <= 1'b0;
                case (host_pend_q)
                    PEND_WR_CCB:   begin ccb_q <= wr_byte_q; host_pend_q <= PEND_NONE; end
                    PEND_WR_RAM:   host_pend_q <= PEND_NONE;
                    PEND_WR_OUTP:  begin
                        out_port_q   <= {wr_byte_q[7:1], 1'b1};
                        kbc_a20_we_q <= 1'b1;
                        if (!wr_byte_q[0]) kbc_rc_pulse_q <= 1'b1;
                        host_pend_q  <= PEND_NONE;
                    end
                    PEND_WR_KBD_O: begin kbd_stg_q[0] <= wr_byte_q; kbd_stg_cnt_q <= 2'd1; host_pend_q <= PEND_NONE; end
                    PEND_WR_AUX_O: begin aux_stg_q[0] <= wr_byte_q; aux_stg_cnt_q <= 3'd1; host_pend_q <= PEND_NONE; end
                    PEND_WR_AUX_D: begin
                        host_pend_q <= PEND_NONE;
                        ccb_q[5]    <= 1'b0;
                        if (mouse_arg_q == 2'd1) begin
                            mouse_arg_q     <= 2'd0;
                            mouse_rate_q    <= wr_byte_q;
                            mouse_rate_h1_q <= mouse_rate_h0_q;
                            mouse_rate_h0_q <= wr_byte_q;
                            if ((mouse_rate_h1_q == 8'd200) && (mouse_rate_h0_q == 8'd100) && (wr_byte_q == 8'd80)) begin
                                mouse_id_q <= 8'h03;
                            end else if ((mouse_rate_h1_q == 8'd200) && (mouse_rate_h0_q == 8'd200) && (wr_byte_q == 8'd80)) begin
                                mouse_id_q <= 8'h04;
                            end
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                        end else if (mouse_arg_q == 2'd2) begin
                            mouse_arg_q   <= 2'd0;
                            mouse_res_q   <= wr_byte_q[1:0];
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                        end else begin
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                            case (wr_byte_q)
                                8'hE6: mouse_scale21_q <= 1'b0;
                                8'hE7: mouse_scale21_q <= 1'b1;
                                8'hE8: mouse_arg_q     <= 2'd2;
                                8'hE9: begin
                                    aux_stg_q[1]  <= mouse_stat_b0;
                                    aux_stg_q[2]  <= {6'd0, mouse_res_q};
                                    aux_stg_q[3]  <= mouse_rate_q;
                                    aux_stg_cnt_q <= 3'd4;
                                end
                                8'hEA: mouse_stream_q <= 1'b1;
                                8'hEB: begin
                                    aux_stg_q[1]  <= mouse_pkt_b0;
                                    aux_stg_q[2]  <= mouse_pkt_b1;
                                    aux_stg_q[3]  <= mouse_pkt_b2;
                                    aux_stg_q[4]  <= mouse_pkt_b3;
                                    aux_stg_cnt_q <= (mouse_id_q != 8'h00) ? 3'd5 : 3'd4;
                                end
                                8'hF0: mouse_stream_q    <= 1'b0;
                                8'hF2: begin aux_stg_q[1] <= mouse_id_q; aux_stg_cnt_q <= 3'd2; end
                                8'hF3: mouse_arg_q       <= 2'd1;
                                8'hF4: mouse_report_en_q <= 1'b1;
                                8'hF5: mouse_report_en_q <= 1'b0;
                                8'hF6: begin
                                    mouse_rate_q      <= 8'd100;
                                    mouse_res_q       <= 2'd2;
                                    mouse_scale21_q   <= 1'b0;
                                    mouse_stream_q    <= 1'b1;
                                    mouse_report_en_q <= 1'b0;
                                end
                                8'hFE: aux_stg_q[0] <= mouse_last_byte_q;
                                8'hFF: begin
                                    mouse_id_q        <= 8'h00;
                                    mouse_rate_q      <= 8'd100;
                                    mouse_rate_h0_q   <= 8'd0;
                                    mouse_rate_h1_q   <= 8'd0;
                                    mouse_res_q       <= 2'd2;
                                    mouse_scale21_q   <= 1'b0;
                                    mouse_stream_q    <= 1'b1;
                                    mouse_report_en_q <= 1'b0;
                                    aux_stg_q[1]      <= 8'hAA;
                                    aux_stg_q[2]      <= 8'h00;
                                    aux_stg_cnt_q     <= 3'd3;
                                end
                                default: ;
                            endcase
                        end
                    end
                    default: begin
                        ccb_q[4] <= 1'b0;
                        if (kbd_arg_q == 2'd1) begin
                            kbd_arg_q     <= 2'd0;
                            kbd_stg_q[0]  <= 8'hFA;
                            kbd_stg_cnt_q <= 2'd1;
                        end else if (kbd_arg_q == 2'd2) begin
                            kbd_arg_q    <= 2'd0;
                            kbd_stg_q[0] <= 8'hFA;
                            if (wr_byte_q == 8'h00) begin
                                kbd_stg_q[1]  <= ccb_q[6] ?
                                                 ((kbd_scset_q == 8'h01) ? 8'h43 :
                                                  (kbd_scset_q == 8'h02) ? 8'h41 : 8'h3F) :
                                                 kbd_scset_q;
                                kbd_stg_cnt_q <= 2'd2;
                            end else begin
                                kbd_scset_q   <= wr_byte_q;
                                kbd_stg_cnt_q <= 2'd1;
                            end
                        end else begin
                            kbd_stg_q[0]  <= 8'hFA;
                            kbd_stg_cnt_q <= 2'd1;
                            case (wr_byte_q)
                                8'hED, 8'hF3: kbd_arg_q <= 2'd1;
                                8'hEE: kbd_stg_q[0] <= 8'hEE;
                                8'hF0: kbd_arg_q    <= 2'd2;
                                8'hF2: begin
                                    kbd_stg_q[1]  <= 8'hAB;
                                    kbd_stg_q[2]  <= ccb_q[6] ? 8'h41 : 8'h83;
                                    kbd_stg_cnt_q <= 2'd3;
                                end
                                8'hF4: kbd_scan_en_q <= 1'b1;
                                8'hF5: kbd_scan_en_q <= 1'b0;
                                8'hF6: begin kbd_scan_en_q <= 1'b1; kbd_scset_q <= 8'h02; end
                                8'hFE: kbd_stg_q[0] <= kbd_last_byte_q;
                                8'hFF: begin
                                    kbd_scan_en_q <= 1'b1;
                                    kbd_scset_q   <= 8'h02;
                                    kbd_stg_q[1]  <= 8'hAA;
                                    kbd_stg_cnt_q <= 2'd2;
                                end
                                default: ;
                            endcase
                        end
                    end
                endcase
            end else if (ps2_key_ev && (kbd_stg_cnt_q == 2'd0)) begin
                ps2_key_tog_q <= ps2_key_d1_q[10];
                if (kbd_scan_en_q && !ccb_q[4]) begin
                    if (ccb_q[6]) begin
                        if (ps2_key_d1_q[8]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= key_set1_mb_w;
                            kbd_stg_cnt_q <= 2'd2;
                        end else begin
                            kbd_stg_q[0]  <= key_set1_mb_w;
                            kbd_stg_cnt_q <= 2'd1;
                        end
                    end else begin
                        if (ps2_key_d1_q[8] && !ps2_key_d1_q[9]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= 8'hF0;
                            kbd_stg_q[2]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd3;
                        end else if (ps2_key_d1_q[8]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd2;
                        end else if (!ps2_key_d1_q[9]) begin
                            kbd_stg_q[0]  <= 8'hF0;
                            kbd_stg_q[1]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd2;
                        end else begin
                            kbd_stg_q[0]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd1;
                        end
                    end
                end
            end

            // Consume MiSTer ps2_mouse[24:0] + ps2_mouse_ext[15:0] events.
            if (ps2_mouse_ev && (aux_stg_cnt_q == 3'd0) &&
                !((data_wr_ev || raw_data_wr) && (host_pend_q == PEND_WR_AUX_D || host_pend_q == PEND_WR_AUX_O))) begin
                ps2_mouse_tog_q <= ps2_mouse[24];
                mouse_btns_q    <= ps2_mouse[2:0];
                if (mouse_report_en_q && mouse_stream_q && !ccb_q[5]) begin
                    aux_stg_q[0]  <= mouse_pkt_b0;
                    aux_stg_q[1]  <= mouse_pkt_b1;
                    aux_stg_q[2]  <= mouse_pkt_b2;
                    aux_stg_q[3]  <= mouse_pkt_b3;
                    aux_stg_cnt_q <= (mouse_id_q != 8'h00) ? 3'd4 : 3'd3;
                end
            end
        end
    end

endmodule
