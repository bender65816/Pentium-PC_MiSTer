// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 legacy interrupt, timer, and system control block:
// Dual cascaded 8259A PICs + ELCR1/2 + PIRQ[A:D]# router, 8254 3-ch PIT
// (shared 3.579545 MHz / 1.193182 MHz NCO + time-shared 16-bit channel ALU),
// Port 0x61, Port 0x80, Port 0x92.
// Reference: Intel PIIX4 Datasheet (290562-001), 8259A & 8254 Datasheets.

module piix4_pic_pit (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic [1:0]  cfg_cpu_freq,

    input  logic        io_valid,
    input  logic        io_we,
    input  logic [15:0] io_addr,
    input  logic [7:0]  io_wdata,
    output logic        io_claim,
    output logic [7:0]  io_rdata,

    input  logic        inta_req,
    output logic [7:0]  inta_vec,

    input  logic [7:0]  pirq_route [0:3],
    input  logic [3:0]  pirq_n,

    input  logic [15:0] isa_irq,
    input  logic        rtc_irq,
    input  logic [1:0]  ide_irq,
    input  logic        acpi_sci,
    input  logic        isa_iochk_n,
    input  logic        nmi_mask_70,
    input  logic        kbc_a20_gate,
    input  logic        kbc_a20_we,
    input  logic        kbc_rc_pulse,

    output logic        pmtmr_tick,
    output logic        pit_tick,
    output logic        intr_out,
    output logic        nmi_out,
    output logic        a20m_n_out,
    output logic        init_n_out,
    output logic        pc_spkr_out,
    output logic [7:0]  port80_post
);

    // -------------------------------------------------------------------------
    // Shared 24-bit NCO: 80/75/90/100 MHz -> 3.579545 MHz (ACPI PMTMR) -> /3 = 1.193182 MHz (PIT)
    // -------------------------------------------------------------------------
    logic [23:0] nco_acc_q;
    logic [24:0] pmtmr_nco_inc;
    logic [24:0] nco_next;
    logic [1:0]  pit_div3_q;

    always_comb begin
        case (cfg_cpu_freq)
            2'd0: pmtmr_nco_inc = 25'd750685; //  80.000 MHz
            2'd1: pmtmr_nco_inc = 25'd800731; //  75.000 MHz
            2'd2: pmtmr_nco_inc = 25'd667276; //  90.000 MHz
            2'd3: pmtmr_nco_inc = 25'd600548; // 100.000 MHz
        endcase
    end

    assign nco_next   = {1'b0, nco_acc_q} + pmtmr_nco_inc;
    assign pmtmr_tick = nco_next[24];
    assign pit_tick   = pmtmr_tick && (pit_div3_q == 2'd2);

    // 3-cycle time-multiplexed PIT channel step (fires on pit_tick for ch 0, 1, 2)
    logic [1:0] pit_step_q; // 0=idle, 1=ch0, 2=ch1, 3=ch2

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            nco_acc_q  <= 24'd0;
            pit_div3_q <= 2'd0;
            pit_step_q <= 2'd0;
        end else begin
            nco_acc_q <= nco_next[23:0];
            if (pmtmr_tick) begin
                pit_div3_q <= (pit_div3_q == 2'd2) ? 2'd0 : (pit_div3_q + 2'd1);
            end
            if (pit_tick)                pit_step_q <= 2'd1;
            else if (pit_step_q == 2'd1) pit_step_q <= 2'd2;
            else if (pit_step_q == 2'd2) pit_step_q <= 2'd3;
            else                         pit_step_q <= 2'd0;
        end
    end

    // -------------------------------------------------------------------------
    // Port 0x61, Port 0x80, Port 0x92
    // -------------------------------------------------------------------------
    logic [3:0] port61_q;
    logic       refresh_tog_q;
    logic       iochk_lat_q;
    logic [7:0] port80_q;
    logic [7:0] port92_q;
    logic       kbc_a20_q;
    logic [3:0] init_cnt_q;

    assign port80_post = port80_q;
    assign a20m_n_out  = kbc_a20_q | port92_q[1];
    assign init_n_out  = (init_cnt_q == 4'd0);
    assign nmi_out     = iochk_lat_q && !nmi_mask_70;

    // -------------------------------------------------------------------------
    // 8254 3-Channel PIT (0x40..0x43) with single shared 16-bit ALU
    // -------------------------------------------------------------------------
    logic [15:0] pit_cnt_q      [0:2];
    logic [15:0] pit_reload_q   [0:2];
    logic [15:0] pit_latch_q    [0:2];
    logic [2:0]  pit_latched_q;
    logic [7:0]  pit_stat_q     [0:2];
    logic [2:0]  pit_stat_lat_q;
    logic [2:0]  pit_mode_q     [0:2];
    logic [1:0]  pit_rw_q       [0:2];
    logic [2:0]  pit_bcd_q;
    logic [2:0]  pit_rd_hi_q;
    logic [2:0]  pit_wr_hi_q;
    logic [2:0]  pit_out_q;
    logic [2:0]  pit_null_q;
    logic [2:0]  pit_armed_q;
    logic [2:0]  pit_gate_prev_q;
    logic [7:0]  pit_wr_lsb_q   [0:2];

    logic [2:0] pit_gate;
    assign pit_gate    = {port61_q[0], 1'b1, 1'b1};
    // On Intel 8254, deasserting GATE2 forces OUT2 high in Modes 2/3/4/5 (low in Mode 0),
    // allowing both gated PIT Ch2 tones and direct port 0x61 bit-1 speaker modulation.
    assign pc_spkr_out = port61_q[1] && (port61_q[0] ? pit_out_q[2] : (pit_mode_q[2] != 3'd0));

    // Single shared 16-bit PIT channel step ALU
    logic [1:0]  sc;
    logic [15:0] sc_cnt, sc_rel, sc_next_cnt;
    logic [2:0]  sc_mode;
    logic        sc_out, sc_next_out, sc_ref_tog;

    assign sc      = (pit_step_q == 2'd1) ? 2'd0 : ((pit_step_q == 2'd2) ? 2'd1 : 2'd2);
    assign sc_cnt  = pit_cnt_q[sc];
    assign sc_rel  = pit_reload_q[sc];
    assign sc_mode = pit_mode_q[sc];
    assign sc_out  = pit_out_q[sc];

    always_comb begin
        sc_next_cnt = sc_cnt;
        sc_next_out = sc_out;
        sc_ref_tog  = 1'b0;

        if (pit_armed_q[sc]) begin
            if (pit_gate[sc] && !pit_gate_prev_q[sc] && (sc_mode != 3'd0)) begin
                sc_next_cnt = sc_rel;
            end else if (pit_gate[sc]) begin
                case (sc_mode)
                    3'd0: begin
                        sc_next_cnt = sc_cnt - 16'd1;
                        if (sc_cnt == 16'd1) sc_next_out = 1'b1;
                    end
                    3'd2, 3'd6: begin
                        if (sc_cnt == 16'd1) begin
                            sc_next_cnt = sc_rel;
                            sc_next_out = 1'b1;
                            if (sc == 2'd1) sc_ref_tog = 1'b1;
                        end else begin
                            sc_next_cnt = sc_cnt - 16'd1;
                            sc_next_out = (sc_cnt != 16'd2);
                        end
                    end
                    3'd3, 3'd7: begin
                        if ((sc_cnt == 16'd1) || (sc_cnt == 16'd2)) begin
                            sc_next_out = ~sc_out;
                            sc_next_cnt = (sc_rel == 16'd1) ? 16'd2 : {sc_rel[15:1], sc_rel[0] & ~sc_out};
                            if (sc == 2'd1) sc_ref_tog = 1'b1;
                        end else begin
                            sc_next_cnt = sc_cnt - 16'd2;
                        end
                    end
                    default: begin
                        sc_next_cnt = sc_cnt - 16'd1;
                        if (sc_cnt == 16'd1)      sc_next_out = 1'b0;
                        else if (sc_cnt == 16'd0) sc_next_out = 1'b1;
                    end
                endcase
            end else if (sc_mode != 3'd0) begin
                sc_next_out = 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Dual Cascaded 8259A PICs (0x20/0x21, 0xA0/0xA1) + ELCR1/2 (0x4D0/0x4D1)
    // -------------------------------------------------------------------------
    logic [7:0] elcr1_q, elcr2_q;

    logic [7:0] m_irr_q, m_isr_q, m_imr_q, m_prev_q;
    logic [4:0] m_icw2_q, m_icw4_q;
    logic [1:0] m_icw_step_q;
    logic       m_need_icw4_q, m_read_isr_q, m_poll_q, m_smm_q;
    logic [2:0] m_prio_q;

    logic [7:0] s_irr_q, s_isr_q, s_imr_q, s_prev_q;
    logic [4:0] s_icw2_q, s_icw4_q;
    logic [1:0] s_icw_step_q;
    logic       s_need_icw4_q, s_read_isr_q, s_poll_q, s_smm_q;
    logic [2:0] s_prio_q;

    logic [15:0] pirq_irq;
    always_comb begin
        pirq_irq = 16'h0000;
        for (int k = 0; k < 4; k = k + 1) begin
            if (!pirq_route[k][7] && !pirq_n[k]) begin
                case (pirq_route[k][3:0])
                    4'd3, 4'd4, 4'd5, 4'd6, 4'd7,
                    4'd9, 4'd10, 4'd11, 4'd12, 4'd14, 4'd15:
                        pirq_irq[pirq_route[k][3:0]] = 1'b1;
                    default: ;
                endcase
            end
        end
    end

    // Compact 8-bit fixed-priority encoder (rotated via shift for minimal LUTs)
    function automatic logic [3:0] enc8(input logic [7:0] v);
        if (v[0])      return 4'd0;
        else if (v[1]) return 4'd1;
        else if (v[2]) return 4'd2;
        else if (v[3]) return 4'd3;
        else if (v[4]) return 4'd4;
        else if (v[5]) return 4'd5;
        else if (v[6]) return 4'd6;
        else if (v[7]) return 4'd7;
        else           return 4'd8;
    endfunction

    function automatic logic [7:0] ror8(input logic [7:0] v, input logic [2:0] sh);
        logic [15:0] dbl;
        dbl = {v, v} >> sh;
        return dbl[7:0];
    endfunction

    // Slave PIC evaluation (s_prev_q is registered 1-cycle-sampled s_irq_in, cutting peripheral IRQ cones)
    logic [7:0] s_irq_in, s_eff_irr, s_cand;
    logic [3:0] s_rcand, s_risr;
    logic [2:0] s_hi_cand, s_hi_isr;
    logic       s_int;

    assign s_irq_in = {
        ide_irq[1] | isa_irq[15] | pirq_irq[15],
        ide_irq[0] | isa_irq[14] | pirq_irq[14],
        isa_irq[13],
        isa_irq[12] | pirq_irq[12],
        isa_irq[11] | pirq_irq[11],
        isa_irq[10] | pirq_irq[10],
        isa_irq[9]  | pirq_irq[9] | acpi_sci,
        rtc_irq
    };

    always_comb begin
        s_eff_irr = (elcr2_q & s_prev_q) | (~elcr2_q & s_irr_q);
        s_cand    = s_eff_irr & ~s_imr_q & (s_smm_q ? ~s_isr_q : 8'hFF);
        s_rcand   = enc8(ror8(s_cand, s_prio_q));
        s_risr    = enc8(ror8(s_isr_q, s_prio_q));
        s_hi_cand = s_rcand[2:0] + s_prio_q;
        s_hi_isr  = s_risr[2:0]  + s_prio_q;
        s_int     = !s_rcand[3] && (s_smm_q || s_risr[3] || (s_rcand[2:0] < s_risr[2:0]));
    end

    // Master PIC evaluation (cascaded via registered s_int_q / s_hi_cand_q to halve 8259A priority cone)
    logic       s_int_q, pic_s_wr_d1_q;
    logic [2:0] s_hi_cand_q;
    logic [7:0] m_irq_in, m_eff_irr, m_cand;
    logic [3:0] m_rcand, m_risr;
    logic [2:0] m_hi_cand, m_hi_isr;
    logic       m_int;
    logic       intr_out_q;
    logic [7:0] inta_vec_comb, inta_vec_q;
    logic [7:0] m_poll_byte_q, s_poll_byte_q;

    assign m_irq_in = {
        isa_irq[7] | pirq_irq[7],
        isa_irq[6] | pirq_irq[6],
        isa_irq[5] | pirq_irq[5],
        isa_irq[4] | pirq_irq[4],
        isa_irq[3] | pirq_irq[3],
        s_int_q,
        isa_irq[1],
        pit_out_q[0]
    };

    always_comb begin
        m_eff_irr    = (elcr1_q & m_prev_q) | (~elcr1_q & m_irr_q);
        m_eff_irr[2] = s_int_q; // IRQ2 cascade always level-sensitive
        m_cand       = m_eff_irr & ~m_imr_q & (m_smm_q ? ~m_isr_q : 8'hFF);
        m_rcand      = enc8(ror8(m_cand, m_prio_q));
        m_risr       = enc8(ror8(m_isr_q, m_prio_q));
        m_hi_cand    = m_rcand[2:0] + m_prio_q;
        m_hi_isr     = m_risr[2:0]  + m_prio_q;
        m_int        = !m_rcand[3] && (m_smm_q || m_risr[3] || (m_rcand[2:0] < m_risr[2:0]));
    end

    assign intr_out = intr_out_q;
    assign inta_vec = inta_vec_q;

    always_comb begin
        if (m_int && (m_hi_cand == 3'd2)) begin
            inta_vec_comb = s_int_q ? {s_icw2_q, s_hi_cand_q} : {s_icw2_q, 3'd7};
        end else if (m_int) begin
            inta_vec_comb = {m_icw2_q, m_hi_cand};
        end else begin
            inta_vec_comb = {m_icw2_q, 3'd7};
        end
    end

    // -------------------------------------------------------------------------
    // I/O Decode & Read Mux
    // -------------------------------------------------------------------------
    logic sel_pic_m, sel_pic_s, sel_elcr1, sel_elcr2;
    logic sel_pit, sel_port61, sel_port80, sel_port92;

    assign sel_pic_m  = (io_addr == 16'h0020) || (io_addr == 16'h0021);
    assign sel_pic_s  = (io_addr == 16'h00A0) || (io_addr == 16'h00A1);
    assign sel_elcr1  = (io_addr == 16'h04D0);
    assign sel_elcr2  = (io_addr == 16'h04D1);
    assign sel_pit    = (io_addr >= 16'h0040) && (io_addr <= 16'h0043);
    assign sel_port61 = (io_addr == 16'h0061);
    assign sel_port80 = (io_addr == 16'h0080);
    assign sel_port92 = (io_addr == 16'h0092);

    assign io_claim = sel_pic_m | sel_pic_s | sel_elcr1 | sel_elcr2 |
                      sel_pit | sel_port61 | sel_port80 | sel_port92;

    logic [7:0] io_rdata_comb;
    always_ff @(posedge clk_cpu) begin
        if (rst)          io_rdata <= 8'hFF;
        else if (!io_valid) io_rdata <= io_rdata_comb;
    end

    always_comb begin
        io_rdata_comb = 8'hFF;
        if (sel_pic_m) begin
            if (!io_addr[0]) io_rdata_comb = m_poll_q ? m_poll_byte_q : (m_read_isr_q ? m_isr_q : m_eff_irr);
            else             io_rdata_comb = m_imr_q;
        end else if (sel_pic_s) begin
            if (!io_addr[0]) io_rdata_comb = s_poll_q ? s_poll_byte_q : (s_read_isr_q ? s_isr_q : s_eff_irr);
            else             io_rdata_comb = s_imr_q;
        end else if (sel_elcr1) begin
            io_rdata_comb = elcr1_q;
        end else if (sel_elcr2) begin
            io_rdata_comb = elcr2_q;
        end else if (sel_pit && (io_addr[1:0] != 2'd3)) begin
            automatic logic [1:0]  ch     = io_addr[1:0];
            automatic logic [15:0] rd_val = pit_latched_q[ch] ? pit_latch_q[ch] : pit_cnt_q[ch];
            if (pit_stat_lat_q[ch])         io_rdata_comb = pit_stat_q[ch];
            else if (pit_rw_q[ch] == 2'b01) io_rdata_comb = rd_val[7:0];
            else if (pit_rw_q[ch] == 2'b10) io_rdata_comb = rd_val[15:8];
            else                            io_rdata_comb = pit_rd_hi_q[ch] ? rd_val[15:8] : rd_val[7:0];
        end else if (sel_port61) begin
            io_rdata_comb = {1'b0, iochk_lat_q, pit_out_q[2], refresh_tog_q, port61_q};
        end else if (sel_port80) begin
            io_rdata_comb = port80_q;
        end else if (sel_port92) begin
            io_rdata_comb = port92_q;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            port61_q      <= 4'h0;
            refresh_tog_q <= 1'b0;
            iochk_lat_q   <= 1'b0;
            port80_q      <= 8'h00;
            port92_q      <= 8'h02;
            kbc_a20_q     <= 1'b0;
            init_cnt_q    <= 4'd0;
            elcr1_q       <= 8'h00;
            elcr2_q       <= 8'h00;
            intr_out_q    <= 1'b0;
            inta_vec_q    <= 8'h0F;
            m_poll_byte_q <= 8'h00;
            s_poll_byte_q <= 8'h00;

            m_irr_q <= 8'h00; m_isr_q <= 8'h00; m_imr_q <= 8'h00; m_prev_q <= 8'h00;
            m_icw2_q <= 5'h01; m_icw4_q <= 5'h01; m_icw_step_q <= 2'd0;
            m_need_icw4_q <= 1'b0; m_read_isr_q <= 1'b0; m_poll_q <= 1'b0; m_smm_q <= 1'b0; m_prio_q <= 3'd0;

            s_irr_q <= 8'h00; s_isr_q <= 8'h00; s_imr_q <= 8'h00; s_prev_q <= 8'h00;
            s_icw2_q <= 5'h0E; s_icw4_q <= 5'h01; s_icw_step_q <= 2'd0;
            s_need_icw4_q <= 1'b0; s_read_isr_q <= 1'b0; s_poll_q <= 1'b0; s_smm_q <= 1'b0; s_prio_q <= 3'd0;
            s_int_q <= 1'b0; s_hi_cand_q <= 3'd0; pic_s_wr_d1_q <= 1'b0;

            for (int c = 0; c < 3; c = c + 1) begin
                pit_cnt_q[c]       <= (c == 1) ? 16'd18 : 16'd0;
                pit_reload_q[c]    <= (c == 1) ? 16'd18 : 16'd0;
                pit_latch_q[c]     <= 16'd0;
                pit_latched_q[c]   <= 1'b0;
                pit_stat_q[c]      <= 8'h00;
                pit_stat_lat_q[c]  <= 1'b0;
                pit_mode_q[c]      <= (c == 1) ? 3'd2 : 3'd3;
                pit_rw_q[c]        <= 2'b11;
                pit_bcd_q[c]       <= 1'b0;
                pit_rd_hi_q[c]     <= 1'b0;
                pit_wr_hi_q[c]     <= 1'b0;
                pit_out_q[c]       <= 1'b1;
                pit_null_q[c]      <= (c == 1) ? 1'b0 : 1'b1;
                pit_armed_q[c]     <= (c == 1) ? 1'b1 : 1'b0;
                pit_gate_prev_q[c] <= (c == 2) ? 1'b0 : 1'b1;
                pit_wr_lsb_q[c]    <= 8'h00;
            end
        end else begin
            if (kbc_rc_pulse)            init_cnt_q <= 4'd15;
            else if (init_cnt_q != 4'd0) init_cnt_q <= init_cnt_q - 4'd1;
            if (kbc_a20_we)              kbc_a20_q  <= kbc_a20_gate;
            if (!isa_iochk_n && !port61_q[3]) iochk_lat_q <= 1'b1;

            s_int_q       <= !inta_req && s_int;
            s_hi_cand_q   <= s_hi_cand;
            pic_s_wr_d1_q <= io_valid && io_we && (sel_pic_s || sel_elcr2);
            m_prev_q      <= {m_irq_in[7:3], 1'b0, m_irq_in[1:0]};
            s_prev_q      <= s_irq_in;
            m_irr_q       <= m_irr_q | ((~elcr1_q & 8'hFB) & {m_irq_in[7:3], 1'b0, m_irq_in[1:0]} & ~m_prev_q);
            s_irr_q       <= s_irr_q | (~elcr2_q & s_irq_in & ~s_prev_q);
            intr_out_q    <= (inta_req || pic_s_wr_d1_q ||
                              (io_valid && (sel_pic_m || sel_pic_s || sel_elcr1 || sel_elcr2))) ? 1'b0 : m_int;
            inta_vec_q    <= inta_vec_comb;
            m_poll_byte_q <= m_int ? {1'b1, 4'b0000, m_hi_cand} : 8'h00;
            s_poll_byte_q <= s_int_q ? {1'b1, 4'b0000, s_hi_cand_q} : 8'h00;

            if (inta_req && m_poll_byte_q[7]) begin
                automatic logic [2:0] ack_m = m_poll_byte_q[2:0];
                automatic logic [2:0] ack_s = s_poll_byte_q[2:0];
                if (!m_icw4_q[1]) m_isr_q[ack_m] <= 1'b1;
                if ((ack_m != 3'd2) && !elcr1_q[ack_m]) m_irr_q[ack_m] <= 1'b0;
                if ((ack_m == 3'd2) && s_poll_byte_q[7]) begin
                    if (!s_icw4_q[1]) s_isr_q[ack_s] <= 1'b1;
                    if (!elcr2_q[ack_s]) s_irr_q[ack_s] <= 1'b0;
                end
            end

            // Time-shared 16-bit PIT channel step (1 channel per cycle for 3 cycles on pit_tick)
            if (pit_step_q != 2'd0) begin
                pit_gate_prev_q[sc] <= pit_gate[sc];
                pit_cnt_q[sc]       <= sc_next_cnt;
                pit_out_q[sc]       <= sc_next_out;
                if (sc_ref_tog) refresh_tog_q <= ~refresh_tog_q;
            end

            if (io_valid) begin
                if (io_we) begin
                    if (sel_pic_m) begin
                        if (!io_addr[0]) begin
                            if (io_wdata[4]) begin
                                m_icw_step_q <= 2'd1; m_need_icw4_q <= io_wdata[0];
                                m_imr_q <= 8'h00; m_isr_q <= 8'h00; m_irr_q <= 8'h00;
                                m_read_isr_q <= 1'b0; m_poll_q <= 1'b0; m_smm_q <= 1'b0; m_prio_q <= 3'd0;
                            end else if (io_wdata[3]) begin
                                m_poll_q <= io_wdata[2];
                                if (io_wdata[1]) m_read_isr_q <= io_wdata[0];
                                if (io_wdata[6]) m_smm_q <= io_wdata[5];
                            end else begin
                                case (io_wdata[7:5])
                                    3'b001: if (!m_risr[3]) m_isr_q[m_hi_isr] <= 1'b0;
                                    3'b011: m_isr_q[io_wdata[2:0]] <= 1'b0;
                                    3'b101: if (!m_risr[3]) begin m_isr_q[m_hi_isr] <= 1'b0; m_prio_q <= m_hi_isr + 3'd1; end
                                    3'b110: m_prio_q <= io_wdata[2:0] + 3'd1;
                                    3'b111: begin m_isr_q[io_wdata[2:0]] <= 1'b0; m_prio_q <= io_wdata[2:0] + 3'd1; end
                                    default: ;
                                endcase
                            end
                        end else begin
                            case (m_icw_step_q)
                                2'd1: begin m_icw2_q <= io_wdata[7:3]; m_icw_step_q <= 2'd2; end
                                2'd2: m_icw_step_q <= m_need_icw4_q ? 2'd3 : 2'd0;
                                2'd3: begin m_icw4_q <= io_wdata[4:0]; m_icw_step_q <= 2'd0; end
                                default: m_imr_q <= io_wdata;
                            endcase
                        end
                    end

                    if (sel_pic_s) begin
                        if (!io_addr[0]) begin
                            if (io_wdata[4]) begin
                                s_icw_step_q <= 2'd1; s_need_icw4_q <= io_wdata[0];
                                s_imr_q <= 8'h00; s_isr_q <= 8'h00; s_irr_q <= 8'h00;
                                s_read_isr_q <= 1'b0; s_poll_q <= 1'b0; s_smm_q <= 1'b0; s_prio_q <= 3'd0;
                            end else if (io_wdata[3]) begin
                                s_poll_q <= io_wdata[2];
                                if (io_wdata[1]) s_read_isr_q <= io_wdata[0];
                                if (io_wdata[6]) s_smm_q <= io_wdata[5];
                            end else begin
                                case (io_wdata[7:5])
                                    3'b001: if (!s_risr[3]) s_isr_q[s_hi_isr] <= 1'b0;
                                    3'b011: s_isr_q[io_wdata[2:0]] <= 1'b0;
                                    3'b101: if (!s_risr[3]) begin s_isr_q[s_hi_isr] <= 1'b0; s_prio_q <= s_hi_isr + 3'd1; end
                                    3'b110: s_prio_q <= io_wdata[2:0] + 3'd1;
                                    3'b111: begin s_isr_q[io_wdata[2:0]] <= 1'b0; s_prio_q <= io_wdata[2:0] + 3'd1; end
                                    default: ;
                                endcase
                            end
                        end else begin
                            case (s_icw_step_q)
                                2'd1: begin s_icw2_q <= io_wdata[7:3]; s_icw_step_q <= 2'd2; end
                                2'd2: s_icw_step_q <= s_need_icw4_q ? 2'd3 : 2'd0;
                                2'd3: begin s_icw4_q <= io_wdata[4:0]; s_icw_step_q <= 2'd0; end
                                default: s_imr_q <= io_wdata;
                            endcase
                        end
                    end

                    if (sel_elcr1) elcr1_q <= io_wdata & 8'hF8;
                    if (sel_elcr2) elcr2_q <= io_wdata & 8'hDE;

                    if (sel_pit) begin
                        if (io_addr[1:0] == 2'd3) begin
                            if (io_wdata[7:6] == 2'b11) begin
                                for (int c = 0; c < 3; c = c + 1) begin
                                    if (io_wdata[c + 1]) begin
                                        if (!io_wdata[5] && !pit_latched_q[c]) begin
                                            pit_latch_q[c] <= pit_cnt_q[c]; pit_latched_q[c] <= 1'b1; pit_rd_hi_q[c] <= 1'b0;
                                        end
                                        if (!io_wdata[4] && !pit_stat_lat_q[c]) begin
                                            pit_stat_q[c] <= {pit_out_q[c], pit_null_q[c], pit_rw_q[c], pit_mode_q[c], pit_bcd_q[c]};
                                            pit_stat_lat_q[c] <= 1'b1;
                                        end
                                    end
                                end
                            end else begin
                                automatic logic [1:0] ch = io_wdata[7:6];
                                if (io_wdata[5:4] == 2'b00) begin
                                    if (!pit_latched_q[ch]) begin
                                        pit_latch_q[ch] <= pit_cnt_q[ch]; pit_latched_q[ch] <= 1'b1; pit_rd_hi_q[ch] <= 1'b0;
                                    end
                                end else begin
                                    pit_rw_q[ch] <= io_wdata[5:4]; pit_mode_q[ch] <= io_wdata[3:1]; pit_bcd_q[ch] <= io_wdata[0];
                                    pit_rd_hi_q[ch] <= 1'b0; pit_wr_hi_q[ch] <= 1'b0; pit_latched_q[ch] <= 1'b0;
                                    pit_stat_lat_q[ch] <= 1'b0; pit_null_q[ch] <= 1'b1; pit_armed_q[ch] <= 1'b0;
                                    pit_out_q[ch] <= (io_wdata[3:1] == 3'd0) ? 1'b0 : 1'b1;
                                end
                            end
                        end else begin
                            automatic logic [1:0] ch = io_addr[1:0];
                            case (pit_rw_q[ch])
                                2'b01: begin pit_reload_q[ch] <= {8'h00, io_wdata}; pit_cnt_q[ch] <= {8'h00, io_wdata}; pit_null_q[ch] <= 1'b0; pit_armed_q[ch] <= 1'b1; end
                                2'b10: begin pit_reload_q[ch] <= {io_wdata, 8'h00}; pit_cnt_q[ch] <= {io_wdata, 8'h00}; pit_null_q[ch] <= 1'b0; pit_armed_q[ch] <= 1'b1; end
                                default: begin
                                    if (!pit_wr_hi_q[ch]) begin
                                        pit_wr_lsb_q[ch] <= io_wdata; pit_wr_hi_q[ch] <= 1'b1;
                                        if (pit_mode_q[ch] == 3'd0) begin pit_armed_q[ch] <= 1'b0; pit_out_q[ch] <= 1'b0; end
                                    end else begin
                                        pit_reload_q[ch] <= {io_wdata, pit_wr_lsb_q[ch]}; pit_cnt_q[ch] <= {io_wdata, pit_wr_lsb_q[ch]};
                                        pit_wr_hi_q[ch] <= 1'b0; pit_null_q[ch] <= 1'b0; pit_armed_q[ch] <= 1'b1;
                                    end
                                end
                            endcase
                        end
                    end

                    if (sel_port61) begin port61_q <= io_wdata[3:0]; if (io_wdata[3]) iochk_lat_q <= 1'b0; end
                    if (sel_port80) port80_q <= io_wdata;
                    if (sel_port92) begin
                        if (io_wdata[0] && !port92_q[0]) init_cnt_q <= 4'd15;
                        port92_q <= io_wdata;
                    end
                end else begin
                    if (sel_pic_m && !io_addr[0] && m_poll_q) begin
                        m_poll_q <= 1'b0;
                        if (m_int) begin
                            m_isr_q[m_hi_cand] <= 1'b1;
                            if ((m_hi_cand != 3'd2) && !elcr1_q[m_hi_cand]) m_irr_q[m_hi_cand] <= 1'b0;
                        end
                    end
                    if (sel_pic_s && !io_addr[0] && s_poll_q) begin
                        s_poll_q <= 1'b0;
                        if (s_int) begin
                            s_isr_q[s_hi_cand] <= 1'b1;
                            if (!elcr2_q[s_hi_cand]) s_irr_q[s_hi_cand] <= 1'b0;
                        end
                    end
                    if (sel_pit && (io_addr[1:0] != 2'd3)) begin
                        automatic logic [1:0] ch = io_addr[1:0];
                        if (pit_stat_lat_q[ch]) pit_stat_lat_q[ch] <= 1'b0;
                        else if (pit_rw_q[ch] == 2'b11) begin
                            if (pit_rd_hi_q[ch]) begin pit_rd_hi_q[ch] <= 1'b0; pit_latched_q[ch] <= 1'b0; end
                            else pit_rd_hi_q[ch] <= 1'b1;
                        end else pit_latched_q[ch] <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
