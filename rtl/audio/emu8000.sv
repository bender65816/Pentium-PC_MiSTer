// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Time-multiplexed 32-voice E-mu EMU8000 (CT1971) Wavetable + FX Synthesizer.
// References: E-mu AWE32/EMU8000 Programmer's Guide Rev 1.00,
//             US Patents 5,111,727 (4-point Remez FIR pitch interpolator),
//             5,170,369 (2-pole DC-stabilized resonant LPF),
//             5,342,990 (4-word sample cache).

module emu8000
    import aud_sdram_pkg::*;
(
    input  logic               clk_aud,
    input  logic               rst_aud,
    input  logic               en_awe,

    // 64-slot TDM frame timing (1024 clk_aud cycles per 44.1 kHz frame)
    input  logic [5:0]         slot_idx,
    input  logic [3:0]         slot_sub,
    input  logic               frame_end,

    // ISA register interface (clk_aud domain)
    // port_sel: 0=Data0L(620), 1=Data0H(622), 2=Data1(A20), 3=Data2(A22),
    //           4=Data3(E20),  5=Pointer(E22)
    input  logic               reg_req,
    input  logic               reg_wr,
    input  logic [2:0]         port_sel,
    input  logic [15:0]        reg_wdata,
    output logic               reg_ready,
    output logic [15:0]        reg_rdata,

    // OPL3 digital FM passthrough (routed to Ch 30/31 when active)
    input  logic signed [15:0] opl3_l,
    input  logic signed [15:0] opl3_r,
    output logic               fm_passthrough_active,

    // SDRAM Voice Cache Refill Port (Slots 0..31)
    output logic               v_sdram_valid,
    output logic [25:0]        v_sdram_addr0,
    output logic [25:0]        v_sdram_addr1,
    output logic [25:0]        v_sdram_addr2,
    output logic [25:0]        v_sdram_addr3,
    input  logic               v_sdram_rvalid,
    input  logic [15:0]        v_sdram_rdata0,
    input  logic [15:0]        v_sdram_rdata1,
    input  logic [15:0]        v_sdram_rdata2,
    input  logic [15:0]        v_sdram_rdata3,

    // SDRAM FX Delay Tank Port (Slots 32..35, 16K x 16-bit)
    output logic               fx_op0_valid,
    output logic               fx_op0_we,
    output logic [25:0]        fx_op0_addr,
    output logic [15:0]        fx_op0_wdata,
    output logic               fx_op1_valid,
    output logic               fx_op1_we,
    output logic [25:0]        fx_op1_addr,
    output logic [15:0]        fx_op1_wdata,
    input  logic               fx_done,
    input  logic [15:0]        fx_rdata0,
    input  logic [15:0]        fx_rdata1,

    // SDRAM Host Stream Port (Slots 50..61: SMALR/SMARR/SMALW/SMARW)
    output aud_sdram_req_t     sm_sdram_req,
    input  aud_sdram_rsp_t     sm_sdram_rsp,

    // 24-bit signed stereo output (44.1 kHz)
    output logic signed [23:0] pcm_l,
    output logic signed [23:0] pcm_r
);

    // Unified DSP Lookup ROM (1024 x 16-bit = 2 M10Ks)
    logic [9:0]  lut_addr;
    logic [15:0] lut_q;

    emu8000_lut u_lut (
        .clk  (clk_aud),
        .addr (lut_addr),
        .dout (lut_q)
    );

    // Voice Architectural Register M10K: 32 voices x 16 words x 32b (2 M10Ks)
    //  0: CPF      1: PTRX     2: CVCF     3: VTFT
    //  4: Z2       5: Z1       6: PSST     7: CSL
    //  8: CCCA     9: {ATKHLDV, ENVVOL}   10: {LFO1VAL, DCYSUSV}
    // 11: {ATKHLD, ENVVAL}    12: {LFO2VAL, DCYSUS}
    // 13: {IFATN, IP}         14: {FMMOD, PEFE}
    // 15: {FM2FRQ2, TREMFRQ}
    (* ramstyle = "M10K" *) logic [31:0] vreg_a [0:511];
    logic [8:0]  va_raddr, va_waddr;
    logic        va_we;
    logic [31:0] va_wdata, va_q;

    always_ff @(posedge clk_aud) begin
        va_q <= vreg_a[va_raddr];
        if (va_we) vreg_a[va_waddr] <= va_wdata;
    end

    // Voice Internal DSP & Cache M10K: 32 voices x 8 words x 32b (2 M10Ks)
    //  0: {s1, s0} (4-word sample cache low)
    //  1: {s3, s2} (4-word sample cache high)
    //  2: {valid, 7'd0, cache_base[23:0]}
    //  3: EG2 state {stage[2:0], 1'b0, cnt[11:0], level[15:0]}
    //  4: EG1 state {stage[2:0], 1'b0, cnt[11:0], level[15:0]}
    //  5: LFO phases {lfo2_ph[15:0], lfo1_ph[15:0]}
    //  6: LFO delays {lfo2_del[15:0], lfo1_del[15:0]}
    (* ramstyle = "M10K" *) logic [31:0] vreg_b [0:255];
    logic [7:0]  vb_raddr, vb_waddr;
    logic        vb_we;
    logic [31:0] vb_wdata, vb_q;

    always_ff @(posedge clk_aud) begin
        vb_q <= vreg_b[vb_raddr];
        if (vb_we) vreg_b[vb_waddr] <= vb_wdata;
    end

    // INIT1..INIT4 FX Microcode / Parameter RAM: 128 x 16-bit (1 M10K)
    (* ramstyle = "M10K" *) logic [15:0] init_ram [0:127];
    logic [6:0]  init_raddr, init_waddr;
    logic        init_we;
    logic [15:0] init_wdata, init_q;

    always_ff @(posedge clk_aud) begin
        init_q <= init_ram[init_raddr];
        if (init_we) init_ram[init_waddr] <= init_wdata;
    end

    // Global EMU8000 registers
    logic [7:0]  ptr_q;          // {reg[2:0], ch[4:0]}
    logic        frame_tog_q;    // Bit 12 (0x1000) of Pointer read
    logic [15:0] wc_q;           // 44.1 kHz sample counter
    logic [15:0] hwcf1_q, hwcf2_q, hwcf3_q;
    logic [31:0] hwcf4_q, hwcf5_q, hwcf6_q, hwcf7_q;

    // Sample memory streaming (SMALR/SMARR/SMALW/SMARW + SMLD/SMRD with 1-word prefetch)
    logic [23:0] smalr_q, smarr_q, smalw_q, smarw_q;
    logic [15:0] smld_pref_q, smrd_pref_q;
    logic        smalr_pend_q, smarr_pend_q;
    logic        smalw_pend_q, smarw_pend_q;
    logic [15:0] smalw_data_q, smarw_data_q;
    logic [23:0] smalw_req_addr_q, smarw_req_addr_q;

    // Reset sweep state
    logic        rst_sweep_q;
    logic [8:0]  rst_idx_q;

    // Host register access handshake state
    typedef enum logic [2:0] {
        H_IDLE   = 3'd0,
        H_WAIT   = 3'd1,
        H_RD1    = 3'd2,
        H_RD2    = 3'd3,
        H_WR     = 3'd4,
        H_DONE   = 3'd5
    } host_st_e;

    host_st_e    h_st_q;
    logic        h_wr_q;
    logic [2:0]  h_port_q;
    logic [15:0] h_wdata_q;
    logic [15:0] h_rdata_q;
    logic [4:0]  h_ch_q;
    logic [3:0]  h_va_slot_q;
    logic        h_va_hi_q;
    logic        h_is_va_q;
    logic        h_is_init_q;
    logic [6:0]  h_init_addr_q;

    // Voice SDRAM cache refill pipeline (slots 0..31)
    logic [31:0] pf_ccca_q, pf_psst_q, pf_csl_q;
    logic        pf_valid_q;
    logic [25:0] pf_a0_q, pf_a1_q, pf_a2_q, pf_a3_q;
    logic [23:0] active_pf_base_q;
    logic        wb_pend_q;
    logic [4:0]  wb_v_q;
    logic [23:0] wb_base_q;
    logic [15:0] wb_s0_q, wb_s1_q, wb_s2_q, wb_s3_q;

    // 32-Voice Time-Shared DSP Pipeline (slots 32..63, v = slot_idx - 32, sub = 0..15)
    logic [31:0] d_cpf_q, d_ptrx_q, d_cvcf_q, d_vtft_q;
    logic [31:0] d_z2_q, d_z1_q, d_psst_q, d_csl_q, d_ccca_q;
    logic [15:0] d_s0_q, d_s1_q, d_s2_q, d_s3_q;
    logic        d_active_q;
    logic signed [31:0] d_fir_acc_q;
    logic signed [23:0] d_fir_out_q;
    logic [15:0] d_flt_g_q;
    logic signed [23:0] d_hp_q;
    logic signed [23:0] d_z1_new_q, d_z2_new_q;
    logic signed [23:0] d_vol_s_q;

    // Single time-shared signed 24x18 DSP multiplier for the 32-voice pipeline (1 DSP)
    logic signed [23:0] vmul_a;
    logic signed [17:0] vmul_b;
    logic signed [41:0] vmul_p;
    assign vmul_p = vmul_a * vmul_b;

    // 4-Bus Voice Accumulators
    logic signed [29:0] bus_dry_l_q, bus_dry_r_q, bus_rev_q, bus_cho_q;
    logic signed [23:0] fx_in_dry_l_q, fx_in_dry_r_q, fx_in_rev_q, fx_in_cho_q;
    logic               ch30_31_active_q;

    // 1,378.125 Hz Envelope & LFO Engine (updates 1 voice per frame on slots 0..2)
    logic [4:0]  eg_v_q;
    logic [31:0] eg_w9_q, eg_w10_q, eg_w11_q, eg_w12_q, eg_w13_q, eg_w14_q, eg_w15_q;
    logic [31:0] eg_b3_q, eg_b4_q, eg_b5_q, eg_b6_q;
    logic [15:0] eg_new_pt_q, eg_new_vt_q, eg_new_ft_q;
    logic [31:0] eg_new_b3_q, eg_new_b4_q, eg_new_b5_q, eg_new_b6_q;
    logic        eg_update_targets_q;
    logic [15:0] eg_pitch_val_q;
    logic [15:0] eg_ptrx_lo_q;
    logic signed [8:0]  eg_l1_tri_q, eg_l2_tri_q;
    logic signed [17:0] eg_p_acc_q, eg_f_acc_q;

    // 64-Step 24-Bit Effects Engine (Reverb + Chorus + Shelving EQ, slots 32..35)
    logic [12:0] fx_ptr_q;
    logic [12:0] fx_cho_lfo_q;
    logic signed [15:0] fx_t1_q, fx_t2_q, fx_t3_q, fx_t4_q, fx_cho_tap_q;
    logic signed [23:0] fx_damp_q;
    logic signed [23:0] fx_eq_lp_l_q, fx_eq_lp_r_q;
    logic signed [23:0] fx_rev_wr_q, fx_cho_wr_q;
    logic signed [23:0] fx_wet_l_q, fx_wet_r_q;
    logic signed [23:0] pcm_l_q, pcm_r_q;

    // Dedicated signed 24x18 DSP multiplier for the 64-step FX engine (1 DSP)
    logic signed [23:0] fmul_a;
    logic signed [17:0] fmul_b;
    logic signed [41:0] fmul_p;
    assign fmul_p = fmul_a * fmul_b;

    // Reverb & Chorus parameters (default Hall Reverb + Chorus, tunable via INIT4)
    logic [15:0] fx_rev_fb_q;
    logic [15:0] fx_rev_damp_q;
    logic [15:0] fx_rev_wet_q;
    logic [15:0] fx_cho_wet_q;

    // 16-entry Butterworth-to-resonant damping LUT (Q2.14: 23170 - Q*1270, 0 DSPs)
    function automatic logic [15:0] q_damp_lut(input logic [3:0] q);
        case (q)
            4'd0:  q_damp_lut = 16'd23170; 4'd1:  q_damp_lut = 16'd21900;
            4'd2:  q_damp_lut = 16'd20630; 4'd3:  q_damp_lut = 16'd19360;
            4'd4:  q_damp_lut = 16'd18090; 4'd5:  q_damp_lut = 16'd16820;
            4'd6:  q_damp_lut = 16'd15550; 4'd7:  q_damp_lut = 16'd14280;
            4'd8:  q_damp_lut = 16'd13010; 4'd9:  q_damp_lut = 16'd11740;
            4'd10: q_damp_lut = 16'd10470; 4'd11: q_damp_lut = 16'd9200;
            4'd12: q_damp_lut = 16'd7930;  4'd13: q_damp_lut = 16'd6660;
            4'd14: q_damp_lut = 16'd5390;  4'd15: q_damp_lut = 16'd4120;
        endcase
    endfunction

    function automatic logic [23:0] wrap_emu_addr(
        input logic [23:0] a,
        input logic [23:0] psst,
        input logic [23:0] csl
    );
        if ((csl > psst) && (a >= csl))
            wrap_emu_addr = psst + (a - csl);
        else
            wrap_emu_addr = a;
    endfunction

    function automatic logic [25:0] emu_to_sdram(input logic [23:0] a);
        if (a < 24'h20_0000)
            emu_to_sdram = AUD_EMU_ROM_WORD_BASE + {7'd0, a[18:0]};
        else
            emu_to_sdram = {2'b00, a};
    endfunction

    function automatic logic [15:0] slew_1_32(input logic [15:0] cur, input logic [15:0] tgt);
        logic signed [16:0] diff, step;
        diff = $signed({1'b0, tgt}) - $signed({1'b0, cur});
        if (diff == 17'sd0) begin
            slew_1_32 = cur;
        end else begin
            step = diff >>> 5;
            if (step == 17'sd0) step = (diff > 17'sd0) ? 17'sd1 : -17'sd1;
            slew_1_32 = 16'($signed({1'b0, cur}) + step);
        end
    endfunction

    function automatic logic [31:0] step_dahdsr(
        input logic [31:0] st,
        input logic [15:0] env_del,
        input logic [15:0] atkhld,
        input logic [15:0] dcysus
    );
        logic [2:0]  stage;
        logic [11:0] cnt;
        logic [15:0] lvl;
        logic [6:0]  atk_r, dcy_r, sus_v, hld_v;
        logic [15:0] sus_lvl, rate_inc;
        stage   = st[31:29];
        cnt     = st[27:16];
        lvl     = st[15:0];
        atk_r   = atkhld[6:0];
        hld_v   = atkhld[14:8];
        dcy_r   = dcysus[6:0];
        sus_v   = dcysus[14:8];
        sus_lvl = {sus_v, 9'd0};

        if (dcysus[7] && (stage < 3'd5)) begin
            stage = 3'd5;
        end else if (!dcysus[7] && (stage >= 3'd5)) begin
            stage = (env_del == 16'h8000) ? 3'd1 : 3'd0;
            cnt   = 12'd0;
            lvl   = 16'd0;
        end

        case (stage)
            3'd0: begin
                logic [11:0] del_target;
                del_target = (env_del < 16'h8000) ? (12'h800 - env_del[15:4]) : 12'd0;
                if (cnt >= del_target) begin stage = 3'd1; cnt = 12'd0; end
                else                         cnt   = cnt + 12'd1;
            end
            3'd1: begin
                rate_inc = (atk_r >= 7'd120) ? 16'h4000 :
                           (atk_r >= 7'd96)  ? 16'h1000 :
                           (atk_r >= 7'd64)  ? 16'h0400 :
                           (atk_r >= 7'd32)  ? 16'h0100 : 16'h0040;
                if (({1'b0, lvl} + {1'b0, rate_inc}) >= 17'h10000) begin
                    lvl = 16'hFFFF; stage = 3'd2; cnt = 12'd0;
                end else begin
                    lvl = lvl + rate_inc;
                end
            end
            3'd2: begin
                logic [11:0] hld_target;
                hld_target = {4'd0, (7'd127 - hld_v), 1'b0};
                if (cnt >= hld_target) begin stage = 3'd3; cnt = 12'd0; end
                else                         cnt   = cnt + 12'd1;
            end
            3'd3: begin
                rate_inc = (dcy_r >= 7'd120) ? 16'h2000 :
                           (dcy_r >= 7'd96)  ? 16'h0800 :
                           (dcy_r >= 7'd64)  ? 16'h0200 :
                           (dcy_r >= 7'd32)  ? 16'h0080 : 16'h0020;
                if ({1'b0, lvl} <= ({1'b0, sus_lvl} + {1'b0, rate_inc})) begin
                    lvl = sus_lvl; stage = 3'd4;
                end else begin
                    lvl = lvl - rate_inc;
                end
            end
            3'd4: lvl = sus_lvl;
            3'd5: begin
                rate_inc = (dcy_r >= 7'd120) ? 16'h2000 :
                           (dcy_r >= 7'd96)  ? 16'h0800 :
                           (dcy_r >= 7'd64)  ? 16'h0200 :
                           (dcy_r >= 7'd32)  ? 16'h0080 : 16'h0020;
                if (lvl <= rate_inc) begin lvl = 16'd0; stage = 3'd6; end
                else                       lvl = lvl - rate_inc;
            end
            default: lvl = 16'd0;
        endcase
        step_dahdsr = {stage, 1'b0, cnt, lvl};
    endfunction

    // Guaranteed free M10K windows for host ISA read/write
    wire host_slot_free = !rst_sweep_q &&
                          (((slot_idx >= 6'd3) && (slot_idx <= 6'd31) && (slot_sub >= 4'd4) && (slot_sub <= 4'd7)) ||
                           ((slot_idx >= 6'd32) && (slot_sub == 4'd14)));

    wire [4:0] dsp_v     = slot_idx[4:0];
    wire [4:0] next_pf_v = (slot_idx == 6'd63) ? 5'd0 : (slot_idx[4:0] + 5'd1);
    wire       do_pf     = (slot_idx == 6'd63) || (slot_idx <= 6'd30);

    // M10K & LUT Address/Write Mux
    always_comb begin
        va_raddr   = 9'd0;
        va_waddr   = 9'd0;
        va_we      = 1'b0;
        va_wdata   = 32'd0;
        vb_raddr   = 8'd0;
        vb_waddr   = 8'd0;
        vb_we      = 1'b0;
        vb_wdata   = 32'd0;
        init_raddr = 7'd0;
        init_waddr = 7'd0;
        init_we    = 1'b0;
        init_wdata = 16'd0;
        lut_addr   = 10'd0;

        if (rst_sweep_q) begin
            va_we    = 1'b1;
            va_waddr = rst_idx_q;
            case (rst_idx_q[3:0])
                4'd10, 4'd12: va_wdata = 32'h8000_0080;
                4'd13:        va_wdata = 32'hFFFF_E000;
                default:      va_wdata = 32'd0;
            endcase
            if (rst_idx_q < 9'd256) begin
                vb_we    = 1'b1;
                vb_waddr = rst_idx_q[7:0];
                vb_wdata = ((rst_idx_q[2:0] == 3'd3) || (rst_idx_q[2:0] == 3'd4)) ? 32'hC000_0000 : 32'd0;
            end
            if (rst_idx_q < 9'd128) begin
                init_we    = 1'b1;
                init_waddr = rst_idx_q[6:0];
                init_wdata = 16'd0;
            end
        end else begin
            if (slot_idx >= 6'd32) begin
                // 32-Voice DSP Pipeline (slots 32..63)
                case (slot_sub)
                    4'd0: begin
                        va_raddr = {dsp_v, 4'd0}; // CPF
                        vb_raddr = {dsp_v, 3'd0}; // {s1, s0}
                    end
                    4'd1: begin
                        va_raddr = {dsp_v, 4'd1}; // PTRX
                        vb_raddr = {dsp_v, 3'd1}; // {s3, s2}
                        lut_addr = {3'd0, va_q[15:11], 2'd0}; // FIR tap 0
                    end
                    4'd2: begin
                        va_raddr = {dsp_v, 4'd2}; // CVCF
                        lut_addr = {3'd0, d_cpf_q[15:11], 2'd1}; // FIR tap 1
                    end
                    4'd3: begin
                        va_raddr = {dsp_v, 4'd3}; // VTFT
                        lut_addr = {3'd0, d_cpf_q[15:11], 2'd2}; // FIR tap 2
                    end
                    4'd4: begin
                        va_raddr = {dsp_v, 4'd4}; // Z2
                        lut_addr = {3'd0, d_cpf_q[15:11], 2'd3}; // FIR tap 3
                    end
                    4'd5: begin
                        va_raddr = {dsp_v, 4'd5}; // Z1
                        lut_addr = {2'b11, d_cvcf_q[15:8]}; // LPF cutoff g
                    end
                    4'd6: va_raddr = {dsp_v, 4'd8}; // CCCA (read early for Q)
                    4'd7: va_raddr = {dsp_v, 4'd6}; // PSST
                    4'd8: va_raddr = {dsp_v, 4'd7}; // CSL
                    4'd9: begin
                        if (slot_idx == 6'd63) va_raddr = {5'd0, 4'd8}; // Prefetch v0 CCCA
                        va_we    = d_active_q;
                        va_waddr = {dsp_v, 4'd5}; // Write Z1
                        va_wdata = {d_z1_new_q, 8'd0};
                    end
                    4'd10: begin
                        if (slot_idx == 6'd63) va_raddr = {5'd0, 4'd6}; // Prefetch v0 PSST
                        va_we    = d_active_q;
                        va_waddr = {dsp_v, 4'd4}; // Write Z2
                        va_wdata = {d_z2_new_q, 8'd0};
                    end
                    4'd11: begin
                        if (slot_idx == 6'd63) va_raddr = {5'd0, 4'd7}; // Prefetch v0 CSL
                        begin
                            logic [17:0] f_step;
                            logic [15:0] cp_next;
                            f_step   = {2'b00, d_cpf_q[15:0]} + {d_cpf_q[31:16], 2'b00};
                            cp_next  = slew_1_32(d_cpf_q[31:16], d_ptrx_q[31:16]);
                            va_we    = d_active_q;
                            va_waddr = {dsp_v, 4'd0}; // Write CPF
                            va_wdata = {cp_next, f_step[15:0]};
                        end
                    end
                    4'd12: begin
                        if (slot_idx == 6'd63) vb_raddr = {5'd0, 3'd2}; // Prefetch v0 Tag
                        va_we    = d_active_q;
                        va_waddr = {dsp_v, 4'd2}; // Write CVCF
                        va_wdata = {slew_1_32(d_cvcf_q[31:16], d_vtft_q[31:16]),
                                    slew_1_32(d_cvcf_q[15:0],  d_vtft_q[15:0])};
                    end
                    4'd13: begin
                        begin
                            logic [17:0] f_step;
                            logic [23:0] a_next;
                            f_step   = {2'b00, d_cpf_q[15:0]} + {d_cpf_q[31:16], 2'b00};
                            a_next   = wrap_emu_addr(d_ccca_q[23:0] + {22'd0, f_step[17:16]},
                                                     d_psst_q[23:0], d_csl_q[23:0]);
                            va_we    = d_active_q;
                            va_waddr = {dsp_v, 4'd8}; // Write CCCA
                            va_wdata = {d_ccca_q[31:24], a_next};
                        end
                    end
                    default: ;
                endcase
            end else begin
                // Slots 0..31: EG/LFO (slots 0..2 sub 3..8), Prefetch (sub 9..12)

                if (slot_idx == 6'd0) begin
                    case (slot_sub)
                        4'd3: begin va_raddr = {eg_v_q, 4'd9};  vb_raddr = {eg_v_q, 3'd3}; end
                        4'd4: begin va_raddr = {eg_v_q, 4'd10}; vb_raddr = {eg_v_q, 3'd4}; end
                        4'd5: begin va_raddr = {eg_v_q, 4'd11}; vb_raddr = {eg_v_q, 3'd5}; end
                        4'd6: begin va_raddr = {eg_v_q, 4'd12}; vb_raddr = {eg_v_q, 3'd6}; end
                        4'd7: begin va_raddr = {eg_v_q, 4'd13}; end
                        4'd8: begin va_raddr = {eg_v_q, 4'd14}; end
                        default: ;
                    endcase
                end else if (slot_idx == 6'd1) begin
                    case (slot_sub)
                        4'd3: va_raddr = {eg_v_q, 4'd15};
                        4'd7: begin vb_we = 1'b1; vb_waddr = {eg_v_q, 3'd3}; vb_wdata = eg_new_b3_q; end
                        4'd8: begin vb_we = 1'b1; vb_waddr = {eg_v_q, 3'd4}; vb_wdata = eg_new_b4_q; end
                        default: ;
                    endcase
                end else if (slot_idx == 6'd2) begin
                    case (slot_sub)
                        4'd3: lut_addr = {2'b01, eg_pitch_val_q[11:4]};
                        4'd4: begin
                            logic [8:0] att_idx;
                            logic [7:0] eg2_att;
                            eg2_att  = 8'hFF - eg_new_b3_q[15:8];
                            att_idx  = {1'b0, eg_w13_q[23:16]} + {1'b0, eg2_att};
                            lut_addr = {2'b10, (att_idx > 9'd255) ? 8'd255 : att_idx[7:0]};
                            va_raddr = {eg_v_q, 4'd1};
                            vb_we    = 1'b1;
                            vb_waddr = {eg_v_q, 3'd5};
                            vb_wdata = eg_new_b5_q;
                        end
                        4'd5: begin vb_we = 1'b1; vb_waddr = {eg_v_q, 3'd6}; vb_wdata = eg_new_b6_q; end
                        4'd6: if (eg_update_targets_q) begin
                            va_we = 1'b1; va_waddr = {eg_v_q, 4'd3}; va_wdata = {eg_new_vt_q, eg_new_ft_q};
                        end
                        4'd7: if (eg_update_targets_q) begin
                            va_we = 1'b1; va_waddr = {eg_v_q, 4'd1}; va_wdata = {eg_new_pt_q, eg_ptrx_lo_q};
                        end
                        default: ;
                    endcase
                end

                if (do_pf) begin
                    case (slot_sub)
                        4'd9:  va_raddr = {next_pf_v, 4'd8}; // CCCA
                        4'd10: va_raddr = {next_pf_v, 4'd6}; // PSST
                        4'd11: va_raddr = {next_pf_v, 4'd7}; // CSL
                        4'd12: vb_raddr = {next_pf_v, 3'd2}; // Cache Tag
                        default: ;
                    endcase
                end
            end

            // Voice sample-cache writeback (slots 1..32, sub 0..2; writes wb_v_q to vreg_b)
            if (wb_pend_q && (slot_idx <= 6'd32) && (slot_sub <= 4'd2)) begin
                vb_we = 1'b1;
                case (slot_sub)
                    4'd0:    begin vb_waddr = {wb_v_q, 3'd0}; vb_wdata = {wb_s1_q, wb_s0_q}; end
                    4'd1:    begin vb_waddr = {wb_v_q, 3'd1}; vb_wdata = {wb_s3_q, wb_s2_q}; end
                    default: begin vb_waddr = {wb_v_q, 3'd2}; vb_wdata = {1'b1, 7'd0, wb_base_q}; end
                endcase
            end

            // Host ISA register read/write override in guaranteed free cycles
            if (h_st_q == H_RD1) begin
                if (h_is_va_q)   va_raddr   = {h_ch_q, h_va_slot_q};
                if (h_is_init_q) init_raddr = h_init_addr_q;
            end else if (h_st_q == H_WR) begin
                if (h_is_va_q) begin
                    va_we    = 1'b1;
                    va_waddr = {h_ch_q, h_va_slot_q};
                    va_wdata = h_va_hi_q ? {h_wdata_q, va_q[15:0]} : {va_q[31:16], h_wdata_q};
                    if ((h_va_slot_q == 4'd8) && !h_va_hi_q) begin
                        vb_we    = 1'b1;
                        vb_waddr = {h_ch_q, 3'd2};
                        vb_wdata = 32'd0;
                    end
                end
                if (h_is_init_q) begin
                    init_we    = 1'b1;
                    init_waddr = h_init_addr_q;
                    init_wdata = h_wdata_q;
                end
            end
        end
    end

    // Single time-shared Voice DSP multiplier operand mux (reused by EG/LFO on slots 1..2!)
    always_comb begin
        vmul_a = 24'sd0;
        vmul_b = 18'sd0;
        if (slot_idx == 6'd1) begin
            case (slot_sub)
                4'd5: begin vmul_a = {{16{eg_w14_q[15]}}, eg_w14_q[15:8]};  vmul_b = {13'd0, eg_new_b4_q[15:11]}; end
                4'd6: begin vmul_a = {{16{eg_w14_q[31]}}, eg_w14_q[31:24]}; vmul_b = {{13{eg_l1_tri_q[8]}}, eg_l1_tri_q[8:4]}; end
                4'd7: begin vmul_a = {{16{eg_w15_q[31]}}, eg_w15_q[31:24]}; vmul_b = {{13{eg_l2_tri_q[8]}}, eg_l2_tri_q[8:4]}; end
                4'd8: begin vmul_a = {{16{eg_w14_q[7]}},  eg_w14_q[7:0]};   vmul_b = {11'd0, eg_new_b4_q[15:9]}; end
                default: ;
            endcase
        end else if ((slot_idx == 6'd2) && (slot_sub == 4'd3)) begin
            vmul_a = {{16{eg_w14_q[23]}}, eg_w14_q[23:16]};
            vmul_b = {{12{eg_l1_tri_q[8]}}, eg_l1_tri_q[8:3]};
        end else if (slot_idx >= 6'd32) begin
            case (slot_sub)
                4'd2: begin vmul_a = {{8{d_s0_q[15]}}, d_s0_q}; vmul_b = {{2{lut_q[15]}}, lut_q}; end
                4'd3: begin vmul_a = {{8{d_s1_q[15]}}, d_s1_q}; vmul_b = {{2{lut_q[15]}}, lut_q}; end
                4'd4: begin vmul_a = {{8{d_s2_q[15]}}, d_s2_q}; vmul_b = {{2{lut_q[15]}}, lut_q}; end
                4'd5: begin vmul_a = {{8{d_s3_q[15]}}, d_s3_q}; vmul_b = {{2{lut_q[15]}}, lut_q}; end
                4'd7: begin
                    vmul_a = d_z1_q[31:8];
                    vmul_b = {2'b00, q_damp_lut(va_q[31:28])};
                end
                4'd8: begin
                    vmul_a = d_hp_q;
                    vmul_b = {2'b00, d_flt_g_q};
                end
                4'd9: begin
                    vmul_a = d_z1_new_q;
                    vmul_b = {2'b00, d_flt_g_q};
                end
                4'd10: begin
                    vmul_a = d_z2_new_q;
                    vmul_b = {2'b00, d_cvcf_q[31:16]};
                end
                4'd11: begin
                    vmul_a = d_vol_s_q;
                    vmul_b = {10'd0, d_psst_q[31:24]};
                end
                4'd12: begin
                    vmul_a = d_vol_s_q;
                    vmul_b = {10'd0, 8'hFF - d_psst_q[31:24]};
                end
                4'd13: begin
                    vmul_a = d_vol_s_q;
                    vmul_b = {10'd0, d_ptrx_q[15:8]};
                end
                4'd14: begin
                    vmul_a = d_vol_s_q;
                    vmul_b = {10'd0, d_csl_q[31:24]};
                end
                default: ;
            endcase
        end
    end

    // Dedicated 64-step FX DSP multiplier operand mux (slots 34..35)
    always_comb begin
        fmul_a = 24'sd0;
        fmul_b = 18'sd0;
        if (slot_idx == 6'd34) begin
            case (slot_sub)
                4'd0: begin
                    logic signed [23:0] rev_sum;
                    rev_sum = ({{8{fx_t1_q[15]}}, fx_t1_q} + {{8{fx_t2_q[15]}}, fx_t2_q} +
                               {{8{fx_t3_q[15]}}, fx_t3_q} + {{8{fx_t4_q[15]}}, fx_t4_q}) >>> 2;
                    fmul_a  = (rev_sum <<< 6) - fx_damp_q;
                    fmul_b  = {2'b00, fx_rev_damp_q};
                end
                4'd1: begin
                    fmul_a = fx_damp_q;
                    fmul_b = {2'b00, fx_rev_fb_q};
                end
                default: ;
            endcase
        end else if (slot_idx == 6'd35) begin
            case (slot_sub)
                4'd0: begin
                    fmul_a = {{8{fx_cho_tap_q[15]}}, fx_cho_tap_q} <<< 6;
                    fmul_b = 18'sd11468; // 0.35 chorus feedback
                end
                4'd2: begin
                    logic signed [23:0] wl;
                    wl     = ({{8{fx_t1_q[15]}}, fx_t1_q} - {{8{fx_t2_q[15]}}, fx_t2_q} +
                              {{8{fx_t3_q[15]}}, fx_t3_q} - {{8{fx_t4_q[15]}}, fx_t4_q}) <<< 5;
                    fmul_a = wl;
                    fmul_b = {2'b00, fx_rev_wet_q};
                end
                4'd3: begin
                    logic signed [23:0] wr;
                    wr     = ({{8{fx_t1_q[15]}}, fx_t1_q} + {{8{fx_t2_q[15]}}, fx_t2_q} -
                              {{8{fx_t3_q[15]}}, fx_t3_q} + {{8{fx_t4_q[15]}}, fx_t4_q}) <<< 5;
                    fmul_a = wr;
                    fmul_b = {2'b00, fx_rev_wet_q};
                end
                4'd4: begin
                    fmul_a = {{8{fx_cho_tap_q[15]}}, fx_cho_tap_q} <<< 6;
                    fmul_b = {2'b00, fx_cho_wet_q};
                end
                default: ;
            endcase
        end
    end

    // FX SDRAM Tank Slot Requests (slots 32..35, 16K x 16b at AUD_EMU_FX_WORD_BASE)
    logic [12:0] cho_mod_off;
    assign cho_mod_off = 13'd440 + (fx_cho_lfo_q[12] ? {5'd0, ~fx_cho_lfo_q[11:4]} : {5'd0, fx_cho_lfo_q[11:4]});

    always_comb begin
        fx_op0_valid = 1'b0; fx_op0_we = 1'b0; fx_op0_addr = 26'd0; fx_op0_wdata = 16'd0;
        fx_op1_valid = 1'b0; fx_op1_we = 1'b0; fx_op1_addr = 26'd0; fx_op1_wdata = 16'd0;

        if (en_awe && !rst_sweep_q) begin
            case (slot_idx)
                6'd32: begin
                    fx_op0_valid = 1'b1;
                    fx_op0_addr  = AUD_EMU_FX_WORD_BASE + {13'd0, (fx_ptr_q - 13'd1499)};
                    fx_op1_valid = 1'b1;
                    fx_op1_addr  = AUD_EMU_FX_WORD_BASE + {13'd0, (fx_ptr_q - 13'd2111)};
                end
                6'd33: begin
                    fx_op0_valid = 1'b1;
                    fx_op0_addr  = AUD_EMU_FX_WORD_BASE + {13'd0, (fx_ptr_q - 13'd2801)};
                    fx_op1_valid = 1'b1;
                    fx_op1_addr  = AUD_EMU_FX_WORD_BASE + {13'd0, (fx_ptr_q - 13'd3571)};
                end
                6'd34: begin
                    fx_op0_valid = 1'b1;
                    fx_op0_addr  = AUD_EMU_FX_WORD_BASE + {12'd0, 1'b1, (fx_ptr_q - cho_mod_off)};
                end
                6'd35: begin
                    fx_op0_valid = 1'b1;
                    fx_op0_we    = 1'b1;
                    fx_op0_addr  = AUD_EMU_FX_WORD_BASE + {13'd0, fx_ptr_q};
                    fx_op0_wdata = fx_rev_wr_q[21:6];
                    fx_op1_valid = 1'b1;
                    fx_op1_we    = 1'b1;
                    fx_op1_addr  = AUD_EMU_FX_WORD_BASE + {12'd0, 1'b1, fx_ptr_q};
                    fx_op1_wdata = fx_cho_wr_q[21:6];
                end
                default: ;
            endcase
        end
    end

    // Host Sample Memory SDRAM Request Arbitration
    always_comb begin
        sm_sdram_req = AUD_SDRAM_REQ_IDLE;
        if (en_awe && !rst_sweep_q) begin
            if (smalw_pend_q) begin
                sm_sdram_req.valid     = 1'b1;
                sm_sdram_req.we        = 1'b1;
                sm_sdram_req.word_addr = emu_to_sdram(smalw_req_addr_q);
                sm_sdram_req.wdata     = smalw_data_q;
                sm_sdram_req.be        = 2'b11;
            end else if (smarw_pend_q) begin
                sm_sdram_req.valid     = 1'b1;
                sm_sdram_req.we        = 1'b1;
                sm_sdram_req.word_addr = emu_to_sdram(smarw_req_addr_q);
                sm_sdram_req.wdata     = smarw_data_q;
                sm_sdram_req.be        = 2'b11;
            end else if (smalr_pend_q) begin
                sm_sdram_req.valid     = 1'b1;
                sm_sdram_req.we        = 1'b0;
                sm_sdram_req.word_addr = emu_to_sdram(smalr_q);
                sm_sdram_req.be        = 2'b11;
            end else if (smarr_pend_q) begin
                sm_sdram_req.valid     = 1'b1;
                sm_sdram_req.we        = 1'b0;
                sm_sdram_req.word_addr = emu_to_sdram(smarr_q);
                sm_sdram_req.be        = 2'b11;
            end
        end
    end

    // Main sequential engine
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            rst_sweep_q         <= 1'b1;
            rst_idx_q           <= 9'd0;
            ptr_q               <= 8'd0;
            frame_tog_q         <= 1'b0;
            wc_q                <= 16'd0;
            hwcf1_q             <= 16'h0059;
            hwcf2_q             <= 16'h0020;
            hwcf3_q             <= 16'h0004;
            hwcf4_q             <= 32'd0;
            hwcf5_q             <= 32'h0000_0083;
            hwcf6_q             <= 32'h0000_8000;
            hwcf7_q             <= 32'd0;

            smalr_q             <= 24'd0;
            smarr_q             <= 24'd0;
            smalw_q             <= 24'd0;
            smarw_q             <= 24'd0;
            smld_pref_q         <= 16'd0;
            smrd_pref_q         <= 16'd0;
            smalr_pend_q        <= 1'b0;
            smarr_pend_q        <= 1'b0;
            smalw_pend_q        <= 1'b0;
            smarw_pend_q        <= 1'b0;
            smalw_data_q        <= 16'd0;
            smarw_data_q        <= 16'd0;
            smalw_req_addr_q    <= 24'd0;
            smarw_req_addr_q    <= 24'd0;

            h_st_q              <= H_IDLE;
            h_wr_q              <= 1'b0;
            h_port_q            <= 3'd0;
            h_wdata_q           <= 16'd0;
            h_rdata_q           <= 16'd0;
            h_ch_q              <= 5'd0;
            h_va_slot_q         <= 4'd0;
            h_va_hi_q           <= 1'b0;
            h_is_va_q           <= 1'b0;
            h_is_init_q         <= 1'b0;
            h_init_addr_q       <= 7'd0;

            pf_ccca_q           <= 32'd0;
            pf_psst_q           <= 32'd0;
            pf_csl_q            <= 32'd0;
            pf_valid_q          <= 1'b0;
            pf_a0_q             <= 26'd0;
            pf_a1_q             <= 26'd0;
            pf_a2_q             <= 26'd0;
            pf_a3_q             <= 26'd0;
            active_pf_base_q    <= 24'd0;
            wb_pend_q           <= 1'b0;
            wb_v_q              <= 5'd0;
            wb_base_q           <= 24'd0;
            wb_s0_q             <= 16'd0;
            wb_s1_q             <= 16'd0;
            wb_s2_q             <= 16'd0;
            wb_s3_q             <= 16'd0;

            d_cpf_q             <= 32'd0;
            d_ptrx_q            <= 32'd0;
            d_cvcf_q            <= 32'd0;
            d_vtft_q            <= 32'd0;
            d_z2_q              <= 32'd0;
            d_z1_q              <= 32'd0;
            d_psst_q            <= 32'd0;
            d_csl_q             <= 32'd0;
            d_ccca_q            <= 32'd0;
            d_s0_q              <= 16'd0;
            d_s1_q              <= 16'd0;
            d_s2_q              <= 16'd0;
            d_s3_q              <= 16'd0;
            d_active_q          <= 1'b0;
            d_fir_acc_q         <= 32'sd0;
            d_fir_out_q         <= 24'sd0;
            d_flt_g_q           <= 16'd27000;
            d_hp_q              <= 24'sd0;
            d_z1_new_q          <= 24'sd0;
            d_z2_new_q          <= 24'sd0;
            d_vol_s_q           <= 24'sd0;

            bus_dry_l_q         <= 30'sd0;
            bus_dry_r_q         <= 30'sd0;
            bus_rev_q           <= 30'sd0;
            bus_cho_q           <= 30'sd0;
            fx_in_dry_l_q       <= 24'sd0;
            fx_in_dry_r_q       <= 24'sd0;
            fx_in_rev_q         <= 24'sd0;
            fx_in_cho_q         <= 24'sd0;
            ch30_31_active_q    <= 1'b0;

            eg_v_q              <= 5'd0;
            eg_w9_q             <= 32'd0;
            eg_w10_q            <= 32'd0;
            eg_w11_q            <= 32'd0;
            eg_w12_q            <= 32'd0;
            eg_w13_q            <= 32'd0;
            eg_w14_q            <= 32'd0;
            eg_w15_q            <= 32'd0;
            eg_b3_q             <= 32'd0;
            eg_b4_q             <= 32'd0;
            eg_b5_q             <= 32'd0;
            eg_b6_q             <= 32'd0;
            eg_new_pt_q         <= 16'h4000;
            eg_new_vt_q         <= 16'd0;
            eg_new_ft_q         <= 16'hFFFF;
            eg_new_b3_q         <= 32'd0;
            eg_new_b4_q         <= 32'd0;
            eg_new_b5_q         <= 32'd0;
            eg_new_b6_q         <= 32'd0;
            eg_update_targets_q <= 1'b0;
            eg_pitch_val_q      <= 16'hE000;
            eg_ptrx_lo_q        <= 16'd0;
            eg_l1_tri_q         <= 9'sd0;
            eg_l2_tri_q         <= 9'sd0;
            eg_p_acc_q          <= 18'sd0;
            eg_f_acc_q          <= 18'sd0;

            fx_ptr_q            <= 13'd0;
            fx_cho_lfo_q        <= 13'd0;
            fx_t1_q             <= 16'sd0;
            fx_t2_q             <= 16'sd0;
            fx_t3_q             <= 16'sd0;
            fx_t4_q             <= 16'sd0;
            fx_cho_tap_q        <= 16'sd0;
            fx_damp_q           <= 24'sd0;
            fx_eq_lp_l_q        <= 24'sd0;
            fx_eq_lp_r_q        <= 24'sd0;
            fx_rev_wr_q         <= 24'sd0;
            fx_cho_wr_q         <= 24'sd0;
            fx_wet_l_q          <= 24'sd0;
            fx_wet_r_q          <= 24'sd0;
            pcm_l_q             <= 24'sd0;
            pcm_r_q             <= 24'sd0;

            fx_rev_fb_q         <= 16'd23600;
            fx_rev_damp_q       <= 16'd14745;
            fx_rev_wet_q        <= 16'd21300;
            fx_cho_wet_q        <= 16'd13107;
        end else begin
            if (rst_sweep_q) begin
                if (rst_idx_q == 9'h1FF) rst_sweep_q <= 1'b0;
                else                     rst_idx_q   <= rst_idx_q + 9'd1;
            end

            if (frame_end) begin
                frame_tog_q  <= ~frame_tog_q;
                wc_q         <= wc_q + 16'd1;
                eg_v_q       <= wc_q[4:0];
                fx_ptr_q     <= fx_ptr_q + 13'd1;
                fx_cho_lfo_q <= fx_cho_lfo_q + 13'd3;
            end

            // Sample Memory SDRAM completion
            if (sm_sdram_rsp.ready) begin
                if (smalw_pend_q) begin
                    smalw_pend_q <= 1'b0;
                end else if (smarw_pend_q) begin
                    smarw_pend_q <= 1'b0;
                end else if (smalr_pend_q) begin
                    smalr_pend_q <= 1'b0;
                    smld_pref_q  <= sm_sdram_rsp.rdata;
                    smalr_q      <= smalr_q + 24'd1;
                end else if (smarr_pend_q) begin
                    smarr_pend_q <= 1'b0;
                    smrd_pref_q  <= sm_sdram_rsp.rdata;
                    smarr_q      <= smarr_q + 24'd1;
                end
            end

            // Host ISA Register Access FSM
            case (h_st_q)
                H_IDLE: begin
                    if (reg_req && !rst_sweep_q) begin
                        logic [2:0] r;
                        logic [4:0] c;
                        r = ptr_q[7:5];
                        c = ptr_q[4:0];
                        h_wr_q        <= reg_wr;
                        h_port_q      <= port_sel;
                        h_wdata_q     <= reg_wdata;
                        h_ch_q        <= c;
                        h_is_va_q     <= 1'b0;
                        h_is_init_q   <= 1'b0;
                        h_va_slot_q   <= 4'd0;
                        h_va_hi_q     <= 1'b0;
                        h_init_addr_q <= 7'd0;

                        if (port_sel == 3'd5) begin
                            if (reg_wr) ptr_q <= reg_wdata[7:0];
                            h_rdata_q <= {3'd0, frame_tog_q, 4'd0, ptr_q};
                            h_st_q    <= H_DONE;
                        end else if ((port_sel == 3'd4) && (r == 3'd7)) begin
                            h_rdata_q <= 16'h000C;
                            h_st_q    <= H_DONE;
                        end else if (((port_sel == 3'd2) || (port_sel == 3'd3)) && (r == 3'd1)) begin
                            h_st_q <= H_DONE;
                            case (c)
                                5'd9:  if (reg_wr) begin if (port_sel == 3'd2) hwcf4_q[15:0] <= reg_wdata; else hwcf4_q[31:16] <= reg_wdata; end
                                       else h_rdata_q <= (port_sel == 3'd2) ? hwcf4_q[15:0] : hwcf4_q[31:16];
                                5'd10: if (reg_wr) begin if (port_sel == 3'd2) hwcf5_q[15:0] <= reg_wdata; else hwcf5_q[31:16] <= reg_wdata; end
                                       else h_rdata_q <= (port_sel == 3'd2) ? hwcf5_q[15:0] : hwcf5_q[31:16];
                                5'd11: if (reg_wr) begin if (port_sel == 3'd2) hwcf6_q[15:0] <= reg_wdata; else hwcf6_q[31:16] <= reg_wdata; end
                                       else h_rdata_q <= (port_sel == 3'd2) ? hwcf6_q[15:0] : hwcf6_q[31:16];
                                5'd12: if (reg_wr) begin if (port_sel == 3'd2) hwcf7_q[15:0] <= reg_wdata; else hwcf7_q[31:16] <= reg_wdata; end
                                       else h_rdata_q <= (port_sel == 3'd2) ? hwcf7_q[15:0] : hwcf7_q[31:16];
                                5'd20: begin
                                    if (reg_wr) begin
                                        if (port_sel == 3'd2) smalr_q[15:0] <= reg_wdata;
                                        else begin smalr_q[23:16] <= reg_wdata[7:0]; smalr_pend_q <= 1'b1; end
                                    end else begin
                                        h_rdata_q <= (port_sel == 3'd2) ? smalr_q[15:0] : {smalr_pend_q, 7'd0, smalr_q[23:16]};
                                    end
                                end
                                5'd21: begin
                                    if (reg_wr) begin
                                        if (port_sel == 3'd2) smarr_q[15:0] <= reg_wdata;
                                        else begin smarr_q[23:16] <= reg_wdata[7:0]; smarr_pend_q <= 1'b1; end
                                    end else begin
                                        h_rdata_q <= (port_sel == 3'd2) ? smarr_q[15:0] : {smarr_pend_q, 7'd0, smarr_q[23:16]};
                                    end
                                end
                                5'd22: begin
                                    if (reg_wr) begin
                                        if (port_sel == 3'd2) smalw_q[15:0]  <= reg_wdata;
                                        else                  smalw_q[23:16] <= reg_wdata[7:0];
                                    end else begin
                                        h_rdata_q <= (port_sel == 3'd2) ? smalw_q[15:0] : {smalw_pend_q, 7'd0, smalw_q[23:16]};
                                    end
                                end
                                5'd23: begin
                                    if (reg_wr) begin
                                        if (port_sel == 3'd2) smarw_q[15:0]  <= reg_wdata;
                                        else                  smarw_q[23:16] <= reg_wdata[7:0];
                                    end else begin
                                        h_rdata_q <= (port_sel == 3'd2) ? smarw_q[15:0] : {smarw_pend_q, 7'd0, smarw_q[23:16]};
                                    end
                                end
                                5'd26: begin
                                    if (port_sel == 3'd2) begin
                                        if (reg_wr) begin
                                            if (smalw_pend_q) begin
                                                h_st_q <= H_WAIT;
                                            end else begin
                                                if (smalw_q >= 24'h20_0000) begin
                                                    smalw_req_addr_q <= smalw_q;
                                                    smalw_data_q     <= reg_wdata;
                                                    smalw_pend_q     <= 1'b1;
                                                end
                                                smalw_q <= smalw_q + 24'd1;
                                            end
                                        end else begin
                                            if (smalr_pend_q) begin
                                                h_st_q <= H_WAIT;
                                            end else begin
                                                h_rdata_q    <= smld_pref_q;
                                                smalr_pend_q <= 1'b1;
                                            end
                                        end
                                    end else begin
                                        if (reg_wr) begin
                                            if (smarw_pend_q) begin
                                                h_st_q <= H_WAIT;
                                            end else begin
                                                if (smarw_q >= 24'h20_0000) begin
                                                    smarw_req_addr_q <= smarw_q;
                                                    smarw_data_q     <= reg_wdata;
                                                    smarw_pend_q     <= 1'b1;
                                                end
                                                smarw_q <= smarw_q + 24'd1;
                                            end
                                        end else begin
                                            if (smarr_pend_q) begin
                                                h_st_q <= H_WAIT;
                                            end else begin
                                                h_rdata_q    <= smrd_pref_q;
                                                smarr_pend_q <= 1'b1;
                                            end
                                        end
                                    end
                                end
                                5'd27: h_rdata_q <= wc_q;
                                5'd29: if (reg_wr) hwcf1_q <= reg_wdata; else h_rdata_q <= hwcf1_q;
                                5'd30: if (reg_wr) hwcf2_q <= reg_wdata; else h_rdata_q <= hwcf2_q;
                                5'd31: if (reg_wr) hwcf3_q <= reg_wdata; else h_rdata_q <= hwcf3_q;
                                default: h_rdata_q <= 16'd0;
                            endcase
                        end else if (((port_sel == 3'd2) || (port_sel == 3'd3)) && ((r == 3'd2) || (r == 3'd3))) begin
                            h_is_init_q   <= 1'b1;
                            h_init_addr_q <= {r[0], (port_sel == 3'd3), c};
                            if (reg_wr && (r == 3'd3) && (port_sel == 3'd3)) begin
                                if ((c == 5'd0) && (reg_wdata != 16'd0)) fx_rev_fb_q   <= {1'b0, reg_wdata[14:0]};
                                if ((c == 5'd1) && (reg_wdata != 16'd0)) fx_rev_damp_q <= {1'b0, reg_wdata[14:0]};
                                if ((c == 5'd2) && (reg_wdata != 16'd0)) fx_rev_wet_q  <= {1'b0, reg_wdata[14:0]};
                                if ((c == 5'd3) && (reg_wdata != 16'd0)) fx_cho_wet_q  <= {1'b0, reg_wdata[14:0]};
                            end
                            h_st_q <= H_WAIT;
                        end else begin
                            h_is_va_q <= 1'b1;
                            case (port_sel)
                                3'd0: begin h_va_slot_q <= {1'b0, r}; h_va_hi_q <= 1'b0; end
                                3'd1: begin h_va_slot_q <= {1'b0, r}; h_va_hi_q <= 1'b1; end
                                3'd2: begin
                                    if (r == 3'd0) begin h_va_slot_q <= 4'd8; h_va_hi_q <= 1'b0; end
                                    else begin h_va_slot_q <= 4'd9 + {2'd0, r[1:0]}; h_va_hi_q <= 1'b0; end
                                end
                                3'd3: begin
                                    if (r == 3'd0) begin h_va_slot_q <= 4'd8; h_va_hi_q <= 1'b1; end
                                    else begin h_va_slot_q <= 4'd9 + {2'd0, r[1:0]}; h_va_hi_q <= 1'b1; end
                                end
                                3'd4: begin
                                    case (r)
                                        3'd0: begin h_va_slot_q <= 4'd13; h_va_hi_q <= 1'b0; end
                                        3'd1: begin h_va_slot_q <= 4'd13; h_va_hi_q <= 1'b1; end
                                        3'd2: begin h_va_slot_q <= 4'd14; h_va_hi_q <= 1'b0; end
                                        3'd3: begin h_va_slot_q <= 4'd14; h_va_hi_q <= 1'b1; end
                                        3'd4: begin h_va_slot_q <= 4'd15; h_va_hi_q <= 1'b0; end
                                        3'd5: begin h_va_slot_q <= 4'd15; h_va_hi_q <= 1'b1; end
                                        default: h_is_va_q <= 1'b0;
                                    endcase
                                end
                                default: h_is_va_q <= 1'b0;
                            endcase
                            h_st_q <= H_WAIT;
                        end
                    end
                end

                H_WAIT: begin
                    if (!h_is_va_q && !h_is_init_q) begin
                        if (h_port_q == 3'd2) begin
                            if (h_wr_q && !smalw_pend_q) begin
                                if (smalw_q >= 24'h20_0000) begin
                                    smalw_req_addr_q <= smalw_q;
                                    smalw_data_q     <= h_wdata_q;
                                    smalw_pend_q     <= 1'b1;
                                end
                                smalw_q <= smalw_q + 24'd1;
                                h_st_q  <= H_DONE;
                            end else if (!h_wr_q && !smalr_pend_q) begin
                                h_rdata_q    <= smld_pref_q;
                                smalr_pend_q <= 1'b1;
                                h_st_q       <= H_DONE;
                            end
                        end else begin
                            if (h_wr_q && !smarw_pend_q) begin
                                if (smarw_q >= 24'h20_0000) begin
                                    smarw_req_addr_q <= smarw_q;
                                    smarw_data_q     <= h_wdata_q;
                                    smarw_pend_q     <= 1'b1;
                                end
                                smarw_q <= smarw_q + 24'd1;
                                h_st_q  <= H_DONE;
                            end else if (!h_wr_q && !smarr_pend_q) begin
                                h_rdata_q    <= smrd_pref_q;
                                smarr_pend_q <= 1'b1;
                                h_st_q       <= H_DONE;
                            end
                        end
                    end else if (host_slot_free) begin
                        h_st_q <= H_RD1;
                    end
                end

                H_RD1: h_st_q <= h_wr_q ? H_WR : H_RD2;
                H_RD2: begin
                    if (h_is_init_q) h_rdata_q <= init_q;
                    else             h_rdata_q <= h_va_hi_q ? va_q[31:16] : va_q[15:0];
                    h_st_q <= H_DONE;
                end
                H_WR:   h_st_q <= H_DONE;
                H_DONE: h_st_q <= H_IDLE;
                default: h_st_q <= H_IDLE;
            endcase

            // Prefetch next voice's SDRAM sample cache request (sub 10..13 of slot 63 and 0..30)
            if (!rst_sweep_q && do_pf) begin
                case (slot_sub)
                    4'd10: pf_ccca_q <= va_q;
                    4'd11: pf_psst_q <= va_q;
                    4'd12: pf_csl_q  <= va_q;
                    4'd13: begin
                        logic        cache_hit;
                        logic [23:0] a0, a1, a2, a3;
                        cache_hit = vb_q[31] && (vb_q[23:0] == pf_ccca_q[23:0]);
                        a0 = pf_ccca_q[23:0];
                        a1 = wrap_emu_addr(a0 + 24'd1, pf_psst_q[23:0], pf_csl_q[23:0]);
                        a2 = wrap_emu_addr(a0 + 24'd2, pf_psst_q[23:0], pf_csl_q[23:0]);
                        a3 = wrap_emu_addr(a0 + 24'd3, pf_psst_q[23:0], pf_csl_q[23:0]);
                        pf_valid_q <= en_awe && !pf_ccca_q[26] && !cache_hit;
                        pf_a0_q    <= emu_to_sdram(a0);
                        pf_a1_q    <= emu_to_sdram(a1);
                        pf_a2_q    <= emu_to_sdram(a2);
                        pf_a3_q    <= emu_to_sdram(a3);
                    end
                    default: ;
                endcase
            end

            // Remember the base address of the voice currently being fetched at slot_sub == 1
            if ((slot_idx <= 6'd31) && (slot_sub == 4'd1)) begin
                active_pf_base_q <= pf_ccca_q[23:0];
            end

            // Capture voice SDRAM refill response at slot_sub == 15 -> write back at next slot sub 0..2
            if ((slot_idx <= 6'd32) && (slot_sub == 4'd2) && wb_pend_q) begin
                wb_pend_q <= 1'b0;
            end
            if (v_sdram_rvalid && (slot_idx <= 6'd31)) begin
                wb_pend_q <= 1'b1;
                wb_v_q    <= slot_idx[4:0];
                wb_base_q <= active_pf_base_q;
                wb_s0_q   <= v_sdram_rdata0;
                wb_s1_q   <= v_sdram_rdata1;
                wb_s2_q   <= v_sdram_rdata2;
                wb_s3_q   <= v_sdram_rdata3;
            end

            // 1,378.125 Hz EG1/EG2 & LFO1/LFO2 engine (slots 0..2, 1 voice per frame)
            if (!rst_sweep_q) begin
                if (slot_idx == 6'd0) begin
                    case (slot_sub)
                        4'd4: begin eg_w9_q  <= va_q; eg_b3_q <= vb_q; end
                        4'd5: begin eg_w10_q <= va_q; eg_b4_q <= vb_q; end
                        4'd6: begin eg_w11_q <= va_q; eg_b5_q <= vb_q; end
                        4'd7: begin eg_w12_q <= va_q; eg_b6_q <= vb_q; end
                        4'd8: eg_w13_q <= va_q;
                        4'd9: eg_w14_q <= va_q;
                        default: ;
                    endcase
                end else if (slot_idx == 6'd1) begin
                    case (slot_sub)
                        4'd4: begin
                            logic [15:0] l1_ph, l2_ph, l1_del, l2_del;
                            eg_w15_q    <= va_q;
                            eg_new_b3_q <= step_dahdsr(eg_b3_q, eg_w9_q[15:0],  eg_w9_q[31:16],  eg_w10_q[15:0]);
                            eg_new_b4_q <= step_dahdsr(eg_b4_q, eg_w11_q[15:0], eg_w11_q[31:16], eg_w12_q[15:0]);

                            l1_del = eg_b6_q[15:0];
                            l2_del = eg_b6_q[31:16];
                            l1_ph  = eg_b5_q[15:0];
                            l2_ph  = eg_b5_q[31:16];
                            if (l1_del < (16'h8000 - eg_w10_q[31:16])) l1_del = l1_del + 16'd1;
                            else                                       l1_ph  = l1_ph + {8'd0, va_q[7:0]};
                            if (l2_del < (16'h8000 - eg_w12_q[31:16])) l2_del = l2_del + 16'd1;
                            else                                       l2_ph  = l2_ph + {8'd0, va_q[23:16]};
                            eg_new_b5_q <= {l2_ph, l1_ph};
                            eg_new_b6_q <= {l2_del, l1_del};

                            eg_l1_tri_q <= l1_ph[15] ? ($signed({1'b0, ~l1_ph[14:7]}) - 9'sd128) :
                                                       ($signed({1'b0, l1_ph[14:7]})  - 9'sd128);
                            eg_l2_tri_q <= l2_ph[15] ? ($signed({1'b0, ~l2_ph[14:7]}) - 9'sd128) :
                                                       ($signed({1'b0, l2_ph[14:7]})  - 9'sd128);
                            eg_update_targets_q <= !eg_w10_q[15] && (eg_w10_q[15:0] != 16'h0080);
                        end
                        4'd5: eg_p_acc_q <= $signed({2'b00, eg_w13_q[15:0]}) + $signed(vmul_p[17:0]);
                        4'd6: eg_p_acc_q <= eg_p_acc_q + $signed(vmul_p[17:0]);
                        4'd7: begin
                            logic signed [17:0] pm;
                            pm = eg_p_acc_q + $signed(vmul_p[17:0]);
                            if (pm < 18'sd0)          eg_pitch_val_q <= 16'd0;
                            else if (pm > 18'sd65535) eg_pitch_val_q <= 16'hFFFF;
                            else                      eg_pitch_val_q <= pm[15:0];
                        end
                        4'd8: eg_f_acc_q <= $signed({2'b00, eg_w13_q[31:24], 8'd0}) + $signed(vmul_p[17:0]);
                        default: ;
                    endcase
                end else if (slot_idx == 6'd2) begin
                    case (slot_sub)
                        4'd3: begin
                            logic signed [17:0] fm;
                            fm = eg_f_acc_q + $signed(vmul_p[17:0]);
                            if (fm < 18'sd0)          eg_new_ft_q <= 16'd0;
                            else if (fm > 18'sd65535) eg_new_ft_q <= 16'hFFFF;
                            else                      eg_new_ft_q <= fm[15:0];
                        end
                        4'd4: begin
                            logic [3:0] oct;
                            oct = eg_pitch_val_q[15:12];
                            if (oct == 4'hF)      eg_new_pt_q <= (lut_q >= 16'h8000) ? 16'hFFFF : (lut_q << 1);
                            else if (oct == 4'hE) eg_new_pt_q <= lut_q;
                            else                  eg_new_pt_q <= lut_q >> (4'hE - oct);
                        end
                        4'd5: begin
                            eg_new_vt_q  <= {lut_q[14:0], 1'b0};
                            eg_ptrx_lo_q <= va_q[15:0];
                        end
                        default: ;
                    endcase
                end
            end

            // 32-Voice DSP Pipeline (slots 32..63, sub 0..15)
            if (!rst_sweep_q && (slot_idx >= 6'd32)) begin
                if ((slot_idx == 6'd32) && (slot_sub == 4'd0)) begin
                    bus_dry_l_q      <= 30'sd0;
                    bus_dry_r_q      <= 30'sd0;
                    bus_rev_q        <= 30'sd0;
                    bus_cho_q        <= 30'sd0;
                    ch30_31_active_q <= 1'b0;
                end

                case (slot_sub)
                    4'd1: begin d_cpf_q  <= va_q; d_s0_q <= vb_q[15:0]; d_s1_q <= vb_q[31:16]; end
                    4'd2: begin
                        d_ptrx_q    <= va_q;
                        d_s2_q      <= vb_q[15:0];
                        d_s3_q      <= vb_q[31:16];
                        d_fir_acc_q <= vmul_p[31:0];
                    end
                    4'd3: begin d_cvcf_q <= va_q; d_fir_acc_q <= d_fir_acc_q + vmul_p[31:0]; end
                    4'd4: begin d_vtft_q <= va_q; d_fir_acc_q <= d_fir_acc_q + vmul_p[31:0]; end
                    4'd5: begin
                        logic signed [31:0] fsum;
                        d_z2_q <= va_q;
                        fsum   = d_fir_acc_q + vmul_p[31:0];
                        if ((dsp_v == 5'd30) && hwcf3_q[2] && (d_cvcf_q[31:16] != 16'd0) && (d_cpf_q[31:16] == 16'd0)) begin
                            d_fir_out_q      <= {{2{opl3_l[15]}}, opl3_l, 6'd0};
                            ch30_31_active_q <= 1'b1;
                        end else if ((dsp_v == 5'd31) && hwcf3_q[2] && (d_cvcf_q[31:16] != 16'd0) && (d_cpf_q[31:16] == 16'd0)) begin
                            d_fir_out_q      <= {{2{opl3_r[15]}}, opl3_r, 6'd0};
                            ch30_31_active_q <= 1'b1;
                        end else begin
                            d_fir_out_q <= fsum[30:7];
                        end
                    end
                    4'd6: begin
                        d_z1_q    <= va_q;
                        d_flt_g_q <= (lut_q > 16'd24000) ? 16'd24000 : lut_q;
                    end
                    4'd7: begin
                        logic signed [25:0] hp_tmp;
                        logic signed [23:0] damp_z1;
                        d_ccca_q   <= va_q;
                        d_active_q <= en_awe && !va_q[26] &&
                                      ((d_cvcf_q[31:16] != 16'd0) || (d_vtft_q[31:16] != 16'd0));
                        damp_z1     = vmul_p[37:14];
                        hp_tmp      = $signed({{2{d_fir_out_q[23]}}, d_fir_out_q}) -
                                      $signed({{2{d_z2_q[31]}}, d_z2_q[31:8]}) -
                                      $signed({{2{damp_z1[23]}}, damp_z1});
                        if (hp_tmp > 26'sd8388607)       d_hp_q <= 24'sd8388607;
                        else if (hp_tmp < -26'sd8388608) d_hp_q <= 24'sh800000;
                        else                             d_hp_q <= hp_tmp[23:0];
                    end
                    4'd8: begin
                        logic signed [24:0] z1_tmp;
                        d_psst_q <= va_q;
                        z1_tmp   = $signed({d_z1_q[31], d_z1_q[31:8]}) + $signed({vmul_p[39], vmul_p[38:15]});
                        if (z1_tmp > 25'sd8388607)       d_z1_new_q <= 24'sd8388607;
                        else if (z1_tmp < -25'sd8388608) d_z1_new_q <= 24'sh800000;
                        else                             d_z1_new_q <= z1_tmp[23:0];
                    end
                    4'd9: begin
                        logic signed [24:0] z2_tmp;
                        d_csl_q    <= va_q;
                        z2_tmp     = $signed({d_z2_q[31], d_z2_q[31:8]}) + $signed({vmul_p[39], vmul_p[38:15]});
                        if (z2_tmp > 25'sd8388607)       d_z2_new_q <= 24'sd8388607;
                        else if (z2_tmp < -25'sd8388608) d_z2_new_q <= 24'sh800000;
                        else                             d_z2_new_q <= z2_tmp[23:0];
                    end
                    4'd10: d_vol_s_q <= d_active_q ? vmul_p[39:16] : 24'sd0;
                    4'd11: if (d_active_q) bus_dry_l_q <= bus_dry_l_q + {{6{vmul_p[31]}}, vmul_p[31:8]};
                    4'd12: if (d_active_q) bus_dry_r_q <= bus_dry_r_q + {{6{vmul_p[31]}}, vmul_p[31:8]};
                    4'd13: if (d_active_q) bus_rev_q   <= bus_rev_q   + {{6{vmul_p[31]}}, vmul_p[31:8]};
                    4'd14: if (d_active_q) bus_cho_q   <= bus_cho_q   + {{6{vmul_p[31]}}, vmul_p[31:8]};
                    4'd15: begin
                        if (dsp_v == 5'd31) begin
                            fx_in_dry_l_q <= (bus_dry_l_q > 30'sd8388607) ? 24'sd8388607 :
                                             (bus_dry_l_q < -30'sd8388608) ? 24'sh800000 : bus_dry_l_q[23:0];
                            fx_in_dry_r_q <= (bus_dry_r_q > 30'sd8388607) ? 24'sd8388607 :
                                             (bus_dry_r_q < -30'sd8388608) ? 24'sh800000 : bus_dry_r_q[23:0];
                            fx_in_rev_q   <= (bus_rev_q   > 30'sd8388607) ? 24'sd8388607 :
                                             (bus_rev_q   < -30'sd8388608) ? 24'sh800000 : bus_rev_q[23:0];
                            fx_in_cho_q   <= (bus_cho_q   > 30'sd8388607) ? 24'sd8388607 :
                                             (bus_cho_q   < -30'sd8388608) ? 24'sh800000 : bus_cho_q[23:0];
                        end
                    end
                    default: ;
                endcase
            end

            // 64-Step 24-Bit Effects Engine (Reverb + Chorus + Shelving EQ, slots 32..35)
            if (fx_done) begin
                if (slot_idx == 6'd32) begin
                    fx_t1_q <= $signed(fx_rdata0);
                    fx_t2_q <= $signed(fx_rdata1);
                end else if (slot_idx == 6'd33) begin
                    fx_t3_q <= $signed(fx_rdata0);
                    fx_t4_q <= $signed(fx_rdata1);
                end else if (slot_idx == 6'd34) begin
                    fx_cho_tap_q <= $signed(fx_rdata0);
                end
            end

            if (!rst_sweep_q && (slot_idx == 6'd34)) begin
                if (slot_sub == 4'd0) begin
                    fx_damp_q <= fx_damp_q + fmul_p[38:15];
                end else if (slot_sub == 4'd1) begin
                    logic signed [24:0] rwr;
                    rwr = $signed({fx_in_rev_q[23], fx_in_rev_q}) + $signed({fmul_p[39], fmul_p[38:15]});
                    if (rwr > 25'sd8388607)       fx_rev_wr_q <= 24'sd8388607;
                    else if (rwr < -25'sd8388608) fx_rev_wr_q <= 24'sh800000;
                    else                          fx_rev_wr_q <= rwr[23:0];
                end
            end

            if (!rst_sweep_q && (slot_idx == 6'd35)) begin
                case (slot_sub)
                    4'd0: begin
                        logic signed [24:0] cwr;
                        cwr = $signed({fx_in_cho_q[23], fx_in_cho_q}) + $signed({fmul_p[39], fmul_p[38:15]});
                        if (cwr > 25'sd8388607)       fx_cho_wr_q <= 24'sd8388607;
                        else if (cwr < -25'sd8388608) fx_cho_wr_q <= 24'sh800000;
                        else                          fx_cho_wr_q <= cwr[23:0];
                    end
                    4'd2: fx_wet_l_q <= fmul_p[38:15];
                    4'd3: fx_wet_r_q <= fmul_p[38:15];
                    4'd4: begin
                        logic signed [25:0] sum_l, sum_r;
                        logic signed [23:0] cho_wet;
                        cho_wet = fmul_p[38:15];
                        sum_l   = $signed({{2{fx_in_dry_l_q[23]}}, fx_in_dry_l_q}) +
                                  $signed({{2{fx_wet_l_q[23]}},    fx_wet_l_q}) +
                                  $signed({{2{cho_wet[23]}},       cho_wet});
                        sum_r   = $signed({{2{fx_in_dry_r_q[23]}}, fx_in_dry_r_q}) +
                                  $signed({{2{fx_wet_r_q[23]}},    fx_wet_r_q}) -
                                  $signed({{2{cho_wet[23]}},       cho_wet});

                        fx_eq_lp_l_q <= fx_eq_lp_l_q + ((sum_l[23:0] - fx_eq_lp_l_q) >>> 5);
                        fx_eq_lp_r_q <= fx_eq_lp_r_q + ((sum_r[23:0] - fx_eq_lp_r_q) >>> 5);

                        if (!en_awe || !hwcf3_q[2]) begin
                            pcm_l_q <= 24'sd0;
                            pcm_r_q <= 24'sd0;
                        end else begin
                            if (sum_l > 26'sd8388607)       pcm_l_q <= 24'sd8388607;
                            else if (sum_l < -26'sd8388608) pcm_l_q <= 24'sh800000;
                            else                            pcm_l_q <= sum_l[23:0];

                            if (sum_r > 26'sd8388607)       pcm_r_q <= 24'sd8388607;
                            else if (sum_r < -26'sd8388608) pcm_r_q <= 24'sh800000;
                            else                            pcm_r_q <= sum_r[23:0];
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

    assign reg_ready             = (h_st_q == H_DONE);
    assign reg_rdata             = h_rdata_q;
    assign fm_passthrough_active = en_awe && hwcf3_q[2] && ch30_31_active_q;

    assign v_sdram_valid         = pf_valid_q;
    assign v_sdram_addr0         = pf_a0_q;
    assign v_sdram_addr1         = pf_a1_q;
    assign v_sdram_addr2         = pf_a2_q;
    assign v_sdram_addr3         = pf_a3_q;

    assign pcm_l                 = pcm_l_q;
    assign pcm_r                 = pcm_r_q;

endmodule
