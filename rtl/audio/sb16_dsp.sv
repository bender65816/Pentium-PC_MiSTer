// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Creative Sound Blaster 16 DSP v4.05 / SB Pro 2 v3.02 + CT1745 Mixer.
// Supports 8-bit & 16-bit single-cycle/auto-init mono/stereo PCM, high-speed
// mode, hardware 2/3/4-bit Creative ADPCM with reference byte, 0xE0/0xE1/0xE2
// identification, ASP/CSP stub registers, runtime IRQ/DMA routing, and MFBEN.

module sb16_dsp (
    input  logic               clk_aud,
    input  logic               rst_aud,
    input  logic               en_awe,

    // Register access (clk_aud domain, relative to sb_base 0x0..0xF)
    input  logic               reg_rd,
    input  logic               reg_wr,
    input  logic [3:0]         reg_off,
    input  logic [7:0]         reg_wdata,
    output logic [7:0]         reg_rdata,

    // 8-bit & 16-bit DMA handshake (clk_aud domain)
    output logic               dma8_req,
    output logic               dma8_is_read,  // 1 = DSP -> RAM (0xE2 DMA ID)
    output logic [7:0]         dma8_rdata,
    input  logic               dma8_ack,
    input  logic [7:0]         dma8_wdata,

    output logic               dma16_req,
    input  logic               dma16_ack,
    input  logic [15:0]        dma16_wdata,

    // Runtime configuration & interrupts
    output logic               irq_pending,
    output logic [3:0]         irq_num,
    output logic [2:0]         dma8_ch,
    output logic [2:0]         dma16_ch,
    output logic               dma16_folded,
    output logic               awe_mfben,

    // Mixer volume controls (5-bit linear/log scale for audio_subsys)
    output logic [4:0]         mix_master_l,
    output logic [4:0]         mix_master_r,
    output logic [4:0]         mix_voice_l,
    output logic [4:0]         mix_voice_r,
    output logic [4:0]         mix_midi_l,
    output logic [4:0]         mix_midi_r,

    // Signed 16-bit stereo PCM output
    output logic signed [15:0] pcm_l,
    output logic signed [15:0] pcm_r
);

    // CT1745 Mixer registers
    logic [7:0] mix_idx_q;
    logic [4:0] mix_m_l_q, mix_m_r_q;
    logic [4:0] mix_v_l_q, mix_v_r_q;
    logic [4:0] mix_f_l_q, mix_f_r_q;
    logic [7:0] mix_0e_q;       // SB Pro stereo/filter
    logic [7:0] mix_irq_q;      // 0x80: bit0=IRQ2/9, bit1=IRQ5, bit2=IRQ7, bit3=IRQ10
    logic [7:0] mix_dma_q;      // 0x81: bit0=DMA0,1=DMA1,3=DMA3,5=DMA5,6=DMA6,7=DMA7
    logic [7:0] mix_83_q;       // 0x83: ASP/IRQ test
    logic [7:0] mix_84_q;       // 0x84: bit0 = AWE32 MFBEN
    logic [7:0] mix_misc_q [0:15]; // 0x36..0x45

    // DSP command & read response FIFO (16 bytes)
    logic [7:0] rbuf_q [0:15];
    logic [3:0] rbuf_wr_q, rbuf_rd_q;
    logic [4:0] rbuf_cnt_q;

    // DSP reset & state
    logic       dsp_rst_pin_q;
    logic       spkr_on_q;
    logic [7:0] test_reg_q;
    logic [7:0] e2_val_q;
    logic [1:0] e2_cnt_q;
    logic       e2_dma_pend_q;
    logic [7:0] asp_regs_q [0:7];

    // Command argument parser
    logic [7:0] cur_cmd_q;
    logic [2:0] arg_need_q;
    logic [2:0] arg_idx_q;
    logic [7:0] arg_buf_q [0:3];

    // Sample-rate NCO (exact 45.1584 MHz clock)
    logic        use_tc_q;
    logic [7:0]  time_const_q;
    logic [15:0] sample_rate_q;
    logic [25:0] nco_acc_q;
    logic [15:0] tc_cnt_q;
    logic        sample_tick;

    // DMA playback state
    typedef enum logic [2:0] {
        FMT_PCM8   = 3'd0,
        FMT_PCM16  = 3'd1,
        FMT_ADPCM4 = 3'd2,
        FMT_ADPCM3 = 3'd3,
        FMT_ADPCM2 = 3'd4,
        FMT_SILENCE= 3'd5
    } dma_fmt_e;

    logic        dma_run_q;
    logic        dma_paused_q;
    logic        dma_auto_q;
    logic        dma_exit_auto_q;
    logic        dma_is16_q;
    logic        dma_stereo_q;
    logic        dma_signed_q;
    dma_fmt_e    dma_fmt_q;
    logic [15:0] blk_len_q;     // 0x48 / command block length (count - 1)
    logic [15:0] dma_rem_q;
    logic        irq8_q;
    logic        irq16_q;

    // Folded 16-bit-over-8-bit assembly latch
    logic        fold_hi_q;
    logic [7:0]  fold_lo_q;

    // Stereo / ADPCM byte buffer (8-entry 16-bit register FIFO)
    (* ramstyle = "logic" *) logic [15:0] dfifo_q [0:7];
    logic [2:0]  dfifo_wr_q, dfifo_rd_q;
    logic [3:0]  dfifo_cnt_q;

    // Creative ADPCM state
    logic        adpcm_wait_ref_q;
    logic [7:0]  adpcm_ref_q;
    logic [2:0]  adpcm_step_q;
    logic [7:0]  adpcm_byte_q;
    logic [1:0]  adpcm_sub_q;   // Remaining sub-samples in current byte (0..3)

    // Current stereo PCM output
    logic signed [15:0] pcm_l_q, pcm_r_q;

    // Copyright string ROM (0xE3)
    logic [5:0] copy_idx_q;
    logic       copy_active_q;
    function automatic logic [7:0] copy_char(input logic [5:0] i);
        case (i)
            6'd0:  copy_char = "C"; 6'd1:  copy_char = "O"; 6'd2:  copy_char = "P";
            6'd3:  copy_char = "Y"; 6'd4:  copy_char = "R"; 6'd5:  copy_char = "I";
            6'd6:  copy_char = "G"; 6'd7:  copy_char = "H"; 6'd8:  copy_char = "T";
            6'd9:  copy_char = " "; 6'd10: copy_char = "("; 6'd11: copy_char = "C";
            6'd12: copy_char = ")"; 6'd13: copy_char = " "; 6'd14: copy_char = "C";
            6'd15: copy_char = "R"; 6'd16: copy_char = "E"; 6'd17: copy_char = "A";
            6'd18: copy_char = "T"; 6'd19: copy_char = "I"; 6'd20: copy_char = "V";
            6'd21: copy_char = "E"; 6'd22: copy_char = " "; 6'd23: copy_char = "L";
            6'd24: copy_char = "A"; 6'd25: copy_char = "B"; 6'd26: copy_char = "S";
            default: copy_char = 8'h00;
        endcase
    endfunction

    // Creative ADPCM step decode helper (exact SB Hardware Programming Guide)
    function automatic logic [10:0] adpcm_decode_step(
        input logic [7:0] ref_in,
        input logic [2:0] step_in,
        input logic       sign,
        input logic [2:0] mag,
        input logic [2:0] max_step,
        input logic [2:0] up_thresh
    );
        logic signed [10:0] delta;
        logic signed [10:0] acc;
        logic [7:0]         ref_out;
        logic [2:0]         step_out;
        delta = $signed({8'd0, mag}) <<< step_in;
        acc   = sign ? ($signed({3'd0, ref_in}) - delta) : ($signed({3'd0, ref_in}) + delta);
        if (acc < 11'sd0)        ref_out = 8'd0;
        else if (acc > 11'sd255) ref_out = 8'd255;
        else                     ref_out = acc[7:0];

        if ((mag >= up_thresh) && (step_in < max_step)) step_out = step_in + 3'd1;
        else if ((mag == 3'd0) && (step_in > 3'd0))     step_out = step_in - 3'd1;
        else                                            step_out = step_in;
        adpcm_decode_step = {step_out, ref_out};
    endfunction

    // Exact 0xE2 Creative DMA challenge computation
    function automatic logic [7:0] e2_calc(input logic [7:0] prev, input logic [7:0] arg, input logic [1:0] cnt);
        logic [7:0] acc;
        logic [7:0] mask_neg;
        acc = prev;
        case (cnt)
            2'd0: mask_neg = 8'b1001_0110; // -2, -4, -16, -128
            2'd1: mask_neg = 8'b1010_0101; // -1, -4, -32, -128
            2'd2: mask_neg = 8'b1101_1010; // -2, -8, -16, -64, -128
            2'd3: mask_neg = 8'b1110_1001; // -1, -8, -32, -64, -128
        endcase
        for (int b = 0; b < 8; b++) begin
            if (arg[b]) begin
                if (mask_neg[b]) acc = acc - (8'd1 << b);
                else             acc = acc + (8'd1 << b);
            end
        end
        e2_calc = acc;
    endfunction

    // Decode IRQ / DMA channel numbers from CT1745 regs 0x80 / 0x81
    always_comb begin
        if (mix_irq_q[0])      irq_num = 4'd9;
        else if (mix_irq_q[1]) irq_num = 4'd5;
        else if (mix_irq_q[2]) irq_num = 4'd7;
        else if (mix_irq_q[3]) irq_num = 4'd10;
        else                   irq_num = 4'd5;

        if (mix_dma_q[0])      dma8_ch = 3'd0;
        else if (mix_dma_q[1]) dma8_ch = 3'd1;
        else if (mix_dma_q[3]) dma8_ch = 3'd3;
        else                   dma8_ch = 3'd1;

        dma16_folded = (mix_dma_q[7:5] == 3'b000);
        if (mix_dma_q[5])      dma16_ch = 3'd5;
        else if (mix_dma_q[6]) dma16_ch = 3'd6;
        else if (mix_dma_q[7]) dma16_ch = 3'd7;
        else                   dma16_ch = dma8_ch;
    end

    // Register read mux
    always_comb begin
        reg_rdata = 8'hFF;
        case (reg_off)
            4'h4: reg_rdata = mix_idx_q;
            4'h5: begin
                case (mix_idx_q)
                    8'h04: reg_rdata = {mix_v_l_q[4:1], mix_v_r_q[4:1]};
                    8'h0E: reg_rdata = mix_0e_q;
                    8'h22: reg_rdata = {mix_m_l_q[4:1], mix_m_r_q[4:1]};
                    8'h26: reg_rdata = {mix_f_l_q[4:1], mix_f_r_q[4:1]};
                    8'h30: reg_rdata = {mix_m_l_q, 3'b000};
                    8'h31: reg_rdata = {mix_m_r_q, 3'b000};
                    8'h32: reg_rdata = {mix_v_l_q, 3'b000};
                    8'h33: reg_rdata = {mix_v_r_q, 3'b000};
                    8'h34: reg_rdata = {mix_f_l_q, 3'b000};
                    8'h35: reg_rdata = {mix_f_r_q, 3'b000};
                    8'h80: reg_rdata = mix_irq_q;
                    8'h81: reg_rdata = mix_dma_q;
                    8'h82: reg_rdata = {6'b001000, irq16_q, irq8_q};
                    8'h83: reg_rdata = mix_83_q;
                    8'h84: reg_rdata = mix_84_q;
                    default: begin
                        if ((mix_idx_q >= 8'h36) && (mix_idx_q <= 8'h45))
                            reg_rdata = mix_misc_q[mix_idx_q[3:0] - 4'd6];
                        else
                            reg_rdata = 8'h00;
                    end
                endcase
            end
            4'hA: reg_rdata = (rbuf_cnt_q != 5'd0) ? rbuf_q[rbuf_rd_q] : 8'hAA;
            4'hC: reg_rdata = 8'h7F; // Bit 7 = 0: DSP write buffer ready
            4'hE: reg_rdata = {rbuf_cnt_q != 5'd0, 7'h7F};
            4'hF: reg_rdata = 8'hFF;
            default: reg_rdata = 8'hFF;
        endcase
    end

    // Time-constant period: (256 - tc) * 45.15625 clk_aud cycles (~1 us * (256-tc), 0 DSPs)
    logic [8:0]  tc_diff;
    logic [15:0] tc_period;
    assign tc_diff   = 9'd256 - {1'b0, time_const_q};
    assign tc_period = {2'd0, tc_diff, 5'd0} + {4'd0, tc_diff, 3'd0} +
                       {5'd0, tc_diff, 2'd0} + {7'd0, tc_diff} + {10'd0, tc_diff[8:3]};

    // Sample-rate tick generator
    always_comb begin
        sample_tick = 1'b0;
        if (dma_run_q && !dma_paused_q) begin
            if (use_tc_q) begin
                sample_tick = (tc_cnt_q == 16'd0);
            end else begin
                sample_tick = (nco_acc_q >= 26'd45158400);
            end
        end
    end

    // DMA request generation
    wire need_dma_data = dma_run_q && !dma_paused_q && (dma_fmt_q != FMT_SILENCE) &&
                         (dfifo_cnt_q < 4'd6);
    assign dma8_is_read = e2_dma_pend_q;
    assign dma8_rdata   = e2_val_q;
    assign dma8_req     = en_awe && (e2_dma_pend_q || (need_dma_data && (!dma_is16_q || dma16_folded)));
    assign dma16_req    = en_awe && need_dma_data && dma_is16_q && !dma16_folded;

    // Main DSP sequential engine
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            mix_idx_q        <= 8'h00;
            mix_m_l_q        <= 5'd24;
            mix_m_r_q        <= 5'd24;
            mix_v_l_q        <= 5'd24;
            mix_v_r_q        <= 5'd24;
            mix_f_l_q        <= 5'd24;
            mix_f_r_q        <= 5'd24;
            mix_0e_q         <= 8'h11;
            mix_irq_q        <= 8'h02; // IRQ5 default
            mix_dma_q        <= 8'h22; // DMA1 + DMA5 default
            mix_83_q         <= 8'h00;
            mix_84_q         <= 8'h00;
            for (int i = 0; i < 16; i++) mix_misc_q[i] <= 8'h00;

            rbuf_wr_q        <= 4'd0;
            rbuf_rd_q        <= 4'd0;
            rbuf_cnt_q       <= 5'd0;
            dsp_rst_pin_q    <= 1'b0;
            spkr_on_q        <= 1'b1;
            test_reg_q       <= 8'h00;
            e2_val_q         <= 8'hAA;
            e2_cnt_q         <= 2'd0;
            e2_dma_pend_q    <= 1'b0;
            for (int i = 0; i < 8; i++) asp_regs_q[i] <= 8'h00;

            cur_cmd_q        <= 8'h00;
            arg_need_q       <= 3'd0;
            arg_idx_q        <= 3'd0;
            for (int i = 0; i < 4; i++) arg_buf_q[i] <= 8'h00;

            use_tc_q         <= 1'b0;
            time_const_q     <= 8'd211; // ~22050 Hz
            sample_rate_q    <= 16'd22050;
            nco_acc_q        <= 26'd0;
            tc_cnt_q         <= 16'd0;

            dma_run_q        <= 1'b0;
            dma_paused_q     <= 1'b0;
            dma_auto_q       <= 1'b0;
            dma_exit_auto_q  <= 1'b0;
            dma_is16_q       <= 1'b0;
            dma_stereo_q     <= 1'b0;
            dma_signed_q     <= 1'b0;
            dma_fmt_q        <= FMT_PCM8;
            blk_len_q        <= 16'd0;
            dma_rem_q        <= 16'd0;
            irq8_q           <= 1'b0;
            irq16_q          <= 1'b0;

            fold_hi_q        <= 1'b0;
            fold_lo_q        <= 8'h00;
            dfifo_wr_q       <= 3'd0;
            dfifo_rd_q       <= 3'd0;
            dfifo_cnt_q      <= 4'd0;

            adpcm_wait_ref_q <= 1'b0;
            adpcm_ref_q      <= 8'h80;
            adpcm_step_q     <= 3'd0;
            adpcm_byte_q     <= 8'h00;
            adpcm_sub_q      <= 2'd0;

            pcm_l_q          <= 16'sd0;
            pcm_r_q          <= 16'sd0;
            copy_idx_q       <= 6'd0;
            copy_active_q    <= 1'b0;
        end else begin
            logic        cmd_exec;
            logic [7:0]  cmd_op;
            logic [7:0]  a0, a1, a2;
            logic        rbuf_pop;
            logic push_now;
            logic [7:0] push_val;
            logic [1:0] dfifo_push_n;
            logic [1:0] dfifo_pop_n;
            logic [15:0] dfifo_wval;

            rbuf_pop     = 1'b0;
            push_now     = 1'b0;
            push_val     = 8'h00;
            dfifo_push_n = 2'd0;
            dfifo_pop_n  = 2'd0;
            dfifo_wval   = 16'd0;
            cmd_exec     = 1'b0;
            cmd_op       = cur_cmd_q;
            a0           = arg_buf_q[0];
            a1           = arg_buf_q[1];
            a2           = arg_buf_q[2];

            // Stream 0xE3 copyright string into read buffer
            if (copy_active_q && (rbuf_cnt_q < 5'd14)) begin
                push_now = 1'b1;
                push_val = copy_char(copy_idx_q);
                if (copy_idx_q == 6'd27) begin
                    copy_active_q <= 1'b0;
                end else begin
                    copy_idx_q <= copy_idx_q + 6'd1;
                end
            end

            // Register reads (pop rbuf, acknowledge IRQs)
            if (reg_rd) begin
                case (reg_off)
                    4'hA: if (rbuf_cnt_q != 5'd0) rbuf_pop = 1'b1;
                    4'hE: irq8_q  <= 1'b0;
                    4'hF: irq16_q <= 1'b0;
                    default: ;
                endcase
            end

            // Register writes
            if (reg_wr) begin
                case (reg_off)
                    4'h4: mix_idx_q <= reg_wdata;
                    4'h5: begin
                        case (mix_idx_q)
                            8'h00: begin
                                mix_m_l_q <= 5'd24; mix_m_r_q <= 5'd24;
                                mix_v_l_q <= 5'd24; mix_v_r_q <= 5'd24;
                                mix_f_l_q <= 5'd24; mix_f_r_q <= 5'd24;
                                mix_0e_q  <= 8'h11;
                            end
                            8'h04: begin
                                mix_v_l_q <= {reg_wdata[7:4], 1'b0};
                                mix_v_r_q <= {reg_wdata[3:0], 1'b0};
                            end
                            8'h0E: mix_0e_q  <= reg_wdata;
                            8'h22: begin
                                mix_m_l_q <= {reg_wdata[7:4], 1'b0};
                                mix_m_r_q <= {reg_wdata[3:0], 1'b0};
                            end
                            8'h26: begin
                                mix_f_l_q <= {reg_wdata[7:4], 1'b0};
                                mix_f_r_q <= {reg_wdata[3:0], 1'b0};
                            end
                            8'h30: mix_m_l_q <= reg_wdata[7:3];
                            8'h31: mix_m_r_q <= reg_wdata[7:3];
                            8'h32: mix_v_l_q <= reg_wdata[7:3];
                            8'h33: mix_v_r_q <= reg_wdata[7:3];
                            8'h34: mix_f_l_q <= reg_wdata[7:3];
                            8'h35: mix_f_r_q <= reg_wdata[7:3];
                            8'h80: mix_irq_q <= reg_wdata & 8'h0F;
                            8'h81: mix_dma_q <= reg_wdata & 8'hEB;
                            8'h83: mix_83_q  <= reg_wdata;
                            8'h84: mix_84_q  <= reg_wdata;
                            default: begin
                                if ((mix_idx_q >= 8'h36) && (mix_idx_q <= 8'h45))
                                    mix_misc_q[mix_idx_q[3:0] - 4'd6] <= reg_wdata;
                            end
                        endcase
                    end

                    4'h6: begin
                        if (reg_wdata[0]) begin
                            dsp_rst_pin_q   <= 1'b1;
                            dma_run_q       <= 1'b0;
                            dma_paused_q    <= 1'b0;
                            dma_auto_q      <= 1'b0;
                            dma_exit_auto_q <= 1'b0;
                            irq8_q          <= 1'b0;
                            irq16_q         <= 1'b0;
                            arg_need_q      <= 3'd0;
                            arg_idx_q       <= 3'd0;
                            dfifo_wr_q      <= 3'd0;
                            dfifo_rd_q      <= 3'd0;
                            dfifo_cnt_q     <= 4'd0;
                            fold_hi_q       <= 1'b0;
                            adpcm_sub_q     <= 2'd0;
                            adpcm_step_q    <= 3'd0;
                            e2_val_q        <= 8'hAA;
                            e2_cnt_q        <= 2'd0;
                            e2_dma_pend_q   <= 1'b0;
                            copy_active_q   <= 1'b0;
                            rbuf_wr_q       <= 4'd0;
                            rbuf_rd_q       <= 4'd0;
                            rbuf_cnt_q      <= 5'd0;
                        end else if (dsp_rst_pin_q) begin
                            dsp_rst_pin_q <= 1'b0;
                            push_now      = 1'b1;
                            push_val      = 8'hAA;
                        end
                    end

                    4'hC: begin
                        if (arg_need_q == 3'd0) begin
                            cur_cmd_q <= reg_wdata;
                            arg_idx_q <= 3'd0;
                            // Determine expected argument byte count
                            casez (reg_wdata)
                                8'h10, 8'h40, 8'hE0, 8'hE2, 8'hE4, 8'h04, 8'h08, 8'h0F: begin
                                    arg_need_q <= 3'd1;
                                end
                                8'h05, 8'h0E, 8'h14, 8'h16, 8'h17, 8'h41, 8'h42, 8'h48,
                                8'h74, 8'h75, 8'h76, 8'h77, 8'h80: begin
                                    arg_need_q <= 3'd2;
                                end
                                8'b1011_????, 8'b1100_????: begin
                                    arg_need_q <= 3'd3; // mode, len_lo, len_hi
                                end
                                default: begin
                                    // 0-argument command executes immediately
                                    cmd_exec = 1'b1;
                                    cmd_op   = reg_wdata;
                                end
                            endcase
                        end else begin
                            arg_buf_q[arg_idx_q[1:0]] <= reg_wdata;
                            if (arg_idx_q + 3'd1 == arg_need_q) begin
                                arg_need_q <= 3'd0;
                                arg_idx_q  <= 3'd0;
                                cmd_exec   = 1'b1;
                                cmd_op     = cur_cmd_q;
                                if (arg_idx_q == 3'd0) a0 = reg_wdata;
                                if (arg_idx_q == 3'd1) a1 = reg_wdata;
                                if (arg_idx_q == 3'd2) a2 = reg_wdata;
                            end else begin
                                arg_idx_q <= arg_idx_q + 3'd1;
                            end
                        end
                    end
                    default: ;
                endcase
            end

            // Execute completed DSP command
            if (cmd_exec) begin
                casez (cmd_op)
                    8'h0E: asp_regs_q[a0[2:0]] <= a1;
                    8'h0F: begin
                        push_now = 1'b1;
                        push_val = asp_regs_q[a0[2:0]];
                    end
                    8'h83: begin
                        push_now = 1'b1;
                        push_val = 8'hFF;
                    end
                    8'h10: begin
                        // Direct 8-bit unsigned DAC
                        pcm_l_q <= $signed({a0 ^ 8'h80, 8'h00});
                        pcm_r_q <= $signed({a0 ^ 8'h80, 8'h00});
                    end
                    8'h14, 8'h16, 8'h17, 8'h74, 8'h75, 8'h76, 8'h77: begin
                        dma_run_q        <= 1'b1;
                        dma_paused_q     <= 1'b0;
                        dma_auto_q       <= 1'b0;
                        dma_exit_auto_q  <= 1'b0;
                        dma_is16_q       <= 1'b0;
                        dma_stereo_q     <= (cmd_op == 8'h14) ? mix_0e_q[1] : 1'b0;
                        dma_signed_q     <= 1'b0;
                        dma_rem_q        <= {a1, a0};
                        blk_len_q        <= {a1, a0};
                        adpcm_sub_q      <= 2'd0;
                        adpcm_wait_ref_q <= (cmd_op == 8'h17) || (cmd_op == 8'h75) || (cmd_op == 8'h77);
                        if (cmd_op == 8'h14)                           dma_fmt_q <= FMT_PCM8;
                        else if ((cmd_op == 8'h16) || (cmd_op == 8'h17)) dma_fmt_q <= FMT_ADPCM2;
                        else if ((cmd_op == 8'h76) || (cmd_op == 8'h77)) dma_fmt_q <= FMT_ADPCM3;
                        else                                           dma_fmt_q <= FMT_ADPCM4;
                    end
                    8'h1C, 8'h1F, 8'h7D, 8'h7F, 8'h90, 8'h91: begin
                        dma_run_q        <= 1'b1;
                        dma_paused_q     <= 1'b0;
                        dma_auto_q       <= (cmd_op != 8'h91);
                        dma_exit_auto_q  <= 1'b0;
                        dma_is16_q       <= 1'b0;
                        dma_stereo_q     <= ((cmd_op == 8'h1C) || (cmd_op == 8'h90) || (cmd_op == 8'h91)) ? mix_0e_q[1] : 1'b0;
                        dma_signed_q     <= 1'b0;
                        dma_rem_q        <= blk_len_q;
                        adpcm_sub_q      <= 2'd0;
                        adpcm_wait_ref_q <= (cmd_op == 8'h1F) || (cmd_op == 8'h7D) || (cmd_op == 8'h7F);
                        if (cmd_op == 8'h1F)      dma_fmt_q <= FMT_ADPCM2;
                        else if (cmd_op == 8'h7F) dma_fmt_q <= FMT_ADPCM3;
                        else if (cmd_op == 8'h7D) dma_fmt_q <= FMT_ADPCM4;
                        else                      dma_fmt_q <= FMT_PCM8;
                    end
                    8'h40: begin
                        use_tc_q     <= 1'b1;
                        time_const_q <= a0;
                        tc_cnt_q     <= 16'd0;
                    end
                    8'h41, 8'h42: begin
                        use_tc_q      <= 1'b0;
                        sample_rate_q <= {a0, a1};
                        nco_acc_q     <= 26'd0;
                    end
                    8'h48: blk_len_q <= {a1, a0};
                    8'h80: begin
                        dma_run_q    <= 1'b1;
                        dma_paused_q <= 1'b0;
                        dma_auto_q   <= 1'b0;
                        dma_is16_q   <= 1'b0;
                        dma_fmt_q    <= FMT_SILENCE;
                        dma_rem_q    <= {a1, a0};
                    end
                    8'b1011_????, 8'b1100_????: begin
                        // SB16 16-bit (0xB0..0xBF) & 8-bit (0xC0..0xCF) DMA commands
                        dma_run_q       <= 1'b1;
                        dma_paused_q    <= 1'b0;
                        dma_auto_q      <= cmd_op[2];
                        dma_exit_auto_q <= 1'b0;
                        dma_is16_q      <= ~cmd_op[6]; // 0xB?=1, 0xC?=0
                        dma_fmt_q       <= (~cmd_op[6]) ? FMT_PCM16 : FMT_PCM8;
                        dma_stereo_q    <= a0[5];
                        dma_signed_q    <= a0[4];
                        blk_len_q       <= {a2, a1};
                        dma_rem_q       <= {a2, a1};
                        fold_hi_q       <= 1'b0;
                        dfifo_wr_q      <= 3'd0;
                        dfifo_rd_q      <= 3'd0;
                        dfifo_cnt_q     <= 4'd0;
                    end
                    8'hD0, 8'hD5: dma_paused_q    <= 1'b1;
                    8'hD4, 8'hD6: dma_paused_q    <= 1'b0;
                    8'hD1:        spkr_on_q       <= 1'b1;
                    8'hD3:        spkr_on_q       <= 1'b0;
                    8'hD8: begin
                        push_now = 1'b1;
                        push_val = spkr_on_q ? 8'hFF : 8'h00;
                    end
                    8'hD9, 8'hDA: dma_exit_auto_q <= 1'b1;
                    8'hE0: begin
                        push_now = 1'b1;
                        push_val = ~a0;
                    end
                    8'hE1: begin
                        // DSP v4.05 (two bytes: 0x04 then 0x05)
                        rbuf_q[rbuf_wr_q]           <= 8'h04;
                        rbuf_q[rbuf_wr_q + 4'd1]    <= 8'h05;
                        rbuf_wr_q                   <= rbuf_wr_q + 4'd2;
                        rbuf_cnt_q                  <= rbuf_cnt_q + 5'd2 - (rbuf_pop ? 5'd1 : 5'd0);
                        if (rbuf_pop) rbuf_rd_q <= rbuf_rd_q + 4'd1;
                    end
                    8'hE2: begin
                        e2_val_q      <= e2_calc(e2_val_q, a0, e2_cnt_q);
                        e2_cnt_q      <= e2_cnt_q + 2'd1;
                        e2_dma_pend_q <= 1'b1;
                    end
                    8'hE3: begin
                        copy_idx_q    <= 6'd0;
                        copy_active_q <= 1'b1;
                    end
                    8'hE4: test_reg_q <= a0;
                    8'hE8: begin
                        push_now = 1'b1;
                        push_val = test_reg_q;
                    end
                    8'hF2: irq8_q  <= 1'b1;
                    8'hF3: irq16_q <= 1'b1;
                    default: ;
                endcase
            end

            // Update read response FIFO (skip when 0xE1 already pushed 2 bytes)
            if (!(cmd_exec && (cmd_op == 8'hE1))) begin
                if (push_now && (rbuf_cnt_q < 5'd16)) begin
                    rbuf_q[rbuf_wr_q] <= push_val;
                    rbuf_wr_q         <= rbuf_wr_q + 4'd1;
                end
                if (rbuf_pop) begin
                    rbuf_rd_q <= rbuf_rd_q + 4'd1;
                end
                rbuf_cnt_q <= rbuf_cnt_q + ((push_now && (rbuf_cnt_q < 5'd16)) ? 5'd1 : 5'd0)
                                         - (rbuf_pop ? 5'd1 : 5'd0);
            end

            // Handle DMA acknowledge from 8237A bridge
            if (dma8_ack) begin
                if (e2_dma_pend_q) begin
                    e2_dma_pend_q <= 1'b0;
                end else if (dma_is16_q && dma16_folded) begin
                    if (!fold_hi_q) begin
                        fold_lo_q <= dma8_wdata;
                        fold_hi_q <= 1'b1;
                    end else begin
                        fold_hi_q    <= 1'b0;
                        dfifo_push_n  = 2'd1;
                        dfifo_wval    = {dma8_wdata, fold_lo_q};
                    end
                end else begin
                    dfifo_push_n = 2'd1;
                    dfifo_wval   = {8'h00, dma8_wdata};
                end
            end else if (dma16_ack) begin
                dfifo_push_n = 2'd1;
                dfifo_wval   = dma16_wdata;
            end

            // Advance sample-rate NCO
            if (dma_run_q && !dma_paused_q) begin
                if (use_tc_q) begin
                    if (tc_cnt_q == 16'd0) tc_cnt_q <= (tc_period > 16'd1) ? (tc_period - 16'd1) : 16'd1;
                    else                   tc_cnt_q <= tc_cnt_q - 16'd1;
                end else begin
                    if (nco_acc_q >= 26'd45158400)
                        nco_acc_q <= nco_acc_q - 26'd45158400 + {10'd0, sample_rate_q};
                    else
                        nco_acc_q <= nco_acc_q + {10'd0, sample_rate_q};
                end
            end

            // Consume samples at sample_tick
            if (sample_tick) begin
                logic [1:0] consumed_transfers;
                consumed_transfers = 2'd0;

                if (dma_fmt_q == FMT_SILENCE) begin
                    pcm_l_q            <= 16'sd0;
                    pcm_r_q            <= 16'sd0;
                    consumed_transfers  = 2'd1;
                end else if (dma_fmt_q == FMT_PCM16) begin
                    if (dma_stereo_q) begin
                        if (dfifo_cnt_q >= 4'd2) begin
                            logic [15:0] sl, sr;
                            sl = dfifo_q[dfifo_rd_q];
                            sr = dfifo_q[dfifo_rd_q + 3'd1];
                            pcm_l_q            <= $signed(dma_signed_q ? sl : (sl ^ 16'h8000));
                            pcm_r_q            <= $signed(dma_signed_q ? sr : (sr ^ 16'h8000));
                            dfifo_pop_n         = 2'd2;
                            consumed_transfers  = 2'd2;
                        end
                    end else if (dfifo_cnt_q >= 4'd1) begin
                        logic [15:0] sm;
                        sm = dfifo_q[dfifo_rd_q];
                        pcm_l_q            <= $signed(dma_signed_q ? sm : (sm ^ 16'h8000));
                        pcm_r_q            <= $signed(dma_signed_q ? sm : (sm ^ 16'h8000));
                        dfifo_pop_n         = 2'd1;
                        consumed_transfers  = 2'd1;
                    end
                end else if (dma_fmt_q == FMT_PCM8) begin
                    if (dma_stereo_q) begin
                        if (dfifo_cnt_q >= 4'd2) begin
                            logic [7:0] bl, br;
                            bl = dfifo_q[dfifo_rd_q][7:0];
                            br = dfifo_q[dfifo_rd_q + 3'd1][7:0];
                            pcm_l_q            <= $signed({dma_signed_q ? bl : (bl ^ 8'h80), 8'h00});
                            pcm_r_q            <= $signed({dma_signed_q ? br : (br ^ 8'h80), 8'h00});
                            dfifo_pop_n         = 2'd2;
                            consumed_transfers  = 2'd2;
                        end
                    end else if (dfifo_cnt_q >= 4'd1) begin
                        logic [7:0] bm;
                        bm = dfifo_q[dfifo_rd_q][7:0];
                        pcm_l_q            <= $signed({dma_signed_q ? bm : (bm ^ 8'h80), 8'h00});
                        pcm_r_q            <= $signed({dma_signed_q ? bm : (bm ^ 8'h80), 8'h00});
                        dfifo_pop_n         = 2'd1;
                        consumed_transfers  = 2'd1;
                    end
                end else begin
                    // Creative 2/3/4-bit ADPCM
                    if (adpcm_wait_ref_q) begin
                        if (dfifo_cnt_q >= 4'd1) begin
                            logic [7:0] rbyte;
                            rbyte              = dfifo_q[dfifo_rd_q][7:0];
                            adpcm_wait_ref_q  <= 1'b0;
                            adpcm_ref_q       <= rbyte;
                            adpcm_step_q      <= 3'd0;
                            pcm_l_q           <= $signed({rbyte ^ 8'h80, 8'h00});
                            pcm_r_q           <= $signed({rbyte ^ 8'h80, 8'h00});
                            dfifo_pop_n        = 2'd1;
                            consumed_transfers = 2'd1;
                        end
                    end else begin
                        logic        have_byte;
                        logic [7:0]  cur_b;
                        logic [10:0] dec;
                        have_byte = (adpcm_sub_q != 2'd0) || (dfifo_cnt_q >= 4'd1);
                        if (have_byte) begin
                            if (adpcm_sub_q == 2'd0) begin
                                cur_b              = dfifo_q[dfifo_rd_q][7:0];
                                dfifo_pop_n        = 2'd1;
                                consumed_transfers = 2'd1;
                            end else begin
                                cur_b = adpcm_byte_q;
                            end

                            if (dma_fmt_q == FMT_ADPCM4) begin
                                dec = adpcm_decode_step(adpcm_ref_q, adpcm_step_q,
                                                        cur_b[7], cur_b[6:4], 3'd3, 3'd5);
                                adpcm_byte_q <= {cur_b[3:0], 4'd0};
                                adpcm_sub_q  <= (adpcm_sub_q == 2'd0) ? 2'd1 : 2'd0;
                            end else if (dma_fmt_q == FMT_ADPCM3) begin
                                if (adpcm_sub_q == 2'd1) begin
                                    // 3rd sample in byte is 2-bit (sign + 1-bit mag)
                                    dec = adpcm_decode_step(adpcm_ref_q, adpcm_step_q,
                                                            cur_b[7], {2'd0, cur_b[6]}, 3'd4, 3'd3);
                                    adpcm_sub_q <= 2'd0;
                                end else begin
                                    dec = adpcm_decode_step(adpcm_ref_q, adpcm_step_q,
                                                            cur_b[7], {1'b0, cur_b[6:5]}, 3'd4, 3'd3);
                                    adpcm_byte_q <= {cur_b[4:0], 3'd0};
                                    adpcm_sub_q  <= (adpcm_sub_q == 2'd0) ? 2'd2 : 2'd1;
                                end
                            end else begin
                                // 2-bit ADPCM (4 samples per byte)
                                dec = adpcm_decode_step(adpcm_ref_q, adpcm_step_q,
                                                        cur_b[7], {2'd0, cur_b[6]}, 3'd5, 3'd1);
                                adpcm_byte_q <= {cur_b[5:0], 2'd0};
                                adpcm_sub_q  <= (adpcm_sub_q == 2'd0) ? 2'd3 : (adpcm_sub_q - 2'd1);
                            end

                            adpcm_ref_q  <= dec[7:0];
                            adpcm_step_q <= dec[10:8];
                            pcm_l_q      <= $signed({dec[7:0] ^ 8'h80, 8'h00});
                            pcm_r_q      <= $signed({dec[7:0] ^ 8'h80, 8'h00});
                        end
                    end
                end

                // Decrement transfer counter & trigger block completion IRQ
                if (consumed_transfers != 2'd0) begin
                    if (dma_rem_q < {14'd0, consumed_transfers}) begin
                        if (dma_is16_q) irq16_q <= 1'b1;
                        else            irq8_q  <= 1'b1;

                        if (dma_auto_q && !dma_exit_auto_q) begin
                            dma_rem_q <= blk_len_q;
                        end else begin
                            dma_run_q       <= 1'b0;
                            dma_exit_auto_q <= 1'b0;
                        end
                    end else begin
                        dma_rem_q <= dma_rem_q - {14'd0, consumed_transfers};
                    end
                end
            end

            // Update DMA sample FIFO pointers/count
            if (!(cmd_exec && ((cmd_op[7:4] == 4'hB) || (cmd_op[7:4] == 4'hC)))) begin
                if (dfifo_push_n != 2'd0) begin
                    dfifo_q[dfifo_wr_q] <= dfifo_wval;
                    dfifo_wr_q          <= dfifo_wr_q + 3'd1;
                end
                if (dfifo_pop_n != 2'd0) begin
                    dfifo_rd_q <= dfifo_rd_q + {1'b0, dfifo_pop_n};
                end
                dfifo_cnt_q <= dfifo_cnt_q + {2'd0, dfifo_push_n} - {2'd0, dfifo_pop_n};
            end
        end
    end

    assign irq_pending  = en_awe && (irq8_q || irq16_q);
    assign awe_mfben    = en_awe && mix_84_q[0];
    assign mix_master_l = mix_m_l_q;
    assign mix_master_r = mix_m_r_q;
    assign mix_voice_l  = mix_v_l_q;
    assign mix_voice_r  = mix_v_r_q;
    assign mix_midi_l   = mix_f_l_q;
    assign mix_midi_r   = mix_f_r_q;
    assign pcm_l        = (en_awe && spkr_on_q) ? pcm_l_q : 16'sd0;
    assign pcm_r        = (en_awe && spkr_on_q) ? pcm_r_q : 16'sd0;

endmodule
