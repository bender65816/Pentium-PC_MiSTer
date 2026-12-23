// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 44.1 kHz (clk_aud) -> 48 kHz (CLK_AUDIO 24.576 MHz) stereo audio resampler
// with glitch-free toggle CDC, time-shared 0-DSP shift-add linear interpolation,
// filtered PC speaker mixer, and 16-bit signed saturating summation.

module audio_out_resampler
    import aud_sdram_pkg::*;
(
    input  logic               clk_aud,
    input  logic               clk_cpu,
    input  logic               clk_audio,
    input  logic               rst,

    input  aud_pcm_t           soc_pcm,
    input  logic               pc_spkr_out,
    input  logic signed [15:0] aux_pcm_l,
    input  logic signed [15:0] aux_pcm_r,

    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r
);

    // 1. clk_aud (45.1584 MHz): capture 44.1 kHz stereo samples & toggle CDC
    logic               rst_aud_meta1, rst_aud_meta2;
    logic signed [15:0] pcm_l_hold_q, pcm_r_hold_q;
    logic               pcm_tog_q;

    always_ff @(posedge clk_aud) begin
        rst_aud_meta1 <= rst;
        rst_aud_meta2 <= rst_aud_meta1;
        if (rst_aud_meta2) begin
            pcm_l_hold_q <= 16'sd0;
            pcm_r_hold_q <= 16'sd0;
            pcm_tog_q    <= 1'b0;
        end else if (soc_pcm.valid_44k1) begin
            pcm_l_hold_q <= soc_pcm.left[23:8];
            pcm_r_hold_q <= soc_pcm.right[23:8];
            pcm_tog_q    <= ~pcm_tog_q;
        end
    end

    // 2. clk_cpu (80 MHz): periodically latch aux_pcm_l/r & toggle CDC
    logic [9:0]         aux_div_q;
    logic signed [15:0] aux_l_hold_q, aux_r_hold_q;
    logic               aux_tog_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            aux_div_q    <= 10'd0;
            aux_l_hold_q <= 16'sd0;
            aux_r_hold_q <= 16'sd0;
            aux_tog_q    <= 1'b0;
        end else begin
            aux_div_q <= aux_div_q + 10'd1;
            if (aux_div_q == 10'd1023) begin
                aux_l_hold_q <= aux_pcm_l;
                aux_r_hold_q <= aux_pcm_r;
                aux_tog_q    <= ~aux_tog_q;
            end
        end
    end

    // 3. clk_audio (24.576 MHz): CDC sync, time-shared 1-ch 0-DSP interpolator, LPF & sum
    logic rst_out_meta1, rst_out_meta2;
    logic pcm_tog_meta1, pcm_tog_meta2, pcm_tog_prev_q;
    logic aux_tog_meta1, aux_tog_meta2, aux_tog_prev_q;
    logic spkr_meta1, spkr_meta2;

    logic signed [15:0] s_prev_l_q, s_curr_l_q;
    logic signed [15:0] s_prev_r_q, s_curr_r_q;
    logic signed [15:0] aux_l_sync_q, aux_r_sync_q;

    // 24.576 MHz / 44.1 kHz = 557.28 cycles -> frac increment 118/65536 per cycle
    logic [15:0]        frac_q;
    logic [8:0]         tick48_q; // 512 cycles = 48.000 kHz

    // Single time-shared 8-step shift-add interpolator (step 0..7 = L, 8..15 = R)
    logic               interp_busy_q;
    logic               interp_ch_q;   // 0 = L, 1 = R
    logic [2:0]         interp_bit_q;
    logic [7:0]         interp_frac_q;
    logic [7:0]         interp_f_lat_q;
    logic signed [24:0] diff_sh_q;     // shifted left by 1 each bit step (avoids variable barrel shifter)
    logic signed [24:0] acc_q;
    logic signed [15:0] out_l_tmp_q;

    // 1st-order leaky IIR LPF + DC blockers for 1-bit PC speaker and auxiliary LPT DAC
    logic signed [15:0] spkr_filt_q;
    logic signed [15:0] spkr_dc_q;
    logic signed [15:0] aux_dc_l_q;
    logic signed [15:0] aux_dc_r_q;

    function automatic logic signed [15:0] sat16(input logic signed [17:0] v);
        if (v > 18'sd32767)       return 16'sd32767;
        else if (v < -18'sd32768) return $signed(16'h8000);
        else                      return v[15:0];
    endfunction

    function automatic logic signed [15:0] iir_step_div128(input logic signed [16:0] err);
        if (err == 17'sd0)              return 16'sd0;
        else if (err[16:7] == 10'd0)    return 16'sd1;
        else                            return {{6{err[16]}}, err[16:7]};
    endfunction

    always_ff @(posedge clk_audio) begin
        rst_out_meta1 <= rst;
        rst_out_meta2 <= rst_out_meta1;
        pcm_tog_meta1 <= pcm_tog_q;
        pcm_tog_meta2 <= pcm_tog_meta1;
        aux_tog_meta1 <= aux_tog_q;
        aux_tog_meta2 <= aux_tog_meta1;
        spkr_meta1    <= pc_spkr_out;
        spkr_meta2    <= spkr_meta1;

        if (rst_out_meta2) begin
            pcm_tog_prev_q <= 1'b0;
            aux_tog_prev_q <= 1'b0;
            s_prev_l_q     <= 16'sd0;
            s_curr_l_q     <= 16'sd0;
            s_prev_r_q     <= 16'sd0;
            s_curr_r_q     <= 16'sd0;
            aux_l_sync_q   <= 16'sd0;
            aux_r_sync_q   <= 16'sd0;
            frac_q         <= 16'd0;
            tick48_q       <= 9'd0;
            interp_busy_q  <= 1'b0;
            interp_ch_q    <= 1'b0;
            interp_bit_q   <= 3'd0;
            interp_frac_q  <= 8'd0;
            interp_f_lat_q <= 8'd0;
            diff_sh_q      <= 25'sd0;
            acc_q          <= 25'sd0;
            out_l_tmp_q    <= 16'sd0;
            spkr_filt_q    <= -16'sd2048;
            spkr_dc_q      <= -16'sd2048;
            aux_dc_l_q     <= 16'sd0;
            aux_dc_r_q     <= 16'sd0;
            audio_l        <= 16'sd0;
            audio_r        <= 16'sd0;
        end else begin
            if (pcm_tog_meta2 != pcm_tog_prev_q) begin
                pcm_tog_prev_q <= pcm_tog_meta2;
                s_prev_l_q     <= s_curr_l_q;
                s_curr_l_q     <= pcm_l_hold_q;
                s_prev_r_q     <= s_curr_r_q;
                s_curr_r_q     <= pcm_r_hold_q;
                frac_q         <= 16'd0;
            end else if (frac_q <= 16'd65417) begin
                frac_q <= frac_q + 16'd118;
            end else begin
                frac_q <= 16'hFFFF;
            end

            if (aux_tog_meta2 != aux_tog_prev_q) begin
                aux_tog_prev_q <= aux_tog_meta2;
                aux_l_sync_q   <= aux_l_hold_q;
                aux_r_sync_q   <= aux_r_hold_q;
            end

            if (tick48_q[3:0] == 4'd0) begin
                automatic logic signed [15:0] spkr_tgt = spkr_meta2 ? 16'sd2048 : -16'sd2048;
                automatic logic signed [16:0] spkr_err = {spkr_tgt[15], spkr_tgt} - {spkr_filt_q[15], spkr_filt_q};
                spkr_filt_q <= spkr_filt_q + iir_step_div128(spkr_err);
            end
            if (tick48_q[7:0] == 8'd0) begin
                automatic logic signed [16:0] dc_err    = {spkr_filt_q[15], spkr_filt_q} - {spkr_dc_q[15], spkr_dc_q};
                automatic logic signed [16:0] aux_err_l = {aux_l_sync_q[15], aux_l_sync_q} - {aux_dc_l_q[15], aux_dc_l_q};
                automatic logic signed [16:0] aux_err_r = {aux_r_sync_q[15], aux_r_sync_q} - {aux_dc_r_q[15], aux_dc_r_q};
                spkr_dc_q  <= spkr_dc_q  + iir_step_div128(dc_err);
                aux_dc_l_q <= aux_dc_l_q + iir_step_div128(aux_err_l);
                aux_dc_r_q <= aux_dc_r_q + iir_step_div128(aux_err_r);
            end

            tick48_q <= tick48_q + 9'd1;

            if (tick48_q == 9'd0) begin
                automatic logic signed [16:0] dl = {s_curr_l_q[15], s_curr_l_q} - {s_prev_l_q[15], s_prev_l_q};
                interp_busy_q  <= 1'b1;
                interp_ch_q    <= 1'b0;
                interp_bit_q   <= 3'd0;
                interp_frac_q  <= frac_q[15:8];
                interp_f_lat_q <= frac_q[15:8];
                diff_sh_q      <= {{8{dl[16]}}, dl};
                acc_q          <= {s_prev_l_q[15], s_prev_l_q, 8'd0};
            end else if (interp_busy_q) begin
                automatic logic signed [24:0] nxt_acc = interp_frac_q[0] ? (acc_q + diff_sh_q) : acc_q;
                diff_sh_q     <= {diff_sh_q[23:0], 1'b0};
                interp_frac_q <= {1'b0, interp_frac_q[7:1]};

                if (interp_bit_q == 3'd7) begin
                    automatic logic signed [16:0] spkr_ac = {spkr_filt_q[15], spkr_filt_q} - {spkr_dc_q[15], spkr_dc_q};
                    if (!interp_ch_q) begin
                        automatic logic signed [16:0] aux_ac_l = {aux_l_sync_q[15], aux_l_sync_q} - {aux_dc_l_q[15], aux_dc_l_q};
                        automatic logic signed [16:0] dr = {s_curr_r_q[15], s_curr_r_q} - {s_prev_r_q[15], s_prev_r_q};
                        out_l_tmp_q   <= sat16({{2{nxt_acc[23]}}, nxt_acc[23:8]} +
                                               {aux_ac_l[16], aux_ac_l} +
                                               {spkr_ac[16], spkr_ac});
                        interp_ch_q   <= 1'b1;
                        interp_bit_q  <= 3'd0;
                        interp_frac_q <= interp_f_lat_q;
                        diff_sh_q     <= {{8{dr[16]}}, dr};
                        acc_q         <= {s_prev_r_q[15], s_prev_r_q, 8'd0};
                    end else begin
                        automatic logic signed [16:0] aux_ac_r = {aux_r_sync_q[15], aux_r_sync_q} - {aux_dc_r_q[15], aux_dc_r_q};
                        interp_busy_q <= 1'b0;
                        audio_l       <= out_l_tmp_q;
                        audio_r       <= sat16({{2{nxt_acc[23]}}, nxt_acc[23:8]} +
                                               {aux_ac_r[16], aux_ac_r} +
                                               {spkr_ac[16], spkr_ac});
                    end
                end else begin
                    acc_q        <= nxt_acc;
                    interp_bit_q <= interp_bit_q + 3'd1;
                end
            end
        end
    end

endmodule
