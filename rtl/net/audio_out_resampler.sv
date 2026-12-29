// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 44.1 kHz (clk_aud) -> 48 kHz (CLK_AUDIO 24.576 MHz) stereo audio resampler
// with glitch-free toggle CDC, time-shared 0-DSP shift-add linear interpolation,
// filtered PC speaker mixer, and 16-bit signed saturating summation.

module audio_out_resampler
    import aud_sdram_pkg::*;
#(
    parameter bit MONO_AUX = 1'b0
) (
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
                if (!MONO_AUX) aux_r_hold_q <= aux_pcm_r;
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

    // Single time-shared 1-DSP linear interpolator (phase 0 = L, phase 1 = R)
    logic               interp_busy_q;
    logic               interp_ch_q;   // 0 = L, 1 = R
    logic [7:0]         interp_frac_q;
    logic signed [16:0] interp_diff_q;
    logic signed [15:0] interp_prev_q;
    logic signed [15:0] out_l_tmp_q;

    (* multstyle = "dsp" *) wire signed [25:0] interp_prod_w = interp_diff_q * $signed({1'b0, interp_frac_q});
    wire signed [24:0] interp_acc_w = {interp_prev_q[15], interp_prev_q, 8'd0} + interp_prod_w[24:0];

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
            interp_frac_q  <= 8'd0;
            interp_diff_q  <= 17'sd0;
            interp_prev_q  <= 16'sd0;
            out_l_tmp_q    <= 16'sd0;
            spkr_filt_q    <= -16'sd8192;
            spkr_dc_q      <= -16'sd8192;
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
                if (!MONO_AUX) aux_r_sync_q <= aux_r_hold_q;
            end

            begin
                automatic logic signed [15:0] spkr_tgt  = spkr_meta2 ? 16'sd8192 : -16'sd8192;
                automatic logic               do_spkr   = (tick48_q[3:0] == 4'd4);
                automatic logic               do_dc_s   = (tick48_q[7:0] == 8'd5);
                automatic logic               do_dc_l   = (tick48_q[7:0] == 8'd6);
                automatic logic               do_dc_r   = !MONO_AUX && (tick48_q[7:0] == 8'd7);
                automatic logic signed [15:0] iir_in    = do_spkr ? spkr_tgt     :
                                                          do_dc_s ? spkr_filt_q  :
                                                          (MONO_AUX || do_dc_l) ? aux_l_sync_q : aux_r_sync_q;
                automatic logic signed [15:0] iir_st    = do_spkr ? spkr_filt_q  :
                                                          do_dc_s ? spkr_dc_q    :
                                                          (MONO_AUX || do_dc_l) ? aux_dc_l_q   : aux_dc_r_q;
                automatic logic signed [16:0] iir_err   = {iir_in[15], iir_in} - {iir_st[15], iir_st};
                automatic logic signed [15:0] iir_next  = iir_st + iir_step_div128(iir_err);
                if (do_spkr) spkr_filt_q <= iir_next;
                if (do_dc_s) spkr_dc_q   <= iir_next;
                if (do_dc_l) aux_dc_l_q  <= iir_next;
                if (do_dc_r) aux_dc_r_q  <= iir_next;
            end

            tick48_q <= tick48_q + 9'd1;

            begin
                automatic logic               load_r    = (tick48_q != 9'd0);
                automatic logic signed [15:0] curr_mux  = load_r ? s_curr_r_q : s_curr_l_q;
                automatic logic signed [15:0] prev_mux  = load_r ? s_prev_r_q : s_prev_l_q;
                automatic logic signed [16:0] diff_mux  = {curr_mux[15], curr_mux} - {prev_mux[15], prev_mux};
                automatic logic signed [15:0] aux_s_mux = (!MONO_AUX && interp_ch_q) ? aux_r_sync_q : aux_l_sync_q;
                automatic logic signed [15:0] aux_d_mux = (!MONO_AUX && interp_ch_q) ? aux_dc_r_q   : aux_dc_l_q;
                automatic logic signed [16:0] spkr_ac   = {spkr_filt_q[15], spkr_filt_q} - {spkr_dc_q[15], spkr_dc_q};
                automatic logic signed [16:0] aux_ac    = {aux_s_mux[15], aux_s_mux} - {aux_d_mux[15], aux_d_mux};
                automatic logic signed [15:0] mix_sat   = sat16({{2{interp_acc_w[23]}}, interp_acc_w[23:8]} +
                                                                {aux_ac[16], aux_ac} +
                                                                {spkr_ac[16], spkr_ac});
                if (tick48_q == 9'd0) begin
                    interp_busy_q <= 1'b1;
                    interp_ch_q   <= 1'b0;
                    interp_frac_q <= frac_q[15:8];
                    interp_diff_q <= diff_mux;
                    interp_prev_q <= prev_mux;
                end else if (interp_busy_q) begin
                    if (!interp_ch_q) begin
                        out_l_tmp_q   <= mix_sat;
                        interp_ch_q   <= 1'b1;
                        interp_diff_q <= diff_mux;
                        interp_prev_q <= prev_mux;
                    end else begin
                        interp_busy_q <= 1'b0;
                        audio_l       <= out_l_tmp_q;
                        audio_r       <= mix_sat;
                    end
                end
            end
        end
    end

endmodule
