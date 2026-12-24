// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Gravis UltraSound Classic (ICS GF1) 32-voice wavetable synthesizer.
// Reference: Advanced Gravis UltraSound GF1 Lowlevel ToolKit v2.22.
// Exact 617.4 kHz voice clock (14 voice steps per 44.1 kHz frame, 14..32
// active voices pitch scaling), 1 MB (4x256 KB) bank-shifted 8/16-bit DRAM,
// 2-point linear interpolation, forward/ping-pong loop, rollover + wave-end +
// 12-bit log volume-ramper IRQs (0x246 / GF1REG 0x8F IRQ queue), AdLib
// timers 1/2 (80 us / 320 us), direct PIO (0x347), and 8237A DMA7.

module gus_gf1
    import aud_sdram_pkg::*;
(
    input  logic               clk_aud,
    input  logic               rst_aud,
    input  logic               en_gus,

    // 64-slot TDM frame timing
    input  logic [5:0]         slot_idx,
    input  logic [3:0]         slot_sub,

    // ISA register interface (clk_aud domain)
    // port_hi: 0 = 0x240..0x24F, 1 = 0x340..0x34F
    input  logic               reg_req,
    input  logic               reg_wr,
    input  logic               port_hi,
    input  logic [3:0]         port_off,
    input  logic               is_16bit,
    input  logic [15:0]        reg_wdata,
    output logic               reg_ready,
    output logic [15:0]        reg_rdata,

    // 8237A DMA handshake (default DMA7, configurable via 0x24B)
    output logic               dma_req,
    output logic               dma_is_read,  // 1 = GF1 DRAM -> system RAM
    output logic               dma_is_16bit,
    output logic [15:0]        dma_rdata,
    input  logic               dma_ack,
    input  logic               dma_tc,
    input  logic [15:0]        dma_wdata,

    // Runtime routing & IRQ
    output logic               irq_pending,
    output logic [3:0]         irq_num,
    output logic [2:0]         dma_ch,

    // SDRAM Voice Fetch Port (Slots 36..49, 2-word read)
    output logic               v_sdram_valid,
    output logic [25:0]        v_sdram_addr0,
    output logic [25:0]        v_sdram_addr1,
    input  logic               v_sdram_rvalid,
    input  logic [15:0]        v_sdram_rdata0,
    input  logic [15:0]        v_sdram_rdata1,

    // SDRAM Host Port (Slots 50..61: PIO 0x347 & DMA7)
    output aud_sdram_req_t     dram_sdram_req,
    input  aud_sdram_rsp_t     dram_sdram_rsp,

    // Signed 24-bit stereo output
    output logic signed [23:0] pcm_l,
    output logic signed [23:0] pcm_r
);

    // 256x16 M10K exponential mantissa LUT for 12-bit log volume
    logic [7:0]  lut_addr;
    logic [15:0] lut_q;

    gus_gf1_lut u_lut (
        .clk  (clk_aud),
        .addr (lut_addr),
        .dout (lut_q)
    );

    // Voice State M10K: 32 voices x 8 words x 32b (1 M10K)
    //  0: {8'd0, vol_ctrl[7:0], pan[3:0], 4'd0, ctrl[7:0]}
    //  1: {vol_cur[15:0], fc[15:0]}
    //  2: {3'd0, start_addr[28:0]}
    //  3: {3'd0, end_addr[28:0]}
    //  4: {3'd0, cur_addr[28:0]}
    //  5: {8'd0, vol_end[7:0], vol_start[7:0], vol_rate[7:0]}
    //  6: {23'd0, ramp_presc[8:0]}
    //  7: spare
    (* ramstyle = "M10K" *) logic [31:0] gmem [0:255];
    logic [7:0]  gm_raddr, gm_waddr;
    logic        gm_we;
    logic [31:0] gm_wdata, gm_q;

    always_ff @(posedge clk_aud) begin
        gm_q <= gmem[gm_raddr];
        if (gm_we) gmem[gm_waddr] <= gm_wdata;
    end

    // Global GF1 registers
    logic [7:0]  mix_ctrl_q;     // 0x240 (bit1=out_mute, bit3=latch_en, bit6=irq/dma mux)
    logic [3:0]  irq_num_q;      // Default IRQ11
    logic [2:0]  dma_ch_q;       // Default DMA7
    logic [4:0]  sel_voice_q;    // 0x342
    logic [7:0]  reg_idx_q;      // 0x343
    logic [4:0]  active_v_cnt_q; // 0x0E: N-1 (13..31 => 14..32 active voices)
    logic [7:0]  gf1_rst_q;      // 0x4C: bit0=run, bit1=DAC en, bit2=Master IRQ en

    // AdLib Timer 1 (80 us) & Timer 2 (320 us)
    logic [7:0]  tmr_idx_q;      // 0x248 (read back on 0x24A)
    logic [7:0]  tmr_ctrl_q;     // 0x45 (bit2=T1 IRQ en, bit3=T2 IRQ en)
    logic [7:0]  tmr_data_q;     // 0x249
    logic [7:0]  reg_24f_q;      // 0x24F bank select (0x00 = IRQ/DMA latches on 0x24B)
    logic [7:0]  t1_reload_q, t2_reload_q;
    logic [7:0]  t1_cnt_q, t2_cnt_q;
    logic        t1_flag_q, t2_flag_q;
    logic [11:0] t1_presc_q;
    logic [1:0]  t2_presc_q;

    // DRAM PIO (0x43/0x44/0x347) & 8237A DMA (0x41/0x42)
    logic [19:0] pio_addr_q;
    logic [7:0]  dma_ctrl_q;     // 0x41
    logic [15:0] dma_start_q;    // 0x42
    logic [19:0] dma_cur_addr_q;
    logic        dma_irq_pend_q;

    logic        pio_pend_q;
    logic        pio_is_wr_q;
    logic [7:0]  pio_wbyte_q;
    logic [7:0]  pio_rbyte_q;
    logic        pio_done_q;

    logic        dma_sdram_pend_q;
    logic        dma_sdram_we_q;
    logic [15:0] dma_sdram_wdata_q;
    logic [1:0]  dma_sdram_be_q;
    logic [19:0] dma_sdram_addr_q;
    logic        dma_rd_rdy_q;
    logic [15:0] dma_rd_buf_q;

    // Voice & Volume IRQ Queue (32-bit pending masks + round-robin pointer for 0x8F)
    logic [31:0] wave_irq_pend_q;
    logic [31:0] vol_irq_pend_q;
    logic [4:0]  irq_rr_q;
    logic [3:0]  irq_rearm_cnt_q;

    // Reset sweep
    logic        rst_sweep_q;
    logic [7:0]  rst_idx_q;

    // Host ISA register FSM
    typedef enum logic [2:0] {
        GH_IDLE = 3'd0,
        GH_WAIT = 3'd1,
        GH_RD1  = 3'd2,
        GH_RD2  = 3'd3,
        GH_WR   = 3'd4,
        GH_PIO  = 3'd5,
        GH_DONE = 3'd6
    } gh_st_e;

    gh_st_e      h_st_q;
    logic        h_wr_q;
    logic        h_port_hi_q;
    logic [3:0]  h_port_off_q;
    logic        h_is16_q;
    logic [15:0] h_wdata_q;
    logic [15:0] h_rdata_q;
    logic [2:0]  h_gm_slot_q;
    logic [7:0]  h_reg_idx_q;

    // 617.4 kHz Voice Prefetch & DSP Engine (14 steps/frame across slots 36..49)
    logic [4:0]  pf_v_q;
    logic [4:0]  sdram_v_q;
    logic [4:0]  active_sdram_v_q;
    logic [7:0]  pf_ctrl_q;
    logic [28:0] pf_start_q, pf_end_q;
    logic        pf_valid_q;
    logic [25:0] pf_a0_q, pf_a1_q;
    logic        pf_is16_q;
    logic        pf_a0_odd_q, pf_a1_odd_q;
    logic        sdram_is16_q, sdram_a0_odd_q, sdram_a1_odd_q;

    logic        dsp_pend_q;
    logic [4:0]  dsp_v_q;
    logic signed [15:0] dsp_s0_q, dsp_s1_q;
    logic [31:0] d_w0_q, d_w1_q, d_w2_q, d_w3_q, d_w4_q;
    logic [15:0] d_vol_exp_q;
    logic signed [15:0] d_interp_q;
    logic signed [23:0] d_vol_s_q;
    logic [28:0] d_next_cur_q;
    logic [15:0] d_next_vol_q;
    logic [7:0]  d_next_ctrl_q;
    logic [7:0]  d_next_vctrl_q;
    logic [8:0]  d_next_presc_q;

    // Frame accumulators (latched every time cur_v wraps active_v_cnt_q -> 0)
    logic signed [27:0] acc_l_q, acc_r_q;
    logic signed [23:0] pcm_l_q, pcm_r_q;

    // Single time-shared signed 18x18 DSP multiplier (1 DSP block)
    logic signed [17:0] gmul_a;
    logic signed [17:0] gmul_b;
    logic signed [35:0] gmul_p;
    assign gmul_p = gmul_a * gmul_b;

    // Helper: Convert 20-bit GF1 sample address into 20-bit physical byte address in 1 MB DRAM
    // 8-bit: linear 20-bit byte addr; 16-bit: 4 x 256 KB banks {bank[1:0], word[16:0], 1'b0}
    function automatic logic [19:0] gf1_phys_byte_addr(input logic [19:0] a, input logic is16);
        if (is16) gf1_phys_byte_addr = {a[19:18], a[16:0], 1'b0};
        else      gf1_phys_byte_addr = a;
    endfunction

    // Helper: 4-bit GF1 pan (0=left, 7=center, 15=right) -> 5-bit gain (0..16)
    function automatic logic [4:0] gf1_pan_l(input logic [3:0] p);
        gf1_pan_l = 5'd16 - {1'b0, p};
    endfunction
    function automatic logic [4:0] gf1_pan_r(input logic [3:0] p);
        gf1_pan_r = {1'b0, p} + 5'd1;
    endfunction

    // Masked static priority encoder for 0x8F IRQ queue (eliminates 64 dynamic 32:1 muxes)
    logic        any_v_irq;
    logic [4:0]  next_irq_v;
    logic        next_irq_wave, next_irq_vol;
    always_comb begin
        logic [31:0] pend_all, pend_hi, pend_eff;
        pend_all  = wave_irq_pend_q | vol_irq_pend_q;
        pend_hi   = pend_all & (32'hFFFF_FFFF << irq_rr_q);
        pend_eff  = (pend_hi != 32'd0) ? pend_hi : pend_all;
        any_v_irq = (pend_all != 32'd0);
        next_irq_v = 5'd0;
        for (int i = 31; i >= 0; i--) begin
            if (pend_eff[i]) next_irq_v = 5'(i);
        end
        next_irq_wave = wave_irq_pend_q[next_irq_v];
        next_irq_vol  = vol_irq_pend_q[next_irq_v];
    end

    // Free window for host M10K access
    wire host_m10k_free = !rst_sweep_q &&
                          ((slot_idx <= 6'd34) || (slot_idx >= 6'd51) || (slot_sub == 4'd14));

    wire do_gf1_pf  = (slot_idx >= 6'd35) && (slot_idx <= 6'd48);
    wire do_gf1_dsp = dsp_pend_q && (slot_idx >= 6'd37) && (slot_idx <= 6'd50);

    // M10K & LUT Address/Write Mux
    always_comb begin
        gm_raddr = 8'd0;
        gm_waddr = 8'd0;
        gm_we    = 1'b0;
        gm_wdata = 32'd0;
        lut_addr = 8'd0;

        if (rst_sweep_q) begin
            gm_we    = 1'b1;
            gm_waddr = rst_idx_q;
            // Word 0: voice & volume stopped (0x03), center pan (7)
            gm_wdata = (rst_idx_q[2:0] == 3'd0) ? 32'h0003_7003 : 32'd0;
        end else begin
            // DSP read/write phase (slots 37..50, sub 0..10)
            if (do_gf1_dsp) begin
                case (slot_sub)
                    4'd0: gm_raddr = {dsp_v_q, 3'd0}; // ctrl, pan, vol_ctrl
                    4'd1: gm_raddr = {dsp_v_q, 3'd1}; // vol_cur, fc
                    4'd2: begin
                        gm_raddr = {dsp_v_q, 3'd4};   // cur_addr
                        lut_addr = gm_q[27:20];       // vol_cur[11:4] mantissa
                    end
                    4'd3: gm_raddr = {dsp_v_q, 3'd2}; // start_addr
                    4'd4: gm_raddr = {dsp_v_q, 3'd3}; // end_addr
                    4'd5: gm_raddr = {dsp_v_q, 3'd5}; // vol_end, vol_start, vol_rate
                    4'd6: gm_raddr = {dsp_v_q, 3'd6}; // presc
                    4'd7: begin
                        gm_we    = 1'b1;
                        gm_waddr = {dsp_v_q, 3'd4};
                        gm_wdata = {3'd0, d_next_cur_q};
                    end
                    4'd8: begin
                        gm_we    = 1'b1;
                        gm_waddr = {dsp_v_q, 3'd1};
                        gm_wdata = {d_next_vol_q, d_w1_q[15:0]};
                    end
                    4'd9: begin
                        gm_we    = 1'b1;
                        gm_waddr = {dsp_v_q, 3'd0};
                        gm_wdata = {8'd0, d_next_vctrl_q, d_w0_q[15:8], d_next_ctrl_q};
                    end
                    4'd10: begin
                        gm_we    = 1'b1;
                        gm_waddr = {dsp_v_q, 3'd6};
                        gm_wdata = {23'd0, d_next_presc_q};
                    end
                    default: ;
                endcase
            end

            // Prefetch next GF1 voice for SDRAM fetch (slots 35..48, sub 9..12; raddr only!)
            if (do_gf1_pf) begin
                case (slot_sub)
                    4'd9:  gm_raddr = {pf_v_q, 3'd0}; // ctrl
                    4'd10: gm_raddr = {pf_v_q, 3'd2}; // start
                    4'd11: gm_raddr = {pf_v_q, 3'd3}; // end
                    4'd12: gm_raddr = {pf_v_q, 3'd4}; // cur
                    default: ;
                endcase
            end

            // Host ISA voice register R/W
            if (h_st_q == GH_RD1) begin
                gm_raddr = {sel_voice_q, h_gm_slot_q};
            end else if (h_st_q == GH_WR) begin
                gm_we    = 1'b1;
                gm_waddr = {sel_voice_q, h_gm_slot_q};
                gm_wdata = gm_q;
                case (h_reg_idx_q)
                    8'h00: gm_wdata[7:0]   = h_wdata_q[15:8];
                    8'h01: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[7:0]  = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[15:8] = h_wdata_q[15:8];
                    end
                    8'h02: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[23:16] = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[28:24] = h_wdata_q[12:8];
                    end
                    8'h03: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[7:0]  = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[15:8] = h_wdata_q[15:8];
                    end
                    8'h04: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[23:16] = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[28:24] = h_wdata_q[12:8];
                    end
                    8'h05: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[7:0]  = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[15:8] = h_wdata_q[15:8];
                    end
                    8'h06: gm_wdata[7:0]   = h_wdata_q[15:8];
                    8'h07: gm_wdata[15:8]  = h_wdata_q[15:8];
                    8'h08: gm_wdata[23:16] = h_wdata_q[15:8];
                    8'h09: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[23:16] = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[31:24] = h_wdata_q[15:8];
                    end
                    8'h0A: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[23:16] = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[28:24] = h_wdata_q[12:8];
                    end
                    8'h0B: begin
                        if (h_is16_q || (h_port_off_q == 4'h4)) gm_wdata[7:0]  = h_wdata_q[7:0];
                        if (h_is16_q || (h_port_off_q == 4'h5)) gm_wdata[15:8] = h_wdata_q[15:8];
                    end
                    8'h0C: gm_wdata[15:12] = h_wdata_q[11:8];
                    8'h0D: gm_wdata[23:16] = h_wdata_q[15:8];
                    default: ;
                endcase
            end
        end
    end

    // Single time-shared GF1 DSP multiplier operand mux
    always_comb begin
        logic [15:0] vol_lin;
        logic [3:0]  vexp;
        vol_lin = 16'd0;
        vexp    = 4'd0;
        gmul_a  = 18'sd0;
        gmul_b  = 18'sd0;
        if (do_gf1_dsp) begin
            case (slot_sub)
                4'd3: begin
                    // 2-point linear interpolation delta: (s1 - s0) * frac[8:0]
                    gmul_a = $signed({{2{dsp_s1_q[15]}}, dsp_s1_q}) - $signed({{2{dsp_s0_q[15]}}, dsp_s0_q});
                    gmul_b = {9'd0, gm_q[8:0]};
                end
                4'd4: begin
                    // 12-bit exponential volume scale
                    vexp    = d_w1_q[31:28];
                    vol_lin = (d_w1_q[31:20] == 12'd0) ? 16'd0 : (d_vol_exp_q >> (4'd15 - vexp));
                    gmul_a  = {{2{d_interp_q[15]}}, d_interp_q};
                    gmul_b  = {2'b00, vol_lin};
                end
                4'd5: begin
                    gmul_a = d_vol_s_q[23:6];
                    gmul_b = {13'd0, gf1_pan_l(d_w0_q[15:12])};
                end
                4'd6: begin
                    gmul_a = d_vol_s_q[23:6];
                    gmul_b = {13'd0, gf1_pan_r(d_w0_q[15:12])};
                end
                default: ;
            endcase
        end
    end

    // SDRAM Host Port Arbitration (PIO 0x347 has priority over DMA7)
    always_comb begin
        dram_sdram_req = AUD_SDRAM_REQ_IDLE;
        if (en_gus && !rst_sweep_q) begin
            if (pio_pend_q) begin
                dram_sdram_req.valid     = 1'b1;
                dram_sdram_req.we        = pio_is_wr_q;
                dram_sdram_req.word_addr = AUD_GF1_RAM_WORD_BASE + {7'd0, pio_addr_q[19:1]};
                dram_sdram_req.wdata     = {pio_wbyte_q, pio_wbyte_q};
                dram_sdram_req.be        = pio_addr_q[0] ? 2'b10 : 2'b01;
            end else if (dma_sdram_pend_q) begin
                dram_sdram_req.valid     = 1'b1;
                dram_sdram_req.we        = dma_sdram_we_q;
                dram_sdram_req.word_addr = AUD_GF1_RAM_WORD_BASE + {7'd0, dma_sdram_addr_q[19:1]};
                dram_sdram_req.wdata     = dma_sdram_wdata_q;
                dram_sdram_req.be        = dma_sdram_be_q;
            end
        end
    end

    // DMA handshake signals
    assign dma_is_read  = dma_ctrl_q[1];
    assign dma_is_16bit = dma_ctrl_q[2];
    assign dma_rdata    = dma_rd_buf_q;
    assign dma_req      = en_gus && dma_ctrl_q[0] &&
                          (dma_ctrl_q[1] ? dma_rd_rdy_q : !dma_sdram_pend_q);

    // Main sequential engine
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            rst_sweep_q       <= 1'b1;
            rst_idx_q         <= 8'd0;
            mix_ctrl_q        <= 8'h09; // Line-out enabled, latches enabled
            irq_num_q         <= 4'd11; // Default IRQ11
            dma_ch_q          <= 3'd7;  // Default DMA7
            sel_voice_q       <= 5'd0;
            reg_idx_q         <= 8'h00;
            active_v_cnt_q    <= 5'd13; // 14 active voices (44.1 kHz)
            gf1_rst_q         <= 8'h00;

            tmr_idx_q         <= 8'h00;
            tmr_ctrl_q        <= 8'h00;
            tmr_data_q        <= 8'h00;
            reg_24f_q         <= 8'h00;
            t1_reload_q       <= 8'h00;
            t2_reload_q       <= 8'h00;
            t1_cnt_q          <= 8'h00;
            t2_cnt_q          <= 8'h00;
            t1_flag_q         <= 1'b0;
            t2_flag_q         <= 1'b0;
            t1_presc_q        <= 12'd0;
            t2_presc_q        <= 2'd0;

            pio_addr_q        <= 20'd0;
            dma_ctrl_q        <= 8'h00;
            dma_start_q       <= 16'd0;
            dma_cur_addr_q    <= 20'd0;
            dma_irq_pend_q    <= 1'b0;
            pio_pend_q        <= 1'b0;
            pio_is_wr_q       <= 1'b0;
            pio_wbyte_q       <= 8'h00;
            pio_rbyte_q       <= 8'h00;
            pio_done_q        <= 1'b0;

            dma_sdram_pend_q  <= 1'b0;
            dma_sdram_we_q    <= 1'b0;
            dma_sdram_wdata_q <= 16'd0;
            dma_sdram_be_q    <= 2'b11;
            dma_sdram_addr_q  <= 20'd0;
            dma_rd_rdy_q      <= 1'b0;
            dma_rd_buf_q      <= 16'd0;

            wave_irq_pend_q   <= 32'd0;
            vol_irq_pend_q    <= 32'd0;
            irq_rr_q          <= 5'd0;
            irq_rearm_cnt_q   <= 4'd0;

            h_st_q            <= GH_IDLE;
            h_wr_q            <= 1'b0;
            h_port_hi_q       <= 1'b0;
            h_port_off_q      <= 4'd0;
            h_is16_q          <= 1'b0;
            h_wdata_q         <= 16'd0;
            h_rdata_q         <= 16'd0;
            h_gm_slot_q       <= 3'd0;
            h_reg_idx_q       <= 8'h00;

            pf_v_q            <= 5'd0;
            sdram_v_q         <= 5'd0;
            active_sdram_v_q  <= 5'd0;
            pf_ctrl_q         <= 8'h03;
            pf_start_q        <= 29'd0;
            pf_end_q          <= 29'd0;
            pf_valid_q        <= 1'b0;
            pf_a0_q           <= 26'd0;
            pf_a1_q           <= 26'd0;
            pf_is16_q         <= 1'b0;
            pf_a0_odd_q       <= 1'b0;
            pf_a1_odd_q       <= 1'b0;
            sdram_is16_q      <= 1'b0;
            sdram_a0_odd_q    <= 1'b0;
            sdram_a1_odd_q    <= 1'b0;

            dsp_pend_q        <= 1'b0;
            dsp_v_q           <= 5'd0;
            dsp_s0_q          <= 16'sd0;
            dsp_s1_q          <= 16'sd0;
            d_w0_q            <= 32'd0;
            d_w1_q            <= 32'd0;
            d_w2_q            <= 32'd0;
            d_w3_q            <= 32'd0;
            d_w4_q            <= 32'd0;
            d_vol_exp_q       <= 16'd0;
            d_interp_q        <= 16'sd0;
            d_vol_s_q         <= 24'sd0;
            d_next_cur_q      <= 29'd0;
            d_next_vol_q      <= 16'd0;
            d_next_ctrl_q     <= 8'h03;
            d_next_vctrl_q    <= 8'h03;
            d_next_presc_q    <= 9'd0;

            acc_l_q           <= 28'sd0;
            acc_r_q           <= 28'sd0;
            pcm_l_q           <= 24'sd0;
            pcm_r_q           <= 24'sd0;
        end else begin
            if (irq_rearm_cnt_q != 4'd0) begin
                irq_rearm_cnt_q <= irq_rearm_cnt_q - 4'd1;
            end

            if (rst_sweep_q) begin
                if (rst_idx_q == 8'hFF) rst_sweep_q <= 1'b0;
                else                    rst_idx_q   <= rst_idx_q + 8'd1;
            end

            // AdLib Timers 1 (80 us = 3613 clk_aud) & 2 (320 us = 4 x 80 us)
            if (t1_presc_q == 12'd3612) begin
                t1_presc_q <= 12'd0;
                if (tmr_data_q[0]) begin
                    if (t1_cnt_q == 8'hFF) begin
                        t1_cnt_q <= t1_reload_q;
                        if (!tmr_data_q[6]) t1_flag_q <= 1'b1;
                    end else begin
                        t1_cnt_q <= t1_cnt_q + 8'd1;
                    end
                end
                t2_presc_q <= t2_presc_q + 2'd1;
                if ((t2_presc_q == 2'd3) && tmr_data_q[1]) begin
                    if (t2_cnt_q == 8'hFF) begin
                        t2_cnt_q <= t2_reload_q;
                        if (!tmr_data_q[5]) t2_flag_q <= 1'b1;
                    end else begin
                        t2_cnt_q <= t2_cnt_q + 8'd1;
                    end
                end
            end else begin
                t1_presc_q <= t1_presc_q + 12'd1;
            end

            // DRAM PIO / DMA SDRAM completion
            pio_done_q <= 1'b0;
            if (dram_sdram_rsp.ready) begin
                if (pio_pend_q) begin
                    pio_pend_q  <= 1'b0;
                    pio_rbyte_q <= pio_addr_q[0] ? dram_sdram_rsp.rdata[15:8] : dram_sdram_rsp.rdata[7:0];
                    pio_done_q  <= 1'b1;
                end else if (dma_sdram_pend_q) begin
                    dma_sdram_pend_q <= 1'b0;
                    if (!dma_sdram_we_q) begin
                        logic [15:0] raw_rd;
                        raw_rd = dma_ctrl_q[2] ? dram_sdram_rsp.rdata :
                                 {8'd0, (dma_sdram_addr_q[0] ? dram_sdram_rsp.rdata[15:8] : dram_sdram_rsp.rdata[7:0])};
                        dma_rd_buf_q <= dma_ctrl_q[7] ?
                                        (dma_ctrl_q[2] ? (raw_rd ^ (dma_ctrl_q[6] ? 16'h8000 : 16'h8080))
                                                       : (raw_rd ^ 16'h0080)) : raw_rd;
                        dma_rd_rdy_q <= 1'b1;
                    end
                end
            end

            // Trigger DMA DRAM read prefetch when DMA read mode enabled
            if (dma_ctrl_q[0] && dma_ctrl_q[1] && !dma_rd_rdy_q && !dma_sdram_pend_q) begin
                dma_sdram_pend_q <= 1'b1;
                dma_sdram_we_q   <= 1'b0;
                dma_sdram_addr_q <= dma_cur_addr_q;
                dma_sdram_be_q   <= 2'b11;
            end

            // Handle 8237A DMA acknowledge
            if (dma_ack && dma_ctrl_q[0]) begin
                if (!dma_ctrl_q[1]) begin
                    // RAM -> GF1 DRAM write
                    logic [15:0] d_conv;
                    if (dma_ctrl_q[2]) begin
                        d_conv            = dma_ctrl_q[7] ? (dma_wdata ^ (dma_ctrl_q[6] ? 16'h8000 : 16'h8080))
                                                          : dma_wdata;
                        dma_sdram_wdata_q <= d_conv;
                        dma_sdram_be_q    <= 2'b11;
                        dma_cur_addr_q    <= dma_cur_addr_q + 20'd2;
                    end else begin
                        logic [7:0] b8;
                        b8                = dma_ctrl_q[7] ? (dma_wdata[7:0] ^ 8'h80) : dma_wdata[7:0];
                        dma_sdram_wdata_q <= {b8, b8};
                        dma_sdram_be_q    <= dma_cur_addr_q[0] ? 2'b10 : 2'b01;
                        dma_cur_addr_q    <= dma_cur_addr_q + 20'd1;
                    end
                    dma_sdram_addr_q <= dma_cur_addr_q;
                    dma_sdram_we_q   <= 1'b1;
                    dma_sdram_pend_q <= 1'b1;
                end else begin
                    // GF1 DRAM -> RAM read
                    dma_rd_rdy_q   <= 1'b0;
                    dma_cur_addr_q <= dma_cur_addr_q + (dma_ctrl_q[2] ? 20'd2 : 20'd1);
                end

                if (dma_tc) begin
                    dma_ctrl_q[0]  <= 1'b0;
                    dma_irq_pend_q <= 1'b1;
                end
            end

            // Host ISA Register Access FSM
            case (h_st_q)
                GH_IDLE: begin
                    if (reg_req && !rst_sweep_q) begin
                        h_wr_q       <= reg_wr;
                        h_port_hi_q  <= port_hi;
                        h_port_off_q <= port_off;
                        h_is16_q     <= is_16bit;
                        h_wdata_q    <= reg_wdata;
                        h_reg_idx_q  <= reg_idx_q;

                        if (!port_hi) begin
                            // 0x240..0x24F global control/status ports
                            h_st_q <= GH_DONE;
                            case (port_off)
                                4'h0: if (reg_wr) mix_ctrl_q <= reg_wdata[7:0];
                                      else h_rdata_q <= {8'd0, mix_ctrl_q};
                                4'h6: h_rdata_q <= {8'd0,
                                                    (dma_irq_pend_q && dma_ctrl_q[5]),
                                                    (|vol_irq_pend_q),
                                                    (|wave_irq_pend_q),
                                                    1'b0,
                                                    (t2_flag_q && tmr_ctrl_q[3]),
                                                    (t1_flag_q && tmr_ctrl_q[2]),
                                                    2'b00};
                                4'h8: begin
                                    if (reg_wr) tmr_idx_q <= reg_wdata[7:0];
                                    else h_rdata_q <= {8'd0, (t1_flag_q || t2_flag_q), t1_flag_q, t2_flag_q, 5'd0};
                                end
                                4'h9: if (reg_wr && (tmr_idx_q == 8'h04)) begin
                                    if (reg_wdata[7]) begin
                                        t1_flag_q <= 1'b0;
                                        t2_flag_q <= 1'b0;
                                        if ((t1_flag_q && tmr_ctrl_q[2]) || (t2_flag_q && tmr_ctrl_q[3]))
                                            irq_rearm_cnt_q <= 4'd8;
                                    end else begin
                                        tmr_data_q <= reg_wdata[7:0];
                                        if (reg_wdata[0] && !tmr_data_q[0]) t1_cnt_q <= t1_reload_q;
                                        if (reg_wdata[1] && !tmr_data_q[1]) t2_cnt_q <= t2_reload_q;
                                    end
                                end
                                4'hA: if (!reg_wr) h_rdata_q <= {8'd0, tmr_idx_q};
                                4'hB: if (reg_wr && (reg_24f_q == 8'h00)) begin
                                    if (!mix_ctrl_q[6]) begin
                                        // DMA channel latch
                                        case (reg_wdata[2:0])
                                            3'd1: dma_ch_q <= 3'd1;
                                            3'd2: dma_ch_q <= 3'd3;
                                            3'd3: dma_ch_q <= 3'd5;
                                            3'd4: dma_ch_q <= 3'd6;
                                            3'd5: dma_ch_q <= 3'd7;
                                            default: dma_ch_q <= 3'd7;
                                        endcase
                                    end else begin
                                        // IRQ channel latch
                                        case (reg_wdata[2:0])
                                            3'd1: irq_num_q <= 4'd9;
                                            3'd2: irq_num_q <= 4'd5;
                                            3'd3: irq_num_q <= 4'd3;
                                            3'd4: irq_num_q <= 4'd7;
                                            3'd5: irq_num_q <= 4'd11;
                                            3'd6: irq_num_q <= 4'd12;
                                            3'd7: irq_num_q <= 4'd15;
                                            default: irq_num_q <= 4'd11;
                                        endcase
                                    end
                                end
                                4'hF: if (reg_wr) reg_24f_q <= reg_wdata[7:0];
                                      else        h_rdata_q <= {8'd0, reg_24f_q};
                                default: h_rdata_q <= 16'h00FF;
                            endcase
                        end else begin
                            // 0x340..0x34F GF1 voice & DRAM ports
                            case (port_off)
                                4'h0: begin h_rdata_q <= 16'h0002; h_st_q <= GH_DONE; end // MIDI status TX ready
                                4'h1: begin h_rdata_q <= 16'h0000; h_st_q <= GH_DONE; end
                                4'h2: begin
                                    if (reg_wr) sel_voice_q <= reg_wdata[4:0];
                                    else        h_rdata_q   <= {11'd0, sel_voice_q};
                                    h_st_q <= GH_DONE;
                                end
                                4'h3: begin
                                    if (reg_wr) reg_idx_q <= reg_wdata[7:0];
                                    else        h_rdata_q <= {8'd0, reg_idx_q};
                                    h_st_q <= GH_DONE;
                                end
                                4'h7: begin
                                    // Direct DRAM PIO byte access at pio_addr_q
                                    pio_pend_q  <= 1'b1;
                                    pio_is_wr_q <= reg_wr;
                                    pio_wbyte_q <= reg_wdata[7:0];
                                    h_st_q      <= GH_PIO;
                                end
                                4'h4, 4'h5: begin
                                    // GF1 Global or Voice register via 0x344 (16-bit/lo) or 0x345 (8-bit/hi)
                                    logic [15:0] w16;
                                    w16 = (port_off == 4'h5) ? {reg_wdata[7:0], 8'h00} : reg_wdata;
                                    h_wdata_q <= w16;

                                    if (reg_idx_q == 8'h0E || reg_idx_q == 8'h8E) begin
                                        if (reg_wr) begin
                                            logic [4:0] av;
                                            av = w16[12:8];
                                            active_v_cnt_q <= (av < 5'd13) ? 5'd13 : av;
                                        end else begin
                                            h_rdata_q <= {2'b11, 1'b0, active_v_cnt_q, 8'd0};
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h0F) begin
                                        // IRQ Source FIFO pop
                                        if (!reg_wr) begin
                                            if (any_v_irq) begin
                                                h_rdata_q <= {~next_irq_wave, ~next_irq_vol, 1'b1, next_irq_v, 8'd0};
                                                wave_irq_pend_q[next_irq_v] <= 1'b0;
                                                vol_irq_pend_q[next_irq_v]  <= 1'b0;
                                                irq_rr_q                    <= next_irq_v + 5'd1;
                                                irq_rearm_cnt_q             <= 4'd8;
                                            end else begin
                                                h_rdata_q <= 16'hE000;
                                            end
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h41) begin
                                        if (reg_wr) begin
                                            dma_ctrl_q   <= w16[15:8];
                                            dma_rd_rdy_q <= 1'b0;
                                            if (w16[8]) begin
                                                // Compute 20-bit byte start address from 0x42
                                                if (w16[10]) // 16-bit DMA bank-shifted
                                                    dma_cur_addr_q <= {dma_start_q[15:14], dma_start_q[12:0], 5'b00000};
                                                else
                                                    dma_cur_addr_q <= {dma_start_q, 4'b0000};
                                            end
                                        end else begin
                                            h_rdata_q      <= {dma_ctrl_q[7], dma_irq_pend_q, dma_ctrl_q[5:0], 8'd0};
                                            dma_irq_pend_q <= 1'b0;
                                            if (dma_irq_pend_q && dma_ctrl_q[5])
                                                irq_rearm_cnt_q <= 4'd8;
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h42) begin
                                        if (reg_wr) begin
                                            if (is_16bit)              dma_start_q       <= w16;
                                            else if (port_off == 4'h4) dma_start_q[7:0]  <= reg_wdata[7:0];
                                            else                       dma_start_q[15:8] <= reg_wdata[7:0];
                                        end else begin
                                            h_rdata_q <= dma_start_q;
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h43) begin
                                        if (reg_wr) begin
                                            if (is_16bit)              pio_addr_q[15:0] <= w16;
                                            else if (port_off == 4'h4) pio_addr_q[7:0]  <= reg_wdata[7:0];
                                            else                       pio_addr_q[15:8] <= reg_wdata[7:0];
                                        end else begin
                                            h_rdata_q <= pio_addr_q[15:0];
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h44) begin
                                        if (reg_wr) pio_addr_q[19:16] <= w16[11:8];
                                        else        h_rdata_q         <= {4'd0, pio_addr_q[19:16], 8'd0};
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h45) begin
                                        if (reg_wr) begin
                                            tmr_ctrl_q <= w16[15:8];
                                            if (!w16[10]) begin
                                                t1_flag_q <= 1'b0;
                                                if (t1_flag_q && tmr_ctrl_q[2]) irq_rearm_cnt_q <= 4'd8;
                                            end
                                            if (!w16[11]) begin
                                                t2_flag_q <= 1'b0;
                                                if (t2_flag_q && tmr_ctrl_q[3]) irq_rearm_cnt_q <= 4'd8;
                                            end
                                        end else begin
                                            h_rdata_q <= {tmr_ctrl_q, 8'd0};
                                        end
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h46) begin
                                        if (reg_wr) t1_reload_q <= w16[15:8];
                                        else        h_rdata_q   <= {t1_reload_q, 8'd0};
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h47) begin
                                        if (reg_wr) t2_reload_q <= w16[15:8];
                                        else        h_rdata_q   <= {t2_reload_q, 8'd0};
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h48 || reg_idx_q[6:0] == 7'h49) begin
                                        if (!reg_wr) h_rdata_q <= 16'h0000;
                                        h_st_q <= GH_DONE;
                                    end else if (reg_idx_q[6:0] == 7'h4C) begin
                                        if (reg_wr) begin
                                            gf1_rst_q <= w16[15:8];
                                            if (!w16[8]) begin
                                                wave_irq_pend_q <= 32'd0;
                                                vol_irq_pend_q  <= 32'd0;
                                                dma_irq_pend_q  <= 1'b0;
                                                t1_flag_q       <= 1'b0;
                                                t2_flag_q       <= 1'b0;
                                                tmr_ctrl_q      <= 8'h00;
                                                irq_rearm_cnt_q <= 4'd0;
                                            end
                                        end else begin
                                            h_rdata_q <= {gf1_rst_q, 8'd0};
                                        end
                                        h_st_q <= GH_DONE;
                                    end else begin
                                        // Per-voice M10K register (0x00..0x0D write, 0x80..0x8D read)
                                        case (reg_idx_q[3:0])
                                            4'h0, 4'hC, 4'hD: h_gm_slot_q <= 3'd0;
                                            4'h1, 4'h9:       h_gm_slot_q <= 3'd1;
                                            4'h2, 4'h3:       h_gm_slot_q <= 3'd2;
                                            4'h4, 4'h5:       h_gm_slot_q <= 3'd3;
                                            4'hA, 4'hB:       h_gm_slot_q <= 3'd4;
                                            4'h6, 4'h7, 4'h8: h_gm_slot_q <= 3'd5;
                                            default:          h_gm_slot_q <= 3'd0;
                                        endcase
                                        h_st_q <= GH_WAIT;
                                    end
                                end
                                default: begin h_rdata_q <= 16'h00FF; h_st_q <= GH_DONE; end
                            endcase
                        end
                    end
                end

                GH_WAIT: if (host_m10k_free) h_st_q <= GH_RD1;
                GH_RD1:  h_st_q <= h_wr_q ? GH_WR : GH_RD2;
                GH_RD2: begin
                    case (h_reg_idx_q[3:0])
                        4'h0: h_rdata_q <= {wave_irq_pend_q[sel_voice_q], gm_q[6:0], 8'd0};
                        4'h1: h_rdata_q <= gm_q[15:0];
                        4'h2: h_rdata_q <= {3'd0, gm_q[28:16]};
                        4'h3: h_rdata_q <= gm_q[15:0];
                        4'h4: h_rdata_q <= {3'd0, gm_q[28:16]};
                        4'h5: h_rdata_q <= gm_q[15:0];
                        4'h6: h_rdata_q <= {gm_q[7:0], 8'd0};
                        4'h7: h_rdata_q <= {gm_q[15:8], 8'd0};
                        4'h8: h_rdata_q <= {gm_q[23:16], 8'd0};
                        4'h9: h_rdata_q <= gm_q[31:16];
                        4'hA: h_rdata_q <= {3'd0, gm_q[28:16]};
                        4'hB: h_rdata_q <= gm_q[15:0];
                        4'hC: h_rdata_q <= {4'd0, gm_q[15:12], 8'd0};
                        4'hD: h_rdata_q <= {vol_irq_pend_q[sel_voice_q], gm_q[22:16], 8'd0};
                        default: h_rdata_q <= 16'd0;
                    endcase
                    h_st_q <= GH_DONE;
                end
                GH_WR: h_st_q <= GH_DONE;
                GH_PIO: begin
                    if (pio_done_q) begin
                        h_rdata_q <= {8'd0, pio_rbyte_q};
                        h_st_q    <= GH_DONE;
                    end
                end
                GH_DONE: h_st_q <= GH_IDLE;
                default: h_st_q <= GH_IDLE;
            endcase

            // Voice Prefetch for SDRAM Slots 36..49 (runs on slots 35..48, sub 10..13)
            if (!rst_sweep_q && do_gf1_pf) begin
                case (slot_sub)
                    4'd10: pf_ctrl_q  <= gm_q[7:0];
                    4'd11: pf_start_q <= gm_q[28:0];
                    4'd12: pf_end_q   <= gm_q[28:0];
                    4'd13: begin
                        logic        v_run, is16;
                        logic [19:0] idx0, idx1, p0, p1;
                        v_run = en_gus && gf1_rst_q[0] && !(pf_ctrl_q[0] || pf_ctrl_q[1]);
                        is16  = pf_ctrl_q[2];
                        idx0  = gm_q[28:9];
                        // Compute next interpolation sample index respecting loop end
                        if (pf_ctrl_q[3] && !pf_ctrl_q[4] && (idx0 >= pf_end_q[28:9]))
                            idx1 = pf_start_q[28:9];
                        else
                            idx1 = idx0 + 20'd1;

                        p0 = gf1_phys_byte_addr(idx0, is16);
                        p1 = gf1_phys_byte_addr(idx1, is16);

                        pf_valid_q  <= v_run;
                        pf_is16_q   <= is16;
                        pf_a0_odd_q <= p0[0];
                        pf_a1_odd_q <= p1[0];
                        pf_a0_q     <= {AUD_GF1_RAM_WORD_BASE[25:19], p0[19:1]};
                        pf_a1_q     <= {AUD_GF1_RAM_WORD_BASE[25:19], p1[19:1]};
                        sdram_v_q   <= pf_v_q;

                        if (pf_v_q >= active_v_cnt_q) pf_v_q <= 5'd0;
                        else                          pf_v_q <= pf_v_q + 5'd1;
                    end
                    default: ;
                endcase
            end

            // Capture attributes of currently active SDRAM fetch at slot_sub == 1
            if ((slot_idx >= 6'd36) && (slot_idx <= 6'd49) && (slot_sub == 4'd1)) begin
                active_sdram_v_q <= sdram_v_q;
                sdram_is16_q     <= pf_is16_q;
                sdram_a0_odd_q   <= pf_a0_odd_q;
                sdram_a1_odd_q   <= pf_a1_odd_q;
            end

            // Capture SDRAM response at slot_sub == 15 -> trigger DSP on next slot
            if ((slot_idx >= 6'd36) && (slot_idx <= 6'd49) && (slot_sub == 4'd15)) begin
                dsp_pend_q <= 1'b1;
                dsp_v_q    <= active_sdram_v_q;
                if (v_sdram_rvalid) begin
                    if (sdram_is16_q) begin
                        dsp_s0_q <= $signed(v_sdram_rdata0);
                        dsp_s1_q <= $signed(v_sdram_rdata1);
                    end else begin
                        dsp_s0_q <= $signed({sdram_a0_odd_q ? v_sdram_rdata0[15:8] : v_sdram_rdata0[7:0], 8'h00});
                        dsp_s1_q <= $signed({sdram_a1_odd_q ? v_sdram_rdata1[15:8] : v_sdram_rdata1[7:0], 8'h00});
                    end
                end else begin
                    dsp_s0_q <= 16'sd0;
                    dsp_s1_q <= 16'sd0;
                end
            end

            // DSP Interpolation + Volume Ramp + Wave/Ping-Pong/Rollover Update (slots 37..50)
            if (!rst_sweep_q && do_gf1_dsp) begin
                case (slot_sub)
                    4'd1: d_w0_q <= gm_q;
                    4'd2: d_w1_q <= gm_q;
                    4'd3: begin
                        d_w4_q      <= gm_q;
                        d_vol_exp_q <= lut_q;
                        d_interp_q  <= dsp_s0_q + $signed(gmul_p[24:9]);
                    end
                    4'd4: begin
                        d_w2_q    <= gm_q;
                        d_vol_s_q <= (!(d_w0_q[0] || d_w0_q[1])) ? gmul_p[32:9] : 24'sd0;
                    end
                    4'd5: begin
                        d_w3_q <= gm_q;
                        if (!(d_w0_q[0] || d_w0_q[1]))
                            acc_l_q <= acc_l_q + {{4{gmul_p[21]}}, gmul_p[21:0], 2'b00};
                    end
                    4'd6: begin
                        logic [7:0]         ctrl, vctrl;
                        logic [28:0]        cur_p, st_p, en_p, step_p, bnd_p, opp_p;
                        logic signed [30:0] cand_s, bnd_diff, wrap_s;
                        logic               hit_bound;

                        d_w2_q <= gm_q;
                        if (!(d_w0_q[0] || d_w0_q[1]))
                            acc_r_q <= acc_r_q + {{4{gmul_p[21]}}, gmul_p[21:0], 2'b00};

                        // Advance wave position (6.10 fc -> 20.9 step = fc >> 1)
                        ctrl      = d_w0_q[7:0];
                        vctrl     = d_w0_q[23:16];
                        st_p      = d_w2_q[28:0];
                        en_p      = d_w3_q[28:0];
                        cur_p     = d_w4_q[28:0];
                        step_p    = {14'd0, d_w1_q[15:1]};
                        hit_bound = 1'b0;

                        cand_s   = ctrl[6] ? ($signed({2'b00, cur_p}) - $signed({2'b00, step_p}))
                                           : ($signed({2'b00, cur_p}) + $signed({2'b00, step_p}));
                        bnd_p    = ctrl[6] ? st_p : en_p;
                        opp_p    = ctrl[6] ? en_p : st_p;
                        bnd_diff = ctrl[6] ? ($signed({2'b00, st_p}) - cand_s)
                                           : (cand_s - $signed({2'b00, en_p}));
                        wrap_s   = (!ctrl[6] && ctrl[4]) ? ($signed({2'b00, en_p}) - bnd_diff)
                                                         : ($signed({2'b00, st_p}) + bnd_diff);

                        if (en_gus && gf1_rst_q[0] && !(ctrl[0] || ctrl[1])) begin
                            if (!bnd_diff[30]) begin
                                if (vctrl[2] && !ctrl[4]) begin
                                    if (!ctrl[6])
                                        hit_bound = (cur_p < en_p) || ((cur_p == en_p) && (step_p != 29'd0));
                                    else
                                        hit_bound = (cur_p > st_p) || ((cur_p == st_p) && (step_p != 29'd0));
                                    cur_p = cand_s[30] ? 29'd0 : cand_s[28:0];
                                end else begin
                                    hit_bound = 1'b1;
                                    if (ctrl[3]) begin
                                        if (ctrl[4]) begin
                                            cur_p   = (!ctrl[6] && (wrap_s <= 31'sd0)) ? st_p : wrap_s[28:0];
                                            ctrl[6] = ~ctrl[6];
                                        end else begin
                                            cur_p = ctrl[6] ? opp_p : wrap_s[28:0];
                                        end
                                    end else begin
                                        cur_p     = bnd_p;
                                        ctrl[1:0] = 2'b11;
                                    end
                                end
                            end else begin
                                cur_p = cand_s[28:0];
                            end

                            if (hit_bound && ctrl[5]) begin
                                wave_irq_pend_q[dsp_v_q] <= 1'b1;
                            end
                        end

                        d_next_cur_q  <= cur_p;
                        d_next_ctrl_q <= ctrl;
                    end
                    4'd7: begin
                        // Volume Ramper step (12.4 fixed-point vol_cur[15:0])
                        logic [7:0]         vctrl, vrate;
                        logic [15:0]        vcur, vst, ven, vinc, vbnd_v, vopp_v;
                        logic signed [17:0] vcand_s, vbnd_diff;
                        logic [8:0]         presc, p_mask;
                        logic               ramp_tick, v_hit;

                        vctrl     = d_w0_q[23:16];
                        vrate     = d_w2_q[7:0];
                        vst       = {d_w2_q[15:8],  8'h00};
                        ven       = {d_w2_q[23:16], 8'h00};
                        vcur      = d_w1_q[31:16];
                        vinc      = {6'd0, vrate[5:0], 4'd0};
                        presc     = gm_q[8:0] + 9'd1;
                        v_hit     = 1'b0;
                        vbnd_v    = vctrl[6] ? vst : ven;
                        vopp_v    = vctrl[6] ? ven : vst;
                        vcand_s   = vctrl[6] ? ($signed({2'b00, vcur}) - $signed({2'b00, vinc}))
                                             : ($signed({2'b00, vcur}) + $signed({2'b00, vinc}));
                        vbnd_diff = vctrl[6] ? ($signed({2'b00, vst}) - vcand_s)
                                             : (vcand_s - $signed({2'b00, ven}));

                        case (vrate[7:6])
                            2'd0: p_mask = 9'd0;   // 1x
                            2'd1: p_mask = 9'd7;   // 8x
                            2'd2: p_mask = 9'd63;  // 64x
                            2'd3: p_mask = 9'd511; // 512x
                        endcase
                        ramp_tick = ((presc & p_mask) == 9'd0);

                        if (en_gus && gf1_rst_q[0] && !(vctrl[0] || vctrl[1]) && ramp_tick) begin
                            if (!vbnd_diff[17]) begin
                                v_hit = 1'b1;
                                if (vctrl[3]) begin
                                    if (vctrl[4]) begin vcur = vbnd_v; vctrl[6] = ~vctrl[6]; end
                                    else          vcur = vopp_v;
                                end else begin
                                    vcur       = vbnd_v;
                                    vctrl[1:0] = 2'b11;
                                end
                            end else begin
                                vcur = vcand_s[15:0];
                            end

                            if (v_hit && vctrl[5]) begin
                                vol_irq_pend_q[dsp_v_q] <= 1'b1;
                            end
                        end

                        d_next_vol_q   <= vcur;
                        d_next_vctrl_q <= vctrl;
                        d_next_presc_q <= presc;
                    end
                    4'd10: begin
                        dsp_pend_q <= 1'b0;
                        // Complete full active-voice scan -> latch stereo DAC output
                        if (dsp_v_q >= active_v_cnt_q) begin
                            if (en_gus && gf1_rst_q[0] && gf1_rst_q[1] && !mix_ctrl_q[1]) begin
                                pcm_l_q <= (acc_l_q > 28'sd8388607) ? 24'sd8388607 :
                                           (acc_l_q < -28'sd8388608) ? 24'sh800000 : acc_l_q[23:0];
                                pcm_r_q <= (acc_r_q > 28'sd8388607) ? 24'sd8388607 :
                                           (acc_r_q < -28'sd8388608) ? 24'sh800000 : acc_r_q[23:0];
                            end else begin
                                pcm_l_q <= 24'sd0;
                                pcm_r_q <= 24'sd0;
                            end
                            acc_l_q <= 28'sd0;
                            acc_r_q <= 28'sd0;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

    assign reg_ready = (h_st_q == GH_DONE);
    // 0x345 returns high byte of 16-bit GF1 register or 8-bit register value
    assign reg_rdata = (h_port_hi_q && (h_port_off_q == 4'h5)) ? {8'd0, h_rdata_q[15:8]} : h_rdata_q;

    assign irq_num     = irq_num_q;
    assign dma_ch      = dma_ch_q;
    assign irq_pending = en_gus && gf1_rst_q[2] && mix_ctrl_q[3] &&
                         (irq_rearm_cnt_q == 4'd0) &&
                         ((|wave_irq_pend_q) || (|vol_irq_pend_q) ||
                          (dma_irq_pend_q && dma_ctrl_q[5]) ||
                          (t1_flag_q && tmr_ctrl_q[2]) ||
                          (t2_flag_q && tmr_ctrl_q[3]));

    assign v_sdram_valid = pf_valid_q;
    assign v_sdram_addr0 = pf_a0_q;
    assign v_sdram_addr1 = pf_a1_q;

    assign pcm_l = pcm_l_q;
    assign pcm_r = pcm_r_q;

endmodule
