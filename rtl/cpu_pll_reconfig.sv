// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Cyclone V runtime CPU PLL reconfiguration controller (50 MHz CLK_50M domain).
// Programs integer 50%-duty M and C0 dividers via Altera pll_cfg for OSD presets:
//   2'd0:  85.000 MHz (M = 17 [9+8 odd], VCO =  850 MHz, C0 = 10 [5+5])
//   2'd1:  80.000 MHz (M = 16 [8+8],     VCO =  800 MHz, C0 = 10 [5+5])
//   2'd2:  90.000 MHz (M = 18 [9+9],     VCO =  900 MHz, C0 = 10 [5+5])
//   2'd3: 100.000 MHz (M = 20 [10+10],   VCO = 1000 MHz, C0 = 10 [5+5])

module cpu_pll_reconfig (
    input  logic        clk_50m,
    input  logic        rst,
    input  logic [1:0]  cfg_cpu_freq,
    input  logic        pll_locked,
    output logic [63:0] reconfig_to_pll,
    input  logic [63:0] reconfig_from_pll,
    output logic        reconfig_rst
);

    localparam logic [5:0] REG_MODE  = 6'd0;
    localparam logic [5:0] REG_START = 6'd2;
    localparam logic [5:0] REG_N     = 6'd3;
    localparam logic [5:0] REG_M     = 6'd4;
    localparam logic [5:0] REG_C     = 6'd5;

    (* syn_encoding = "user" *)
    typedef enum logic [3:0] {
        ST_IDLE         = 4'd0,
        ST_PRE_DRAIN    = 4'd1,
        ST_WR_MODE      = 4'd2,
        ST_GAP_MODE     = 4'd3,
        ST_WR_N         = 4'd4,
        ST_GAP_N        = 4'd5,
        ST_WR_M         = 4'd6,
        ST_GAP_M        = 4'd7,
        ST_WR_C0        = 4'd8,
        ST_GAP_C0_A     = 4'd9,
        ST_GAP_C0_B     = 4'd10,
        ST_WR_START     = 4'd11,
        ST_START_SETTLE = 4'd12,
        ST_WAIT_LOCK    = 4'd13,
        ST_POST_HOLD    = 4'd14
    } state_e;

    state_e      state_q;
    logic [1:0]  freq_meta1_q, freq_meta2_q, freq_prev_q, freq_stable_q;
    logic [2:0]  freq_stab_cnt_q;
    logic        lock_meta1_q, lock_meta2_q;

    logic [1:0]  cur_freq_q, tgt_freq_q;
    logic [6:0]  hold_cnt_q;
    logic        reconfig_rst_q;

    logic        mgmt_waitrequest;
    logic        mgmt_write_q;
    logic [5:0]  mgmt_addr_q;
    logic [31:0] mgmt_wdata_q;

    logic [31:0] m_reg_val, c0_reg_val;
    always_comb begin
        case (tgt_freq_q)
            2'd0: begin // 85 MHz: M = 9+8 = 17 (odd_div=1, 850 MHz), C0 = 5+5 = 10
                m_reg_val  = {16'h0002, 8'd9,  8'd8};
                c0_reg_val = {16'h0000, 8'd5,  8'd5};
            end
            2'd1: begin // 80 MHz: M = 8+8 = 16 (800 MHz), C0 = 5+5 = 10
                m_reg_val  = {16'h0000, 8'd8,  8'd8};
                c0_reg_val = {16'h0000, 8'd5,  8'd5};
            end
            2'd2: begin // 90 MHz: M = 9+9 = 18 (900 MHz), C0 = 5+5 = 10
                m_reg_val  = {16'h0000, 8'd9,  8'd9};
                c0_reg_val = {16'h0000, 8'd5,  8'd5};
            end
            2'd3: begin // 100 MHz: M = 10+10 = 20 (1000 MHz), C0 = 5+5 = 10
                m_reg_val  = {16'h0000, 8'd10, 8'd10};
                c0_reg_val = {16'h0000, 8'd5,  8'd5};
            end
        endcase
    end

    always_ff @(posedge clk_50m) begin
        freq_meta1_q <= cfg_cpu_freq;
        freq_meta2_q <= freq_meta1_q;
        lock_meta1_q <= pll_locked;
        lock_meta2_q <= lock_meta1_q;

        if (rst) begin
            freq_prev_q     <= 2'd0;
            freq_stable_q   <= 2'd0;
            freq_stab_cnt_q <= 3'd0;
            cur_freq_q      <= 2'd0;
            tgt_freq_q      <= 2'd0;
            hold_cnt_q      <= 7'd0;
            reconfig_rst_q  <= 1'b0;
            mgmt_write_q    <= 1'b0;
            mgmt_addr_q     <= 6'd0;
            mgmt_wdata_q    <= 32'd0;
            state_q         <= ST_IDLE;
        end else begin
            if (freq_meta2_q != freq_prev_q) begin
                freq_prev_q     <= freq_meta2_q;
                freq_stab_cnt_q <= 3'd0;
            end else if (freq_stab_cnt_q != 3'd7) begin
                freq_stab_cnt_q <= freq_stab_cnt_q + 3'd1;
            end else begin
                freq_stable_q <= freq_meta2_q;
            end

            case (state_q)
                ST_IDLE: begin
                    mgmt_write_q <= 1'b0;
                    if ((freq_stable_q != cur_freq_q) && lock_meta2_q && !mgmt_waitrequest) begin
                        tgt_freq_q     <= freq_stable_q;
                        reconfig_rst_q <= 1'b1;
                        hold_cnt_q     <= 7'd15;
                        state_q        <= ST_PRE_DRAIN;
                    end
                end

                ST_PRE_DRAIN: begin
                    if (hold_cnt_q != 7'd0) begin
                        hold_cnt_q <= hold_cnt_q - 7'd1;
                    end else begin
                        mgmt_addr_q  <= REG_MODE;
                        mgmt_wdata_q <= 32'd0;
                        mgmt_write_q <= 1'b1;
                        state_q      <= ST_WR_MODE;
                    end
                end

                ST_WR_MODE: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write_q <= 1'b0;
                        state_q      <= ST_GAP_MODE;
                    end
                end

                ST_GAP_MODE: begin
                    mgmt_addr_q  <= REG_N;
                    mgmt_wdata_q <= 32'h0001_0000; // N counter bypassed (N = 1)
                    mgmt_write_q <= 1'b1;
                    state_q      <= ST_WR_N;
                end

                ST_WR_N: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write_q <= 1'b0;
                        state_q      <= ST_GAP_N;
                    end
                end

                ST_GAP_N: begin
                    mgmt_addr_q  <= REG_M;
                    mgmt_wdata_q <= m_reg_val;
                    mgmt_write_q <= 1'b1;
                    state_q      <= ST_WR_M;
                end

                ST_WR_M: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write_q <= 1'b0;
                        state_q      <= ST_GAP_M;
                    end
                end

                ST_GAP_M: begin
                    mgmt_addr_q  <= REG_C;
                    mgmt_wdata_q <= c0_reg_val;
                    mgmt_write_q <= 1'b1;
                    state_q      <= ST_WR_C0;
                end

                ST_WR_C0: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write_q <= 1'b0;
                        state_q      <= ST_GAP_C0_A;
                    end
                end

                ST_GAP_C0_A: begin
                    state_q <= ST_GAP_C0_B;
                end

                ST_GAP_C0_B: begin
                    mgmt_addr_q  <= REG_START;
                    mgmt_wdata_q <= 32'd0;
                    mgmt_write_q <= 1'b1;
                    state_q      <= ST_WR_START;
                end

                ST_WR_START: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write_q <= 1'b0;
                        hold_cnt_q   <= 7'd7;
                        state_q      <= ST_START_SETTLE;
                    end
                end

                ST_START_SETTLE: begin
                    if (hold_cnt_q != 7'd0) begin
                        hold_cnt_q <= hold_cnt_q - 7'd1;
                    end else begin
                        state_q <= ST_WAIT_LOCK;
                    end
                end

                ST_WAIT_LOCK: begin
                    if (!mgmt_waitrequest && lock_meta2_q) begin
                        hold_cnt_q <= 7'd63;
                        state_q    <= ST_POST_HOLD;
                    end
                end

                ST_POST_HOLD: begin
                    if (!lock_meta2_q) begin
                        state_q <= ST_WAIT_LOCK;
                    end else if (hold_cnt_q != 7'd0) begin
                        hold_cnt_q <= hold_cnt_q - 7'd1;
                    end else begin
                        cur_freq_q     <= tgt_freq_q;
                        reconfig_rst_q <= 1'b0;
                        state_q        <= ST_IDLE;
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

    assign reconfig_rst = reconfig_rst_q;

`ifdef VERILATOR
    assign mgmt_waitrequest = 1'b0;
    assign reconfig_to_pll  = 64'd0;
`else
    pll_cfg u_pll_cfg (
        .mgmt_clk          (clk_50m),
        .mgmt_reset        (rst),
        .mgmt_waitrequest  (mgmt_waitrequest),
        .mgmt_read         (1'b0),
        .mgmt_write        (mgmt_write_q),
        .mgmt_readdata     (),
        .mgmt_address      (mgmt_addr_q),
        .mgmt_writedata    (mgmt_wdata_q),
        .reconfig_to_pll   (reconfig_to_pll),
        .reconfig_from_pll (reconfig_from_pll)
    );
`endif

endmodule
