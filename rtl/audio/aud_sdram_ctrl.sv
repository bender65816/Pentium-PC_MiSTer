// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Shared 90.3168 MHz (2x 45.1584 MHz) deterministic 64-slot 16-bit GPIO SDRAM
// controller for Track P1F (EMU8000 ROM/RAM/FX + ICS GF1 DRAM + Host I/O).

module aud_sdram_ctrl
    import aud_sdram_pkg::*;
#(
    parameter int unsigned INIT_WAIT_CLKS = 9100 // >= 100 us at 90.3168 MHz
) (
    input  logic        clk_aud,
    input  logic        clk_sdram,
    input  logic        rst_aud,
    input  logic        rst_sdram,

    // 64-slot TDM frame timing (clk_aud domain)
    input  logic [5:0]  slot_idx,
    input  logic [3:0]  slot_sub,
    output logic        init_done,

    // Slots 0..31: EMU8000 voice 4-word sample cache refill (clk_aud domain)
    input  logic        emu_v_valid,
    input  logic [25:0] emu_v_addr0,
    input  logic [25:0] emu_v_addr1,
    input  logic [25:0] emu_v_addr2,
    input  logic [25:0] emu_v_addr3,
    output logic        emu_v_rvalid,
    output logic [15:0] emu_v_rdata0,
    output logic [15:0] emu_v_rdata1,
    output logic [15:0] emu_v_rdata2,
    output logic [15:0] emu_v_rdata3,

    // Slots 32..35: EMU8000 FX delay tank 2-op R/W (clk_aud domain)
    input  logic        fx_op0_valid,
    input  logic        fx_op0_we,
    input  logic [25:0] fx_op0_addr,
    input  logic [15:0] fx_op0_wdata,
    input  logic        fx_op1_valid,
    input  logic        fx_op1_we,
    input  logic [25:0] fx_op1_addr,
    input  logic [15:0] fx_op1_wdata,
    output logic        fx_done,
    output logic [15:0] fx_rdata0,
    output logic [15:0] fx_rdata1,

    // Slots 36..49: ICS GF1 voice 2-word fetch (clk_aud domain)
    input  logic        gf1_v_valid,
    input  logic [25:0] gf1_v_addr0,
    input  logic [25:0] gf1_v_addr1,
    output logic        gf1_v_rvalid,
    output logic [15:0] gf1_v_rdata0,
    output logic [15:0] gf1_v_rdata1,

    // Slots 50..61: Host I/O port (ioctl_rom, EMU8000 PIO, GF1 PIO/DMA)
    input  aud_sdram_req_t host_req,
    input  logic           host_allow_rom_wr,
    output aud_sdram_rsp_t host_rsp,

    // Registered external 16-bit SDR SDRAM pads (clk_sdram domain)
    output logic        sdram_cke,
    output logic [12:0] sdram_a,
    output logic [1:0]  sdram_ba,
    output logic [15:0] sdram_dq_o,
    output logic        sdram_dq_oe,
    input  logic [15:0] sdram_dq_i,
    output logic        sdram_dqml,
    output logic        sdram_dqmh,
    output logic        sdram_ncs,
    output logic        sdram_ncas,
    output logic        sdram_nras,
    output logic        sdram_nwe
);

    // JEDEC SDR SDRAM command encodings: {ncs, nras, ncas, nwe}
    localparam logic [3:0] CMD_NOP  = 4'b0111;
    localparam logic [3:0] CMD_ACT  = 4'b0011;
    localparam logic [3:0] CMD_RD   = 4'b0101;
    localparam logic [3:0] CMD_WR   = 4'b0100;
    localparam logic [3:0] CMD_PRE  = 4'b0010;
    localparam logic [3:0] CMD_REF  = 4'b0001;
    localparam logic [3:0] CMD_MRS  = 4'b0000;

    // Mode Register: WB=1 (single write), CL=2, Sequential, BL=1
    localparam logic [12:0] MODE_REG = 13'b000_1_00_010_0_000;

    // Synchronize slot boundary from clk_aud into clk_sdram (2:1 PLL synchronous)
    logic        slot_launch_aud_q;
    logic [5:0]  slot_idx_aud_q;
    logic [3:0]  op_valid_aud_q;
    logic        any_valid_aud_q;
    logic [1:0]  first_idx_aud_q;
    logic [3:0]  op_we_aud_q;
    logic [25:0] op_addr_aud_q  [0:3];
    logic [15:0] op_wdata_aud_q [0:1];
    logic [1:0]  op_be0_aud_q;
    logic        slot_is_ref_aud_q;
    logic        host_accepted_aud_q;
    logic        host_we_aud_q;
    logic        init_done_aud_q;

    // ROM write protection: block guest writes below AUD_EMU_RAM_WORD_BASE
    logic host_wr_blocked;
    assign host_wr_blocked = host_req.we && !host_allow_rom_wr &&
                             (host_req.word_addr < AUD_EMU_RAM_WORD_BASE);

    // Stage slot request cleanly at slot_sub == 4'd1 on clk_aud (clients present at sub 0..1)
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            slot_launch_aud_q   <= 1'b0;
            slot_idx_aud_q      <= 6'd0;
            op_valid_aud_q      <= 4'd0;
            any_valid_aud_q     <= 1'b0;
            first_idx_aud_q     <= 2'd0;
            op_we_aud_q         <= 4'd0;
            slot_is_ref_aud_q   <= 1'b0;
            host_accepted_aud_q <= 1'b0;
            host_we_aud_q       <= 1'b0;
        end else if (slot_sub == 4'd1) begin
            logic [3:0] nxt_val;
            nxt_val             = 4'd0;
            slot_launch_aud_q   <= ~slot_launch_aud_q;
            slot_idx_aud_q      <= slot_idx;
            op_we_aud_q         <= 4'd0;
            slot_is_ref_aud_q   <= 1'b0;
            host_accepted_aud_q <= 1'b0;
            host_we_aud_q       <= 1'b0;

            if (!init_done_aud_q) begin
                // Hold off slot issue until SDRAM initialization completes
            end else if (slot_idx <= 6'(AUD_SLOT_EMU_VOICE_HI)) begin
                nxt_val = {4{emu_v_valid}};
            end else if (slot_idx <= 6'(AUD_SLOT_EMU_FX_HI)) begin
                nxt_val[0]     = fx_op0_valid;
                op_we_aud_q[0] <= fx_op0_we;
                nxt_val[1]     = fx_op1_valid;
                op_we_aud_q[1] <= fx_op1_we;
            end else if (slot_idx <= 6'(AUD_SLOT_GF1_VOICE_HI)) begin
                nxt_val[0] = gf1_v_valid;
                nxt_val[1] = gf1_v_valid;
            end else if (slot_idx <= 6'(AUD_SLOT_HOST_IO_HI)) begin
                host_accepted_aud_q <= host_req.valid;
                host_we_aud_q       <= host_req.we;
                nxt_val[0]          = host_req.valid && !host_wr_blocked;
                op_we_aud_q[0]      <= host_req.we;
            end else begin
                slot_is_ref_aud_q <= 1'b1;
            end
            op_valid_aud_q  <= nxt_val;
            any_valid_aud_q <= (nxt_val != 4'd0);
            first_idx_aud_q <= nxt_val[0] ? 2'd0 : (nxt_val[1] ? 2'd1 : (nxt_val[2] ? 2'd2 : 2'd3));
        end

        if (slot_sub == 4'd1) begin
            op_be0_aud_q      <= 2'b11;
            op_wdata_aud_q[0] <= 16'd0;
            op_wdata_aud_q[1] <= 16'd0;
            if (slot_idx <= 6'(AUD_SLOT_EMU_VOICE_HI)) begin
                op_addr_aud_q[0] <= emu_v_addr0;
                op_addr_aud_q[1] <= emu_v_addr1;
                op_addr_aud_q[2] <= emu_v_addr2;
                op_addr_aud_q[3] <= emu_v_addr3;
            end else if (slot_idx <= 6'(AUD_SLOT_EMU_FX_HI)) begin
                op_addr_aud_q[0]  <= fx_op0_addr;
                op_wdata_aud_q[0] <= fx_op0_wdata;
                op_addr_aud_q[1]  <= fx_op1_addr;
                op_wdata_aud_q[1] <= fx_op1_wdata;
            end else if (slot_idx <= 6'(AUD_SLOT_GF1_VOICE_HI)) begin
                op_addr_aud_q[0] <= gf1_v_addr0;
                op_addr_aud_q[1] <= gf1_v_addr1;
            end else if (slot_idx <= 6'(AUD_SLOT_HOST_IO_HI)) begin
                op_addr_aud_q[0]  <= host_req.word_addr;
                op_wdata_aud_q[0] <= host_req.wdata;
                op_be0_aud_q      <= host_req.be;
            end
        end
    end

    // clk_sdram FSM: initialization + 4-op unified slot executor + 2x CBR refresh
    typedef enum logic [3:0] {
        ST_INIT_WAIT = 4'd0,
        ST_INIT_PRE  = 4'd1,
        ST_INIT_REF  = 4'd2,
        ST_INIT_MRS  = 4'd3,
        ST_IDLE      = 4'd4,
        ST_ACT       = 4'd5,
        ST_TRCD      = 4'd6,
        ST_RW        = 4'd7,
        ST_TRP       = 4'd8,
        ST_REF1      = 4'd9,
        ST_REF2      = 4'd10,
        ST_REF_PRE   = 4'd11
    } sdr_state_e;

    sdr_state_e  state_q;
    logic [15:0] wait_cnt_q;
    logic [3:0]  ref_cnt_q;
    logic        init_done_q;
    logic        launch_seen_q;

    // Half-cycle negedge clk_sdram staging eliminates clk_aud->clk_sdram hold-delay routing
    // with zero latency penalty (posedge clk_aud t=0 -> negedge t=5.5ns -> posedge t=11.1ns).
    logic        launch_neg_q;
    logic        ref_neg_q;
    logic        any_valid_neg_q;
    logic [1:0]  first_idx_neg_q;
    logic [3:0]  valid_neg_q;
    logic [3:0]  we_neg_q;
    logic [25:0] addr_neg_q  [0:3];
    logic [15:0] wdata_neg_q [0:1];
    logic [1:0]  be0_neg_q;

    always_ff @(negedge clk_sdram) begin
        launch_neg_q    <= slot_launch_aud_q;
        ref_neg_q       <= slot_is_ref_aud_q;
        any_valid_neg_q <= any_valid_aud_q;
        first_idx_neg_q <= first_idx_aud_q;
        valid_neg_q     <= op_valid_aud_q;
        we_neg_q        <= op_we_aud_q;
        be0_neg_q       <= op_be0_aud_q;
        wdata_neg_q[0]  <= op_wdata_aud_q[0];
        wdata_neg_q[1]  <= op_wdata_aud_q[1];
        for (int i = 0; i < 4; i++) begin
            addr_neg_q[i] <= op_addr_aud_q[i];
        end
    end

    // Latched ops in clk_sdram domain
    logic [3:0]  s_op_valid_q;
    logic [3:0]  s_op_we_q;
    logic [25:0] s_op_addr_q  [0:3];
    logic [15:0] s_op_wdata_q [0:1];
    logic [15:0] cur_wdata_q;
    logic [1:0]  s_op_be0_q;
    logic [1:0]  op_idx_q;

    // 4-stage read return pipeline (1 out reg + CL=2 + 1 in reg)
    logic [3:0]  rd_pipe_v_q;
    logic [1:0]  rd_pipe_idx_q [0:3];
    logic [15:0] dq_in_q;
    logic [15:0] rdata_q [0:3];

    // Registered pad outputs (I/O flip-flop packing)
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        cke_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [12:0] a_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [1:0]  ba_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [15:0] dq_o_q;
    (* altera_attribute = "-name FAST_OUTPUT_ENABLE_REGISTER ON" *) logic        dq_oe_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        dqml_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic        dqmh_q;
    (* altera_attribute = "-name FAST_OUTPUT_REGISTER ON" *)        logic [3:0]  cmd_q;

    // Address decomposition: MiSTer XS v2.2+ / XS-D 128 MB SDRAM wires {DQMH, DQML} to SDRAM_A[12:11]
    logic [25:0] cur_addr;
    logic [12:0] cur_row;
    logic [1:0]  cur_ba;
    logic [1:0]  cur_dqm;
    logic [12:0] cur_col_a;
    logic        next_same_row;
    logic [1:0]  next_idx;

    always_comb begin
        cur_addr      = s_op_addr_q[op_idx_q];
        cur_row       = cur_addr[22:10];
        cur_ba        = cur_addr[24:23];
        next_idx      = op_idx_q + 2'd1;
        next_same_row = (op_idx_q != 2'd3) &&
                        s_op_valid_q[next_idx] &&
                        (s_op_we_q[next_idx] == s_op_we_q[op_idx_q]) &&
                        !s_op_we_q[op_idx_q] &&
                        (s_op_addr_q[next_idx][24:10] == cur_addr[24:10]);
        cur_dqm       = (s_op_we_q[op_idx_q] && (op_idx_q == 2'd0)) ? ~s_op_be0_q : 2'b00;
        // Auto-precharge (A10=1) on last op in current open row or any write; A[12:11]=DQM
        cur_col_a     = {cur_dqm, ~next_same_row, cur_addr[9:0]};
    end

    always_ff @(posedge clk_sdram) begin
        dq_in_q <= sdram_dq_i;

        if (rst_sdram) begin
            state_q       <= ST_INIT_WAIT;
            wait_cnt_q    <= 16'(INIT_WAIT_CLKS);
            ref_cnt_q     <= 4'd0;
            init_done_q   <= 1'b0;
            launch_seen_q <= 1'b0;
            s_op_valid_q  <= 4'd0;
            s_op_we_q     <= 4'd0;
            cur_wdata_q   <= 16'd0;
            op_idx_q      <= 2'd0;
            rd_pipe_v_q   <= 4'd0;

            cke_q   <= 1'b0;
            a_q     <= 13'h1800;
            ba_q    <= 2'd0;
            dq_o_q  <= 16'd0;
            dq_oe_q <= 1'b0;
            dqml_q  <= 1'b1;
            dqmh_q  <= 1'b1;
            cmd_q   <= CMD_NOP;
        end else begin
            // Default bus idle
            cke_q   <= 1'b1;
            cmd_q   <= CMD_NOP;
            dq_oe_q <= 1'b0;
            dqml_q  <= 1'b0;
            dqmh_q  <= 1'b0;

            // Advance read capture pipeline
            rd_pipe_v_q      <= {rd_pipe_v_q[2:0], 1'b0};
            rd_pipe_idx_q[3] <= rd_pipe_idx_q[2];
            rd_pipe_idx_q[2] <= rd_pipe_idx_q[1];
            rd_pipe_idx_q[1] <= rd_pipe_idx_q[0];
            rd_pipe_idx_q[0] <= 2'd0;
            if (rd_pipe_v_q[3]) begin
                rdata_q[rd_pipe_idx_q[3]] <= dq_in_q;
            end

            case (state_q)
                ST_INIT_WAIT: begin
                    a_q[12:11] <= 2'b11;
                    dqml_q     <= 1'b1;
                    dqmh_q     <= 1'b1;
                    if (wait_cnt_q == 16'd0) begin
                        cmd_q      <= CMD_PRE;
                        a_q        <= 13'h0400; // A10=1: Precharge All Banks
                        wait_cnt_q <= 16'd4;
                        state_q    <= ST_INIT_PRE;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_INIT_PRE: begin
                    if (wait_cnt_q == 16'd0) begin
                        cmd_q      <= CMD_REF;
                        wait_cnt_q <= 16'd9; // tRFC >= 66 ns
                        ref_cnt_q  <= 4'd7;  // 8 total auto-refreshes
                        state_q    <= ST_INIT_REF;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_INIT_REF: begin
                    if (wait_cnt_q == 16'd0) begin
                        if (ref_cnt_q == 4'd0) begin
                            cmd_q      <= CMD_MRS;
                            ba_q       <= 2'd0;
                            a_q        <= MODE_REG;
                            wait_cnt_q <= 16'd4;
                            state_q    <= ST_INIT_MRS;
                        end else begin
                            cmd_q      <= CMD_REF;
                            wait_cnt_q <= 16'd9;
                            ref_cnt_q  <= ref_cnt_q - 4'd1;
                        end
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_INIT_MRS: begin
                    if (wait_cnt_q == 16'd0) begin
                        init_done_q   <= 1'b1;
                        launch_seen_q <= launch_neg_q;
                        state_q       <= ST_IDLE;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_IDLE: begin
                    if (launch_neg_q != launch_seen_q) begin
                        launch_seen_q   <= launch_neg_q;
                        s_op_valid_q    <= valid_neg_q;
                        s_op_we_q       <= we_neg_q;
                        s_op_wdata_q[0] <= wdata_neg_q[0];
                        s_op_wdata_q[1] <= wdata_neg_q[1];
                        s_op_be0_q      <= be0_neg_q;
                        for (int i = 0; i < 4; i++) begin
                            s_op_addr_q[i] <= addr_neg_q[i];
                        end
                        op_idx_q    <= first_idx_neg_q;
                        cur_wdata_q <= first_idx_neg_q[0] ? wdata_neg_q[1] : wdata_neg_q[0];
                        if (ref_neg_q) begin
                            state_q <= ST_REF_PRE;
                        end else if (any_valid_neg_q) begin
                            state_q <= ST_ACT;
                        end
                    end
                end

                ST_REF_PRE: begin
                    cmd_q      <= CMD_REF;
                    wait_cnt_q <= 16'd9;
                    state_q    <= ST_REF1;
                end

                ST_ACT: begin
                    cmd_q      <= CMD_ACT;
                    ba_q       <= cur_ba;
                    a_q        <= cur_row;
                    wait_cnt_q <= 16'd1; // tRCD = 2 clk_sdram (22.1 ns >= 20 ns)
                    state_q    <= ST_TRCD;
                end

                ST_TRCD: begin
                    a_q[12:11] <= 2'b00;
                    if (wait_cnt_q == 16'd0) begin
                        state_q <= ST_RW;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_RW: begin
                    ba_q <= cur_ba;
                    a_q  <= cur_col_a;
                    if (s_op_we_q[op_idx_q]) begin
                        cmd_q   <= CMD_WR;
                        dq_o_q  <= cur_wdata_q;
                        dq_oe_q <= 1'b1;
                        dqml_q  <= cur_dqm[0];
                        dqmh_q  <= cur_dqm[1];
                        wait_cnt_q <= 16'd4; // tWR (2) + tRP (3)
                        if ((op_idx_q != 2'd3) && s_op_valid_q[next_idx]) begin
                            op_idx_q    <= next_idx;
                            cur_wdata_q <= next_idx[0] ? s_op_wdata_q[1] : s_op_wdata_q[0];
                            state_q     <= ST_TRP;
                        end else begin
                            state_q  <= ST_IDLE;
                        end
                    end else begin
                        cmd_q            <= CMD_RD;
                        rd_pipe_v_q[0]   <= 1'b1;
                        rd_pipe_idx_q[0] <= op_idx_q;
                        if (next_same_row) begin
                            op_idx_q    <= next_idx;
                            cur_wdata_q <= next_idx[0] ? s_op_wdata_q[1] : s_op_wdata_q[0];
                            state_q     <= ST_RW;
                        end else if ((op_idx_q != 2'd3) && s_op_valid_q[next_idx]) begin
                            op_idx_q    <= next_idx;
                            cur_wdata_q <= next_idx[0] ? s_op_wdata_q[1] : s_op_wdata_q[0];
                            wait_cnt_q  <= 16'd3; // tRP after auto-precharge
                            state_q     <= ST_TRP;
                        end else begin
                            state_q    <= ST_IDLE;
                        end
                    end
                end

                ST_TRP: begin
                    if (wait_cnt_q == 16'd0) begin
                        state_q <= ST_ACT;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_REF1: begin
                    if (wait_cnt_q == 16'd0) begin
                        cmd_q      <= CMD_REF;
                        wait_cnt_q <= 16'd9;
                        state_q    <= ST_REF2;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                ST_REF2: begin
                    if (wait_cnt_q == 16'd0) begin
                        state_q <= ST_IDLE;
                    end else begin
                        wait_cnt_q <= wait_cnt_q - 16'd1;
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

    // Half-cycle negedge clk_sdram transfer buffer absorbs clk_sdram->clk_aud tree skew
    // without serpentine hold-delay routing, feeding a shared 64-bit clk_aud response latch.
    logic        init_done_neg_q;
    logic [15:0] rdata_neg_q [0:3];

    always_ff @(negedge clk_sdram) begin
        init_done_neg_q <= init_done_q;
        for (int i = 0; i < 4; i++) begin
            rdata_neg_q[i] <= rdata_q[i];
        end
    end

    logic        emu_v_rvalid_q;
    logic        fx_done_q;
    logic        gf1_v_rvalid_q;
    logic        host_ready_q;
    logic        host_rvalid_q;
    logic [15:0] aud_rdata_q [0:3];

    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            init_done_aud_q <= 1'b0;
            emu_v_rvalid_q  <= 1'b0;
            fx_done_q       <= 1'b0;
            gf1_v_rvalid_q  <= 1'b0;
            host_ready_q    <= 1'b0;
            host_rvalid_q   <= 1'b0;
        end else begin
            init_done_aud_q <= init_done_neg_q;
            emu_v_rvalid_q  <= 1'b0;
            fx_done_q       <= 1'b0;
            gf1_v_rvalid_q  <= 1'b0;
            host_ready_q    <= 1'b0;
            host_rvalid_q   <= 1'b0;

            if (init_done_aud_q && (slot_sub == 4'd14)) begin
                if (slot_idx_aud_q <= 6'(AUD_SLOT_EMU_VOICE_HI)) begin
                    emu_v_rvalid_q <= op_valid_aud_q[0];
                end else if (slot_idx_aud_q <= 6'(AUD_SLOT_EMU_FX_HI)) begin
                    fx_done_q      <= op_valid_aud_q[0] || op_valid_aud_q[1];
                end else if (slot_idx_aud_q <= 6'(AUD_SLOT_GF1_VOICE_HI)) begin
                    gf1_v_rvalid_q <= op_valid_aud_q[0];
                end else if (slot_idx_aud_q <= 6'(AUD_SLOT_HOST_IO_HI)) begin
                    if (host_accepted_aud_q) begin
                        host_ready_q  <= 1'b1;
                        host_rvalid_q <= !host_we_aud_q;
                    end
                end
            end
        end

        if (slot_sub == 4'd14) begin
            for (int i = 0; i < 4; i++) begin
                aud_rdata_q[i] <= rdata_neg_q[i];
            end
        end
    end

    assign init_done    = init_done_aud_q;
    assign emu_v_rvalid = emu_v_rvalid_q;
    assign emu_v_rdata0 = aud_rdata_q[0];
    assign emu_v_rdata1 = aud_rdata_q[1];
    assign emu_v_rdata2 = aud_rdata_q[2];
    assign emu_v_rdata3 = aud_rdata_q[3];
    assign fx_done      = fx_done_q;
    assign fx_rdata0    = aud_rdata_q[0];
    assign fx_rdata1    = aud_rdata_q[1];
    assign gf1_v_rvalid = gf1_v_rvalid_q;
    assign gf1_v_rdata0 = aud_rdata_q[0];
    assign gf1_v_rdata1 = aud_rdata_q[1];
    assign host_rsp     = '{ready: host_ready_q, rvalid: host_rvalid_q, rdata: aud_rdata_q[0]};

    assign sdram_cke    = cke_q;
    assign sdram_a      = a_q;
    assign sdram_ba     = ba_q;
    assign sdram_dq_o   = dq_o_q;
    assign sdram_dq_oe  = dq_oe_q;
    assign sdram_dqml   = dqml_q;
    assign sdram_dqmh   = dqmh_q;
    assign sdram_ncs    = cmd_q[3];
    assign sdram_nras   = cmd_q[2];
    assign sdram_ncas   = cmd_q[1];
    assign sdram_nwe    = cmd_q[0];

endmodule
