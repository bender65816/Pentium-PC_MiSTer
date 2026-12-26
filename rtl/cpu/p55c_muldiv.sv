// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Low-latency Cyclone V Hard-DSP 32x32->64 MUL/IMUL (s1_latch DSP input regs ->
// 1-cycle Sum-of-Two-18x18 DSP multiply -> single 47-bit final add) and
// Radix-4 (2-bit/cycle) zero-skipping 64/32 DIV/IDIV/AAM with setup-cycle abs(divisor).
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Vol. 3).

module p55c_muldiv
    import cpu_p55c_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        flush,
    input  logic        s1_latch,

    input  logic        start,
    input  logic        is_div,
    input  logic        is_signed,
    input  op_sz_e      sz,
    input  logic [31:0] mul_a_s1,
    input  logic [31:0] mul_b_s1,
    input  logic [31:0] op_lo,
    input  logic [31:0] op_hi,
    input  logic [31:0] op_b,

    output logic        busy,
    output logic        done,
    output logic        div_err,
    output logic [31:0] res_lo,
    output logic [31:0] res_hi,
    output logic        mul_cf_of
);

    // -------------------------------------------------------------------------
    // Hard-DSP Multiplier:
    //   EX1 (s1_latch): latch ma_lo_q, ma_hi_q, mb_lo_q, mb_hi_q (DSP input regs)
    //   EX2 (start):    latch p0_q, p12_q (DSP sum-of-2), p3_q (DSP output regs)
    //   EX3 (done):     single 47-bit carry chain + overflow detect
    // -------------------------------------------------------------------------
    logic               mul_s1_val_q, mul_s2_val_q, mul_ovf_q;
    logic [31:0]        mul_res_lo_q, mul_res_hi_q;
    op_sz_e             mul_s0_sz_q,  mul_s1_sz_q;
    logic               mul_s0_sgn_q, mul_s1_sgn_q;
    logic signed [17:0] ma_lo_q, ma_hi_q, mb_lo_q, mb_hi_q;
    logic signed [35:0] p0_q, p3_q;
    logic signed [36:0] p12_q;

    logic [32:0] a33_c, b33_c;
    always_comb begin
        case (sz)
            OSZ_8: begin
                a33_c = is_signed ? {{25{mul_a_s1[7]}}, mul_a_s1[7:0]} : {25'd0, mul_a_s1[7:0]};
                b33_c = is_signed ? {{25{mul_b_s1[7]}}, mul_b_s1[7:0]} : {25'd0, mul_b_s1[7:0]};
            end
            OSZ_16: begin
                a33_c = is_signed ? {{17{mul_a_s1[15]}}, mul_a_s1[15:0]} : {17'd0, mul_a_s1[15:0]};
                b33_c = is_signed ? {{17{mul_b_s1[15]}}, mul_b_s1[15:0]} : {17'd0, mul_b_s1[15:0]};
            end
            default: begin
                a33_c = is_signed ? {mul_a_s1[31], mul_a_s1} : {1'b0, mul_a_s1};
                b33_c = is_signed ? {mul_b_s1[31], mul_b_s1} : {1'b0, mul_b_s1};
            end
        endcase
    end

    wire [46:0] mul_hi47_c   = {p3_q[29:0], p0_q[33:17]} + {{10{p12_q[36]}}, p12_q};
    wire [63:0] mul_prod64_c = {mul_hi47_c, p0_q[16:0]};
    logic       mul_ovf_c;

    always_comb begin
        case (mul_s1_sz_q)
            OSZ_8:   mul_ovf_c = mul_s1_sgn_q ? (mul_prod64_c[15:8]  != {8{mul_prod64_c[7]}})   : (mul_prod64_c[15:8]  != 8'd0);
            OSZ_16:  mul_ovf_c = mul_s1_sgn_q ? (mul_prod64_c[31:16] != {16{mul_prod64_c[15]}}) : (mul_prod64_c[31:16] != 16'd0);
            default: mul_ovf_c = mul_s1_sgn_q ? (mul_prod64_c[63:32] != {32{mul_prod64_c[31]}}) : (mul_prod64_c[63:32] != 32'd0);
        endcase
    end

    // -------------------------------------------------------------------------
    // Radix-4 (2-bit/cycle) Restoring 64/32 Divider with OSZ_32 Zero-Skipping
    // and setup-cycle abs(divisor) (breaks 10-level DIV_PREP critical path).
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        DIV_IDLE = 3'd0,
        DIV_PREP = 3'd1,
        DIV_RUN  = 3'd2,
        DIV_ADJ  = 3'd3,
        DIV_FIN  = 3'd4
    } div_st_e;

    div_st_e     div_st_q;
    op_sz_e      div_sz_q;
    logic        div_sgn_q;
    logic        div_d_neg_q;
    logic        div_d_zero_q;
    logic        div_q_neg_q;
    logic        div_r_neg_q;
    logic        div_chk_ovf_q;
    logic [4:0]  div_iter_q;
    logic [31:0] div_rem_q;
    logic [31:0] div_quot_q;
    logic [31:0] div_d1_q;
    logic [33:0] div_d3_q;
    logic        div_ovf_q;
    logic        div_out_err_q;

    // Pre-compute abs(op_b) in DIV_IDLE from registered ex_s1_bm_q (zero-check directly on op_b).
    logic        idle_d_neg_c, idle_d_zero_c;
    logic [31:0] idle_d_abs_c;
    always_comb begin
        logic [31:0] d_sext, d_abs_raw;
        case (sz)
            OSZ_8: begin
                idle_d_neg_c  = is_signed && op_b[7];
                idle_d_zero_c = (op_b[7:0] == 8'd0);
                d_sext        = {{24{idle_d_neg_c}}, op_b[7:0]};
            end
            OSZ_16: begin
                idle_d_neg_c  = is_signed && op_b[15];
                idle_d_zero_c = (op_b[15:0] == 16'd0);
                d_sext        = {{16{idle_d_neg_c}}, op_b[15:0]};
            end
            default: begin
                idle_d_neg_c  = is_signed && op_b[31];
                idle_d_zero_c = (op_b == 32'd0);
                d_sext        = op_b;
            end
        endcase
        d_abs_raw = idle_d_neg_c ? -d_sext : d_sext;
        case (sz)
            OSZ_8:   idle_d_abs_c = {24'd0, d_abs_raw[7:0]};
            OSZ_16:  idle_d_abs_c = {16'd0, d_abs_raw[15:0]};
            default: idle_d_abs_c = d_abs_raw;
        endcase
    end

    // Radix-4 step: compare 34-bit {rem, quot[31:30]} against 1*d, 2*d, 3*d in parallel.
    wire [33:0] r_sh2_c  = {div_rem_q, div_quot_q[31:30]};
    wire [34:0] sub1_c   = {1'b0, r_sh2_c} - {3'b000, div_d1_q};
    wire [34:0] sub2_c   = {1'b0, r_sh2_c} - {2'b00,  div_d1_q, 1'b0};
    wire [34:0] sub3_c   = {1'b0, r_sh2_c} - {1'b0,   div_d3_q};
    wire [32:0] ovf_sub_c = {1'b0, div_rem_q} - {1'b0, div_d1_q};

    logic [1:0]  q2_c;
    logic [31:0] r2_c;
    always_comb begin
        if (!sub3_c[34])      begin q2_c = 2'b11; r2_c = sub3_c[31:0]; end
        else if (!sub2_c[34]) begin q2_c = 2'b10; r2_c = sub2_c[31:0]; end
        else if (!sub1_c[34]) begin q2_c = 2'b01; r2_c = sub1_c[31:0]; end
        else                  begin q2_c = 2'b00; r2_c = r_sh2_c[31:0]; end
    end

    assign busy      = mul_s1_val_q || (DOS_ULTIMATE && mul_s2_val_q) || (div_st_q != DIV_IDLE);
    assign done      = (DOS_ULTIMATE ? mul_s2_val_q : mul_s1_val_q) || (div_st_q == DIV_FIN);
    assign div_err   = (div_st_q == DIV_FIN) ? div_out_err_q : 1'b0;
    assign mul_cf_of = DOS_ULTIMATE ? mul_ovf_q : mul_ovf_c;

    logic [31:0] mul_lo_comb, mul_hi_comb;
    always_comb begin
        case (mul_s1_sz_q)
            OSZ_8:   begin mul_lo_comb = {16'd0, mul_prod64_c[15:0]}; mul_hi_comb = 32'd0;                        end
            OSZ_16:  begin mul_lo_comb = {16'd0, mul_prod64_c[15:0]}; mul_hi_comb = {16'd0, mul_prod64_c[31:16]}; end
            default: begin mul_lo_comb = mul_prod64_c[31:0];          mul_hi_comb = mul_prod64_c[63:32];          end
        endcase

        if (DOS_ULTIMATE ? mul_s2_val_q : mul_s1_val_q) begin
            res_lo = DOS_ULTIMATE ? mul_res_lo_q : mul_lo_comb;
            res_hi = DOS_ULTIMATE ? mul_res_hi_q : mul_hi_comb;
        end else begin
            res_lo = div_quot_q;
            res_hi = div_rem_q;
        end
    end

    // Reset-free DSP input and output registers for hard Cyclone V DSP block packing.
    wire signed [36:0] prod_hl_c = ma_hi_q * mb_lo_q;
    wire signed [36:0] prod_lh_c = ma_lo_q * mb_hi_q;

    always_ff @(posedge clk_cpu) begin
        if (s1_latch) begin
            mul_s0_sz_q  <= sz;
            mul_s0_sgn_q <= is_signed;
            ma_lo_q      <= {1'b0, a33_c[16:0]};
            ma_hi_q      <= {{2{a33_c[32]}}, a33_c[32:17]};
            mb_lo_q      <= {1'b0, b33_c[16:0]};
            mb_hi_q      <= {{2{b33_c[32]}}, b33_c[32:17]};
        end

        if (start && !is_div) begin
            mul_s1_sz_q  <= mul_s0_sz_q;
            mul_s1_sgn_q <= mul_s0_sgn_q;
            p0_q         <= ma_lo_q * mb_lo_q;
            p12_q        <= prod_hl_c + prod_lh_c;
            p3_q         <= ma_hi_q * mb_hi_q;
        end
        if (DOS_ULTIMATE && mul_s1_val_q) begin
            mul_res_lo_q <= mul_lo_comb;
            mul_res_hi_q <= mul_hi_comb;
            mul_ovf_q    <= mul_ovf_c;
        end
    end

    // Control state (only 5 FFs gated by rst || flush under DOS_ULTIMATE=1).
    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            mul_s1_val_q <= 1'b0;
            mul_s2_val_q <= 1'b0;
            div_st_q     <= DIV_IDLE;
        end else begin
            mul_s1_val_q <= start && !is_div;
            mul_s2_val_q <= DOS_ULTIMATE && mul_s1_val_q;

            case (div_st_q)
                DIV_IDLE: begin
                    if (start && is_div) div_st_q <= DIV_PREP;
                end
                DIV_PREP: begin
                    div_st_q <= div_d_zero_q ? DIV_ADJ : DIV_RUN;
                end
                DIV_RUN: begin
                    if (div_chk_ovf_q && !ovf_sub_c[32]) div_st_q <= DIV_ADJ;
                    else if (div_iter_q == 5'd1)         div_st_q <= DIV_ADJ;
                end
                DIV_ADJ:  div_st_q <= DIV_FIN;
                DIV_FIN:  div_st_q <= DIV_IDLE;
                default:  div_st_q <= DIV_IDLE;
            endcase
        end
    end

    // Datapath registers (decoupled from pipe_flush Clock Enable fanout under DOS_ULTIMATE=1).
    always_ff @(posedge clk_cpu) begin
        if (!DOS_ULTIMATE && (rst || flush)) begin
            // Hold datapath unchanged on flush in legacy mode to preserve exact netlist structure.
        end else begin
            case (div_st_q)
                DIV_IDLE: begin
                    if (start && is_div) begin
                        div_sz_q     <= sz;
                        div_sgn_q    <= is_signed;
                        div_quot_q   <= op_lo;
                        div_rem_q    <= op_hi;
                        div_d1_q     <= idle_d_abs_c;
                        div_d_neg_q  <= idle_d_neg_c;
                        div_d_zero_q <= DOS_ULTIMATE ? idle_d_zero_c : (idle_d_abs_c == 32'd0);
                    end
                end

                DIV_PREP: begin
                    logic [63:0] dvd_sext, dvd_abs;
                    logic [31:0] hi_half;
                    logic        dvd_neg;

                    case (div_sz_q)
                        OSZ_8: begin
                            dvd_neg  = div_sgn_q && div_quot_q[15];
                            dvd_sext = {{48{dvd_neg}}, div_quot_q[15:0]};
                        end
                        OSZ_16: begin
                            dvd_neg  = div_sgn_q && div_rem_q[15];
                            dvd_sext = {{32{dvd_neg}}, div_rem_q[15:0], div_quot_q[15:0]};
                        end
                        default: begin
                            dvd_neg  = div_sgn_q && div_rem_q[31];
                            dvd_sext = {div_rem_q, div_quot_q};
                        end
                    endcase

                    dvd_abs = dvd_neg ? -dvd_sext : dvd_sext;

                    case (div_sz_q)
                        OSZ_8: begin
                            hi_half       = {24'd0, dvd_abs[15:8]};
                            div_quot_q    <= {dvd_abs[7:0], 24'd0};
                            div_iter_q    <= 5'd4;
                            div_chk_ovf_q <= 1'b1;
                        end
                        OSZ_16: begin
                            hi_half       = {16'd0, dvd_abs[31:16]};
                            div_quot_q    <= {dvd_abs[15:0], 16'd0};
                            div_iter_q    <= 5'd8;
                            div_chk_ovf_q <= 1'b1;
                        end
                        default: begin
                            hi_half = dvd_abs[63:32];
                            if (hi_half == 32'd0) begin
                                div_chk_ovf_q <= 1'b0;
                                if (dvd_abs[31:8] == 24'd0) begin
                                    div_quot_q <= {dvd_abs[7:0], 24'd0};
                                    div_iter_q <= 5'd4;
                                end else if (dvd_abs[31:16] == 16'd0) begin
                                    div_quot_q <= {dvd_abs[15:0], 16'd0};
                                    div_iter_q <= 5'd8;
                                end else if (dvd_abs[31:24] == 8'd0) begin
                                    div_quot_q <= {dvd_abs[23:0], 8'd0};
                                    div_iter_q <= 5'd12;
                                end else begin
                                    div_quot_q <= dvd_abs[31:0];
                                    div_iter_q <= 5'd16;
                                end
                            end else begin
                                div_chk_ovf_q <= 1'b1;
                                div_quot_q    <= dvd_abs[31:0];
                                div_iter_q    <= 5'd16;
                            end
                        end
                    endcase

                    div_rem_q   <= hi_half;
                    div_d3_q    <= {2'b00, div_d1_q} + {1'b0, div_d1_q, 1'b0};
                    div_ovf_q   <= div_d_zero_q;
                    div_q_neg_q <= dvd_neg ^ div_d_neg_q;
                    div_r_neg_q <= dvd_neg;
                end

                DIV_RUN: begin
                    div_chk_ovf_q <= 1'b0;
                    if (div_chk_ovf_q && !ovf_sub_c[32]) begin
                        div_ovf_q <= 1'b1;
                    end else begin
                        div_rem_q  <= r2_c;
                        div_quot_q <= {div_quot_q[29:0], q2_c};
                        if (div_iter_q != 5'd1) div_iter_q <= div_iter_q - 5'd1;
                    end
                end

                DIV_ADJ: begin
                    logic [31:0] fq, fr;
                    logic [30:0] q_lo_mask;
                    logic        ferr, q_msb, q_lo_nz;
                    q_msb     = (div_sz_q == OSZ_8)  ? div_quot_q[7]  :
                                (div_sz_q == OSZ_16) ? div_quot_q[15] : div_quot_q[31];
                    q_lo_mask = {(div_sz_q == OSZ_32) ? div_quot_q[30:15] : 16'd0,
                                 (div_sz_q != OSZ_8)  ? div_quot_q[14:7]  : 8'd0,
                                 div_quot_q[6:0]};
                    q_lo_nz   = (q_lo_mask != 31'd0);
                    fq        = div_quot_q;
                    fr        = div_rem_q;
                    ferr      = div_ovf_q;
                    if (!div_ovf_q && div_sgn_q) begin
                        if (q_msb && (!div_q_neg_q || q_lo_nz)) ferr = 1'b1;
                        if (div_q_neg_q) fq = -div_quot_q;
                        if (div_r_neg_q) fr = -div_rem_q;
                    end
                    div_out_err_q <= ferr;
                    case (div_sz_q)
                        OSZ_8:   begin div_quot_q <= {16'd0, fr[7:0], fq[7:0]}; div_rem_q <= 32'd0; end
                        OSZ_16:  begin div_quot_q <= {16'd0, fq[15:0]};         div_rem_q <= {16'd0, fr[15:0]}; end
                        default: begin div_quot_q <= fq;                        div_rem_q <= fr; end
                    endcase
                end

                default: ;
            endcase
        end
    end

endmodule
