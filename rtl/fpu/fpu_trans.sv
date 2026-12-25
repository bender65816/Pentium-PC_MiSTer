// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Compact M10K-microcoded transcendental, partial-remainder, and packed-BCD engine:
//   FSIN, FCOS, FSINCOS, FPTAN, FPATAN, F2XM1, FYL2X, FYL2XP1 (< 1.5 ulp),
//   FPREM, FPREM1, FBLD, FBSTP.
// Directly shares top-level m_op_a_q / m_op_b_q / classifier / 79b comparator
// (zero duplicate 80-bit operand registers or top-vs-trans muxes), writes TwoProd
// hi/lo directly to M10K scratchpad, and uses 1-adder nibble-serial FBSTP.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_trans
    import fpu_00_pkg::*;
(
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  logic [3:0]   req_op,
    input  logic [79:0]  opa,
    input  logic [79:0]  opb,
    input  logic [1:0]   rc,

    input  fp_class_e    in_cls_a,
    input  fp_class_e    in_cls_b,
    input  logic         in_any_nan,
    input  logic         in_nan_ie,
    input  logic         in_b_gt_a,
    input  logic         in_a_is_one_mag,
    output logic         is_bin_op,

    output logic         t_opa_nan,
    output logic         t_opa_hdr_we,
    output logic         t_opa_sig_we,
    output logic         t_opb_hdr_we,
    output logic         t_opb_sig_we,
    output logic [79:0]  t_wdata,

    output logic         busy,
    output logic         done_valid,
    output logic         has_res1,
    output logic         no_write,
    output logic         cc_we,
    output logic [3:0]   cc_val,
    output fp_exc_t      exc_out,

    output logic [7:0]   rom_addr,
    input  logic [79:0]  rom_data,

    output logic         add_req,
    output logic         add_sub,
    output logic         mul_req,
    output logic         mul_raw,
    output logic         want_tplo,
    output logic         div_req,
    input  logic         add_done,
    input  logic         raw_mul_done,
    input  logic         mul_hi_done,
    input  logic         tp_lo_done,
    input  logic         div_done,
    input  logic [79:0]  rnd_fp80,
    input  logic [14:0]  mul_lo_exp,
    input  logic [127:0] mul_raw_res
);

    localparam logic [3:0] TOP_FSIN    = 4'd0;
    localparam logic [3:0] TOP_FCOS    = 4'd1;
    localparam logic [3:0] TOP_FSINCOS = 4'd2;
    localparam logic [3:0] TOP_FPTAN   = 4'd3;
    localparam logic [3:0] TOP_FPATAN  = 4'd4;
    localparam logic [3:0] TOP_F2XM1   = 4'd5;
    localparam logic [3:0] TOP_FYL2X   = 4'd6;
    localparam logic [3:0] TOP_FYL2XP1 = 4'd7;
    localparam logic [3:0] TOP_FPREM   = 4'd8;
    localparam logic [3:0] TOP_FPREM1  = 4'd9;
    localparam logic [3:0] TOP_FBLD    = 4'd10;
    localparam logic [3:0] TOP_FBSTP   = 4'd11;

    localparam logic [3:0] U_ADD   = 4'd0;
    localparam logic [3:0] U_SUB   = 4'd1;
    localparam logic [3:0] U_MUL   = 4'd2;
    localparam logic [3:0] U_DIV   = 4'd3;
    localparam logic [3:0] U_LDROM = 4'd4;
    localparam logic [3:0] U_HORN  = 4'd5;
    localparam logic [3:0] U_MOV   = 4'd6;
    localparam logic [3:0] U_JMP   = 4'd7;
    localparam logic [3:0] U_SPEC  = 4'd8;
    localparam logic [3:0] U_DONE  = 4'd9;

    localparam logic [3:0] RA    = 4'd0;
    localparam logic [3:0] RB    = 4'd1;
    localparam logic [3:0] RR    = 4'd2;
    localparam logic [3:0] RZ    = 4'd3;
    localparam logic [3:0] RACC  = 4'd4;
    localparam logic [3:0] RT1   = 4'd5;
    localparam logic [3:0] RT2   = 4'd6;
    localparam logic [3:0] RSIN  = 4'd7;
    localparam logic [3:0] RCOS  = 4'd8;
    localparam logic [3:0] RERR  = 4'd9;
    localparam logic [3:0] RULO  = 4'd10;
    localparam logic [3:0] RTMP  = 4'd12;
    localparam logic [3:0] RZERO = 4'd13;
    localparam logic [3:0] RONE  = 4'd14;
    localparam logic [3:0] RTWO  = 4'd15;

    localparam logic [7:0] ROM_ATANT_BASE = 8'd26;
    localparam logic [7:0] ROM_PI2        = 8'd49;
    localparam logic [7:0] ROM_PI4        = 8'd51;
    localparam logic [7:0] ROM_PI         = 8'd52;
    localparam logic [7:0] ROM_INV_PI2_W2 = 8'd56;
    localparam logic [7:0] ROM_INV_PI2_W1 = 8'd57;
    localparam logic [7:0] ROM_INV_PI2_W0 = 8'd58;
    localparam logic [7:0] ROM_LOG2_17    = 8'd61;
    localparam logic [7:0] ROM_POW2M1     = 8'd64;
    localparam logic [7:0] ROM_LOG2T      = 8'd97;
    localparam logic [7:0] ROM_LOG2_HBASE = 8'd114;
    localparam logic [7:0] ROM_ZERO       = 8'd128;
    localparam logic [7:0] ROM_ONE        = 8'd129;
    localparam logic [7:0] ROM_HALF       = 8'd130;
    localparam logic [7:0] ROM_INF        = 8'd131;
    localparam logic [7:0] ROM_QNAN       = 8'd132;
    localparam logic [7:0] ROM_3PI4       = 8'd133;

    localparam logic [63:0] PI4_SIG = 64'hC90FDAA22168C235;

    logic [7:0]  pc_q;
    logic [23:0] uinst;

    fpu_trans_ucode u_ucode (
        .clk_cpu (clk_cpu),
        .pc      (pc_q),
        .inst    (uinst)
    );

    (* ramstyle = "M10K" *) logic [79:0] sp_ram [0:15];
    logic        sp_we, sp_wclear_sgn, sp_use_mullo;
    logic [3:0]  sp_waddr, sp_raddr_q;
    logic [1:0]  sp_wsel;
    logic [79:0] sp_wdata_raw, sp_wdata, sp_rq, sp_rdata;

    initial begin
        for (int i = 0; i < 13; i = i + 1) sp_ram[i] = 80'd0;
        sp_ram[RZERO] = FP80_POS_ZERO;
        sp_ram[RONE]  = FP80_POS_ONE;
        sp_ram[RTWO]  = 80'h4000_8000000000000000;
    end

    always_comb begin
        logic use_lo;
        use_lo = sp_use_mullo && opb[63];
        case (sp_wsel)
            2'd0:    sp_wdata_raw = opa;
            2'd1:    sp_wdata_raw = opb;
            2'd2:    sp_wdata_raw = rnd_fp80;
            default: sp_wdata_raw = use_lo ? {opb[79], mul_lo_exp, opb[63:0]} : FP80_POS_ZERO;
        endcase
        sp_wdata = {sp_wclear_sgn ? 1'b0 : sp_wdata_raw[79], sp_wdata_raw[78:0]};
    end

    always_ff @(posedge clk_cpu) begin
        if (sp_we) sp_ram[sp_waddr] <= sp_wdata;
        sp_rq <= sp_ram[sp_raddr_q];
    end

    assign sp_rdata = sp_rq;

    typedef enum logic [5:0] {
        S_IDLE      = 6'd0,
        S_PREP      = 6'd1,
        S_DISPATCH  = 6'd2,
        S_DONE_ROM  = 6'd3,
        S_INIT_W1   = 6'd4,
        S_INIT_W2   = 6'd5,
        S_INIT_W3   = 6'd6,
        S_FETCH     = 6'd7,
        S_RD_A      = 6'd8,
        S_RD_B      = 6'd9,
        S_EXEC      = 6'd10,
        S_WAIT_OP   = 6'd11,
        S_WR_LO     = 6'd12,
        S_HORN_LD    = 6'd13,
        S_HORN_MUL   = 6'd14,
        S_HORN_MUL_W = 6'd15,
        S_HORN_ADD   = 6'd16,
        S_HORN_ADD_W = 6'd17,
        S_TRED_LD    = 6'd18,
        S_TRED_MUL   = 6'd19,
        S_TRED_ADD   = 6'd20,
        S_TRED_SHL   = 6'd21,
        S_TRED_NEG   = 6'd22,
        S_TRED_NORM  = 6'd23,
        S_TRED_W1    = 6'd24,
        S_TRED_NLO   = 6'd25,
        S_SPEC_RD    = 6'd26,
        S_SPEC_ACT   = 6'd27,
        S_SPEC_NORM  = 6'd28,
        S_TAN_OR     = 6'd29,
        S_PREM_NORM  = 6'd30,
        S_PREM_LOOP  = 6'd31,
        S_PREM1_CHK  = 6'd32,
        S_PREM_PACK  = 6'd33,
        S_BCD_LOOP   = 6'd34
    } tstate_e;

    tstate_e st_q;
    logic done_q;

    logic [3:0]         op_q;
    logic [23:0]        ir_q;
    logic [7:0]         rom_addr_q, dyn_rom_q, horn_idx_q, horn_stop_q;
    logic               sub_wait_q, carry_q, rom_to_b_q, cnt_last_q, b_ge_1e18_q, a_lt_pi4_q;
    fp_class_e          ca_q, cb_q;
    logic               any_nan_q, nan_ie_q, b_gt_a_q, a_one_q;
    logic [1:0]         quad_q, sub_step_q;
    logic               sign_x_q, sign_y_q, swap_q, flag_q;
    logic [6:0]         cnt_q;
    logic signed [17:0] exp_q, prem_eb_q;

    // 512x15 M10K special-case dispatch ROM (1 M10K; replaces 150-line S_DISPATCH tree)
    (* romstyle = "M10K" *) logic [14:0] disp_rom [0:511];
    logic [14:0] disp_q;
    wire [1:0]   disp_ca_enc = (ca_q == CLS_ZERO) ? 2'd1 :
                               (ca_q == CLS_INF)  ? 2'd2 :
                               a_one_q            ? 2'd3 : 2'd0;
    wire [1:0]   disp_cb_enc = (cb_q == CLS_ZERO) ? 2'd1 :
                               (cb_q == CLS_INF)  ? 2'd2 : 2'd0;

    localparam logic [3:0]
        RC_ZERO = 4'd0, RC_ONE  = 4'd1, RC_HALF = 4'd2, RC_INF  = 4'd3,
        RC_QNAN = 4'd4, RC_PI4  = 4'd5, RC_3PI4 = 4'd6, RC_PI   = 4'd7,
        RC_PI2  = 4'd8;

    initial begin
        for (int idx = 0; idx < 512; idx = idx + 1) begin
            logic [3:0] op_i;
            logic [1:0] ca_i, cb_i, act_i;
            logic       sa_i, ie_i, ze_i, pe_i, dea_i, deb_i, r2b_i;
            logic [3:0] rcd_i;
            logic [2:0] sm_i;
            op_i  = idx[8:5];
            ca_i  = idx[4:3];
            cb_i  = idx[2:1];
            sa_i  = idx[0];
            act_i = 2'd0; rcd_i = RC_ZERO; sm_i = 3'd0;
            ie_i  = 1'b0; ze_i  = 1'b0; pe_i = 1'b0;
            dea_i = 1'b0; deb_i = 1'b0; r2b_i = 1'b0;
            case (op_i)
                TOP_FSIN, TOP_FCOS, TOP_FSINCOS, TOP_FPTAN: begin
                    if (ca_i == 2'd2) begin
                        act_i = 2'd1; rcd_i = RC_QNAN; ie_i = 1'b1;
                    end else if (ca_i == 2'd1) begin
                        if (op_i == TOP_FCOS) begin
                            act_i = 2'd1; rcd_i = RC_ONE;
                        end else if (op_i >= TOP_FSINCOS) begin
                            act_i = 2'd1; rcd_i = RC_ONE; r2b_i = 1'b1;
                        end else begin
                            act_i = 2'd2;
                        end
                    end
                end
                TOP_FPATAN: begin
                    if ((cb_i == 2'd1) || (ca_i == 2'd2)) begin
                        act_i = 2'd1; sm_i = 3'd1; dea_i = 1'b1; deb_i = 1'b1;
                        if ((ca_i == 2'd2) && (cb_i == 2'd2)) begin
                            rcd_i = sa_i ? RC_3PI4 : RC_PI4; pe_i = 1'b1;
                        end else begin
                            rcd_i = sa_i ? RC_PI : RC_ZERO; pe_i = sa_i;
                        end
                    end else if ((ca_i == 2'd1) || (cb_i == 2'd2)) begin
                        act_i = 2'd1; rcd_i = RC_PI2; sm_i = 3'd1; pe_i = 1'b1; dea_i = 1'b1; deb_i = 1'b1;
                    end
                end
                TOP_F2XM1: begin
                    if ((ca_i == 2'd1) || (!sa_i && (ca_i == 2'd3))) begin
                        act_i = 2'd2;
                    end else if (ca_i == 2'd2) begin
                        act_i = 2'd1; rcd_i = sa_i ? RC_ONE : RC_INF; sm_i = sa_i ? 3'd3 : 3'd0;
                    end else if (sa_i && (ca_i == 2'd3)) begin
                        act_i = 2'd1; rcd_i = RC_HALF; sm_i = 3'd3;
                    end
                end
                TOP_FYL2X: begin
                    if (ca_i == 2'd1) begin
                        act_i = 2'd1;
                        if (cb_i == 2'd1) begin rcd_i = RC_QNAN; ie_i = 1'b1; end
                        else              begin rcd_i = RC_INF; sm_i = 3'd2; ze_i = 1'b1; deb_i = 1'b1; end
                    end else if (sa_i) begin
                        act_i = 2'd1; rcd_i = RC_QNAN; ie_i = 1'b1; dea_i = 1'b1; deb_i = 1'b1;
                    end else if (ca_i == 2'd2) begin
                        act_i = 2'd1;
                        if (cb_i == 2'd1) begin rcd_i = RC_QNAN; ie_i = 1'b1; end
                        else              begin rcd_i = RC_INF; sm_i = 3'd1; deb_i = 1'b1; end
                    end else if (ca_i == 2'd3) begin
                        act_i = 2'd1;
                        if (cb_i == 2'd2) begin rcd_i = RC_QNAN; ie_i = 1'b1; end
                        else              begin rcd_i = RC_ZERO; sm_i = 3'd5; deb_i = 1'b1; end
                    end else if ((cb_i == 2'd1) || (cb_i == 2'd2)) begin
                        act_i = 2'd1; rcd_i = (cb_i == 2'd2) ? RC_INF : RC_ZERO; sm_i = 3'd6; dea_i = 1'b1;
                    end
                end
                TOP_FYL2XP1: begin
                    if (ca_i == 2'd1) begin
                        act_i = 2'd1;
                        if (cb_i == 2'd2) begin rcd_i = RC_QNAN; ie_i = 1'b1; end
                        else              begin rcd_i = RC_ZERO; sm_i = 3'd4; deb_i = 1'b1; end
                    end else if ((cb_i == 2'd1) || (cb_i == 2'd2)) begin
                        act_i = 2'd1; rcd_i = (cb_i == 2'd2) ? RC_INF : RC_ZERO; sm_i = 3'd4; dea_i = 1'b1;
                    end
                end
                TOP_FPREM, TOP_FPREM1: begin
                    if ((ca_i == 2'd2) || (cb_i == 2'd1)) begin
                        act_i = 2'd1; rcd_i = RC_QNAN; ie_i = 1'b1;
                    end else if ((ca_i == 2'd1) || (cb_i == 2'd2)) begin
                        act_i = 2'd2; dea_i = 1'b1; deb_i = 1'b1;
                    end
                end
                default: ;
            endcase
            disp_rom[idx] = {act_i, rcd_i, sm_i, ie_i, ze_i, pe_i, dea_i, deb_i, r2b_i};
        end
    end

    always_ff @(posedge clk_cpu) disp_q <= disp_rom[{op_q, disp_ca_enc, disp_cb_enc, opa[79]}];

    wire [1:0] disp_act = disp_q[14:13];
    wire [3:0] disp_rcd = disp_q[12:9];
    wire [2:0] disp_sm  = disp_q[8:6];
    wire       disp_ie  = disp_q[5];
    wire       disp_ze  = disp_q[4];
    wire       disp_pe  = disp_q[3];
    wire       disp_dea = disp_q[2];
    wire       disp_deb = disp_q[1];
    wire       disp_r2b = disp_q[0];

    logic [7:0] disp_rom_addr;
    logic       disp_sgn_val;
    always_comb begin
        case (disp_rcd)
            RC_ONE:  disp_rom_addr = ROM_ONE;
            RC_HALF: disp_rom_addr = ROM_HALF;
            RC_INF:  disp_rom_addr = ROM_INF;
            RC_QNAN: disp_rom_addr = ROM_QNAN;
            RC_PI4:  disp_rom_addr = ROM_PI4;
            RC_3PI4: disp_rom_addr = ROM_3PI4;
            RC_PI:   disp_rom_addr = ROM_PI;
            RC_PI2:  disp_rom_addr = ROM_PI2;
            default: disp_rom_addr = ROM_ZERO;
        endcase
        case (disp_sm)
            3'd1:    disp_sgn_val = opb[79];
            3'd2:    disp_sgn_val = ~opb[79];
            3'd3:    disp_sgn_val = 1'b1;
            3'd4:    disp_sgn_val = opa[79] ^ opb[79];
            3'd5:    disp_sgn_val = opb[79] ^ (rc == RC_RD);
            3'd6:    disp_sgn_val = opb[79] ^ (opa[78:64] < 15'h3FFF);
            default: disp_sgn_val = 1'b0;
        endcase
    end

    logic [71:0]        sh_q;
    logic [63:0]        div_q;
    logic [2:0]         prem_q3_q;
    logic               prem_c2_q, sgn_q;

    logic               has_res1_q, no_write_q, cc_we_q;
    logic [3:0]         cc_val_q;
    fp_exc_t            exc_q;
    logic               add_req_q, add_sub_q, mul_req_q, mul_raw_q, div_req_q;

    wire [3:0] u_op  = ir_q[23:20];
    wire [3:0] u_dst = ir_q[19:16];
    wire [3:0] u_sa  = ir_q[15:12];
    wire [3:0] u_sb  = ir_q[11:8];
    wire [7:0] u_arg = ir_q[7:0];

    assign is_bin_op  = (op_q == TOP_FPATAN) || (op_q == TOP_FYL2X) || (op_q == TOP_FYL2XP1) ||
                        (op_q == TOP_FPREM)  || (op_q == TOP_FPREM1);
    assign busy       = (st_q != S_IDLE) || done_q;
    assign done_valid = done_q;
    assign has_res1   = has_res1_q;
    assign no_write   = no_write_q;
    assign cc_we      = cc_we_q;
    assign cc_val     = cc_val_q;
    assign exc_out    = exc_q;
    assign rom_addr   = rom_addr_q;

    assign add_req    = add_req_q;
    assign add_sub    = add_sub_q;
    assign mul_req    = mul_req_q;
    assign mul_raw    = mul_raw_q;
    assign want_tplo  = (st_q == S_WAIT_OP) && (u_op == U_MUL) && u_arg[7];
    assign div_req    = div_req_q;

    // Factored 65-bit shared ALU + shared zero-detect & 18-bit exponent ALU
    logic [1:0]  alu_asel, alu_bsel, alu_div_sh;
    logic        alu_b_mul_hi, alu_b_msb, alu_b_nib_en, alu_b_prep_en, alu_sub, alu_cin;
    logic [64:0] alu_div_a;
    logic [64:0] alu_a;
    logic [64:0] alu_b_xor;
    logic [65:0] alu_res;

    wire sh_lo64_z   = (sh_q[63:0] == 64'd0);
    wire sh_lo65_z   = sh_lo64_z && !sh_q[64];
    // Parallel direct-register inequality (mathematically identical to alu_res != 0
    // when subtracting div_q in S_PREM_NORM and S_PREM1_CHK; breaks 65-bit carry + OR-tree path).
    wire alu_nz64    = (sh_q[63:0] != div_q);
    wire alu_nz65    = ({sh_q[63:0], 1'b0} != {1'b0, div_q});

    // Single shared 18-bit exponent adder/subtractor
    logic signed [17:0] exp_a_c, exp_b_c, exp_alu_res;
    logic               exp_is_sub_c;
    always_comb begin
        exp_a_c      = exp_q;
        exp_b_c      = 18'sd1;
        exp_is_sub_c = 1'b1;
        case (st_q)
            S_TRED_W1:   exp_b_c = 18'sd64;
            S_SPEC_ACT:  begin exp_a_c = {3'd0, opa[78:64]}; exp_b_c = 18'sd16383; end
            S_SPEC_NORM: begin
                if (sub_step_q == 2'd2) begin
                    exp_a_c = sub_wait_q ? 18'sd0 : {3'd0, opb[78:64]};
                    exp_b_c = exp_q;
                end
            end
            S_PREM_NORM: begin
                if (sub_wait_q)                exp_b_c = 18'sd63;
                else if (sh_q[63] && !div_q[63]) exp_a_c = prem_eb_q;
                else if (sh_q[63] && div_q[63])  exp_b_c = prem_eb_q;
            end
            S_PREM_PACK: if (sh_q[64] || (exp_q < 18'sd1)) exp_is_sub_c = 1'b0;
            default: ;
        endcase
        exp_alu_res = exp_is_sub_c ? (exp_a_c - exp_b_c) : (exp_a_c + exp_b_c);
    end
    wire [17:0] emag_w = (exp_q == -18'sd1) ? 18'd0 : (exp_q[17] ? exp_alu_res : exp_q);
    // Dedicated registered exponent difference for S_PREM_NORM (avoids shared exp_alu mux -> st_q path)
    wire signed [17:0] prem_ediff_c = exp_q - prem_eb_q;
    wire               sh_prem_take_c = (st_q == S_PREM_LOOP) && !sub_wait_q && alu_res[65];

    always_comb begin
        alu_asel      = 2'd0;
        alu_bsel      = 2'd0;
        alu_div_sh    = 2'd0;
        alu_b_mul_hi  = 1'b0;
        alu_b_msb     = 1'b0;
        alu_b_nib_en  = 1'b0;
        alu_b_prep_en = 1'b0;
        alu_sub       = 1'b0;
        alu_cin       = 1'b0;

        case (st_q)
            S_PREP: begin
                alu_asel      = (op_q == TOP_FBSTP) ? 2'd3 : 2'd1;
                alu_b_prep_en = 1'b1;
                alu_sub       = 1'b1;
                alu_cin       = 1'b1;
            end
            S_TRED_MUL: begin
                alu_bsel = 2'd1; alu_b_mul_hi = 1'b1;
            end
            S_TRED_ADD: begin
                if (sub_step_q == 2'd1) begin
                    if (cnt_q[1:0] == 2'd0) begin
                        alu_asel = 2'd1; alu_bsel = 2'd1; alu_b_mul_hi = 1'b0;
                    end else if (cnt_q[1:0] == 2'd1) begin
                        alu_bsel = 2'd1; alu_b_mul_hi = 1'b1; alu_cin = carry_q;
                    end
                end else begin
                    if (cnt_q[1:0] == 2'd0) begin
                        alu_asel = 2'd3; alu_bsel = 2'd1; alu_b_mul_hi = 1'b0;
                    end else if (cnt_q[1:0] == 2'd1) begin
                        alu_bsel = 2'd1; alu_b_mul_hi = 1'b1; alu_cin = carry_q;
                    end else if (cnt_q[1:0] == 2'd3) begin
                        alu_cin = 1'b1; // 64'd1 seed for S_TRED_SHL
                    end
                end
            end
            S_TRED_SHL: begin
                if (sub_step_q == 2'd1) begin
                    alu_bsel = 2'd1; alu_b_mul_hi = 1'b0;
                end else if (sub_step_q == 2'd2) begin
                    if (cnt_q[1:0] == 2'd2) begin alu_asel = 2'd1; alu_bsel = 2'd1; alu_b_mul_hi = 1'b1; end
                    else                    begin alu_bsel = 2'd1; alu_b_mul_hi = 1'b0; end
                end else if (sub_step_q == 2'd3) begin
                    alu_asel = 2'd3; alu_bsel = 2'd1; alu_b_mul_hi = 1'b1;
                end
            end
            S_TRED_NEG: begin
                if (cnt_q[0] == 1'b0) begin
                    alu_bsel = 2'd3; alu_sub = 1'b1; alu_cin = 1'b1;
                end else begin
                    alu_bsel = 2'd2; alu_b_msb = 1'b1; alu_sub = 1'b1; alu_cin = carry_q;
                end
            end
            S_TRED_W1: begin
                alu_asel = 2'd3; // pass div_q -> sh_q for S_TRED_NLO
            end
            S_PREM_NORM, S_PREM_LOOP: begin
                alu_asel = 2'd1; alu_bsel = 2'd3; alu_sub = 1'b1; alu_cin = 1'b1;
            end
            S_PREM1_CHK: begin
                if (!sub_wait_q) begin
                    if (sub_step_q[0]) begin
                        alu_asel = 2'd3; alu_div_sh = 2'd1; alu_bsel = 2'd2;
                    end else begin
                        alu_asel = 2'd2; alu_bsel = 2'd3;
                    end
                end else begin
                    alu_asel = 2'd3; alu_bsel = 2'd2; alu_b_msb = sh_q[64];
                end
                alu_sub = 1'b1; alu_cin = 1'b1;
            end
            S_BCD_LOOP: begin
                alu_asel = 2'd3;
                if (!sub_step_q[0]) begin
                    alu_div_sh = 2'd2; alu_bsel = 2'd3;
                end else begin
                    alu_div_sh = 2'd1; alu_b_nib_en = 1'b1;
                end
            end
            default: ;
        endcase

        case (alu_div_sh)
            2'd1:    alu_div_a = {div_q, 1'b0};
            2'd2:    alu_div_a = {1'b0, div_q[61:0], 2'b00};
            default: alu_div_a = {1'b0, div_q};
        endcase

        case (alu_asel)
            2'd1:    alu_a = {(st_q == S_PREM_LOOP) ? sh_q[64] : 1'b0, sh_q[63:0]};
            2'd2:    alu_a = {sh_q[63:0], 1'b0};
            2'd3:    alu_a = alu_div_a;
            default: alu_a = 65'd0;
        endcase

        // Direct-polarity alu_b_xor: only div_q needs runtime +/-; mul is always +, sh_q & prep are always -
        case (alu_bsel)
            2'd1:    alu_b_xor = {1'b0, alu_b_mul_hi ? mul_raw_res[127:64] : mul_raw_res[63:0]};
            2'd2:    alu_b_xor = {~alu_b_msb, ~sh_q[63:0]};
            2'd3:    alu_b_xor = alu_sub ? {1'b1, ~div_q} : {1'b0, div_q};
            default: alu_b_xor = alu_b_prep_en
                                 ? {1'b1, ~((op_q == TOP_FBSTP) ? 64'd1000000000000000000 : PI4_SIG)}
                                 : {61'd0, alu_b_nib_en ? sh_q[71:68] : 4'd0};
        endcase

        alu_res = {1'b0, alu_a} + {1'b0, alu_b_xor} + {65'd0, alu_cin};
    end

    // Combinational scratchpad write control (4:1 mux sp_wdata -> M10K)
    always_comb begin
        sp_we         = 1'b0;
        sp_waddr      = RA;
        sp_wsel       = 2'd0;
        sp_wclear_sgn = 1'b0;
        sp_use_mullo  = 1'b0;

        case (st_q)
            S_DISPATCH: begin
                sp_we = 1'b1; sp_waddr = RA; sp_wsel = 2'd0;
            end
            S_INIT_W1: begin
                sp_we = 1'b1;
                case (op_q)
                    TOP_FSIN, TOP_FCOS, TOP_FSINCOS, TOP_FPTAN: begin sp_waddr = RR;  sp_wsel = 2'd0; end
                    TOP_FPATAN: begin sp_waddr = RT1; sp_wsel = swap_q ? 2'd0 : 2'd1; sp_wclear_sgn = 1'b1; end
                    TOP_F2XM1:  begin sp_waddr = flag_q ? RT1 : RR; sp_wsel = 2'd0; end
                    default:    begin sp_waddr = RB;  sp_wsel = 2'd1; end
                endcase
            end
            S_INIT_W2: begin
                sp_we = 1'b1;
                case (op_q)
                    TOP_FSIN, TOP_FCOS, TOP_FSINCOS, TOP_FPTAN: begin sp_waddr = RERR; sp_wsel = 2'd3; end
                    TOP_FPATAN: begin sp_waddr = RT2; sp_wsel = swap_q ? 2'd1 : 2'd0; sp_wclear_sgn = 1'b1; end
                    default: begin
                        sp_waddr = (op_q == TOP_FYL2X) ? RT1 : RT2;
                        sp_wsel  = (op_q == TOP_FYL2X) ? 2'd0 : 2'd3;
                    end
                endcase
            end
            S_INIT_W3: begin
                sp_we = 1'b1; sp_waddr = RERR; sp_wsel = 2'd3;
            end
            S_EXEC: begin
                if (u_op == U_LDROM)     begin sp_we = 1'b1; sp_waddr = u_dst; sp_wsel = 2'd0; end
                else if (u_op == U_HORN) begin sp_we = 1'b1; sp_waddr = RTMP;  sp_wsel = 2'd0; end
            end
            S_WAIT_OP: begin
                if (((u_op == U_ADD || u_op == U_SUB) && add_done) ||
                    ((u_op == U_MUL) && mul_hi_done) ||
                    ((u_op == U_DIV) && div_done)) begin
                    sp_we = 1'b1; sp_waddr = u_dst; sp_wsel = 2'd2;
                end
            end
            S_WR_LO: begin
                if (u_op != U_MUL || tp_lo_done) begin
                    sp_we        = 1'b1;
                    sp_waddr     = (u_op == U_MOV) ? u_dst :
                                   (u_op == U_SPEC && u_arg[3:0] == 4'd4) ? RT1 :
                                   (u_op == U_SPEC && u_arg[3:0] == 4'd6) ? RULO : u_arg[3:0];
                    sp_wsel      = (u_op == U_MUL || (u_op == U_SPEC && u_arg[3:0] == 4'd6 && flag_q)) ? 2'd3 : 2'd0;
                    sp_use_mullo = (u_op == U_MUL);
                end
            end
            S_HORN_ADD_W: begin
                if (add_done && (horn_idx_q == horn_stop_q)) begin
                    sp_we = 1'b1; sp_waddr = u_dst; sp_wsel = 2'd2;
                end
            end
            S_TRED_ADD: begin
                if (cnt_q[1:0] == 2'd2) begin
                    sp_we    = 1'b1;
                    sp_waddr = (sub_step_q == 2'd1) ? RSIN : RCOS;
                    sp_wsel  = 2'd1;
                end else if ((sub_step_q == 2'd2) && (cnt_q[1:0] == 2'd3)) begin
                    sp_we    = 1'b1;
                    sp_waddr = RACC;
                    sp_wsel  = 2'd1;
                end
            end
            S_TRED_W1: begin
                if (sub_wait_q) begin
                    sp_we    = 1'b1;
                    sp_waddr = (sub_step_q == 2'd0) ? RT1 : (sub_step_q == 2'd1) ? RR : RERR;
                    sp_wsel  = 2'd0;
                end
            end
            S_SPEC_NORM: begin
                if (sub_wait_q) begin
                    sp_we    = 1'b1;
                    sp_waddr = (sub_step_q == 2'd0) ? RR :
                               (sub_step_q == 2'd1) ? RT1 :
                               (sub_step_q == 2'd2) ? RERR : RT2;
                    sp_wsel  = (sub_step_q == 2'd2) ? (carry_q ? 2'd3 : 2'd1) : 2'd0;
                end
            end
            S_TAN_OR: begin
                if (sub_wait_q) begin
                    sp_we    = 1'b1;
                    sp_waddr = (sub_step_q == 2'd0) ? RT1 :
                               (sub_step_q == 2'd1) ? RERR :
                               (sub_step_q == 2'd2) ? RT2 : RZ;
                    sp_wsel  = 2'd0;
                end
            end
            default: ;
        endcase
    end

    // Precomputed small_u5 helpers with registered k_mag_q in S_PREP / S_SPEC_RD
    logic [79:0] km_src_c;
    logic [2:0]  rsh_e_c;
    logic [14:0] small_exp_c;
    logic [5:0]  x16_c, kt_c;
    logic [4:0]  k_mag_next_c, k_mag_q, small_top5_c;
    logic        opa_ge_16379_q;
    logic        small_zero_c;

    always_comb begin
        km_src_c     = (st_q == S_PREP) ? opa : sp_rdata;
        rsh_e_c      = (km_src_c[78:64] >= 15'd16383) ? 3'd0 : (~km_src_c[66:64]);
        x16_c        = {1'b0, km_src_c[63:59]} >> rsh_e_c;
        kt_c         = (x16_c + 6'd1) >> 1;
        k_mag_next_c = (st_q == S_PREP) ? ((x16_c > 6'd16) ? 5'd16 : x16_c[4:0]) :
                                          ((kt_c  > 6'd8)  ? 5'd8  : {1'b0, kt_c[3:0]});
        small_zero_c = (k_mag_q == 5'd0);
        if (k_mag_q == 5'd0)      begin small_exp_c = 15'd0;     small_top5_c = 5'd0; end
        else if (k_mag_q[4])      begin small_exp_c = 15'd16387; small_top5_c = k_mag_q; end
        else if (k_mag_q[3])      begin small_exp_c = 15'd16386; small_top5_c = {k_mag_q[3:0], 1'b0}; end
        else if (k_mag_q[2])      begin small_exp_c = 15'd16385; small_top5_c = {k_mag_q[2:0], 2'b00}; end
        else if (k_mag_q[1])      begin small_exp_c = 15'd16384; small_top5_c = {k_mag_q[1:0], 3'b000}; end
        else                      begin small_exp_c = 15'd16383; small_top5_c = 5'b10000; end
    end

    // Main control FSM
    always_ff @(posedge clk_cpu) begin
        add_req_q <= 1'b0;
        mul_req_q <= 1'b0;
        div_req_q <= 1'b0;
        done_q    <= 1'b0;

        if (rst || flush) begin
            st_q        <= S_IDLE;
            done_q      <= 1'b0;
            pc_q        <= 8'd0;
            ir_q        <= 24'd0;
            op_q        <= 4'd0;
            rom_addr_q  <= 8'd0;
            dyn_rom_q   <= 8'd0;
            horn_idx_q  <= 8'd0;
            horn_stop_q <= 8'd0;
            sub_wait_q  <= 1'b0;
            rom_to_b_q  <= 1'b0;
            carry_q     <= 1'b0;
            quad_q      <= 2'd0;
            sub_step_q  <= 2'd0;
            sign_x_q    <= 1'b0;
            sign_y_q    <= 1'b0;
            swap_q      <= 1'b0;
            flag_q      <= 1'b0;
            cnt_q       <= 7'd0;
            exp_q       <= 18'sd0;
            prem_eb_q   <= 18'sd0;
            prem_q3_q   <= 3'd0;
            prem_c2_q   <= 1'b0;
            sgn_q       <= 1'b0;
            has_res1_q  <= 1'b0;
            no_write_q  <= 1'b0;
            cc_we_q     <= 1'b0;
            cc_val_q    <= 4'd0;
            exc_q       <= '0;
            sp_raddr_q  <= 4'd0;
            add_sub_q   <= 1'b0;
            mul_raw_q   <= 1'b0;
        end else begin
            case (st_q)
                S_IDLE: begin
                    if (req_valid) begin
                        op_q       <= req_op;
                        has_res1_q <= 1'b0;
                        no_write_q <= 1'b0;
                        cc_we_q    <= (req_op <= TOP_FPTAN) || (req_op == TOP_FPREM) || (req_op == TOP_FPREM1);
                        cc_val_q   <= 4'b0000;
                        exc_q      <= '0;
                        sub_wait_q <= 1'b0;
                        rom_to_b_q <= 1'b0;
                        flag_q     <= 1'b0;
                        st_q       <= S_PREP;
                    end
                end

                S_PREP: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                        ca_q       <= in_cls_a;
                        cb_q       <= in_cls_b;
                        any_nan_q  <= in_any_nan;
                        nan_ie_q   <= in_nan_ie;
                        b_gt_a_q   <= in_b_gt_a;
                        a_one_q    <= in_a_is_one_mag;
                    end else begin
                        sub_wait_q  <= 1'b0;
                        b_ge_1e18_q <= alu_res[65];
                        a_lt_pi4_q  <= ~alu_res[65];
                        st_q        <= S_DISPATCH;
                    end
                end

                S_DISPATCH: begin
                    if ((op_q <= TOP_FPREM1) && any_nan_q) begin
                        exc_q.ie <= nan_ie_q;
                        done_q   <= 1'b1;
                        st_q     <= S_IDLE;
                    end else if (disp_act != 2'd0) begin
                        if (op_q == TOP_FPATAN) begin sign_x_q <= opa[79]; sign_y_q <= opb[79]; end
                        exc_q.ie <= disp_ie;
                        exc_q.ze <= disp_ze;
                        exc_q.pe <= disp_pe;
                        exc_q.de <= (disp_dea && (ca_q == CLS_DENORM)) || (disp_deb && (cb_q == CLS_DENORM));
                        if (disp_sm != 3'd0) begin
                            sgn_q  <= disp_sgn_val;
                            flag_q <= 1'b1;
                        end
                        if (disp_r2b) begin
                            rom_to_b_q <= 1'b1;
                            has_res1_q <= 1'b1;
                        end
                        if (disp_act == 2'd1) begin
                            rom_addr_q <= disp_rom_addr;
                            st_q       <= S_DONE_ROM;
                        end else begin
                            done_q <= 1'b1;
                            st_q   <= S_IDLE;
                        end
                    end else begin
                        case (op_q)
                            TOP_FSIN, TOP_FCOS, TOP_FSINCOS, TOP_FPTAN: begin
                                if (opa[78:64] >= 15'd16446) begin
                                    cc_val_q <= 4'b0100; no_write_q <= 1'b1; done_q <= 1'b1; st_q <= S_IDLE;
                                end else begin
                                    sign_x_q <= opa[79];
                                    exc_q.de <= (ca_q == CLS_DENORM);
                                    exc_q.pe <= 1'b1;
                                    if ((opa[78:64] < 15'd16382) || ((opa[78:64] == 15'd16382) && a_lt_pi4_q)) begin
                                        quad_q <= 2'd0; pc_q <= 8'd13; st_q <= S_INIT_W1;
                                    end else begin
                                        pc_q <= 8'd0; st_q <= S_FETCH;
                                    end
                                end
                            end

                            TOP_FPATAN: begin
                                sign_x_q <= opa[79]; sign_y_q <= opb[79];
                                swap_q   <= b_gt_a_q;
                                exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                exc_q.pe <= 1'b1;
                                pc_q     <= 8'd50; st_q <= S_INIT_W1;
                            end

                            TOP_F2XM1: begin
                                exc_q.de <= (ca_q == CLS_DENORM); exc_q.pe <= 1'b1;
                                if (!opa_ge_16379_q) begin
                                    flag_q <= 1'b0; pc_q <= 8'd79; st_q <= S_INIT_W1;
                                end else begin
                                    logic [7:0] k_idx;
                                    k_idx     = opa[79] ? (8'd16 - {3'd0, k_mag_q}) : (8'd16 + {3'd0, k_mag_q});
                                    flag_q    <= !small_zero_c;
                                    dyn_rom_q <= ROM_POW2M1 + k_idx;
                                    pc_q      <= 8'd76; st_q <= S_INIT_W1;
                                end
                            end

                            TOP_FYL2X: begin
                                exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM); exc_q.pe <= 1'b1;
                                flag_q <= 1'b0; pc_q <= 8'd100; st_q <= S_INIT_W1;
                            end

                            TOP_FYL2XP1: begin
                                exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM); exc_q.pe <= 1'b1;
                                flag_q   <= (opa[78:64] < 15'd16378);
                                pc_q     <= (opa[78:64] < 15'd16378) ? 8'd107 : 8'd96;
                                st_q     <= S_INIT_W1;
                            end

                            TOP_FPREM, TOP_FPREM1: begin
                                exc_q.de  <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                sgn_q     <= opa[79];
                                exp_q     <= (ca_q == CLS_DENORM) ? 18'sd1 : {3'd0, opa[78:64]};
                                prem_eb_q <= (cb_q == CLS_DENORM) ? 18'sd1 : {3'd0, opb[78:64]};
                                prem_q3_q <= 3'd0;
                                st_q      <= S_PREM_NORM;
                            end

                            TOP_FBLD: begin
                                sgn_q <= opa[79]; cnt_q <= 7'd18; sub_step_q <= 2'd0; sub_wait_q <= 1'b0;
                                st_q  <= S_BCD_LOOP;
                            end

                            TOP_FBSTP: begin
                                if (opb[65] || b_ge_1e18_q) begin
                                    rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1; st_q <= S_DONE_ROM;
                                end else begin
                                    exc_q.pe   <= opb[64]; sgn_q <= opb[66];
                                    cnt_q      <= 7'd60;
                                    horn_idx_q <= 8'd18;
                                    sub_step_q <= 2'd0; sub_wait_q <= 1'b0;
                                    st_q       <= S_BCD_LOOP;
                                end
                            end

                            default: begin done_q <= 1'b1; st_q <= S_IDLE; end
                        endcase
                    end
                end

                S_DONE_ROM: begin
                    if (!sub_wait_q) sub_wait_q <= 1'b1;
                    else begin sub_wait_q <= 1'b0; done_q <= 1'b1; st_q <= S_IDLE; end
                end

                S_INIT_W1: st_q <= (op_q == TOP_F2XM1) ? S_FETCH : S_INIT_W2;
                S_INIT_W2: st_q <= (op_q == TOP_FYL2X || op_q == TOP_FYL2XP1) ? S_INIT_W3 : S_FETCH;
                S_INIT_W3: st_q <= S_FETCH;

                S_FETCH: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                    end else begin
                        sub_wait_q <= 1'b0;
                        ir_q       <= uinst;
                        sp_raddr_q <= (uinst[23:20] == U_JMP)  ? uinst[11:8]  :
                                      (uinst[23:20] == U_DONE) ? uinst[19:16] : uinst[15:12];
                        if (uinst[23:20] == U_LDROM) begin
                            rom_addr_q <= uinst[7] ? dyn_rom_q : {1'b0, uinst[6:0]};
                            st_q       <= S_RD_A;
                        end else if (uinst[23:20] == U_SPEC) begin
                            st_q <= S_EXEC;
                        end else begin
                            st_q <= S_RD_A;
                        end
                    end
                end

                S_RD_A: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                        sp_raddr_q <= (u_op == U_DONE) ? u_sa : u_sb;
                    end else begin
                        sub_wait_q <= 1'b0;
                        if (u_op != U_LDROM && u_op != U_HORN)
                            st_q <= S_RD_B;
                        else
                            st_q <= S_EXEC;
                    end
                end

                S_RD_B: st_q <= S_EXEC;

                S_EXEC: begin
                    case (u_op)
                        U_ADD, U_SUB: begin add_req_q <= 1'b1; add_sub_q <= (u_op == U_SUB); st_q <= S_WAIT_OP; end
                        U_MUL:        begin mul_req_q <= 1'b1; mul_raw_q <= 1'b0;            st_q <= S_WAIT_OP; end
                        U_DIV:        begin div_req_q <= 1'b1;                               st_q <= S_WAIT_OP; end
                        U_LDROM:      begin pc_q <= pc_q + 8'd1; st_q <= S_FETCH; end
                        U_HORN: begin
                            logic [7:0] si;
                            si = {1'b0, u_arg[6:0]} + {4'd0, u_sb};
                            horn_idx_q <= si; horn_stop_q <= {1'b0, u_arg[6:0]}; rom_addr_q <= si;
                            sub_wait_q <= 1'b0; st_q <= S_HORN_LD;
                        end
                        U_MOV: st_q <= S_WR_LO;
                        U_JMP: begin
                            logic take;
                            case (u_sa)
                                4'd0: take = 1'b1;
                                4'd1: take = flag_q;
                                4'd2: take = ~flag_q;
                                4'd5: take = (in_cls_a == CLS_ZERO);
                                4'd6: take = (in_cls_a != CLS_ZERO);
                                4'd7: take = ((op_q == TOP_FSIN) && quad_q[0]) || ((op_q == TOP_FCOS) && !quad_q[0]);
                                4'd8: take = ((op_q == TOP_FSIN) && !quad_q[0]) || ((op_q == TOP_FCOS) && quad_q[0]);
                                4'd9: take = ~swap_q;
                                4'd10: take = ~sign_x_q;
                                default: take = 1'b0;
                            endcase
                            pc_q <= take ? u_arg : (pc_q + 8'd1);
                            st_q <= S_FETCH;
                        end
                        U_SPEC: begin
                            sub_step_q <= 2'd0; sub_wait_q <= 1'b0;
                            case (u_arg[3:0])
                                4'd0: begin rom_addr_q <= ROM_INV_PI2_W0; st_q <= S_TRED_LD; end
                                4'd1: begin sp_raddr_q <= RSIN; st_q <= S_SPEC_RD; end
                                4'd2: begin
                                    if (op_q <= TOP_FSINCOS) begin
                                        sp_raddr_q <= ((op_q == TOP_FCOS) ^ quad_q[0]) ? RCOS : RSIN;
                                        st_q       <= S_SPEC_RD;
                                    end else begin
                                        pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                                    end
                                end
                                4'd3: begin sp_raddr_q <= quad_q[0] ? RCOS : RSIN; flag_q <= 1'b0; st_q <= S_TAN_OR; end
                                4'd4: begin sp_raddr_q <= RR;   st_q <= S_SPEC_RD; end
                                4'd5: begin sp_raddr_q <= RT1;  st_q <= S_SPEC_RD; end
                                4'd6: begin sp_raddr_q <= RACC; st_q <= S_SPEC_RD; end
                                4'd7: begin sp_raddr_q <= RT1;  st_q <= S_SPEC_RD; end
                                default: begin pc_q <= pc_q + 8'd1; st_q <= S_FETCH; end
                            endcase
                        end
                        U_DONE: begin
                            has_res1_q <= u_arg[0];
                            done_q     <= 1'b1;
                            st_q       <= S_IDLE;
                        end
                        default: begin done_q <= 1'b1; st_q <= S_IDLE; end
                    endcase
                end

                S_WAIT_OP: begin
                    if ((u_op == U_ADD || u_op == U_SUB) && add_done) begin
                        pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                    end else if ((u_op == U_MUL) && mul_hi_done) begin
                        if (u_arg[7]) st_q <= S_WR_LO;
                        else begin pc_q <= pc_q + 8'd1; st_q <= S_FETCH; end
                    end else if ((u_op == U_DIV) && div_done) begin
                        pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                    end
                end

                S_WR_LO: begin
                    if (u_op != U_MUL || tp_lo_done) begin
                        pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                    end
                end

                S_HORN_LD: begin
                    if (!sub_wait_q) sub_wait_q <= 1'b1;
                    else begin
                        sub_wait_q <= 1'b0; sub_step_q <= 2'd2;
                        horn_idx_q <= horn_idx_q - 8'd1; rom_addr_q <= horn_idx_q - 8'd1;
                        st_q       <= S_HORN_MUL;
                    end
                end

                S_HORN_MUL: begin
                    if (sub_step_q == 2'd1)      sub_step_q <= 2'd2;
                    else if (sub_step_q == 2'd2) sub_step_q <= 2'd0;
                    else begin mul_req_q <= 1'b1; mul_raw_q <= 1'b0; st_q <= S_HORN_MUL_W; end
                end

                S_HORN_MUL_W: begin
                    if (mul_hi_done) begin
                        sp_raddr_q <= RTMP; st_q <= S_HORN_ADD;
                    end
                end

                S_HORN_ADD: begin
                    add_req_q <= 1'b1; add_sub_q <= 1'b0; st_q <= S_HORN_ADD_W;
                end

                S_HORN_ADD_W: begin
                    if (add_done) begin
                        if (horn_idx_q == horn_stop_q) begin
                            pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                        end else begin
                            horn_idx_q <= horn_idx_q - 8'd1; rom_addr_q <= horn_idx_q - 8'd1;
                            sub_step_q <= 2'd1; st_q <= S_HORN_MUL;
                        end
                    end
                end

                S_TRED_LD: begin
                    if (!sub_wait_q) sub_wait_q <= 1'b1;
                    else begin sub_wait_q <= 1'b0; st_q <= S_TRED_MUL; end
                end

                S_TRED_MUL: begin
                    if (!sub_wait_q) begin
                        mul_req_q <= 1'b1; mul_raw_q <= 1'b1; sub_wait_q <= 1'b1;
                    end else if (raw_mul_done) begin
                        sub_wait_q <= 1'b0;
                        if (sub_step_q == 2'd0) begin
                            sub_step_q <= 2'd1; rom_addr_q <= ROM_INV_PI2_W1; st_q <= S_TRED_LD;
                        end else begin
                            cnt_q <= 7'd0; carry_q <= 1'b0; st_q <= S_TRED_ADD;
                        end
                    end
                end

                S_TRED_ADD: begin
                    if (cnt_q[1:0] == 2'd0) begin
                        carry_q <= alu_res[64];
                        cnt_q   <= 7'd1;
                    end else if (cnt_q[1:0] == 2'd1) begin
                        cnt_q <= 7'd2;
                    end else if (sub_step_q == 2'd1) begin
                        sub_step_q <= 2'd2; rom_addr_q <= ROM_INV_PI2_W2; st_q <= S_TRED_LD;
                    end else if (cnt_q[1:0] == 2'd2) begin
                        cnt_q <= 7'd3;
                    end else begin
                        cnt_q      <= {1'b0, opa[69:64] + 6'd2};
                        sub_step_q <= 2'd0;
                        sub_wait_q <= 1'b0;
                        st_q       <= S_TRED_SHL;
                    end
                end

                S_TRED_SHL: begin
                    if (sub_step_q == 2'd0) begin
                        if (cnt_q != 7'd0) begin
                            cnt_q <= cnt_q - 7'd1;
                        end else begin
                            sp_raddr_q <= RACC;
                            sub_step_q <= 2'd1;
                            cnt_q      <= 7'd0;
                            sub_wait_q <= 1'b0;
                        end
                    end else if (cnt_q[1:0] == 2'd0) begin
                        cnt_q <= 7'd1;
                    end else if (cnt_q[1:0] == 2'd1) begin
                        cnt_q <= 7'd2;
                    end else if (cnt_q[1:0] == 2'd2) begin
                        if (!sub_wait_q) begin
                            mul_req_q <= 1'b1; mul_raw_q <= 1'b1; sub_wait_q <= 1'b1;
                        end else if (raw_mul_done) begin
                            sub_wait_q <= 1'b0;
                            if (sub_step_q == 2'd1) begin
                                quad_q     <= mul_raw_res[65:64];
                                sp_raddr_q <= RCOS;
                                sub_step_q <= 2'd2;
                                cnt_q      <= 7'd0;
                            end else if (sub_step_q == 2'd2) begin
                                cnt_q <= 7'd3;
                            end else begin
                                logic [1:0] q_fin;
                                logic       f_sgn;
                                q_fin = sh_q[63] ? (quad_q + 2'd1) : quad_q;
                                f_sgn = sh_q[63];
                                if (sign_x_q) begin q_fin = 2'd0 - q_fin; f_sgn = ~f_sgn; end
                                quad_q <= q_fin; sgn_q <= f_sgn; exp_q <= 18'sd16382;
                                if (sh_q[63]) begin
                                    cnt_q <= 7'd0; carry_q <= 1'b0; st_q <= S_TRED_NEG;
                                end else begin
                                    cnt_q <= 7'd127; st_q <= S_TRED_NORM;
                                end
                            end
                        end
                    end else begin
                        sp_raddr_q <= RSIN;
                        sub_step_q <= 2'd3;
                        cnt_q      <= 7'd0;
                    end
                end

                S_TRED_NEG: begin
                    if (cnt_q[0] == 1'b0) begin
                        carry_q <= alu_res[65];
                        cnt_q   <= 7'd1;
                    end else begin
                        cnt_q <= 7'd127;
                        st_q  <= S_TRED_NORM;
                    end
                end

                S_TRED_NORM: begin
                    if (sh_q[63] || (cnt_q == 7'd0)) begin
                        sub_step_q <= 2'd0; sub_wait_q <= 1'b0; st_q <= S_TRED_W1;
                    end else begin
                        cnt_q <= cnt_q - 7'd1;
                        exp_q <= exp_alu_res;
                    end
                end

                S_TRED_W1: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                    end else begin
                        sub_wait_q <= 1'b0;
                        if (sub_step_q == 2'd0) begin
                            if (!sh_q[63]) sub_step_q <= 2'd1;
                            else begin exp_q <= exp_alu_res; st_q <= S_TRED_NLO; end
                        end else begin
                            pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                        end
                    end
                end

                S_TRED_NLO: begin
                    if (sh_lo64_z || sh_q[63]) begin
                        sub_step_q <= 2'd2; sub_wait_q <= 1'b0; st_q <= S_TRED_W1;
                    end else begin
                        exp_q <= exp_alu_res;
                    end
                end

                S_SPEC_RD: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                        case (u_arg[3:0])
                            4'd2: sp_raddr_q <= quad_q[0] ? RSIN : RCOS;
                            4'd5: sp_raddr_q <= RERR;
                            4'd6: sp_raddr_q <= RT2;
                            4'd7: sp_raddr_q <= RB;
                            default: ;
                        endcase
                    end else begin
                        sub_wait_q <= 1'b0;
                        if (sub_step_q == 2'd0) begin
                            if (u_arg[3:0] == 4'd1 || u_arg[3:0] == 4'd4 || (u_arg[3:0] == 4'd2 && op_q == TOP_FCOS))
                                st_q <= S_SPEC_ACT;
                            else
                                sub_step_q <= 2'd1;
                        end else begin
                            st_q <= S_SPEC_ACT;
                        end
                    end
                end

                S_SPEC_ACT: begin
                    case (u_arg[3:0])
                        4'd1: begin done_q <= 1'b1; st_q <= S_IDLE; end
                        4'd2: begin
                            if (op_q == TOP_FSINCOS && !sub_wait_q) begin
                                sub_wait_q <= 1'b1;
                            end else begin
                                sub_wait_q <= 1'b0;
                                has_res1_q <= (op_q == TOP_FSINCOS);
                                done_q     <= 1'b1;
                                st_q       <= S_IDLE;
                            end
                        end
                        4'd4: begin
                            if (!opa_ge_16379_q) begin
                                flag_q <= 1'b0; pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                            end else begin
                                flag_q <= 1'b1; dyn_rom_q <= ROM_ATANT_BASE + {3'd0, k_mag_q};
                                st_q   <= S_WR_LO;
                            end
                        end
                        4'd5: begin
                            exp_q      <= (opa[78:64] == 15'd0) ? -18'sd16382 : exp_alu_res;
                            sub_step_q <= 2'd0; sub_wait_q <= 1'b0; st_q <= S_SPEC_NORM;
                        end
                        4'd6: st_q <= S_WR_LO;
                        4'd7: begin
                            if (in_cls_a == CLS_ZERO) begin
                                rom_addr_q <= ROM_INF; sgn_q <= ~opb[79]; flag_q <= 1'b1;
                                exc_q.ze <= 1'b1; st_q <= S_DONE_ROM;
                            end else if (opa[79]) begin
                                rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1; st_q <= S_DONE_ROM;
                            end else begin
                                pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                            end
                        end
                        default: begin pc_q <= pc_q + 8'd1; st_q <= S_FETCH; end
                    endcase
                end

                S_SPEC_NORM: begin
                    case (sub_step_q)
                        2'd0: begin
                            if (!sub_wait_q) begin
                                if (!sh_q[63]) exp_q <= exp_alu_res;
                                else           sub_wait_q <= 1'b1;
                            end else begin
                                logic [4:0] idx5;
                                sub_wait_q <= 1'b0;
                                if (exp_q == -18'sd1) begin
                                    idx5 = {1'b0, sh_q[62:59]} + 5'd1;
                                    dyn_rom_q <= (idx5 == 5'd16) ? ROM_LOG2T :
                                                 (idx5 == 5'd1)  ? ROM_LOG2_17 :
                                                                   (ROM_LOG2_HBASE + {3'd0, idx5 - 5'd2});
                                end else begin
                                    idx5      = {1'b0, sh_q[62:59]};
                                    dyn_rom_q <= ROM_LOG2T + {3'd0, idx5};
                                end
                                sub_step_q <= 2'd1;
                            end
                        end
                        2'd1: begin
                            if (!sub_wait_q) sub_wait_q <= 1'b1;
                            else begin sub_wait_q <= 1'b0; sub_step_q <= 2'd2; end
                        end
                        2'd2: begin
                            if (!sub_wait_q) begin
                                carry_q    <= (in_cls_b == CLS_ZERO) || (exp_alu_res <= 18'sd0);
                                sgn_q      <= (exp_q != -18'sd1) && exp_q[17];
                                sub_wait_q <= 1'b1;
                            end else begin
                                exp_q <= 18'sd16400; carry_q <= 1'b0; sub_wait_q <= 1'b0; sub_step_q <= 2'd3;
                            end
                        end
                        default: begin
                            if (!sub_wait_q) begin
                                if (carry_q) begin
                                    carry_q <= 1'b0; sub_wait_q <= 1'b1;
                                end else if (sh_lo64_z || sh_q[63]) begin
                                    carry_q <= 1'b1;
                                end else begin
                                    exp_q <= exp_alu_res;
                                end
                            end else begin
                                sub_wait_q <= 1'b0; pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                            end
                        end
                    endcase
                end

                S_TAN_OR: begin
                    if (!sub_wait_q) begin
                        if (!flag_q) flag_q <= 1'b1;
                        else begin flag_q <= 1'b0; sub_wait_q <= 1'b1; end
                    end else begin
                        sub_wait_q <= 1'b0;
                        if (sub_step_q == 2'd3) begin
                            pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                        end else begin
                            sub_step_q <= sub_step_q + 2'd1;
                            case (sub_step_q)
                                2'd0: sp_raddr_q <= quad_q[0] ? RACC : RULO;
                                2'd1: sp_raddr_q <= quad_q[0] ? RSIN : RCOS;
                                2'd2: sp_raddr_q <= quad_q[0] ? RULO : RACC;
                                default: ;
                            endcase
                        end
                    end
                end

                S_PREM_NORM: begin
                    if (sub_wait_q) begin
                        exp_q      <= exp_alu_res;
                        sub_wait_q <= 1'b0;
                        st_q       <= S_PREM_LOOP;
                    end else if (!sh_q[63]) begin
                        exp_q <= exp_alu_res;
                    end else if (!div_q[63]) begin
                        prem_eb_q <= exp_alu_res;
                    end else begin
                        if (prem_ediff_c[17]) begin
                            prem_c2_q <= 1'b0;
                            if ((op_q == TOP_FPREM1) && (prem_ediff_c == -18'sd1) && alu_res[65] && alu_nz64) begin
                                sub_step_q <= 2'd1; sub_wait_q <= 1'b0;
                                sgn_q <= ~sgn_q; prem_q3_q <= 3'd1; st_q <= S_PREM1_CHK;
                            end else begin
                                done_q <= 1'b1; st_q <= S_IDLE;
                            end
                        end else if (|prem_ediff_c[16:6]) begin
                            prem_c2_q <= 1'b1; cnt_q <= 7'd64; cnt_last_q <= 1'b0; sub_wait_q <= 1'b1;
                        end else begin
                            prem_c2_q <= 1'b0; exp_q <= prem_eb_q; cnt_q <= prem_ediff_c[6:0] + 7'd1; cnt_last_q <= (prem_ediff_c[6:0] == 7'd0); sub_wait_q <= 1'b0; st_q <= S_PREM_LOOP;
                        end
                    end
                end

                S_PREM_LOOP: begin
                    if (sub_wait_q) begin
                        sub_wait_q <= 1'b0;
                        cnt_q      <= cnt_q - 7'd1;
                        cnt_last_q <= (cnt_q == 7'd2);
                    end else begin
                        prem_q3_q <= {prem_q3_q[1:0], alu_res[65]};
                        if (cnt_last_q) begin
                            if ((op_q == TOP_FPREM1) && !prem_c2_q) begin
                                sub_step_q <= 2'd0; sub_wait_q <= 1'b0; st_q <= S_PREM1_CHK;
                            end else begin
                                carry_q <= 1'b0; st_q <= S_PREM_PACK;
                            end
                        end else if (alu_res[65]) begin
                            sub_wait_q <= 1'b1;
                        end else begin
                            cnt_q      <= cnt_q - 7'd1;
                            cnt_last_q <= (cnt_q == 7'd2);
                        end
                    end
                end

                S_PREM1_CHK: begin
                    if (sub_step_q[0]) begin
                        carry_q <= 1'b0; st_q <= S_PREM_PACK;
                    end else if (!sub_wait_q) begin
                        if (alu_res[65] && (alu_nz65 || prem_q3_q[0])) begin
                            sub_wait_q <= 1'b1;
                            sgn_q      <= ~sgn_q;
                            prem_q3_q  <= prem_q3_q + 3'd1;
                        end else begin
                            carry_q <= 1'b0; st_q <= S_PREM_PACK;
                        end
                    end else begin
                        sub_wait_q <= 1'b0; carry_q <= 1'b0; st_q <= S_PREM_PACK;
                    end
                end

                S_PREM_PACK: begin
                    cc_we_q  <= 1'b1;
                    cc_val_q <= {prem_q3_q[1], prem_c2_q, prem_q3_q[0], prem_q3_q[2]};
                    if (carry_q)                             begin done_q <= 1'b1; st_q <= S_IDLE; end
                    else if (sh_lo65_z)                      begin carry_q <= 1'b1; end
                    else if (sh_q[64] || (exp_q < 18'sd1))   begin exp_q <= exp_alu_res; end
                    else if (!sh_q[63] && (exp_q > 18'sd1))  begin exp_q <= exp_alu_res; end
                    else                                     begin carry_q <= 1'b1; end
                end

                // Unified 1-adder BCD FBLD (*10+nib, 4-bit shift, sh_q norm) & Nibble-Serial FBSTP
                S_BCD_LOOP: begin
                    if (op_q == TOP_FBLD) begin
                        if (!sub_wait_q) begin
                            if (sub_step_q == 2'd0) begin
                                sub_step_q <= 2'd1;
                            end else begin
                                sub_step_q <= 2'd0;
                                if (cnt_q == 7'd1) begin
                                    exp_q <= 18'sd16446; sub_wait_q <= 1'b1;
                                end else begin
                                    cnt_q <= cnt_q - 7'd1;
                                end
                            end
                        end else begin
                            if (sub_step_q == 2'd1) begin
                                done_q <= 1'b1; st_q <= S_IDLE;
                            end else if (sh_lo64_z || sh_q[63]) begin
                                sub_step_q <= 2'd1;
                            end else begin
                                exp_q <= exp_alu_res;
                            end
                        end
                    end else begin
                        if (cnt_q == 7'd0) begin
                            done_q <= 1'b1; st_q <= S_IDLE;
                        end else if (horn_idx_q != 8'd0) begin
                            horn_idx_q <= horn_idx_q - 8'd1;
                        end else begin
                            horn_idx_q <= 8'd18;
                            cnt_q      <= cnt_q - 7'd1;
                        end
                    end
                end

                default: st_q <= S_IDLE;
            endcase
        end
    end

    // Factored narrow datapath muxes: 5:1+CE sh_q, 4:1+CE div_q, 4:1 t_wdata
    logic [1:0]  t_wsel, div_src;
    logic [2:0]  sh_hi_op, sh_lo_sel;
    logic        sh_lo_en, div_en;
    logic        sig_zero, sig_top5_only, sh_shl1_in;
    logic [4:0]  sig_top5;
    logic [3:0]  bcd_nib_adj, sh_shl4_in;
    logic        pack_sgn;
    logic [14:0] pack_exp;
    logic [63:0] pack_sig;

    assign bcd_nib_adj = (sh_q[71:68] >= 4'd5) ? (sh_q[71:68] + 4'd3) : sh_q[71:68];

    // Pure 1-LUT decode of t_wsel
    always_comb begin
        if ((st_q == S_HORN_MUL_W) || (st_q == S_HORN_ADD_W))
            t_wsel = 2'd2;
        else if ((st_q == S_DONE_ROM) || (st_q == S_HORN_LD) || (st_q == S_HORN_ADD) ||
                 (st_q == S_TRED_LD) || ((st_q == S_RD_A) && (u_op == U_LDROM)))
            t_wsel = 2'd1;
        else if ((st_q == S_RD_B) || (st_q == S_SPEC_RD) || (st_q == S_TAN_OR) ||
                 (st_q == S_RD_A) || (st_q == S_HORN_MUL) || ((st_q == S_TRED_SHL) && (sub_step_q != 2'd0)))
            t_wsel = 2'd0;
        else
            t_wsel = 2'd3;
    end

    always_comb begin
        logic        tan_flip, cos_s, sin_s;
        logic [4:0]  idx5_n;

        t_opa_nan     = 1'b0;
        t_opa_hdr_we  = 1'b0;
        t_opa_sig_we  = 1'b0;
        t_opb_hdr_we  = 1'b0;
        t_opb_sig_we  = 1'b0;
        tan_flip = (sub_step_q >= 2'd2 && quad_q[0]) ? (~quad_q[1]) : quad_q[1];
        sin_s    = quad_q[1];
        cos_s    = quad_q[0] ^ quad_q[1];
        idx5_n   = (exp_q == -18'sd1) ? ({1'b0, sh_q[62:59]} + 5'd1) : {1'b0, sh_q[62:59]};

        sig_top5_only = (st_q == S_DISPATCH) || (st_q == S_SPEC_ACT) ||
                        ((st_q == S_SPEC_NORM) && (sub_step_q == 2'd1));
        sig_zero      = ((st_q == S_DISPATCH) || (st_q == S_SPEC_ACT)) && small_zero_c;
        sig_top5      = (st_q == S_SPEC_NORM)
                        ? ((exp_q == -18'sd1 && idx5_n == 5'd16) ? 5'b10000 : {1'b1, idx5_n[3:0]})
                        : small_top5_c;
        pack_sgn      = sgn_q;
        pack_exp      = exp_q[14:0];

        sh_hi_op      = 3'd0;
        sh_lo_en      = 1'b0;
        sh_lo_sel     = 3'd0; // 0=opa, 1=alu_res, 2=shl1, 3=shr1, 4=shl4
        sh_shl1_in    = 1'b0;
        sh_shl4_in    = 4'd0;
        div_en        = 1'b0;
        div_src       = 2'd0; // 0=0, 1=opb[63:0], 2=alu_res[63:0], 3=shl1

        case (st_q)
            S_PREP: begin
                if (!sub_wait_q) begin
                    sh_lo_en = 1'b1; sh_lo_sel = 3'd0;
                    div_en   = 1'b1; div_src   = (op_q == TOP_FBLD) ? 2'd0 : 2'd1;
                end
            end
            S_DISPATCH: begin
                if ((op_q <= TOP_FPREM1) && any_nan_q) begin
                    t_opa_nan = 1'b1;
                end else if (disp_act == 2'd0) begin
                    if (op_q == TOP_F2XM1 && opa_ge_16379_q) begin
                        t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                        pack_exp = small_exp_c; pack_sgn = opa[79];
                    end else if (op_q == TOP_FPREM || op_q == TOP_FPREM1) begin
                        sh_hi_op = 3'd1; sh_lo_en = 1'b1; sh_lo_sel = 3'd0;
                        div_en   = 1'b1; div_src  = 2'd1;
                    end else if (op_q == TOP_FBLD) begin
                        sh_hi_op = 3'd3; sh_lo_en = 1'b1; sh_lo_sel = 3'd0;
                        div_en   = 1'b1; div_src  = 2'd0;
                    end else if (op_q == TOP_FBSTP) begin
                        sh_hi_op = 3'd1; sh_lo_en = 1'b1; sh_lo_sel = 3'd1;
                        div_en   = 1'b1; div_src  = 2'd1;
                    end
                end
            end

            S_DONE_ROM: if (sub_wait_q) begin
                if (rom_to_b_q) begin t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1; end
                else            begin t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1; end
            end

            S_RD_A: if (sub_wait_q) begin
                t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
            end
            S_RD_B: begin
                t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1;
            end

            S_EXEC: begin
                if (u_op == U_MOV) begin
                    t_opa_hdr_we = 1'b1;
                    pack_sgn     = (u_arg[2:0] == 3'd1) ? (~opa[79]) : (u_arg[2:0] == 3'd3) ? sign_y_q : opa[79];
                    pack_exp     = (u_arg[2:0] == 3'd2 || u_arg[2:0] == 3'd4)
                                   ? ((in_cls_a == CLS_ZERO) ? 15'd0 :
                                      (u_arg[2:0] == 3'd2) ? (opa[78:64] + 15'd1) : (opa[78:64] - 15'd4))
                                   : opa[78:64];
                end else if (u_op == U_SPEC && u_arg[3:0] == 4'd0) begin
                    sh_hi_op = 3'd1; sh_lo_en = 1'b1; sh_lo_sel = 3'd1;
                end
            end

            S_HORN_LD: if (sub_wait_q) begin
                t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1;
            end
            S_HORN_MUL: if (sub_step_q == 2'd1) begin
                t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
            end
            S_HORN_MUL_W: if (mul_hi_done) begin
                t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
            end
            S_HORN_ADD: begin
                t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1;
            end
            S_HORN_ADD_W: if (add_done && (horn_idx_q != horn_stop_q)) begin
                t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1;
            end

            S_TRED_LD: if (sub_wait_q) begin
                t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1;
            end
            S_TRED_MUL: if (sub_wait_q && raw_mul_done && sub_step_q == 2'd0) begin
                sh_lo_en = 1'b1; sh_lo_sel = 3'd1;
            end
            S_TRED_ADD: begin
                if (sub_step_q == 2'd1) begin
                    if (cnt_q[1:0] == 2'd0)      begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
                    else if (cnt_q[1:0] == 2'd1) begin div_en = 1'b1; div_src = 2'd2; t_opb_sig_we = 1'b1; end
                end else begin
                    if (cnt_q[1:0] == 2'd0)      begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
                    else if (cnt_q[1:0] == 2'd1) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; t_opb_sig_we = 1'b1; end
                    else if (cnt_q[1:0] == 2'd2) t_opb_sig_we = 1'b1;
                    else                         begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
                end
            end
            S_TRED_SHL: begin
                if (sub_step_q == 2'd0) begin
                    if (cnt_q != 7'd0) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd2; end
                    else               t_opb_sig_we = 1'b1;
                end else if (cnt_q[1:0] == 2'd1) begin
                    t_opa_sig_we = 1'b1;
                end else if ((cnt_q[1:0] == 2'd2) && sub_wait_q && raw_mul_done) begin
                    if (sub_step_q != 2'd3) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
                    else                    begin div_en = 1'b1; div_src = 2'd2; end
                end else if (cnt_q[1:0] == 2'd3) begin
                    div_en = 1'b1; div_src = 2'd2;
                end
            end
            S_TRED_NEG: begin
                if (cnt_q[0] == 1'b0) begin div_en = 1'b1; div_src = 2'd2; end
                else                  begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
            end
            S_TRED_NORM: begin
                if (!sh_q[63] && (cnt_q != 7'd0)) begin
                    sh_lo_en = 1'b1; sh_lo_sel = 3'd2; sh_shl1_in = div_q[63];
                    div_en   = 1'b1; div_src   = 2'd3;
                end
            end
            S_TRED_W1: begin
                if (!sub_wait_q) begin
                    t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                    pack_exp     = sh_q[63] ? exp_q[14:0] : 15'd0;
                    pack_sgn     = (sub_step_q == 2'd2 && !sh_q[63]) ? 1'b0 : sgn_q;
                end else if (sub_step_q == 2'd0 && sh_q[63]) begin
                    sh_lo_en = 1'b1; sh_lo_sel = 3'd1;
                end
            end
            S_TRED_NLO: if (!sh_lo64_z && !sh_q[63]) begin
                sh_lo_en = 1'b1; sh_lo_sel = 3'd2;
            end

            S_SPEC_RD: if (sub_wait_q) begin
                if (sub_step_q == 2'd0) begin t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1; end
                else                    begin t_opb_hdr_we = 1'b1; t_opb_sig_we = 1'b1; end
            end

            S_SPEC_ACT: begin
                if (u_arg[3:0] == 4'd1) begin
                    t_opa_hdr_we = 1'b1;
                    pack_sgn     = opa[79] ^ ((op_q == TOP_FSIN) ? quad_q[1] : ~quad_q[1]);
                    pack_exp     = opa[78:64];
                end else if (u_arg[3:0] == 4'd2) begin
                    if (!sub_wait_q) begin
                        t_opa_hdr_we = 1'b1;
                        pack_sgn     = opa[79] ^ ((op_q == TOP_FCOS) ? cos_s : sin_s);
                        pack_exp     = opa[78:64];
                    end else begin
                        t_opb_hdr_we = 1'b1;
                        pack_sgn     = opb[79] ^ cos_s;
                        pack_exp     = opb[78:64];
                    end
                end else if (u_arg[3:0] == 4'd4 && opa_ge_16379_q) begin
                    t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                    pack_exp     = small_exp_c - 15'd3; pack_sgn = 1'b0;
                end else if (u_arg[3:0] == 4'd5) begin
                    sh_lo_en = 1'b1; sh_lo_sel = 3'd0;
                end
            end

            S_SPEC_NORM: begin
                case (sub_step_q)
                    2'd0: if (!sub_wait_q) begin
                        if (!sh_q[63]) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd2; end
                        else begin
                            t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                            pack_exp = 15'h3FFF; pack_sgn = 1'b0;
                        end
                    end
                    2'd1: if (!sub_wait_q) begin
                        t_opa_hdr_we  = 1'b1; t_opa_sig_we = 1'b1;
                        pack_exp      = (exp_q == -18'sd1 && idx5_n == 5'd16) ? 15'h4000 : 15'h3FFF;
                        pack_sgn      = 1'b0;
                    end
                    2'd2: if (!sub_wait_q) begin
                        t_opb_hdr_we = 1'b1;
                        pack_sgn     = opb[79]; pack_exp = exp_alu_res[14:0];
                    end else begin
                        sh_lo_en = 1'b1; sh_lo_sel = 3'd5;
                    end
                    default: if (!sub_wait_q) begin
                        if (!carry_q) begin
                            if (!sh_lo64_z && !sh_q[63]) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd2; end
                        end else begin
                            t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                            pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0;
                            pack_sgn = sh_q[63] ? sgn_q       : 1'b0;
                        end
                    end
                endcase
            end

            S_TAN_OR: if (!sub_wait_q && flag_q) begin
                t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
            end

            S_PREM_NORM: begin
                if (!sub_wait_q) begin
                    if (!sh_q[63])       begin sh_lo_en = 1'b1; sh_lo_sel = 3'd2; end
                    else if (!div_q[63]) begin div_en = 1'b1; div_src = 2'd3; end
                end
            end
            S_PREM_LOOP: begin
                if (sub_wait_q) begin
                    sh_hi_op = 3'd2; sh_lo_en = 1'b1; sh_lo_sel = 3'd2;
                end else if (!cnt_last_q) begin
                    sh_hi_op = alu_res[65] ? 3'd0 : 3'd2;
                    sh_lo_en = 1'b1; sh_lo_sel = 3'd2;
                end
            end
            S_PREM1_CHK: if (sub_step_q[0] || sub_wait_q) begin sh_lo_en = 1'b1; sh_lo_sel = 3'd1; end
            S_PREM_PACK: begin
                if (carry_q) begin
                    t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                    pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0; pack_sgn = sgn_q;
                end else if (!sh_lo65_z) begin
                    if (sh_q[64] || (exp_q < 18'sd1)) begin
                        sh_hi_op = 3'd1; sh_lo_en = 1'b1; sh_lo_sel = 3'd3;
                    end else if (!sh_q[63] && (exp_q > 18'sd1)) begin
                        sh_lo_en = 1'b1; sh_lo_sel = 3'd2;
                    end
                end
            end

            S_BCD_LOOP: begin
                if (op_q == TOP_FBLD) begin
                    if (!sub_wait_q) begin
                        if (sub_step_q == 2'd0) begin
                            div_en = 1'b1; div_src = 2'd2;
                        end else if (cnt_q == 7'd1) begin
                            sh_lo_en = 1'b1; sh_lo_sel = 3'd1;
                        end else begin
                            div_en   = 1'b1; div_src   = 2'd2;
                            sh_hi_op = 3'd4; sh_lo_en  = 1'b1; sh_lo_sel = 3'd4; sh_shl4_in = 4'd0;
                        end
                    end else if (sub_step_q == 2'd1) begin
                        t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                        pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0; pack_sgn = sgn_q;
                    end else if (!sh_lo64_z && !sh_q[63]) begin
                        sh_lo_en = 1'b1; sh_lo_sel = 3'd2;
                    end
                end else begin
                    if (cnt_q == 7'd0) begin
                        t_opa_hdr_we = 1'b1; t_opa_sig_we = 1'b1;
                        pack_exp = {7'd0, sh_q[71:64]}; pack_sgn = sgn_q;
                    end else if (horn_idx_q != 8'd0) begin
                        sh_hi_op = 3'd4; sh_lo_en = 1'b1; sh_lo_sel = 3'd4; sh_shl4_in = bcd_nib_adj;
                    end else begin
                        sh_hi_op = 3'd2; sh_lo_en = 1'b1; sh_lo_sel = 3'd2; sh_shl1_in = div_q[59];
                        div_en   = 1'b1; div_src  = 2'd3;
                    end
                end
            end

            default: ;
        endcase

        if (sig_zero)           pack_sig = 64'd0;
        else if (sig_top5_only) pack_sig = {sig_top5, 59'd0};
        else                    pack_sig = sh_q[63:0];

        case (t_wsel)
            2'd0:    t_wdata = {(st_q == S_TAN_OR) ? (sp_rdata[79] ^ tan_flip) : sp_rdata[79], sp_rdata[78:0]};
            2'd1:    t_wdata = {(st_q == S_DONE_ROM && flag_q && !rom_to_b_q) ? sgn_q : rom_data[79], rom_data[78:0]};
            2'd2:    t_wdata = rnd_fp80;
            default: t_wdata = {pack_sgn, pack_exp, pack_sig};
        endcase
    end

    // Reset-free datapath register updates (pure 4:1+CE on div_q)
    always_ff @(posedge clk_cpu) begin
        if (div_en) begin
            case (div_src)
                2'd0:    div_q <= 64'd0;
                2'd1:    div_q <= opb[63:0];
                2'd2:    div_q <= alu_res[63:0];
                default: div_q <= {div_q[62:0], 1'b0};
            endcase
        end
        if ((st_q == S_PREP && !sub_wait_q) || (st_q == S_SPEC_RD && sub_step_q == 2'd0)) begin
            k_mag_q        <= k_mag_next_c;
            opa_ge_16379_q <= (km_src_c[78:64] >= 15'd16379);
        end

        case (sh_hi_op)
            3'd1: sh_q[71:64] <= 8'd0;
            3'd2: sh_q[71:64] <= sh_q[70:63];
            3'd3: sh_q[71:64] <= opa[71:64];
            3'd4: sh_q[71:64] <= sh_q[67:60];
            default: begin
                if ((st_q == S_PREM_LOOP && !sub_wait_q && alu_res[65]) ||
                    (st_q == S_PREM1_CHK && (sub_step_q[0] || sub_wait_q)))
                    sh_q[64] <= alu_res[64];
            end
        endcase

        if (sh_prem_take_c) begin
            sh_q[63:0] <= alu_res[63:0];
        end else if (sh_lo_en) begin
            case (sh_lo_sel)
                3'd0:    sh_q[63:0] <= opa[63:0];
                3'd1:    sh_q[63:0] <= alu_res[63:0];
                3'd2:    sh_q[63:0] <= {sh_q[62:0], sh_shl1_in};
                3'd3:    sh_q[63:0] <= {sh_q[64], sh_q[63:1]};
                3'd5:    sh_q[63:0] <= {emag_w, 46'd0};
                default: sh_q[63:0] <= {sh_q[59:0], sh_shl4_in};
            endcase
        end
    end

endmodule
