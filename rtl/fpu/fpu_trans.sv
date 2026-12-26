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
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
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
    logic        twb_hold_q, done_pend_q, add_req_pend_q;
    logic        raw_t_opa_nan, raw_t_opa_hdr_we, raw_t_opa_sig_we, raw_t_opb_hdr_we, raw_t_opb_sig_we;
    logic [79:0] raw_t_wdata;
    logic        t_opa_nan_q, t_opa_hdr_we_q, t_opa_sig_we_q, t_opb_hdr_we_q, t_opb_sig_we_q;
    logic [79:0] t_wdata_q;
    wire         raw_twb_any = raw_t_opa_nan | raw_t_opa_hdr_we | raw_t_opa_sig_we |
                               raw_t_opb_hdr_we | raw_t_opb_sig_we;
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
        if (sp_we && !(DOS_ULTIMATE && twb_hold_q)) sp_ram[sp_waddr] <= sp_wdata;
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

    (* syn_encoding = "one-hot" *) tstate_e st_q;
    logic done_q;

    logic [3:0]         op_q;
    logic [23:0]        ir_q;
    logic [7:0]         rom_addr_q, dyn_rom_q, horn_stop_q;
    (* maxfan = 16 *) logic [7:0] horn_idx_q;
    (* maxfan = 16 *) logic       sub_wait_q;
    logic               carry_q, rom_to_b_q, cnt_last_q, b_ge_1e18_q, a_lt_pi4_q;
    fp_class_e          ca_q, cb_q;
    logic               any_nan_q, nan_ie_q, b_gt_a_q, a_one_q;
    logic [1:0]         quad_q;
    (* maxfan = 16 *) logic [1:0] sub_step_q;
    logic               sign_x_q, sign_y_q, swap_q, flag_q;
    (* maxfan = 16 *) logic [6:0] cnt_q;
    logic signed [17:0] exp_q, prem_eb_q;

    logic [193:0]       sh_q;
    logic [63:0]        div_q;
    logic [2:0]         prem_q3_q;
    logic               prem_c2_q, sgn_q;
    logic               prem_cmp_v_q, prem_ge_q, prem_neq_q;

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
    assign busy       = (st_q != S_IDLE) || done_q || (DOS_ULTIMATE && (twb_hold_q || done_pend_q));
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

    // Factored 65-bit shared ALU
    logic [1:0]  alu_asel, alu_bsel, alu_div_sh;
    logic        alu_b_mul_hi, alu_b_msb, alu_b_nib_en, alu_sub, alu_cin;
    logic [64:0] alu_div_a, alu_b;
    logic [64:0] alu_a;
    logic [64:0] alu_b_xor;
    logic [65:0] alu_res;

    always_comb begin
        alu_asel      = 2'd0;
        alu_bsel      = 2'd0;
        alu_div_sh    = 2'd0;
        alu_b_mul_hi  = 1'b0;
        alu_b_msb     = 1'b0;
        alu_b_nib_en  = 1'b0;
        alu_sub       = 1'b0;
        alu_cin       = 1'b0;

        case (st_q)
            S_TRED_MUL: begin
                alu_bsel = 2'd1; alu_b_mul_hi = 1'b1;
            end
            S_TRED_ADD: begin
                alu_asel = 2'd1;
                if (sub_step_q == 2'd1) begin
                    if (cnt_q[1:0] == 2'd0)      begin alu_bsel = 2'd1; alu_b_mul_hi = 1'b0; end
                    else if (cnt_q[1:0] == 2'd1) begin alu_bsel = 2'd1; alu_b_mul_hi = 1'b1; end
                    alu_cin = (cnt_q[1:0] != 2'd0) && carry_q;
                end else begin
                    if (cnt_q[1:0] == 2'd1)      begin alu_bsel = 2'd1; alu_b_mul_hi = 1'b0; end
                    else if (cnt_q[1:0] == 2'd2) begin alu_bsel = 2'd1; alu_b_mul_hi = 1'b1; end
                    alu_cin = (cnt_q[1:0] == 2'd2) && carry_q;
                end
            end
            S_TRED_NEG: begin
                if (!cnt_q[1]) begin
                    alu_bsel = 2'd2; alu_b_msb = 1'b1; alu_sub = 1'b1;
                    alu_cin  = (cnt_q[1:0] == 2'd0) ? 1'b1 : carry_q;
                end else begin
                    alu_asel = 2'd1;
                end
            end
            S_TRED_NORM: begin
                alu_asel = 2'd1; // alu_res[63:0] = sh_q[63:0] (saves LO64 into sh_q[191:128] on rotate)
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

        case (alu_bsel)
            2'd1:    alu_b = {1'b0, alu_b_mul_hi ? mul_raw_res[127:64] : mul_raw_res[63:0]};
            2'd2:    alu_b = {alu_b_msb, sh_q[63:0]};
            2'd3:    alu_b = {1'b0, div_q};
            default: alu_b = {61'd0, alu_b_nib_en ? sh_q[71:68] : 4'd0};
        endcase

        alu_b_xor = alu_sub ? (~alu_b) : alu_b;
        alu_res   = {1'b0, alu_a} + {1'b0, alu_b_xor} + {65'd0, alu_cin};
    end

    wire [65:0] prem_sub_c  = {1'b0, sh_q[64:0]} + {2'b01, ~div_q} + 66'd1;
    wire [65:0] prem_loop_r = DOS_ULTIMATE ? prem_sub_c : alu_res;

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
    logic [14:0] rsh_e_c, small_exp_c;
    logic [5:0]  x16_c, kt_c;
    logic [4:0]  k_mag_next_c, k_mag_q, small_top5_c;
    logic        opa_ge_16379_q;
    logic        small_zero_c;

    always_comb begin
        km_src_c     = (st_q == S_PREP) ? opa : sp_rdata;
        rsh_e_c      = (km_src_c[78:64] >= 15'd16383) ? 15'd0 : (15'd16383 - km_src_c[78:64]);
        x16_c        = {1'b0, km_src_c[63:59]} >> rsh_e_c[2:0];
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
            st_q           <= S_IDLE;
            done_q         <= 1'b0;
            twb_hold_q     <= 1'b0;
            done_pend_q    <= 1'b0;
            add_req_pend_q <= 1'b0;
            t_opa_nan_q    <= 1'b0;
            t_opa_hdr_we_q <= 1'b0;
            t_opa_sig_we_q <= 1'b0;
            t_opb_hdr_we_q <= 1'b0;
            t_opb_sig_we_q <= 1'b0;
            pc_q           <= 8'd0;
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
            prem_q3_q    <= 3'd0;
            prem_c2_q    <= 1'b0;
            prem_cmp_v_q <= 1'b0;
            prem_ge_q    <= 1'b0;
            prem_neq_q   <= 1'b0;
            sgn_q       <= 1'b0;
            has_res1_q  <= 1'b0;
            no_write_q  <= 1'b0;
            cc_we_q     <= 1'b0;
            cc_val_q    <= 4'd0;
            exc_q       <= '0;
            sp_raddr_q  <= 4'd0;
            add_sub_q   <= 1'b0;
            mul_raw_q   <= 1'b0;
        end else if (DOS_ULTIMATE && twb_hold_q) begin
            twb_hold_q     <= 1'b0;
            t_opa_nan_q    <= 1'b0;
            t_opa_hdr_we_q <= 1'b0;
            t_opa_sig_we_q <= 1'b0;
            t_opb_hdr_we_q <= 1'b0;
            t_opb_sig_we_q <= 1'b0;
            done_q         <= done_pend_q;
            done_pend_q    <= 1'b0;
            add_req_q      <= add_req_pend_q;
            add_req_pend_q <= 1'b0;
        end else begin
            logic fsm_done_v, fsm_add_req_v;
            fsm_done_v    = 1'b0;
            fsm_add_req_v = 1'b0;
            if (DOS_ULTIMATE && raw_twb_any) begin
                twb_hold_q     <= 1'b1;
                t_opa_nan_q    <= raw_t_opa_nan;
                t_opa_hdr_we_q <= raw_t_opa_hdr_we;
                t_opa_sig_we_q <= raw_t_opa_sig_we;
                t_opb_hdr_we_q <= raw_t_opb_hdr_we;
                t_opb_sig_we_q <= raw_t_opb_sig_we;
            end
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
                    logic [64:0] bcd_diff, pi4_diff;
                    bcd_diff    = {1'b0, opb[63:0]} - {1'b0, 64'd1000000000000000000};
                    pi4_diff    = {1'b0, opa[63:0]} - {1'b0, PI4_SIG};
                    b_ge_1e18_q <= ~bcd_diff[64];
                    a_lt_pi4_q  <= pi4_diff[64];
                    ca_q        <= in_cls_a;
                    cb_q        <= in_cls_b;
                    any_nan_q   <= in_any_nan;
                    nan_ie_q    <= in_nan_ie;
                    b_gt_a_q    <= in_b_gt_a;
                    a_one_q     <= in_a_is_one_mag;
                    st_q        <= S_DISPATCH;
                end

                S_DISPATCH: begin
                    if ((op_q <= TOP_FPREM1) && any_nan_q) begin
                        exc_q.ie   <= nan_ie_q;
                        fsm_done_v = 1'b1;
                        st_q       <= S_IDLE;
                    end else begin
                        case (op_q)
                            TOP_FSIN, TOP_FCOS, TOP_FSINCOS, TOP_FPTAN: begin
                                if (ca_q == CLS_INF) begin
                                    rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1; st_q <= S_DONE_ROM;
                                end else if (ca_q == CLS_ZERO) begin
                                    if (op_q == TOP_FCOS) begin
                                        rom_addr_q <= ROM_ONE; st_q <= S_DONE_ROM;
                                    end else if (op_q >= TOP_FSINCOS) begin
                                        rom_addr_q <= ROM_ONE; rom_to_b_q <= 1'b1; has_res1_q <= 1'b1; st_q <= S_DONE_ROM;
                                    end else begin
                                        done_q <= 1'b1; st_q <= S_IDLE;
                                    end
                                end else if (opa[78:64] >= 15'd16446) begin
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
                                if (cb_q == CLS_ZERO || ca_q == CLS_INF) begin
                                    sgn_q    <= opb[79]; flag_q <= 1'b1;
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    if ((ca_q == CLS_INF) && (cb_q == CLS_INF)) begin
                                        rom_addr_q <= opa[79] ? ROM_3PI4 : ROM_PI4; exc_q.pe <= 1'b1;
                                    end else begin
                                        rom_addr_q <= opa[79] ? ROM_PI : ROM_ZERO; exc_q.pe <= opa[79];
                                    end
                                    st_q <= S_DONE_ROM;
                                end else if (ca_q == CLS_ZERO || cb_q == CLS_INF) begin
                                    rom_addr_q <= ROM_PI2; sgn_q <= opb[79]; flag_q <= 1'b1;
                                    exc_q.pe <= 1'b1; exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    st_q <= S_DONE_ROM;
                                end else begin
                                    swap_q   <= b_gt_a_q;
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    exc_q.pe <= 1'b1;
                                    pc_q     <= 8'd50; st_q <= S_INIT_W1;
                                end
                            end

                            TOP_F2XM1: begin
                                if (ca_q == CLS_ZERO || (!opa[79] && a_one_q)) begin
                                    done_q <= 1'b1; st_q <= S_IDLE;
                                end else if (ca_q == CLS_INF) begin
                                    rom_addr_q <= opa[79] ? ROM_ONE : ROM_INF;
                                    sgn_q <= opa[79]; flag_q <= opa[79]; st_q <= S_DONE_ROM;
                                end else if (opa[79] && a_one_q) begin
                                    rom_addr_q <= ROM_HALF; sgn_q <= 1'b1; flag_q <= 1'b1; st_q <= S_DONE_ROM;
                                end else begin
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
                            end

                            TOP_FYL2X: begin
                                if (ca_q == CLS_ZERO) begin
                                    if (cb_q == CLS_ZERO) begin
                                        rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1;
                                    end else begin
                                        rom_addr_q <= ROM_INF; sgn_q <= ~opb[79]; flag_q <= 1'b1;
                                        exc_q.ze <= 1'b1; exc_q.de <= (cb_q == CLS_DENORM);
                                    end
                                    st_q <= S_DONE_ROM;
                                end else if (opa[79]) begin
                                    rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1;
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    st_q <= S_DONE_ROM;
                                end else if (ca_q == CLS_INF) begin
                                    if (cb_q == CLS_ZERO) begin
                                        rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1;
                                    end else begin
                                        rom_addr_q <= ROM_INF; sgn_q <= opb[79]; flag_q <= 1'b1;
                                        exc_q.de <= (cb_q == CLS_DENORM);
                                    end
                                    st_q <= S_DONE_ROM;
                                end else if (!opa[79] && a_one_q) begin
                                    if (cb_q == CLS_INF) begin
                                        rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1;
                                    end else begin
                                        rom_addr_q <= ROM_ZERO; sgn_q <= opb[79] ^ (rc == RC_RD); flag_q <= 1'b1;
                                        exc_q.de <= (cb_q == CLS_DENORM);
                                    end
                                    st_q <= S_DONE_ROM;
                                end else if (cb_q == CLS_ZERO || cb_q == CLS_INF) begin
                                    rom_addr_q <= (cb_q == CLS_INF) ? ROM_INF : ROM_ZERO;
                                    sgn_q <= opb[79] ^ (opa[78:64] < 15'h3FFF); flag_q <= 1'b1;
                                    exc_q.de <= (ca_q == CLS_DENORM); st_q <= S_DONE_ROM;
                                end else begin
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM); exc_q.pe <= 1'b1;
                                    flag_q <= 1'b0; pc_q <= 8'd100; st_q <= S_INIT_W1;
                                end
                            end

                            TOP_FYL2XP1: begin
                                if (ca_q == CLS_ZERO) begin
                                    if (cb_q == CLS_INF) begin
                                        rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1;
                                    end else begin
                                        rom_addr_q <= ROM_ZERO; sgn_q <= opa[79] ^ opb[79]; flag_q <= 1'b1;
                                        exc_q.de <= (cb_q == CLS_DENORM);
                                    end
                                    st_q <= S_DONE_ROM;
                                end else if (cb_q == CLS_ZERO || cb_q == CLS_INF) begin
                                    rom_addr_q <= (cb_q == CLS_INF) ? ROM_INF : ROM_ZERO;
                                    sgn_q <= opa[79] ^ opb[79]; flag_q <= 1'b1;
                                    exc_q.de <= (ca_q == CLS_DENORM); st_q <= S_DONE_ROM;
                                end else begin
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM); exc_q.pe <= 1'b1;
                                    flag_q   <= (opa[78:64] < 15'd16378);
                                    pc_q     <= (opa[78:64] < 15'd16378) ? 8'd107 : 8'd96;
                                    st_q     <= S_INIT_W1;
                                end
                            end

                            TOP_FPREM, TOP_FPREM1: begin
                                if ((ca_q == CLS_INF) || (cb_q == CLS_ZERO)) begin
                                    rom_addr_q <= ROM_QNAN; exc_q.ie <= 1'b1; st_q <= S_DONE_ROM;
                                end else if ((ca_q == CLS_ZERO) || (cb_q == CLS_INF)) begin
                                    exc_q.de <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    done_q <= 1'b1; st_q <= S_IDLE;
                                end else begin
                                    exc_q.de  <= (ca_q == CLS_DENORM) || (cb_q == CLS_DENORM);
                                    sgn_q     <= opa[79];
                                    exp_q     <= (ca_q == CLS_DENORM) ? 18'sd1 : {3'd0, opa[78:64]};
                                    prem_eb_q <= (cb_q == CLS_DENORM) ? 18'sd1 : {3'd0, opb[78:64]};
                                    prem_q3_q <= 3'd0;
                                    st_q      <= S_PREM_NORM;
                                end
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
                    else begin sub_wait_q <= 1'b0; fsm_done_v = 1'b1; st_q <= S_IDLE; end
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
                    fsm_add_req_v = 1'b1; add_sub_q <= 1'b0; st_q <= S_HORN_ADD_W;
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
                    carry_q <= alu_res[64];
                    if (cnt_q < 7'd2) begin
                        cnt_q <= cnt_q + 7'd1;
                    end else if (sub_step_q == 2'd1) begin
                        sub_step_q <= 2'd2; rom_addr_q <= ROM_INV_PI2_W2; st_q <= S_TRED_LD;
                    end else begin
                        logic [14:0] sh_t;
                        sh_t  = opa[78:64] - 15'd16382;
                        cnt_q <= {1'b0, sh_t[5:0]};
                        st_q  <= S_TRED_SHL;
                    end
                end

                S_TRED_SHL: begin
                    if (cnt_q != 7'd0) begin
                        cnt_q <= cnt_q - 7'd1;
                    end else begin
                        logic [1:0] q_fin;
                        logic       f_sgn;
                        q_fin = sh_q[191] ? (sh_q[193:192] + 2'd1) : sh_q[193:192];
                        f_sgn = sh_q[191];
                        if (sign_x_q) begin q_fin = 2'd0 - q_fin; f_sgn = ~f_sgn; end
                        quad_q <= q_fin; sgn_q <= f_sgn; exp_q <= 18'sd16382;
                        if (sh_q[191]) begin
                            cnt_q <= 7'd0; carry_q <= 1'b0; st_q <= S_TRED_NEG;
                        end else begin
                            if (DOS_ULTIMATE) cnt_q <= 7'd127;
                            st_q <= S_TRED_NORM;
                        end
                    end
                end

                S_TRED_NEG: begin
                    carry_q <= alu_res[64];
                    if (cnt_q < 7'd2) cnt_q <= cnt_q + 7'd1;
                    else begin
                        if (DOS_ULTIMATE) cnt_q <= 7'd127;
                        st_q <= S_TRED_NORM;
                    end
                end

                S_TRED_NORM: begin
                    if (DOS_ULTIMATE ? (sh_q[127] || (cnt_q == 7'd0))
                                     : (sh_q[127:0] == 128'd0 || sh_q[127])) begin
                        sub_step_q <= 2'd0; sub_wait_q <= 1'b0; st_q <= S_TRED_W1;
                    end else begin
                        exp_q <= exp_q - 18'sd1;
                        if (DOS_ULTIMATE) cnt_q <= cnt_q - 7'd1;
                    end
                end

                S_TRED_W1: begin
                    if (!sub_wait_q) begin
                        sub_wait_q <= 1'b1;
                    end else begin
                        sub_wait_q <= 1'b0;
                        if (sub_step_q == 2'd0) begin
                            if (!sh_q[63]) sub_step_q <= 2'd1;
                            else begin exp_q <= exp_q - 18'sd64; st_q <= S_TRED_NLO; end
                        end else begin
                            pc_q <= pc_q + 8'd1; st_q <= S_FETCH;
                        end
                    end
                end

                S_TRED_NLO: begin
                    if (sh_q[63:0] == 64'd0 || sh_q[63]) begin
                        sub_step_q <= 2'd2; sub_wait_q <= 1'b0; st_q <= S_TRED_W1;
                    end else begin
                        exp_q <= exp_q - 18'sd1;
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
                        4'd1: begin fsm_done_v = 1'b1; st_q <= S_IDLE; end
                        4'd2: begin
                            if (op_q == TOP_FSINCOS && !sub_wait_q) begin
                                sub_wait_q <= 1'b1;
                            end else begin
                                sub_wait_q <= 1'b0;
                                has_res1_q <= (op_q == TOP_FSINCOS);
                                fsm_done_v = 1'b1;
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
                            exp_q      <= (opa[78:64] == 15'd0) ? -18'sd16382 : ({3'd0, opa[78:64]} - 18'sd16383);
                            sub_step_q <= 2'd0; sub_wait_q <= 1'b0; st_q <= S_SPEC_NORM;
                        end
                        4'd6: st_q <= S_WR_LO;
                        4'd7: begin
                            if (opa[78:0] == 79'd0) begin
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
                                if (!sh_q[63]) exp_q <= exp_q - 18'sd1;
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
                                logic signed [17:0] ee;
                                ee         = {3'd0, opb[78:64]} - exp_q;
                                carry_q    <= (opb[78:0] == 79'd0) || (ee <= 18'sd0);
                                sgn_q      <= (exp_q != -18'sd1) && exp_q[17];
                                exp_q      <= 18'sd16400;
                                sub_wait_q <= 1'b1;
                            end else begin
                                carry_q <= 1'b0; sub_wait_q <= 1'b0; sub_step_q <= 2'd3;
                            end
                        end
                        default: begin
                            if (!sub_wait_q) begin
                                if (carry_q) begin
                                    carry_q <= 1'b0; sub_wait_q <= 1'b1;
                                end else if (sh_q[63:0] == 64'd0 || sh_q[63]) begin
                                    carry_q <= 1'b1;
                                end else begin
                                    exp_q <= exp_q - 18'sd1;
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
                    if (!sh_q[63])  exp_q     <= exp_q     - 18'sd1;
                    if (!div_q[63]) prem_eb_q <= prem_eb_q - 18'sd1;
                    if (sh_q[63] && div_q[63]) begin
                        logic signed [17:0] ediff;
                        ediff = exp_q - prem_eb_q;
                        if (ediff < 18'sd0) begin
                            prem_c2_q <= 1'b0;
                            if (DOS_ULTIMATE && (op_q == TOP_FPREM1) && (ediff == -18'sd1)) begin
                                if (!prem_cmp_v_q) begin
                                    prem_cmp_v_q <= 1'b1;
                                    prem_ge_q    <= alu_res[65];
                                    prem_neq_q   <= (sh_q[63:0] != div_q[63:0]);
                                end else begin
                                    prem_cmp_v_q <= 1'b0;
                                    if (prem_ge_q && prem_neq_q) begin
                                        sub_step_q <= 2'd1; sub_wait_q <= 1'b0;
                                        sgn_q <= ~sgn_q; prem_q3_q <= 3'd1; st_q <= S_PREM1_CHK;
                                    end else begin
                                        done_q <= 1'b1; st_q <= S_IDLE;
                                    end
                                end
                            end else if (!DOS_ULTIMATE && (op_q == TOP_FPREM1) && (ediff == -18'sd1) && alu_res[65] && (sh_q[63:0] != div_q[63:0])) begin
                                sub_step_q <= 2'd1; sub_wait_q <= 1'b0;
                                sgn_q <= ~sgn_q; prem_q3_q <= 3'd1; st_q <= S_PREM1_CHK;
                            end else begin
                                done_q <= 1'b1; st_q <= S_IDLE;
                            end
                        end else if (ediff >= 18'sd64) begin
                            prem_c2_q <= 1'b1; exp_q <= exp_q - 18'sd63; cnt_q <= 7'd64; cnt_last_q <= 1'b0; st_q <= S_PREM_LOOP;
                        end else begin
                            prem_c2_q <= 1'b0; exp_q <= prem_eb_q; cnt_q <= ediff[6:0] + 7'd1; cnt_last_q <= (ediff[6:0] == 7'd0); st_q <= S_PREM_LOOP;
                        end
                    end
                end

                S_PREM_LOOP: begin
                    prem_q3_q <= {prem_q3_q[1:0], prem_loop_r[65]};
                    if (cnt_last_q) begin
                        if ((op_q == TOP_FPREM1) && !prem_c2_q) begin
                            sub_step_q <= 2'd0; sub_wait_q <= 1'b0; prem_cmp_v_q <= 1'b0; st_q <= S_PREM1_CHK;
                        end else begin
                            carry_q <= 1'b0; st_q <= S_PREM_PACK;
                        end
                    end else begin
                        cnt_q      <= cnt_q - 7'd1;
                        cnt_last_q <= (cnt_q == 7'd2);
                    end
                end

                S_PREM1_CHK: begin
                    if (sub_step_q[0]) begin
                        carry_q <= 1'b0; st_q <= S_PREM_PACK;
                    end else if (!sub_wait_q) begin
                        if (DOS_ULTIMATE) begin
                            if (!prem_cmp_v_q) begin
                                prem_cmp_v_q <= 1'b1;
                                prem_ge_q    <= alu_res[65];
                                prem_neq_q   <= ({sh_q[63:0], 1'b0} != {1'b0, div_q[63:0]});
                            end else begin
                                prem_cmp_v_q <= 1'b0;
                                if (prem_ge_q && (prem_neq_q || prem_q3_q[0])) begin
                                    sub_wait_q <= 1'b1;
                                    sgn_q      <= ~sgn_q;
                                    prem_q3_q  <= prem_q3_q + 3'd1;
                                end else begin
                                    carry_q <= 1'b0; st_q <= S_PREM_PACK;
                                end
                            end
                        end else if (alu_res[65] && (({sh_q[63:0], 1'b0} != {1'b0, div_q[63:0]}) || prem_q3_q[0])) begin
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
                    if (carry_q)                             begin fsm_done_v = 1'b1; st_q <= S_IDLE; end
                    else if (sh_q[64:0] == 65'd0)            begin carry_q <= 1'b1; end
                    else if (sh_q[64] || (exp_q < 18'sd1))   begin exp_q <= exp_q + 18'sd1; end
                    else if (!sh_q[63] && (exp_q > 18'sd1))  begin exp_q <= exp_q - 18'sd1; end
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
                                fsm_done_v = 1'b1; st_q <= S_IDLE;
                            end else if (sh_q[63:0] == 64'd0 || sh_q[63]) begin
                                sub_step_q <= 2'd1;
                            end else begin
                                exp_q <= exp_q - 18'sd1;
                            end
                        end
                    end else begin
                        if (cnt_q == 7'd0) begin
                            fsm_done_v = 1'b1; st_q <= S_IDLE;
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
            if (DOS_ULTIMATE && raw_twb_any) begin
                done_pend_q    <= fsm_done_v;
                add_req_pend_q <= fsm_add_req_v;
            end else begin
                if (fsm_done_v)    done_q    <= 1'b1;
                if (fsm_add_req_v) add_req_q <= 1'b1;
            end
        end
    end

    // Factored narrow datapath muxes with single shared 80-bit t_wdata 4:1 mux
    logic [1:0]  t_wsel, div_sel;
    logic [2:0]  sh_hi_op, sh_lo_op;
    logic        sig_zero, sig_top5_only, sh_shl1_in;
    logic [4:0]  sig_top5;
    logic [3:0]  bcd_nib_adj, sh_shl4_in;
    logic        pack_sgn;
    logic [14:0] pack_exp;
    logic [63:0] pack_sig, div_next;

    assign bcd_nib_adj = (sh_q[71:68] >= 4'd5) ? (sh_q[71:68] + 4'd3) : sh_q[71:68];

    // Pure 1-LUT one-hot decode of t_wsel (zero sub_wait_q or case-override cones)
    always_comb begin
        if ((st_q == S_HORN_MUL_W) || (st_q == S_HORN_ADD_W))
            t_wsel = 2'd2;
        else if ((st_q == S_DONE_ROM) || (st_q == S_HORN_LD) || (st_q == S_HORN_ADD) ||
                 (st_q == S_TRED_LD) || ((st_q == S_RD_A) && (u_op == U_LDROM)))
            t_wsel = 2'd1;
        else if ((st_q == S_RD_B) || (st_q == S_SPEC_RD) || (st_q == S_TAN_OR) ||
                 (st_q == S_RD_A) || (st_q == S_HORN_MUL))
            t_wsel = 2'd0;
        else
            t_wsel = 2'd3;
    end

    always_comb begin
        logic        tan_flip, cos_s, sin_s, sh_z64;
        logic [4:0]  idx5_n;
        logic [17:0] ee_sub;

        raw_t_opa_nan    = 1'b0;
        raw_t_opa_hdr_we = 1'b0;
        raw_t_opa_sig_we = 1'b0;
        raw_t_opb_hdr_we = 1'b0;
        raw_t_opb_sig_we = 1'b0;
        tan_flip = (sub_step_q >= 2'd2 && quad_q[0]) ? (~quad_q[1]) : quad_q[1];
        sin_s    = quad_q[1];
        cos_s    = quad_q[0] ^ quad_q[1];
        sh_z64   = (sh_q[63:0] == 64'd0);
        ee_sub   = {3'd0, opb[78:64]} - exp_q;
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
        sh_lo_op      = 3'd0;
        sh_shl1_in    = 1'b0;
        sh_shl4_in    = 4'd0;
        div_sel       = 2'd0;

        case (st_q)
            S_DISPATCH: begin
                if ((op_q <= TOP_FPREM1) && any_nan_q) begin
                    raw_t_opa_nan = 1'b1;
                end else if (op_q == TOP_F2XM1 && !(ca_q == CLS_ZERO || ca_q == CLS_INF || a_one_q || !opa_ge_16379_q)) begin
                    raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                    pack_exp = small_exp_c; pack_sgn = opa[79];
                end else if ((op_q == TOP_FPREM || op_q == TOP_FPREM1) && !(ca_q == CLS_INF || cb_q == CLS_ZERO || ca_q == CLS_ZERO || cb_q == CLS_INF)) begin
                    sh_hi_op = 3'd1; sh_lo_op = 3'd4; div_sel = 2'd1;
                end else if (op_q == TOP_FBLD) begin
                    sh_hi_op = 3'd4; sh_lo_op = 3'd4; div_sel = 2'd1;
                end else if (op_q == TOP_FBSTP) begin
                    sh_hi_op = 3'd1; sh_lo_op = 3'd1; div_sel = 2'd1;
                end
            end

            S_DONE_ROM: if (sub_wait_q) begin
                if (rom_to_b_q) begin raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1; end
                else            begin raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1; end
            end

            S_RD_A: if (sub_wait_q) begin
                raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
            end
            S_RD_B: begin
                raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1;
            end

            S_EXEC: begin
                if (u_op == U_MOV) begin
                    raw_t_opa_hdr_we = 1'b1;
                    pack_sgn     = (u_arg[2:0] == 3'd1) ? (~opa[79]) : (u_arg[2:0] == 3'd3) ? sign_y_q : opa[79];
                    pack_exp     = (u_arg[2:0] == 3'd2 || u_arg[2:0] == 3'd4)
                                   ? ((in_cls_a == CLS_ZERO) ? 15'd0 :
                                      (u_arg[2:0] == 3'd2) ? (opa[78:64] + 15'd1) : (opa[78:64] - 15'd4))
                                   : opa[78:64];
                end else if (u_op == U_SPEC && u_arg[3:0] == 4'd0) begin
                    sh_hi_op = 3'd1; sh_lo_op = 3'd1;
                end
            end

            S_HORN_LD: if (sub_wait_q) begin
                raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1;
            end
            S_HORN_MUL: if (sub_step_q == 2'd1) begin
                raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
            end
            S_HORN_MUL_W: if (mul_hi_done) begin
                raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
            end
            S_HORN_ADD: begin
                raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1;
            end
            S_HORN_ADD_W: if (add_done && (horn_idx_q != horn_stop_q)) begin
                raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1;
            end

            S_TRED_LD: if (sub_wait_q) begin
                raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1;
            end
            S_TRED_MUL: if (sub_wait_q && raw_mul_done && sub_step_q == 2'd0) begin
                sh_hi_op = 3'd1; sh_lo_op = 3'd5;
            end
            S_TRED_ADD: begin sh_hi_op = 3'd3; sh_lo_op = 3'd3; end
            S_TRED_SHL: begin
                if (cnt_q != 7'd0) begin sh_hi_op = 3'd2; sh_lo_op = 3'd2; end
                else               begin sh_hi_op = 3'd3; sh_lo_op = 3'd3; end
            end
            S_TRED_NEG: begin sh_hi_op = 3'd3; sh_lo_op = 3'd3; end
            S_TRED_NORM: begin
                if (sh_q[127])                                                     begin sh_hi_op = 3'd3; sh_lo_op = 3'd3; end
                else if (DOS_ULTIMATE ? (cnt_q != 7'd0) : (sh_q[127:0] != 128'd0)) begin sh_hi_op = 3'd2; sh_lo_op = 3'd2; end
            end
            S_TRED_W1: begin
                if (!sub_wait_q) begin
                    raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                    pack_exp     = sh_q[63] ? exp_q[14:0] : 15'd0;
                    pack_sgn     = (sub_step_q == 2'd2 && !sh_q[63]) ? 1'b0 : sgn_q;
                    if (sub_step_q == 2'd0 && sh_q[63]) sh_hi_op = 3'd3;
                end else if (sub_step_q == 2'd0 && sh_q[63]) begin
                    sh_lo_op = 3'd3;
                end
            end
            S_TRED_NLO: if (!sh_z64 && !sh_q[63]) sh_lo_op = 3'd2;

            S_SPEC_RD: if (sub_wait_q) begin
                if (sub_step_q == 2'd0) begin raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1; end
                else                    begin raw_t_opb_hdr_we = 1'b1; raw_t_opb_sig_we = 1'b1; end
            end

            S_SPEC_ACT: begin
                if (u_arg[3:0] == 4'd1) begin
                    raw_t_opa_hdr_we = 1'b1;
                    pack_sgn     = opa[79] ^ ((op_q == TOP_FSIN) ? quad_q[1] : ~quad_q[1]);
                    pack_exp     = opa[78:64];
                end else if (u_arg[3:0] == 4'd2) begin
                    if (!sub_wait_q) begin
                        raw_t_opa_hdr_we = 1'b1;
                        pack_sgn     = opa[79] ^ ((op_q == TOP_FCOS) ? cos_s : sin_s);
                        pack_exp     = opa[78:64];
                    end else begin
                        raw_t_opb_hdr_we = 1'b1;
                        pack_sgn     = opb[79] ^ cos_s;
                        pack_exp     = opb[78:64];
                    end
                end else if (u_arg[3:0] == 4'd4 && opa_ge_16379_q) begin
                    raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                    pack_exp     = small_exp_c - 15'd3; pack_sgn = 1'b0;
                end else if (u_arg[3:0] == 4'd5) begin
                    sh_lo_op = 3'd4;
                end
            end

            S_SPEC_NORM: begin
                case (sub_step_q)
                    2'd0: if (!sub_wait_q) begin
                        if (!sh_q[63]) sh_lo_op = 3'd2;
                        else begin
                            raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                            pack_exp = 15'h3FFF; pack_sgn = 1'b0;
                        end
                    end
                    2'd1: if (!sub_wait_q) begin
                        raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                        pack_exp      = (exp_q == -18'sd1 && idx5_n == 5'd16) ? 15'h4000 : 15'h3FFF;
                        pack_sgn      = 1'b0;
                    end
                    2'd2: if (!sub_wait_q) begin
                        raw_t_opb_hdr_we = 1'b1;
                        pack_sgn     = opb[79]; pack_exp = ee_sub[14:0];
                        sh_lo_op     = 3'd7;
                    end
                    default: if (!sub_wait_q) begin
                        if (!carry_q) begin
                            if (!sh_z64 && !sh_q[63]) sh_lo_op = 3'd2;
                        end else begin
                            raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                            pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0;
                            pack_sgn = sh_q[63] ? sgn_q       : 1'b0;
                        end
                    end
                endcase
            end

            S_TAN_OR: if (!sub_wait_q && flag_q) begin
                raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
            end

            S_PREM_NORM: begin
                if (!sh_q[63])  sh_lo_op = 3'd2;
                if (!div_q[63]) div_sel  = 2'd3;
            end
            S_PREM_LOOP: begin
                if (cnt_last_q) sh_lo_op = prem_loop_r[65] ? 3'd5 : 3'd0;
                else            sh_lo_op = prem_loop_r[65] ? 3'd5 : 3'd2;
            end
            S_PREM1_CHK: if (sub_step_q[0] || sub_wait_q) sh_lo_op = 3'd5;
            S_PREM_PACK: begin
                if (carry_q) begin
                    raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                    pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0; pack_sgn = sgn_q;
                end else if (sh_q[64:0] != 65'd0) begin
                    if (sh_q[64] || (exp_q < 18'sd1)) begin
                        sh_hi_op = 3'd1; sh_lo_op = 3'd6;
                    end else if (!sh_q[63] && (exp_q > 18'sd1)) begin
                        sh_lo_op = 3'd2;
                    end
                end
            end

            S_BCD_LOOP: begin
                if (op_q == TOP_FBLD) begin
                    if (!sub_wait_q) begin
                        if (sub_step_q == 2'd0) begin
                            div_sel = 2'd2;
                        end else if (cnt_q == 7'd1) begin
                            sh_lo_op = 3'd5;
                        end else begin
                            div_sel = 2'd2; sh_hi_op = 3'd5; sh_lo_op = 3'd7; sh_shl4_in = 4'd0;
                        end
                    end else if (sub_step_q == 2'd1) begin
                        raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                        pack_exp = sh_q[63] ? exp_q[14:0] : 15'd0; pack_sgn = sgn_q;
                    end else if (!sh_z64 && !sh_q[63]) begin
                        sh_lo_op = 3'd2;
                    end
                end else begin
                    if (cnt_q == 7'd0) begin
                        raw_t_opa_hdr_we = 1'b1; raw_t_opa_sig_we = 1'b1;
                        pack_exp = {7'd0, sh_q[71:64]}; pack_sgn = sgn_q;
                    end else if (horn_idx_q != 8'd0) begin
                        sh_hi_op = 3'd5; sh_lo_op = 3'd7; sh_shl4_in = bcd_nib_adj;
                    end else begin
                        sh_hi_op = 3'd2; sh_lo_op = 3'd2; sh_shl1_in = div_q[59]; div_sel = 2'd3;
                    end
                end
            end

            default: ;
        endcase

        if (sig_zero)           pack_sig = 64'd0;
        else if (sig_top5_only) pack_sig = {sig_top5, 59'd0};
        else                    pack_sig = sh_q[63:0];

        case (t_wsel)
            2'd0:    raw_t_wdata = {(st_q == S_TAN_OR) ? (sp_rdata[79] ^ tan_flip) : sp_rdata[79], sp_rdata[78:0]};
            2'd1:    raw_t_wdata = {(st_q == S_DONE_ROM && flag_q && !rom_to_b_q) ? sgn_q : rom_data[79], rom_data[78:0]};
            2'd2:    raw_t_wdata = rnd_fp80;
            default: raw_t_wdata = {pack_sgn, pack_exp, pack_sig};
        endcase

        case (div_sel)
            2'd1:    div_next = (op_q == TOP_FBLD) ? 64'd0 : opb[63:0];
            2'd2:    div_next = alu_res[63:0];
            2'd3:    div_next = {div_q[62:0], 1'b0};
            default: div_next = div_q;
        endcase
    end

    assign t_opa_nan    = DOS_ULTIMATE ? t_opa_nan_q    : raw_t_opa_nan;
    assign t_opa_hdr_we = DOS_ULTIMATE ? t_opa_hdr_we_q : raw_t_opa_hdr_we;
    assign t_opa_sig_we = DOS_ULTIMATE ? t_opa_sig_we_q : raw_t_opa_sig_we;
    assign t_opb_hdr_we = DOS_ULTIMATE ? t_opb_hdr_we_q : raw_t_opb_hdr_we;
    assign t_opb_sig_we = DOS_ULTIMATE ? t_opb_sig_we_q : raw_t_opb_sig_we;
    assign t_wdata      = DOS_ULTIMATE ? t_wdata_q      : raw_t_wdata;

    // Reset-free datapath register updates
    always_ff @(posedge clk_cpu) begin
        if (DOS_ULTIMATE && !twb_hold_q && raw_twb_any)
            t_wdata_q <= raw_t_wdata;

        if (!(DOS_ULTIMATE && twb_hold_q)) begin
            div_q <= div_next;
            if ((st_q == S_PREP) || (st_q == S_SPEC_RD && sub_step_q == 2'd0)) begin
                k_mag_q        <= k_mag_next_c;
                opa_ge_16379_q <= (km_src_c[78:64] >= 15'd16379);
            end

            case (sh_hi_op)
                3'd1: sh_q[193:64] <= 130'd0;
                3'd2: sh_q[193:64] <= sh_q[192:63];
                3'd3: sh_q[193:64] <= {2'b00, alu_res[63:0], sh_q[191:128]};
                3'd4: sh_q[193:64] <= {122'd0, opa[71:64]};
                3'd5: sh_q[193:64] <= {122'd0, sh_q[67:60]};
                default: begin
                    if (st_q == S_PREM_LOOP)
                        sh_q[64] <= cnt_last_q ? (prem_loop_r[65] ? prem_loop_r[64] : sh_q[64]) :
                                                 (prem_loop_r[65] ? prem_loop_r[63] : sh_q[63]);
                    else if (st_q == S_PREM1_CHK && (sub_step_q[0] || sub_wait_q))
                        sh_q[64] <= alu_res[64];
                end
            endcase

            case (sh_lo_op)
                3'd1: sh_q[63:0] <= 64'd0;
                3'd2: sh_q[63:0] <= {sh_q[62:0], sh_shl1_in};
                3'd3: sh_q[63:0] <= sh_q[127:64];
                3'd4: sh_q[63:0] <= opa[63:0];
                3'd5: sh_q[63:0] <= (st_q == S_PREM_LOOP) ? (cnt_last_q ? prem_loop_r[63:0] : {prem_loop_r[62:0], 1'b0})
                                                          : alu_res[63:0];
                3'd6: sh_q[63:0] <= {sh_q[64], sh_q[63:1]};
                3'd7: begin
                    logic [17:0] emag;
                    emag       = (exp_q == -18'sd1) ? 18'd0 : (exp_q[17] ? (18'd0 - exp_q) : exp_q);
                    sh_q[63:0] <= (st_q == S_SPEC_NORM) ? {emag, 46'd0} : {sh_q[59:0], sh_shl4_in};
                end
                default: ;
            endcase
        end
    end

endmodule
