// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Reset-free synchronous M10K microcode ROM (256 x 24-bit = 1 M10K block)
// for x87 transcendentals (FSIN/FCOS/FSINCOS/FPTAN/FPATAN/F2XM1/FYL2X/FYL2XP1).
// Instruction format: {uop[3:0], dst[3:0], sa[3:0], sb[3:0], arg[7:0]}.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_trans_ucode
(
    input  logic        clk_cpu,
    input  logic [7:0]  pc,
    output logic [23:0] inst
);

    // Micro-opcodes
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

    // Scratchpad register indices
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
    localparam logic [3:0] RRES  = 4'd11;
    localparam logic [3:0] RZERO = 4'd13;
    localparam logic [3:0] RONE  = 4'd14;
    localparam logic [3:0] RTWO  = 4'd15;

    // ROM addresses (matching fpu_trans_rom.sv)
    localparam logic [7:0] C_SIN_BASE  = 8'd0;
    localparam logic [7:0] C_COS_BASE  = 8'd9;
    localparam logic [7:0] C_ATAN_BASE = 8'd18;
    localparam logic [7:0] C_EXP_BASE  = 8'd35;
    localparam logic [7:0] C_LOG_BASE  = 8'd44;
    localparam logic [7:0] C_PI2_HI    = 8'd49;
    localparam logic [7:0] C_PI2_LO    = 8'd50;
    localparam logic [7:0] C_PI        = 8'd52;
    localparam logic [7:0] C_LN2       = 8'd53;
    localparam logic [7:0] C_2LOG2E    = 8'd55;
    localparam logic [7:0] C_LN2_LO    = 8'd59;
    localparam logic [7:0] C_2LOG2E_LO = 8'd60;
    localparam logic [7:0] C_DYN_ROM   = 8'h80;

    (* romstyle = "M10K" *) logic [23:0] rom_q;

    always_ff @(posedge clk_cpu) begin
        case (pc)
            // TRIG: FSIN / FCOS / FSINCOS / FPTAN (PC 0..48)
            8'd0:   rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd0};               // TRIG_RED
            8'd1:   rom_q <= {U_JMP,   RZERO, 4'd5,  RT1,   8'd13};              // if RT1==0 -> R2
            8'd2:   rom_q <= {U_LDROM, RT2,   RZERO, RZERO, C_PI2_HI};
            8'd3:   rom_q <= {U_MUL,   RR,    RT1,   RT2,   8'd0};               // r_hi = f_hi*PI2_HI
            8'd4:   rom_q <= {U_LDROM, RACC,  RZERO, RZERO, C_PI2_LO};
            8'd5:   rom_q <= {U_MUL,   RT2,   RT1,   RACC,  8'd0};               // f_hi*PI2_LO
            8'd6:   rom_q <= {U_LDROM, RACC,  RZERO, RZERO, C_PI2_HI};
            8'd7:   rom_q <= {U_MUL,   RERR,  RERR,  RACC,  8'd0};               // f_lo*PI2_HI
            8'd8:   rom_q <= {U_ADD,   RT2,   RT2,   RERR,  8'd0};               // r_lo
            8'd9:   rom_q <= {U_MOV,   RT1,   RR,    RZERO, 8'd0};               // save old r_hi
            8'd10:  rom_q <= {U_ADD,   RR,    RR,    RT2,   8'd0};               // r_new = r_hi + r_lo
            8'd11:  rom_q <= {U_SUB,   RERR,  RR,    RT1,   8'd0};               // r_new - r_hi
            8'd12:  rom_q <= {U_SUB,   RERR,  RT2,   RERR,  8'd0};               // r_err = r_lo - (r_new-r_hi)
            // Direct entry for |x| < pi/4 (PC=13)
            8'd13:  rom_q <= {U_MUL,   RZ,    RR,    RR,    8'd0};               // z = r^2
            8'd14:  rom_q <= {U_JMP,   RZERO, 4'd7,  RZERO, 8'd24};              // if cos-only -> 24
            8'd15:  rom_q <= {U_HORN,  RACC,  RZ,    4'd8,  C_SIN_BASE};         // S(r^2)
            8'd16:  rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd17:  rom_q <= {U_MUL,   RACC,  RACC,  RR,    8'd0};
            8'd18:  rom_q <= {U_ADD,   RACC,  RACC,  RERR,  8'd0};
            8'd19:  rom_q <= {U_ADD,   RSIN,  RR,    RACC,  8'd0};               // sin(r)
            8'd20:  rom_q <= {U_JMP,   RZERO, 4'd8,  RZERO, 8'd48};              // if sin-only -> 48
            8'd21:  rom_q <= {U_SUB,   RT1,   RSIN,  RR,    8'd0};               // TwoSum sin_lo
            8'd22:  rom_q <= {U_SUB,   RULO,  RACC,  RT1,   8'd0};
            8'd23:  rom_q <= {U_JMP,   RZERO, 4'd0,  RZERO, 8'd24};
            8'd24:  rom_q <= {U_HORN,  RACC,  RZ,    4'd8,  C_COS_BASE};         // C(r^2)
            8'd25:  rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd26:  rom_q <= {U_JMP,   RZERO, 4'd5,  RERR,  8'd29};              // if r_err==0 -> 29
            8'd27:  rom_q <= {U_MUL,   RT1,   RERR,  RR,    8'd0};
            8'd28:  rom_q <= {U_SUB,   RACC,  RACC,  RT1,   8'd0};
            8'd29:  rom_q <= {U_ADD,   RCOS,  RONE,  RACC,  8'd0};               // cos(r)
            8'd30:  rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd2};               // TRIG_COS_FIN (done unless FPTAN)
            8'd31:  rom_q <= {U_SUB,   RT1,   RCOS,  RONE,  8'd0};               // TwoSum cos_lo
            8'd32:  rom_q <= {U_SUB,   RACC,  RACC,  RT1,   8'd0};
            8'd33:  rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd3};               // TRIG_TAN_ORIENT
            8'd34:  rom_q <= {U_DIV,   RR,    RT1,   RT2,   8'd0};               // q = num_hi/den_hi
            8'd35:  rom_q <= {U_MUL,   RSIN,  RR,    RT2,   8'h80 | {4'd0, RCOS}}; // P_hi, P_lo
            8'd36:  rom_q <= {U_SUB,   RACC,  RT1,   RSIN,  8'd0};
            8'd37:  rom_q <= {U_SUB,   RACC,  RACC,  RCOS,  8'd0};
            8'd38:  rom_q <= {U_MUL,   RSIN,  RR,    RZ,    8'd0};
            8'd39:  rom_q <= {U_SUB,   RSIN,  RERR,  RSIN,  8'd0};
            8'd40:  rom_q <= {U_ADD,   RACC,  RACC,  RSIN,  8'd0};
            8'd41:  rom_q <= {U_DIV,   RACC,  RACC,  RT2,   8'd0};
            8'd42:  rom_q <= {U_ADD,   RRES,  RR,    RACC,  8'd0};
            8'd43:  rom_q <= {U_DONE,  RRES,  RONE,  RZERO, 8'd1};               // FPTAN done (push 1.0)
            8'd48:  rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd1};               // TRIG_SIN_FIN

            // FPATAN (PC 50..74)
            8'd50:  rom_q <= {U_DIV,   RR,    RT1,   RT2,   8'd0};               // t = min/max
            8'd51:  rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd4};               // ATAN_PREP
            8'd52:  rom_q <= {U_JMP,   RZERO, 4'd2,  RZERO, 8'd58};              // if !flag_q -> 58
            8'd53:  rom_q <= {U_LDROM, RCOS,  RZERO, RZERO, C_DYN_ROM};          // atan(k/8)
            8'd54:  rom_q <= {U_SUB,   RSIN,  RR,    RT1,   8'd0};
            8'd55:  rom_q <= {U_MUL,   RT2,   RR,    RT1,   8'd0};
            8'd56:  rom_q <= {U_ADD,   RT2,   RONE,  RT2,   8'd0};
            8'd57:  rom_q <= {U_DIV,   RR,    RSIN,  RT2,   8'd0};
            8'd58:  rom_q <= {U_MUL,   RZ,    RR,    RR,    8'd0};
            8'd59:  rom_q <= {U_HORN,  RACC,  RZ,    4'd7,  C_ATAN_BASE};
            8'd60:  rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd61:  rom_q <= {U_MUL,   RACC,  RACC,  RR,    8'd0};
            8'd62:  rom_q <= {U_ADD,   RACC,  RR,    RACC,  8'd0};
            8'd63:  rom_q <= {U_JMP,   RZERO, 4'd2,  RZERO, 8'd65};
            8'd64:  rom_q <= {U_ADD,   RACC,  RCOS,  RACC,  8'd0};
            8'd65:  rom_q <= {U_JMP,   RZERO, 4'd9,  RZERO, 8'd70};              // if !swap_q -> 70
            8'd66:  rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_PI2_HI};
            8'd67:  rom_q <= {U_SUB,   RACC,  RT1,   RACC,  8'd0};
            8'd68:  rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_PI2_LO};
            8'd69:  rom_q <= {U_ADD,   RACC,  RACC,  RT1,   8'd0};
            8'd70:  rom_q <= {U_JMP,   RZERO, 4'd10, RZERO, 8'd73};              // if !sign_x_q -> 73
            8'd71:  rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_PI};
            8'd72:  rom_q <= {U_SUB,   RACC,  RT1,   RACC,  8'd0};
            8'd73:  rom_q <= {U_MOV,   RRES,  RACC,  RZERO, 8'd3};               // apply sign_y_q
            8'd74:  rom_q <= {U_DONE,  RRES,  RZERO, RZERO, 8'd0};

            // F2XM1 (PC 76..93)
            8'd76:  rom_q <= {U_LDROM, RCOS,  RZERO, RZERO, C_DYN_ROM};          // 2^(k/16) - 1
            8'd77:  rom_q <= {U_MOV,   RT1,   RT1,   RZERO, 8'd4};               // c_k = k/16
            8'd78:  rom_q <= {U_SUB,   RR,    RA,    RT1,   8'd0};               // r = x - c_k
            // Direct entry for |x| < 1/16 (PC=79)
            8'd79:  rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_LN2};
            8'd80:  rom_q <= {U_MUL,   RZ,    RR,    RT1,   8'd0};               // w_hi
            8'd81:  rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_LN2_LO};
            8'd82:  rom_q <= {U_MUL,   RERR,  RR,    RT1,   8'd0};               // w_lo
            8'd83:  rom_q <= {U_HORN,  RACC,  RZ,    4'd8,  C_EXP_BASE};
            8'd84:  rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd85:  rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd86:  rom_q <= {U_ADD,   RACC,  RACC,  RERR,  8'd0};
            8'd87:  rom_q <= {U_ADD,   RSIN,  RZ,    RACC,  8'd0};               // 2^r - 1
            8'd88:  rom_q <= {U_JMP,   RZERO, 4'd2,  RZERO, 8'd93};              // if !flag_q -> 93
            8'd89:  rom_q <= {U_ADD,   RT2,   RONE,  RCOS,  8'd0};               // 2^(k/16)
            8'd90:  rom_q <= {U_MUL,   RT2,   RT2,   RSIN,  8'd0};
            8'd91:  rom_q <= {U_ADD,   RRES,  RCOS,  RT2,   8'd0};
            8'd92:  rom_q <= {U_DONE,  RRES,  RZERO, RZERO, 8'd0};
            8'd93:  rom_q <= {U_DONE,  RSIN,  RZERO, RZERO, 8'd0};

            // FYL2X / FYL2XP1 (PC 96..148)
            // FYL2XP1 |x| >= 1/32 entry (PC=96)
            8'd96:  rom_q <= {U_ADD,   RT1,   RONE,  RA,    8'd0};               // s = 1 + x
            8'd97:  rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd7};               // LOG_P1_CHECK
            8'd98:  rom_q <= {U_SUB,   RERR,  RT1,   RONE,  8'd0};               // s - 1
            8'd99:  rom_q <= {U_SUB,   RERR,  RA,    RERR,  8'd0};               // err = x - (s-1)
            // FYL2X entry (PC=100)
            8'd100: rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd5};               // LOG_SETUP
            8'd101: rom_q <= {U_LDROM, RACC,  RZERO, RZERO, C_DYN_ROM};          // log2(c)
            8'd102: rom_q <= {U_SUB,   RSIN,  RR,    RT1,   8'd0};               // m - c
            8'd103: rom_q <= {U_JMP,   RZERO, 4'd5,  RERR,  8'd105};             // if err==0 -> 105
            8'd104: rom_q <= {U_ADD,   RSIN,  RSIN,  RERR,  8'd0};
            8'd105: rom_q <= {U_ADD,   RCOS,  RR,    RT1,   8'd0};               // m + c
            8'd106: rom_q <= {U_JMP,   RZERO, 4'd0,  RZERO, 8'd109};
            // FYL2XP1 |x| < 1/32 entry (PC=107)
            8'd107: rom_q <= {U_ADD,   RCOS,  RTWO,  RA,    8'd0};               // 2 + x
            8'd108: rom_q <= {U_MOV,   RSIN,  RA,    RZERO, 8'd0};               // num = x
            // Shared log core (PC=109)
            8'd109: rom_q <= {U_DIV,   RR,    RSIN,  RCOS,  8'd0};               // u = num/den
            8'd110: rom_q <= {U_SPEC,  RZERO, RZERO, RZERO, 8'd6};               // LOG_POST_DIV
            8'd111: rom_q <= {U_JMP,   RZERO, 4'd1,  RZERO, 8'd116};             // if flag_q -> 116
            8'd112: rom_q <= {U_MUL,   RT1,   RR,    RCOS,  8'h80 | {4'd0, RERR}}; // u*den hi/lo
            8'd113: rom_q <= {U_SUB,   RACC,  RSIN,  RT1,   8'd0};
            8'd114: rom_q <= {U_SUB,   RACC,  RACC,  RERR,  8'd0};
            8'd115: rom_q <= {U_JMP,   RZERO, 4'd0,  RZERO, 8'd120};
            8'd116: rom_q <= {U_MUL,   RT1,   RR,    RA,    8'd0};               // u*x
            8'd117: rom_q <= {U_MOV,   RERR,  RR,    RZERO, 8'd2};               // 2*u
            8'd118: rom_q <= {U_SUB,   RACC,  RSIN,  RERR,  8'd0};               // x - 2*u
            8'd119: rom_q <= {U_SUB,   RACC,  RACC,  RT1,   8'd0};               // (x-2u) - u*x
            8'd120: rom_q <= {U_DIV,   RERR,  RACC,  RCOS,  8'd0};               // u_lo
            8'd121: rom_q <= {U_MOV,   RSIN,  RULO,  RZERO, 8'd0};               // RSIN = log2(c)
            8'd122: rom_q <= {U_MOV,   RULO,  RERR,  RZERO, 8'd0};               // RULO = u_lo
            8'd123: rom_q <= {U_MUL,   RZ,    RR,    RR,    8'd0};               // u^2
            8'd124: rom_q <= {U_HORN,  RACC,  RZ,    4'd4,  C_LOG_BASE};         // atanh poly
            8'd125: rom_q <= {U_MUL,   RACC,  RACC,  RZ,    8'd0};
            8'd126: rom_q <= {U_MUL,   RACC,  RACC,  RR,    8'd0};
            8'd127: rom_q <= {U_ADD,   RULO,  RULO,  RACC,  8'd0};               // tail
            8'd128: rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_2LOG2E};
            8'd129: rom_q <= {U_MUL,   RACC,  RR,    RT1,   8'h80 | {4'd0, RERR}}; // u*2LOG2E hi/lo
            8'd130: rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_2LOG2E_LO};
            8'd131: rom_q <= {U_MUL,   RT1,   RR,    RT1,   8'd0};
            8'd132: rom_q <= {U_ADD,   RERR,  RERR,  RT1,   8'd0};
            8'd133: rom_q <= {U_LDROM, RT1,   RZERO, RZERO, C_2LOG2E};
            8'd134: rom_q <= {U_MUL,   RT1,   RULO,  RT1,   8'd0};
            8'd135: rom_q <= {U_ADD,   RERR,  RERR,  RT1,   8'd0};               // full log_lo
            8'd136: rom_q <= {U_JMP,   RZERO, 4'd6,  RSIN,  8'd139};             // if log2(c)!=0 -> 139
            8'd137: rom_q <= {U_JMP,   RZERO, 4'd6,  RT2,   8'd139};             // if e!=0 -> 139
            8'd138: rom_q <= {U_JMP,   RZERO, 4'd0,  RZERO, 8'd143};             // keep 126b into y*log
            8'd139: rom_q <= {U_ADD,   RACC,  RACC,  RERR,  8'd0};
            8'd140: rom_q <= {U_ADD,   RACC,  RACC,  RSIN,  8'd0};
            8'd141: rom_q <= {U_ADD,   RACC,  RACC,  RT2,   8'd0};
            8'd142: rom_q <= {U_MOV,   RERR,  RZERO, RZERO, 8'd0};
            8'd143: rom_q <= {U_MUL,   RACC,  RB,    RACC,  8'h80 | {4'd0, RT1}}; // R_hi, R_lo
            8'd144: rom_q <= {U_JMP,   RZERO, 4'd5,  RERR,  8'd148};             // if err==0 -> done
            8'd145: rom_q <= {U_MUL,   RERR,  RB,    RERR,  8'd0};               // y * log_lo
            8'd146: rom_q <= {U_ADD,   RERR,  RT1,   RERR,  8'd0};
            8'd147: rom_q <= {U_ADD,   RACC,  RACC,  RERR,  8'd0};
            8'd148: rom_q <= {U_DONE,  RACC,  RZERO, RZERO, 8'd0};

            default: rom_q <= {U_DONE, RRES,  RZERO, RZERO, 8'd0};
        endcase
    end

    assign inst = rom_q;

endmodule
