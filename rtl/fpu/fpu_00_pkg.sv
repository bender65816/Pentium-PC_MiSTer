// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Internal types, constants, and compact helper functions for 80-bit x87 FPU & 64-bit MMX.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192)
//            and Intel Architecture MMX Technology Programmer's Manual (243007).

package fpu_00_pkg;

    // Canonical x87 80-bit constants (Intel 241428 Table 4-3 / Section 4.8)
    localparam logic [79:0] FP80_POS_ZERO  = 80'h0000_0000000000000000;
    localparam logic [79:0] FP80_NEG_ZERO  = 80'h8000_0000000000000000;
    localparam logic [79:0] FP80_POS_ONE   = 80'h3FFF_8000000000000000;
    localparam logic [79:0] FP80_NEG_ONE   = 80'hBFFF_8000000000000000;
    localparam logic [79:0] FP80_POS_INF   = 80'h7FFF_8000000000000000;
    localparam logic [79:0] FP80_NEG_INF   = 80'hFFFF_8000000000000000;
    localparam logic [79:0] FP80_QNAN_IND  = 80'hFFFF_C000000000000000;

    // 7 x87 FLD constant values (nearest-even 80-bit; RC-adjusted in controller)
    localparam logic [79:0] FP80_L2T       = 80'h4000_D49A784BCD1B8AFE;
    localparam logic [79:0] FP80_L2E       = 80'h3FFF_B8AA3B295C17F0BC;
    localparam logic [79:0] FP80_PI        = 80'h4000_C90FDAA22168C235;
    localparam logic [79:0] FP80_LG2       = 80'h3FFD_9A209A84FBCFF799;
    localparam logic [79:0] FP80_LN2       = 80'h3FFE_B17217F7D1CF79AC;

    // FTW 2-bit tag encodings
    localparam logic [1:0] TAG_VALID   = 2'b00;
    localparam logic [1:0] TAG_ZERO    = 2'b01;
    localparam logic [1:0] TAG_SPECIAL = 2'b10;
    localparam logic [1:0] TAG_EMPTY   = 2'b11;

    // Rounding modes (FCW.RC [11:10])
    localparam logic [1:0] RC_RN = 2'b00;
    localparam logic [1:0] RC_RD = 2'b01;
    localparam logic [1:0] RC_RU = 2'b10;
    localparam logic [1:0] RC_RZ = 2'b11;

    // Precision control (FCW.PC [9:8])
    localparam logic [1:0] PC_24 = 2'b00;
    localparam logic [1:0] PC_53 = 2'b10;
    localparam logic [1:0] PC_64 = 2'b11;

    // Format mode for fpu_round
    localparam logic [1:0] FMT_EXT80 = 2'd0;
    localparam logic [1:0] FMT_SGL32 = 2'd1;
    localparam logic [1:0] FMT_DBL64 = 2'd2;
    localparam logic [1:0] FMT_RINT  = 2'd3; // Integer round mode

    // Operand class
    typedef enum logic [2:0] {
        CLS_ZERO   = 3'd0,
        CLS_NORMAL = 3'd1,
        CLS_DENORM = 3'd2,
        CLS_INF    = 3'd3,
        CLS_QNAN   = 3'd4,
        CLS_SNAN   = 3'd5,
        CLS_UNSUP  = 3'd6
    } fp_class_e;

    // Exception flags packed as {PE, UE, OE, ZE, DE, IE}
    typedef struct packed {
        logic pe;
        logic ue;
        logic oe;
        logic ze;
        logic de;
        logic ie;
    } fp_exc_t;

    // Compact 95-bit normalized pre-rounding struct:
    // When is_nan==1, NaN payload is carried directly in {sign, exp[14:0], sig[63:0]}.
    typedef struct packed {
        logic               sign;
        logic signed [17:0] exp;   // Biased 80-bit exponent (normal: 1..32766)
        logic [63:0]        sig;   // Normalized significand (bit 63 = 1 unless zero)
        logic               g;
        logic               r;
        logic               s;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        fp_exc_t            exc;
    } fp_preround_t;

    function automatic fp_preround_t fp_pre_nan(input logic [79:0] nv, input logic ie_f);
        fp_preround_t p;
        p        = '0;
        p.is_nan = 1'b1;
        p.sign   = nv[79];
        p.exp    = {3'd0, nv[78:64]};
        p.sig    = nv[63:0];
        p.exc.ie = ie_f;
        return p;
    endfunction

    function automatic fp_class_e fp80_classify(input logic [79:0] v);
        logic [14:0] e;
        logic [63:0] m;
        e = v[78:64];
        m = v[63:0];
        if (e == 15'h0000) begin
            if (m == 64'd0)            return CLS_ZERO;
            else                       return CLS_DENORM;
        end else if (e == 15'h7FFF) begin
            if (!m[63])                return CLS_UNSUP;
            else if (m[62:0] == 63'd0) return CLS_INF;
            else if (m[62])            return CLS_QNAN;
            else                       return CLS_SNAN;
        end else begin
            if (!m[63])                return CLS_UNSUP;
            else                       return CLS_NORMAL;
        end
    endfunction

    function automatic logic [1:0] fp80_tag(input logic [79:0] v);
        fp_class_e c;
        c = fp80_classify(v);
        case (c)
            CLS_NORMAL: return TAG_VALID;
            CLS_ZERO:   return TAG_ZERO;
            default:    return TAG_SPECIAL;
        endcase
    endfunction

    // Intel 241428 Table 4-7 NaN propagation (binary ops: a = ST(0)/dst, b = src)
    function automatic logic [79:0] fp80_nan_prop(
        input logic [79:0] a,
        input fp_class_e   ca,
        input logic [79:0] b,
        input fp_class_e   cb,
        output logic       ie_out
    );
        logic a_nan, b_nan;
        logic [79:0] qa, qb;
        a_nan  = (ca == CLS_QNAN) || (ca == CLS_SNAN);
        b_nan  = (cb == CLS_QNAN) || (cb == CLS_SNAN);
        ie_out = (ca == CLS_SNAN) || (cb == CLS_SNAN) || (ca == CLS_UNSUP) || (cb == CLS_UNSUP);
        if ((ca == CLS_UNSUP) || (cb == CLS_UNSUP)) begin
            return FP80_QNAN_IND;
        end
        qa = {a[79:63], 1'b1, a[61:0]};
        qb = {b[79:63], 1'b1, b[61:0]};
        if (a_nan && b_nan) begin
            if (a[62:0] > b[62:0])      return qa;
            else if (b[62:0] > a[62:0]) return qb;
            else                        return qa;
        end else if (a_nan) begin
            return qa;
        end else begin
            return qb;
        end
    endfunction

    // Leading-zero counter for 64-bit unsigned value (returns 0..64)
    function automatic logic [6:0] clz64(input logic [63:0] x);
        logic [6:0]  n;
        logic [31:0] v32;
        logic [15:0] v16;
        logic [7:0]  v8;
        logic [3:0]  v4;
        n   = 7'd0;
        v32 = 32'd0;
        v16 = 16'd0;
        v8  = 8'd0;
        v4  = 4'd0;
        if (x == 64'd0) begin
            n = 7'd64;
        end else begin
            if (x[63:32] == 32'd0)   begin n[5] = 1'b1; v32 = x[31:0];   end else v32 = x[63:32];
            if (v32[31:16] == 16'd0) begin n[4] = 1'b1; v16 = v32[15:0]; end else v16 = v32[31:16];
            if (v16[15:8] == 8'd0)   begin n[3] = 1'b1; v8  = v16[7:0];  end else v8  = v16[15:8];
            if (v8[7:4] == 4'd0)     begin n[2] = 1'b1; v4  = v8[3:0];   end else v4  = v8[7:4];
            if (v4[3:2] == 2'd0)     begin n[1] = 1'b1; n[0] = ~v4[1];   end else n[0] = ~v4[3];
        end
        return n;
    endfunction

    // Single-shifter logarithmic 67-bit right shift with parallel octet sticky OR in bit [0]
    function automatic logic [66:0] rshift67_sticky(input logic [66:0] v, input logic [6:0] sh);
        logic [71:0] v_pad;
        logic [66:0] d;
        logic [8:0]  oct_nz;
        logic [7:0]  lo_mask, b_oct, b_mask;
        logic        st;
        v_pad = {5'd0, v};
        for (int k = 0; k < 9; k = k + 1) begin
            oct_nz[k] = |v_pad[8*k +: 8];
        end
        case (sh[5:3])
            3'd0: begin lo_mask = 8'h00; b_oct = v_pad[7:0];   end
            3'd1: begin lo_mask = 8'h01; b_oct = v_pad[15:8];  end
            3'd2: begin lo_mask = 8'h03; b_oct = v_pad[23:16]; end
            3'd3: begin lo_mask = 8'h07; b_oct = v_pad[31:24]; end
            3'd4: begin lo_mask = 8'h0F; b_oct = v_pad[39:32]; end
            3'd5: begin lo_mask = 8'h1F; b_oct = v_pad[47:40]; end
            3'd6: begin lo_mask = 8'h3F; b_oct = v_pad[55:48]; end
            3'd7: begin lo_mask = 8'h7F; b_oct = v_pad[63:56]; end
        endcase
        case (sh[2:0])
            3'd0: b_mask = 8'h01;
            3'd1: b_mask = 8'h03;
            3'd2: b_mask = 8'h07;
            3'd3: b_mask = 8'h0F;
            3'd4: b_mask = 8'h1F;
            3'd5: b_mask = 8'h3F;
            3'd6: b_mask = 8'h7F;
            3'd7: b_mask = 8'hFF;
        endcase
        if (sh[6]) begin
            if (|sh[5:3])
                st = |oct_nz;
            else
                st = (|oct_nz[7:0]) | (|(v_pad[71:64] & b_mask));
            d = (|sh[5:3]) ? 67'd0 : ({64'd0, v[66:64]} >> sh[2:0]);
        end else begin
            st = (|(oct_nz[7:0] & lo_mask)) | (|(b_oct & b_mask));
            d  = v >> sh[5:0];
        end
        return {d[66:1], st};
    endfunction

endpackage
