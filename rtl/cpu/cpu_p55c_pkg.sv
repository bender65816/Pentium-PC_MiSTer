// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Internal types, pipeline structs, micro-op encoding, and architectural constants
// for the Intel Pentium MMX (P55C) 8-stage integer core.
// Reference: Intel Pentium Processor Family Developer's Manual (241428 / 243192).

package cpu_p55c_pkg;

    // P55C identification and control register masks (Intel 243192).
    localparam logic [31:0] P55C_CPUID_EAX1    = 32'h0000_0543; // Family 5 Model 4 Stepping 3
    localparam logic [31:0] P55C_CPUID_EDX1    = 32'h0080_01BF; // FPU,VME,DE,PSE,TSC,MSR,MCE,CX8,MMX
    localparam logic [31:0] P55C_CR4_MASK      = 32'h0000_015F; // VME,PVI,TSD,DE,PSE,MCE,PCE
    localparam logic [31:0] P55C_CR0_RESET     = 32'h6000_0010; // CD=1, NW=1, ET=1
    localparam logic [31:0] P55C_SMM_REV_ID    = 32'h0002_0000; // SMM Rev 0 + SMBASE reloc + I/O restart
    localparam logic [31:0] P55C_SMBASE_RESET  = 32'h0003_0000;

    // Architectural exception vectors (Intel 243192 Ch. 5).
    localparam logic [7:0] EXC_DE  = 8'd0;
    localparam logic [7:0] EXC_DB  = 8'd1;
    localparam logic [7:0] EXC_NMI = 8'd2;
    localparam logic [7:0] EXC_BP  = 8'd3;
    localparam logic [7:0] EXC_OF  = 8'd4;
    localparam logic [7:0] EXC_BR  = 8'd5;
    localparam logic [7:0] EXC_UD  = 8'd6;
    localparam logic [7:0] EXC_NM  = 8'd7;
    localparam logic [7:0] EXC_DF  = 8'd8;
    localparam logic [7:0] EXC_TS  = 8'd10;
    localparam logic [7:0] EXC_NP  = 8'd11;
    localparam logic [7:0] EXC_SS  = 8'd12;
    localparam logic [7:0] EXC_GP  = 8'd13;
    localparam logic [7:0] EXC_PF  = 8'd14;
    localparam logic [7:0] EXC_MF  = 8'd16;
    localparam logic [7:0] EXC_AC  = 8'd17;
    localparam logic [7:0] EXC_MC  = 8'd18;

    // Segment register indices.
    localparam logic [2:0] SEG_ES   = 3'd0;
    localparam logic [2:0] SEG_CS   = 3'd1;
    localparam logic [2:0] SEG_SS   = 3'd2;
    localparam logic [2:0] SEG_DS   = 3'd3;
    localparam logic [2:0] SEG_FS   = 3'd4;
    localparam logic [2:0] SEG_GS   = 3'd5;
    localparam logic [2:0] SEG_LDTR = 3'd6;
    localparam logic [2:0] SEG_TR   = 3'd7;

    // EFLAGS bit positions.
    localparam int FL_CF   = 0;
    localparam int FL_PF   = 2;
    localparam int FL_AF   = 4;
    localparam int FL_ZF   = 6;
    localparam int FL_SF   = 7;
    localparam int FL_TF   = 8;
    localparam int FL_IF   = 9;
    localparam int FL_DF   = 10;
    localparam int FL_OF   = 11;
    localparam int FL_NT   = 14;
    localparam int FL_RF   = 16;
    localparam int FL_VM   = 17;
    localparam int FL_AC   = 18;
    localparam int FL_VIF  = 19;
    localparam int FL_VIP  = 20;
    localparam int FL_ID   = 21;

    // Segment descriptor cache entry.
    typedef struct packed {
        logic [15:0] sel;
        logic [31:0] base;
        logic [31:0] limit;    // Byte-granular effective limit
        logic [7:0]  ar;       // Access rights byte (P, DPL[1:0], S, Type[3:0])
        logic        d_b;      // Default operand size / Big stack
        logic        g;        // Granularity
        logic        usable;   // 1 = valid/present for access
    } seg_desc_t;

    // Operand / memory size encoding.
    typedef enum logic [1:0] {
        OSZ_8  = 2'd0,
        OSZ_16 = 2'd1,
        OSZ_32 = 2'd2,
        OSZ_64 = 2'd3
    } op_sz_e;

    // Register selector space for micro-ops (5 bits).
    localparam logic [4:0] R_EAX      = 5'd0;
    localparam logic [4:0] R_ECX      = 5'd1;
    localparam logic [4:0] R_EDX      = 5'd2;
    localparam logic [4:0] R_EBX      = 5'd3;
    localparam logic [4:0] R_ESP      = 5'd4;
    localparam logic [4:0] R_EBP      = 5'd5;
    localparam logic [4:0] R_ESI      = 5'd6;
    localparam logic [4:0] R_EDI      = 5'd7;
    localparam logic [4:0] R_T0       = 5'd8;
    localparam logic [4:0] R_T1       = 5'd9;
    localparam logic [4:0] R_T2       = 5'd10;
    localparam logic [4:0] R_T3       = 5'd11;
    localparam logic [4:0] R_T4       = 5'd12;
    localparam logic [4:0] R_T5       = 5'd13;
    localparam logic [4:0] R_T6       = 5'd14;
    localparam logic [4:0] R_T7       = 5'd15;
    localparam logic [4:0] R_ZERO     = 5'd16;
    localparam logic [4:0] R_INST_REG = 5'd17;
    localparam logic [4:0] R_INST_RM  = 5'd18;
    localparam logic [4:0] R_INST_IMM = 5'd19;
    localparam logic [4:0] R_EIP      = 5'd20;
    localparam logic [4:0] R_NEXT_EIP = 5'd21;
    localparam logic [4:0] R_EA       = 5'd22;
    localparam logic [4:0] R_MEM      = 5'd23;
    localparam logic [4:0] R_UIMM     = 5'd24;
    localparam logic [4:0] R_EFLAGS   = 5'd25;
    localparam logic [4:0] R_SEG_SEL  = 5'd26;
    localparam logic [4:0] R_SEG_BASE = 5'd27;
    localparam logic [4:0] R_SEG_LIM  = 5'd28;
    localparam logic [4:0] R_SEG_AR   = 5'd29;
    localparam logic [4:0] R_SYS      = 5'd30;
    localparam logic [4:0] R_NONE     = 5'd31;

    // ALU / Execution operation codes (6 bits).
    typedef enum logic [5:0] {
        ALU_NOP      = 6'd0,
        ALU_PASS_A   = 6'd1,
        ALU_PASS_B   = 6'd2,
        ALU_ADD      = 6'd3,
        ALU_OR       = 6'd4,
        ALU_ADC      = 6'd5,
        ALU_SBB      = 6'd6,
        ALU_AND      = 6'd7,
        ALU_SUB      = 6'd8,
        ALU_XOR      = 6'd9,
        ALU_CMP      = 6'd10,
        ALU_TEST     = 6'd11,
        ALU_INC      = 6'd12,
        ALU_DEC      = 6'd13,
        ALU_NEG      = 6'd14,
        ALU_NOT      = 6'd15,
        ALU_ROL      = 6'd16,
        ALU_ROR      = 6'd17,
        ALU_RCL      = 6'd18,
        ALU_RCR      = 6'd19,
        ALU_SHL      = 6'd20,
        ALU_SHR      = 6'd21,
        ALU_SAR      = 6'd22,
        ALU_SHLD     = 6'd23,
        ALU_SHRD     = 6'd24,
        ALU_BT       = 6'd25,
        ALU_BTS      = 6'd26,
        ALU_BTR      = 6'd27,
        ALU_BTC      = 6'd28,
        ALU_BSF      = 6'd29,
        ALU_BSR      = 6'd30,
        ALU_BSWAP    = 6'd31,
        ALU_MOVZX8   = 6'd32,
        ALU_MOVZX16  = 6'd33,
        ALU_MOVSX8   = 6'd34,
        ALU_MOVSX16  = 6'd35,
        ALU_SETCC    = 6'd36,
        ALU_DAA      = 6'd37,
        ALU_DAS      = 6'd38,
        ALU_AAA      = 6'd39,
        ALU_AAS      = 6'd40,
        ALU_MUL_U    = 6'd41,
        ALU_MUL_S    = 6'd42,
        ALU_DIV_U    = 6'd43,
        ALU_DIV_S    = 6'd44,
        ALU_FLAG_OP  = 6'd45, // CLC/STC/CMC/CLD/STD/CLI/STI/SAHF/LAHF/PUSHF/POPF
        ALU_CPUID    = 6'd46,
        ALU_RDTSC    = 6'd47,
        ALU_RDPMC    = 6'd48,
        ALU_RDMSR    = 6'd49,
        ALU_WRMSR    = 6'd50,
        ALU_SYS_RD   = 6'd51, // Read CRn/DRn/GDTR/IDTR/LDTR/TR/SMSW/SMBASE
        ALU_SYS_WR   = 6'd52, // Write CRn/DRn/GDTR/IDTR/LDTR/TR/LMSW/SMBASE
        ALU_SEG_LD   = 6'd53, // Protected/Real/V86 segment descriptor load & check
        ALU_DESC_CHK = 6'd54, // LAR/LSL/VERR/VERW/ARPL/gate check
        ALU_CACHE_OP = 6'd55, // INVD/WBINVD/INVLPG/HLT
        ALU_FPU_MMX  = 6'd56, // x87 FPU / MMX / FWAIT / FSAVE / FRSTOR
        ALU_SMM_OP   = 6'd57, // SMM entry / RSM state transition
        ALU_EXC_RAISE= 6'd58, // Raise architectural exception (vec in u_imm)
        ALU_STR_STEP = 6'd59, // Update ESI/EDI/ECX for string instructions
        ALU_CX8_CHK  = 6'd60, // CMPXCHG8B 64-bit compare + ZF update
        ALU_MUL_HI   = 6'd61, // Read high 32-bit result (EDX) from last MUL/DIV
        ALU_AAM      = 6'd62, // AAM (imm8)
        ALU_AAD      = 6'd63  // AAD (imm8)
    } alu_op_e;

    // Memory operation types (3 bits).
    typedef enum logic [2:0] {
        MEM_NONE    = 3'd0,
        MEM_RD_SEG  = 3'd1, // Segmented read (with limit/access check + DTLB)
        MEM_WR_SEG  = 3'd2, // Segmented write
        MEM_RD_LIN  = 3'd3, // Linear read (GDT/LDT/IDT/TSS, bypasses seg limit)
        MEM_WR_LIN  = 3'd4, // Linear write
        MEM_RD_PHYS = 3'd5, // Physical read (SMM state map, bypasses paging)
        MEM_WR_PHYS = 3'd6, // Physical write
        MEM_IO      = 3'd7  // Port I/O (aux_op[0]: 0=IN, 1=OUT)
    } mem_op_e;

    // AGU address generation modes (3 bits).
    typedef enum logic [2:0] {
        AGU_INST_EA = 3'd0, // ModR/M + SIB + disp
        AGU_A_IMM   = 3'd1, // src_a + sign_ext(u_imm)
        AGU_A_B     = 3'd2, // src_a + src_b
        AGU_PUSH    = 3'd3, // ESP - mem_bytes
        AGU_POP     = 3'd4, // ESP
        AGU_STR_SI  = 3'd5, // ESI (or SI)
        AGU_STR_DI  = 3'd6, // EDI (or DI)
        AGU_PORT    = 3'd7  // I/O port (DX or imm8)
    } agu_mode_e;

    // Branch / micro-branch modes (3 bits).
    typedef enum logic [2:0] {
        BR_NONE      = 3'd0,
        BR_UBR_ALW   = 3'd1, // Unconditional micro-branch to u_target
        BR_UBR_Z     = 3'd2, // Micro-branch if micro-ZF == 1
        BR_UBR_NZ    = 3'd3, // Micro-branch if micro-ZF == 0
        BR_ARCH_JMP  = 3'd4, // Unconditional architectural EIP redirect
        BR_ARCH_JCC  = 3'd5, // Conditional Jcc/LOOPcc redirect
        BR_ARCH_CALL = 3'd6, // Direct/indirect CALL redirect (push RAS)
        BR_ARCH_RET  = 3'd7  // RET redirect (pop RAS)
    } br_op_e;

    // 64-bit micro-op format (matches 2K x 64 M10K uROM word exactly).
    typedef struct packed {
        logic        u_end;      // [63]
        alu_op_e     alu_op;     // [62:57]
        logic [4:0]  dst;        // [56:52]
        logic [4:0]  src_a;      // [51:47]
        logic [4:0]  src_b;      // [46:42]
        logic [2:0]  seg_sel;    // [41:39]
        mem_op_e     mem_op;     // [38:36]
        logic [1:0]  sz_mode;    // [35:34] 0=inst_opsz, 1=8b, 2=16b, 3=32b
        logic [1:0]  flag_mode;  // [33:32] 0=none, 1=arch_flags, 2=uflags, 3=both
        br_op_e      br_op;      // [31:29]
        agu_mode_e   agu_mode;   // [28:26]
        logic [3:0]  aux_op;     // [25:22]
        logic [10:0] u_target;   // [21:11]
        logic [10:0] u_imm;      // [10:0]
    } uop_t;

    // System register indices for ALU_SYS_RD / ALU_SYS_WR (u_imm[4:0]).
    localparam logic [4:0] SYS_CR0          = 5'd0;
    localparam logic [4:0] SYS_CR2          = 5'd1;
    localparam logic [4:0] SYS_CR3          = 5'd2;
    localparam logic [4:0] SYS_CR4          = 5'd3;
    localparam logic [4:0] SYS_GDTR_BASE    = 5'd4;
    localparam logic [4:0] SYS_GDTR_LIM     = 5'd5;
    localparam logic [4:0] SYS_IDTR_BASE    = 5'd6;
    localparam logic [4:0] SYS_IDTR_LIM     = 5'd7;
    localparam logic [4:0] SYS_LDTR_SEL     = 5'd8;
    localparam logic [4:0] SYS_LDTR_BASE    = 5'd9;
    localparam logic [4:0] SYS_LDTR_LIM     = 5'd10;
    localparam logic [4:0] SYS_TR_SEL       = 5'd11;
    localparam logic [4:0] SYS_TR_BASE      = 5'd12;
    localparam logic [4:0] SYS_TR_LIM       = 5'd13;
    localparam logic [4:0] SYS_TR_AR        = 5'd14;
    localparam logic [4:0] SYS_SMBASE       = 5'd15;
    localparam logic [4:0] SYS_CPL          = 5'd16;
    localparam logic [4:0] SYS_EXC_VEC      = 5'd17;
    localparam logic [4:0] SYS_EXC_ERR      = 5'd18;
    localparam logic [4:0] SYS_EXC_HAS_ERR  = 5'd19;
    localparam logic [4:0] SYS_EXC_EIP      = 5'd20;
    localparam logic [4:0] SYS_EXC_IS_SW    = 5'd21;
    localparam logic [4:0] SYS_CR_BY_REG    = 5'd22;
    localparam logic [4:0] SYS_DR_BY_REG    = 5'd23;
    localparam logic [4:0] SYS_DR6          = 5'd24;
    localparam logic [4:0] SYS_DR7          = 5'd25;
    localparam logic [4:0] SYS_SMM_HALT     = 5'd26;
    localparam logic [4:0] SYS_IO_RESTART   = 5'd27;
    localparam logic [4:0] SYS_SMM_REV      = 5'd28;
    localparam logic [4:0] SYS_MODE_FLAGS   = 5'd29;
    localparam logic [4:0] SYS_SMSW_LMSW    = 5'd30;
    localparam logic [4:0] SYS_INST_META    = 5'd31;

    // ALU_SEG_LD subcodes (aux_op[3:0]).
    localparam logic [3:0] SEGLD_REAL       = 4'd0;
    localparam logic [3:0] SEGLD_DESC_ADDR  = 4'd1;
    localparam logic [3:0] SEGLD_DATA       = 4'd2;
    localparam logic [3:0] SEGLD_CODE       = 4'd3;
    localparam logic [3:0] SEGLD_LDTR       = 4'd4;
    localparam logic [3:0] SEGLD_TR         = 4'd5;
    localparam logic [3:0] SEGLD_IDT_GATE   = 4'd6;
    localparam logic [3:0] SEGLD_CALL_GATE  = 4'd7;
    localparam logic [3:0] SEGLD_HIDDEN_WR  = 4'd8;
    localparam logic [3:0] SEGLD_TSS_CHK    = 4'd9;
    localparam logic [3:0] SEGLD_IO_CHK     = 4'd10;
    localparam logic [3:0] SEGLD_IOBP_CHK   = 4'd11;
    localparam logic [3:0] SEGLD_VME_CHK    = 4'd12;
    localparam logic [3:0] SEGLD_RING_CHK   = 4'd13;
    localparam logic [3:0] SEGLD_RET_CS     = 4'd14;
    localparam logic [3:0] SEGLD_V86_SEG    = 4'd15;

    // Microcode ROM (2K x 64) fixed entry addresses (must match p55c_urom.sv).
    localparam logic [10:0] UROM_NOP           = 11'd0;
    localparam logic [10:0] UROM_RMW_ALU       = 11'd4;
    localparam logic [10:0] UROM_RMW_SHIFT     = 11'd12;
    localparam logic [10:0] UROM_XCHG_RM       = 11'd20;
    localparam logic [10:0] UROM_XCHG_RR       = 11'd28;
    localparam logic [10:0] UROM_XADD_RM       = 11'd36;
    localparam logic [10:0] UROM_XADD_RR       = 11'd44;
    localparam logic [10:0] UROM_CMPXCHG_RM    = 11'd52;
    localparam logic [10:0] UROM_CMPXCHG_RR    = 11'd64;
    localparam logic [10:0] UROM_CMPXCHG8B     = 11'd76;
    localparam logic [10:0] UROM_MUL1          = 11'd96;
    localparam logic [10:0] UROM_IMUL23        = 11'd112;
    localparam logic [10:0] UROM_DIV1          = 11'd124;
    localparam logic [10:0] UROM_PUSH_MEM      = 11'd140;
    localparam logic [10:0] UROM_POP_MEM       = 11'd148;
    localparam logic [10:0] UROM_PUSH_SEG      = 11'd156;
    localparam logic [10:0] UROM_POP_SEG       = 11'd164;
    localparam logic [10:0] UROM_MOV_TO_SEG    = 11'd176;
    localparam logic [10:0] UROM_LSEG          = 11'd192;
    localparam logic [10:0] UROM_PUSHA         = 11'd212;
    localparam logic [10:0] UROM_POPA          = 11'd228;
    localparam logic [10:0] UROM_ENTER         = 11'd244;
    localparam logic [10:0] UROM_LEAVE         = 11'd268;
    localparam logic [10:0] UROM_LOOP          = 11'd276;
    localparam logic [10:0] UROM_JCXZ          = 11'd288;
    localparam logic [10:0] UROM_CALL_RM       = 11'd296;
    localparam logic [10:0] UROM_JMP_RM        = 11'd304;
    localparam logic [10:0] UROM_STR_MOVS      = 11'd312;
    localparam logic [10:0] UROM_STR_STOS      = 11'd328;
    localparam logic [10:0] UROM_STR_LODS      = 11'd344;
    localparam logic [10:0] UROM_STR_CMPS      = 11'd360;
    localparam logic [10:0] UROM_STR_SCAS      = 11'd376;
    localparam logic [10:0] UROM_IO_IN         = 11'd392;
    localparam logic [10:0] UROM_IO_OUT        = 11'd412;
    localparam logic [10:0] UROM_STR_INS       = 11'd432;
    localparam logic [10:0] UROM_STR_OUTS      = 11'd456;
    localparam logic [10:0] UROM_XLAT          = 11'd480;
    localparam logic [10:0] UROM_BOUND         = 11'd488;
    localparam logic [10:0] UROM_PUSHF         = 11'd504;
    localparam logic [10:0] UROM_POPF          = 11'd512;
    localparam logic [10:0] UROM_SGDT_SIDT     = 11'd520;
    localparam logic [10:0] UROM_LGDT_LIDT     = 11'd536;
    localparam logic [10:0] UROM_LLDT_LTR      = 11'd556;
    localparam logic [10:0] UROM_LAR_LSL_VER   = 11'd584;
    localparam logic [10:0] UROM_ARPL          = 11'd616;
    localparam logic [10:0] UROM_FAR_JMP       = 11'd632;
    localparam logic [10:0] UROM_FAR_CALL      = 11'd704;
    localparam logic [10:0] UROM_FAR_RET       = 11'd800;
    localparam logic [10:0] UROM_INT_SW        = 11'd864;
    localparam logic [10:0] UROM_EXC_ENTRY     = 11'd928;
    localparam logic [10:0] UROM_IRET          = 11'd1056;
    localparam logic [10:0] UROM_TASK_SWITCH   = 11'd1184;
    localparam logic [10:0] UROM_SMM_ENTER     = 11'd1408;
    localparam logic [10:0] UROM_RSM           = 11'd1600;
    localparam logic [10:0] UROM_FPU_OP        = 11'd1800;
    localparam logic [10:0] UROM_FPU_ENV_SAVE  = 11'd1824;
    localparam logic [10:0] UROM_FPU_ENV_RSTOR = 11'd1856;
    localparam logic [10:0] UROM_EXC_UD        = 11'd1900;
    localparam logic [10:0] UROM_EXC_GP0       = 11'd1904;
    localparam logic [10:0] UROM_BT16_MEM      = 11'd1912;
    localparam logic [10:0] UROM_BT32_MEM      = 11'd1924;
    localparam logic [10:0] UROM_BTRMW16_MEM   = 11'd1936;
    localparam logic [10:0] UROM_BTRMW32_MEM   = 11'd1948;
    localparam logic [10:0] UROM_FPU_LD80      = 11'd1960;
    localparam logic [10:0] UROM_FPU_ST80      = 11'd1976;

    // Check valid P55C MSR indices (Intel 243192 Appendix B).
    function automatic logic p55c_msr_valid(input logic [31:0] ecx);
        if (ecx[31:5] != 27'd0) return 1'b0;
        case (ecx[4:0])
            5'h00, 5'h01, 5'h02,
            5'h04, 5'h05, 5'h06, 5'h07, 5'h08, 5'h09,
            5'h0B, 5'h0C, 5'h0D, 5'h0E,
            5'h10, 5'h11, 5'h12, 5'h13: return 1'b1;
            default: return 1'b0;
        endcase
    endfunction

    // Segment descriptor builder for real/SMM/reset modes.
    function automatic seg_desc_t make_real_seg(
        input logic [15:0] sel,
        input logic [31:0] base,
        input logic [31:0] limit,
        input logic [7:0]  ar,
        input logic        d_b
    );
        seg_desc_t d;
        d.sel    = sel;
        d.base   = base;
        d.limit  = limit;
        d.ar     = ar;
        d.d_b    = d_b;
        d.g      = (limit > 32'h000F_FFFF);
        d.usable = 1'b1;
        return d;
    endfunction

    // Decode 64-bit x86 GDT/LDT descriptor into seg_desc_t.
    function automatic seg_desc_t parse_x86_desc(input logic [15:0] sel, input logic [63:0] raw);
        seg_desc_t d;
        logic [19:0] lim20;
        d.sel    = sel;
        d.base   = {raw[63:56], raw[39:32], raw[31:16]};
        lim20    = {raw[51:48], raw[15:0]};
        d.g      = raw[55];
        d.limit  = raw[55] ? {lim20, 12'hFFF} : {12'd0, lim20};
        d.ar     = raw[47:40];
        d.d_b    = raw[54];
        d.usable = raw[47]; // Present bit
        return d;
    endfunction

    // Condition code evaluator (Intel 243192 tttn[3:0]).
    function automatic logic eval_cc(input logic [3:0] cc, input logic [31:0] fl);
        logic cf, pf, zf, sf, of, res;
        cf = fl[FL_CF];
        pf = fl[FL_PF];
        zf = fl[FL_ZF];
        sf = fl[FL_SF];
        of = fl[FL_OF];
        case (cc[3:1])
            3'd0: res = of;                 // O / NO
            3'd1: res = cf;                 // B / NB
            3'd2: res = zf;                 // E / NE
            3'd3: res = cf | zf;            // BE / A
            3'd4: res = sf;                 // S / NS
            3'd5: res = pf;                 // P / NP
            3'd6: res = sf ^ of;            // L / GE
            3'd7: res = zf | (sf ^ of);     // LE / G
        endcase
        return cc[0] ? ~res : res;
    endfunction

endpackage
