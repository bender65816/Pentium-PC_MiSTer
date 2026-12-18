// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// P55C integer core <-> 80-bit x87 FPU / 64-bit MMX coprocessor contract.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192)
//            and Intel Architecture MMX Technology Programmer's Manual (243007).

package p55c_fpu_mmx_pkg;

    typedef enum logic [1:0] {
        FPU_MEM_16 = 2'd0,
        FPU_MEM_32 = 2'd1,
        FPU_MEM_64 = 2'd2,
        FPU_MEM_80 = 2'd3
    } fpu_mem_sz_e;

    typedef struct packed {
        logic        valid;
        logic        is_mmx;        // 1 = 0F 60..7F / EMMS, 0 = D8..DF / FWAIT
        logic        is_fwait;      // 1 = 9B FWAIT/WAIT synchronization
        logic [2:0]  esc_op;        // Low 3 bits of D8..DF escape opcode
        logic [7:0]  modrm;         // Instruction ModR/M byte
        logic [7:0]  mmx_op;        // Second opcode byte for 0F xx MMX
        logic        has_mem;       // 1 = memory operand (mod != 2'b11)
        fpu_mem_sz_e mem_sz;        // Memory operand width (16/32/64/80b)
        logic [79:0] mem_rdata;     // Memory read operand payload
        logic [31:0] gpr_rdata;     // 32-bit GPR source (MOVD mm, r32)
        logic [7:0]  imm8;          // Immediate shift count (0F 71/72/73)
        logic        cr0_em;        // CR0.EM (bit 2)
        logic        cr0_ts;        // CR0.TS (bit 3)
        logic        cr0_mp;        // CR0.MP (bit 1)
        logic        cr0_ne;        // CR0.NE (bit 5)
        logic        ignne_n;       // Active-low IGNNE# pin
        logic        fninit_rst;    // Hardware reset/INIT to x87 default state
        logic        flush;         // Pipeline flush on branch/exception
        logic        env_mode_32;   // 1 = 32-bit env (28B/108B), 0 = 16-bit (14B/94B)
        logic        env_prot_mode; // 1 = protected-mode env format, 0 = real/V86
        logic [31:0] fip;           // Last non-control x87 instruction offset
        logic [15:0] fcs;           // Last non-control x87 instruction selector
        logic [31:0] fdp;           // Last non-control x87 data operand offset
        logic [15:0] fds;           // Last non-control x87 data operand selector
        // Multi-word FSAVE/FRSTOR/FSTENV/FLDENV 32-bit transfer stream (0..26)
        logic        env_rd_valid;
        logic        env_wr_valid;
        logic [4:0]  env_idx;
        logic [31:0] env_wdata;
    } fpu_cmd_t;

    typedef struct packed {
        logic        ready;
        logic        busy;
        logic        fwait_stall;
        logic        wb_valid;
        logic        wb_mem_we;
        fpu_mem_sz_e wb_mem_sz;
        logic [79:0] wb_wdata;
        logic        wb_gpr_we;
        logic [31:0] wb_gpr_wdata;
        logic        wb_cc_we;
        logic [3:0]  wb_c3c2c1c0;
        logic [31:0] env_rdata;
        logic        ferr_n;        // Active-low legacy x87 error (IRQ13 when CR0.NE=0)
        logic        fault_ud;      // #UD (vector 6)
        logic        fault_nm;      // #NM (vector 7)
        logic        fault_mf;      // #MF (vector 16, when CR0.NE=1)
    } fpu_rsp_t;

    localparam fpu_cmd_t FPU_CMD_IDLE = '0;

    function automatic fpu_rsp_t fpu_rsp_idle();
        fpu_rsp_t r;
        r        = '0;
        r.ready  = 1'b1;
        r.ferr_n = 1'b1;
        return r;
    endfunction

endpackage
