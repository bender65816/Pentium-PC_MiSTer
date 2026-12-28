#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Microcode assembler generating the 2K x 64 M10K uROM (rtl/cpu/p55c_urom.sv)
# for the Intel Pentium MMX (P55C) integer core.
# Reference: Intel Pentium Processor Family Developer's Manual (241428 / 243192).

import os

# Register selectors (5 bits)
R_EAX, R_ECX, R_EDX, R_EBX, R_ESP, R_EBP, R_ESI, R_EDI = range(0, 8)
R_T0, R_T1, R_T2, R_T3, R_T4, R_T5, R_T6, R_T7 = range(8, 16)
R_ZERO     = 16
R_INST_REG = 17
R_INST_RM  = 18
R_INST_IMM = 19
R_EIP      = 20
R_NEXT_EIP = 21
R_EA       = 22
R_MEM      = 23
R_UIMM     = 24
R_EFLAGS   = 25
R_SEG_SEL  = 26
R_SEG_BASE = 27
R_SEG_LIM  = 28
R_SEG_AR   = 29
R_SYS      = 30
R_NONE     = 31

# ALU ops (6 bits)
ALU_NOP      = 0
ALU_PASS_A   = 1
ALU_PASS_B   = 2
ALU_ADD      = 3
ALU_OR       = 4
ALU_ADC      = 5
ALU_SBB      = 6
ALU_AND      = 7
ALU_SUB      = 8
ALU_XOR      = 9
ALU_CMP      = 10
ALU_TEST     = 11
ALU_INC      = 12
ALU_DEC      = 13
ALU_NEG      = 14
ALU_NOT      = 15
ALU_ROL      = 16
ALU_ROR      = 17
ALU_RCL      = 18
ALU_RCR      = 19
ALU_SHL      = 20
ALU_SHR      = 21
ALU_SAR      = 22
ALU_SHLD     = 23
ALU_SHRD     = 24
ALU_BT       = 25
ALU_BTS      = 26
ALU_BTR      = 27
ALU_BTC      = 28
ALU_BSF      = 29
ALU_BSR      = 30
ALU_BSWAP    = 31
ALU_MOVZX8   = 32
ALU_MOVZX16  = 33
ALU_MOVSX8   = 34
ALU_MOVSX16  = 35
ALU_SETCC    = 36
ALU_DAA      = 37
ALU_DAS      = 38
ALU_AAA      = 39
ALU_AAS      = 40
ALU_MUL_U    = 41
ALU_MUL_S    = 42
ALU_DIV_U    = 43
ALU_DIV_S    = 44
ALU_FLAG_OP  = 45
ALU_CPUID    = 46
ALU_RDTSC    = 47
ALU_RDPMC    = 48
ALU_RDMSR    = 49
ALU_WRMSR    = 50
ALU_SYS_RD   = 51
ALU_SYS_WR   = 52
ALU_SEG_LD   = 53
ALU_DESC_CHK = 54
ALU_CACHE_OP = 55
ALU_FPU_MMX  = 56
ALU_SMM_OP   = 57
ALU_EXC_RAISE= 58
ALU_STR_STEP = 59
ALU_CX8_CHK  = 60
ALU_MUL_HI   = 61
ALU_AAM      = 62
ALU_AAD      = 63

# Segments
SEG_ES, SEG_CS, SEG_SS, SEG_DS, SEG_FS, SEG_GS, SEG_LDTR, SEG_TR = range(8)

# Mem ops
MEM_NONE, MEM_RD_SEG, MEM_WR_SEG, MEM_RD_LIN, MEM_WR_LIN, MEM_RD_PHYS, MEM_WR_PHYS, MEM_IO = range(8)

# Size modes: 0=inst_opsz, 1=8b, 2=16b, 3=32b
SZ_INST, SZ_8, SZ_16, SZ_32 = range(4)

# Flag modes: 0=none, 1=arch_flags, 2=uflags, 3=both
FL_NONE, FL_ARCH, FL_U, FL_BOTH = range(4)

# Branch ops
BR_NONE, BR_UBR_ALW, BR_UBR_Z, BR_UBR_NZ, BR_ARCH_JMP, BR_ARCH_JCC, BR_ARCH_CALL, BR_ARCH_RET = range(8)

# AGU modes
AGU_INST_EA, AGU_A_IMM, AGU_A_B, AGU_PUSH, AGU_POP, AGU_STR_SI, AGU_STR_DI, AGU_PORT = range(8)

# System register indices
SYS_CR0, SYS_CR2, SYS_CR3, SYS_CR4 = 0, 1, 2, 3
SYS_GDTR_BASE, SYS_GDTR_LIM, SYS_IDTR_BASE, SYS_IDTR_LIM = 4, 5, 6, 7
SYS_LDTR_SEL, SYS_LDTR_BASE, SYS_LDTR_LIM = 8, 9, 10
SYS_TR_SEL, SYS_TR_BASE, SYS_TR_LIM, SYS_TR_AR = 11, 12, 13, 14
SYS_SMBASE, SYS_CPL, SYS_EXC_VEC, SYS_EXC_ERR = 15, 16, 17, 18
SYS_EXC_HAS_ERR, SYS_EXC_EIP, SYS_EXC_IS_SW = 19, 20, 21
SYS_CR_BY_REG, SYS_DR_BY_REG, SYS_DR6, SYS_DR7 = 22, 23, 24, 25
SYS_SMM_HALT, SYS_IO_RESTART, SYS_SMM_REV, SYS_MODE_FLAGS = 26, 27, 28, 29
SYS_SMSW_LMSW, SYS_INST_META = 30, 31

# SEGLD subcodes
SEGLD_REAL      = 0
SEGLD_DESC_ADDR = 1
SEGLD_DATA      = 2
SEGLD_CODE      = 3
SEGLD_LDTR      = 4
SEGLD_TR        = 5
SEGLD_IDT_GATE  = 6
SEGLD_CALL_GATE = 7
SEGLD_HIDDEN_WR = 8
SEGLD_TSS_CHK   = 9
SEGLD_IO_CHK    = 10
SEGLD_IOBP_CHK  = 11
SEGLD_VME_CHK   = 12
SEGLD_RING_CHK  = 13
SEGLD_RET_CS    = 14
SEGLD_V86_SEG   = 15

# Aux special codes
AUX_INST_ALU    = 15   # D2 substitutes dec_rmw_alu & resolved src_b
AUX_INST_SEG    = 8    # Bit 3 set -> use decoded target seg (0..5)

# Fixed entry addresses matching cpu_p55c_pkg.sv
ENTRIES = {
    "UROM_NOP":           0,
    "UROM_RMW_ALU":       1,
    "UROM_RMW_SHIFT":     4,
    "UROM_XCHG_RM":       7,
    "UROM_XCHG_RR":       10,
    "UROM_XADD_RM":       13,
    "UROM_XADD_RR":       17,
    "UROM_CMPXCHG_RM":    20,
    "UROM_CMPXCHG_RR":    24,
    "UROM_CMPXCHG8B":     28,
    "UROM_MUL1":          36,
    "UROM_IMUL23":        39,
    "UROM_DIV1":          41,
    "UROM_PUSH_MEM":      44,
    "UROM_POP_MEM":       46,
    "UROM_PUSH_SEG":      48,
    "UROM_POP_SEG":       50,
    "UROM_MOV_TO_SEG":    52,
    "UROM_LSEG":          63,
    "UROM_PUSHA":         78,
    "UROM_POPA":          87,
    "UROM_ENTER":         95,
    "UROM_LEAVE":         110,
    "UROM_LOOP":          112,
    "UROM_JCXZ":          115,
    "UROM_CALL_RM":       118,
    "UROM_JMP_RM":        120,
    "UROM_STR_MOVS":      122,
    "UROM_STR_STOS":      127,
    "UROM_STR_LODS":      131,
    "UROM_STR_CMPS":      135,
    "UROM_STR_SCAS":      141,
    "UROM_IO_IN":         146,
    "UROM_IO_OUT":        152,
    "UROM_STR_INS":       158,
    "UROM_STR_OUTS":      169,
    "UROM_XLAT":          179,
    "UROM_BOUND":         181,
    "UROM_PUSHF":         185,
    "UROM_POPF":          187,
    "UROM_SGDT_SIDT":     189,
    "UROM_LGDT_LIDT":     194,
    "UROM_LLDT_LTR":      199,
    "UROM_LAR_LSL_VER":   208,
    "UROM_ARPL":          218,
    "UROM_FAR_JMP":       221,
    "UROM_FAR_CALL":      259,
    "UROM_FAR_RET":       326,
    "UROM_INT_SW":        352,
    "UROM_EXC_ENTRY":     373,
    "UROM_IRET":          454,
    "UROM_TASK_SWITCH":   512,
    "UROM_SMM_ENTER":     605,
    "UROM_RSM":           714,
    "UROM_FPU_OP":        804,
    "UROM_FPU_ENV_SAVE":  805,
    "UROM_FPU_ENV_RSTOR": 813,
    "UROM_EXC_UD":        822,
    "UROM_EXC_GP0":       823,
    "UROM_BT16_MEM":      824,
    "UROM_BT32_MEM":      830,
    "UROM_BTRMW16_MEM":   835,
    "UROM_BTRMW32_MEM":   842,
    "UROM_FPU_LD80":      848,
    "UROM_FPU_ST80":      852,
}


class MicroAsm:
    def __init__(self):
        self.rom = {}
        self.labels = {}
        self.pc = 0
        self.fixups = []

    def org(self, addr, name=None):
        self.pc = addr
        if name:
            self.labels[name] = addr

    def label(self, name):
        self.labels[name] = self.pc

    def emit(self, alu=ALU_NOP, dst=R_NONE, a=R_ZERO, b=R_ZERO,
             seg=SEG_DS, mem=MEM_NONE, sz=SZ_INST, fl=FL_NONE,
             br=BR_NONE, agu=AGU_INST_EA, aux=0, tgt=0, imm=0, end=0):
        assert 0 <= self.pc < 1024, f"PC out of range: {self.pc}"
        assert self.pc not in self.rom, f"ROM overlap at {self.pc}"
        imm11 = imm & 0x7FF
        if isinstance(tgt, str):
            self.fixups.append((self.pc, tgt))
            tgt11 = 0
        else:
            tgt11 = tgt & 0x7FF
        word = (
            ((end & 1) << 63) |
            ((alu & 0x3F) << 57) |
            ((dst & 0x1F) << 52) |
            ((a & 0x1F) << 47) |
            ((b & 0x1F) << 42) |
            ((seg & 0x7) << 39) |
            ((mem & 0x7) << 36) |
            ((sz & 0x3) << 34) |
            ((fl & 0x3) << 32) |
            ((br & 0x7) << 29) |
            ((agu & 0x7) << 26) |
            ((aux & 0xF) << 22) |
            ((tgt11 & 0x7FF) << 11) |
            (imm11 & 0x7FF)
        )
        self.rom[self.pc] = word
        self.pc += 1

    def resolve(self):
        for pc, lbl in self.fixups:
            assert lbl in self.labels, f"Unresolved label {lbl}"
            tgt11 = self.labels[lbl] & 0x7FF
            self.rom[pc] |= (tgt11 << 11)


def build_rom():
    u = MicroAsm()

    # 0: UROM_NOP
    u.org(ENTRIES["UROM_NOP"], "UROM_NOP")
    u.emit(alu=ALU_NOP, end=1)

    # 4: UROM_RMW_ALU: T0=[EA], T0=dec_alu(T0, dec_b), [EA]=T0
    u.org(ENTRIES["UROM_RMW_ALU"], "UROM_RMW_ALU")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_NOP, dst=R_T0, a=R_T0, b=R_INST_REG, fl=FL_ARCH, aux=AUX_INST_ALU)
    u.emit(alu=ALU_PASS_B, b=R_T0, mem=MEM_WR_SEG, agu=AGU_INST_EA, end=1)

    # 12: UROM_RMW_SHIFT: T0=[EA], T0=dec_shift(T0, cnt), [EA]=T0
    u.org(ENTRIES["UROM_RMW_SHIFT"], "UROM_RMW_SHIFT")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_NOP, dst=R_T0, a=R_T0, b=R_INST_IMM, fl=FL_ARCH, aux=AUX_INST_ALU)
    u.emit(alu=ALU_PASS_B, b=R_T0, mem=MEM_WR_SEG, agu=AGU_INST_EA, end=1)

    # 20: UROM_XCHG_RM: T0=[EA], [EA]=reg, reg=T0
    u.org(ENTRIES["UROM_XCHG_RM"], "UROM_XCHG_RM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=1) # implicit lock
    u.emit(alu=ALU_PASS_B, b=R_INST_REG, mem=MEM_WR_SEG, agu=AGU_INST_EA, aux=1)
    u.emit(alu=ALU_PASS_B, dst=R_INST_REG, b=R_T0, end=1)

    # 28: UROM_XCHG_RR: T0=rm, rm=reg, reg=T0 (also handles 91..97 via dec_modrm=EAX/r)
    u.org(ENTRIES["UROM_XCHG_RR"], "UROM_XCHG_RR")
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_INST_RM)
    u.emit(alu=ALU_PASS_A, dst=R_INST_RM, a=R_INST_REG)
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T0, end=1)

    # 36: UROM_XADD_RM: T0=[EA], T1=T0+reg (flags), [EA]=T1, reg=T0
    u.org(ENTRIES["UROM_XADD_RM"], "UROM_XADD_RM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_ADD, dst=R_T1, a=R_T0, b=R_INST_REG, fl=FL_ARCH)
    u.emit(alu=ALU_PASS_B, b=R_T1, mem=MEM_WR_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T0, end=1)

    # 44: UROM_XADD_RR: T0=rm, rm=rm+reg (flags), reg=T0
    u.org(ENTRIES["UROM_XADD_RR"], "UROM_XADD_RR")
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_INST_RM)
    u.emit(alu=ALU_ADD, dst=R_INST_RM, a=R_T0, b=R_INST_REG, fl=FL_ARCH)
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T0, end=1)

    # 52: UROM_CMPXCHG_RM: T0=[EA], CMP(EAX,T0), if Z -> [EA]=reg else EAX=T0
    u.org(ENTRIES["UROM_CMPXCHG_RM"], "UROM_CMPXCHG_RM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_CMP, a=R_EAX, b=R_T0, fl=FL_BOTH, br=BR_UBR_NZ, tgt="cx_rm_ne")
    u.emit(alu=ALU_PASS_B, b=R_INST_REG, mem=MEM_WR_SEG, agu=AGU_INST_EA, end=1)
    u.label("cx_rm_ne")
    u.emit(alu=ALU_PASS_A, dst=R_EAX, a=R_T0, end=1)

    # 64: UROM_CMPXCHG_RR
    u.org(ENTRIES["UROM_CMPXCHG_RR"], "UROM_CMPXCHG_RR")
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_INST_RM)
    u.emit(alu=ALU_CMP, a=R_EAX, b=R_T0, fl=FL_BOTH, br=BR_UBR_NZ, tgt="cx_rr_ne")
    u.emit(alu=ALU_PASS_A, dst=R_INST_RM, a=R_INST_REG, end=1)
    u.label("cx_rr_ne")
    u.emit(alu=ALU_PASS_A, dst=R_EAX, a=R_T0, end=1)

    # 76: UROM_CMPXCHG8B: T2=EA, T0=[T2], T1=[T2+4], CX8_CHK(T0,T1)
    u.org(ENTRIES["UROM_CMPXCHG8B"], "UROM_CMPXCHG8B")
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_CX8_CHK, a=R_T0, b=R_T1, fl=FL_BOTH, sz=SZ_32, br=BR_UBR_NZ, tgt="cx8_ne")
    u.emit(alu=ALU_PASS_B, a=R_T2, b=R_EBX, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T2, b=R_ECX, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=4, sz=SZ_32, end=1)
    u.label("cx8_ne")
    u.emit(alu=ALU_PASS_A, dst=R_EAX, a=R_T0, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, dst=R_EDX, a=R_T1, sz=SZ_32, end=1)

    # 96: UROM_MUL1 (F6/F7 /4,/5): load r/m into T0 if mem, multiply EAX * T0, write EAX & EDX (16/32)
    u.org(ENTRIES["UROM_MUL1"], "UROM_MUL1")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=2) # aux=2: if !is_mem read R_INST_RM
    u.emit(alu=ALU_NOP, dst=R_EAX, a=R_EAX, b=R_T0, fl=FL_ARCH, aux=AUX_INST_ALU)
    u.emit(alu=ALU_MUL_HI, dst=R_EDX, aux=3, end=1) # aux=3: skip write if 8-bit (AX already written!)

    # 112: UROM_IMUL23 (0F AF, 69, 6B): reg = r/m * (reg or imm)
    u.org(ENTRIES["UROM_IMUL23"], "UROM_IMUL23")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=2)
    u.emit(alu=ALU_MUL_S, dst=R_INST_REG, a=R_T0, b=R_INST_IMM, fl=FL_ARCH, aux=4, end=1) # aux=4: b=reg for 0F AF, imm for 69/6B

    # 124: UROM_DIV1 (F6/F7 /6,/7): load divisor into T0, divide EDX:EAX / T0, write EAX(Q) & EDX(R)
    u.org(ENTRIES["UROM_DIV1"], "UROM_DIV1")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=2)
    u.emit(alu=ALU_NOP, dst=R_EAX, a=R_EAX, b=R_T0, aux=AUX_INST_ALU)
    u.emit(alu=ALU_MUL_HI, dst=R_EDX, aux=3, end=1)

    # 140: UROM_PUSH_MEM
    u.org(ENTRIES["UROM_PUSH_MEM"], "UROM_PUSH_MEM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, end=1)

    # 148: UROM_POP_MEM
    u.org(ENTRIES["UROM_POP_MEM"], "UROM_POP_MEM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_PASS_B, b=R_T0, mem=MEM_WR_SEG, agu=AGU_INST_EA, end=1)

    # 156: UROM_PUSH_SEG
    u.org(ENTRIES["UROM_PUSH_SEG"], "UROM_PUSH_SEG")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, aux=AUX_INST_SEG)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, end=1)

    # 164: UROM_POP_SEG: pop selector into T2, jump to shared seg-load sequence!
    u.org(ENTRIES["UROM_POP_SEG"], "UROM_POP_SEG")
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(br=BR_UBR_ALW, tgt="seg_load_common")

    # 176: UROM_MOV_TO_SEG (8E): load r/m16 into T2, jump to shared seg-load!
    u.org(ENTRIES["UROM_MOV_TO_SEG"], "UROM_MOV_TO_SEG")
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, sz=SZ_16, aux=2)
    u.label("seg_load_common")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    # Check PE && !VM (mode_flags[0] & ~mode_flags[1]) via aux=5 test
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, fl=FL_U, sz=SZ_32) # 0=real, 1=PM, 3=V86
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="seg_ld_pm")
    u.emit(alu=ALU_SEG_LD, a=R_T2, aux=SEGLD_REAL, end=1)
    u.label("seg_ld_pm")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="seg_ld_null")
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("seg_ld_null")
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_DATA, end=1)

    # 192: UROM_LSEG (LES/LDS/LFS/LGS/LSS): T4=[EA] (offset), T2=[EA+sz] (sel), load seg, reg=T4
    u.org(ENTRIES["UROM_LSEG"], "UROM_LSEG")
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=4, sz=SZ_16, aux=5) # aux=5: imm=2 if op16 else 4
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="lseg_pm")
    u.emit(alu=ALU_SEG_LD, a=R_T2, aux=SEGLD_REAL)
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T4, end=1)
    u.label("lseg_pm")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="lseg_null")
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("lseg_null")
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_DATA)
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T4, end=1)

    # 212: UROM_PUSHA
    u.org(ENTRIES["UROM_PUSHA"], "UROM_PUSHA")
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_ESP)
    for r in [R_EAX, R_ECX, R_EDX, R_EBX, R_T0, R_EBP, R_ESI]:
        u.emit(alu=ALU_PASS_B, b=r, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_PASS_B, b=R_EDI, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, end=1)

    # 228: UROM_POPA
    u.org(ENTRIES["UROM_POPA"], "UROM_POPA")
    for r in [R_EDI, R_ESI, R_EBP, R_T0, R_EBX, R_EDX, R_ECX]:
        u.emit(alu=ALU_PASS_B, dst=r, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_PASS_B, dst=R_EAX, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, end=1)

    # 244: UROM_ENTER (imm=alloc16, imm_seg[4:0]=level)
    u.org(ENTRIES["UROM_ENTER"], "UROM_ENTER")
    u.emit(alu=ALU_PASS_B, b=R_EBP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_ESP)
    u.emit(alu=ALU_SYS_RD, dst=R_T1, imm=SYS_INST_META, aux=1, sz=SZ_32) # T1 = level = imm8 & 31
    u.emit(alu=ALU_CMP, a=R_T1, b=R_ZERO, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="enter_done")
    u.emit(alu=ALU_PASS_A, dst=R_T3, a=R_EBP)
    u.label("enter_loop")
    u.emit(alu=ALU_DEC, dst=R_T1, a=R_T1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="enter_push_ft")
    u.emit(alu=ALU_SUB, dst=R_T3, a=R_T3, b=R_UIMM, imm=4, aux=5) # imm=2 if op16 else 4
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T3, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0)
    u.emit(alu=ALU_PASS_B, b=R_T2, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(br=BR_UBR_ALW, tgt="enter_loop")
    u.label("enter_push_ft")
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.label("enter_done")
    u.emit(alu=ALU_PASS_A, dst=R_EBP, a=R_T0)
    u.emit(alu=ALU_SUB, dst=R_ESP, a=R_ESP, b=R_INST_IMM, aux=11, end=1)

    # 268: UROM_LEAVE
    u.org(ENTRIES["UROM_LEAVE"], "UROM_LEAVE")
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_EBP, aux=11)
    u.emit(alu=ALU_PASS_B, dst=R_EBP, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, end=1)

    # 276: UROM_LOOP (E0/E1/E2): dec ECX/CX, check cond, branch to NEXT_EIP+imm8
    u.org(ENTRIES["UROM_LOOP"], "UROM_LOOP")
    u.emit(alu=ALU_STR_STEP, aux=6, fl=FL_U, br=BR_UBR_NZ, tgt="loop_nt")
    u.emit(alu=ALU_ADD, a=R_NEXT_EIP, b=R_INST_IMM, br=BR_ARCH_JMP, end=1)
    u.label("loop_nt")
    u.emit(alu=ALU_NOP, end=1)

    # 288: UROM_JCXZ (E3)
    u.org(ENTRIES["UROM_JCXZ"], "UROM_JCXZ")
    u.emit(alu=ALU_STR_STEP, aux=7, fl=FL_U, br=BR_UBR_NZ, tgt="jcxz_nt")
    u.emit(alu=ALU_ADD, a=R_NEXT_EIP, b=R_INST_IMM, br=BR_ARCH_JMP, end=1)
    u.label("jcxz_nt")
    u.emit(alu=ALU_NOP, end=1)

    # 296: UROM_CALL_RM (FF /2)
    u.org(ENTRIES["UROM_CALL_RM"], "UROM_CALL_RM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=2)
    u.emit(alu=ALU_PASS_A, a=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, br=BR_ARCH_CALL, end=1)

    # 304: UROM_JMP_RM (FF /4)
    u.org(ENTRIES["UROM_JMP_RM"], "UROM_JMP_RM")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, aux=2)
    u.emit(alu=ALU_PASS_A, a=R_T0, br=BR_ARCH_JMP, end=1)

    # 312: UROM_STR_MOVS (A4/A5)
    u.org(ENTRIES["UROM_STR_MOVS"], "UROM_STR_MOVS")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_movs_end")
    u.label("str_movs_lp")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_STR_SI)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_ES, mem=MEM_WR_SEG, agu=AGU_STR_DI)
    u.emit(alu=ALU_STR_STEP, aux=1, fl=FL_U, br=BR_UBR_Z, tgt="str_movs_lp")
    u.label("str_movs_end")
    u.emit(alu=ALU_NOP, end=1)

    # 328: UROM_STR_STOS (AA/AB)
    u.org(ENTRIES["UROM_STR_STOS"], "UROM_STR_STOS")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_stos_end")
    u.label("str_stos_lp")
    u.emit(alu=ALU_PASS_B, b=R_EAX, seg=SEG_ES, mem=MEM_WR_SEG, agu=AGU_STR_DI)
    u.emit(alu=ALU_STR_STEP, aux=2, fl=FL_U, br=BR_UBR_Z, tgt="str_stos_lp")
    u.label("str_stos_end")
    u.emit(alu=ALU_NOP, end=1)

    # 344: UROM_STR_LODS (AC/AD)
    u.org(ENTRIES["UROM_STR_LODS"], "UROM_STR_LODS")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_lods_end")
    u.label("str_lods_lp")
    u.emit(alu=ALU_PASS_B, dst=R_EAX, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_STR_SI)
    u.emit(alu=ALU_STR_STEP, aux=3, fl=FL_U, br=BR_UBR_Z, tgt="str_lods_lp")
    u.label("str_lods_end")
    u.emit(alu=ALU_NOP, end=1)

    # 360: UROM_STR_CMPS (A6/A7)
    u.org(ENTRIES["UROM_STR_CMPS"], "UROM_STR_CMPS")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_cmps_end")
    u.label("str_cmps_lp")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_STR_SI)
    u.emit(alu=ALU_PASS_B, dst=R_T1, b=R_MEM, seg=SEG_ES, mem=MEM_RD_SEG, agu=AGU_STR_DI)
    u.emit(alu=ALU_CMP, a=R_T0, b=R_T1, fl=FL_ARCH)
    u.emit(alu=ALU_STR_STEP, aux=4, fl=FL_U, br=BR_UBR_Z, tgt="str_cmps_lp")
    u.label("str_cmps_end")
    u.emit(alu=ALU_NOP, end=1)

    # 376: UROM_STR_SCAS (AE/AF)
    u.org(ENTRIES["UROM_STR_SCAS"], "UROM_STR_SCAS")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_scas_end")
    u.label("str_scas_lp")
    u.emit(alu=ALU_PASS_B, dst=R_T1, b=R_MEM, seg=SEG_ES, mem=MEM_RD_SEG, agu=AGU_STR_DI)
    u.emit(alu=ALU_CMP, a=R_EAX, b=R_T1, fl=FL_ARCH)
    u.emit(alu=ALU_STR_STEP, aux=5, fl=FL_U, br=BR_UBR_Z, tgt="str_scas_lp")
    u.label("str_scas_end")
    u.emit(alu=ALU_NOP, end=1)

    # 392: UROM_IO_IN (E4/E5/EC/ED) with full CPL/IOPL/V86/IOBP check
    u.org(ENTRIES["UROM_IO_IN"], "UROM_IO_IN")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, fl=FL_U, aux=SEGLD_IO_CHK, agu=AGU_PORT, sz=SZ_32, br=BR_UBR_Z, tgt="io_in_go")
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16) # IOBP base
    u.emit(alu=ALU_SEG_LD, dst=R_T5, a=R_T4, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=0, sz=SZ_32) # compute IOBP byte linear addr & check TSS limit
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T5, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16) # read 16b bitmap
    u.emit(alu=ALU_SEG_LD, a=R_T6, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=1) # test bitmap bits -> #GP(0) if 1
    u.label("io_in_go")
    u.emit(alu=ALU_PASS_B, dst=R_EAX, b=R_MEM, mem=MEM_IO, agu=AGU_PORT, aux=0, end=1)

    # 412: UROM_IO_OUT (E6/E7/EE/EF)
    u.org(ENTRIES["UROM_IO_OUT"], "UROM_IO_OUT")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, fl=FL_U, aux=SEGLD_IO_CHK, agu=AGU_PORT, sz=SZ_32, br=BR_UBR_Z, tgt="io_out_go")
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T5, a=R_T4, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T5, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, a=R_T6, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=1)
    u.label("io_out_go")
    u.emit(alu=ALU_PASS_B, b=R_EAX, mem=MEM_IO, agu=AGU_PORT, aux=1, end=1)

    # 432: UROM_STR_INS (6C/6D)
    u.org(ENTRIES["UROM_STR_INS"], "UROM_STR_INS")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, fl=FL_U, aux=SEGLD_IO_CHK, agu=AGU_PORT, sz=SZ_32, br=BR_UBR_Z, tgt="str_ins_chk")
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T5, a=R_T4, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T5, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, a=R_T6, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=1)
    u.label("str_ins_chk")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_ins_end")
    u.label("str_ins_lp")
    u.emit(alu=ALU_NOP, seg=SEG_ES, mem=MEM_WR_SEG, agu=AGU_STR_DI, aux=14)
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_IO, agu=AGU_PORT, aux=0)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_ES, mem=MEM_WR_SEG, agu=AGU_STR_DI)
    u.emit(alu=ALU_STR_STEP, aux=2, fl=FL_U, br=BR_UBR_Z, tgt="str_ins_lp")
    u.label("str_ins_end")
    u.emit(alu=ALU_NOP, end=1)

    # 456: UROM_STR_OUTS (6E/6F)
    u.org(ENTRIES["UROM_STR_OUTS"], "UROM_STR_OUTS")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, fl=FL_U, aux=SEGLD_IO_CHK, agu=AGU_PORT, sz=SZ_32, br=BR_UBR_Z, tgt="str_outs_chk")
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T5, a=R_T4, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T5, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, a=R_T6, aux=SEGLD_IOBP_CHK, agu=AGU_PORT, imm=1)
    u.label("str_outs_chk")
    u.emit(alu=ALU_STR_STEP, aux=0, fl=FL_U, br=BR_UBR_Z, tgt="str_outs_end")
    u.label("str_outs_lp")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_STR_SI)
    u.emit(alu=ALU_PASS_B, b=R_T0, mem=MEM_IO, agu=AGU_PORT, aux=1)
    u.emit(alu=ALU_STR_STEP, aux=3, fl=FL_U, br=BR_UBR_Z, tgt="str_outs_lp")
    u.label("str_outs_end")
    u.emit(alu=ALU_NOP, end=1)

    # 480: UROM_XLAT (D7): AL = [seg:(EBX + zero_ext(AL))]
    u.org(ENTRIES["UROM_XLAT"], "UROM_XLAT")
    u.emit(alu=ALU_MOVZX8, dst=R_T0, b=R_EAX, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_EAX, a=R_EBX, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, sz=SZ_8, aux=9, end=1) # aux=9: agu b=T0

    # 488: UROM_BOUND (62): T0=[EA], T1=[EA+sz], check signed reg in [T0..T1] else #BR(5)
    u.org(ENTRIES["UROM_BOUND"], "UROM_BOUND")
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=4, aux=5)
    u.emit(alu=ALU_DESC_CHK, a=R_T0, b=R_T1, imm=0, end=1) # imm=0: BOUND check vs INST_REG

    # 504: UROM_PUSHF (9C)
    u.org(ENTRIES["UROM_PUSHF"], "UROM_PUSHF")
    u.emit(alu=ALU_FLAG_OP, dst=R_T0, imm=9)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, end=1)

    # 512: UROM_POPF (9D)
    u.org(ENTRIES["UROM_POPF"], "UROM_POPF")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_FLAG_OP, a=R_T0, imm=10, end=1)

    # 520: UROM_SGDT_SIDT (0F 01 /0,/1)
    u.org(ENTRIES["UROM_SGDT_SIDT"], "UROM_SGDT_SIDT")
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_GDTR_LIM, aux=6, sz=SZ_16) # aux=6: IDTR if modrm.reg[0]
    u.emit(alu=ALU_SYS_RD, dst=R_T1, imm=SYS_GDTR_BASE, aux=6, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T2, b=R_T0, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, a=R_T2, b=R_T1, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=2, sz=SZ_32, end=1)

    # 536: UROM_LGDT_LIDT (0F 01 /2,/3)
    u.org(ENTRIES["UROM_LGDT_LIDT"], "UROM_LGDT_LIDT")
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=2, sz=SZ_32)
    u.emit(alu=ALU_SYS_WR, a=R_T0, imm=SYS_GDTR_LIM, aux=6, sz=SZ_16)
    u.emit(alu=ALU_SYS_WR, a=R_T1, imm=SYS_GDTR_BASE, aux=6, sz=SZ_32, end=1)

    # 556: UROM_LLDT_LTR (0F 00 /2,/3)
    u.org(ENTRIES["UROM_LLDT_LTR"], "UROM_LLDT_LTR")
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, sz=SZ_16, aux=2)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, imm=6, sz=SZ_32) # imm=6: GDT only + CPL==0 check
    u.emit(br=BR_UBR_Z, tgt="lldt_null")
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("lldt_null")
    u.emit(alu=ALU_SEG_LD, dst=R_T1, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_LDTR, sz=SZ_32) # handles both LLDT & LTR via modrm.reg[0]; uzf=1 if LTR needs busy writeback
    u.emit(br=BR_UBR_NZ, tgt="lldt_done")
    u.emit(alu=ALU_PASS_B, a=R_T3, b=R_T1, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32, end=1)
    u.label("lldt_done")
    u.emit(alu=ALU_NOP, end=1)

    # 584: UROM_LAR_LSL_VER (0F 02, 0F 03, 0F 00 /4,/5)
    u.org(ENTRIES["UROM_LAR_LSL_VER"], "UROM_LAR_LSL_VER")
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, sz=SZ_16, aux=2)
    u.emit(alu=ALU_DESC_CHK, dst=R_T3, a=R_T2, fl=FL_U, imm=1, sz=SZ_32) # imm=1: non-faulting desc addr; uzf=1 if out of bounds/null
    u.emit(br=BR_UBR_Z, tgt="lar_fail")
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_DESC_CHK, dst=R_T4, a=R_T0, b=R_T1, fl=FL_U, imm=2, sz=SZ_32) # imm=2: eval LAR/LSL/VERR/VERW -> sets arch ZF, uzf=1 if LAR/LSL should write INST_REG
    u.emit(br=BR_UBR_NZ, tgt="lar_end")
    u.emit(alu=ALU_PASS_A, dst=R_INST_REG, a=R_T4, end=1)
    u.label("lar_fail")
    u.emit(alu=ALU_DESC_CHK, imm=3, end=1) # imm=3: clear arch ZF
    u.label("lar_end")
    u.emit(alu=ALU_NOP, end=1)

    # 616: UROM_ARPL (63)
    u.org(ENTRIES["UROM_ARPL"], "UROM_ARPL")
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_INST_EA, sz=SZ_16, aux=2)
    u.emit(alu=ALU_DESC_CHK, dst=R_T0, a=R_T0, b=R_INST_REG, imm=4, sz=SZ_16) # imm=4: ARPL
    u.emit(alu=ALU_PASS_B, dst=R_INST_RM, b=R_T0, mem=MEM_WR_SEG, agu=AGU_INST_EA, sz=SZ_16, aux=2, end=1)

    # 632: UROM_FAR_JMP (EA ptr16:16/32, FF /5 m16:16/32)
    u.org(ENTRIES["UROM_FAR_JMP"], "UROM_FAR_JMP")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_INST_META, aux=2, fl=FL_U, sz=SZ_32) # uzf=1 if EA (imm ptr), 0 if FF /5 (mem ptr)
    u.emit(br=BR_UBR_Z, tgt="fjmp_imm")
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=4, sz=SZ_16, aux=5)
    u.emit(br=BR_UBR_ALW, tgt="fjmp_got")
    u.label("fjmp_imm")
    u.emit(alu=ALU_PASS_A, dst=R_T4, a=R_INST_IMM)
    u.emit(alu=ALU_SYS_RD, dst=R_T2, imm=SYS_INST_META, aux=3, sz=SZ_16) # T2 = imm_seg
    u.label("fjmp_got")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fjmp_pm")
    # Real / V86 mode far jump
    u.emit(alu=ALU_SEG_LD, a=R_T2, seg=SEG_CS, aux=SEGLD_REAL, imm=1) # imm=1 -> force CS
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fjmp_pm")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32) # imm=1 -> null is #GP(0)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, dst=R_T6, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_CODE, imm=0, sz=SZ_32) # uzf=1 -> direct code seg installed; uzf=0 -> system gate/TSS type in T6!
    u.emit(br=BR_UBR_NZ, tgt="fjmp_sys")
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fjmp_sys")
    # T6 = 1/9 (avail TSS) or 5 (Task Gate) or 4/12 (Call Gate)
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=5, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fjmp_tgate")
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="tsw_from_jmp")
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=9, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="tsw_from_jmp")
    # Call gate for JMP (same-privilege only)
    u.emit(alu=ALU_SEG_LD, dst=R_T4, a=R_T0, b=R_T1, aux=SEGLD_CALL_GATE, imm=0, sz=SZ_32) # T4=gate_off, updates T2=target_sel
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=1, sz=SZ_32) # imm=1: direct CS only
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)
    u.label("fjmp_tgate")
    # Task gate: T0[31:16] = TSS selector
    u.emit(alu=ALU_SHR, dst=R_T2, a=R_T0, b=R_UIMM, imm=16, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("tsw_from_jmp")
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_UIMM, imm=0, sz=SZ_32) # T5=0 -> JMP task switch (no backlink/NT)
    u.emit(br=BR_UBR_ALW, tgt="UROM_TASK_SWITCH")

    # 704: UROM_FAR_CALL (9A ptr16:16/32, FF /3 m16:16/32)
    u.org(ENTRIES["UROM_FAR_CALL"], "UROM_FAR_CALL")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_INST_META, aux=2, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fcall_imm")
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T5, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=4, sz=SZ_16, aux=5)
    u.emit(br=BR_UBR_ALW, tgt="fcall_got")
    u.label("fcall_imm")
    u.emit(alu=ALU_PASS_A, dst=R_T4, a=R_INST_IMM)
    u.emit(alu=ALU_SYS_RD, dst=R_T2, imm=SYS_INST_META, aux=3, sz=SZ_16)
    u.label("fcall_got")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fcall_pm")
    # Real / V86 mode far call
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, seg=SEG_CS)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_PASS_B, b=R_NEXT_EIP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_SEG_LD, a=R_T2, seg=SEG_CS, aux=SEGLD_REAL, imm=1)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fcall_pm")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, dst=R_T6, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_CODE, imm=2, sz=SZ_32) # imm=2: validate CS without installing yet!
    u.emit(br=BR_UBR_NZ, tgt="fcall_sys")
    # Same-privilege direct far call: push CS, push NEXT_EIP, install CS, jump!
    u.emit(alu=ALU_PASS_B, dst=R_T7, b=R_SEG_SEL, seg=SEG_CS)
    u.emit(alu=ALU_PASS_B, b=R_T7, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_PASS_B, b=R_NEXT_EIP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fcall_sys")
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=5, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fcall_tgate")
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="tsw_from_call")
    u.emit(alu=ALU_CMP, a=R_T6, b=R_UIMM, imm=9, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="tsw_from_call")
    # Call Gate (4=16b, 12=32b): validate gate, extract T4=off, T2=cs_sel, T5=param_cnt
    u.emit(alu=ALU_SEG_LD, dst=R_T4, a=R_T0, b=R_T1, aux=SEGLD_CALL_GATE, imm=1, sz=SZ_32) # updates T2=cs_sel, T5=param_cnt/gate32
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    # Check if ring elevation needed: SEGLD_RING_CHK returns TSS ESP offset in T3, uzf=1 if ring switch!
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_RING_CHK, imm=0, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fcall_ring_sw")
    # Same-ring call gate
    u.emit(alu=ALU_PASS_B, dst=R_T7, b=R_SEG_SEL, seg=SEG_CS)
    u.emit(alu=ALU_PASS_B, b=R_T7, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10) # aux=10: use gate width (16/32)
    u.emit(alu=ALU_PASS_B, b=R_NEXT_EIP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)
    u.label("fcall_ring_sw")
    # Inter-privilege Call Gate: read new ESP/SS from current TSS (T3 = linear addr of TSS ESPn)
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32) # new ESP
    u.emit(alu=ALU_PASS_B, dst=R_T7, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_16) # new SS sel
    # Save old SS & ESP & CS
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_SEG_SEL, seg=SEG_SS) # old SS
    u.emit(alu=ALU_PASS_A, dst=R_T3, a=R_ESP, sz=SZ_32)       # old ESP
    # Install new CS (updates CPL to new_CPL!)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=3, sz=SZ_32) # imm=3: install CS + set CPL=CS.DPL, save old CS in T2!
    # Load new SS descriptor from T7
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_T7, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T0, a=R_T2, aux=SEGLD_DESC_ADDR, imm=3, sz=SZ_32) # imm=3: #TS on bad TSS SS
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T0, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T0, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=SEG_SS, aux=SEGLD_DATA, imm=1) # imm=1: force SS
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_T6, sz=SZ_32)
    # Push old SS, old ESP, old CS (saved in SYS_EXC_ERR temp!), NEXT_EIP
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_PASS_B, b=R_T3, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_INST_META, aux=4, sz=SZ_16) # old CS saved by SEGLD_CODE imm=3
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_PASS_B, b=R_NEXT_EIP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)
    u.label("fcall_tgate")
    u.emit(alu=ALU_SHR, dst=R_T2, a=R_T0, b=R_UIMM, imm=16, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("tsw_from_call")
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_UIMM, imm=1, sz=SZ_32) # T5=1 -> CALL task switch (set backlink + NT)
    u.emit(br=BR_UBR_ALW, tgt="UROM_TASK_SWITCH")

    # 800: UROM_FAR_RET (CA imm16, CB)
    u.org(ENTRIES["UROM_FAR_RET"], "UROM_FAR_RET")
    u.emit(alu=ALU_PASS_B, dst=R_T4, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # new EIP
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # new CS
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fret_pm")
    u.emit(alu=ALU_ADD, dst=R_ESP, a=R_ESP, b=R_INST_IMM, aux=11) # aux=11: only add imm if CA
    u.emit(alu=ALU_SEG_LD, a=R_T2, seg=SEG_CS, aux=SEGLD_REAL, imm=1)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fret_pm")
    u.emit(alu=ALU_ADD, dst=R_ESP, a=R_ESP, b=R_INST_IMM, aux=11)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    # SEGLD_RET_CS: validates RPL >= CPL, checks CS desc, uzf=1 if outer-ring return (RPL > CPL)!
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_RET_CS, imm=0, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fret_outer")
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("fret_outer")
    # Pop outer ESP & outer SS, add imm16 to outer ESP, load outer SS, zero DPL<new_CPL data segs!
    u.emit(alu=ALU_PASS_B, dst=R_T6, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # outer ESP
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # outer SS
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_RET_CS, imm=1, sz=SZ_32) # imm=1: commit CS & new CPL & scrub segs
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_T5, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=SEG_SS, aux=SEGLD_DATA, imm=1)
    u.emit(br=BR_UBR_ALW, tgt="fret_outer_tail")

    # 864: UROM_INT_SW (CC INT3, CD INT imm8, CE INTO) -> sets EXC_VEC/IS_SW, handles V86+VME!
    u.org(ENTRIES["UROM_INT_SW"], "UROM_INT_SW")
    # aux=12: setup sw INT (if INTO and OF==0 -> uzf=1 -> done!; sets EXC_VEC, EXC_EIP=NEXT_EIP, EXC_IS_SW=1)
    u.emit(alu=ALU_DESC_CHK, dst=R_T2, fl=FL_U, imm=5, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="int_sw_done")
    # Check V86 + CR4.VME for CD INT imm8 (imm=6 -> uzf=1 if V86 & VME & CD!)
    u.emit(alu=ALU_DESC_CHK, dst=R_T3, a=R_T2, fl=FL_U, imm=6, sz=SZ_32) # T3 = TR.base + 102 (IOBP offset addr)
    u.emit(br=BR_UBR_NZ, tgt="UROM_EXC_ENTRY")
    # V86 + CR4.VME: read IOBP offset from TSS+102, read redirection bitmap byte at TR.base + IOBP - 32 + (vec>>3)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T5, a=R_T4, b=R_T2, aux=SEGLD_VME_CHK, imm=0, sz=SZ_32) # compute bitmap byte linear addr
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T5, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_8)
    u.emit(alu=ALU_SEG_LD, a=R_T6, b=R_T2, fl=FL_U, aux=SEGLD_VME_CHK, imm=1, sz=SZ_32) # uzf=1 -> bit==0 fast in-V86 IVT; bit==1 & IOPL<3 -> #GP(0); bit==1 & IOPL==3 -> uzf=0 (PMode IDT)
    u.emit(br=BR_UBR_NZ, tgt="UROM_EXC_ENTRY")
    # Fast in-V86 IVT redirect (16-bit FLAGS with VIF->IF & IOPL=3, CS, IP; clear VIF, TF)
    u.emit(alu=ALU_FLAG_OP, dst=R_T0, imm=9, sz=SZ_16) # VME-adjusted 16-bit FLAGS
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, seg=SEG_CS, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, b=R_NEXT_EIP, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_SHL, dst=R_T3, a=R_T2, b=R_UIMM, imm=2, sz=SZ_32) # IVT addr = vec * 4 (linear 0 + vec*4)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16) # new IP
    u.emit(alu=ALU_PASS_B, dst=R_T5, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=2, sz=SZ_16) # new CS
    u.emit(alu=ALU_FLAG_OP, imm=12) # imm=12: clear VIF & TF
    u.emit(alu=ALU_SEG_LD, a=R_T5, seg=SEG_CS, aux=SEGLD_REAL, imm=1)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_16, end=1)
    u.label("int_sw_done")
    u.emit(alu=ALU_NOP, end=1)

    # 928: UROM_EXC_ENTRY: Unified Real-Mode IVT / Protected-Mode IDT Exception & Interrupt Delivery
    u.org(ENTRIES["UROM_EXC_ENTRY"], "UROM_EXC_ENTRY")
    u.emit(alu=ALU_SYS_RD, dst=R_T2, imm=SYS_EXC_VEC, sz=SZ_32)
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32) # bit 0 = CR0.PE
    u.emit(br=BR_UBR_NZ, tgt="exc_pm")
    # Real mode IVT (IDTR.base + vec*4)
    u.emit(alu=ALU_SHL, dst=R_T3, a=R_T2, b=R_UIMM, imm=2, sz=SZ_32)
    u.emit(alu=ALU_SYS_RD, dst=R_T6, imm=SYS_IDTR_BASE, sz=SZ_32)
    u.emit(alu=ALU_ADD, dst=R_T3, a=R_T6, b=R_T3, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16) # new IP
    u.emit(alu=ALU_PASS_B, dst=R_T5, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=2, sz=SZ_16) # new CS
    u.emit(alu=ALU_PASS_A, dst=R_T0, a=R_EFLAGS, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, seg=SEG_CS, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_EXC_EIP, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, sz=SZ_16)
    u.emit(alu=ALU_FLAG_OP, imm=13) # imm=13: clear IF, TF, AC
    u.emit(alu=ALU_SEG_LD, a=R_T5, seg=SEG_CS, aux=SEGLD_REAL, imm=1)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_16, end=1)
    # Protected mode (or V86 -> Ring 0) IDT lookup
    u.label("exc_pm")
    u.emit(alu=ALU_DESC_CHK, dst=R_T3, a=R_T2, imm=7, sz=SZ_32) # imm=7: IDT addr = IDTR.base + vec*8, checks IDTR.limit -> #GP(vec*8+2)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    # SEGLD_IDT_GATE: checks Present, DPL (if sw INT), extracts T4=target_off, updates T2=target_sel, sets uzf=1 if Task Gate!
    u.emit(alu=ALU_SEG_LD, dst=R_T4, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_IDT_GATE, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="exc_tgate")
    # Fetch target CS descriptor
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    # Check ring transition (imm=1 -> INT/EXC rules; uzf=1 if new_CPL < old_CPL or from V86; T3 = TSS ESPn lin addr)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_RING_CHK, imm=1, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="exc_ring_sw")
    # Same-ring IDT interrupt/exception
    u.emit(alu=ALU_PASS_B, b=R_EFLAGS, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_SEG_SEL, seg=SEG_CS)
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_EIP, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_HAS_ERR, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="exc_no_err1")
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_ERR, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.label("exc_no_err1")
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=1, sz=SZ_32)
    u.emit(alu=ALU_FLAG_OP, imm=14) # imm=14: clear VM, RF, NT, TF (and IF if interrupt gate)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)
    # Ring switch (or V86 -> Ring 0) IDT delivery!
    u.label("exc_ring_sw")
    u.emit(alu=ALU_PASS_B, dst=R_T6, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32) # new ESP
    u.emit(alu=ALU_PASS_B, dst=R_T7, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_16) # new SS sel
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_SEG_SEL, seg=SEG_SS) # old SS
    u.emit(alu=ALU_PASS_A, dst=R_T3, a=R_ESP, sz=SZ_32)       # old ESP
    # Install new CS, update CPL, save old CS & old VM flag in meta regs!
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=3, sz=SZ_32)
    # Load new SS from TSS
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_T7, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T0, a=R_T2, aux=SEGLD_DESC_ADDR, imm=3, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T0, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T0, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=SEG_SS, aux=SEGLD_DATA, imm=1)
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_T6, sz=SZ_32)
    # Check if we came from V86 (EFLAGS.VM == 1): if so push GS, FS, DS, ES and zero them!
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, a=R_T0, b=R_UIMM, imm=2, fl=FL_U, sz=SZ_32) # bit 1 = VM
    u.emit(br=BR_UBR_Z, tgt="exc_not_v86")
    for s in [SEG_GS, SEG_FS, SEG_DS, SEG_ES]:
        u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, seg=s)
        u.emit(alu=ALU_PASS_B, b=R_T0, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SEG_LD, aux=SEGLD_V86_SEG, imm=0) # zero ES/DS/FS/GS
    u.label("exc_not_v86")
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10) # old SS
    u.emit(alu=ALU_PASS_B, b=R_T3, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10) # old ESP
    u.emit(alu=ALU_PASS_B, b=R_EFLAGS, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_INST_META, aux=4, sz=SZ_16)             # old CS
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_EIP, sz=SZ_32)                      # old EIP
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_HAS_ERR, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="exc_no_err2")
    u.emit(alu=ALU_SYS_RD, dst=R_T5, imm=SYS_EXC_ERR, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, b=R_T5, seg=SEG_SS, mem=MEM_WR_SEG, agu=AGU_PUSH, aux=10)
    u.label("exc_no_err2")
    u.emit(alu=ALU_FLAG_OP, imm=14)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)
    # IDT Task Gate
    u.label("exc_tgate")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_UIMM, imm=1, sz=SZ_32)
    u.emit(br=BR_UBR_ALW, tgt="UROM_TASK_SWITCH")

    # 1056: UROM_IRET (CF): Real, V86(+VME), PMode same-ring, outer-ring, return-to-V86, NT task switch!
    u.org(ENTRIES["UROM_IRET"], "UROM_IRET")
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_CMP, a=R_T7, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="iret_pm")
    # Real mode or V86 mode IRET
    u.emit(alu=ALU_FLAG_OP, imm=15) # imm=15: V86 IOPL/VME pre-check (#GP(0) if V86 & IOPL<3 & !VME)
    u.emit(alu=ALU_PASS_B, dst=R_T4, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP)
    u.emit(alu=ALU_FLAG_OP, a=R_T5, imm=11) # apply popped EFLAGS (VME VIF restore if V86 & IOPL<3)
    u.emit(alu=ALU_SEG_LD, a=R_T2, seg=SEG_CS, aux=SEGLD_REAL, imm=1)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    # Protected mode IRET
    u.label("iret_pm")
    # Check EFLAGS.NT == 1 (nested task return)
    u.emit(alu=ALU_DESC_CHK, dst=R_T3, fl=FL_U, imm=8, sz=SZ_32) # imm=8: if NT==1 -> uzf=1, T3=TR.base
    u.emit(br=BR_UBR_Z, tgt="iret_nt")
    u.emit(alu=ALU_PASS_B, dst=R_T4, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # new EIP
    u.emit(alu=ALU_PASS_B, dst=R_T2, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # new CS
    u.emit(alu=ALU_PASS_B, dst=R_T5, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # new EFLAGS
    # Check return to V86 (new_EFLAGS.VM == 1 && CPL == 0)
    u.emit(alu=ALU_DESC_CHK, a=R_T5, fl=FL_U, imm=9, sz=SZ_32) # imm=9: uzf=1 if returning to V86!
    u.emit(br=BR_UBR_Z, tgt="iret_to_v86")
    # Normal PMode IRET
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, fl=FL_U, aux=SEGLD_RET_CS, imm=0, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="iret_outer")
    u.emit(alu=ALU_FLAG_OP, a=R_T5, imm=11)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    u.label("iret_outer")
    u.emit(alu=ALU_PASS_B, dst=R_T6, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # outer ESP
    u.emit(alu=ALU_PASS_B, dst=R_T7, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP) # outer SS
    u.emit(alu=ALU_FLAG_OP, a=R_T5, imm=11) # apply flags BEFORE dropping CPL!
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_RET_CS, imm=1, sz=SZ_32) # install CS, new CPL, scrub segs
    u.emit(alu=ALU_PASS_A, dst=R_T2, a=R_T7, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=SEG_SS, aux=SEGLD_DATA, imm=1)
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_T6, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)
    # Return from Ring 0 to V86 mode: pop ESP, SS, ES, DS, FS, GS (all 32-bit slots on stack!)
    u.label("iret_to_v86")
    u.emit(alu=ALU_PASS_B, dst=R_T6, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 ESP
    u.emit(alu=ALU_PASS_B, dst=R_T7, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 SS
    u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 ES
    u.emit(alu=ALU_PASS_B, dst=R_T1, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 DS
    u.emit(alu=ALU_PASS_B, dst=R_T3, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 FS
    u.emit(alu=ALU_PASS_B, dst=R_EAX, b=R_EAX, sz=SZ_32) # keep EAX untouched; pop GS into T3 after loading FS
    u.emit(alu=ALU_SEG_LD, a=R_T0, seg=SEG_ES, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_SEG_LD, a=R_T1, seg=SEG_DS, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_SEG_LD, a=R_T3, seg=SEG_FS, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_PASS_B, dst=R_T3, b=R_MEM, seg=SEG_SS, mem=MEM_RD_SEG, agu=AGU_POP, sz=SZ_32) # V86 GS
    u.emit(alu=ALU_SEG_LD, a=R_T3, seg=SEG_GS, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_SEG_LD, a=R_T7, seg=SEG_SS, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_SEG_LD, a=R_T2, seg=SEG_CS, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_T6, sz=SZ_32)
    u.emit(alu=ALU_FLAG_OP, a=R_T5, imm=11) # sets VM=1, CPL=3!
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_16, end=1)
    # Nested task IRET (NT==1): read backlink TSS selector from TR.base+0
    u.label("iret_nt")
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, dst=R_T5, a=R_UIMM, imm=2, sz=SZ_32) # T5=2 -> IRET task switch!
    u.emit(br=BR_UBR_ALW, tgt="UROM_TASK_SWITCH")

    # 1184: UROM_TASK_SWITCH (32-bit TSS hardware task switch!)
    # Inputs: T0/T1 = new TSS desc, T2 = new TSS sel, T3 = new TSS desc lin addr, T5 = 0(JMP)/1(CALL/INT)/2(IRET)
    u.org(ENTRIES["UROM_TASK_SWITCH"], "UROM_TASK_SWITCH")
    # Validate new TSS desc (avail for JMP/CALL, busy for IRET), return new TSS base in T6, old TSS base in T7
    u.emit(alu=ALU_SEG_LD, dst=R_T6, a=R_T0, b=R_T1, aux=SEGLD_TSS_CHK, imm=0, sz=SZ_32) # validates & saves new TSS info
    u.emit(alu=ALU_SYS_RD, dst=R_T7, imm=SYS_TR_BASE, sz=SZ_32) # T7 = old TSS base
    # Save old task state into old 32-bit TSS (EIP+32, EFLAGS+36, EAX..EDI+40..68, ES..GS+72..92)
    u.emit(alu=ALU_PASS_B, a=R_T7, b=R_NEXT_EIP, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=32, sz=SZ_32)
    # If IRET (T5==2), clear NT in saved EFLAGS; store EFLAGS at +36
    u.emit(alu=ALU_DESC_CHK, dst=R_T4, a=R_EFLAGS, b=R_T5, imm=10, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T4, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=36, sz=SZ_32)
    for idx, reg in enumerate([R_EAX, R_ECX, R_EDX, R_EBX, R_ESP, R_EBP, R_ESI, R_EDI]):
        u.emit(alu=ALU_PASS_B, a=R_T7, b=reg, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=40 + idx*4, sz=SZ_32)
    for idx, s in enumerate([SEG_ES, SEG_CS, SEG_SS, SEG_DS, SEG_FS, SEG_GS]):
        u.emit(alu=ALU_PASS_B, dst=R_T4, b=R_SEG_SEL, seg=s, sz=SZ_16)
        u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T4, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=72 + idx*4, sz=SZ_16)
    # Update old TSS busy bit (clear on JMP/IRET) & set new TSS busy bit in GDT!
    u.emit(alu=ALU_CMP, a=R_T5, b=R_UIMM, imm=1, fl=FL_U, sz=SZ_32) # CALL/INT keeps old busy & writes backlink!
    u.emit(br=BR_UBR_Z, tgt="tsw_backlink")
    # Clear old TSS busy bit in GDT
    u.emit(alu=ALU_SYS_RD, dst=R_T4, imm=SYS_TR_SEL, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T4, a=R_T4, aux=SEGLD_DESC_ADDR, imm=2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T7, a=R_T4, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_AND, dst=R_T7, a=R_T7, b=R_UIMM, imm=0x5FF, aux=12, sz=SZ_32) # clear bit 9 (busy = 0x200)
    u.emit(alu=ALU_PASS_B, a=R_T4, b=R_T7, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(br=BR_UBR_ALW, tgt="tsw_mark_new")
    u.label("tsw_backlink")
    u.emit(alu=ALU_SYS_RD, dst=R_T4, imm=SYS_TR_SEL, sz=SZ_16)
    u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T4, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_16) # new TSS backlink = old TR
    u.label("tsw_mark_new")
    # Set new TSS busy bit (bit 9) in GDT & install new TR + CR0.TS=1
    u.emit(alu=ALU_OR, dst=R_T1, a=R_T1, b=R_UIMM, imm=0x200, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T3, b=R_T1, mem=MEM_WR_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_TSS_CHK, imm=1, sz=SZ_32) # imm=1: install new TR, set CR0.TS=1
    # Load new CR3 (+28), EIP (+32 -> T4), EFLAGS (+36), GPRs (+40..68)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=28, sz=SZ_32)
    u.emit(alu=ALU_SYS_WR, a=R_T0, imm=SYS_CR3, aux=14, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T7, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=36, sz=SZ_32) # new EFLAGS
    u.emit(alu=ALU_DESC_CHK, a=R_T7, b=R_T5, imm=11, sz=SZ_32) # imm=11: load new EFLAGS (set NT if T5==1)
    for idx, reg in enumerate([R_EAX, R_ECX, R_EDX, R_EBX, R_ESP, R_EBP, R_ESI, R_EDI]):
        u.emit(alu=ALU_PASS_B, dst=reg, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=40 + idx*4, sz=SZ_32)
    # Load new LDTR (+96)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=96, sz=SZ_16)
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, imm=3, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="tsw_ldtr_null")
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.label("tsw_ldtr_null")
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_LDTR, imm=1, sz=SZ_32) # imm=1: force LDTR
    # Load CS (+76), SS (+80), ES (+72), DS (+84), FS (+88), GS (+92)
    # Load CS first so CPL is established for data/stack segment checks!
    u.emit(br=BR_UBR_ALW, tgt="tsw_load_segs")
    u.label("tsw_pm_cs")
    u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, aux=SEGLD_DESC_ADDR, imm=3, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, aux=SEGLD_CODE, imm=4, sz=SZ_32) # imm=4: TSS CS install (sets CPL=CS.RPL)
    for seg_i, off in [(SEG_SS, 80), (SEG_ES, 72), (SEG_DS, 84), (SEG_FS, 88), (SEG_GS, 92)]:
        lbl = f"tsw_s{seg_i}"
        u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=off, sz=SZ_16)
        u.emit(alu=ALU_SEG_LD, dst=R_T3, a=R_T2, fl=FL_U, aux=SEGLD_DESC_ADDR, imm=3, sz=SZ_32)
        u.emit(br=BR_UBR_Z, tgt=lbl)
        u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=0, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T3, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=4, sz=SZ_32)
        u.label(lbl)
        u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=seg_i, aux=SEGLD_DATA, imm=1)
    # Finally fetch new EIP (+32) and jump!
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=32, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)

    # 1408: UROM_SMM_ENTER (Intel 243192 Ch. 12: Rev 32'h0002_0000, 512B map at SMBASE+0xFE00)
    u.org(ENTRIES["UROM_SMM_ENTER"], "UROM_SMM_ENTER")
    u.emit(alu=ALU_SMM_OP, imm=0) # Emit HOST_SPEC_SMIACK, set in_smm=1 (smiact_n=0)
    # T6 = SMBASE + 0xFE00, T7 = SMBASE + 0xFF00 (note 11-bit signed imm supports -1024..+1023 -> 0..+255 easily!)
    u.emit(alu=ALU_SYS_RD, dst=R_T6, imm=SYS_SMBASE, sz=SZ_32)
    u.emit(alu=ALU_ADD, dst=R_T6, a=R_T6, b=R_UIMM, imm=0x200, aux=13, sz=SZ_32) # aux=13: add 0xFE00!
    u.emit(alu=ALU_ADD, dst=R_T7, a=R_T6, b=R_UIMM, imm=0x100, sz=SZ_32)         # T7 = SMBASE + 0xFF00
    # Architectural 512B state save map (offsets from SMBASE+0xFF00):
    smm_arch_sys = [
        (0xFC, SYS_CR0), (0xF8, SYS_CR3), (0xCC, SYS_DR6), (0xC8, SYS_DR7),
        (0xC4, SYS_TR_SEL), (0xC0, SYS_LDTR_SEL),
    ]
    for off, sreg in smm_arch_sys:
        u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=sreg, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T7, b=R_EFLAGS, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=0xF4, sz=SZ_32)
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_EXC_EIP, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=0xF0, sz=SZ_32)
    for off, reg in [(0xEC, R_EDI), (0xE8, R_ESI), (0xE4, R_EBP), (0xE0, R_ESP),
                     (0xDC, R_EBX), (0xD8, R_EDX), (0xD4, R_ECX), (0xD0, R_EAX)]:
        u.emit(alu=ALU_PASS_B, a=R_T7, b=reg, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
    for off, seg_i in [(0xBC, SEG_GS), (0xB8, SEG_FS), (0xB4, SEG_DS),
                       (0xB0, SEG_SS), (0xAC, SEG_CS), (0xA8, SEG_ES)]:
        u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_SEL, seg=seg_i, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
    # +0xFF00: {auto_halt_16, io_restart_16=0}
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_SMM_HALT, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T7, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=0x00, sz=SZ_32)
    # +0xFEFC: SMM Rev ID = 32'h0002_0000; +0xFEF8: SMBASE
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_SMM_REV, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=0xFC, sz=SZ_32)
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_SMBASE, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=0xF8, sz=SZ_32)
    # Hidden descriptor caches & CR4/GDTR/IDTR/CPL/io_restart_eip in +0xFE00..+0xFE7C
    off_h = 0
    for seg_i in range(8):
        u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_BASE, seg=seg_i, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off_h, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_LIM, seg=seg_i, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off_h+4, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, dst=R_T0, b=R_SEG_AR, seg=seg_i, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off_h+8, sz=SZ_32)
        off_h += 12
    for sreg in [SYS_GDTR_BASE, SYS_GDTR_LIM, SYS_IDTR_BASE, SYS_IDTR_LIM, SYS_CR4, SYS_CPL, SYS_IO_RESTART]:
        u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=sreg, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, a=R_T6, b=R_T0, mem=MEM_WR_PHYS, agu=AGU_A_IMM, imm=off_h, sz=SZ_32)
        off_h += 4
    # Switch to SMM Real-mode big flat (CS.base=SMBASE, EIP=0x8000) and redirect!
    u.emit(alu=ALU_SMM_OP, dst=R_T4, imm=1, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)

    # 1600: UROM_RSM (0F AA): Restore 512B SMM state map, apply SMBASE reloc, Auto-HALT & I/O restart!
    u.org(ENTRIES["UROM_RSM"], "UROM_RSM")
    u.emit(alu=ALU_SMM_OP, imm=2) # Check in_smm == 1 else #UD!
    u.emit(alu=ALU_SYS_RD, dst=R_T6, imm=SYS_SMBASE, sz=SZ_32)
    u.emit(alu=ALU_ADD, dst=R_T6, a=R_T6, b=R_UIMM, imm=0x200, aux=13, sz=SZ_32)
    u.emit(alu=ALU_ADD, dst=R_T7, a=R_T6, b=R_UIMM, imm=0x100, sz=SZ_32)
    # Restore hidden descriptors first
    off_h = 0
    for seg_i in range(8):
        u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T6, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off_h, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, dst=R_T1, a=R_T6, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off_h+4, sz=SZ_32)
        u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T6, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off_h+8, sz=SZ_32)
        u.emit(alu=ALU_SEG_LD, a=R_T0, b=R_T1, seg=seg_i, aux=SEGLD_HIDDEN_WR, sz=SZ_32)
        off_h += 12
    for sreg in [SYS_GDTR_BASE, SYS_GDTR_LIM, SYS_IDTR_BASE, SYS_IDTR_LIM, SYS_CR4, SYS_CPL, SYS_IO_RESTART]:
        u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T6, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off_h, sz=SZ_32)
        u.emit(alu=ALU_SYS_WR, a=R_T0, imm=sreg, aux=14, sz=SZ_32) # aux=14: direct SMM restore (bypass CPL check)
        off_h += 4
    # Relocate SMBASE from +0xFEF8!
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T6, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=0xF8, sz=SZ_32)
    u.emit(alu=ALU_SYS_WR, a=R_T0, imm=SYS_SMBASE, aux=14, sz=SZ_32)
    # Read Auto-HALT & I/O Restart slots at +0xFF00 -> T5
    u.emit(alu=ALU_PASS_B, dst=R_T5, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=0x00, sz=SZ_32)
    # Restore architectural selectors (updates sel field without disturbing hidden cache!)
    for off, seg_i in [(0xBC, SEG_GS), (0xB8, SEG_FS), (0xB4, SEG_DS),
                       (0xB0, SEG_SS), (0xAC, SEG_CS), (0xA8, SEG_ES),
                       (0xC0, SEG_LDTR), (0xC4, SEG_TR)]:
        u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
        u.emit(alu=ALU_SEG_LD, a=R_T0, seg=seg_i, aux=SEGLD_HIDDEN_WR, imm=1, sz=SZ_32) # imm=1: sel only
    # Restore CR0, CR3, DR6, DR7
    for off, sreg in [(0xFC, SYS_CR0), (0xF8, SYS_CR3), (0xCC, SYS_DR6), (0xC8, SYS_DR7)]:
        u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
        u.emit(alu=ALU_SYS_WR, a=R_T0, imm=sreg, aux=14, sz=SZ_32)
    # Restore EFLAGS & GPRs
    u.emit(alu=ALU_PASS_B, dst=R_T0, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=0xF4, sz=SZ_32)
    u.emit(alu=ALU_FLAG_OP, a=R_T0, imm=11, aux=14)
    for off, reg in [(0xEC, R_EDI), (0xE8, R_ESI), (0xE4, R_EBP), (0xE0, R_ESP),
                     (0xDC, R_EBX), (0xD8, R_EDX), (0xD4, R_ECX), (0xD0, R_EAX)]:
        u.emit(alu=ALU_PASS_B, dst=reg, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=off, sz=SZ_32)
    # Restore EIP (+0xFFF0 -> T4) & finish RSM (applies Auto-HALT / I/O restart, clears in_smm!)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T7, b=R_MEM, mem=MEM_RD_PHYS, agu=AGU_A_IMM, imm=0xF0, sz=SZ_32)
    u.emit(alu=ALU_SMM_OP, dst=R_T4, a=R_T4, b=R_T5, imm=3, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_32, end=1)

    # 1800: UROM_FPU_OP (D8..DF, 9B FWAIT, 0F 60..7F / 77 MMX)
    u.org(ENTRIES["UROM_FPU_OP"], "UROM_FPU_OP")
    u.emit(alu=ALU_FPU_MMX, a=R_EA, b=R_INST_RM, imm=0, end=1)

    # 1824: UROM_FPU_ENV_SAVE (FSAVE / FNSAVE / FSTENV / FNSTENV): 14 / 28 / 94 / 108-byte env_rd stream
    u.org(ENTRIES["UROM_FPU_ENV_SAVE"], "UROM_FPU_ENV_SAVE")
    u.emit(alu=ALU_FPU_MMX, dst=R_T2, a=R_EA, imm=3, sz=SZ_32) # #NM check, wait FDIV, latch fsave/fstenv, T2=EA
    u.emit(alu=ALU_PASS_A,  dst=R_T3, a=R_ZERO, sz=SZ_32)      # env_idx = 0
    u.label("fpu_save_lp")
    u.emit(alu=ALU_FPU_MMX, dst=R_T0, a=R_T3, fl=FL_U, imm=1, sz=SZ_32) # imm=1: env_rd_valid, uzf=1 on last idx
    u.emit(br=BR_UBR_Z, tgt="fpu_save_last")
    u.emit(alu=ALU_PASS_B,  a=R_T2, b=R_T0, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_ADD,     dst=R_T2, a=R_T2, b=R_UIMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_INC,     dst=R_T3, a=R_T3, sz=SZ_32, br=BR_UBR_ALW, tgt="fpu_save_lp")
    u.label("fpu_save_last")
    u.emit(alu=ALU_PASS_B,  a=R_T2, b=R_T0, mem=MEM_WR_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32, aux=7, end=1)

    # 1856: UROM_FPU_ENV_RSTOR (FRSTOR / FLDENV): 14 / 28 / 94 / 108-byte env_wr stream
    u.org(ENTRIES["UROM_FPU_ENV_RSTOR"], "UROM_FPU_ENV_RSTOR")
    u.emit(alu=ALU_FPU_MMX, dst=R_T2, a=R_EA, imm=3, sz=SZ_32) # #NM check, wait FDIV, T2=EA
    u.emit(alu=ALU_PASS_A,  dst=R_T3, a=R_ZERO, sz=SZ_32)
    u.label("fpu_rstor_lp")
    u.emit(alu=ALU_PASS_B,  dst=R_T0, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32)
    u.emit(alu=ALU_FPU_MMX, a=R_T3, b=R_T0, fl=FL_U, imm=2, sz=SZ_32) # imm=2: env_wr_valid, uzf=1 on (max_idx - 1)
    u.emit(alu=ALU_ADD,     dst=R_T2, a=R_T2, b=R_UIMM, imm=4, sz=SZ_32)
    u.emit(alu=ALU_INC,     dst=R_T3, a=R_T3, sz=SZ_32)
    u.emit(br=BR_UBR_NZ, tgt="fpu_rstor_lp")
    u.emit(alu=ALU_PASS_B,  dst=R_T0, a=R_T2, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_IMM, imm=0, sz=SZ_32, aux=7)
    u.emit(alu=ALU_FPU_MMX, a=R_T3, b=R_T0, imm=2, sz=SZ_32, end=1)

    # 1900: UROM_EXC_UD / UROM_EXC_GP0
    u.org(ENTRIES["UROM_EXC_UD"], "UROM_EXC_UD")
    u.emit(alu=ALU_EXC_RAISE, imm=6, end=1)
    u.org(ENTRIES["UROM_EXC_GP0"], "UROM_EXC_GP0")
    u.emit(alu=ALU_EXC_RAISE, imm=13, end=1)

    # 1912: UROM_BT16_MEM (0F A3 [mem], r16): byte_off = (sext16(reg) >>> 4) * 2
    u.org(ENTRIES["UROM_BT16_MEM"], "UROM_BT16_MEM")
    u.emit(alu=ALU_PASS_A,  dst=R_T1, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_MOVSX16, dst=R_T0, b=R_INST_REG, sz=SZ_32)
    u.emit(alu=ALU_SAR,     dst=R_T0, a=R_T0, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_AND,     dst=R_T0, a=R_T0, b=R_UIMM, imm=-2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B,  dst=R_T2, a=R_T1, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, aux=9)
    u.emit(alu=ALU_BT,      a=R_T2, b=R_INST_REG, fl=FL_ARCH, end=1)

    # 1924: UROM_BT32_MEM (0F A3 [mem], r32): byte_off = (reg >>> 5) * 4
    u.org(ENTRIES["UROM_BT32_MEM"], "UROM_BT32_MEM")
    u.emit(alu=ALU_PASS_A, dst=R_T1, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_SAR,    dst=R_T0, a=R_INST_REG, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_AND,    dst=R_T0, a=R_T0, b=R_UIMM, imm=-4, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T1, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, aux=9)
    u.emit(alu=ALU_BT,     a=R_T2, b=R_INST_REG, fl=FL_ARCH, end=1)

    # 1936: UROM_BTRMW16_MEM (0F AB/B3/BB [mem], r16)
    u.org(ENTRIES["UROM_BTRMW16_MEM"], "UROM_BTRMW16_MEM")
    u.emit(alu=ALU_PASS_A,  dst=R_T1, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_MOVSX16, dst=R_T0, b=R_INST_REG, sz=SZ_32)
    u.emit(alu=ALU_SAR,     dst=R_T0, a=R_T0, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_AND,     dst=R_T0, a=R_T0, b=R_UIMM, imm=-2, sz=SZ_32)
    u.emit(alu=ALU_PASS_B,  dst=R_T2, a=R_T1, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, aux=9)
    u.emit(alu=ALU_NOP,     dst=R_T2, a=R_T2, b=R_INST_REG, fl=FL_ARCH, aux=AUX_INST_ALU)
    u.emit(alu=ALU_PASS_B,  a=R_T1, b=R_T2, mem=MEM_WR_SEG, agu=AGU_A_B, aux=9, end=1)

    # 1948: UROM_BTRMW32_MEM (0F AB/B3/BB [mem], r32)
    u.org(ENTRIES["UROM_BTRMW32_MEM"], "UROM_BTRMW32_MEM")
    u.emit(alu=ALU_PASS_A, dst=R_T1, a=R_EA, sz=SZ_32)
    u.emit(alu=ALU_SAR,    dst=R_T0, a=R_INST_REG, b=R_UIMM, imm=3, sz=SZ_32)
    u.emit(alu=ALU_AND,    dst=R_T0, a=R_T0, b=R_UIMM, imm=-4, sz=SZ_32)
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T1, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, aux=9)
    u.emit(alu=ALU_NOP,    dst=R_T2, a=R_T2, b=R_INST_REG, fl=FL_ARCH, aux=AUX_INST_ALU)
    u.emit(alu=ALU_PASS_B, a=R_T1, b=R_T2, mem=MEM_WR_SEG, agu=AGU_A_B, aux=9, end=1)

    # 1960: UROM_FPU_LD80 (DB /5 FLD m80fp, DF /4 FBLD m80bcd): 64b [EA+0] + 16b [EA+8]
    u.org(ENTRIES["UROM_FPU_LD80"], "UROM_FPU_LD80")
    u.emit(alu=ALU_FPU_MMX, dst=R_T1, a=R_EA, imm=4, sz=SZ_32) # #NM check + T1 = EA
    u.emit(alu=ALU_PASS_B,  dst=R_T0, b=R_UIMM, imm=8, sz=SZ_32)
    u.emit(alu=ALU_PASS_B,  dst=R_T2, a=R_T1, b=R_MEM, mem=MEM_RD_SEG, agu=AGU_A_B, aux=9, sz=SZ_16)
    u.emit(alu=ALU_FPU_MMX, a=R_T2, mem=MEM_RD_SEG, agu=AGU_INST_EA, imm=5, sz=SZ_32, end=1)

    # 1976: UROM_FPU_ST80 (DB /7 FSTP m80fp, DF /6 FBSTP m80bcd): pre-check [EA+0..7] & [EA+8..9], store 64b + 16b
    u.org(ENTRIES["UROM_FPU_ST80"], "UROM_FPU_ST80")
    u.emit(alu=ALU_FPU_MMX, dst=R_T1, a=R_EA, imm=4, sz=SZ_32) # #NM check + T1 = EA
    u.emit(alu=ALU_PASS_B,  dst=R_T0, b=R_UIMM, imm=8, sz=SZ_32)
    u.emit(alu=ALU_FPU_MMX, mem=MEM_WR_SEG, agu=AGU_INST_EA, imm=8, sz=SZ_32)            # pre-check [EA+0..7]
    u.emit(alu=ALU_FPU_MMX, a=R_T1, mem=MEM_WR_SEG, agu=AGU_A_B, aux=9, imm=6, sz=SZ_16) # pre-check [EA+8..9]
    u.emit(alu=ALU_FPU_MMX, dst=R_T2, fl=FL_U, mem=MEM_WR_SEG, agu=AGU_INST_EA, imm=7, sz=SZ_32)
    u.emit(br=BR_UBR_Z, tgt="fpu_st80_skip")
    u.emit(alu=ALU_PASS_B,  a=R_T1, b=R_T2, mem=MEM_WR_SEG, agu=AGU_A_B, aux=9, sz=SZ_16, end=1)
    u.label("fpu_st80_skip")
    u.emit(alu=ALU_NOP, end=1)

    # UROM_TASK_SWITCH segment-install tail (V86 real-style 16-bit segments vs Protected Mode descriptors)
    u.label("tsw_load_segs")
    u.emit(alu=ALU_SYS_RD, dst=R_T0, imm=SYS_MODE_FLAGS, sz=SZ_32)
    u.emit(alu=ALU_AND, a=R_T0, b=R_UIMM, imm=2, fl=FL_U, sz=SZ_32) # bit 1 = EFLAGS.VM
    u.emit(br=BR_UBR_NZ, tgt="tsw_v86_segs")
    u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=76, sz=SZ_16)
    u.emit(br=BR_UBR_ALW, tgt="tsw_pm_cs")
    u.label("tsw_v86_segs")
    for seg_i, off in [(SEG_ES, 72), (SEG_CS, 76), (SEG_SS, 80), (SEG_DS, 84), (SEG_FS, 88), (SEG_GS, 92)]:
        u.emit(alu=ALU_PASS_B, dst=R_T2, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=off, sz=SZ_16)
        u.emit(alu=ALU_SEG_LD, a=R_T2, seg=seg_i, aux=SEGLD_V86_SEG, imm=1)
    u.emit(alu=ALU_PASS_B, dst=R_T4, a=R_T6, b=R_MEM, mem=MEM_RD_LIN, agu=AGU_A_IMM, imm=32, sz=SZ_32)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, sz=SZ_16, end=1)

    u.label("fret_outer_tail")
    u.emit(alu=ALU_PASS_A, dst=R_ESP, a=R_T6, sz=SZ_32)
    u.emit(alu=ALU_ADD, dst=R_ESP, a=R_ESP, b=R_INST_IMM, aux=11)
    u.emit(alu=ALU_PASS_A, a=R_T4, br=BR_ARCH_JMP, end=1)

    u.resolve()
    return u.rom


def emit_sv(rom, out_path):
    lines = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2026 bender",
        "//",
        "// 1K x 64 M10K Microcode ROM for the Intel Pentium MMX (P55C) integer core.",
        "// Generated by sim/p1a/gen_urom.py. Strictly reset-free synchronous read.",
        "// Reference: Intel Pentium Processor Family Developer's Manual (241428 / 243192).",
        "",
        "module p55c_urom",
        "    import cpu_p55c_pkg::*;",
        "(",
        "    input  logic        clk_cpu,",
        "    input  logic [10:0] addr,",
        "    output uop_t        uop_q",
        ");",
        "",
        '    (* romstyle = "M10K" *) logic [63:0] rom [0:1023];',
        "    logic [63:0] rom_q;",
        "",
        "    initial begin",
        "        for (int i = 0; i < 1024; i = i + 1) begin",
        "            rom[i] = 64'h8000_0000_0000_0000;",
        "        end",
    ]
    for addr in sorted(rom.keys()):
        lines.append(f"        rom[{addr}] = 64'h{rom[addr]:016X};")
    lines.extend([
        "    end",
        "",
        "    always_ff @(posedge clk_cpu) begin",
        "        rom_q <= rom[addr[9:0]];",
        "    end",
        "",
        "    assign uop_q = uop_t'(rom_q);",
        "",
        "endmodule",
        "",
    ])
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"Generated {out_path} with {len(rom)} micro-ops (max addr {max(rom.keys())}/1023)")


if __name__ == "__main__":
    rom = build_rom()
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    emit_sv(rom, os.path.join(root, "rtl", "cpu", "p55c_urom.sv"))
