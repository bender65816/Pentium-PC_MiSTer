/* Dhrystone 2.1 Module 1 (dhry_1.c) - Bare-metal self-checking P55C harness.
 * Compiled with: gcc -m32 -march=pentium-mmx -O2 -fno-inline
 */

#include "dhry.h"

Rec_Pointer Ptr_Glob, Next_Ptr_Glob;
int         Int_Glob;
Boolean     Bool_Glob;
char        Ch_1_Glob, Ch_2_Glob;
int         Arr_1_Glob[50];
int         Arr_2_Glob[50][50];

static Rec_Type Rec_Storage_1;
static Rec_Type Rec_Storage_2;

void Proc_1(Rec_Pointer Ptr_Val_Par);
void Proc_2(One_Fifty *Int_Par_Ref);
void Proc_3(Rec_Pointer *Ptr_Ref_Par);
void Proc_4(void);
void Proc_5(void);

static inline void outb(uint16_t port, uint8_t val) {
    __asm__ volatile("outb %0, %1" :: "a"(val), "Nd"(port));
}

static inline void outl(uint16_t port, uint32_t val) {
    __asm__ volatile("outl %0, %1" :: "a"(val), "Nd"(port));
}

static inline uint64_t rdtsc64(void) {
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static inline uint64_t rdmsr64(uint32_t msr) {
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static void uart_puts(const char *s) {
    while (*s) outb(0x3F8, (uint8_t)*s++);
}

static void uart_put_u32(uint32_t v) {
    char buf[12];
    int n = 0;
    if (v == 0) {
        outb(0x3F8, '0');
        return;
    }
    while (v > 0) {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0) outb(0x3F8, (uint8_t)buf[--n]);
}

static void qa_report(uint32_t id, uint32_t exp, uint32_t act) {
    outl(0x90, id);
    outl(0x94, exp);
    outl(0x98, act);
    outl(0x9C, 0u);
    outl(0xA0, (exp == act) ? 1u : 2u);
}

char *dhry_strcpy(char *dst, const char *src) {
    char *d = dst;
    while ((*d++ = *src++) != '\0') {}
    return dst;
}

int dhry_strcmp(const char *s1, const char *s2) {
    while (*s1 && (*s1 == *s2)) {
        ++s1;
        ++s2;
    }
    return (int)(unsigned char)*s1 - (int)(unsigned char)*s2;
}

void *memcpy(void *dst, const void *src, size_t n) {
    uint32_t *d32 = (uint32_t *)dst;
    const uint32_t *s32 = (const uint32_t *)src;
    while (n >= 4) {
        *d32++ = *s32++;
        n -= 4;
    }
    uint8_t *d8 = (uint8_t *)d32;
    const uint8_t *s8 = (const uint8_t *)s32;
    while (n-- > 0) *d8++ = *s8++;
    return dst;
}

static void run_dhrystone_loops(int Number_Of_Runs,
                                One_Fifty *out_Int_1,
                                One_Fifty *out_Int_2,
                                One_Fifty *out_Int_3,
                                Enumeration *out_Enum,
                                Str_30 Str_1_Loc,
                                Str_30 Str_2_Loc) {
    One_Fifty   Int_1_Loc = 0;
    One_Fifty   Int_2_Loc = 0;
    One_Fifty   Int_3_Loc = 0;
    char        Ch_Index;
    Enumeration Enum_Loc = Ident_1;
    int         Run_Index;

    Next_Ptr_Glob = &Rec_Storage_2;
    Ptr_Glob      = &Rec_Storage_1;

    Ptr_Glob->Ptr_Comp                    = Next_Ptr_Glob;
    Ptr_Glob->Discr                       = Ident_1;
    Ptr_Glob->variant.var_1.Enum_Comp     = Ident_3;
    Ptr_Glob->variant.var_1.Int_Comp      = 40;
    dhry_strcpy(Ptr_Glob->variant.var_1.Str_Comp, "DHRYSTONE PROGRAM, SOME STRING");
    dhry_strcpy(Str_1_Loc, "DHRYSTONE PROGRAM, 1'ST STRING");

    Arr_2_Glob[8][7] = 10;

    for (Run_Index = 1; Run_Index <= Number_Of_Runs; ++Run_Index) {
        Proc_5();
        Proc_4();
        Int_1_Loc = 2;
        Int_2_Loc = 3;
        dhry_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 2'ND STRING");
        Enum_Loc = Ident_2;
        Bool_Glob = !Func_2(Str_1_Loc, Str_2_Loc);
        while (Int_1_Loc < Int_2_Loc) {
            Int_3_Loc = 5 * Int_1_Loc - Int_2_Loc;
            Proc_7(Int_1_Loc, Int_2_Loc, &Int_3_Loc);
            Int_1_Loc += 1;
        }
        Proc_8(Arr_1_Glob, Arr_2_Glob, Int_1_Loc, Int_3_Loc);
        Proc_1(Ptr_Glob);
        for (Ch_Index = 'A'; Ch_Index <= Ch_2_Glob; ++Ch_Index) {
            if (Enum_Loc == Func_1(Ch_Index, 'C')) {
                Proc_6(Ident_1, &Enum_Loc);
                dhry_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 3'RD STRING");
                Int_2_Loc = Run_Index;
                Int_Glob = Run_Index;
            }
        }
        Int_2_Loc = Int_2_Loc * Int_1_Loc;
        Int_1_Loc = Int_2_Loc / Int_3_Loc;
        Int_2_Loc = 7 * (Int_2_Loc - Int_3_Loc) - Int_1_Loc;
        Proc_2(&Int_1_Loc);
    }

    *out_Int_1 = Int_1_Loc;
    *out_Int_2 = Int_2_Loc;
    *out_Int_3 = Int_3_Loc;
    *out_Enum  = Enum_Loc;
}

void Proc_1(Rec_Pointer Ptr_Val_Par) {
    Rec_Pointer Next_Record = Ptr_Val_Par->Ptr_Comp;

    *Ptr_Val_Par->Ptr_Comp = *Ptr_Glob;
    Ptr_Val_Par->variant.var_1.Int_Comp = 5;
    Next_Record->variant.var_1.Int_Comp = Ptr_Val_Par->variant.var_1.Int_Comp;
    Next_Record->Ptr_Comp = Ptr_Val_Par->Ptr_Comp;
    Proc_3(&Next_Record->Ptr_Comp);
    if (Next_Record->Discr == Ident_1) {
        Next_Record->variant.var_1.Int_Comp = 6;
        Proc_6(Ptr_Val_Par->variant.var_1.Enum_Comp, &Next_Record->variant.var_1.Enum_Comp);
        Next_Record->Ptr_Comp = Ptr_Glob->Ptr_Comp;
        Proc_7(Next_Record->variant.var_1.Int_Comp, 10, &Next_Record->variant.var_1.Int_Comp);
    } else {
        *Ptr_Val_Par = *Ptr_Val_Par->Ptr_Comp;
    }
}

void Proc_2(One_Fifty *Int_Par_Ref) {
    One_Fifty   Int_Loc;
    Enumeration Enum_Loc = Ident_1;

    Int_Loc = *Int_Par_Ref + 10;
    do {
        if (Ch_1_Glob == 'A') {
            Int_Loc -= 1;
            *Int_Par_Ref = Int_Loc - Int_Glob;
            Enum_Loc = Ident_1;
        }
    } while (Enum_Loc != Ident_1);
}

void Proc_3(Rec_Pointer *Ptr_Ref_Par) {
    if (Ptr_Glob != Null) {
        *Ptr_Ref_Par = Ptr_Glob->Ptr_Comp;
    }
    Proc_7(10, Int_Glob, &Ptr_Glob->variant.var_1.Int_Comp);
}

void Proc_4(void) {
    Boolean Bool_Loc;

    Bool_Loc = (Ch_1_Glob == 'A');
    Bool_Glob = Bool_Loc | Bool_Glob;
    Ch_2_Glob = 'B';
}

void Proc_5(void) {
    Ch_1_Glob = 'A';
    Bool_Glob = false;
}

int c_main(void) {
    const int WARMUP_RUNS = 16;
    const int BENCH_RUNS  = 2000;
    One_Fifty   Int_1_Loc, Int_2_Loc, Int_3_Loc;
    Enumeration Enum_Loc;
    Str_30      Str_1_Loc, Str_2_Loc;

    outb(0x80, 0xD1);
    uart_puts("Dhrystone 2.1 bare-metal benchmark (gcc -m32 -march=pentium-mmx -O2 -fno-inline)...\n");

    // Warm caches & BTB
    run_dhrystone_loops(WARMUP_RUNS, &Int_1_Loc, &Int_2_Loc, &Int_3_Loc, &Enum_Loc, Str_1_Loc, Str_2_Loc);

    // Timed 2,000-iteration Dhrystone 2.1 run with hardware RDTSC + CTR0 (retired insns)
    uint64_t insn0 = rdmsr64(0x12);
    uint64_t cyc0  = rdtsc64();

    run_dhrystone_loops(BENCH_RUNS, &Int_1_Loc, &Int_2_Loc, &Int_3_Loc, &Enum_Loc, Str_1_Loc, Str_2_Loc);

    uint64_t cyc1  = rdtsc64();
    uint64_t insn1 = rdmsr64(0x12);

    uint32_t d_cyc  = (uint32_t)(cyc1 - cyc0);
    uint32_t d_insn = (uint32_t)(insn1 - insn0);

    // Report telemetry to testbench
    outl(0xB4, d_cyc);
    outl(0xB8, d_insn);
    outl(0xBC, (uint32_t)BENCH_RUNS);

    // Self-check all 17 canonical Dhrystone 2.1 final state invariants
    qa_report(0xD001, 5u, (uint32_t)Int_Glob);
    qa_report(0xD002, 1u, (uint32_t)Bool_Glob);
    qa_report(0xD003, (uint32_t)'A', (uint32_t)Ch_1_Glob);
    qa_report(0xD004, (uint32_t)'B', (uint32_t)Ch_2_Glob);
    qa_report(0xD005, 7u, (uint32_t)Arr_1_Glob[8]);
    qa_report(0xD006, (uint32_t)(BENCH_RUNS + 10), (uint32_t)Arr_2_Glob[8][7]);
    qa_report(0xD007, 0u, (uint32_t)Ptr_Glob->Discr);
    qa_report(0xD008, 2u, (uint32_t)Ptr_Glob->variant.var_1.Enum_Comp);
    qa_report(0xD009, 17u, (uint32_t)Ptr_Glob->variant.var_1.Int_Comp);
    qa_report(0xD00A, 0u, (uint32_t)dhry_strcmp(Ptr_Glob->variant.var_1.Str_Comp, "DHRYSTONE PROGRAM, SOME STRING"));
    qa_report(0xD00B, 0u, (uint32_t)Next_Ptr_Glob->Discr);
    qa_report(0xD00C, 1u, (uint32_t)Next_Ptr_Glob->variant.var_1.Enum_Comp);
    qa_report(0xD00D, 18u, (uint32_t)Next_Ptr_Glob->variant.var_1.Int_Comp);
    qa_report(0xD00E, 0u, (uint32_t)dhry_strcmp(Next_Ptr_Glob->variant.var_1.Str_Comp, "DHRYSTONE PROGRAM, SOME STRING"));
    qa_report(0xD00F, 5u, (uint32_t)Int_1_Loc);
    qa_report(0xD010, 13u, (uint32_t)Int_2_Loc);
    qa_report(0xD011, 7u, (uint32_t)Int_3_Loc);
    qa_report(0xD012, 1u, (uint32_t)Enum_Loc);
    qa_report(0xD013, 0u, (uint32_t)dhry_strcmp(Str_1_Loc, "DHRYSTONE PROGRAM, 1'ST STRING"));
    qa_report(0xD014, 0u, (uint32_t)dhry_strcmp(Str_2_Loc, "DHRYSTONE PROGRAM, 2'ND STRING"));

    uart_puts("Dhrystone 2.1 completed: runs=");
    uart_put_u32((uint32_t)BENCH_RUNS);
    uart_puts(" cycles=");
    uart_put_u32(d_cyc);
    uart_puts(" insns=");
    uart_put_u32(d_insn);
    uart_puts(" (");
    uart_put_u32(d_cyc / (uint32_t)BENCH_RUNS);
    uart_puts(" cyc/dhry, ");
    uart_put_u32(d_insn / (uint32_t)BENCH_RUNS);
    uart_puts(" insns/dhry)\n");

    outl(0x84, 0xCAFE0001u);
    return 0;
}
