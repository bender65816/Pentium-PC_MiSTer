// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 8x80-bit physical register file in MLABs with 1-cycle deferred write, 2-stage
// registered FTW tag classify, dedicated environment-read MLAB ports, and rename table.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192)
//            and Intel Architecture MMX Technology Programmer's Manual (243007).

module fpu_regfile
    import fpu_00_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        fninit_we,

    input  logic [2:0]  rd_a_phys,
    input  logic [2:0]  rd_b_phys,
    output logic [79:0] rd_a_data,
    output logic [79:0] rd_b_data,
    output fp_class_e   rd_a_cls,
    output logic        rd_a_ge_16447,
    output logic        rd_a_empty,
    output logic        rd_b_empty,
    output logic [7:0]  st_empty,

    input  logic [2:0]  env_rd_a_phys,
    input  logic [2:0]  env_rd_b_phys,
    output logic [79:0] env_rd_a_data,
    output logic [15:0] env_rd_b_lo16,

    input  logic        data_we,
    input  logic [2:0]  data_phys,
    input  logic [79:0] wr_data,
    input  logic        wr_indef,
    input  logic        wr_keep_tag,

    input  logic        empty_we,
    input  logic [2:0]  empty_phys,

    input  logic        fxch_en,
    input  logic [2:0]  fxch_arch_a,
    input  logic [2:0]  fxch_arch_b,
    input  logic [2:0]  fxch_st_b,

    input  logic        mmx_touch_en,
    input  logic        emms_en,

    input  logic        top_we,
    input  logic [2:0]  top_wdata,

    input  logic        ftw_we,
    input  logic [15:0] ftw_wdata,
    input  logic        rename_reset,

    output logic [2:0]  top_q,
    output logic [15:0] ftw_arch,
    output logic [2:0]  rename_tbl  [0:7],
    output logic [2:0]  st_phys_tbl [0:7]
);

    (* ramstyle = "MLAB, no_rw_check" *) logic [79:0] mem_a     [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [79:0] mem_b     [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [79:0] mem_env_a [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] mem_env_b [0:7];

    (* maxfan = 16 *) logic wr_pend_q;
    logic        wr_pend_tag_we_q, wr_tag_s2_we_q;
    (* maxfan = 16 *) logic [2:0] wr_pend_addr_q;
    logic [2:0]  wr_tag_s2_addr_q;
    logic [1:0]  pend_tag_s2_q;

    logic [1:0]  phys_tag_q   [0:7];
    logic [7:0]  phys_empty_q;
    logic [2:0]  rename_q     [0:7];
    logic [2:0]  st_phys_q    [0:7];

    logic [79:0] wr_pend_data_w;
    logic [1:0]  pend_tag;
    always_comb begin
        if (wr_pend_data_w[78:64] == 15'd0)
            pend_tag = (wr_pend_data_w[63:0] == 64'd0) ? TAG_ZERO : TAG_SPECIAL;
        else if ((wr_pend_data_w[78:64] != 15'h7FFF) && wr_pend_data_w[63])
            pend_tag = TAG_VALID;
        else
            pend_tag = TAG_SPECIAL;
    end

    generate
        if (!DOS_ULTIMATE) begin : gen_pend_std
            (* altera_attribute = "-name ALLOW_SYNCH_CTRL_USAGE OFF" *) logic [79:0] wr_pend_data_q;
            always_ff @(posedge clk_cpu) begin
                if (data_we) wr_pend_data_q <= wr_indef ? FP80_QNAN_IND : wr_data;
            end
            assign wr_pend_data_w = wr_pend_data_q;
        end else begin : gen_pend_ult
            logic [79:0] wr_pend_data_q;
            always_ff @(posedge clk_cpu) begin
                if (data_we) wr_pend_data_q <= wr_indef ? FP80_QNAN_IND : wr_data;
            end
            assign wr_pend_data_w = wr_pend_data_q;
        end
    endgenerate

    // Reset-free MLAB write & deferred data/tag registers
    always_ff @(posedge clk_cpu) begin
        if (wr_pend_q) begin
            mem_a[wr_pend_addr_q]     <= wr_pend_data_w;
            mem_b[wr_pend_addr_q]     <= wr_pend_data_w;
            mem_env_a[wr_pend_addr_q] <= wr_pend_data_w;
            mem_env_b[wr_pend_addr_q] <= wr_pend_data_w[15:0];
        end
        if (wr_pend_tag_we_q) begin
            pend_tag_s2_q    <= pend_tag;
            wr_tag_s2_addr_q <= wr_pend_addr_q;
        end
        if (data_we) begin
            wr_pend_addr_q <= data_phys;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || fninit_we) begin
            wr_pend_q        <= 1'b0;
            wr_pend_tag_we_q <= 1'b0;
            wr_tag_s2_we_q   <= 1'b0;
            top_q            <= 3'd0;
            phys_empty_q     <= 8'hFF;
            for (int i = 0; i < 8; i = i + 1) begin
                rename_q[i]   <= i[2:0];
                st_phys_q[i]  <= i[2:0];
                phys_tag_q[i] <= TAG_EMPTY;
            end
        end else begin
            wr_pend_q        <= data_we;
            wr_pend_tag_we_q <= data_we && !wr_keep_tag && !mmx_touch_en && !emms_en && !ftw_we &&
                                !(empty_we && (empty_phys == data_phys));
            wr_tag_s2_we_q   <= wr_pend_tag_we_q && !mmx_touch_en && !emms_en && !ftw_we &&
                                !(empty_we && (empty_phys == wr_pend_addr_q)) &&
                                !(data_we && (data_phys == wr_pend_addr_q));

            if (mmx_touch_en) top_q <= 3'd0;
            else if (top_we)  top_q <= top_wdata;

            if (rename_reset) begin
                logic [2:0] nt;
                nt = mmx_touch_en ? 3'd0 : (top_we ? top_wdata : top_q);
                for (int i = 0; i < 8; i = i + 1) begin
                    rename_q[i]  <= i[2:0];
                    st_phys_q[i] <= nt + i[2:0];
                end
            end else begin
                if (fxch_en && (fxch_arch_a != fxch_arch_b)) begin
                    rename_q[fxch_arch_a] <= rename_q[fxch_arch_b];
                    rename_q[fxch_arch_b] <= rename_q[fxch_arch_a];
                end
                if (mmx_touch_en) begin
                    for (int i = 0; i < 8; i = i + 1) st_phys_q[i] <= rename_q[i];
                end else if (top_we) begin
                    for (int i = 0; i < 8; i = i + 1) st_phys_q[i] <= rename_q[top_wdata + i[2:0]];
                end else if (fxch_en && (fxch_st_b != 3'd0)) begin
                    st_phys_q[0]         <= st_phys_q[fxch_st_b];
                    st_phys_q[fxch_st_b] <= st_phys_q[0];
                end
            end

            if (emms_en) begin
                phys_empty_q <= 8'hFF;
                for (int i = 0; i < 8; i = i + 1) phys_tag_q[i] <= TAG_EMPTY;
            end else if (mmx_touch_en) begin
                phys_empty_q <= 8'h00;
                for (int i = 0; i < 8; i = i + 1) phys_tag_q[i] <= TAG_VALID;
            end else if (ftw_we) begin
                if (rename_reset) begin
                    for (int i = 0; i < 8; i = i + 1) begin
                        phys_tag_q[i]   <= ftw_wdata[2*i +: 2];
                        phys_empty_q[i] <= (ftw_wdata[2*i +: 2] == TAG_EMPTY);
                    end
                end else begin
                    for (int i = 0; i < 8; i = i + 1) begin
                        phys_tag_q[rename_q[i]]   <= ftw_wdata[2*i +: 2];
                        phys_empty_q[rename_q[i]] <= (ftw_wdata[2*i +: 2] == TAG_EMPTY);
                    end
                end
            end else begin
                if (wr_tag_s2_we_q)          phys_tag_q[wr_tag_s2_addr_q] <= pend_tag_s2_q;
                if (empty_we)                phys_tag_q[empty_phys]       <= TAG_EMPTY;
                if (data_we && !wr_keep_tag) phys_empty_q[data_phys]      <= 1'b0;
                if (empty_we)                phys_empty_q[empty_phys]     <= 1'b1;
            end
        end
    end

    (* keep = 1, maxfan = 20 *) logic byp_a_c, byp_b_c;
    logic [79:0] mem_a_rd_c, mem_b_rd_c;
    logic [1:0]  phys_tag_eff [0:7];
    always_comb begin
        for (int i = 0; i < 8; i = i + 1) begin
            phys_tag_eff[i] = (wr_tag_s2_we_q && (wr_tag_s2_addr_q == i[2:0])) ? pend_tag_s2_q : phys_tag_q[i];
        end
        mem_a_rd_c    = mem_a[rd_a_phys];
        mem_b_rd_c    = mem_b[rd_b_phys];
        byp_a_c       = wr_pend_q && (wr_pend_addr_q == rd_a_phys);
        byp_b_c       = wr_pend_q && (wr_pend_addr_q == rd_b_phys);
        rd_a_data     = byp_a_c ? wr_pend_data_w : mem_a_rd_c;
        rd_b_data     = byp_b_c ? wr_pend_data_w : mem_b_rd_c;
        rd_a_cls      = byp_a_c ? fp80_classify(wr_pend_data_w) : fp80_classify(mem_a_rd_c);
        rd_a_ge_16447 = byp_a_c ? (wr_pend_data_w[78:64] >= 15'd16447) : (mem_a_rd_c[78:64] >= 15'd16447);
        env_rd_a_data = mem_env_a[env_rd_a_phys];
        env_rd_b_lo16 = mem_env_b[env_rd_b_phys];
        rd_a_empty    = phys_empty_q[rd_a_phys];
        rd_b_empty    = phys_empty_q[rd_b_phys];
        for (int i = 0; i < 8; i = i + 1) begin
            rename_tbl[i]      = rename_q[i];
            st_phys_tbl[i]     = st_phys_q[i];
            st_empty[i]        = phys_empty_q[st_phys_q[i]];
            ftw_arch[2*i +: 2] = phys_tag_eff[rename_q[i]];
        end
    end

endmodule
