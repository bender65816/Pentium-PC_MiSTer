// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 dual cascaded 8237A ISA DMA controller (0x00..0x0F, 0xC0..0xDF)
// with 8-bit page (0x80..0x8F) and 32-bit high-page (0x480..0x48F) extensions.
// Channel address/count/page state stored in a single-port synchronous MLAB
// (mutually exclusive read/write, zero same-cycle read-during-write hazard).
// Reference: Intel PIIX4 Datasheet (290562-001) §3.1.19 and 8237A Datasheet.

module piix4_dma_8237
    import isa_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,

    input  logic        io_valid,
    input  logic        io_we,
    input  logic [15:0] io_addr,
    input  logic [7:0]  io_wdata,
    output logic        io_claim,
    output logic        io_ready,
    output logic [7:0]  io_rdata,

    input  logic [7:0]  isa_drq,
    input  logic        isa_grant,
    input  logic        isa_iochrdy,
    input  logic [31:0] isa_rdata,
    output logic        dma_bus_active,
    output isa_req_t    dma_isa_req,

    output logic        mem_valid,
    output logic        mem_we,
    output logic [31:0] mem_addr,
    output logic [31:0] mem_wdata,
    output logic [3:0]  mem_be,
    input  logic        mem_ready,
    input  logic        mem_rvalid,
    input  logic [31:0] mem_rdata
);

    // Single-port synchronous M10K (64 x 16):
    //   [0..7]   cur_addr[ch]
    //   [8..15]  base_addr[ch]
    //   [16..23] cur_cnt[ch]
    //   [24..31] base_cnt[ch]
    //   [32..39] {hi_page[ch], page[ch]}
    //   [40..47] {12'd0, mode[ch][5:2]}
    (* ramstyle = "M10K" *) logic [15:0] reg_ram [0:63];
    logic [5:0]  ram_addr;
    logic        ram_we;
    logic [15:0] ram_wdata;
    logic [15:0] ram_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (ram_we) begin
            reg_ram[ram_addr] <= ram_wdata;
            ram_rdata_q       <= ram_wdata;
        end else begin
            ram_rdata_q <= reg_ram[ram_addr];
        end
    end

    logic        sweep_q;
    logic [5:0]  sweep_idx_q;

    // Compact control FFs
    logic [3:0]  act_mode_q;
    logic [1:0]  ctl_dis_q;
    logic [3:0]  mask_q      [0:1];
    logic [3:0]  sw_req_q    [0:1];
    logic [3:0]  tc_sts_q    [0:1];
    logic [1:0]  ff_q;

    function automatic logic [2:0] page_port_to_ch(input logic [3:0] p);
        case (p)
            4'h7: return 3'd0;
            4'h3: return 3'd1;
            4'h1: return 3'd2;
            4'h2: return 3'd3;
            4'hB: return 3'd5;
            4'h9: return 3'd6;
            4'hA: return 3'd7;
            default: return 3'd4;
        endcase
    endfunction

    logic sel_dma1, sel_dma2, sel_page, sel_hipage;
    assign sel_dma1   = (io_addr[15:4] == 12'h000);
    assign sel_dma2   = (io_addr[15:5] == 11'h006);
    assign sel_page   = (io_addr[15:4] == 12'h008) && (|io_addr[3:0]);
    assign sel_hipage = (io_addr[15:4] == 12'h048);
    assign io_claim   = sel_dma1 | sel_dma2 | sel_page | sel_hipage;

    logic [3:0] dma_reg;
    logic       dma_ctl;
    logic [2:0] pg_ch, io_ch;
    logic       io_needs_ram, is_mode_wr;
    assign dma_ctl      = sel_dma2;
    assign dma_reg      = sel_dma2 ? io_addr[4:1] : io_addr[3:0];
    assign pg_ch        = page_port_to_ch(io_addr[3:0]);
    assign io_ch        = (sel_page || sel_hipage) ? pg_ch : {dma_ctl, dma_reg[2:1]};
    assign is_mode_wr   = (sel_dma1 || sel_dma2) && (dma_reg == 4'hB) && io_we;
    assign io_needs_ram = ((sel_dma1 || sel_dma2) && !dma_reg[3]) || sel_page || sel_hipage;

    // Unified DMA + M10K RMW FSM
    (* syn_encoding = "user" *)
    typedef enum logic [4:0] {
        D_IDLE      = 5'd0,
        D_IO_RD     = 5'd1,
        D_IO_WR1    = 5'd2,
        D_IO_WR2    = 5'd3,
        D_LD_ADDR   = 5'd4,
        D_LD_CNT    = 5'd5,
        D_LD_PAGE   = 5'd6,
        D_LD_DONE   = 5'd7,
        D_IOR       = 5'd8,
        D_MEM_WR    = 5'd9,
        D_MEM_RD    = 5'd10,
        D_MEM_WT    = 5'd11,
        D_IOW       = 5'd12,
        D_ST_RD_BA  = 5'd13,
        D_ST_WR_CA  = 5'd14,
        D_ST_RD_BC  = 5'd15,
        D_ST_WR_CC  = 5'd16
    } dma_fsm_e;

    dma_fsm_e    fsm_q;
    logic [2:0]  act_ch_q;
    logic [15:0] act_addr_q;
    logic [15:0] act_cnt_q;
    logic [15:0] act_page_q; // {hi_page, page}
    logic [15:0] xfer_data_q;
    logic        act_tc_q;
    logic [15:0] rmw_word_q;
    logic        io_mem_rd_d1_q;

    logic [7:0] req_eligible;
    logic       any_req;
    logic [2:0] pick_ch;

    always_comb begin
        req_eligible = 8'h00;
        if (!ctl_dis_q[0] && !mask_q[1][0]) req_eligible[3:0] = (isa_drq[3:0] | sw_req_q[0]) & ~mask_q[0];
        if (!ctl_dis_q[1])                  req_eligible[7:5] = (isa_drq[7:5] | sw_req_q[1][3:1]) & ~mask_q[1][3:1];
        any_req = |req_eligible;
        pick_ch = 3'd0;
        if (req_eligible[0])      pick_ch = 3'd0;
        else if (req_eligible[1]) pick_ch = 3'd1;
        else if (req_eligible[2]) pick_ch = 3'd2;
        else if (req_eligible[3]) pick_ch = 3'd3;
        else if (req_eligible[5]) pick_ch = 3'd5;
        else if (req_eligible[6]) pick_ch = 3'd6;
        else if (req_eligible[7]) pick_ch = 3'd7;
    end

    logic [31:0] act_phys_addr;
    logic        act_is16;
    assign act_is16 = act_ch_q[2];
    assign act_phys_addr = act_is16
        ? {act_page_q[15:8], act_page_q[7:1], act_addr_q, 1'b0}
        : {act_page_q[15:8], act_page_q[7:0], act_addr_q};

    assign dma_bus_active = (fsm_q == D_IOR) || (fsm_q == D_IOW);

    // I/O ready & pre-decoded read data (latched during !io_valid H_IO_DEC)
    logic       dma_rd_ram_q, dma_rd_hi_q;
    logic [7:0] dma_fast_rdata_comb, dma_fast_rdata_q;

    always_comb begin
        dma_fast_rdata_comb = 8'hFF;
        if (sel_dma1 || sel_dma2) begin
            if (dma_reg == 4'h8)      dma_fast_rdata_comb = {(dma_ctl ? (isa_drq[7:4] | sw_req_q[1]) : (isa_drq[3:0] | sw_req_q[0])), tc_sts_q[dma_ctl]};
            else if (dma_reg == 4'hF) dma_fast_rdata_comb = {4'h0, mask_q[dma_ctl]};
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            dma_rd_ram_q     <= 1'b0;
            dma_rd_hi_q      <= 1'b0;
            dma_fast_rdata_q <= 8'hFF;
        end else if (!io_valid) begin
            dma_rd_ram_q     <= io_needs_ram;
            dma_rd_hi_q      <= sel_hipage || ((sel_dma1 || sel_dma2) && ff_q[dma_ctl]);
            dma_fast_rdata_q <= dma_fast_rdata_comb;
        end
    end

    always_comb begin
        io_ready = 1'b1;
        io_rdata = dma_rd_ram_q ? (dma_rd_hi_q ? ram_rdata_q[15:8] : ram_rdata_q[7:0]) : dma_fast_rdata_q;

        if (sweep_q) begin
            io_ready = 1'b0;
        end else if (io_valid && io_claim && io_needs_ram) begin
            if (fsm_q == D_IDLE) begin
                io_ready = 1'b0; // Initiate M10K read/RMW
            end else if (fsm_q == D_IO_RD) begin
                io_ready = !io_we;
            end else if (fsm_q == D_IO_WR1) begin
                io_ready = (sel_page || sel_hipage);
            end else if (fsm_q == D_IO_WR2) begin
                io_ready = 1'b1;
            end else if (!io_we && ((fsm_q == D_MEM_WR) || (fsm_q == D_MEM_RD))) begin
                io_ready = io_mem_rd_d1_q;
            end else begin
                io_ready = 1'b0; // Active DMA in progress
            end
        end else if (io_valid && io_claim && (fsm_q != D_IDLE)) begin
            io_ready = (((fsm_q == D_MEM_WR) || (fsm_q == D_MEM_RD)) &&
                        ((!io_we && (dma_reg == 4'h8)) ||
                         (io_we && ((dma_reg == 4'hA) || (dma_reg == 4'hC))))) ? 1'b1 : 1'b0;
        end
    end

    // Single-port M10K port mux (strictly read OR write per cycle)
    logic [5:0]  io_ram_cur_addr, io_ram_base_addr;
    logic [15:0] st_step_val;
    always_comb begin
        if (sel_page || sel_hipage) begin
            io_ram_cur_addr  = {3'd4, io_ch};
            io_ram_base_addr = {3'd4, io_ch};
        end else if (!dma_reg[0]) begin
            io_ram_cur_addr  = {3'd0, io_ch}; // cur_addr
            io_ram_base_addr = {3'd1, io_ch}; // base_addr
        end else begin
            io_ram_cur_addr  = {3'd2, io_ch}; // cur_cnt
            io_ram_base_addr = {3'd3, io_ch}; // base_cnt
        end
        st_step_val = (fsm_q == D_ST_WR_CA)
            ? (act_addr_q + (act_mode_q[3] ? 16'hFFFF : 16'h0001))
            : (act_cnt_q  + 16'hFFFF);
    end

    always_comb begin
        ram_addr  = 6'd0;
        ram_we    = 1'b0;
        ram_wdata = 16'd0;

        if (sweep_q) begin
            ram_addr  = sweep_idx_q;
            ram_we    = 1'b1;
            ram_wdata = 16'd0;
        end else begin
            case (fsm_q)
                D_IDLE: begin
                    if (io_valid && io_claim && io_needs_ram) begin
                        ram_addr = io_ram_cur_addr;
                    end else if (io_valid && io_claim && is_mode_wr) begin
                        ram_addr  = {3'd5, dma_ctl, io_wdata[1:0]};
                        ram_we    = 1'b1;
                        ram_wdata = {12'd0, io_wdata[5:2]};
                    end else if (any_req) begin
                        ram_addr = {3'd0, pick_ch}; // cur_addr
                    end
                end
                D_IO_WR1: begin
                    ram_addr  = io_ram_cur_addr;
                    ram_we    = 1'b1;
                    ram_wdata = rmw_word_q;
                end
                D_IO_WR2: begin
                    ram_addr  = io_ram_base_addr;
                    ram_we    = 1'b1;
                    ram_wdata = rmw_word_q;
                end
                D_LD_ADDR: ram_addr = {3'd2, act_ch_q}; // read cur_cnt
                D_LD_CNT:  ram_addr = {3'd4, act_ch_q}; // read {hi_page, page}
                D_LD_PAGE: ram_addr = {3'd5, act_ch_q}; // read mode[5:2]
                D_MEM_WR,
                D_MEM_RD:  if (io_valid && io_claim && io_needs_ram) ram_addr = io_ram_cur_addr;
                D_ST_RD_BA: ram_addr = {3'd1, act_ch_q}; // read base_addr for auto-init
                D_ST_WR_CA: begin
                    ram_addr  = {3'd0, act_ch_q};
                    ram_we    = 1'b1;
                    ram_wdata = act_tc_q ? (act_mode_q[2] ? ram_rdata_q : act_addr_q) : st_step_val;
                end
                D_ST_RD_BC: ram_addr = {3'd3, act_ch_q}; // read base_cnt for auto-init
                D_ST_WR_CC: begin
                    ram_addr  = {3'd2, act_ch_q};
                    ram_we    = 1'b1;
                    ram_wdata = act_tc_q ? (act_mode_q[2] ? ram_rdata_q : 16'hFFFF) : st_step_val;
                end
                default: ;
            endcase
        end
    end

    always_comb begin
        dma_isa_req = ISA_REQ_IDLE;
        if ((fsm_q == D_IOR) || (fsm_q == D_IOW)) begin
            dma_isa_req.aen            = 1'b1;
            dma_isa_req.dack[act_ch_q] = 1'b1;
            dma_isa_req.ior            = (fsm_q == D_IOR);
            dma_isa_req.iow            = (fsm_q == D_IOW);
            dma_isa_req.tc             = act_tc_q;
            dma_isa_req.addr           = act_phys_addr[23:0];
            dma_isa_req.be             = act_is16 ? 4'b0011 : 4'b0001;
            dma_isa_req.wdata          = {16'h0000, xfer_data_q};
        end
    end

    always_comb begin
        mem_valid = 1'b0;
        mem_we    = 1'b0;
        mem_addr  = {act_phys_addr[31:2], 2'b00};
        mem_wdata = 32'd0;
        mem_be    = 4'b0000;

        if (fsm_q == D_MEM_WR) begin
            mem_valid = 1'b1;
            mem_we    = 1'b1;
            if (act_is16) begin
                mem_be    = act_phys_addr[1] ? 4'b1100 : 4'b0011;
                mem_wdata = {xfer_data_q, xfer_data_q};
            end else begin
                mem_be    = 4'b0001 << act_phys_addr[1:0];
                mem_wdata = {4{xfer_data_q[7:0]}};
            end
        end else if (fsm_q == D_MEM_RD) begin
            mem_valid = 1'b1;
            mem_we    = 1'b0;
            mem_be    = act_is16 ? (act_phys_addr[1] ? 4'b1100 : 4'b0011)
                                 : (4'b0001 << act_phys_addr[1:0]);
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            sweep_q     <= 1'b1;
            sweep_idx_q <= 6'd0;
            act_mode_q  <= 4'd0;
            ctl_dis_q   <= 2'b00;
            mask_q[0]   <= 4'hF;
            mask_q[1]   <= 4'hE;
            sw_req_q[0] <= 4'h0;
            sw_req_q[1] <= 4'h0;
            tc_sts_q[0] <= 4'h0;
            tc_sts_q[1] <= 4'h0;
            ff_q        <= 2'b00;
            fsm_q       <= D_IDLE;
            act_ch_q    <= 3'd0;
            act_addr_q  <= 16'd0;
            act_cnt_q   <= 16'd0;
            act_page_q  <= 16'd0;
            xfer_data_q <= 16'd0;
            act_tc_q       <= 1'b0;
            rmw_word_q     <= 16'd0;
            io_mem_rd_d1_q <= 1'b0;
        end else if (sweep_q) begin
            if (sweep_idx_q == 6'd63) sweep_q <= 1'b0;
            else sweep_idx_q <= sweep_idx_q + 6'd1;
        end else begin
            if (io_valid && io_claim && !io_we && io_needs_ram &&
                ((fsm_q == D_MEM_WR) || (fsm_q == D_MEM_RD))) begin
                io_mem_rd_d1_q <= ~io_mem_rd_d1_q;
                if (io_mem_rd_d1_q && (sel_dma1 || sel_dma2)) ff_q[dma_ctl] <= ~ff_q[dma_ctl];
            end else begin
                io_mem_rd_d1_q <= 1'b0;
            end
            if (io_valid && io_claim && !io_needs_ram &&
                ((fsm_q == D_MEM_WR) || (fsm_q == D_MEM_RD))) begin
                if (io_we) begin
                    case (dma_reg)
                        4'hA: mask_q[dma_ctl][io_wdata[1:0]] <= io_wdata[2];
                        4'hC: ff_q[dma_ctl] <= 1'b0;
                        default: ;
                    endcase
                end else if (dma_reg == 4'h8) begin
                    tc_sts_q[dma_ctl] <= 4'h0;
                end
            end
            case (fsm_q)
                D_IDLE: begin
                    if (io_valid && io_claim) begin
                        if (io_needs_ram) begin
                            fsm_q <= D_IO_RD;
                        end else if (io_we) begin
                            case (dma_reg)
                                4'h8: ctl_dis_q[dma_ctl] <= io_wdata[2];
                                4'h9: sw_req_q[dma_ctl][io_wdata[1:0]] <= io_wdata[2];
                                4'hA: mask_q[dma_ctl][io_wdata[1:0]] <= io_wdata[2];
                                4'hC: ff_q[dma_ctl] <= 1'b0;
                                4'hD: begin
                                    ctl_dis_q[dma_ctl] <= 1'b0; tc_sts_q[dma_ctl] <= 4'h0;
                                    sw_req_q[dma_ctl] <= 4'h0; ff_q[dma_ctl] <= 1'b0;
                                    mask_q[dma_ctl] <= dma_ctl ? 4'hE : 4'hF;
                                end
                                4'hE: mask_q[dma_ctl] <= 4'h0;
                                4'hF: mask_q[dma_ctl] <= io_wdata[3:0];
                                default: ;
                            endcase
                        end else if (dma_reg == 4'h8) begin
                            tc_sts_q[dma_ctl] <= 4'h0;
                        end
                    end else if (any_req) begin
                        act_ch_q <= pick_ch;
                        fsm_q    <= D_LD_ADDR;
                    end
                end

                D_IO_RD: begin
                    if (!io_we) begin
                        if (sel_dma1 || sel_dma2) ff_q[dma_ctl] <= ~ff_q[dma_ctl];
                        fsm_q <= D_IDLE;
                    end else begin
                        if (sel_page)        rmw_word_q <= {8'h00, io_wdata}; // PIIX4 clears hi_page
                        else if (sel_hipage) rmw_word_q <= {io_wdata, ram_rdata_q[7:0]};
                        else if (!ff_q[dma_ctl]) rmw_word_q <= {ram_rdata_q[15:8], io_wdata};
                        else                     rmw_word_q <= {io_wdata, ram_rdata_q[7:0]};
                        fsm_q <= D_IO_WR1;
                    end
                end

                D_IO_WR1: begin
                    if (sel_page || sel_hipage) begin
                        fsm_q <= D_IDLE;
                    end else begin
                        fsm_q <= D_IO_WR2;
                    end
                end

                D_IO_WR2: begin
                    ff_q[dma_ctl] <= ~ff_q[dma_ctl];
                    fsm_q         <= D_IDLE;
                end

                D_LD_ADDR: begin
                    act_addr_q <= ram_rdata_q;
                    fsm_q      <= D_LD_CNT;
                end

                D_LD_CNT: begin
                    act_cnt_q <= ram_rdata_q;
                    act_tc_q  <= (ram_rdata_q == 16'h0000);
                    fsm_q     <= D_LD_PAGE;
                end

                D_LD_PAGE: begin
                    act_page_q <= ram_rdata_q;
                    fsm_q      <= D_LD_DONE;
                end

                D_LD_DONE: begin
                    act_mode_q <= ram_rdata_q[3:0];
                    case (ram_rdata_q[1:0])
                        2'b01: fsm_q <= D_IOR;
                        2'b10: fsm_q <= D_MEM_RD;
                        default: fsm_q <= D_ST_RD_BA;
                    endcase
                end

                D_IOR: begin
                    if (isa_grant && pci_ce && isa_iochrdy) begin
                        xfer_data_q <= isa_rdata[15:0];
                        fsm_q       <= D_MEM_WR;
                    end
                end

                D_MEM_WR: if (mem_ready) fsm_q <= D_ST_RD_BA;
                D_MEM_RD: if (mem_ready) fsm_q <= D_MEM_WT;

                D_MEM_WT: begin
                    if (mem_rvalid) begin
                        xfer_data_q <= act_is16
                            ? (act_phys_addr[1] ? mem_rdata[31:16] : mem_rdata[15:0])
                            : {8'h00, mem_rdata[act_phys_addr[1:0] * 8 +: 8]};
                        fsm_q <= D_IOW;
                    end
                end

                D_IOW: if (isa_grant && pci_ce && isa_iochrdy) fsm_q <= D_ST_RD_BA;

                D_ST_RD_BA: fsm_q <= D_ST_WR_CA;
                D_ST_WR_CA: fsm_q <= D_ST_RD_BC;
                D_ST_RD_BC: fsm_q <= D_ST_WR_CC;
                D_ST_WR_CC: begin
                    if (act_tc_q) begin
                        tc_sts_q[act_ch_q[2]][act_ch_q[1:0]] <= 1'b1;
                        sw_req_q[act_ch_q[2]][act_ch_q[1:0]] <= 1'b0;
                        if (!act_mode_q[2]) mask_q[act_ch_q[2]][act_ch_q[1:0]] <= 1'b1;
                    end
                    fsm_q <= D_IDLE;
                end

                default: fsm_q <= D_IDLE;
            endcase
        end
    end

endmodule
