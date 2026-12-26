// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// IEEE-1284 LPT1 (SPP/PS2/EPP/ECP 16B M10K FIFO) + Covox/Disney Sound Source 8-bit DAC (LDN 1).
// Reference: Winbond W83977TF Datasheet and Microsoft ECP ISA Specification v1.06.

module lpt_ieee1284 #(
    parameter bit USE_MLAB = 1'b0
) (
    input  logic               clk_cpu,
    input  logic               pci_ce,
    input  logic [2:0]         cfg_cpu_freq,
    input  logic               cfg_pci_div3,
    input  logic               rst,
    input  logic               io_sel_base,   // base + 0..7 (default 0x378..0x37F)
    input  logic               io_sel_ecp,    // base + 0x400..0x402 (default 0x778..0x77A)
    input  logic [2:0]         io_addr,
    input  logic               io_rd,
    input  logic               io_wr,
    input  logic [7:0]         io_wdata,
    output logic [7:0]         io_rdata,
    input  logic [3:0]         cfg_irq,
    input  logic [2:0]         cfg_dma,
    input  logic               dma_dack,
    input  logic               dma_ior,
    input  logic               dma_iow,
    input  logic [7:0]         dma_wdata,
    output logic [7:0]         dma_rdata,
    output logic               dma_drq,
    output logic               irq_o,
    output logic signed [15:0] aux_pcm_l,
    output logic signed [15:0] aux_pcm_r
);

    logic [7:0] data_q;
    logic [5:0] ctrl_q;
    logic       spp_irq_q;

    wire base_wr = pci_ce && io_sel_base && io_wr;
    wire base_rd = pci_ce && io_sel_base && io_rd;

    generate
        if (USE_MLAB) begin : gen_lpt_spp
            // Standard SPP 0x378..0x37A + Covox 8-bit DAC (ECP/EPP/DSS trimmed)
            logic covox_active_q;

            assign irq_o     = spp_irq_q;
            assign dma_drq   = 1'b0;
            assign dma_rdata = 8'hFF;

            always_comb begin
                io_rdata = 8'hFF;
                if (io_sel_base) begin
                    case (io_addr)
                        3'd0: io_rdata = data_q;
                        3'd1: io_rdata = {2'b11, 1'b0, 1'b1, 1'b1, ~spp_irq_q, 2'b10};
                        3'd2: io_rdata = {2'b11, ctrl_q};
                        default: io_rdata = 8'hFF;
                    endcase
                end
            end

            wire signed [15:0] pcm_s16 = covox_active_q ? (signed'({(data_q ^ 8'h80), 8'h00}) >>> 1) : 16'sd0;
            assign aux_pcm_l = pcm_s16;
            assign aux_pcm_r = pcm_s16;

            always_ff @(posedge clk_cpu) begin
                if (rst) begin
                    data_q         <= 8'h00;
                    ctrl_q         <= 6'b00_0100;
                    spp_irq_q      <= 1'b0;
                    covox_active_q <= 1'b0;
                end else begin
                    if (base_rd && (io_addr == 3'd1)) spp_irq_q <= 1'b0;
                    if (base_wr) begin
                        case (io_addr)
                            3'd0: begin
                                data_q         <= io_wdata;
                                covox_active_q <= 1'b1;
                            end
                            3'd2: begin
                                if (ctrl_q[0] && !io_wdata[0] && io_wdata[4]) spp_irq_q <= 1'b1;
                                if (!io_wdata[4])                             spp_irq_q <= 1'b0;
                                ctrl_q <= io_wdata[5:0];
                            end
                            default: ;
                        endcase
                    end
                end
            end
        end else begin : gen_lpt_full
            logic [7:0] epp_addr_q;
            logic [7:0] epp_data_q [0:3];
            logic       epp_timeout_q;

            logic [7:2] ecr_hi_q;
            wire  [2:0] ecr_mode = ecr_hi_q[7:5];

            logic [12:0] dss_tick_max;
            logic [7:0]  covox_dac_q;
            logic        covox_active_q;
            logic [12:0] dss_div_q;
            logic [7:0]  dss_dac_q;
            logic        dss_active_q;

            always_comb begin
                case ({cfg_pci_div3, cfg_cpu_freq})
                    4'b0_000: dss_tick_max = 13'd5713;
                    4'b1_000: dss_tick_max = 13'd3809;
                    4'b0_001: dss_tick_max = 13'd6070;
                    4'b1_001: dss_tick_max = 13'd4047;
                    4'b0_010,
                    4'b1_010: dss_tick_max = 13'd4285;
                    4'b0_100,
                    4'b1_100: dss_tick_max = 13'd5237;
                    4'b0_101,
                    4'b1_101: dss_tick_max = 13'd5713;
                    4'b0_110,
                    4'b1_110: dss_tick_max = 13'd4523;
                    4'b0_111,
                    4'b1_111: dss_tick_max = 13'd4999;
                    default:  dss_tick_max = 13'd4761;
                endcase
            end

            wire ecp_wr    = pci_ce && io_sel_ecp && io_wr;
            wire ecp_rd    = pci_ce && io_sel_ecp && io_rd;
            wire dma_wr_ev = pci_ce && dma_dack && dma_iow;
            wire dma_rd_ev = pci_ce && dma_dack && dma_ior;

            wire ecr_wr_ev    = ecp_wr && (io_addr[1:0] == 2'd2);
            wire ecr_rst_fifo = ecr_wr_ev && ((io_wdata[7:5] == 3'b000) || (io_wdata[7:5] == 3'b001));

            logic [7:0] ecp_head;
            logic [4:0] ecp_cnt;
            logic       ecp_empty, ecp_full;

            wire ecp_push_io   = (ecp_wr && (io_addr[1:0] == 2'd0) &&
                                  ((ecr_mode == 3'b010) || (ecr_mode == 3'b011) || (ecr_mode == 3'b110))) ||
                                 (base_wr && (io_addr == 3'd0) && (ecr_mode == 3'b011));
            wire ecp_push_ev   = (ecp_push_io || dma_wr_ev) && !ecp_full;
            wire [7:0] ecp_push_data = dma_wr_ev ? dma_wdata : io_wdata;
            wire ecp_pop_io    = ecp_rd && (io_addr[1:0] == 2'd0) &&
                                 ((ecr_mode == 3'b110) || ((ecr_mode == 3'b011) && ctrl_q[5]));
            wire ecp_pop_ev    = (ecp_pop_io || dma_rd_ev) && !ecp_empty;

            sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_ecp_fifo (
                .clk         (clk_cpu),
                .rst         (rst),
                .clr         (ecr_rst_fifo),
                .single_mode (1'b0),
                .push        (ecp_push_ev),
                .wdata       (ecp_push_data),
                .pop         (ecp_pop_ev),
                .rdata       (ecp_head),
                .cnt         (ecp_cnt),
                .empty       (ecp_empty),
                .full        (ecp_full)
            );

            logic [7:0] dss_head;
            logic [4:0] dss_cnt;
            logic       dss_empty, dss_full;

            wire dss_push_ev = base_wr && (io_addr == 3'd2) && !ctrl_q[3] && io_wdata[3] && !dss_full;
            wire dss_tick_ev = pci_ce && (dss_div_q == dss_tick_max);
            wire dss_pop_ev  = dss_tick_ev && !dss_empty;

            sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_dss_fifo (
                .clk         (clk_cpu),
                .rst         (rst),
                .clr         (1'b0),
                .single_mode (1'b0),
                .push        (dss_push_ev),
                .wdata       (data_q),
                .pop         (dss_pop_ev),
                .rdata       (dss_head),
                .cnt         (dss_cnt),
                .empty       (dss_empty),
                .full        (dss_full)
            );

            logic [2:0] cnfg_b_irq;
            always_comb begin
                case (cfg_irq)
                    4'd7:    cnfg_b_irq = 3'd1;
                    4'd9:    cnfg_b_irq = 3'd2;
                    4'd10:   cnfg_b_irq = 3'd3;
                    4'd11:   cnfg_b_irq = 3'd4;
                    4'd14:   cnfg_b_irq = 3'd5;
                    4'd15:   cnfg_b_irq = 3'd6;
                    4'd5:    cnfg_b_irq = 3'd7;
                    default: cnfg_b_irq = 3'd0;
                endcase
            end

            wire [2:0] cnfg_b_dma   = (cfg_dma < 3'd4) ? cfg_dma : 3'd0;
            wire       ecp_fwd_mode = (ecr_mode == 3'b010) || ((ecr_mode == 3'b011) && !ctrl_q[5]);
            wire       ecp_rev_mode = ((ecr_mode == 3'b011) && ctrl_q[5]) || (ecr_mode == 3'b110);
            wire       ecp_svc_cond = ecp_fwd_mode ? (ecp_cnt <= 5'd8) :
                                      ecp_rev_mode ? (ecp_cnt >= 5'd8) : 1'b0;
            wire       ecp_svc_irq  = !ecr_hi_q[2] && ecp_svc_cond;

            assign irq_o     = spp_irq_q || ecp_svc_irq;
            assign dma_drq   = ecr_hi_q[3] &&
                               ((ecr_mode == 3'b010) || (ecr_mode == 3'b011)) &&
                               (ctrl_q[5] ? !ecp_empty : !ecp_full);
            assign dma_rdata = ecp_head;

            wire       status_nbusy = dss_active_q ? !dss_full : 1'b1;
            wire       status_nack  = dss_active_q ? !dss_full : 1'b1;
            wire [7:0] status_val   = {status_nbusy, status_nack, 1'b0, 1'b1, 1'b1, ~spp_irq_q, 1'b1, epp_timeout_q};
            wire [7:0] ecr_val      = {ecr_hi_q, ecp_full, ecp_empty};

            always_comb begin
                io_rdata = 8'hFF;
                if (io_sel_base) begin
                    case (io_addr)
                        3'd0: io_rdata = data_q;
                        3'd1: io_rdata = status_val;
                        3'd2: io_rdata = {2'b11, ctrl_q};
                        3'd3: io_rdata = epp_addr_q;
                        3'd4: io_rdata = epp_data_q[0];
                        3'd5: io_rdata = epp_data_q[1];
                        3'd6: io_rdata = epp_data_q[2];
                        3'd7: io_rdata = epp_data_q[3];
                    endcase
                end else if (io_sel_ecp) begin
                    case (io_addr[1:0])
                        2'd0: begin
                            case (ecr_mode)
                                3'b010, 3'b011, 3'b110: io_rdata = ecp_head;
                                3'b111:                 io_rdata = 8'h10;
                                default:                io_rdata = 8'hFF;
                            endcase
                        end
                        2'd1:    io_rdata = (ecr_mode == 3'b111) ? {1'b0, irq_o, cnfg_b_irq, cnfg_b_dma} : 8'hFF;
                        2'd2:    io_rdata = ecr_val;
                        default: io_rdata = 8'hFF;
                    endcase
                end
            end

            wire               pcm_en   = dss_active_q || covox_active_q;
            wire [7:0]         dac_byte = dss_active_q ? dss_dac_q : covox_dac_q;
            wire signed [15:0] pcm_s16  = pcm_en ? (signed'({(dac_byte ^ 8'h80), 8'h00}) >>> 1) : 16'sd0;

            assign aux_pcm_l = pcm_s16;
            assign aux_pcm_r = pcm_s16;

            always_ff @(posedge clk_cpu) begin
                if (rst) begin
                    data_q         <= 8'h00;
                    ctrl_q         <= 6'b00_0100;
                    epp_addr_q     <= 8'h00;
                    epp_data_q[0]  <= 8'h00;
                    epp_data_q[1]  <= 8'h00;
                    epp_data_q[2]  <= 8'h00;
                    epp_data_q[3]  <= 8'h00;
                    epp_timeout_q  <= 1'b0;
                    spp_irq_q      <= 1'b0;
                    ecr_hi_q       <= 6'b000_101;
                    covox_dac_q    <= 8'h80;
                    covox_active_q <= 1'b0;
                    dss_div_q      <= 13'd0;
                    dss_dac_q      <= 8'h80;
                    dss_active_q   <= 1'b0;
                end else begin
                    if (base_rd && (io_addr == 3'd1)) begin
                        spp_irq_q <= 1'b0;
                    end

                    if (base_wr) begin
                        case (io_addr)
                            3'd0: begin
                                data_q <= io_wdata;
                                if ((ecr_mode == 3'b000) || (ecr_mode == 3'b001)) begin
                                    covox_dac_q    <= io_wdata;
                                    covox_active_q <= 1'b1;
                                    if (dss_empty) begin
                                        dss_active_q <= 1'b0;
                                    end
                                end
                            end
                            3'd1: if (io_wdata[0]) epp_timeout_q <= 1'b0;
                            3'd2: begin
                                if (ctrl_q[0] && !io_wdata[0] && io_wdata[4]) begin
                                    spp_irq_q <= 1'b1;
                                end
                                if (!io_wdata[4]) begin
                                    spp_irq_q <= 1'b0;
                                end
                                ctrl_q <= io_wdata[5:0];
                            end
                            3'd3: epp_addr_q    <= io_wdata;
                            3'd4: epp_data_q[0] <= io_wdata;
                            3'd5: epp_data_q[1] <= io_wdata;
                            3'd6: epp_data_q[2] <= io_wdata;
                            3'd7: epp_data_q[3] <= io_wdata;
                        endcase
                    end

                    if (ecr_wr_ev) begin
                        ecr_hi_q <= io_wdata[7:2];
                    end

                    if (pci_ce) begin
                        if (dss_div_q >= dss_tick_max) begin
                            dss_div_q <= 13'd0;
                        end else begin
                            dss_div_q <= dss_div_q + 13'd1;
                        end
                    end

                    if (dss_push_ev) begin
                        dss_active_q <= 1'b1;
                    end
                    if (dss_pop_ev) begin
                        dss_dac_q <= dss_head;
                    end
                end
            end
        end
    endgenerate

endmodule
