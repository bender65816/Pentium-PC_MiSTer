// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 Function 3 (8086:7113) ACPI 1.0 PMBA + SMBus Host (SPD ROM reader)
// + APMC/APMS (0xB2/0xB3 -> SMI#) + Function 2 (8086:7112) UHCI USB I/O stub.
// Reference: Intel PIIX4 Datasheet (290562-001) §7.2, §7.3, and UHCI 1.1 Spec.

module piix4_acpi_smb #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        pmtmr_tick,       // 3.579545 MHz tick

    // Base enables & addresses from PIIX4 Fn2/Fn3 PCI config
    input  logic        pm_io_en,
    input  logic [15:6] pmba_base,
    input  logic        devactb_apmc_en,  // Fn3 0x58 bit 25
    input  logic        smb_io_en,
    input  logic [15:4] smbba_base,
    input  logic        usb_io_en,
    input  logic [15:5] usb_base,

    // Host 32-bit I/O interface
    input  logic        io_valid,
    input  logic        io_we,
    input  logic [15:0] io_addr,
    input  logic [3:0]  io_be,
    input  logic [31:0] io_wdata,
    output logic        io_claim,
    output logic [31:0] io_rdata,

    // SMI acknowledge & SMM active tracking from host bus
    input  logic        smi_ack,
    input  logic        smm_bus_act,
    input  logic        non_smm_bus_act,

    // SPD M10K read port (-> piix4_rtc_spd)
    output logic        spd_rd_req,
    output logic [6:0]  spd_rd_addr,
    input  logic        spd_rd_valid,
    input  logic [7:0]  spd_rd_data,

    // Outputs
    output logic        smi_n_out,
    output logic        acpi_sci,
    output logic        acpi_soft_off
);

    // APMC / APMS (0xB2 / 0xB3)
    logic [7:0]  apmc_q, apms_q;
    logic        smi_n_q;
    logic        smi_armed_q;
    logic        smm_seen_q;
    logic [23:0] pmtmr_q;
    logic        soft_off_q;

    logic sel_apmc, sel_apms, sel_pm;
    assign sel_apmc      = (io_addr == 16'h00B2);
    assign sel_apms      = (io_addr == 16'h00B3);
    assign sel_pm        = pm_io_en && (pmba_base != 10'd0) && (io_addr[15:6] == pmba_base);
    assign smi_n_out     = smi_n_q;
    assign acpi_soft_off = soft_off_q;

    logic [5:0]  pm_off;
    assign pm_off = io_addr[5:0];

    logic [31:0] io_rdata_comb;
    always_ff @(posedge clk_cpu) begin
        if (rst)            io_rdata <= 32'd0;
        else if (!io_valid) io_rdata <= io_rdata_comb;
    end

    generate
        if (DOS_ULTIMATE) begin : gen_acpi_min
            // Compact DOS_ULTIMATE ACPI/APMC block: 3.579545 MHz PMTMR, PMCNTRL S5 soft-off, and 0xB2/0xB3 SMI#.
            logic       pm_tmr_sts_q, pm_tmr_en_q, pm_sci_en_q;
            logic [2:0] pm_slp_typ_q;
            logic       glb_apm_sts_q, glb_smi_en_q;

            assign io_claim    = sel_apmc | sel_apms | sel_pm;
            assign acpi_sci    = pm_sci_en_q && pm_tmr_sts_q && pm_tmr_en_q;
            assign spd_rd_req  = 1'b0;
            assign spd_rd_addr = 7'd0;

            always_comb begin
                io_rdata_comb = 32'h0000_0000;
                if (sel_apmc || sel_apms) begin
                    io_rdata_comb = {apms_q, apmc_q, 16'h0000};
                end else if (sel_pm) begin
                    case (pm_off[5:2])
                        4'h0: io_rdata_comb = {15'd0, pm_tmr_en_q, 15'd0, pm_tmr_sts_q};
                        4'h1: io_rdata_comb = {19'd0, pm_slp_typ_q, 9'd0, pm_sci_en_q};
                        4'h2: io_rdata_comb = {8'h00, pmtmr_q};
                        4'h6: io_rdata_comb = {26'd0, glb_apm_sts_q, 5'd0};
                        4'hA: io_rdata_comb = {31'd0, glb_smi_en_q};
                        default: io_rdata_comb = 32'h0000_0000;
                    endcase
                end
            end

            always_ff @(posedge clk_cpu) begin
                if (rst) begin
                    apmc_q        <= 8'h00;
                    apms_q        <= 8'h00;
                    smi_n_q       <= 1'b1;
                    smi_armed_q   <= 1'b1;
                    smm_seen_q    <= 1'b0;
                    pmtmr_q       <= 24'h000000;
                    soft_off_q    <= 1'b0;
                    pm_tmr_sts_q  <= 1'b0;
                    pm_tmr_en_q   <= 1'b0;
                    pm_sci_en_q   <= 1'b0;
                    pm_slp_typ_q  <= 3'b000;
                    glb_apm_sts_q <= 1'b0;
                    glb_smi_en_q  <= 1'b0;
                end else begin
                    if (pmtmr_tick) begin
                        pmtmr_q <= pmtmr_q + 24'd1;
                        if (pmtmr_q[22:0] == 23'h7F_FFFF) pm_tmr_sts_q <= 1'b1;
                    end
                    if (smi_ack) smi_n_q <= 1'b1;
                    if (smm_bus_act) begin
                        smm_seen_q <= 1'b1;
                    end else if (smm_seen_q && non_smm_bus_act) begin
                        smm_seen_q  <= 1'b0;
                        smi_armed_q <= 1'b1;
                    end
                    if (io_valid && io_we) begin
                        if (sel_apmc && io_be[2]) begin
                            apmc_q <= io_wdata[23:16];
                            if (glb_smi_en_q && devactb_apmc_en) begin
                                glb_apm_sts_q <= 1'b1;
                                if (smi_armed_q) begin
                                    smi_n_q     <= 1'b0;
                                    smi_armed_q <= 1'b0;
                                end
                            end
                        end
                        if (sel_apms && io_be[3]) apms_q <= io_wdata[31:24];
                        if (sel_pm) begin
                            case (pm_off[5:2])
                                4'h0: begin
                                    if (io_be[0] && io_wdata[0]) pm_tmr_sts_q <= 1'b0;
                                    if (io_be[2])                pm_tmr_en_q  <= io_wdata[16];
                                end
                                4'h1: begin
                                    if (io_be[0]) pm_sci_en_q <= io_wdata[0];
                                    if (io_be[1]) begin
                                        pm_slp_typ_q <= io_wdata[12:10];
                                        if (io_wdata[13] && ((io_wdata[12:10] == 3'b000) || (io_wdata[12:10] == 3'b101)))
                                            soft_off_q <= 1'b1;
                                    end
                                end
                                4'h6: if (io_be[0] && io_wdata[5]) glb_apm_sts_q <= 1'b0;
                                4'hA: begin
                                    if (io_be[0]) glb_smi_en_q <= io_wdata[0];
                                    if (io_be[2] && io_wdata[16]) begin
                                        smi_armed_q <= 1'b1;
                                        smi_n_q     <= 1'b1;
                                    end
                                end
                                default: ;
                            endcase
                        end
                    end
                end
            end
        end else begin : gen_acpi_full
            // Full ACPI 1.0 PMBA + SMBus Host + UHCI USB Fn2 registers
            logic [15:0] pmsts_q, pmen_q, pmcntrl_q;
            logic [15:0] glbsts_q;
            logic [31:0] glbctl_q;
            logic [31:0] devsts_q;

            logic [7:0]  smbsts_q, smbcnt_q, smbcmd_q, smbadd_q, smbdat0_q, smbdat1_q, smbblk_q;
            typedef enum logic [2:0] {
                SMB_IDLE = 3'd0,
                SMB_RD0  = 3'd1,
                SMB_WT0  = 3'd2,
                SMB_RD1  = 3'd3,
                SMB_WT1  = 3'd4
            } smb_fsm_e;
            smb_fsm_e    smb_fsm_q;
            logic        smb_is_word_q;

            logic [15:0] usbcmd_q, usbsts_q, usbintr_q, frnum_q;
            logic [11:0] uhci_sof_div_q;
            logic [31:0] flbase_q;
            logic [7:0]  sofmod_q;

            logic sel_smb, sel_usb;
            assign sel_smb  = smb_io_en && (smbba_base != 12'd0) && (io_addr[15:4] == smbba_base);
            assign sel_usb  = usb_io_en && (usb_base   != 11'd0) && (io_addr[15:5] == usb_base);
            assign io_claim = sel_apmc | sel_apms | sel_pm | sel_smb | sel_usb;
            assign acpi_sci = pmcntrl_q[0] && (|(pmsts_q & pmen_q));

            always_comb begin
                spd_rd_req  = 1'b0;
                spd_rd_addr = smbcmd_q[6:0];
                if (smb_fsm_q == SMB_RD0) begin
                    spd_rd_req  = 1'b1;
                    spd_rd_addr = smbcmd_q[6:0];
                end else if (smb_fsm_q == SMB_RD1) begin
                    spd_rd_req  = 1'b1;
                    spd_rd_addr = smbcmd_q[6:0] + 7'd1;
                end
            end

            logic [3:0] smb_off;
            logic [4:0] usb_off;
            assign smb_off = io_addr[3:0];
            assign usb_off = io_addr[4:0];

            always_comb begin
                io_rdata_comb = 32'h0000_0000;
                if (sel_apmc || sel_apms) begin
                    io_rdata_comb = {apms_q, apmc_q, 16'h0000};
                end else if (sel_pm) begin
                    case (pm_off[5:2])
                        4'h0: io_rdata_comb = {pmen_q, pmsts_q};
                        4'h1: io_rdata_comb = {16'h0000, pmcntrl_q};
                        4'h2: io_rdata_comb = {8'h00, pmtmr_q};
                        4'h6: io_rdata_comb = {16'h0000, glbsts_q};
                        4'hA: io_rdata_comb = glbctl_q;
                        4'hB: io_rdata_comb = devsts_q;
                        default: io_rdata_comb = 32'h0000_0000;
                    endcase
                end else if (sel_smb) begin
                    case (smb_off[3:2])
                        2'd0: io_rdata_comb = {smbcmd_q, smbcnt_q, 8'h00, smbsts_q[7:1], (smb_fsm_q != SMB_IDLE)};
                        2'd1: io_rdata_comb = {smbblk_q, smbdat1_q, smbdat0_q, smbadd_q};
                        default: io_rdata_comb = 32'h0000_0000;
                    endcase
                end else if (sel_usb) begin
                    case (usb_off[4:2])
                        3'd0: io_rdata_comb = {usbsts_q[15:6], ~usbcmd_q[0], usbsts_q[4:0], usbcmd_q};
                        3'd1: io_rdata_comb = {frnum_q, usbintr_q};
                        3'd2: io_rdata_comb = flbase_q;
                        3'd3: io_rdata_comb = {24'h000000, sofmod_q};
                        3'd4: io_rdata_comb = {16'h0080, 16'h0080};
                        default: io_rdata_comb = 32'h0000_0000;
                    endcase
                end
            end

            always_ff @(posedge clk_cpu) begin
                if (rst) begin
                    apmc_q        <= 8'h00;
                    apms_q        <= 8'h00;
                    smi_n_q       <= 1'b1;
                    smi_armed_q   <= 1'b1;
                    smm_seen_q    <= 1'b0;

                    pmsts_q       <= 16'h0000;
                    pmen_q        <= 16'h0000;
                    pmcntrl_q     <= 16'h0000;
                    pmtmr_q       <= 24'h000000;
                    glbsts_q      <= 16'h0000;
                    glbctl_q      <= 32'h0000_0000;
                    devsts_q      <= 32'h0000_0000;
                    soft_off_q    <= 1'b0;

                    smbsts_q      <= 8'h00;
                    smbcnt_q      <= 8'h00;
                    smbcmd_q      <= 8'h00;
                    smbadd_q      <= 8'h00;
                    smbdat0_q     <= 8'h00;
                    smbdat1_q     <= 8'h00;
                    smbblk_q      <= 8'h00;
                    smb_fsm_q     <= SMB_IDLE;
                    smb_is_word_q <= 1'b0;

                    usbcmd_q       <= 16'h0000;
                    usbsts_q       <= 16'h0020;
                    usbintr_q      <= 16'h0000;
                    frnum_q        <= 16'h0000;
                    uhci_sof_div_q <= 12'd0;
                    flbase_q       <= 32'h0000_0000;
                    sofmod_q       <= 8'h40;
                end else begin
                    if (pmtmr_tick) begin
                        pmtmr_q <= pmtmr_q + 24'd1;
                        if (pmtmr_q[22:0] == 23'h7F_FFFF) begin
                            pmsts_q[0] <= 1'b1;
                        end
                        if (usbcmd_q[0]) begin
                            if (uhci_sof_div_q == 12'd3579) begin
                                uhci_sof_div_q <= 12'd0;
                                frnum_q        <= {5'd0, frnum_q[10:0] + 11'd1};
                            end else begin
                                uhci_sof_div_q <= uhci_sof_div_q + 12'd1;
                            end
                        end else begin
                            uhci_sof_div_q <= 12'd0;
                        end
                    end

                    if (smi_ack) begin
                        smi_n_q <= 1'b1;
                    end
                    if (smm_bus_act) begin
                        smm_seen_q <= 1'b1;
                    end else if (smm_seen_q && non_smm_bus_act) begin
                        smm_seen_q  <= 1'b0;
                        smi_armed_q <= 1'b1;
                    end

                    case (smb_fsm_q)
                        SMB_IDLE: ;
                        SMB_RD0: smb_fsm_q <= SMB_WT0;
                        SMB_WT0: begin
                            if (spd_rd_valid) begin
                                smbdat0_q <= spd_rd_data;
                                if (smb_is_word_q) begin
                                    smb_fsm_q <= SMB_RD1;
                                end else begin
                                    smbsts_q[1] <= 1'b1;
                                    smb_fsm_q   <= SMB_IDLE;
                                end
                            end
                        end
                        SMB_RD1: smb_fsm_q <= SMB_WT1;
                        SMB_WT1: begin
                            if (spd_rd_valid) begin
                                smbdat1_q   <= spd_rd_data;
                                smbsts_q[1] <= 1'b1;
                                smb_fsm_q   <= SMB_IDLE;
                            end
                        end
                        default: smb_fsm_q <= SMB_IDLE;
                    endcase

                    if (io_valid && io_we) begin
                        if (sel_apmc && io_be[2]) begin
                            apmc_q <= io_wdata[23:16];
                            if (glbctl_q[0] && devactb_apmc_en) begin
                                glbsts_q[5] <= 1'b1;
                                if (smi_armed_q) begin
                                    smi_n_q     <= 1'b0;
                                    smi_armed_q <= 1'b0;
                                end
                            end
                        end
                        if (sel_apms && io_be[3]) begin
                            apms_q <= io_wdata[31:24];
                        end

                        if (sel_pm) begin
                            case (pm_off[5:2])
                                4'h0: begin
                                    if (io_be[0]) pmsts_q[7:0]  <= pmsts_q[7:0]  & ~io_wdata[7:0];
                                    if (io_be[1]) pmsts_q[15:8] <= pmsts_q[15:8] & ~io_wdata[15:8];
                                    if (io_be[2]) pmen_q[7:0]   <= io_wdata[23:16];
                                    if (io_be[3]) pmen_q[15:8]  <= io_wdata[31:24];
                                end
                                4'h1: begin
                                    if (io_be[0]) pmcntrl_q[7:0] <= io_wdata[7:0];
                                    if (io_be[1]) begin
                                        pmcntrl_q[15:8] <= {2'b00, 1'b0, io_wdata[12:8]};
                                        if (io_wdata[13] && ((io_wdata[12:10] == 3'b000) || (io_wdata[12:10] == 3'b101))) begin
                                            soft_off_q <= 1'b1;
                                        end
                                    end
                                end
                                4'h6: begin
                                    if (io_be[0]) glbsts_q[7:0]  <= glbsts_q[7:0]  & ~io_wdata[7:0];
                                    if (io_be[1]) glbsts_q[15:8] <= glbsts_q[15:8] & ~io_wdata[15:8];
                                end
                                4'hA: begin
                                    if (io_be[0]) glbctl_q[7:0]   <= io_wdata[7:0];
                                    if (io_be[1]) glbctl_q[15:8]  <= io_wdata[15:8];
                                    if (io_be[2]) begin
                                        glbctl_q[23:17] <= io_wdata[23:17];
                                        if (io_wdata[16]) begin
                                            smi_armed_q <= 1'b1;
                                            smi_n_q     <= 1'b1;
                                        end
                                    end
                                    if (io_be[3]) glbctl_q[31:24] <= io_wdata[31:24];
                                end
                                4'hB: begin
                                    if (io_be[0]) devsts_q[7:0]   <= devsts_q[7:0]   & ~io_wdata[7:0];
                                    if (io_be[1]) devsts_q[15:8]  <= devsts_q[15:8]  & ~io_wdata[15:8];
                                    if (io_be[2]) devsts_q[23:16] <= devsts_q[23:16] & ~io_wdata[23:16];
                                    if (io_be[3]) devsts_q[31:24] <= devsts_q[31:24] & ~io_wdata[31:24];
                                end
                                default: ;
                            endcase
                        end

                        if (sel_smb) begin
                            case (smb_off[3:2])
                                2'd0: begin
                                    if (io_be[0]) smbsts_q[7:1] <= smbsts_q[7:1] & ~io_wdata[7:1];
                                    if (io_be[2]) begin
                                        smbcnt_q <= {1'b0, 1'b0, io_wdata[21:16]};
                                        if (io_wdata[22]) begin
                                            if (((smbadd_q[7:1] == 7'h50) || (smbadd_q[7:1] == 7'h51)) && smbadd_q[0]) begin
                                                smb_is_word_q <= (io_wdata[20:18] == 3'b011);
                                                smb_fsm_q     <= SMB_RD0;
                                            end else begin
                                                smbsts_q[2] <= 1'b1;
                                            end
                                        end
                                    end
                                    if (io_be[3]) smbcmd_q <= io_wdata[31:24];
                                end
                                2'd1: begin
                                    if (io_be[0]) smbadd_q  <= io_wdata[7:0];
                                    if (io_be[1]) smbdat0_q <= io_wdata[15:8];
                                    if (io_be[2]) smbdat1_q <= io_wdata[23:16];
                                    if (io_be[3]) smbblk_q  <= io_wdata[31:24];
                                end
                                default: ;
                            endcase
                        end

                        if (sel_usb) begin
                            case (usb_off[4:2])
                                3'd0: begin
                                    if (io_be[0]) usbcmd_q[7:0]  <= io_wdata[7:0] & 8'hF9;
                                    if (io_be[1]) usbcmd_q[15:8] <= io_wdata[15:8];
                                    if (io_be[2]) usbsts_q[4:0]  <= usbsts_q[4:0] & ~io_wdata[20:16];
                                end
                                3'd1: begin
                                    if (io_be[0]) usbintr_q[7:0]  <= io_wdata[7:0];
                                    if (io_be[1]) usbintr_q[15:8] <= io_wdata[15:8];
                                    if (io_be[2]) frnum_q[7:0]    <= io_wdata[23:16];
                                    if (io_be[3]) frnum_q[15:8]   <= io_wdata[31:24];
                                end
                                3'd2: begin
                                    if (io_be[0]) flbase_q[7:0]   <= io_wdata[7:0];
                                    if (io_be[1]) flbase_q[15:8]  <= io_wdata[15:8];
                                    if (io_be[2]) flbase_q[23:16] <= io_wdata[23:16];
                                    if (io_be[3]) flbase_q[31:24] <= io_wdata[31:24];
                                end
                                3'd3: begin
                                    if (io_be[0]) sofmod_q <= io_wdata[7:0];
                                end
                                default: ;
                            endcase
                        end
                    end
                end
            end
        end
    endgenerate

endmodule
