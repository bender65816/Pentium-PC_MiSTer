// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Creative Sound Blaster AWE32 PnP (CTL0044) ISA Plug-and-Play v1.0a controller.
// Enumerates LDN 0 (CTL0041 SB16/MPU/OPL3), LDN 1 (CTL7001 Gameport), and
// LDN 2 (CTL0021 EMU8000). Boots active at classic non-PnP defaults (0x220,
// IRQ5, DMA1/DMA5, 0x388, 0x620/0xA20/0xE20) so legacy DOS software runs
// immediately without CTCM.

module sb16_awe_pnp #(
    parameter bit ENABLE_EMU8000 = 1'b1
) (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic        en_awe,

    // ISA I/O snoop/decode (clk_cpu / pci_ce domain)
    input  logic        ior,
    input  logic        iow,
    input  logic        aen,
    input  logic [15:0] addr,
    input  logic [7:0]  wdata,
    output logic        claim,
    output logic [7:0]  rdata,

    // Active resource assignments (reset to classic non-PnP defaults)
    output logic        ldn0_active,
    output logic [15:0] sb_base,
    output logic [15:0] mpu_base,
    output logic [15:0] opl_base,
    output logic [3:0]  pnp_irq,
    output logic        pnp_irq_ovr,
    output logic [2:0]  pnp_dma8,
    output logic        pnp_dma8_ovr,
    output logic [2:0]  pnp_dma16,
    output logic        pnp_dma16_ovr,
    output logic        ldn2_active,
    output logic [15:0] emu_base0,
    output logic [15:0] emu_base1,
    output logic [15:0] emu_base2
);

    // 72-bit PnP Serial Identifier:
    //   ENABLE_EMU8000=1: CTL0044 (0x0E, 0x8C, 0x00, 0x44), serial 0x00000001, LFSR csum 0x2C
    //   ENABLE_EMU8000=0: CTL0028 (0x0E, 0x8C, 0x00, 0x28), serial 0x00000001, LFSR csum 0xE6
    localparam logic [71:0] SERIAL_ID = {
        ENABLE_EMU8000 ? 8'h2C : 8'hE6, // LFSR checksum over low 64 bits (seed 0x6A)
        32'h00000001,                   // Serial number
        ENABLE_EMU8000 ? 8'h44 : 8'h28, // Product ID low ('0044' AWE32 / '0028' SB16)
        8'h00,                          // Product ID high
        8'h8C,                          // Vendor ID low  ('CTL')
        8'h0E                           // Vendor ID high
    };

    // Resource Data (0x04) starts at byte 9, immediately past the 9-byte Serial Identifier
    localparam logic [6:0] RES_START_IDX = 7'd9;
    localparam logic [6:0] RES_END_IDX   = ENABLE_EMU8000 ? 7'd118 : 7'd88;

    typedef enum logic [1:0] {
        PNP_WAIT_KEY  = 2'd0,
        PNP_SLEEP     = 2'd1,
        PNP_ISOLATION = 2'd2,
        PNP_CONFIG    = 2'd3
    } pnp_state_e;

    pnp_state_e  state_q;
    logic [7:0]  key_lfsr_q;
    logic [5:0]  key_idx_q;
    logic [7:0]  pnp_addr_q;
    logic [9:0]  rd_port_q;
    logic [7:0]  csn_q;
    logic [2:0]  ldn_q;
    logic [7:0]  iso_step_q;
    logic [6:0]  res_idx_q;

    // Logical device configuration registers
    logic        ldn0_act_q, ldn1_act_q, ldn2_act_q;
    logic [15:0] sb_base_q, mpu_base_q, opl_base_q;
    logic [15:0] emu_b0_q, emu_b1_q, emu_b2_q;
    logic [3:0]  irq_q;
    logic [2:0]  dma8_q, dma16_q;
    logic        irq_ovr_q, dma8_ovr_q, dma16_ovr_q;

    // Compact ISA PnP resource data M10K ROM (CTL0044 + LDN 0 CTL0041 + LDN 1 CTL7001 + LDN 2 CTL0021)
    (* romstyle = "M10K" *) logic [7:0] res_rom_mem [0:127];
    logic [7:0] res_rom_q;
    logic [6:0] res_idx_next;

    initial begin
        for (int i = 0; i < 128; i = i + 1) res_rom_mem[i] = 8'hFF;
        res_rom_mem[0]  = 8'h0E; res_rom_mem[1]  = 8'h8C; res_rom_mem[2]  = 8'h00;
        res_rom_mem[3]  = 8'h44; res_rom_mem[4]  = 8'h01; res_rom_mem[5]  = 8'h00;
        res_rom_mem[6]  = 8'h00; res_rom_mem[7]  = 8'h00; res_rom_mem[8]  = 8'h2C;
        res_rom_mem[9]  = 8'h0A; res_rom_mem[10] = 8'h10; res_rom_mem[11] = 8'h10;
        res_rom_mem[12] = 8'h82; res_rom_mem[13] = 8'h0C; res_rom_mem[14] = 8'h00;
        res_rom_mem[15] = "S";   res_rom_mem[16] = "B";   res_rom_mem[17] = " ";
        res_rom_mem[18] = "A";   res_rom_mem[19] = "W";   res_rom_mem[20] = "E";
        res_rom_mem[21] = "3";   res_rom_mem[22] = "2";   res_rom_mem[23] = " ";
        res_rom_mem[24] = "P";   res_rom_mem[25] = "n";   res_rom_mem[26] = "P";
        res_rom_mem[27] = 8'h15; res_rom_mem[28] = 8'h0E; res_rom_mem[29] = 8'h8C;
        res_rom_mem[30] = 8'h00; res_rom_mem[31] = 8'h41; res_rom_mem[32] = 8'h00;
        res_rom_mem[33] = 8'h47; res_rom_mem[34] = 8'h01; res_rom_mem[35] = 8'h20;
        res_rom_mem[36] = 8'h02; res_rom_mem[37] = 8'h80; res_rom_mem[38] = 8'h02;
        res_rom_mem[39] = 8'h20; res_rom_mem[40] = 8'h10; res_rom_mem[41] = 8'h47;
        res_rom_mem[42] = 8'h01; res_rom_mem[43] = 8'h30; res_rom_mem[44] = 8'h03;
        res_rom_mem[45] = 8'h30; res_rom_mem[46] = 8'h03; res_rom_mem[47] = 8'h10;
        res_rom_mem[48] = 8'h02; res_rom_mem[49] = 8'h47; res_rom_mem[50] = 8'h01;
        res_rom_mem[51] = 8'h88; res_rom_mem[52] = 8'h03; res_rom_mem[53] = 8'h88;
        res_rom_mem[54] = 8'h03; res_rom_mem[55] = 8'h01; res_rom_mem[56] = 8'h04;
        res_rom_mem[57] = 8'h31; res_rom_mem[58] = 8'h00; res_rom_mem[59] = 8'h22;
        res_rom_mem[60] = 8'h20; res_rom_mem[61] = 8'h00; res_rom_mem[62] = 8'h2A;
        res_rom_mem[63] = 8'h02; res_rom_mem[64] = 8'h00; res_rom_mem[65] = 8'h2A;
        res_rom_mem[66] = 8'h20; res_rom_mem[67] = 8'h02; res_rom_mem[68] = 8'h31;
        res_rom_mem[69] = 8'h01; res_rom_mem[70] = 8'h22; res_rom_mem[71] = 8'hA0;
        res_rom_mem[72] = 8'h06; res_rom_mem[73] = 8'h2A; res_rom_mem[74] = 8'h0A;
        res_rom_mem[75] = 8'h00; res_rom_mem[76] = 8'h2A; res_rom_mem[77] = 8'hE0;
        res_rom_mem[78] = 8'h02; res_rom_mem[79] = 8'h38; res_rom_mem[80] = 8'h15;
        res_rom_mem[81] = 8'h0E; res_rom_mem[82] = 8'h8C; res_rom_mem[83] = 8'h70;
        res_rom_mem[84] = 8'h01; res_rom_mem[85] = 8'h00; res_rom_mem[86] = 8'h15;
        res_rom_mem[87] = 8'h0E; res_rom_mem[88] = 8'h8C; res_rom_mem[89] = 8'h00;
        res_rom_mem[90] = 8'h21; res_rom_mem[91] = 8'h00; res_rom_mem[92] = 8'h47;
        res_rom_mem[93] = 8'h01; res_rom_mem[94] = 8'h20; res_rom_mem[95] = 8'h06;
        res_rom_mem[96] = 8'h80; res_rom_mem[97] = 8'h06; res_rom_mem[98] = 8'h20;
        res_rom_mem[99] = 8'h04; res_rom_mem[100]= 8'h47; res_rom_mem[101]= 8'h01;
        res_rom_mem[102]= 8'h20; res_rom_mem[103]= 8'h0A; res_rom_mem[104]= 8'h80;
        res_rom_mem[105]= 8'h0A; res_rom_mem[106]= 8'h20; res_rom_mem[107]= 8'h04;
        res_rom_mem[108]= 8'h47; res_rom_mem[109]= 8'h01; res_rom_mem[110]= 8'h20;
        res_rom_mem[111]= 8'h0E; res_rom_mem[112]= 8'h80; res_rom_mem[113]= 8'h0E;
        res_rom_mem[114]= 8'h20; res_rom_mem[115]= 8'h04; res_rom_mem[116]= 8'h79;
        res_rom_mem[117]= 8'hCE;
        if (!ENABLE_EMU8000) begin
            res_rom_mem[3]  = 8'h28; res_rom_mem[8]  = 8'hE6;
            res_rom_mem[18] = "1";   res_rom_mem[19] = "6";   res_rom_mem[20] = " ";
            res_rom_mem[21] = "P";   res_rom_mem[22] = "n";   res_rom_mem[23] = "P";
            res_rom_mem[24] = " ";   res_rom_mem[25] = " ";   res_rom_mem[26] = " ";
            res_rom_mem[86] = 8'h79; res_rom_mem[87] = 8'h79;
            for (int i = 88; i < 128; i = i + 1) res_rom_mem[i] = 8'hFF;
        end
    end

    logic is_pnp_addr_wr, is_pnp_data_wr, is_pnp_rd, pnp_drive_rd;
    assign is_pnp_addr_wr = en_awe && !aen && iow && (addr == 16'h0279);
    assign is_pnp_data_wr = en_awe && !aen && iow && (addr == 16'h0A79);
    assign is_pnp_rd      = en_awe && !aen && ior && (addr == {6'd0, rd_port_q}) &&
                            (rd_port_q >= 10'h203) &&
                            ((state_q == PNP_ISOLATION) || (state_q == PNP_CONFIG));

    logic iso_bit;
    assign iso_bit = (iso_step_q[7:1] < 7'd72) ? SERIAL_ID[iso_step_q[7:1]] : 1'b0;

    // During Serial Isolation (0x01), 1-bits drive 0x55/0xAA and 0-bits float open-bus
    assign pnp_drive_rd = (state_q == PNP_CONFIG) ||
                          ((state_q == PNP_ISOLATION) && (pnp_addr_q == 8'h01) && iso_bit);

    assign claim = is_pnp_addr_wr || is_pnp_data_wr || (is_pnp_rd && pnp_drive_rd);

    always_comb begin
        rdata = 8'hFF;
        if (is_pnp_rd) begin
            if (state_q == PNP_ISOLATION) begin
                if ((pnp_addr_q == 8'h01) && iso_bit) begin
                    rdata = iso_step_q[0] ? 8'hAA : 8'h55;
                end
            end else if (state_q == PNP_CONFIG) begin
                case (pnp_addr_q)
                    8'h04: rdata = res_rom_q;
                    8'h05: rdata = 8'h01; // Resource data ready
                    8'h06: rdata = csn_q;
                    8'h07: rdata = {5'd0, ldn_q};
                    8'h30: begin
                        case (ldn_q)
                            3'd0:    rdata = {7'd0, ldn0_act_q};
                            3'd1:    rdata = {7'd0, ldn1_act_q};
                            3'd2:    rdata = {7'd0, ldn2_act_q};
                            default: rdata = 8'h00;
                        endcase
                    end
                    8'h60: rdata = (ldn_q == 3'd0) ? sb_base_q[15:8]  : (ldn_q == 3'd2) ? emu_b0_q[15:8] : 8'h00;
                    8'h61: rdata = (ldn_q == 3'd0) ? sb_base_q[7:0]   : (ldn_q == 3'd2) ? emu_b0_q[7:0]  : 8'h00;
                    8'h62: rdata = (ldn_q == 3'd0) ? mpu_base_q[15:8] : (ldn_q == 3'd2) ? emu_b1_q[15:8] : 8'h00;
                    8'h63: rdata = (ldn_q == 3'd0) ? mpu_base_q[7:0]  : (ldn_q == 3'd2) ? emu_b1_q[7:0]  : 8'h00;
                    8'h64: rdata = (ldn_q == 3'd0) ? opl_base_q[15:8] : (ldn_q == 3'd2) ? emu_b2_q[15:8] : 8'h00;
                    8'h65: rdata = (ldn_q == 3'd0) ? opl_base_q[7:0]  : (ldn_q == 3'd2) ? emu_b2_q[7:0]  : 8'h00;
                    8'h70: rdata = (ldn_q == 3'd0) ? {4'd0, irq_q}                                       : 8'h00;
                    8'h71: rdata = ((ldn_q == 3'd0) && (irq_q != 4'd0)) ? 8'h02                          : 8'h00;
                    8'h74: rdata = (ldn_q == 3'd0) ? {5'd0, dma8_q}                                      : 8'h04;
                    8'h75: rdata = (ldn_q == 3'd0) ? {5'd0, dma16_q}                                     : 8'h04;
                    default: rdata = 8'h00;
                endcase
            end
        end
    end

    logic [7:0] lfsr_next;
    assign lfsr_next = {key_lfsr_q[0] ^ key_lfsr_q[1], key_lfsr_q[7:1]};

    always_comb begin
        res_idx_next = res_idx_q;
        if (rst) begin
            res_idx_next = RES_START_IDX;
        end else if (pci_ce) begin
            if (!is_pnp_addr_wr && is_pnp_data_wr && (state_q != PNP_WAIT_KEY)) begin
                if ((pnp_addr_q == 8'h03) && (wdata == 8'h00) && (csn_q == 8'h00)) begin
                    res_idx_next = RES_START_IDX;
                end else if ((pnp_addr_q == 8'h03) && (wdata != 8'h00) && (wdata == csn_q)) begin
                    res_idx_next = 7'd0;
                end else if ((pnp_addr_q == 8'h06) && (state_q == PNP_ISOLATION)) begin
                    res_idx_next = RES_START_IDX;
                end
            end else if (!is_pnp_addr_wr && !is_pnp_data_wr && is_pnp_rd &&
                         (state_q == PNP_CONFIG) && (pnp_addr_q == 8'h04) && (res_idx_q < RES_END_IDX)) begin
                res_idx_next = res_idx_q + 7'd1;
            end
        end
    end

    always_ff @(posedge clk_cpu) begin
        res_rom_q <= res_rom_mem[res_idx_next];
    end

    logic pnp_cfg_rst, pnp_cfg_wr;
    assign pnp_cfg_rst = pci_ce && !is_pnp_addr_wr && is_pnp_data_wr &&
                         (state_q != PNP_WAIT_KEY) && (pnp_addr_q == 8'h02) && wdata[0];
    assign pnp_cfg_wr  = pci_ce && !is_pnp_addr_wr && is_pnp_data_wr &&
                         (state_q == PNP_CONFIG);

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            state_q    <= PNP_WAIT_KEY;
            key_lfsr_q <= 8'h6A;
            key_idx_q  <= 6'd0;
            pnp_addr_q <= 8'h00;
            rd_port_q  <= 10'h20B;
            csn_q      <= 8'h00;
            iso_step_q <= 8'd0;
            res_idx_q  <= RES_START_IDX;
        end else if (pci_ce) begin
            if (is_pnp_addr_wr) begin
                if (state_q == PNP_WAIT_KEY) begin
                    if (wdata == key_lfsr_q) begin
                        if (key_idx_q == 6'd31) begin
                            state_q    <= PNP_SLEEP;
                            key_lfsr_q <= 8'h6A;
                            key_idx_q  <= 6'd0;
                        end else begin
                            key_lfsr_q <= lfsr_next;
                            key_idx_q  <= key_idx_q + 6'd1;
                        end
                    end else begin
                        key_lfsr_q <= 8'h6A;
                        key_idx_q  <= 6'd0;
                    end
                end else begin
                    pnp_addr_q <= wdata;
                end
            end else if (is_pnp_data_wr && (state_q != PNP_WAIT_KEY)) begin
                case (pnp_addr_q)
                    8'h00: rd_port_q <= {wdata, 2'b11};
                    8'h02: begin
                        if (wdata[1]) begin
                            state_q    <= PNP_WAIT_KEY;
                            key_lfsr_q <= 8'h6A;
                            key_idx_q  <= 6'd0;
                        end
                        if (wdata[2]) csn_q <= 8'h00;
                    end
                    8'h03: begin
                        if ((wdata == 8'h00) && (csn_q == 8'h00)) begin
                            state_q    <= PNP_ISOLATION;
                            iso_step_q <= 8'd0;
                            res_idx_q  <= RES_START_IDX;
                        end else if ((wdata != 8'h00) && (wdata == csn_q)) begin
                            state_q    <= PNP_CONFIG;
                            res_idx_q  <= 7'd0;
                        end else begin
                            state_q    <= PNP_SLEEP;
                        end
                    end
                    8'h06: begin
                        if ((state_q == PNP_ISOLATION) || (state_q == PNP_CONFIG)) begin
                            csn_q   <= wdata;
                            state_q <= PNP_CONFIG;
                            if (state_q == PNP_ISOLATION) res_idx_q <= RES_START_IDX;
                        end
                    end
                    default: ;
                endcase
            end else if (is_pnp_rd) begin
                if ((state_q == PNP_ISOLATION) && (pnp_addr_q == 8'h01)) begin
                    if (iso_step_q == 8'd143) iso_step_q <= 8'd0;
                    else                      iso_step_q <= iso_step_q + 8'd1;
                end else if ((state_q == PNP_CONFIG) && (pnp_addr_q == 8'h04)) begin
                    if (res_idx_q < RES_END_IDX) res_idx_q <= res_idx_q + 7'd1;
                end
            end
        end
    end

    // Separate synchronous reset/preset domain for logical device config registers
    // so Cyclone V maps (rst || pnp_cfg_rst) onto dedicated LAB-wide SCLR/SLOAD + ENA.
    always_ff @(posedge clk_cpu) begin
        if (rst || pnp_cfg_rst) begin
            ldn_q       <= 3'd0;
            ldn0_act_q  <= 1'b1;
            ldn1_act_q  <= 1'b0;
            ldn2_act_q  <= ENABLE_EMU8000;
            sb_base_q   <= 16'h0220;
            mpu_base_q  <= 16'h0330;
            opl_base_q  <= 16'h0388;
            emu_b0_q    <= 16'h0620;
            emu_b1_q    <= 16'h0A20;
            emu_b2_q    <= 16'h0E20;
            irq_q       <= 4'd5;
            dma8_q      <= 3'd1;
            dma16_q     <= 3'd5;
            irq_ovr_q   <= 1'b0;
            dma8_ovr_q  <= 1'b0;
            dma16_ovr_q <= 1'b0;
        end else if (pnp_cfg_wr) begin
            case (pnp_addr_q)
                8'h07: ldn_q <= wdata[2:0];
                8'h30: begin
                    case (ldn_q)
                        3'd0: ldn0_act_q <= wdata[0];
                        3'd1: ldn1_act_q <= wdata[0];
                        3'd2: if (ENABLE_EMU8000) ldn2_act_q <= wdata[0];
                        default: ;
                    endcase
                end
                8'h60: begin
                    if (ldn_q == 3'd0)      sb_base_q[15:8] <= wdata;
                    else if (ldn_q == 3'd2) emu_b0_q[15:8]  <= wdata;
                end
                8'h61: begin
                    if (ldn_q == 3'd0)      sb_base_q[7:0] <= wdata;
                    else if (ldn_q == 3'd2) emu_b0_q[7:0]  <= wdata;
                end
                8'h62: begin
                    if (ldn_q == 3'd0)      mpu_base_q[15:8] <= wdata;
                    else if (ldn_q == 3'd2) emu_b1_q[15:8]   <= wdata;
                end
                8'h63: begin
                    if (ldn_q == 3'd0)      mpu_base_q[7:0] <= wdata;
                    else if (ldn_q == 3'd2) emu_b1_q[7:0]   <= wdata;
                end
                8'h64: begin
                    if (ldn_q == 3'd0)      opl_base_q[15:8] <= wdata;
                    else if (ldn_q == 3'd2) emu_b2_q[15:8]   <= wdata;
                end
                8'h65: begin
                    if (ldn_q == 3'd0)      opl_base_q[7:0] <= wdata;
                    else if (ldn_q == 3'd2) emu_b2_q[7:0]   <= wdata;
                end
                8'h70: if (ldn_q == 3'd0) begin
                    irq_q     <= wdata[3:0];
                    irq_ovr_q <= 1'b1;
                end
                8'h74: if (ldn_q == 3'd0) begin
                    dma8_q     <= wdata[2:0];
                    dma8_ovr_q <= 1'b1;
                end
                8'h75: if (ldn_q == 3'd0) begin
                    dma16_q     <= wdata[2:0];
                    dma16_ovr_q <= 1'b1;
                end
                default: ;
            endcase
        end
    end

    assign ldn0_active   = en_awe && ldn0_act_q;
    assign ldn2_active   = ENABLE_EMU8000 && en_awe && ldn2_act_q;
    assign sb_base       = sb_base_q;
    assign mpu_base      = mpu_base_q;
    assign opl_base      = opl_base_q;
    assign pnp_irq       = irq_q;
    assign pnp_irq_ovr   = irq_ovr_q;
    assign pnp_dma8      = dma8_q;
    assign pnp_dma8_ovr  = dma8_ovr_q;
    assign pnp_dma16     = dma16_q;
    assign pnp_dma16_ovr = dma16_ovr_q;
    assign emu_base0     = emu_b0_q;
    assign emu_base1     = emu_b1_q;
    assign emu_base2     = emu_b2_q;

endmodule
