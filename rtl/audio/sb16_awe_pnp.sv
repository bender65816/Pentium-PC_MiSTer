// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Creative Sound Blaster AWE32 PnP (CTL0044) ISA Plug-and-Play v1.0a controller.
// Enumerates LDN 0 (CTL0041 SB16/MPU/OPL3), LDN 1 (CTL7001 Gameport), and
// LDN 2 (CTL0021 EMU8000). Boots active at classic non-PnP defaults (0x220,
// IRQ5, DMA1/DMA5, 0x388, 0x620/0xA20/0xE20) so legacy DOS software runs
// immediately without CTCM.

module sb16_awe_pnp (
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
    output logic [15:0] opl_base,
    output logic [3:0]  pnp_irq,
    output logic [2:0]  pnp_dma8,
    output logic [2:0]  pnp_dma16,
    output logic        ldn2_active,
    output logic [15:0] emu_base0,
    output logic [15:0] emu_base1,
    output logic [15:0] emu_base2
);

    // 72-bit PnP Serial Identifier: CTL0044 (0x0E, 0x8C, 0x00, 0x44), serial 0x00000001, LFSR csum
    localparam logic [71:0] SERIAL_ID = {
        8'hA1,       // LFSR checksum over low 64 bits
        32'h00000001,// Serial number
        8'h44,       // Product ID low  ('0044')
        8'h00,       // Product ID high
        8'h8C,       // Vendor ID low   ('CTL')
        8'h0E        // Vendor ID high
    };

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
    logic [15:0] game_base_q;
    logic [15:0] emu_b0_q, emu_b1_q, emu_b2_q;
    logic [3:0]  irq_q;
    logic [2:0]  dma8_q, dma16_q;

    // Compact ISA PnP resource data ROM (CTL0044 + LDN 0 CTL0041 + LDN 1 CTL7001 + LDN 2 CTL0021)
    function automatic logic [7:0] res_rom(input logic [6:0] idx);
        case (idx)
            // Card serial ID (9 bytes)
            7'd0:  res_rom = 8'h0E;
            7'd1:  res_rom = 8'h8C;
            7'd2:  res_rom = 8'h00;
            7'd3:  res_rom = 8'h44;
            7'd4:  res_rom = 8'h01;
            7'd5:  res_rom = 8'h00;
            7'd6:  res_rom = 8'h00;
            7'd7:  res_rom = 8'h00;
            7'd8:  res_rom = 8'hA1;
            // PnP version 1.0, vendor 1.0
            7'd9:  res_rom = 8'h0A;
            7'd10: res_rom = 8'h10;
            7'd11: res_rom = 8'h10;
            // ANSI Identifier: "SB AWE32 PnP" (12 bytes)
            7'd12: res_rom = 8'h82;
            7'd13: res_rom = 8'h0C;
            7'd14: res_rom = 8'h00;
            7'd15: res_rom = "S";
            7'd16: res_rom = "B";
            7'd17: res_rom = " ";
            7'd18: res_rom = "A";
            7'd19: res_rom = "W";
            7'd20: res_rom = "E";
            7'd21: res_rom = "3";
            7'd22: res_rom = "2";
            7'd23: res_rom = " ";
            7'd24: res_rom = "P";
            7'd25: res_rom = "n";
            7'd26: res_rom = "P";
            // LDN 0: CTL0041 (Audio: SB16 0x220/16, MPU 0x330/2, OPL3 0x388/4, IRQ5, DMA1/5)
            7'd27: res_rom = 8'h15;
            7'd28: res_rom = 8'h0E;
            7'd29: res_rom = 8'h8C;
            7'd30: res_rom = 8'h00;
            7'd31: res_rom = 8'h41;
            7'd32: res_rom = 8'h00;
            7'd33: res_rom = 8'h47; 7'd34: res_rom = 8'h01;
            7'd35: res_rom = 8'h20; 7'd36: res_rom = 8'h02;
            7'd37: res_rom = 8'h80; 7'd38: res_rom = 8'h02;
            7'd39: res_rom = 8'h20; 7'd40: res_rom = 8'h10;
            7'd41: res_rom = 8'h47; 7'd42: res_rom = 8'h01;
            7'd43: res_rom = 8'h00; 7'd44: res_rom = 8'h03;
            7'd45: res_rom = 8'h30; 7'd46: res_rom = 8'h03;
            7'd47: res_rom = 8'h30; 7'd48: res_rom = 8'h02;
            7'd49: res_rom = 8'h47; 7'd50: res_rom = 8'h01;
            7'd51: res_rom = 8'h88; 7'd52: res_rom = 8'h03;
            7'd53: res_rom = 8'h88; 7'd54: res_rom = 8'h03;
            7'd55: res_rom = 8'h01; 7'd56: res_rom = 8'h04;
            7'd57: res_rom = 8'h22; 7'd58: res_rom = 8'hA0; 7'd59: res_rom = 8'h06; // IRQ 5,7,9,10
            7'd60: res_rom = 8'h2A; 7'd61: res_rom = 8'h0B; 7'd62: res_rom = 8'h00; // DMA 0,1,3
            7'd63: res_rom = 8'h2A; 7'd64: res_rom = 8'hE0; 7'd65: res_rom = 8'h02; // DMA 5,6,7
            // LDN 1: CTL7001 (Gameport placeholder)
            7'd66: res_rom = 8'h15;
            7'd67: res_rom = 8'h0E;
            7'd68: res_rom = 8'h8C;
            7'd69: res_rom = 8'h70;
            7'd70: res_rom = 8'h01;
            7'd71: res_rom = 8'h00;
            // LDN 2: CTL0021 (EMU8000 WaveTable 0x620, 0xA20, 0xE20)
            7'd72: res_rom = 8'h15;
            7'd73: res_rom = 8'h0E;
            7'd74: res_rom = 8'h8C;
            7'd75: res_rom = 8'h00;
            7'd76: res_rom = 8'h21;
            7'd77: res_rom = 8'h00;
            7'd78: res_rom = 8'h47; 7'd79: res_rom = 8'h01;
            7'd80: res_rom = 8'h20; 7'd81: res_rom = 8'h06;
            7'd82: res_rom = 8'h80; 7'd83: res_rom = 8'h06;
            7'd84: res_rom = 8'h20; 7'd85: res_rom = 8'h04;
            7'd86: res_rom = 8'h47; 7'd87: res_rom = 8'h01;
            7'd88: res_rom = 8'h20; 7'd89: res_rom = 8'h0A;
            7'd90: res_rom = 8'h80; 7'd91: res_rom = 8'h0A;
            7'd92: res_rom = 8'h20; 7'd93: res_rom = 8'h04;
            7'd94: res_rom = 8'h47; 7'd95: res_rom = 8'h01;
            7'd96: res_rom = 8'h20; 7'd97: res_rom = 8'h0E;
            7'd98: res_rom = 8'h80; 7'd99: res_rom = 8'h0E;
            7'd100: res_rom = 8'h20; 7'd101: res_rom = 8'h04;
            // End tag
            7'd102: res_rom = 8'h79;
            7'd103: res_rom = 8'h00;
            default: res_rom = 8'h00;
        endcase
    endfunction

    logic is_pnp_addr_wr, is_pnp_data_wr, is_pnp_rd;
    assign is_pnp_addr_wr = en_awe && !aen && iow && (addr == 16'h0279);
    assign is_pnp_data_wr = en_awe && !aen && iow && (addr == 16'h0A79);
    assign is_pnp_rd      = en_awe && !aen && ior && (addr == {6'd0, rd_port_q}) &&
                            (rd_port_q >= 10'h203) &&
                            ((state_q == PNP_ISOLATION) || (state_q == PNP_CONFIG));

    // Claim writes to 0x279/0xA79 and reads to active read-data port
    assign claim = is_pnp_addr_wr || is_pnp_data_wr || is_pnp_rd;

    logic iso_bit;
    assign iso_bit = (iso_step_q[7:1] < 7'd72) ? SERIAL_ID[iso_step_q[7:1]] : 1'b0;

    always_comb begin
        rdata = 8'hFF;
        if (is_pnp_rd) begin
            if (state_q == PNP_ISOLATION) begin
                if (pnp_addr_q == 8'h01) begin
                    if (iso_bit) begin
                        rdata = iso_step_q[0] ? 8'hAA : 8'h55;
                    end else begin
                        rdata = 8'h00;
                    end
                end
            end else if (state_q == PNP_CONFIG) begin
                case (pnp_addr_q)
                    8'h04: rdata = res_rom(res_idx_q);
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
                    8'h60: rdata = (ldn_q == 3'd0) ? sb_base_q[15:8] :
                                   (ldn_q == 3'd2) ? emu_b0_q[15:8]  : game_base_q[15:8];
                    8'h61: rdata = (ldn_q == 3'd0) ? sb_base_q[7:0]  :
                                   (ldn_q == 3'd2) ? emu_b0_q[7:0]   : game_base_q[7:0];
                    8'h62: rdata = (ldn_q == 3'd0) ? mpu_base_q[15:8] : emu_b1_q[15:8];
                    8'h63: rdata = (ldn_q == 3'd0) ? mpu_base_q[7:0]  : emu_b1_q[7:0];
                    8'h64: rdata = (ldn_q == 3'd0) ? opl_base_q[15:8] : emu_b2_q[15:8];
                    8'h65: rdata = (ldn_q == 3'd0) ? opl_base_q[7:0]  : emu_b2_q[7:0];
                    8'h70: rdata = (ldn_q == 3'd0) ? {4'd0, irq_q}   : 8'h00;
                    8'h74: rdata = (ldn_q == 3'd0) ? {5'd0, dma8_q}  : 8'h04;
                    8'h75: rdata = (ldn_q == 3'd0) ? {5'd0, dma16_q} : 8'h04;
                    default: rdata = 8'h00;
                endcase
            end
        end
    end

    logic [7:0] lfsr_next;
    assign lfsr_next = {key_lfsr_q[0] ^ key_lfsr_q[1], key_lfsr_q[7:1]};

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            state_q     <= PNP_WAIT_KEY;
            key_lfsr_q  <= 8'h6A;
            key_idx_q   <= 6'd0;
            pnp_addr_q  <= 8'h00;
            rd_port_q   <= 10'h20B;
            csn_q       <= 8'h00;
            ldn_q       <= 3'd0;
            iso_step_q  <= 8'd0;
            res_idx_q   <= 7'd0;

            // Classic non-PnP defaults active immediately after reset
            ldn0_act_q  <= 1'b1;
            ldn1_act_q  <= 1'b0;
            ldn2_act_q  <= 1'b1;
            sb_base_q   <= 16'h0220;
            mpu_base_q  <= 16'h0330;
            opl_base_q  <= 16'h0388;
            game_base_q <= 16'h0200;
            emu_b0_q    <= 16'h0620;
            emu_b1_q    <= 16'h0A20;
            emu_b2_q    <= 16'h0E20;
            irq_q       <= 4'd5;
            dma8_q      <= 3'd1;
            dma16_q     <= 3'd5;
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
                        if (wdata[0]) begin
                            ldn0_act_q <= 1'b1;
                            ldn2_act_q <= 1'b1;
                        end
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
                            res_idx_q  <= 7'd0;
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
                        end
                    end
                    8'h07: if (state_q == PNP_CONFIG) ldn_q <= wdata[2:0];
                    8'h30: if (state_q == PNP_CONFIG) begin
                        case (ldn_q)
                            3'd0: ldn0_act_q <= wdata[0];
                            3'd1: ldn1_act_q <= wdata[0];
                            3'd2: ldn2_act_q <= wdata[0];
                            default: ;
                        endcase
                    end
                    8'h60: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      sb_base_q[15:8]   <= wdata;
                        else if (ldn_q == 3'd1) game_base_q[15:8] <= wdata;
                        else if (ldn_q == 3'd2) emu_b0_q[15:8]    <= wdata;
                    end
                    8'h61: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      sb_base_q[7:0]   <= wdata;
                        else if (ldn_q == 3'd1) game_base_q[7:0] <= wdata;
                        else if (ldn_q == 3'd2) emu_b0_q[7:0]    <= wdata;
                    end
                    8'h62: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      mpu_base_q[15:8] <= wdata;
                        else if (ldn_q == 3'd2) emu_b1_q[15:8]   <= wdata;
                    end
                    8'h63: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      mpu_base_q[7:0] <= wdata;
                        else if (ldn_q == 3'd2) emu_b1_q[7:0]   <= wdata;
                    end
                    8'h64: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      opl_base_q[15:8] <= wdata;
                        else if (ldn_q == 3'd2) emu_b2_q[15:8]   <= wdata;
                    end
                    8'h65: if (state_q == PNP_CONFIG) begin
                        if (ldn_q == 3'd0)      opl_base_q[7:0] <= wdata;
                        else if (ldn_q == 3'd2) emu_b2_q[7:0]   <= wdata;
                    end
                    8'h70: if ((state_q == PNP_CONFIG) && (ldn_q == 3'd0)) irq_q   <= wdata[3:0];
                    8'h74: if ((state_q == PNP_CONFIG) && (ldn_q == 3'd0)) dma8_q  <= wdata[2:0];
                    8'h75: if ((state_q == PNP_CONFIG) && (ldn_q == 3'd0)) dma16_q <= wdata[2:0];
                    default: ;
                endcase
            end else if (is_pnp_rd) begin
                if ((state_q == PNP_ISOLATION) && (pnp_addr_q == 8'h01)) begin
                    if (iso_step_q == 8'd143) iso_step_q <= 8'd0;
                    else                      iso_step_q <= iso_step_q + 8'd1;
                end else if ((state_q == PNP_CONFIG) && (pnp_addr_q == 8'h04)) begin
                    if (res_idx_q < 7'd103) res_idx_q <= res_idx_q + 7'd1;
                end
            end
        end
    end

    assign ldn0_active = en_awe && ldn0_act_q;
    assign ldn2_active = en_awe && ldn2_act_q;
    assign sb_base     = sb_base_q;
    assign opl_base    = opl_base_q;
    assign pnp_irq     = irq_q;
    assign pnp_dma8    = dma8_q;
    assign pnp_dma16   = dma16_q;
    assign emu_base0   = emu_b0_q;
    assign emu_base1   = emu_b1_q;
    assign emu_base2   = emu_b2_q;

endmodule
