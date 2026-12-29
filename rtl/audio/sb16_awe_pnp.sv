// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Creative Sound Blaster AWE32 PnP (CTL0044) / SB16 PnP (CTL0028) ISA PnP v1.0a.
// Enumerates LDN 0 (CTL0001 SB16/MPU/OPL3), LDN 1 (CTL7001 Gameport), and
// LDN 2 (CTL0021 EMU8000). Boots active at classic non-PnP defaults (0x220,
// IRQ5, DMA1/DMA5, 0x388, 0x200, 0x620/0xA20/0xE20) so legacy DOS software runs
// immediately without CTCM.

module sb16_awe_pnp #(
    parameter bit ENABLE_EMU8000 = 1'b1,
    parameter bit USE_MLAB       = 1'b0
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
    output logic        ldn1_active,
    output logic [15:0] game_base,
    output logic        pnp_cfg_tog,
    output logic [3:0]  act_irq,
    output logic [2:0]  act_dma8,
    output logic [2:0]  act_dma16,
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
    localparam logic [6:0] RES_END_IDX   = ENABLE_EMU8000 ? 7'd125 : 7'd95;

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
    logic [15:0] sb_base_q, mpu_base_q, opl_base_q, game_base_q;
    logic [15:0] emu_b0_q, emu_b1_q, emu_b2_q;
    logic [3:0]  irq_q;
    logic [2:0]  dma8_q, dma16_q;
    logic        pnp_cfg_tog_q;

    wire [15:0]  eff_sb_base   = USE_MLAB ? {8'h02, sb_base_q[7:5], 5'b00000} : sb_base_q;
    wire [15:0]  eff_mpu_base  = USE_MLAB ? 16'h0330 : mpu_base_q;
    wire [15:0]  eff_opl_base  = USE_MLAB ? 16'h0388 : opl_base_q;
    wire [15:0]  eff_game_base = USE_MLAB ? 16'h0200 : game_base_q;

    // Compact ISA PnP resource data ROM (CTL0044/CTL0028 + LDN 0 CTL0001 + LDN 1 CTL7001 + optional LDN 2 CTL0021)
    logic [7:0] res_rom_q;
    logic [6:0] res_idx_next;

    function automatic logic [7:0] res_rom_fn(input logic [6:0] idx);
        case (idx)
            7'd0:   return 8'h0E;
            7'd1:   return 8'h8C;
            7'd2:   return 8'h00;
            7'd3:   return ENABLE_EMU8000 ? 8'h44 : 8'h28;
            7'd4:   return 8'h01;
            7'd5, 7'd6, 7'd7: return 8'h00;
            7'd8:   return ENABLE_EMU8000 ? 8'h2C : 8'hE6;
            7'd9:   return 8'h0A;
            7'd10:  return 8'h10;
            7'd11:  return 8'h10;
            7'd12:  return 8'h82;
            7'd13:  return 8'h0C;
            7'd14:  return 8'h00;
            7'd15:  return "S";
            7'd16:  return "B";
            7'd17:  return " ";
            7'd18:  return ENABLE_EMU8000 ? "A" : "1";
            7'd19:  return ENABLE_EMU8000 ? "W" : "6";
            7'd20:  return ENABLE_EMU8000 ? "E" : " ";
            7'd21:  return ENABLE_EMU8000 ? "3" : "P";
            7'd22:  return ENABLE_EMU8000 ? "2" : "n";
            7'd23:  return ENABLE_EMU8000 ? " " : "P";
            7'd24:  return ENABLE_EMU8000 ? "P" : " ";
            7'd25:  return ENABLE_EMU8000 ? "n" : " ";
            7'd26:  return ENABLE_EMU8000 ? "P" : " ";
            7'd27:  return 8'h15;
            7'd28:  return 8'h0E;
            7'd29:  return 8'h8C;
            7'd30:  return 8'h00;
            7'd31:  return 8'h01;
            7'd32:  return 8'h00;
            7'd33:  return 8'h47;
            7'd34:  return 8'h01;
            7'd35:  return 8'h20;
            7'd36:  return 8'h02;
            7'd37:  return 8'h80;
            7'd38:  return 8'h02;
            7'd39:  return 8'h20;
            7'd40:  return 8'h10;
            7'd41:  return 8'h47;
            7'd42:  return 8'h01;
            7'd43:  return 8'h30;
            7'd44:  return 8'h03;
            7'd45:  return 8'h30;
            7'd46:  return 8'h03;
            7'd47:  return 8'h02;
            7'd48:  return 8'h02;
            7'd49:  return 8'h47;
            7'd50:  return 8'h01;
            7'd51:  return 8'h88;
            7'd52:  return 8'h03;
            7'd53:  return 8'h88;
            7'd54:  return 8'h03;
            7'd55:  return 8'h01;
            7'd56:  return 8'h04;
            7'd57:  return 8'h31;
            7'd58:  return 8'h00;
            7'd59:  return 8'h22;
            7'd60:  return 8'h20;
            7'd61:  return 8'h00;
            7'd62:  return 8'h2A;
            7'd63:  return 8'h02;
            7'd64:  return 8'h00;
            7'd65:  return 8'h2A;
            7'd66:  return 8'h20;
            7'd67:  return 8'h02;
            7'd68:  return 8'h31;
            7'd69:  return 8'h01;
            7'd70:  return 8'h22;
            7'd71:  return 8'hA0;
            7'd72:  return 8'h06;
            7'd73:  return 8'h2A;
            7'd74:  return 8'h0B;
            7'd75:  return 8'h00;
            7'd76:  return 8'h2A;
            7'd77:  return 8'hE0;
            7'd78:  return 8'h02;
            7'd79:  return 8'h38;
            7'd80:  return 8'h15;
            7'd81:  return 8'h0E;
            7'd82:  return 8'h8C;
            7'd83:  return 8'h70;
            7'd84:  return 8'h01;
            7'd85:  return 8'h00;
            7'd86:  return 8'h47;
            7'd87:  return 8'h01;
            7'd88:  return 8'h00;
            7'd89:  return 8'h02;
            7'd90:  return 8'h00;
            7'd91:  return 8'h02;
            7'd92:  return 8'h01;
            7'd93:  return 8'h08;
            7'd94:  return ENABLE_EMU8000 ? 8'h15 : 8'h79;
            7'd95:  return ENABLE_EMU8000 ? 8'h0E : 8'h71;
            7'd96:  return ENABLE_EMU8000 ? 8'h8C : 8'hFF;
            7'd97:  return ENABLE_EMU8000 ? 8'h00 : 8'hFF;
            7'd98:  return ENABLE_EMU8000 ? 8'h21 : 8'hFF;
            7'd99:  return ENABLE_EMU8000 ? 8'h00 : 8'hFF;
            7'd100, 7'd108, 7'd116: return ENABLE_EMU8000 ? 8'h47 : 8'hFF;
            7'd101, 7'd109, 7'd117: return ENABLE_EMU8000 ? 8'h01 : 8'hFF;
            7'd102, 7'd106, 7'd110,
            7'd114, 7'd118, 7'd122: return ENABLE_EMU8000 ? 8'h20 : 8'hFF;
            7'd103, 7'd105:         return ENABLE_EMU8000 ? 8'h06 : 8'hFF;
            7'd104, 7'd112, 7'd120: return ENABLE_EMU8000 ? 8'h80 : 8'hFF;
            7'd107, 7'd115, 7'd123: return ENABLE_EMU8000 ? 8'h04 : 8'hFF;
            7'd111, 7'd113:         return ENABLE_EMU8000 ? 8'h0A : 8'hFF;
            7'd119, 7'd121:         return ENABLE_EMU8000 ? 8'h0E : 8'hFF;
            7'd124: return ENABLE_EMU8000 ? 8'h79 : 8'hFF;
            7'd125: return ENABLE_EMU8000 ? 8'hC6 : 8'hFF;
            default: return 8'hFF;
        endcase
    endfunction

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
                            3'd2:    rdata = {7'd0, ENABLE_EMU8000 && ldn2_act_q};
                            default: rdata = 8'h00;
                        endcase
                    end
                    8'h60: rdata = (ldn_q == 3'd0) ? eff_sb_base[15:8]   :
                                   (ldn_q == 3'd1) ? eff_game_base[15:8] :
                                   (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b0_q[15:8] : 8'h00;
                    8'h61: rdata = (ldn_q == 3'd0) ? eff_sb_base[7:0]    :
                                   (ldn_q == 3'd1) ? eff_game_base[7:0]  :
                                   (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b0_q[7:0]  : 8'h00;
                    8'h62: rdata = (ldn_q == 3'd0) ? eff_mpu_base[15:8]  : (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b1_q[15:8] : 8'h00;
                    8'h63: rdata = (ldn_q == 3'd0) ? eff_mpu_base[7:0]   : (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b1_q[7:0]  : 8'h00;
                    8'h64: rdata = (ldn_q == 3'd0) ? eff_opl_base[15:8]  : (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b2_q[15:8] : 8'h00;
                    8'h65: rdata = (ldn_q == 3'd0) ? eff_opl_base[7:0]   : (ENABLE_EMU8000 && (ldn_q == 3'd2)) ? emu_b2_q[7:0]  : 8'h00;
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

    (* romstyle = "M10K" *) logic [7:0] res_rom_mem [0:127];
    initial begin
        for (int i = 0; i < 128; i = i + 1) res_rom_mem[i] = res_rom_fn(i[6:0]);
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

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            pnp_cfg_tog_q <= 1'b0;
        end else if (pnp_cfg_rst ||
                     (pnp_cfg_wr && (ldn_q == 3'd0) &&
                      ((pnp_addr_q == 8'h70) || (pnp_addr_q == 8'h74) || (pnp_addr_q == 8'h75)))) begin
            pnp_cfg_tog_q <= ~pnp_cfg_tog_q;
        end
    end

    // Separate synchronous reset/preset domain for logical device config registers
    // so Cyclone V maps (rst || pnp_cfg_rst) onto dedicated LAB-wide SCLR/SLOAD + ENA.
    always_ff @(posedge clk_cpu) begin
        if (rst || pnp_cfg_rst) begin
            ldn_q       <= 3'd0;
            ldn0_act_q  <= 1'b1;
            ldn1_act_q  <= 1'b1;
            ldn2_act_q  <= ENABLE_EMU8000;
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
                    if (!USE_MLAB && (ldn_q == 3'd0))           sb_base_q[15:8]   <= wdata;
                    else if (!USE_MLAB && (ldn_q == 3'd1))      game_base_q[15:8] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b0_q[15:8]    <= wdata;
                end
                8'h61: begin
                    if (ldn_q == 3'd0) begin
                        sb_base_q[7:5] <= wdata[7:5];
                        if (!USE_MLAB) sb_base_q[4:0] <= wdata[4:0];
                    end else if (!USE_MLAB && (ldn_q == 3'd1))  game_base_q[7:0] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b0_q[7:0]    <= wdata;
                end
                8'h62: begin
                    if (!USE_MLAB && (ldn_q == 3'd0))           mpu_base_q[15:8] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b1_q[15:8]   <= wdata;
                end
                8'h63: begin
                    if (!USE_MLAB && (ldn_q == 3'd0))           mpu_base_q[7:0] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b1_q[7:0]   <= wdata;
                end
                8'h64: begin
                    if (!USE_MLAB && (ldn_q == 3'd0))           opl_base_q[15:8] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b2_q[15:8]   <= wdata;
                end
                8'h65: begin
                    if (!USE_MLAB && (ldn_q == 3'd0))           opl_base_q[7:0] <= wdata;
                    else if (ENABLE_EMU8000 && (ldn_q == 3'd2)) emu_b2_q[7:0]   <= wdata;
                end
                8'h70: if (ldn_q == 3'd0) irq_q   <= wdata[3:0];
                8'h74: if (ldn_q == 3'd0) dma8_q  <= wdata[2:0];
                8'h75: if (ldn_q == 3'd0) dma16_q <= wdata[2:0];
                default: ;
            endcase
        end
    end

    assign ldn0_active = en_awe && ldn0_act_q;
    assign ldn1_active = en_awe && ldn1_act_q;
    assign ldn2_active = ENABLE_EMU8000 && en_awe && ldn2_act_q;
    assign sb_base     = eff_sb_base;
    assign mpu_base    = eff_mpu_base;
    assign opl_base    = eff_opl_base;
    assign game_base   = eff_game_base;
    assign pnp_cfg_tog = pnp_cfg_tog_q;
    assign act_irq     = irq_q;
    assign act_dma8    = dma8_q;
    assign act_dma16   = dma16_q;
    assign emu_base0   = ENABLE_EMU8000 ? emu_b0_q : 16'h0620;
    assign emu_base1   = ENABLE_EMU8000 ? emu_b1_q : 16'h0A20;
    assign emu_base2   = ENABLE_EMU8000 ? emu_b2_q : 16'h0E20;

endmodule
