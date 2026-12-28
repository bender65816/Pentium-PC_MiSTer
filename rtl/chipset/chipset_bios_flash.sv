// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 256 KB JEDEC 29EE020 BIOS Flash controller backed by DDR3_BIOS_BASE with
// baked-in 64 KB Socket 7 SeaBIOS fallback and automatic HPS boot0.rom override
// (128 KB 29EE010 images auto-mirror to 0x20000..0x3FFFF; 256 KB images write flat).
// Reference: Intel 82439TX (290559-001), PIIX4 (290562-001), SST 29EE020 Datasheet.

module chipset_bios_flash
    import isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        por_rst,
    input  rom_ioctl_t  bios_ioctl,
    output logic        bios_wait,
    input  logic        flash_we_en,

    input  logic        req_valid,
    input  logic        req_we,
    input  logic        req_burst4,
    input  logic [17:0] req_addr,
    input  logic [63:0] req_wdata,
    input  logic [7:0]  req_be,
    output logic        rsp_ready,
    output logic        rsp_rvalid,
    output logic [63:0] rsp_rdata,

    output ddr3_req_t   ddr_req,
    input  ddr3_rsp_t   ddr_rsp
);

    typedef enum logic [2:0] {
        J_IDLE    = 3'd0,
        J_UNLOCK1 = 3'd1,
        J_UNLOCK2 = 3'd2,
        J_PROG    = 3'd3,
        J_ERASE1  = 3'd4,
        J_ERASE2  = 3'd5
    } jedec_state_e;

    typedef enum logic [2:0] {
        F_IDLE       = 3'd0,
        F_ID_RD      = 3'd1,
        F_DDR_RD_REQ = 3'd2,
        F_DDR_RD_DAT = 3'd3,
        F_DDR_WR     = 3'd4
    } flash_fsm_e;

    jedec_state_e jedec_q;
    logic         jedec_id_q;
    logic [10:0]  prog_page_q;
    logic         prog_started_q;
    logic [9:0]   prog_timer_q;

    flash_fsm_e   fsm_q;
    logic [14:0]  lat_word_q;
    logic         lat_burst4_q;
    logic [1:0]   beat_q;
    logic [63:0]  lat_wdata_q;
    logic [7:0]   lat_be_q;
    logic         ddr_rvalid_q;
    logic         id_rvalid_q;
    logic [63:0]  ddr_rdata_q;

    // Baked-in SeaBIOS power-on unpacker (automatically aborted/overridden when boot0.rom downloads)
    logic        unpack_busy;
    logic        unpack_done;
    logic        rom_mem_valid;
    logic        rom_mem_we;
    logic [17:3] rom_mem_qw_addr;
    logic [63:0] rom_mem_wdata;

    wire ext_bios_dl = bios_ioctl.download && (bios_ioctl.index == 8'h00);

    seabios_bios_rom u_seabios (
        .clk_cpu         (clk_cpu),
        .por_rst         (por_rst),
        .chip_rst        (rst),
        .ext_bios_dl     (ext_bios_dl),
        .unpack_busy     (unpack_busy),
        .unpack_done     (unpack_done),
        .rom_mem_valid   (rom_mem_valid),
        .rom_mem_we      (rom_mem_we),
        .rom_mem_qw_addr (rom_mem_qw_addr),
        .rom_mem_wdata   (rom_mem_wdata),
        .rom_mem_ready   (ddr_rsp.ready),
        .rom_mem_rvalid  (ddr_rsp.rvalid),
        .rom_mem_rdata   (ddr_rsp.rdata)
    );

    // ioctl BIOS download latch (16-bit word -> 64-bit DDR3_BIOS_BASE, auto-mirroring 0x00000..0x1FFFF)
    logic         ioctl_pend_q;
    logic         ioctl_mirror_q;
    logic [14:0]  ioctl_word_q;
    logic [15:0]  ioctl_dout_q;
    logic [7:0]   ioctl_be_q;

    logic ioctl_hit;
    assign ioctl_hit = ext_bios_dl && bios_ioctl.wr && !ioctl_pend_q;

    // Pre-register lowest active byte lane and JEDEC command byte while !req_valid (H_MEM_DEC)
    logic [2:0]  first_lane_c, first_lane_q;
    logic [7:0]  cmd_byte_q;
    logic [14:0] cmd_addr15;

    always_comb begin
        first_lane_c = 3'd0;
        if (req_be[0])      first_lane_c = 3'd0;
        else if (req_be[1]) first_lane_c = 3'd1;
        else if (req_be[2]) first_lane_c = 3'd2;
        else if (req_be[3]) first_lane_c = 3'd3;
        else if (req_be[4]) first_lane_c = 3'd4;
        else if (req_be[5]) first_lane_c = 3'd5;
        else if (req_be[6]) first_lane_c = 3'd6;
        else if (req_be[7]) first_lane_c = 3'd7;

        cmd_addr15 = {req_addr[14:3], first_lane_q};
    end

    always_ff @(posedge clk_cpu) begin
        if (!req_valid) begin
            first_lane_q <= first_lane_c;
            cmd_byte_q   <= req_wdata[first_lane_c * 8 +: 8];
        end
    end

    // DDR3 request output
    always_comb begin
        ddr_req       = DDR3_REQ_IDLE;
        ddr_req.wdata = lat_wdata_q;
        if (rom_mem_valid) begin
            ddr_req.valid    = 1'b1;
            ddr_req.we       = rom_mem_we;
            ddr_req.addr     = DDR3_BIOS_BASE + {14'd0, rom_mem_qw_addr};
            ddr_req.wdata    = rom_mem_wdata;
            ddr_req.be       = 8'hFF;
            ddr_req.burstcnt = 8'd1;
        end else if (ioctl_pend_q) begin
            ddr_req.valid    = 1'b1;
            ddr_req.we       = 1'b1;
            ddr_req.addr     = DDR3_BIOS_BASE + {14'd0, ioctl_word_q};
            ddr_req.wdata    = {4{ioctl_dout_q}};
            ddr_req.be       = ioctl_be_q;
            ddr_req.burstcnt = 8'd1;
        end else if (fsm_q == F_DDR_RD_REQ) begin
            ddr_req.valid    = 1'b1;
            ddr_req.we       = 1'b0;
            ddr_req.addr     = DDR3_BIOS_BASE + {14'd0, lat_word_q[14:2],
                                                 lat_burst4_q ? (lat_word_q[1:0] ^ beat_q) : lat_word_q[1:0]};
            ddr_req.be       = 8'hFF;
            ddr_req.burstcnt = (lat_burst4_q && (lat_word_q[1:0] == 2'b00)) ? 8'd4 : 8'd1;
        end else if (fsm_q == F_DDR_WR) begin
            ddr_req.valid    = 1'b1;
            ddr_req.we       = 1'b1;
            ddr_req.addr     = DDR3_BIOS_BASE + {14'd0, lat_word_q};
            ddr_req.be       = lat_be_q;
            ddr_req.burstcnt = 8'd1;
        end
    end

    assign bios_wait = ioctl_pend_q || (ext_bios_dl && unpack_busy);

    // Host response output
    always_comb begin
        rsp_ready  = 1'b0;
        rsp_rvalid = 1'b0;
        rsp_rdata  = 64'd0;

        if ((fsm_q == F_IDLE) && !ddr_rvalid_q && !id_rvalid_q && !ioctl_pend_q && !ioctl_hit && !unpack_busy) begin
            rsp_ready = 1'b1;
        end

        if (ddr_rvalid_q) begin
            rsp_rvalid = 1'b1;
            rsp_rdata  = ddr_rdata_q;
        end else if (id_rvalid_q) begin
            rsp_rvalid = 1'b1;
            // SST 29EE020 Software ID: 0xBF (Mfr) at even byte, 0x10 (Dev) at odd byte
            rsp_rdata  = {4{8'h10, 8'hBF}};
        end
    end

    always_ff @(posedge clk_cpu) begin
        if ((fsm_q == F_DDR_RD_DAT) && ddr_rsp.rvalid) ddr_rdata_q <= ddr_rsp.rdata;
        if (ioctl_hit) ioctl_dout_q <= bios_ioctl.dout;
        if ((fsm_q == F_IDLE) && !ioctl_pend_q && !ioctl_hit && !unpack_busy && req_valid) begin
            lat_wdata_q <= req_wdata;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            jedec_q        <= J_IDLE;
            jedec_id_q     <= 1'b0;
            prog_page_q    <= 11'd0;
            prog_started_q <= 1'b0;
            prog_timer_q   <= 10'd0;
            fsm_q          <= F_IDLE;
            lat_word_q     <= 15'd0;
            lat_burst4_q   <= 1'b0;
            beat_q         <= 2'd0;
            lat_be_q       <= 8'h00;
            ddr_rvalid_q   <= 1'b0;
            id_rvalid_q    <= 1'b0;
            ioctl_pend_q   <= 1'b0;
            ioctl_mirror_q <= 1'b0;
            ioctl_word_q   <= 15'd0;
            ioctl_be_q     <= 8'h00;
        end else begin
            ddr_rvalid_q <= (fsm_q == F_DDR_RD_DAT) && ddr_rsp.rvalid;
            id_rvalid_q  <= (fsm_q == F_ID_RD);

            // ioctl download to DDR3 (mirror lower 128 KB writes into upper 128 KB for 1-Mbit ROMs)
            if (ioctl_hit) begin
                ioctl_pend_q   <= 1'b1;
                ioctl_mirror_q <= ~bios_ioctl.addr[17];
                ioctl_word_q   <= bios_ioctl.addr[17:3];
                case (bios_ioctl.addr[2:1])
                    2'd0:    ioctl_be_q <= 8'b0000_0011;
                    2'd1:    ioctl_be_q <= 8'b0000_1100;
                    2'd2:    ioctl_be_q <= 8'b0011_0000;
                    default: ioctl_be_q <= 8'b1100_0000;
                endcase
            end else if (ioctl_pend_q && !rom_mem_valid && ddr_rsp.ready) begin
                if (ioctl_mirror_q) begin
                    ioctl_mirror_q   <= 1'b0;
                    ioctl_word_q[14] <= 1'b1;
                end else begin
                    ioctl_pend_q     <= 1'b0;
                end
            end

            // Page-program idle timeout
            if (jedec_q == J_PROG) begin
                if (prog_timer_q != 10'd0) begin
                    prog_timer_q <= prog_timer_q - 10'd1;
                end else begin
                    jedec_q        <= J_IDLE;
                    prog_started_q <= 1'b0;
                end
            end

            case (fsm_q)
                F_IDLE: begin
                    if (!ioctl_pend_q && !ioctl_hit && !unpack_busy && req_valid) begin
                        lat_word_q   <= req_addr[17:3];
                        lat_burst4_q <= req_burst4;
                        lat_be_q     <= req_be;
                        beat_q       <= 2'd0;

                        if (!req_we) begin
                            if (jedec_q == J_PROG) begin
                                jedec_q        <= J_IDLE;
                                prog_started_q <= 1'b0;
                            end
                            if (jedec_id_q) begin
                                fsm_q  <= F_ID_RD;
                                beat_q <= 2'd0;
                            end else begin
                                fsm_q <= F_DDR_RD_REQ;
                            end
                        end else if (flash_we_en) begin
                            case (jedec_q)
                                J_IDLE: begin
                                    if ((cmd_addr15 == 15'h5555) && (cmd_byte_q == 8'hAA)) begin
                                        jedec_q <= J_UNLOCK1;
                                    end else if (cmd_byte_q == 8'hF0) begin
                                        jedec_id_q <= 1'b0;
                                    end
                                end
                                J_UNLOCK1: begin
                                    if ((cmd_addr15 == 15'h2AAA) && (cmd_byte_q == 8'h55)) begin
                                        jedec_q <= J_UNLOCK2;
                                    end else begin
                                        jedec_q <= J_IDLE;
                                    end
                                end
                                J_UNLOCK2: begin
                                    if (cmd_addr15 == 15'h5555) begin
                                        case (cmd_byte_q)
                                            8'h90: begin
                                                jedec_id_q <= 1'b1;
                                                jedec_q    <= J_IDLE;
                                            end
                                            8'hF0: begin
                                                jedec_id_q <= 1'b0;
                                                jedec_q    <= J_IDLE;
                                            end
                                            8'hA0: begin
                                                jedec_q        <= J_PROG;
                                                prog_started_q <= 1'b0;
                                                prog_timer_q   <= 10'd511;
                                            end
                                            8'h80: begin
                                                jedec_q <= J_ERASE1;
                                            end
                                            default: jedec_q <= J_IDLE;
                                        endcase
                                    end else begin
                                        jedec_q <= J_IDLE;
                                    end
                                end
                                J_PROG: begin
                                    if (!prog_started_q || (req_addr[17:7] == prog_page_q)) begin
                                        prog_started_q <= 1'b1;
                                        prog_page_q    <= req_addr[17:7];
                                        prog_timer_q   <= 10'd511;
                                        fsm_q          <= F_DDR_WR;
                                    end else begin
                                        jedec_q        <= J_IDLE;
                                        prog_started_q <= 1'b0;
                                    end
                                end
                                J_ERASE1: begin
                                    if ((cmd_addr15 == 15'h5555) && (cmd_byte_q == 8'hAA)) begin
                                        jedec_q <= J_ERASE2;
                                    end else begin
                                        jedec_q <= J_IDLE;
                                    end
                                end
                                J_ERASE2: begin
                                    jedec_id_q <= 1'b0;
                                    jedec_q    <= J_IDLE;
                                end
                                default: jedec_q <= J_IDLE;
                            endcase
                        end
                    end
                end

                F_ID_RD: begin
                    if (!lat_burst4_q || (beat_q == 2'd3)) begin
                        fsm_q <= F_IDLE;
                    end else begin
                        beat_q <= beat_q + 2'd1;
                    end
                end

                F_DDR_RD_REQ: begin
                    if (!rom_mem_valid && !ioctl_pend_q && ddr_rsp.ready) begin
                        fsm_q <= F_DDR_RD_DAT;
                    end
                end

                F_DDR_RD_DAT: begin
                    if (ddr_rsp.rvalid) begin
                        if (!lat_burst4_q || (beat_q == 2'd3)) begin
                            fsm_q <= F_IDLE;
                        end else begin
                            beat_q <= beat_q + 2'd1;
                            if (lat_word_q[1:0] != 2'b00) begin
                                fsm_q <= F_DDR_RD_REQ;
                            end
                        end
                    end
                end

                F_DDR_WR: begin
                    if (!rom_mem_valid && !ioctl_pend_q && ddr_rsp.ready) begin
                        fsm_q <= F_IDLE;
                    end
                end

                default: fsm_q <= F_IDLE;
            endcase
        end
    end

endmodule
