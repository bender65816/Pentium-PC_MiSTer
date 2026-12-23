// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 256 KB JEDEC 29EE020 BIOS Flash controller with 16 KB reset-free M10K
// top-boot/ESCD cache and HPS ioctl download bridge.
// Reference: Intel 82439TX (290559-001), PIIX4 (290562-001), SST 29EE020 Datasheet.

module chipset_bios_flash
    import isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        rst,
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

    // 16 KB top-boot / ESCD cache (Flash offset 0x3C000..0x3FFFF) = 8 x 2048x8 M10K (16 M10Ks)
    (* ramstyle = "M10K" *) logic [7:0] cache_b0 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b1 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b2 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b3 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b4 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b5 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b6 [0:2047];
    (* ramstyle = "M10K" *) logic [7:0] cache_b7 [0:2047];

    logic [10:0] cache_addr;
    logic [7:0]  cache_we;
    logic [63:0] cache_wdata;
    logic [63:0] cache_rdata_q;

    // Reset-free synchronous M10K access (avoids Info 276007 and Warning 276020)
    always_ff @(posedge clk_cpu) begin
        if (cache_we[0]) begin cache_b0[cache_addr] <= cache_wdata[7:0];   cache_rdata_q[7:0]   <= cache_wdata[7:0];   end else cache_rdata_q[7:0]   <= cache_b0[cache_addr];
        if (cache_we[1]) begin cache_b1[cache_addr] <= cache_wdata[15:8];  cache_rdata_q[15:8]  <= cache_wdata[15:8];  end else cache_rdata_q[15:8]  <= cache_b1[cache_addr];
        if (cache_we[2]) begin cache_b2[cache_addr] <= cache_wdata[23:16]; cache_rdata_q[23:16] <= cache_wdata[23:16]; end else cache_rdata_q[23:16] <= cache_b2[cache_addr];
        if (cache_we[3]) begin cache_b3[cache_addr] <= cache_wdata[31:24]; cache_rdata_q[31:24] <= cache_wdata[31:24]; end else cache_rdata_q[31:24] <= cache_b3[cache_addr];
        if (cache_we[4]) begin cache_b4[cache_addr] <= cache_wdata[39:32]; cache_rdata_q[39:32] <= cache_wdata[39:32]; end else cache_rdata_q[39:32] <= cache_b4[cache_addr];
        if (cache_we[5]) begin cache_b5[cache_addr] <= cache_wdata[47:40]; cache_rdata_q[47:40] <= cache_wdata[47:40]; end else cache_rdata_q[47:40] <= cache_b5[cache_addr];
        if (cache_we[6]) begin cache_b6[cache_addr] <= cache_wdata[55:48]; cache_rdata_q[55:48] <= cache_wdata[55:48]; end else cache_rdata_q[55:48] <= cache_b6[cache_addr];
        if (cache_we[7]) begin cache_b7[cache_addr] <= cache_wdata[63:56]; cache_rdata_q[63:56] <= cache_wdata[63:56]; end else cache_rdata_q[63:56] <= cache_b7[cache_addr];
    end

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
        F_CACHE_RD   = 3'd1,
        F_ID_RD      = 3'd2,
        F_DDR_RD_REQ = 3'd3,
        F_DDR_RD_DAT = 3'd4,
        F_DDR_WR     = 3'd5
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
    logic         cache_rvalid_q;
    logic         ddr_rvalid_q;
    logic         id_rvalid_q;
    logic [63:0]  ddr_rdata_q;

    // ioctl BIOS download latch (16-bit word -> 64-bit DDR3 + 16 KB M10K cache)
    logic         ioctl_pend_q;
    logic [14:0]  ioctl_word_q;
    logic [63:0]  ioctl_wdata_q;
    logic [7:0]   ioctl_be_q;

    logic ioctl_hit;
    assign ioctl_hit = bios_ioctl.download && (bios_ioctl.index == 8'h00) && bios_ioctl.wr && !ioctl_pend_q;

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

    logic req_in_top16k;
    assign req_in_top16k = (req_addr[17:14] == 4'hF);

    logic prog_wr_accept;
    assign prog_wr_accept = flash_we_en && (jedec_q == J_PROG) &&
                            (!prog_started_q || (req_addr[17:7] == prog_page_q));

    // Cache port mux
    always_comb begin
        cache_addr  = 11'd0;
        cache_we    = 8'h00;
        cache_wdata = 64'd0;

        if (ioctl_hit && (bios_ioctl.addr[17:14] == 4'hF)) begin
            cache_addr = bios_ioctl.addr[13:3];
            case (bios_ioctl.addr[2:1])
                2'd0: begin cache_we = 8'b0000_0011; cache_wdata = {48'd0, bios_ioctl.dout}; end
                2'd1: begin cache_we = 8'b0000_1100; cache_wdata = {32'd0, bios_ioctl.dout, 16'd0}; end
                2'd2: begin cache_we = 8'b0011_0000; cache_wdata = {16'd0, bios_ioctl.dout, 32'd0}; end
                default: begin cache_we = 8'b1100_0000; cache_wdata = {bios_ioctl.dout, 48'd0}; end
            endcase
        end else if ((fsm_q == F_IDLE) && !ioctl_pend_q && req_valid && req_we && prog_wr_accept && req_in_top16k) begin
            cache_addr  = req_addr[13:3];
            cache_we    = req_be;
            cache_wdata = req_wdata;
        end else if ((fsm_q == F_IDLE) && !ioctl_pend_q && req_valid && !req_we && !jedec_id_q && req_in_top16k) begin
            cache_addr  = req_addr[13:3];
        end else if (fsm_q == F_CACHE_RD) begin
            cache_addr  = {lat_word_q[10:2], lat_word_q[1:0] ^ beat_q};
        end
    end

    // DDR3 request output
    always_comb begin
        ddr_req = DDR3_REQ_IDLE;
        if (ioctl_pend_q) begin
            ddr_req.valid    = 1'b1;
            ddr_req.we       = 1'b1;
            ddr_req.addr     = DDR3_BIOS_BASE + {14'd0, ioctl_word_q};
            ddr_req.wdata    = ioctl_wdata_q;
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
            ddr_req.wdata    = lat_wdata_q;
            ddr_req.be       = lat_be_q;
            ddr_req.burstcnt = 8'd1;
        end
    end

    assign bios_wait = ioctl_pend_q;

    // Host response output
    always_comb begin
        rsp_ready  = 1'b0;
        rsp_rvalid = 1'b0;
        rsp_rdata  = 64'd0;

        if ((fsm_q == F_IDLE) && !cache_rvalid_q && !ddr_rvalid_q && !id_rvalid_q && !ioctl_pend_q && !ioctl_hit) begin
            rsp_ready = 1'b1;
        end

        if (cache_rvalid_q) begin
            rsp_rvalid = 1'b1;
            rsp_rdata  = cache_rdata_q;
        end else if (ddr_rvalid_q) begin
            rsp_rvalid = 1'b1;
            rsp_rdata  = ddr_rdata_q;
        end else if (id_rvalid_q) begin
            rsp_rvalid = 1'b1;
            // SST 29EE020 Software ID: 0xBF (Mfr) at even byte, 0x10 (Dev) at odd byte
            rsp_rdata  = {4{8'h10, 8'hBF}};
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
            lat_wdata_q    <= 64'd0;
            lat_be_q       <= 8'h00;
            cache_rvalid_q <= 1'b0;
            ddr_rvalid_q   <= 1'b0;
            id_rvalid_q    <= 1'b0;
            ddr_rdata_q    <= 64'd0;
            ioctl_pend_q   <= 1'b0;
            ioctl_word_q   <= 15'd0;
            ioctl_wdata_q  <= 64'd0;
            ioctl_be_q     <= 8'h00;
        end else begin
            cache_rvalid_q <= 1'b0;
            ddr_rvalid_q   <= (fsm_q == F_DDR_RD_DAT) && ddr_rsp.rvalid;
            id_rvalid_q    <= (fsm_q == F_ID_RD);
            if ((fsm_q == F_DDR_RD_DAT) && ddr_rsp.rvalid) ddr_rdata_q <= ddr_rsp.rdata;

            // ioctl download to DDR3
            if (ioctl_hit) begin
                ioctl_pend_q   <= 1'b1;
                ioctl_word_q   <= bios_ioctl.addr[17:3];
                case (bios_ioctl.addr[2:1])
                    2'd0: begin ioctl_be_q <= 8'b0000_0011; ioctl_wdata_q <= {48'd0, bios_ioctl.dout}; end
                    2'd1: begin ioctl_be_q <= 8'b0000_1100; ioctl_wdata_q <= {32'd0, bios_ioctl.dout, 16'd0}; end
                    2'd2: begin ioctl_be_q <= 8'b0011_0000; ioctl_wdata_q <= {16'd0, bios_ioctl.dout, 32'd0}; end
                    default: begin ioctl_be_q <= 8'b1100_0000; ioctl_wdata_q <= {bios_ioctl.dout, 48'd0}; end
                endcase
            end else if (ioctl_pend_q && ddr_rsp.ready) begin
                ioctl_pend_q <= 1'b0;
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
                    if (!ioctl_pend_q && !ioctl_hit && req_valid) begin
                        lat_word_q   <= req_addr[17:3];
                        lat_burst4_q <= req_burst4;
                        lat_wdata_q  <= req_wdata;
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
                            end else if (req_in_top16k) begin
                                cache_rvalid_q <= 1'b1;
                                if (req_burst4) begin
                                    fsm_q  <= F_CACHE_RD;
                                    beat_q <= 2'd1;
                                end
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

                F_CACHE_RD: begin
                    cache_rvalid_q <= 1'b1;
                    if (beat_q == 2'd3) begin
                        fsm_q <= F_IDLE;
                    end else begin
                        beat_q <= beat_q + 2'd1;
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
                    if (!ioctl_pend_q && ddr_rsp.ready) begin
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
                    if (!ioctl_pend_q && ddr_rsp.ready) begin
                        fsm_q <= F_IDLE;
                    end
                end

                default: fsm_q <= F_IDLE;
            endcase
        end
    end

endmodule
