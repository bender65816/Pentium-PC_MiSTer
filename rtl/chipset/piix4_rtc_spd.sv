// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// PIIX4 MC146818A 256-byte RTC/CMOS (0x70..0x73, IRQ8) + 128-byte JEDEC SDRAM
// SPD ROM sharing a single 512x8 reset-free M10K (1 M10K total).
// Reference: Intel PIIX4 Datasheet (290562-001) §7.4, MC146818A Datasheet,
//            and JEDEC SDRAM SPD Rev 1.2.

module piix4_rtc_spd (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        por_rst,
    input  logic        fdd0_present,
    input  logic [2:0]  cfg_ram_sz,   // 0=256MB, 1=128MB, 2=64MB, 3=32MB, 4=16MB
    input  logic [64:0] hps_rtc,
    input  logic        pit_tick,     // 1.193182 MHz tick for 1 Hz / periodic IRQ

    // Host byte I/O interface (0x70..0x73)
    input  logic        io_valid,
    input  logic        io_we,
    input  logic [15:0] io_addr,
    input  logic [7:0]  io_wdata,
    output logic        io_claim,
    output logic        io_ready,
    output logic [7:0]  io_rdata,

    // SMBus SPD read port (for piix4_acpi_smb)
    input  logic        spd_rd_req,
    input  logic [6:0]  spd_rd_addr,
    output logic        spd_rd_valid,
    output logic [7:0]  spd_rd_data,

    // Sideband outputs
    output logic        nmi_mask_70,
    output logic        rtc_irq
);

    // Shared 512x8 reset-free M10K: [0..255] = 256B CMOS NVRAM, [256..383] = 128B SPD ROM
    (* ramstyle = "M10K" *) logic [7:0] mem_512 [0:511];
    logic [8:0] mem_addr;
    logic       mem_we;
    logic [7:0] mem_wdata;
    logic [7:0] mem_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (mem_we) mem_512[mem_addr] <= mem_wdata;
        mem_rdata_q <= mem_512[mem_addr];
    end

    // Reset hardware sweep populates CMOS defaults on cold POR, preserves CMOS NVRAM
    // across warm/soft resets while syncing cfg_ram_sz / fdd0_present straps + 0x2E/2F,
    // and refreshes JEDEC SPD ROM [256..383] (+ csum 63).
    logic        por_swept_q;
    logic [2:0]  swept_ram_sz_q;
    logic        swept_fdd0_q;
    logic        sweep_act_q;
    logic        sweep_cold_q;
    logic        sweep_wr_ph_q;
    logic [8:0]  sweep_idx_q;
    logic [15:0] cmos_sum_q;
    logic [7:0]  spd_sum_q;

    logic [15:0] ext_mem_kb, ext_mem2_64k;
    logic [7:0]  spd_rows, spd_cols, spd_banks, spd_dens;

    always_comb begin
        case (cfg_ram_sz)
            3'd0: begin ext_mem_kb = 16'hFFFF; ext_mem2_64k = 16'h0F00; spd_rows = 8'd12; spd_cols = 8'd10; spd_banks = 8'd2; spd_dens = 8'h20; end
            3'd1: begin ext_mem_kb = 16'hFFFF; ext_mem2_64k = 16'h0700; spd_rows = 8'd12; spd_cols = 8'd9;  spd_banks = 8'd2; spd_dens = 8'h10; end
            3'd2: begin ext_mem_kb = 16'hFC00; ext_mem2_64k = 16'h0300; spd_rows = 8'd12; spd_cols = 8'd9;  spd_banks = 8'd1; spd_dens = 8'h08; end
            3'd3: begin ext_mem_kb = 16'h7C00; ext_mem2_64k = 16'h0100; spd_rows = 8'd11; spd_cols = 8'd9;  spd_banks = 8'd1; spd_dens = 8'h04; end
            3'd4: begin ext_mem_kb = 16'h3C00; ext_mem2_64k = 16'h0000; spd_rows = 8'd11; spd_cols = 8'd8;  spd_banks = 8'd1; spd_dens = 8'h02; end
            default: begin ext_mem_kb = 16'hFC00; ext_mem2_64k = 16'h0300; spd_rows = 8'd12; spd_cols = 8'd9; spd_banks = 8'd1; spd_dens = 8'h08; end
        endcase
    end

    // Reset-free 512x8 M10K ROM holding static CMOS & JEDEC SPD defaults (1 M10K)
    (* romstyle = "M10K" *) logic [7:0] def_rom [0:511];
    logic [7:0] def_rom_q;

    initial begin
        for (int i = 0; i < 512; i = i + 1) def_rom[i] = 8'h00;
        // Checksum-valid Award 4.51PG <TX97-X> & SeaBIOS CMOS Setup Defaults + binary RTC defaults:
        def_rom[9'h004] = 8'd12; def_rom[9'h006] = 8'd1;  def_rom[9'h007] = 8'd15;
        def_rom[9'h008] = 8'd6;  def_rom[9'h009] = 8'd97;
        def_rom[9'h00D] = 8'h80;
        def_rom[9'h010] = 8'h00; def_rom[9'h011] = 8'hC1; def_rom[9'h012] = 8'hF0;
        def_rom[9'h013] = 8'h02; def_rom[9'h014] = 8'h0C; def_rom[9'h015] = 8'h80;
        def_rom[9'h016] = 8'h02; def_rom[9'h019] = 8'h2F; def_rom[9'h01A] = 8'h2F;
        def_rom[9'h032] = 8'd19; def_rom[9'h033] = 8'h80; def_rom[9'h039] = 8'h55;
        def_rom[9'h03B] = 8'h03; def_rom[9'h03C] = 8'h90; def_rom[9'h03D] = 8'h9B;
        def_rom[9'h03E] = 8'h81; def_rom[9'h03F] = 8'h18;
        def_rom[9'h040] = 8'h88; def_rom[9'h041] = 8'h03; def_rom[9'h042] = 8'h0D;
        def_rom[9'h043] = 8'h10; def_rom[9'h048] = 8'h40; def_rom[9'h049] = 8'h02;
        def_rom[9'h04A] = 8'h28; def_rom[9'h04B] = 8'h01; def_rom[9'h04C] = 8'h20;
        def_rom[9'h04D] = 8'h02; def_rom[9'h050] = 8'h90; def_rom[9'h054] = 8'hFB;
        def_rom[9'h055] = 8'h07; def_rom[9'h056] = 8'h18; def_rom[9'h05A] = 8'h20;
        def_rom[9'h063] = 8'h34; def_rom[9'h067] = 8'h2F; def_rom[9'h070] = 8'h2F;
        def_rom[9'h079] = 8'hFF; def_rom[9'h07A] = 8'h03; def_rom[9'h07B] = 8'hE8;
        // JEDEC SDRAM SPD ROM [256..383]
        def_rom[9'h100] = 8'h80; def_rom[9'h101] = 8'h08; def_rom[9'h102] = 8'h04;
        def_rom[9'h106] = 8'h40; def_rom[9'h108] = 8'h01; def_rom[9'h109] = 8'hA0;
        def_rom[9'h10A] = 8'h60; def_rom[9'h10C] = 8'h80; def_rom[9'h10D] = 8'h08;
        def_rom[9'h111] = 8'h04; def_rom[9'h112] = 8'h06; def_rom[9'h11B] = 8'h14;
        def_rom[9'h11C] = 8'h14; def_rom[9'h11D] = 8'h14; def_rom[9'h11E] = 8'h2D;
        def_rom[9'h13E] = 8'h12; def_rom[9'h140] = 8'h7F;
    end

    always_ff @(posedge clk_cpu) begin
        def_rom_q <= def_rom[sweep_idx_q];
    end

    logic [7:0] cold_val;
    logic       sweep_do_wr;
    logic [7:0] sweep_wdata;
    always_comb begin
        case (sweep_idx_q)
            9'h010:         cold_val = fdd0_present ? 8'h40 : 8'h00;
            9'h014:         cold_val = fdd0_present ? 8'h0D : 8'h0C;
            9'h017, 9'h030: cold_val = ext_mem_kb[7:0];
            9'h018, 9'h031: cold_val = ext_mem_kb[15:8];
            9'h02E:         cold_val = cmos_sum_q[15:8];
            9'h02F:         cold_val = cmos_sum_q[7:0];
            9'h034:         cold_val = ext_mem2_64k[7:0];
            9'h035:         cold_val = ext_mem2_64k[15:8];
            9'h103, 9'h183: cold_val = spd_rows;
            9'h104, 9'h184: cold_val = spd_cols;
            9'h105, 9'h185: cold_val = spd_banks;
            9'h11F, 9'h19F: cold_val = spd_dens;
            9'h13F, 9'h1BF: cold_val = spd_sum_q;
            default:        cold_val = def_rom_q;
        endcase

        if (sweep_cold_q || sweep_idx_q[8] || (sweep_idx_q <= 9'h009) || (sweep_idx_q == 9'h032)) begin
            sweep_do_wr = 1'b1;
            sweep_wdata = cold_val;
        end else begin
            automatic logic strap_ram_chg = (cfg_ram_sz != swept_ram_sz_q);
            automatic logic strap_fdd_chg = (fdd0_present != swept_fdd0_q);
            if (strap_fdd_chg && (sweep_idx_q == 9'h010)) begin
                sweep_do_wr = 1'b1;
                sweep_wdata = {fdd0_present ? 4'h4 : 4'h0, mem_rdata_q[3:0]};
            end else if (strap_fdd_chg && (sweep_idx_q == 9'h014)) begin
                sweep_do_wr = 1'b1;
                sweep_wdata = {mem_rdata_q[7:1], fdd0_present};
            end else if (strap_ram_chg &&
                         ((sweep_idx_q == 9'h017) || (sweep_idx_q == 9'h018) ||
                          (sweep_idx_q == 9'h030) || (sweep_idx_q == 9'h031) ||
                          (sweep_idx_q == 9'h034) || (sweep_idx_q == 9'h035))) begin
                sweep_do_wr = 1'b1;
                sweep_wdata = cold_val;
            end else if ((strap_ram_chg || strap_fdd_chg) &&
                         ((sweep_idx_q == 9'h02E) || (sweep_idx_q == 9'h02F))) begin
                sweep_do_wr = 1'b1;
                sweep_wdata = cold_val;
            end else begin
                sweep_do_wr = 1'b0;
                sweep_wdata = mem_rdata_q;
            end
        end
    end

    // MC146818A RTC control/status FFs (time/alarm bytes 0x00..0x09, 0x32 live in mem_512)
    logic [6:0] idx_lo_q, idx_hi_q;
    logic       nmi_mask_q;
    logic [7:0] reg_sta_q, reg_stb_q;
    logic       flg_pf_q, flg_af_q, flg_uf_q;
    logic       hps_rtc_tog_q;
    logic       hps_seeded_q;
    logic       hps_seed_act_q;
    logic [2:0] hps_seed_step_q;
    logic       hps_cent20_q;

    logic [20:0] sec_div_q;
    logic [15:0] per_div_q;
    logic [2:0]  inc_step_q;
    logic [1:0]  inc_ph_q;
    logic        inc_act_q;
    logic        inc_carry_q;
    logic        alm_match_q;
    logic [7:0]  inc_old_q;

    assign nmi_mask_70 = nmi_mask_q;
    assign rtc_irq     = (flg_pf_q && reg_stb_q[6]) ||
                         (flg_af_q && reg_stb_q[5]) ||
                         (flg_uf_q && reg_stb_q[4]);

    // Single shared bcd2bin & bin2bcd instances
    logic [7:0] bcd_in_mux, bcd2bin_out;
    logic [7:0] bin2bcd_out;

    always_comb begin
        logic [7:0] hps_byte;
        case (hps_seed_step_q)
            3'd0:    hps_byte = hps_rtc[7:0];
            3'd1:    hps_byte = hps_rtc[15:8];
            3'd2:    hps_byte = hps_rtc[23:16];
            3'd3:    hps_byte = hps_rtc[31:24];
            3'd4:    hps_byte = hps_rtc[39:32];
            default: hps_byte = hps_rtc[47:40];
        endcase
        bcd_in_mux  = hps_seed_act_q ? hps_byte : io_wdata;
        bcd2bin_out = ({4'd0, bcd_in_mux[7:4]} << 3) + ({4'd0, bcd_in_mux[7:4]} << 1) + {4'd0, bcd_in_mux[3:0]};
    end

    always_comb begin
        logic [3:0] tens;
        logic [7:0] rem;
        tens = 4'd0;
        rem  = mem_rdata_q;
        if (rem >= 8'd80) begin tens = tens + 4'd8; rem = rem - 8'd80; end
        if (rem >= 8'd40) begin tens = tens + 4'd4; rem = rem - 8'd40; end
        if (rem >= 8'd20) begin tens = tens + 4'd2; rem = rem - 8'd20; end
        if (rem >= 8'd10) begin tens = tens + 4'd1; rem = rem - 8'd10; end
        bin2bcd_out = {tens, rem[3:0]};
    end

    logic [7:0] wr_val_conv;
    assign wr_val_conv = reg_stb_q[2] ? io_wdata : bcd2bin_out;

    // I/O decode (0x70..0x73)
    assign io_claim = (io_addr[15:2] == 14'h001C);

    logic       is_data_port;
    logic [7:0] cur_cmos_idx;
    logic       is_rtc_ff_reg, is_rtc_time_reg;
    assign is_data_port    = io_addr[0];
    assign cur_cmos_idx    = io_addr[1] ? {1'b1, idx_hi_q} : {1'b0, idx_lo_q};
    assign is_rtc_ff_reg   = (cur_cmos_idx >= 8'h0A) && (cur_cmos_idx <= 8'h0D);
    assign is_rtc_time_reg = (cur_cmos_idx <= 8'h09) || (cur_cmos_idx == 8'h32);

    logic cmos_rd_wait_q;
    logic spd_rd_d1_q;

    assign spd_rd_valid = spd_rd_d1_q;
    assign spd_rd_data  = mem_rdata_q;

    // Shared M10K address/data mux for hps_seed & 1-Hz inc FSM
    logic [7:0] hps_seed_addr, hps_seed_wdata;
    always_comb begin
        case (hps_seed_step_q)
            3'd0: begin hps_seed_addr = 8'h00; hps_seed_wdata = bcd2bin_out; end
            3'd1: begin hps_seed_addr = 8'h02; hps_seed_wdata = bcd2bin_out; end
            3'd2: begin hps_seed_addr = 8'h04; hps_seed_wdata = bcd2bin_out; end
            3'd3: begin hps_seed_addr = 8'h07; hps_seed_wdata = (hps_rtc[31:24] == 8'h00) ? 8'd1 : bcd2bin_out; end
            3'd4: begin hps_seed_addr = 8'h08; hps_seed_wdata = (hps_rtc[39:32] == 8'h00) ? 8'd1 : bcd2bin_out; end
            3'd5: begin hps_seed_addr = 8'h09; hps_seed_wdata = bcd2bin_out; end
            3'd6: begin hps_seed_addr = 8'h06; hps_seed_wdata = {5'd0, hps_rtc[50:48]} + 8'd1; end
            default: begin hps_seed_addr = 8'h32; hps_seed_wdata = hps_cent20_q ? 8'd20 : 8'd19; end
        endcase
    end

    logic [7:0] inc_addr, inc_lim, inc_next;
    logic       inc_wrap;
    always_comb begin
        case (inc_step_q)
            3'd0:    begin inc_addr = 8'h00; inc_lim = 8'd59; end
            3'd1:    begin inc_addr = 8'h02; inc_lim = 8'd59; end
            3'd2:    begin inc_addr = 8'h04; inc_lim = 8'd23; end
            3'd3:    begin inc_addr = 8'h06; inc_lim = 8'd7;  end
            3'd4:    begin inc_addr = 8'h07; inc_lim = 8'd31; end
            3'd5:    begin inc_addr = 8'h08; inc_lim = 8'd12; end
            3'd6:    begin inc_addr = 8'h09; inc_lim = 8'd99; end
            default: begin inc_addr = 8'h32; inc_lim = 8'd99; end
        endcase
        inc_wrap = (mem_rdata_q >= inc_lim);
        inc_next = inc_wrap ? ((inc_step_q >= 3'd3 && inc_step_q <= 3'd5) ? 8'd1 : 8'd0) : (mem_rdata_q + 8'd1);
    end

    wire bg_mem_busy = sweep_act_q || hps_seed_act_q || inc_act_q;
    wire host_mem_op = !bg_mem_busy && io_valid && io_claim && is_data_port && !is_rtc_ff_reg;
    wire spd_mem_op  = !sweep_act_q && spd_rd_req && !host_mem_op;

    always_comb begin
        mem_addr  = 9'd0;
        mem_we    = 1'b0;
        mem_wdata = 8'h00;
        io_ready  = 1'b1;

        if (sweep_act_q) begin
            mem_addr  = sweep_idx_q;
            mem_we    = sweep_wr_ph_q && sweep_do_wr;
            mem_wdata = sweep_wdata;
            io_ready  = 1'b0;
        end else if (spd_mem_op) begin
            mem_addr  = {2'b10, spd_rd_addr};
            mem_we    = 1'b0;
            if (io_valid && io_claim && is_data_port && !is_rtc_ff_reg) io_ready = 1'b0;
        end else if (hps_seed_act_q) begin
            mem_addr  = {1'b0, hps_seed_addr};
            mem_we    = 1'b1;
            mem_wdata = hps_seed_wdata;
            io_ready  = 1'b0;
        end else if (inc_act_q) begin
            mem_addr  = (inc_ph_q == 2'd2) ? {1'b0, inc_addr[7:1], 1'b1} : {1'b0, inc_addr};
            mem_we    = (inc_ph_q == 2'd1) && inc_carry_q;
            mem_wdata = inc_next;
            io_ready  = 1'b0;
        end else if (host_mem_op) begin
            mem_addr  = {1'b0, cur_cmos_idx};
            mem_we    = io_we;
            mem_wdata = is_rtc_time_reg ? wr_val_conv : io_wdata;
            io_ready  = io_we ? 1'b1 : cmos_rd_wait_q;
        end
    end

    logic       is_data_port_q, is_rtc_ff_reg_q, is_rtc_time_q;
    logic [7:0] rtc_ff_rdata_comb, rtc_ff_rdata_q;
    logic       rtc_uip;

    // MC146818A Update-In-Progress (UIP): asserts ~2.228 ms prior to 1-Hz rollover.
    assign rtc_uip = !reg_stb_q[7] && (reg_sta_q[6:4] == 3'b010) && (sec_div_q >= 21'd1190523);

    always_comb begin
        case (cur_cmos_idx[1:0])
            2'd2:    rtc_ff_rdata_comb = {rtc_uip, reg_sta_q[6:0]};                     // 0x0A
            2'd3:    rtc_ff_rdata_comb = reg_stb_q;                                      // 0x0B
            2'd0:    rtc_ff_rdata_comb = {rtc_irq, flg_pf_q, flg_af_q, flg_uf_q, 4'h0}; // 0x0C
            default: rtc_ff_rdata_comb = 8'h80;                                          // 0x0D
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            is_data_port_q  <= 1'b0;
            is_rtc_ff_reg_q <= 1'b0;
            is_rtc_time_q   <= 1'b0;
            rtc_ff_rdata_q  <= 8'hFF;
        end else if (!io_valid) begin
            is_data_port_q  <= is_data_port;
            is_rtc_ff_reg_q <= is_rtc_ff_reg;
            is_rtc_time_q   <= is_rtc_time_reg;
            rtc_ff_rdata_q  <= rtc_ff_rdata_comb;
        end
    end

    assign io_rdata = !is_data_port_q  ? 8'hFF :
                      is_rtc_ff_reg_q  ? rtc_ff_rdata_q :
                      (is_rtc_time_q && !reg_stb_q[2]) ? bin2bcd_out : mem_rdata_q;

    // Power-of-2 bit-tap periodic interrupt from Status A RS[3:0] (~1024 Hz at RS=6)
    logic per_tap, per_tap_prev_q, per_pulse;
    always_comb begin
        case (reg_sta_q[3:0])
            4'h0: per_tap = 1'b0;
            4'h1, 4'h2, 4'h3: per_tap = per_div_q[6];
            4'h4: per_tap = per_div_q[7];
            4'h5: per_tap = per_div_q[8];
            4'h6: per_tap = per_div_q[9];
            4'h7: per_tap = per_div_q[10];
            4'h8: per_tap = per_div_q[11];
            4'h9: per_tap = per_div_q[12];
            4'hA: per_tap = per_div_q[13];
            default: per_tap = per_div_q[14];
        endcase
    end
    assign per_pulse = per_tap && !per_tap_prev_q;

    always_ff @(posedge clk_cpu) begin
        if (por_rst) begin
            por_swept_q    <= 1'b0;
            swept_ram_sz_q <= 3'd0;
            swept_fdd0_q   <= 1'b0;
        end
        if (rst) begin
            sweep_act_q     <= 1'b1;
            sweep_cold_q    <= por_rst || !por_swept_q;
            sweep_wr_ph_q   <= 1'b0;
            sweep_idx_q     <= 9'd0;
            cmos_sum_q      <= 16'd0;
            spd_sum_q       <= 8'd0;

            idx_lo_q        <= 7'd0;
            idx_hi_q        <= 7'd0;
            nmi_mask_q      <= 1'b1;

            reg_sta_q       <= 8'h26;
            reg_stb_q       <= 8'h02;
            flg_pf_q        <= 1'b0;
            flg_af_q        <= 1'b0;
            flg_uf_q        <= 1'b0;

            hps_rtc_tog_q   <= hps_rtc[64];
            hps_seeded_q    <= 1'b0;
            hps_seed_act_q  <= 1'b0;
            hps_seed_step_q <= 3'd0;
            hps_cent20_q    <= 1'b0;
            sec_div_q       <= 21'd0;
            per_div_q       <= 16'd0;
            per_tap_prev_q  <= 1'b0;
            inc_step_q      <= 3'd0;
            inc_ph_q        <= 2'd0;
            inc_act_q       <= 1'b0;
            inc_carry_q     <= 1'b0;
            alm_match_q     <= 1'b0;
            inc_old_q       <= 8'd0;
            cmos_rd_wait_q  <= 1'b0;
            spd_rd_d1_q     <= 1'b0;
        end else begin
            if (sweep_act_q) begin
                if (!sweep_wr_ph_q) begin
                    sweep_wr_ph_q <= 1'b1;
                end else begin
                    if (!sweep_idx_q[8] && (sweep_idx_q[7:0] >= 8'h10) && (sweep_idx_q[7:0] <= 8'h2D)) begin
                        cmos_sum_q <= cmos_sum_q + {8'd0, sweep_wdata};
                    end
                    if (sweep_idx_q[8] && (sweep_idx_q[6:0] <= 7'd62)) begin
                        spd_sum_q <= spd_sum_q + sweep_wdata;
                    end
                    if (sweep_idx_q == 9'd383) begin
                        sweep_act_q    <= 1'b0;
                        por_swept_q    <= 1'b1;
                        swept_ram_sz_q <= cfg_ram_sz;
                        swept_fdd0_q   <= fdd0_present;
                    end else begin
                        sweep_idx_q   <= sweep_idx_q + 9'd1;
                        sweep_wr_ph_q <= 1'b0;
                    end
                end
            end

            spd_rd_d1_q <= spd_mem_op;
            if (host_mem_op && !io_we) begin
                cmos_rd_wait_q <= ~cmos_rd_wait_q;
            end else begin
                cmos_rd_wait_q <= 1'b0;
            end

            // Sequential 8-cycle hps_rtc seeding directly into mem_512
            if (!sweep_act_q && !spd_mem_op) begin
                if (hps_seed_act_q) begin
                    if (hps_seed_step_q == 3'd5) hps_cent20_q <= (bcd2bin_out < 8'd90);
                    if (hps_seed_step_q == 3'd7) hps_seed_act_q <= 1'b0;
                    else                         hps_seed_step_q <= hps_seed_step_q + 3'd1;
                end else if (!inc_act_q && ((hps_rtc[64] != hps_rtc_tog_q) || (!hps_seeded_q && (hps_rtc[47:0] != 48'd0)))) begin
                    hps_rtc_tog_q   <= hps_rtc[64];
                    hps_seeded_q    <= 1'b1;
                    hps_seed_act_q  <= 1'b1;
                    hps_seed_step_q <= 3'd0;
                end
            end

            // Sequential 1-Hz carry chain & alarm check directly in mem_512
            if (!sweep_act_q && !spd_mem_op && !hps_seed_act_q && inc_act_q) begin
                case (inc_ph_q)
                    2'd0: inc_ph_q <= 2'd1;
                    2'd1: begin
                        if (inc_step_q <= 3'd2) begin
                            inc_old_q   <= mem_rdata_q;
                            inc_carry_q <= inc_carry_q && inc_wrap;
                            inc_ph_q    <= 2'd2;
                        end else begin
                            inc_ph_q <= 2'd0;
                            if (inc_step_q == 3'd3) begin
                                inc_step_q <= 3'd4;
                            end else if (inc_wrap && (inc_step_q < 3'd7)) begin
                                inc_step_q <= inc_step_q + 3'd1;
                            end else begin
                                inc_act_q <= 1'b0;
                            end
                        end
                    end
                    2'd2: inc_ph_q <= 2'd3;
                    default: begin
                        logic eq_now;
                        eq_now   = alm_match_q && (inc_old_q == mem_rdata_q);
                        inc_ph_q <= 2'd0;
                        alm_match_q <= eq_now;
                        if (inc_step_q == 3'd2) begin
                            if (eq_now) flg_af_q <= 1'b1;
                            if (inc_carry_q) inc_step_q <= 3'd3;
                            else             inc_act_q  <= 1'b0;
                        end else begin
                            inc_step_q <= inc_step_q + 3'd1;
                        end
                    end
                endcase
            end

            // 1 Hz & periodic ticks
            if (pit_tick) begin
                per_div_q      <= per_div_q + 16'd1;
                per_tap_prev_q <= per_tap;
                if (per_pulse) flg_pf_q <= 1'b1;

                if (sec_div_q == 21'd1193181) begin
                    sec_div_q <= 21'd0;
                    if (!reg_stb_q[7]) begin
                        flg_uf_q    <= 1'b1;
                        inc_act_q   <= 1'b1;
                        inc_step_q  <= 3'd0;
                        inc_ph_q    <= 2'd0;
                        inc_carry_q <= 1'b1;
                        alm_match_q <= 1'b1;
                    end
                end else begin
                    sec_div_q <= sec_div_q + 21'd1;
                end
            end

            // Host I/O register updates
            if (!bg_mem_busy && io_valid && io_claim) begin
                if (io_we) begin
                    if (io_addr == 16'h0070) begin
                        idx_lo_q   <= io_wdata[6:0];
                        nmi_mask_q <= io_wdata[7];
                    end else if (io_addr == 16'h0072) begin
                        idx_hi_q   <= io_wdata[6:0];
                    end else if (is_data_port && is_rtc_ff_reg) begin
                        if (cur_cmos_idx == 8'h0A)      reg_sta_q <= {1'b0, io_wdata[6:0]};
                        else if (cur_cmos_idx == 8'h0B) reg_stb_q <= io_wdata;
                    end
                end else if (is_data_port && (cur_cmos_idx == 8'h0C)) begin
                    flg_pf_q <= 1'b0;
                    flg_af_q <= 1'b0;
                    flg_uf_q <= 1'b0;
                end
            end
        end
    end

endmodule
