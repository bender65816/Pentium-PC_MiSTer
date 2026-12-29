// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// IBM 8042 PS/2 Keyboard & Microsoft IntelliMouse (ImPS/2 / ImExPS/2) Controller (LDN 5).
// Uses 2 reset-free M10K FIFOs (KBD + AUX) and 1 M10K Set-2->Set-1 translation ROM.
// Reference: IBM PS/2 Technical Reference, Winbond W83977TF Datasheet,
//            and Microsoft IntelliMouse PS/2 Extensions Specification.

module kbc_8042 #(
    parameter bit USE_MLAB    = 1'b0,
    parameter int OBF_GAP_PCI = 24000
) (
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic        io_sel_data,   // 0x60 (default)
    input  logic        io_sel_cmd,    // 0x64 (default)
    input  logic        io_rd,
    input  logic        io_wr,
    input  logic [7:0]  io_wdata,
    output logic [7:0]  io_rdata,
    output logic        irq1_o,
    output logic        irq12_o,
    input  logic        a20_state_i,
    output logic        kbc_a20_gate,
    output logic        kbc_a20_we,
    output logic        kbc_rc_pulse,
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse,
    input  logic [15:0] ps2_mouse_ext
);

    logic [7:0] ccb_q;
    logic [7:0] out_port_q;
    logic       status_a2_q;
    logic       obf_q;
    logic       auxb_q;
    logic [7:0] out_data_q;
    logic [14:0] obf_hold_q;
    logic       kbc_a20_we_q;
    logic       kbc_rc_pulse_q;

    typedef enum logic [2:0] {
        PEND_NONE     = 3'd0,
        PEND_WR_CCB   = 3'd1,
        PEND_WR_RAM   = 3'd2,
        PEND_WR_OUTP  = 3'd3,
        PEND_WR_KBD_O = 3'd4,
        PEND_WR_AUX_O = 3'd5,
        PEND_WR_AUX_D = 3'd6
    } host_pend_e;

    (* syn_encoding = "user" *) host_pend_e host_pend_q;

    // Keyboard device state.
    logic       kbd_scan_en_q;
    logic [7:0] kbd_scset_q;
    logic [7:0] kbd_last_byte_q;
    logic [1:0] kbd_arg_q;

    // PS/2 Mouse & IntelliMouse state.
    logic [1:0] mouse_id_q;      // 0=0x00, 1=0x03, 2=0x04
    logic [7:0] mouse_rate_q;
    logic [1:0] mouse_knock_q;   // 0=idle, 1=200, 2=200->100, 3=200->200
    logic [1:0] mouse_res_q;
    logic       mouse_scale21_q;
    logic       mouse_stream_q;
    logic       mouse_report_en_q;
    logic [1:0] mouse_arg_q;
    logic [7:0] mouse_last_byte_q;
    logic [2:0] mouse_btns_q;

    // 1-cycle pipelined ps2_key aligned with M10K Set-2->Set-1 ROM; 2-FF CDC on toggle bits.
    logic [9:0]  ps2_key_d1_q;
    logic [1:0]  ps2_key_sync_q;
    logic        ps2_key_tog_q;
    logic [1:0]  ps2_mouse_sync_q;
    logic        ps2_mouse_tog_q;

    // Multi-byte staging shift buffers draining 1 byte/clk into M10K FIFOs.
    logic [7:0] kbd_stg_q [0:2];
    logic [1:0] kbd_stg_cnt_q;
    logic [7:0] aux_stg_q [0:4];
    logic [2:0] aux_stg_cnt_q;

    wire raw_cmd_wr  = pci_ce && io_sel_cmd  && io_wr;
    wire raw_data_wr = pci_ce && io_sel_data && io_wr;
    wire data_rd_ev  = pci_ce && io_sel_data && io_rd;
    logic       cmd_wr_ev, data_wr_ev;
    logic [7:0] wr_byte_q;

    // 16-byte M10K KBD and AUX FIFOs.
    logic [7:0] kbd_head, aux_head;
    logic [4:0] kbd_cnt_unused, aux_cnt_unused;
    logic       kbd_empty, kbd_full;
    logic       aux_empty, aux_full;

    wire kbd_push_ev = (kbd_stg_cnt_q != 2'd0) && !kbd_full;
    wire aux_push_ev = (aux_stg_cnt_q != 3'd0) && !aux_full;
    wire obf_pop_kbd = !obf_q && !data_rd_ev && (obf_hold_q == 15'd0) && !kbd_empty;
    wire obf_pop_aux = !obf_q && !data_rd_ev && (obf_hold_q == 15'd0) &&  kbd_empty &&
                       (kbd_stg_cnt_q == 2'd0) && !ccb_q[5] && !aux_empty;
    logic aux_fifo_clr;

    sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_kbd_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (kbd_push_ev),
        .wdata       (kbd_stg_q[0]),
        .pop         (obf_pop_kbd),
        .rdata       (kbd_head),
        .cnt         (kbd_cnt_unused),
        .empty       (kbd_empty),
        .full        (kbd_full)
    );

    sio_fifo_m10k #(.WIDTH(8), .USE_MLAB(USE_MLAB)) u_aux_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (aux_fifo_clr),
        .single_mode (1'b0),
        .push        (aux_push_ev),
        .wdata       (aux_stg_q[0]),
        .pop         (obf_pop_aux),
        .rdata       (aux_head),
        .cnt         (aux_cnt_unused),
        .empty       (aux_empty),
        .full        (aux_full)
    );

    // Shared 512x20 True-Dual-Port M10K ROM (1 M10K total):
    //   [0..255]:   IBM PS/2 Set-2 -> XT Set-1 translation table (bits [7:0])
    //   [256..511]: Pre-decoded 8042 cmd / AUX cmd / KBD cmd / IntelliMouse knock descriptor
    (* romstyle = "M10K" *) logic [19:0] kbc_rom [0:511];
    logic [19:0] key_rom_q, cmd_dec_q;

    localparam logic [3:0]
        CA_NONE   = 4'd0,  CA_W_CCB  = 4'd1,  CA_AUX_D  = 4'd2,  CA_AUX_E  = 4'd3,
        CA_SELF   = 4'd4,  CA_KBD_D  = 4'd5,  CA_KBD_E  = 4'd6,  CA_W_OUTP = 4'd7,
        CA_W_KBDO = 4'd8,  CA_W_AUXO = 4'd9,  CA_W_AUXD = 4'd10, CA_A20_0  = 4'd11,
        CA_A20_1  = 4'd12, CA_W_RAM  = 4'd13, CA_PULSE  = 4'd14;
    localparam logic [3:0]
        AA_NONE   = 4'd0,  AA_SC0    = 4'd1,  AA_SC1    = 4'd2,  AA_ARG2   = 4'd3,
        AA_STAT   = 4'd4,  AA_STR1   = 4'd5,  AA_PKT    = 4'd6,  AA_STR0   = 4'd7,
        AA_ID     = 4'd8,  AA_ARG1   = 4'd9,  AA_REP1   = 4'd10, AA_REP0   = 4'd11,
        AA_DEF    = 4'd12, AA_RESND  = 4'd13, AA_RST    = 4'd14;
    localparam logic [3:0]
        KA_NONE   = 4'd0,  KA_ARG1   = 4'd1,  KA_ECHO   = 4'd2,  KA_ARG2   = 4'd3,
        KA_ID     = 4'd4,  KA_SCN1   = 4'd5,  KA_SCN0   = 4'd6,  KA_DEF    = 4'd7,
        KA_RESND  = 4'd8,  KA_RST    = 4'd9;

    initial begin
        for (int i = 0; i < 256; i = i + 1) kbc_rom[i] = {12'd0, i[7:0]};
        kbc_rom[9'h001] = 20'h00043; kbc_rom[9'h003] = 20'h0003F; kbc_rom[9'h004] = 20'h0003D;
        kbc_rom[9'h005] = 20'h0003B; kbc_rom[9'h006] = 20'h0003C; kbc_rom[9'h007] = 20'h00058;
        kbc_rom[9'h009] = 20'h00044; kbc_rom[9'h00A] = 20'h00042; kbc_rom[9'h00B] = 20'h00040;
        kbc_rom[9'h00C] = 20'h0003E; kbc_rom[9'h00D] = 20'h0000F; kbc_rom[9'h00E] = 20'h00029;
        kbc_rom[9'h011] = 20'h00038; kbc_rom[9'h012] = 20'h0002A; kbc_rom[9'h014] = 20'h0001D;
        kbc_rom[9'h015] = 20'h00010; kbc_rom[9'h016] = 20'h00002; kbc_rom[9'h01A] = 20'h0002C;
        kbc_rom[9'h01B] = 20'h0001F; kbc_rom[9'h01C] = 20'h0001E; kbc_rom[9'h01D] = 20'h00011;
        kbc_rom[9'h01E] = 20'h00003; kbc_rom[9'h01F] = 20'h0005B; kbc_rom[9'h021] = 20'h0002E;
        kbc_rom[9'h022] = 20'h0002D; kbc_rom[9'h023] = 20'h00020; kbc_rom[9'h024] = 20'h00012;
        kbc_rom[9'h025] = 20'h00005; kbc_rom[9'h026] = 20'h00004; kbc_rom[9'h027] = 20'h0005C;
        kbc_rom[9'h029] = 20'h00039; kbc_rom[9'h02A] = 20'h0002F; kbc_rom[9'h02B] = 20'h00021;
        kbc_rom[9'h02C] = 20'h00014; kbc_rom[9'h02D] = 20'h00013; kbc_rom[9'h02E] = 20'h00006;
        kbc_rom[9'h02F] = 20'h0005D; kbc_rom[9'h031] = 20'h00031; kbc_rom[9'h032] = 20'h00030;
        kbc_rom[9'h033] = 20'h00023; kbc_rom[9'h034] = 20'h00022; kbc_rom[9'h035] = 20'h00015;
        kbc_rom[9'h036] = 20'h00007; kbc_rom[9'h03A] = 20'h00032; kbc_rom[9'h03B] = 20'h00024;
        kbc_rom[9'h03C] = 20'h00016; kbc_rom[9'h03D] = 20'h00008; kbc_rom[9'h03E] = 20'h00009;
        kbc_rom[9'h041] = 20'h00033; kbc_rom[9'h042] = 20'h00025; kbc_rom[9'h043] = 20'h00017;
        kbc_rom[9'h044] = 20'h00018; kbc_rom[9'h045] = 20'h0000B; kbc_rom[9'h046] = 20'h0000A;
        kbc_rom[9'h049] = 20'h00034; kbc_rom[9'h04A] = 20'h00035; kbc_rom[9'h04B] = 20'h00026;
        kbc_rom[9'h04C] = 20'h00027; kbc_rom[9'h04D] = 20'h00019; kbc_rom[9'h04E] = 20'h0000C;
        kbc_rom[9'h052] = 20'h00028; kbc_rom[9'h054] = 20'h0001A; kbc_rom[9'h055] = 20'h0000D;
        kbc_rom[9'h058] = 20'h0003A; kbc_rom[9'h059] = 20'h00036; kbc_rom[9'h05A] = 20'h0001C;
        kbc_rom[9'h05B] = 20'h0001B; kbc_rom[9'h05D] = 20'h0002B; kbc_rom[9'h061] = 20'h00056;
        kbc_rom[9'h066] = 20'h0000E; kbc_rom[9'h069] = 20'h0004F; kbc_rom[9'h06B] = 20'h0004B;
        kbc_rom[9'h06C] = 20'h00047; kbc_rom[9'h070] = 20'h00052; kbc_rom[9'h071] = 20'h00053;
        kbc_rom[9'h072] = 20'h00050; kbc_rom[9'h073] = 20'h0004C; kbc_rom[9'h074] = 20'h0004D;
        kbc_rom[9'h075] = 20'h00048; kbc_rom[9'h076] = 20'h00001; kbc_rom[9'h077] = 20'h00045;
        kbc_rom[9'h078] = 20'h00057; kbc_rom[9'h079] = 20'h0004E; kbc_rom[9'h07A] = 20'h00051;
        kbc_rom[9'h07B] = 20'h0004A; kbc_rom[9'h07C] = 20'h00037; kbc_rom[9'h07D] = 20'h00049;
        kbc_rom[9'h07E] = 20'h00046; kbc_rom[9'h083] = 20'h00041;

        for (int i = 0; i < 256; i = i + 1) begin
            logic [7:0] b;
            logic       c_push;
            logic [2:0] c_sel;
            logic [3:0] c_act, a_act, k_act;
            logic [1:0] r_tok;
            b      = i[7:0];
            c_push = (b >= 8'h20 && b <= 8'h3F) || (b == 8'hA1) || (b == 8'hA9) ||
                     (b == 8'hAA) || (b == 8'hAB) || (b == 8'hC0) || (b == 8'hD0);
            c_sel  = (b == 8'h20) ? 3'd1 : (b == 8'hAA) ? 3'd2 :
                     (b == 8'hC0) ? 3'd3 : (b == 8'hD0) ? 3'd4 : 3'd0;
            c_act  = CA_NONE;
            case (b)
                8'h60: c_act = CA_W_CCB;
                8'hA7: c_act = CA_AUX_D;
                8'hA8: c_act = CA_AUX_E;
                8'hAA: c_act = CA_SELF;
                8'hAD: c_act = CA_KBD_D;
                8'hAE: c_act = CA_KBD_E;
                8'hD1: c_act = CA_W_OUTP;
                8'hD2: c_act = CA_W_KBDO;
                8'hD3: c_act = CA_W_AUXO;
                8'hD4: c_act = CA_W_AUXD;
                8'hDD: c_act = CA_A20_0;
                8'hDF: c_act = CA_A20_1;
                default: begin
                    if ((b >= 8'h61) && (b <= 8'h7F))     c_act = CA_W_RAM;
                    else if ((b[7:4] == 4'hF) && !b[0])   c_act = CA_PULSE;
                end
            endcase
            a_act = AA_NONE;
            case (b)
                8'hE6: a_act = AA_SC0;   8'hE7: a_act = AA_SC1;
                8'hE8: a_act = AA_ARG2;  8'hE9: a_act = AA_STAT;
                8'hEA: a_act = AA_STR1;  8'hEB: a_act = AA_PKT;
                8'hF0: a_act = AA_STR0;  8'hF2: a_act = AA_ID;
                8'hF3: a_act = AA_ARG1;  8'hF4: a_act = AA_REP1;
                8'hF5: a_act = AA_REP0;  8'hF6: a_act = AA_DEF;
                8'hFE: a_act = AA_RESND; 8'hFF: a_act = AA_RST;
                default: ;
            endcase
            k_act = KA_NONE;
            case (b)
                8'hED, 8'hF3: k_act = KA_ARG1;
                8'hEE: k_act = KA_ECHO;  8'hF0: k_act = KA_ARG2;
                8'hF2: k_act = KA_ID;    8'hF4: k_act = KA_SCN1;
                8'hF5: k_act = KA_SCN0;  8'hF6: k_act = KA_DEF;
                8'hFE: k_act = KA_RESND; 8'hFF: k_act = KA_RST;
                default: ;
            endcase
            r_tok = (b == 8'd200) ? 2'd1 : (b == 8'd100) ? 2'd2 : (b == 8'd80) ? 2'd3 : 2'd0;
            kbc_rom[{1'b1, b}] = {c_push, c_sel, c_act, a_act, k_act, r_tok, (b == 8'd0), 1'b0};
        end
    end

    always_ff @(posedge clk_cpu) begin
        key_rom_q <= kbc_rom[{1'b0, ps2_key[7:0]}];
        cmd_dec_q <= kbc_rom[{1'b1, io_wdata}];
    end

    wire [7:0] key_set1_q    = key_rom_q[7:0];
    wire       dec_c_push    = cmd_dec_q[19];
    wire [2:0] dec_c_sel     = cmd_dec_q[18:16];
    wire [3:0] dec_c_act     = cmd_dec_q[15:12];
    wire [3:0] dec_a_act     = cmd_dec_q[11:8];
    wire [3:0] dec_k_act     = cmd_dec_q[7:4];
    wire [1:0] dec_r_tok     = cmd_dec_q[3:2];
    wire       dec_is_zero   = cmd_dec_q[1];
    wire [7:0] mouse_id_byte = (mouse_id_q == 2'd1) ? 8'h03 : (mouse_id_q == 2'd2) ? 8'h04 : 8'h00;

    wire [7:0] status_val = {1'b0, 1'b0, auxb_q, 1'b1, status_a2_q, ccb_q[2], 1'b0, obf_q};
    assign aux_fifo_clr   = data_wr_ev && (host_pend_q == PEND_WR_AUX_D) && (mouse_arg_q == 2'd0) &&
                            ((dec_a_act == AA_RST) || (dec_a_act == AA_DEF) || (dec_a_act == AA_REP0));

    always_comb begin
        if (io_sel_cmd)       io_rdata = status_val;
        else if (io_sel_data) io_rdata = out_data_q;
        else                  io_rdata = 8'hFF;
    end

    assign irq1_o       = obf_q && !auxb_q && ccb_q[0];
    assign irq12_o      = obf_q &&  auxb_q && ccb_q[1];
    assign kbc_a20_gate = out_port_q[1];
    assign kbc_a20_we   = kbc_a20_we_q;
    assign kbc_rc_pulse = kbc_rc_pulse_q;

    wire [7:0] key_set1_mb_w = ps2_key_d1_q[9] ? key_set1_q : (key_set1_q | 8'h80);
    wire       ps2_key_ev    = (ps2_key_sync_q[1] != ps2_key_tog_q);
    wire       ps2_mouse_ev  = (ps2_mouse_sync_q[1] != ps2_mouse_tog_q);

    wire [7:0] mouse_pkt_b0  = {ps2_mouse[7:4], 1'b1, ps2_mouse[2:0]};
    wire [7:0] mouse_pkt_b1  = ps2_mouse[15:8];
    wire [7:0] mouse_pkt_b2  = ps2_mouse[23:16];
    wire [7:0] mouse_pkt_b3  = (mouse_id_q == 2'd2) ?
                               {2'b00, ps2_mouse_ext[9:8], ps2_mouse_ext[3:0]} :
                               ps2_mouse_ext[7:0];
    wire [7:0] mouse_stat_b0 = {1'b0, ~mouse_stream_q, mouse_report_en_q, mouse_scale21_q, 1'b0, mouse_btns_q};

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            ccb_q             <= 8'h41;
            out_port_q        <= 8'hDF;
            status_a2_q       <= 1'b0;
            obf_q             <= 1'b0;
            auxb_q            <= 1'b0;
            out_data_q        <= 8'h00;
            obf_hold_q        <= 15'd0;
            kbc_a20_we_q      <= 1'b0;
            kbc_rc_pulse_q    <= 1'b0;
            host_pend_q       <= PEND_NONE;
            kbd_scan_en_q     <= 1'b1;
            kbd_scset_q       <= 8'h02;
            kbd_last_byte_q   <= 8'hFA;
            kbd_arg_q         <= 2'd0;
            mouse_id_q        <= 2'd0;
            mouse_rate_q      <= 8'd100;
            mouse_knock_q     <= 2'd0;
            mouse_res_q       <= 2'd2;
            mouse_scale21_q   <= 1'b0;
            mouse_stream_q    <= 1'b1;
            mouse_report_en_q <= 1'b0;
            mouse_arg_q       <= 2'd0;
            mouse_last_byte_q <= 8'hFA;
            mouse_btns_q      <= 3'b000;
            ps2_key_d1_q      <= 10'd0;
            ps2_key_sync_q    <= 2'b00;
            ps2_key_tog_q     <= 1'b0;
            ps2_mouse_sync_q  <= 2'b00;
            ps2_mouse_tog_q   <= 1'b0;
            kbd_stg_cnt_q     <= 2'd0;
            aux_stg_cnt_q     <= 3'd0;
            cmd_wr_ev         <= 1'b0;
            data_wr_ev        <= 1'b0;
            wr_byte_q         <= 8'h00;
            for (int i = 0; i < 3; i = i + 1) kbd_stg_q[i] <= 8'h00;
            for (int i = 0; i < 5; i = i + 1) aux_stg_q[i] <= 8'h00;
        end else begin
            ps2_key_d1_q     <= ps2_key[9:0];
            ps2_key_sync_q   <= {ps2_key_sync_q[0], ps2_key[10]};
            ps2_mouse_sync_q <= {ps2_mouse_sync_q[0], ps2_mouse[24]};
            kbc_a20_we_q     <= 1'b0;
            kbc_rc_pulse_q   <= 1'b0;
            cmd_wr_ev        <= raw_cmd_wr;
            data_wr_ev       <= raw_data_wr;
            if (raw_cmd_wr || raw_data_wr) wr_byte_q <= io_wdata;

            // PS/2 inter-byte OBF holdoff keeps out_data_q stable for chained INT 09h readers
            // across BIOS 0xAD/0xAE port 0x64 strobes; reply-producing commands clear holdoff.
            if ((cmd_wr_ev && dec_c_push) || data_wr_ev) begin
                obf_hold_q <= 15'd0;
            end else if (data_rd_ev && obf_q) begin
                obf_hold_q <= OBF_GAP_PCI[14:0];
            end else if (pci_ce && (obf_hold_q != 15'd0)) begin
                obf_hold_q <= obf_hold_q - 15'd1;
            end

            // 1. Drain staging buffers into M10K FIFOs.
            if (kbd_push_ev) begin
                kbd_last_byte_q <= kbd_stg_q[0];
                kbd_stg_q[0]    <= kbd_stg_q[1];
                kbd_stg_q[1]    <= kbd_stg_q[2];
                kbd_stg_cnt_q   <= kbd_stg_cnt_q - 2'd1;
            end
            if (aux_push_ev) begin
                mouse_last_byte_q <= aux_stg_q[0];
                aux_stg_q[0]      <= aux_stg_q[1];
                aux_stg_q[1]      <= aux_stg_q[2];
                aux_stg_q[2]      <= aux_stg_q[3];
                aux_stg_q[3]      <= aux_stg_q[4];
                aux_stg_cnt_q     <= aux_stg_cnt_q - 3'd1;
            end

            // 2. Output buffer pop/refill.
            if (data_rd_ev || (aux_fifo_clr && auxb_q)) begin
                obf_q <= 1'b0;
            end else if (obf_pop_kbd) begin
                out_data_q <= kbd_head;
                obf_q      <= 1'b1;
                auxb_q     <= 1'b0;
            end else if (obf_pop_aux) begin
                out_data_q <= aux_head;
                obf_q      <= 1'b1;
                auxb_q     <= 1'b1;
            end

            // 3. 8042 command port (0x64) writes (pre-decoded via kbc_rom).
            if (cmd_wr_ev) begin
                status_a2_q <= 1'b1;
                host_pend_q <= PEND_NONE;
                if (dec_c_push) begin
                    kbd_stg_cnt_q <= 2'd1;
                    case (dec_c_sel)
                        3'd1:    kbd_stg_q[0] <= ccb_q;
                        3'd2:    kbd_stg_q[0] <= 8'h55;
                        3'd3:    kbd_stg_q[0] <= 8'h80;
                        3'd4:    kbd_stg_q[0] <= {out_port_q[7:2], a20_state_i, 1'b1};
                        default: kbd_stg_q[0] <= 8'h00;
                    endcase
                end
                case (dec_c_act)
                    CA_W_CCB:  host_pend_q <= PEND_WR_CCB;
                    CA_AUX_D:  ccb_q[5] <= 1'b1;
                    CA_AUX_E:  ccb_q[5] <= 1'b0;
                    CA_SELF:   ccb_q[2] <= 1'b1;
                    CA_KBD_D:  ccb_q[4] <= 1'b1;
                    CA_KBD_E:  ccb_q[4] <= 1'b0;
                    CA_W_OUTP: host_pend_q <= PEND_WR_OUTP;
                    CA_W_KBDO: host_pend_q <= PEND_WR_KBD_O;
                    CA_W_AUXO: host_pend_q <= PEND_WR_AUX_O;
                    CA_W_AUXD: host_pend_q <= PEND_WR_AUX_D;
                    CA_A20_0:  begin out_port_q[1] <= 1'b0; kbc_a20_we_q <= 1'b1; end
                    CA_A20_1:  begin out_port_q[1] <= 1'b1; kbc_a20_we_q <= 1'b1; end
                    CA_W_RAM:  host_pend_q <= PEND_WR_RAM;
                    CA_PULSE:  kbc_rc_pulse_q <= 1'b1;
                    default: ;
                endcase
            end else if (data_wr_ev) begin
                status_a2_q <= 1'b0;
                case (host_pend_q)
                    PEND_WR_CCB:   begin ccb_q <= wr_byte_q; host_pend_q <= PEND_NONE; end
                    PEND_WR_RAM:   host_pend_q <= PEND_NONE;
                    PEND_WR_OUTP:  begin
                        out_port_q   <= {wr_byte_q[7:1], 1'b1};
                        kbc_a20_we_q <= 1'b1;
                        if (!wr_byte_q[0]) kbc_rc_pulse_q <= 1'b1;
                        host_pend_q  <= PEND_NONE;
                    end
                    PEND_WR_KBD_O: begin kbd_stg_q[0] <= wr_byte_q; kbd_stg_cnt_q <= 2'd1; host_pend_q <= PEND_NONE; end
                    PEND_WR_AUX_O: begin aux_stg_q[0] <= wr_byte_q; aux_stg_cnt_q <= 3'd1; host_pend_q <= PEND_NONE; end
                    PEND_WR_AUX_D: begin
                        host_pend_q <= PEND_NONE;
                        ccb_q[5]    <= 1'b0;
                        if (mouse_arg_q == 2'd1) begin
                            mouse_arg_q  <= 2'd0;
                            mouse_rate_q <= wr_byte_q;
                            case (dec_r_tok)
                                2'd1: mouse_knock_q <= (mouse_knock_q == 2'd1 || mouse_knock_q == 2'd3) ? 2'd3 : 2'd1;
                                2'd2: mouse_knock_q <= (mouse_knock_q == 2'd1 || mouse_knock_q == 2'd3) ? 2'd2 : 2'd0;
                                2'd3: begin
                                    if (mouse_knock_q == 2'd2)      mouse_id_q <= 2'd1;
                                    else if (mouse_knock_q == 2'd3) mouse_id_q <= 2'd2;
                                    mouse_knock_q <= 2'd0;
                                end
                                default: mouse_knock_q <= 2'd0;
                            endcase
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                        end else if (mouse_arg_q == 2'd2) begin
                            mouse_arg_q   <= 2'd0;
                            mouse_res_q   <= wr_byte_q[1:0];
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                        end else begin
                            aux_stg_q[0]  <= 8'hFA;
                            aux_stg_cnt_q <= 3'd1;
                            case (dec_a_act)
                                AA_SC0:   mouse_scale21_q <= 1'b0;
                                AA_SC1:   mouse_scale21_q <= 1'b1;
                                AA_ARG2:  mouse_arg_q     <= 2'd2;
                                AA_STAT:  begin
                                    aux_stg_q[1]  <= mouse_stat_b0;
                                    aux_stg_q[2]  <= {6'd0, mouse_res_q};
                                    aux_stg_q[3]  <= mouse_rate_q;
                                    aux_stg_cnt_q <= 3'd4;
                                end
                                AA_STR1:  mouse_stream_q <= 1'b1;
                                AA_PKT:   begin
                                    aux_stg_q[1]  <= mouse_pkt_b0;
                                    aux_stg_q[2]  <= mouse_pkt_b1;
                                    aux_stg_q[3]  <= mouse_pkt_b2;
                                    aux_stg_q[4]  <= mouse_pkt_b3;
                                    aux_stg_cnt_q <= (mouse_id_q != 2'd0) ? 3'd5 : 3'd4;
                                end
                                AA_STR0:  mouse_stream_q    <= 1'b0;
                                AA_ID:    begin aux_stg_q[1] <= mouse_id_byte; aux_stg_cnt_q <= 3'd2; end
                                AA_ARG1:  mouse_arg_q       <= 2'd1;
                                AA_REP1:  mouse_report_en_q <= 1'b1;
                                AA_REP0:  mouse_report_en_q <= 1'b0;
                                AA_DEF:   begin
                                    mouse_id_q        <= 2'd0;
                                    mouse_knock_q     <= 2'd0;
                                    mouse_rate_q      <= 8'd100;
                                    mouse_res_q       <= 2'd2;
                                    mouse_scale21_q   <= 1'b0;
                                    mouse_stream_q    <= 1'b1;
                                    mouse_report_en_q <= 1'b0;
                                end
                                AA_RESND: aux_stg_q[0] <= mouse_last_byte_q;
                                AA_RST:   begin
                                    mouse_id_q        <= 2'd0;
                                    mouse_rate_q      <= 8'd100;
                                    mouse_knock_q     <= 2'd0;
                                    mouse_res_q       <= 2'd2;
                                    mouse_scale21_q   <= 1'b0;
                                    mouse_stream_q    <= 1'b1;
                                    mouse_report_en_q <= 1'b0;
                                    aux_stg_q[1]      <= 8'hAA;
                                    aux_stg_q[2]      <= 8'h00;
                                    aux_stg_cnt_q     <= 3'd3;
                                end
                                default: ;
                            endcase
                        end
                    end
                    default: begin
                        ccb_q[4] <= 1'b0;
                        if (kbd_arg_q == 2'd1) begin
                            kbd_arg_q     <= 2'd0;
                            kbd_stg_q[0]  <= 8'hFA;
                            kbd_stg_cnt_q <= 2'd1;
                        end else if (kbd_arg_q == 2'd2) begin
                            kbd_arg_q    <= 2'd0;
                            kbd_stg_q[0] <= 8'hFA;
                            if (dec_is_zero) begin
                                kbd_stg_q[1]  <= ccb_q[6] ?
                                                 ((kbd_scset_q == 8'h01) ? 8'h43 :
                                                  (kbd_scset_q == 8'h02) ? 8'h41 : 8'h3F) :
                                                 kbd_scset_q;
                                kbd_stg_cnt_q <= 2'd2;
                            end else begin
                                kbd_scset_q   <= wr_byte_q;
                                kbd_stg_cnt_q <= 2'd1;
                            end
                        end else begin
                            kbd_stg_q[0]  <= 8'hFA;
                            kbd_stg_cnt_q <= 2'd1;
                            case (dec_k_act)
                                KA_ARG1:  kbd_arg_q <= 2'd1;
                                KA_ECHO:  kbd_stg_q[0] <= 8'hEE;
                                KA_ARG2:  kbd_arg_q <= 2'd2;
                                KA_ID:    begin
                                    kbd_stg_q[1]  <= 8'hAB;
                                    kbd_stg_q[2]  <= ccb_q[6] ? 8'h41 : 8'h83;
                                    kbd_stg_cnt_q <= 2'd3;
                                end
                                KA_SCN1:  kbd_scan_en_q <= 1'b1;
                                KA_SCN0:  kbd_scan_en_q <= 1'b0;
                                KA_DEF:   begin kbd_scan_en_q <= 1'b1; kbd_scset_q <= 8'h02; end
                                KA_RESND: kbd_stg_q[0] <= kbd_last_byte_q;
                                KA_RST:   begin
                                    kbd_scan_en_q <= 1'b1;
                                    kbd_scset_q   <= 8'h02;
                                    kbd_stg_q[1]  <= 8'hAA;
                                    kbd_stg_cnt_q <= 2'd2;
                                end
                                default: ;
                            endcase
                        end
                    end
                endcase
            end else if (ps2_key_ev && (kbd_stg_cnt_q == 2'd0)) begin
                ps2_key_tog_q <= ps2_key_sync_q[1];
                if (kbd_scan_en_q && !ccb_q[4]) begin
                    if (ccb_q[6]) begin
                        if (ps2_key_d1_q[8]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= key_set1_mb_w;
                            kbd_stg_cnt_q <= 2'd2;
                        end else begin
                            kbd_stg_q[0]  <= key_set1_mb_w;
                            kbd_stg_cnt_q <= 2'd1;
                        end
                    end else begin
                        if (ps2_key_d1_q[8] && !ps2_key_d1_q[9]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= 8'hF0;
                            kbd_stg_q[2]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd3;
                        end else if (ps2_key_d1_q[8]) begin
                            kbd_stg_q[0]  <= 8'hE0;
                            kbd_stg_q[1]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd2;
                        end else if (!ps2_key_d1_q[9]) begin
                            kbd_stg_q[0]  <= 8'hF0;
                            kbd_stg_q[1]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd2;
                        end else begin
                            kbd_stg_q[0]  <= ps2_key_d1_q[7:0];
                            kbd_stg_cnt_q <= 2'd1;
                        end
                    end
                end
            end

            // Consume MiSTer ps2_mouse[24:0] + ps2_mouse_ext[15:0] events.
            if (ps2_mouse_ev && (aux_stg_cnt_q == 3'd0) &&
                !((data_wr_ev || raw_data_wr) && (host_pend_q == PEND_WR_AUX_D || host_pend_q == PEND_WR_AUX_O))) begin
                ps2_mouse_tog_q <= ps2_mouse_sync_q[1];
                mouse_btns_q    <= ps2_mouse[2:0];
                if (mouse_report_en_q && mouse_stream_q && !ccb_q[5]) begin
                    aux_stg_q[0]  <= mouse_pkt_b0;
                    aux_stg_q[1]  <= mouse_pkt_b1;
                    aux_stg_q[2]  <= mouse_pkt_b2;
                    aux_stg_q[3]  <= mouse_pkt_b3;
                    aux_stg_cnt_q <= (mouse_id_q != 2'd0) ? 3'd4 : 3'd3;
                end
            end
        end
    end

endmodule
