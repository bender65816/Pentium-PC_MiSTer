// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Realtek RTL8029AS PCI NE2000 Ethernet controller (00:0B.0, 10EC:8029)
// with optional OSD-selectable ISA 0x300 NE2000 alias, 16 KB M10K packet ring
// buffer, and 0x1FF0_0000 HPS DDR3 ring mailbox.
// Reference: Realtek RTL8029AS Datasheet, National Semiconductor DP8390D Datasheet.

module rtl8029_pci
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  logic [64:0] hps_rtc,
    input  logic [1:0]  cfg_isa_ne2k, // 0=Off, 1=IRQ 10, 2=IRQ 9, 3=IRQ 3
    input  pci_m2t_t   pci_m2t,
    output pci_t2m_t   pci_t2m,
    output logic       intb_n,
    input  isa_req_t   isa_req,
    output isa_rsp_t   isa_rsp,
    output ddr3_req_t  ddr3_req,
    input  ddr3_rsp_t  ddr3_rsp
);

    localparam logic [63:0] ENET_MAGIC     = 64'h3130_4854_4543_5050; // "PPCETH01" LE
    localparam logic [12:0] MB_TX_RING_OFF = 13'h0200; // +0x1000 bytes (8 x 2 KB slots)
    localparam logic [12:0] MB_RX_RING_OFF = 13'h0A00; // +0x5000 bytes (16 x 2 KB slots)

    // 16 KB reset-free M10K packet buffer (0x4000..0x7FFF, pages 0x40..0x7F -> 16 M10Ks)
    (* ramstyle = "M10K" *) logic [7:0] pkt_ram [0:16383];
    logic [13:0] ram_addr;
    logic        ram_we;
    logic [7:0]  ram_wdata;
    logic [7:0]  ram_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (ram_we) pkt_ram[ram_addr] <= ram_wdata;
        ram_rdata_q <= pkt_ram[ram_addr];
    end

    // 64x8 M10K register shadow RAM (replaces mar_q[0:7], cfg1..3, 9346cr)
    (* ramstyle = "M10K" *) logic [7:0] reg_shadow_ram [0:63];
    logic [5:0]  reg_ram_addr;
    logic        reg_ram_we;
    logic [7:0]  reg_ram_wdata, reg_ram_q;
    logic        reg_init_q;
    logic [5:0]  reg_init_idx_q;
    logic        reg_rd_rdy_q;
    logic [2:0]  pmac_wr_cnt_q;

    always_ff @(posedge clk_cpu) begin
        if (reg_ram_we) reg_shadow_ram[reg_ram_addr] <= reg_ram_wdata;
        reg_ram_q <= reg_shadow_ram[reg_ram_addr];
    end

    // PCI Configuration Space registers (00:0B.0 — I/O BAR0 only per RTL8029AS datasheet)
    logic        pci_io_en_q;
    logic [26:0] bar0_q;      // BAR0[31:5], 32-byte I/O space (mask 32'hFFFF_FFE1)
    logic [7:0]  int_line_q;

    // DP8390 / RTL8029AS core registers
    logic [1:0]  cr_ps_q;     // CR[7:6] Page Select
    logic [2:0]  cr_rd_q;     // CR[5:3] Remote DMA command
    logic        cr_txp_q;    // CR[2]   Transmit Packet
    logic        cr_sta_q;    // CR[1]   Start
    logic        cr_stp_q;    // CR[0]   Stop

    logic [7:0]  pstart_q;
    logic [7:0]  pstop_q;
    logic [7:0]  bnry_q;
    logic [7:0]  tpsr_q;
    logic [15:0] tbcr_q;
    logic [7:0]  tsr_q;
    logic [7:0]  isr_q;
    logic [7:0]  imr_q;
    logic [15:0] rsar_q;
    logic [15:0] rbcr_q;
    logic [7:0]  rcr_q;
    logic [7:0]  rsr_q;
    logic [7:0]  tcr_q;
    logic [7:0]  dcr_q;
    logic [7:0]  cntr2_q;
    logic [7:0]  curr_q;

    logic [7:0]  par_q [0:5];
    logic [47:0] prom_mac_q;
    logic        guest_par_wr_q;
    logic        guest_mac_dirty_q;
    logic        rtc_seeded_q;

    // Page 3 9346CR (+0x01) compact read-only 93C46 (64x16) serial EEPROM state
    logic [1:0]  eem_q;
    logic        eecs_q;
    logic        eesk_q;
    logic        eedi_q;
    logic        ee_rd_q;
    logic [4:0]  ee_cnt_q;
    logic [3:0]  ee_addr_q;

    // NE2000 32-byte doubled MAC + 0x57 signature PROM (0x0000..0x001F)
    function automatic logic [7:0] prom_read_byte(input logic [4:0] a, input logic [47:0] mac);
        case (a[4:1])
            4'd0:    return mac[7:0];
            4'd1:    return mac[15:8];
            4'd2:    return mac[23:16];
            4'd3:    return mac[31:24];
            4'd4:    return mac[39:32];
            4'd5:    return mac[47:40];
            4'd14:   return 8'h57;
            4'd15:   return 8'h57;
            default: return 8'h00;
        endcase
    endfunction

    function automatic logic [7:0] ee_rom_byte(input logic [3:0] a, input logic hi, input logic [47:0] mac);
        if ((a >= 4'h1) && (a <= 4'h3)) return prom_read_byte({1'b0, (a[1:0] - 2'd1), hi, 1'b0}, mac);
        case ({a, hi})
            5'b0000_0: return 8'h80;
            5'b0100_0, 5'b0110_0: return 8'hEC;
            5'b0100_1, 5'b0110_1: return 8'h10;
            5'b0101_0, 5'b0111_0: return 8'h29;
            5'b0101_1, 5'b0111_1: return 8'h80;
            5'b1001_0, 5'b1001_1: return 8'h57;
            default:   return 8'h00;
        endcase
    endfunction

    wire [4:0] ee_bidx_c = 5'd25 - ee_cnt_q;
    wire [7:0] ee_byte_c = ee_rom_byte(ee_addr_q, ee_bidx_c[3], prom_mac_q);
    wire       ee_do_c   = ((eem_q == 2'b10) && eecs_q && ee_rd_q &&
                            (ee_cnt_q >= 5'd10) && (ee_cnt_q <= 5'd25)) ? ee_byte_c[ee_bidx_c[2:0]] : 1'b0;

    // Unified PCI BAR0 I/O + optional ISA 0x300..0x31F NE2000 target decode
    wire pci_cfg_hit = pci_m2t.valid && (pci_m2t.space == PCI_CFG) && (pci_m2t.bdf == PCI_BDF_RTL8029);
    wire pci_io_hit  = pci_m2t.valid && (pci_m2t.space == PCI_IO)  && pci_io_en_q && (pci_m2t.addr[31:5] == bar0_q);
    wire isa_io_hit  = (cfg_isa_ne2k != 2'd0) && !isa_req.aen && (isa_req.ior || isa_req.iow) &&
                       (isa_req.addr[15:5] == 11'b0000_0011_000);
    wire isa_act     = isa_io_hit && !pci_io_hit;
    wire bus_reg_hit = pci_io_hit || isa_io_hit;
    wire bus_we      = pci_io_hit ? pci_m2t.we    : isa_req.iow;
    wire [3:0]  bus_be    = pci_io_hit ? pci_m2t.be    : isa_req.be;
    wire [31:0] bus_wdata = pci_io_hit ? pci_m2t.wdata : isa_req.wdata;

    function automatic logic [1:0] first_be(input logic [3:0] be);
        if (be[0])      return 2'd0;
        else if (be[1]) return 2'd1;
        else if (be[2]) return 2'd2;
        else            return 2'd3;
    endfunction

    wire [1:0]  lane0    = first_be(bus_be);
    wire [4:0]  reg_off  = pci_io_hit ? {pci_m2t.addr[4:2], lane0} : isa_req.addr[4:0];
    wire        is_rdma  = (reg_off[4:3] == 2'b10); // +0x10..+0x17
    wire        is_reset = (reg_off[4:3] == 2'b11); // +0x18..+0x1F
    wire [7:0]  wbyte0   = bus_wdata[lane0 * 8 +: 8];

    // PIO Remote-DMA byte stepper (handles 8/16/32-bit PIO cleanly on 8-bit M10K)
    typedef enum logic [2:0] {
        PIO_IDLE    = 3'd0,
        PIO_RD_ADDR = 3'd1,
        PIO_RD_CAP  = 3'd2,
        PIO_WR_STEP = 3'd3,
        PIO_DONE    = 3'd4
    } pio_st_e;

    pio_st_e     pio_st_q;
    logic [1:0]  pio_idx_q;
    logic [1:0]  pio_last_q;
    logic [31:0] pio_buf_q;
    logic [3:0]  pio_be_q;
    logic        pio_is_prom_q;
    logic        pio_is_ram_q;
    logic [4:0]  pio_prom_a_q;

    wire pio_busy = (pio_st_q != PIO_IDLE);

    // Background Mailbox / TX / RX / Loopback Engine
    (* syn_encoding = "user" *) typedef enum logic [4:0] {
        MB_INIT_RD_MAG  = 5'd0,
        MB_INIT_RD_GEN  = 5'd1,
        MB_INIT_CLR_MAG = 5'd2,
        MB_INIT_WR_HDR  = 5'd3,
        MB_INIT_WR_MAG  = 5'd4,
        MB_POLL_RXW     = 5'd5,
        MB_POLL_TXR     = 5'd6,
        MB_POLL_PMAC    = 5'd7,
        MB_IDLE         = 5'd8,
        MB_WR_GMAC      = 5'd9,
        MB_TX_CHK_RPTR  = 5'd10,
        MB_TX_WR_LEN    = 5'd11,
        MB_TX_RD_RAM    = 5'd12,
        MB_TX_CAP_RAM   = 5'd13,
        MB_TX_WR_WORD   = 5'd14,
        MB_TX_WR_WPTR   = 5'd15,
        MB_RX_RD_LEN    = 5'd16,
        MB_RX_RD_WORD   = 5'd17,
        MB_RX_FILTER    = 5'd18,
        MB_RX_WR_HDR    = 5'd19,
        MB_RX_WR_RAM    = 5'd20,
        MB_RX_WR_RPTR   = 5'd21,
        MB_LB_RD_MAC    = 5'd22,
        MB_LB_CAP_MAC   = 5'd23,
        MB_LB_RD_BYTE   = 5'd24,
        MB_LB_CAP_BYTE  = 5'd25,
        MB_LB_WR_BYTE   = 5'd26
    } mb_st_e;

    mb_st_e      mb_st_q;
    logic        mb_ddr_wait_q;    // 1 = waiting for ddr3_rsp.rvalid
    logic        mb_old_magic_q;
    logic [15:0] mb_gen_q;
    logic [2:0]  mb_hdr_idx_q;
    logic [15:0] poll_cnt_q;
    logic        pmac_ready_q;

    // Mailbox ring indices
    logic [2:0]  tx_wptr_q;
    logic [2:0]  tx_rptr_q;
    logic [3:0]  rx_wptr_q;
    logic [3:0]  rx_rptr_q;

    // TX/RX/Loopback working state
    logic [10:0] xfer_len_q;       // Active frame byte count (<= 1536)
    logic [10:0] xfer_pos_q;       // Byte offset within frame
    logic [7:0]  slot_word_q;      // Word index within 2 KB slot (0..255)
    logic [2:0]  word_byte_q;      // Byte lane within 64-bit word (0..7)
    logic [63:0] word_buf_q;

    // RX filter & DP8390 ring writer state (word_buf_q[47:0] rotates in place during CRC-32/MAC check)
    logic        rx_from_lb_q;
    logic        rx_bcast_ok_q;
    logic        rx_ucast_ok_q;
    logic [31:0] rx_crc_q;
    logic [5:0]  rx_flt_step_q;
    logic [3:0]  rx_pages_rem_q;
    logic        rx_is_mcbc_q;
    logic        rx_ovw_q;
    logic [7:0]  rx_next_page_q;
    logic [7:0]  rx_ring_page_q;
    logic [7:0]  rx_ring_off_q;
    logic [1:0]  rx_hdr_idx_q;

    wire [1:0] rx_mode_bits = rcr_q[5] ? 2'b11 :
                              rcr_q[4] ? 2'b10 :
                              rcr_q[3] ? 2'b01 : 2'b00;

    wire        hps_rtc_valid = hps_rtc[64];
    wire [23:0] rtc_raw_c     = hps_rtc[23:0] ^ {hps_rtc[39:24], poll_cnt_q[7:0]};
    wire [23:0] rtc_sfx_c     = {rtc_raw_c[23:18], 2'b01, rtc_raw_c[15:0]};

    wire        gmac_valid     = pmac_ready_q || rtc_seeded_q || guest_par_wr_q;
    wire [63:0] guest_mac_word = {
        gmac_valid, 5'd0, rx_mode_bits, 8'd0,
        par_q[5], par_q[4], par_q[3], par_q[2], par_q[1], par_q[0]
    };

    // External DDR3 RX frames already include 4-byte FCS; ring storage adds 4-byte DP8390 header.
    wire [15:0] rx_ring_bytes = {5'd0, xfer_len_q} + 16'd4;
    wire [15:0] rx_hdr_len    = rx_from_lb_q ? rx_ring_bytes : {5'd0, xfer_len_q};
    wire [7:0]  rx_rsr_val   = {2'b00, rx_is_mcbc_q, 4'b0000, 1'b1};
    wire        rx_ring_valid = (pstart_q >= 8'h40) && (pstop_q <= 8'h80) && (pstop_q > pstart_q);

    // Next page helper (single page increment with wrap at pstop_q -> pstart_q)
    function automatic logic [7:0] ring_inc_page(
        input logic [7:0] cur_p,
        input logic [7:0] pstart,
        input logic [7:0] pstop
    );
        logic [7:0] np;
        np = cur_p + 8'd1;
        if (np >= pstop) return pstart;
        else             return np;
    endfunction

    wire [7:0] ring_inc_next_c = ring_inc_page((mb_st_q == MB_RX_FILTER) ? rx_next_page_q : rx_ring_page_q,
                                               pstart_q, pstop_q);

    // PCI Configuration Space readback
    logic [31:0] cfg_rdata;
    always_comb begin
        cfg_rdata = 32'h0000_0000;
        case (pci_m2t.addr[7:2])
            6'h00: cfg_rdata = {PCI_DID_RTL8029, PCI_VID_REALTEK};
            6'h01: cfg_rdata = {16'h0200, 15'd0, pci_io_en_q};
            6'h02: cfg_rdata = 32'h0200_0000; // Class 02:00:00, Rev 00
            6'h03: cfg_rdata = 32'h0000_0000; // Header Type 00
            6'h04: cfg_rdata = {bar0_q, 5'b00001}; // BAR0: 32B I/O
            6'h0B: cfg_rdata = {PCI_DID_RTL8029, PCI_VID_REALTEK}; // Subsystem ID
            6'h0F: cfg_rdata = {16'h0000, 8'h02, int_line_q};       // INTB# = 0x02
            default: cfg_rdata = 32'h0000_0000;
        endcase
    end

    // Compact DP8390 / RTL8029AS register readback (M10K shadow serves Page 1/2/3 + BNRY + ID0/1)
    logic [7:0] reg_rdata;
    always_comb begin
        reg_rdata = reg_ram_q;
        if (reg_off[3:0] == 4'h0) begin
            reg_rdata = {cr_ps_q, cr_rd_q, cr_txp_q, cr_sta_q, cr_stp_q};
        end else if ((cr_ps_q == 2'd1) && (reg_off[3:0] == 4'h7)) begin
            reg_rdata = curr_q;
        end else if ((cr_ps_q == 2'd3) && (reg_off[3:0] == 4'h1)) begin
            reg_rdata = {eem_q, 2'b00, eecs_q, eesk_q, eedi_q, ee_do_c};
        end else if (cr_ps_q == 2'd0) begin
            case (reg_off[3:0])
                4'h1, 4'h8: reg_rdata = rsar_q[7:0];
                4'h2, 4'h9: reg_rdata = rsar_q[15:8];
                4'h4:       reg_rdata = tsr_q;
                4'h7:       reg_rdata = isr_q;
                4'hC:       reg_rdata = rsr_q;
                4'hF:       reg_rdata = cntr2_q;
                default: ;
            endcase
        end
    end

    // Register shadow MLAB port arbitration (init -> host wr -> host MAC sync -> RX MAR lookup -> host rd)
    wire reg_wr_strobe = pci_ce && bus_reg_hit && !is_rdma && !is_reset && bus_we && (reg_off[3:0] != 4'h0);
    wire mar_rd_req    = (mb_st_q == MB_RX_FILTER) && (rx_flt_step_q == 6'd48);
    wire reg_rd_req    = bus_reg_hit && !is_rdma && !is_reset && !bus_we;

    logic       reg_wr_shadow_en;
    logic [5:0] reg_wr_shadow_addr;
    logic [7:0] reg_wr_shadow_data;
    logic [7:0] reg_init_val;

    always_comb begin
        reg_wr_shadow_en   = 1'b0;
        reg_wr_shadow_addr = {cr_ps_q, reg_off[3:0]};
        reg_wr_shadow_data = wbyte0;
        case (cr_ps_q)
            2'd0: begin
                case (reg_off[3:0])
                    4'h1, 4'h2, 4'h4, 4'hC, 4'hD, 4'hE: begin
                        reg_wr_shadow_en   = 1'b1;
                        reg_wr_shadow_addr = {2'd2, reg_off[3:0]};
                    end
                    4'hF: begin
                        reg_wr_shadow_en   = 1'b1;
                        reg_wr_shadow_addr = {2'd2, 4'hF};
                        reg_wr_shadow_data = {1'b0, wbyte0[6:0]};
                    end
                    4'h3: begin
                        reg_wr_shadow_en   = 1'b1;
                        reg_wr_shadow_addr = {2'd0, 4'h3};
                    end
                    default: ;
                endcase
            end
            2'd1: begin
                if (reg_off[3:0] != 4'h7) reg_wr_shadow_en = 1'b1;
            end
            2'd3: begin
                if ((reg_off[3:0] >= 4'h4) && (reg_off[3:0] <= 4'h6))
                    reg_wr_shadow_en = 1'b1;
            end
            default: ;
        endcase

        case (reg_init_idx_q)
            6'h03, 6'h21: reg_init_val = 8'h46;
            6'h0A:        reg_init_val = 8'h50; // 8029ID0 ('P')
            6'h0B:        reg_init_val = 8'h43; // 8029ID1 ('C')
            6'h11:        reg_init_val = par_q[0];
            6'h12:        reg_init_val = par_q[1];
            6'h13:        reg_init_val = par_q[2];
            6'h14:        reg_init_val = par_q[3];
            6'h15:        reg_init_val = par_q[4];
            6'h16:        reg_init_val = par_q[5];
            6'h22, 6'h34: reg_init_val = 8'h80;
            6'h24:        reg_init_val = 8'h40;
            6'h3E:        reg_init_val = 8'h29; // 8029ASID0
            6'h3F:        reg_init_val = 8'h08; // 8029ASID1
            default:      reg_init_val = 8'h00;
        endcase

        reg_ram_we    = 1'b0;
        reg_ram_addr  = {cr_ps_q, reg_off[3:0]};
        reg_ram_wdata = 8'h00;

        if (reg_init_q) begin
            reg_ram_we    = 1'b1;
            reg_ram_addr  = reg_init_idx_q;
            reg_ram_wdata = reg_init_val;
        end else if (reg_wr_strobe && reg_wr_shadow_en) begin
            reg_ram_we    = 1'b1;
            reg_ram_addr  = reg_wr_shadow_addr;
            reg_ram_wdata = reg_wr_shadow_data;
        end else if ((pmac_wr_cnt_q != 3'd0) && !reg_rd_rdy_q) begin
            reg_ram_we    = 1'b1;
            reg_ram_addr  = {2'd1, 1'b0, pmac_wr_cnt_q};
            reg_ram_wdata = par_q[pmac_wr_cnt_q - 3'd1];
        end else if (mar_rd_req && !reg_rd_rdy_q) begin
            reg_ram_addr  = {2'd1, 1'b1, rx_crc_q[31:29]};
        end else begin
            reg_ram_addr  = {cr_ps_q, reg_off[3:0]};
        end
    end

    // Shared PCI / ISA target response mux & IRQ routing
    wire         irq_act = |(isr_q[6:0] & imr_q[6:0]);
    logic        bus_ready;
    logic [31:0] bus_rdata;

    always_comb begin
        if (is_rdma) begin
            bus_ready = (pio_st_q == PIO_DONE);
            if (pio_be_q == 4'b1111)                             bus_rdata = pio_buf_q;
            else if (pio_be_q == 4'b0110)                        bus_rdata = {8'h00, pio_buf_q[15:0], 8'h00};
            else if ((pio_be_q == 4'b0011) || (pio_be_q == 4'b1100)) bus_rdata = {pio_buf_q[15:0], pio_buf_q[15:0]};
            else                                                 bus_rdata = {4{pio_buf_q[7:0]}};
        end else if (is_reset) begin
            bus_ready = 1'b1;
            bus_rdata = 32'hFFFF_FFFF;
        end else begin
            bus_ready = bus_we ? !reg_init_q : reg_rd_rdy_q;
            bus_rdata = {4{reg_rdata}};
        end

        pci_t2m = PCI_T2M_IDLE;
        if (pci_cfg_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = 1'b1;
            pci_t2m.rdata  = cfg_rdata;
        end else if (pci_io_hit) begin
            pci_t2m.devsel = 1'b1;
            pci_t2m.ready  = bus_ready;
            pci_t2m.rdata  = bus_rdata;
        end

        isa_rsp = isa_rsp_idle();
        case (cfg_isa_ne2k)
            2'd1: isa_rsp.irq[10] = irq_act;
            2'd2: isa_rsp.irq[9]  = irq_act;
            2'd3: isa_rsp.irq[3]  = irq_act;
            default: ;
        endcase
        if (isa_io_hit) begin
            isa_rsp.claim   = 1'b1;
            isa_rsp.iochrdy = isa_act && bus_ready;
            isa_rsp.rdata   = bus_rdata;
        end
    end

    assign intb_n = ~irq_act;

    // 16 KB M10K port mux (PIO RDMA has priority over background TX/RX/Loopback)
    always_comb begin
        ram_addr  = 14'd0;
        ram_we    = 1'b0;
        ram_wdata = 8'h00;
        if (pio_st_q == PIO_RD_ADDR) begin
            ram_addr = rsar_q[13:0];
        end else if (pio_st_q == PIO_WR_STEP) begin
            ram_addr  = rsar_q[13:0];
            ram_we    = (rsar_q[15:14] == 2'b01);
            ram_wdata = pio_buf_q[7:0];
        end else if ((mb_st_q == MB_TX_RD_RAM) || (mb_st_q == MB_LB_RD_MAC) || (mb_st_q == MB_LB_RD_BYTE)) begin
            ram_addr = {tpsr_q[5:0], 8'h00} + {3'd0, xfer_pos_q};
        end else if (mb_st_q == MB_RX_WR_HDR) begin
            ram_addr = {curr_q[5:0], 6'd0, rx_hdr_idx_q};
            ram_we   = 1'b1;
            case (rx_hdr_idx_q)
                2'd0: ram_wdata = rx_rsr_val;
                2'd1: ram_wdata = rx_next_page_q;
                2'd2: ram_wdata = rx_hdr_len[7:0];
                2'd3: ram_wdata = rx_hdr_len[15:8];
            endcase
        end else if ((mb_st_q == MB_RX_WR_RAM) || (mb_st_q == MB_LB_WR_BYTE)) begin
            ram_addr  = {rx_ring_page_q[5:0], rx_ring_off_q};
            ram_we    = 1'b1;
            ram_wdata = word_buf_q[7:0];
        end
    end

    // DDR3 Mailbox request generator (always restricted to 0x1FF0_0000..0x1FF0_FFFF)
    logic [12:0] mb_word_off;
    logic [2:0]  mb_wsel_c;
    logic [15:0] mb_wlo_c;
    always_comb begin
        ddr3_req    = DDR3_REQ_IDLE;
        mb_word_off = 13'd0;
        mb_wsel_c   = 3'd0;
        mb_wlo_c    = 16'd0;
        if (!mb_ddr_wait_q) begin
            case (mb_st_q)
                MB_INIT_RD_MAG: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd0;
                end
                MB_INIT_RD_GEN: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd1;
                end
                MB_INIT_CLR_MAG: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = 13'd0;
                end
                MB_INIT_WR_HDR: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = {10'd0, mb_hdr_idx_q};
                    if (mb_hdr_idx_q == 3'd1)      begin mb_wsel_c = 3'd4; mb_wlo_c = mb_gen_q; end
                    else if (mb_hdr_idx_q == 3'd6) mb_wsel_c = 3'd2;
                end
                MB_INIT_WR_MAG: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = 13'd0;
                    mb_wsel_c = 3'd1;
                end
                MB_POLL_RXW: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd4;
                end
                MB_POLL_TXR: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd3;
                end
                MB_POLL_PMAC: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd7;
                end
                MB_WR_GMAC: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = 13'd6;
                    mb_wsel_c = 3'd2;
                end
                MB_TX_CHK_RPTR: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0; mb_word_off = 13'd3;
                end
                MB_TX_WR_LEN: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1;
                    mb_word_off    = MB_TX_RING_OFF + {2'd0, tx_wptr_q, 8'd0};
                    mb_wsel_c      = 3'd4; mb_wlo_c = {5'd0, xfer_len_q};
                end
                MB_TX_WR_WORD: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1;
                    mb_word_off    = MB_TX_RING_OFF + {2'd0, tx_wptr_q, slot_word_q};
                    mb_wsel_c      = 3'd3;
                end
                MB_TX_WR_WPTR: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = 13'd2;
                    mb_wsel_c      = 3'd4; mb_wlo_c = {13'd0, tx_wptr_q};
                end
                MB_RX_RD_LEN: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0;
                    mb_word_off    = MB_RX_RING_OFF + {1'd0, rx_rptr_q, 8'd0};
                end
                MB_RX_RD_WORD: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b0;
                    mb_word_off    = MB_RX_RING_OFF + {1'd0, rx_rptr_q, slot_word_q};
                end
                MB_RX_WR_RPTR: begin
                    ddr3_req.valid = 1'b1; ddr3_req.we = 1'b1; mb_word_off = 13'd5;
                    mb_wsel_c      = 3'd4; mb_wlo_c = {12'd0, rx_rptr_q};
                end
                default: ;
            endcase
        end
        case (mb_wsel_c)
            3'd1:    ddr3_req.wdata = ENET_MAGIC;
            3'd2:    ddr3_req.wdata = guest_mac_word;
            3'd3:    ddr3_req.wdata = word_buf_q;
            3'd4:    ddr3_req.wdata = {48'd0, mb_wlo_c};
            default: ddr3_req.wdata = 64'd0;
        endcase
        ddr3_req.addr     = {DDR3_ENET_BASE[28:13], mb_word_off};
        ddr3_req.be       = 8'hFF;
        ddr3_req.burstcnt = 8'd1;
    end

    // Sequential control
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            reg_init_q        <= 1'b1;
            reg_init_idx_q    <= 6'd0;
            reg_rd_rdy_q      <= 1'b0;
            pmac_wr_cnt_q     <= 3'd0;

            pci_io_en_q       <= 1'b0;
            bar0_q            <= 27'd0;
            int_line_q        <= 8'h00;

            cr_ps_q           <= 2'd0;
            cr_rd_q           <= 3'b100;
            cr_txp_q          <= 1'b0;
            cr_sta_q          <= 1'b0;
            cr_stp_q          <= 1'b1;

            pstart_q          <= 8'h46;
            pstop_q           <= 8'h80;
            bnry_q            <= 8'h46;
            tpsr_q            <= 8'h40;
            tbcr_q            <= 16'd0;
            tsr_q             <= 8'h00;
            isr_q             <= 8'h80; // RST set on power-on
            imr_q             <= 8'h00;
            rsar_q            <= 16'd0;
            rbcr_q            <= 16'd0;
            rcr_q             <= 8'h00;
            rsr_q             <= 8'h00;
            tcr_q             <= 8'h00;
            dcr_q             <= 8'h00;
            cntr2_q           <= 8'h00;
            curr_q            <= 8'h47;

            par_q[0]          <= 8'h00;
            par_q[1]          <= 8'hE0;
            par_q[2]          <= 8'h4C;
            par_q[3]          <= 8'h50;
            par_q[4]          <= 8'h35;
            par_q[5]          <= 8'h43;
            prom_mac_q        <= 48'h43_35_50_4C_E0_00;
            guest_par_wr_q    <= 1'b0;
            guest_mac_dirty_q <= 1'b0;
            rtc_seeded_q      <= 1'b0;

            eem_q             <= 2'b00;
            eecs_q            <= 1'b0;
            eesk_q            <= 1'b0;
            eedi_q            <= 1'b0;
            ee_rd_q           <= 1'b0;
            ee_cnt_q          <= 5'd0;
            ee_addr_q         <= 4'd0;

            pio_st_q          <= PIO_IDLE;
            pio_is_prom_q     <= 1'b0;
            pio_is_ram_q      <= 1'b0;
            pio_prom_a_q      <= 5'd0;

            mb_st_q           <= MB_INIT_RD_MAG;
            mb_ddr_wait_q     <= 1'b0;
            mb_old_magic_q    <= 1'b0;
            mb_gen_q          <= 16'd1;
            mb_hdr_idx_q      <= 3'd1;
            poll_cnt_q        <= 16'd255;
            pmac_ready_q      <= 1'b0;

            tx_wptr_q         <= 3'd0;
            tx_rptr_q         <= 3'd0;
            rx_wptr_q         <= 4'd0;
            rx_rptr_q         <= 4'd0;

            rx_from_lb_q      <= 1'b0;
            rx_bcast_ok_q     <= 1'b1;
            rx_ucast_ok_q     <= 1'b1;
            rx_is_mcbc_q      <= 1'b0;
            rx_ovw_q          <= 1'b0;
        end else begin
            // 0. Register shadow M10K reset sweep, host MAC sync & read-ready handshake
            if (!rtc_seeded_q && hps_rtc_valid && (!pmac_ready_q || (prom_mac_q[47:24] == 24'h43_35_50))) begin
                rtc_seeded_q <= 1'b1;
                prom_mac_q   <= {rtc_sfx_c, 24'h4C_E0_00};
                if (!guest_par_wr_q) begin
                    par_q[0]          <= 8'h00;
                    par_q[1]          <= 8'hE0;
                    par_q[2]          <= 8'h4C;
                    par_q[3]          <= rtc_sfx_c[7:0];
                    par_q[4]          <= rtc_sfx_c[15:8];
                    par_q[5]          <= rtc_sfx_c[23:16];
                    pmac_wr_cnt_q     <= 3'd1;
                    guest_mac_dirty_q <= 1'b1;
                end
            end
            if (reg_init_q) begin
                if (reg_init_idx_q == 6'd63) reg_init_q     <= 1'b0;
                else                         reg_init_idx_q <= reg_init_idx_q + 6'd1;
            end
            if ((pmac_wr_cnt_q != 3'd0) && !reg_init_q && !(reg_wr_strobe && reg_wr_shadow_en) && !reg_rd_rdy_q) begin
                if (pmac_wr_cnt_q == 3'd6) pmac_wr_cnt_q <= 3'd0;
                else                       pmac_wr_cnt_q <= pmac_wr_cnt_q + 3'd1;
            end
            if (reg_rd_rdy_q) begin
                if (pci_ce || !reg_rd_req) reg_rd_rdy_q <= 1'b0;
            end else if (reg_rd_req && !reg_init_q && !(reg_wr_strobe && reg_wr_shadow_en) &&
                         (pmac_wr_cnt_q == 3'd0) && !mar_rd_req) begin
                reg_rd_rdy_q <= 1'b1;
            end

            // 1. PCI Config Space writes
            if (pci_ce && pci_cfg_hit && pci_m2t.we) begin
                case (pci_m2t.addr[7:2])
                    6'h01: begin
                        if (pci_m2t.be[0]) pci_io_en_q <= pci_m2t.wdata[0];
                    end
                    6'h04: begin
                        if (pci_m2t.be[0]) bar0_q[2:0]   <= pci_m2t.wdata[7:5];
                        if (pci_m2t.be[1]) bar0_q[10:3]  <= pci_m2t.wdata[15:8];
                        if (pci_m2t.be[2]) bar0_q[18:11] <= pci_m2t.wdata[23:16];
                        if (pci_m2t.be[3]) bar0_q[26:19] <= pci_m2t.wdata[31:24];
                    end
                    6'h0F: begin
                        if (pci_m2t.be[0]) int_line_q <= pci_m2t.wdata[7:0];
                    end
                    default: ;
                endcase
            end

            // 2. DP8390 / RTL8029AS Register & Reset Port Accesses (PCI BAR0 + optional ISA 0x300)
            if (pci_ce && bus_reg_hit && !is_rdma) begin
                if (is_reset) begin
                    if (!bus_we) begin
                        cr_stp_q       <= 1'b1;
                        cr_sta_q       <= 1'b0;
                        cr_txp_q       <= 1'b0;
                        cr_rd_q        <= 3'b100;
                        isr_q          <= 8'h80;
                        pmac_ready_q   <= 1'b0;
                        guest_par_wr_q <= 1'b0;
                    end
                end else if (bus_we) begin
                    if (reg_off[3:0] == 4'h0) begin
                        cr_ps_q <= wbyte0[7:6];
                        cr_rd_q <= wbyte0[5:3];
                        if (wbyte0[0]) begin
                            cr_stp_q <= 1'b1;
                            cr_sta_q <= 1'b0;
                            cr_txp_q <= 1'b0;
                            isr_q[7] <= 1'b1;
                        end else if (wbyte0[1]) begin
                            cr_stp_q <= 1'b0;
                            cr_sta_q <= 1'b1;
                            isr_q[7] <= 1'b0;
                            if (wbyte0[2]) cr_txp_q <= 1'b1;
                        end else if (wbyte0[2] && cr_sta_q && !cr_stp_q) begin
                            cr_txp_q <= 1'b1;
                        end
                    end else begin
                        case (cr_ps_q)
                            2'd0: begin
                                case (reg_off[3:0])
                                    4'h1: pstart_q    <= wbyte0;
                                    4'h2: pstop_q     <= wbyte0;
                                    4'h3: bnry_q      <= wbyte0;
                                    4'h4: tpsr_q      <= wbyte0;
                                    4'h5: tbcr_q[7:0] <= wbyte0;
                                    4'h6: tbcr_q[15:8]<= wbyte0;
                                    4'h7: isr_q[6:0]  <= isr_q[6:0] & ~wbyte0[6:0]; // W1C (bit 7 RO)
                                    4'h8: rsar_q[7:0] <= wbyte0;
                                    4'h9: rsar_q[15:8]<= wbyte0;
                                    4'hA: rbcr_q[7:0] <= wbyte0;
                                    4'hB: rbcr_q[15:8]<= wbyte0;
                                    4'hC: begin
                                        rcr_q             <= wbyte0;
                                        guest_mac_dirty_q <= 1'b1;
                                    end
                                    4'hD: tcr_q       <= wbyte0;
                                    4'hE: dcr_q       <= wbyte0;
                                    4'hF: imr_q       <= {1'b0, wbyte0[6:0]};
                                    default: ;
                                endcase
                            end
                            2'd1: begin
                                case (reg_off[3:0])
                                    4'h1: begin par_q[0] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h2: begin par_q[1] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h3: begin par_q[2] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h4: begin par_q[3] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h5: begin par_q[4] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h6: begin par_q[5] <= wbyte0; guest_par_wr_q <= 1'b1; guest_mac_dirty_q <= 1'b1; end
                                    4'h7: curr_q <= wbyte0;
                                    default: ;
                                endcase
                            end
                            2'd3: begin
                                if (reg_off[3:0] == 4'h1) begin
                                    if (wbyte0[7:6] == 2'b01) begin
                                        eem_q          <= 2'b00;
                                        eecs_q         <= 1'b0;
                                        eesk_q         <= 1'b0;
                                        eedi_q         <= 1'b0;
                                        ee_rd_q        <= 1'b0;
                                        ee_cnt_q       <= 5'd0;
                                        pmac_ready_q   <= 1'b0;
                                        guest_par_wr_q <= 1'b0;
                                    end else begin
                                        eem_q  <= wbyte0[7:6];
                                        eecs_q <= wbyte0[3];
                                        eesk_q <= wbyte0[2];
                                        eedi_q <= wbyte0[1];
                                        if ((wbyte0[7:6] != 2'b10) || !wbyte0[3]) begin
                                            ee_rd_q   <= 1'b0;
                                            ee_cnt_q  <= 5'd0;
                                            ee_addr_q <= 4'd0;
                                        end else if (!eesk_q && wbyte0[2]) begin
                                            if (ee_cnt_q == 5'd0) begin
                                                if (wbyte0[1]) begin
                                                    ee_cnt_q <= 5'd1;
                                                    ee_rd_q  <= 1'b1;
                                                end
                                            end else begin
                                                if (ee_cnt_q == 5'd1)
                                                    ee_rd_q <= ee_rd_q & wbyte0[1];
                                                else if ((ee_cnt_q >= 5'd2) && (ee_cnt_q <= 5'd4))
                                                    ee_rd_q <= ee_rd_q & ~wbyte0[1];
                                                else if ((ee_cnt_q >= 5'd5) && (ee_cnt_q <= 5'd8))
                                                    ee_addr_q <= {ee_addr_q[2:0], wbyte0[1]};
                                                if (ee_cnt_q != 5'd26)
                                                    ee_cnt_q <= ee_cnt_q + 5'd1;
                                            end
                                        end
                                    end
                                end
                            end
                            default: ;
                        endcase
                    end
                end else begin
                    // Page 0 read-clear tally counter (CNTR2)
                    if ((cr_ps_q == 2'd0) && (reg_off[3:0] == 4'hF) && reg_rd_rdy_q) begin
                        cntr2_q <= 8'h00;
                    end
                end
            end

            // 3. PIO Remote-DMA Data Port (+0x10..+0x17) byte stepper
            if ((pio_st_q == PIO_RD_ADDR) || (pio_st_q == PIO_WR_STEP)) begin
                automatic logic [15:0] pio_step = (dcr_q[0] && (pio_last_q == 2'd0)) ? 16'd2 : 16'd1;
                rsar_q <= rsar_q + pio_step;
                if (rbcr_q != 16'd0) begin
                    if (rbcr_q <= pio_step) begin
                        rbcr_q   <= 16'd0;
                        isr_q[6] <= 1'b1; // RDC
                        cr_rd_q  <= 3'b100;
                    end else begin
                        rbcr_q <= rbcr_q - pio_step;
                    end
                end
            end

            case (pio_st_q)
                PIO_IDLE: begin
                    if (bus_reg_hit && is_rdma) begin
                        pio_idx_q <= 2'd0;
                        pio_be_q  <= bus_be;
                        if (bus_be == 4'b1111) begin
                            pio_last_q <= 2'd3;
                            pio_buf_q  <= bus_wdata;
                        end else if (bus_be == 4'b0011) begin
                            pio_last_q <= 2'd1;
                            pio_buf_q  <= {16'd0, bus_wdata[15:0]};
                        end else if (bus_be == 4'b0110) begin
                            pio_last_q <= 2'd1;
                            pio_buf_q  <= {16'd0, bus_wdata[23:8]};
                        end else if (bus_be == 4'b1100) begin
                            pio_last_q <= 2'd1;
                            pio_buf_q  <= {16'd0, bus_wdata[31:16]};
                        end else begin
                            pio_last_q <= 2'd0;
                            pio_buf_q  <= {24'd0, wbyte0};
                        end
                        pio_st_q <= bus_we ? PIO_WR_STEP : PIO_RD_ADDR;
                    end
                end

                PIO_RD_ADDR: begin
                    pio_is_prom_q <= (rsar_q[15:5] == 11'd0);
                    pio_is_ram_q  <= (rsar_q[15:14] == 2'b01);
                    pio_prom_a_q  <= rsar_q[4:0];
                    pio_st_q      <= PIO_RD_CAP;
                end

                PIO_RD_CAP: begin
                    automatic logic [7:0] rd_b = pio_is_prom_q ? prom_read_byte(pio_prom_a_q, prom_mac_q) :
                                                 pio_is_ram_q  ? ram_rdata_q : 8'hFF;
                    pio_buf_q[pio_idx_q * 8 +: 8] <= rd_b;
                    if (pio_idx_q == pio_last_q) begin
                        pio_st_q <= PIO_DONE;
                    end else begin
                        pio_idx_q <= pio_idx_q + 2'd1;
                        pio_st_q  <= PIO_RD_ADDR;
                    end
                end

                PIO_WR_STEP: begin
                    pio_buf_q <= {8'h00, pio_buf_q[31:8]};
                    if (pio_idx_q == pio_last_q) begin
                        pio_st_q <= PIO_DONE;
                    end else begin
                        pio_idx_q <= pio_idx_q + 2'd1;
                    end
                end

                PIO_DONE: begin
                    if (pci_ce) pio_st_q <= PIO_IDLE;
                end

                default: pio_st_q <= PIO_IDLE;
            endcase

            // 4. Background Mailbox / TX / RX / Loopback FSM
            if ((!cr_stp_q || !pmac_ready_q) && (poll_cnt_q > 16'd255))
                poll_cnt_q <= 16'd255;
            else if (poll_cnt_q != 16'd0)
                poll_cnt_q <= poll_cnt_q - 16'd1;

            case (mb_st_q)
                MB_INIT_RD_MAG: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q  <= 1'b0;
                        mb_old_magic_q <= (ddr3_rsp.rdata == ENET_MAGIC);
                        mb_st_q        <= MB_INIT_RD_GEN;
                    end
                end

                MB_INIT_RD_GEN: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        mb_gen_q      <= (mb_old_magic_q && (ddr3_rsp.rdata[15:0] != 16'hFFFF))
                                       ? (ddr3_rsp.rdata[15:0] + 16'd1) : 16'd1;
                        mb_st_q       <= MB_INIT_CLR_MAG;
                    end
                end

                MB_INIT_CLR_MAG: begin
                    if (ddr3_rsp.ready) begin
                        mb_hdr_idx_q <= 3'd1;
                        mb_st_q      <= MB_INIT_WR_HDR;
                    end
                end

                MB_INIT_WR_HDR: begin
                    if (ddr3_rsp.ready) begin
                        if (mb_hdr_idx_q == 3'd6) mb_st_q <= MB_INIT_WR_MAG;
                        else                      mb_hdr_idx_q <= mb_hdr_idx_q + 3'd1;
                    end
                end

                MB_INIT_WR_MAG: begin
                    if (ddr3_rsp.ready) begin
                        guest_mac_dirty_q <= 1'b0;
                        mb_st_q           <= MB_POLL_PMAC;
                    end
                end

                MB_POLL_RXW: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        rx_wptr_q     <= ddr3_rsp.rdata[3:0];
                        mb_st_q       <= MB_POLL_TXR;
                    end
                end

                MB_POLL_TXR: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        tx_rptr_q     <= ddr3_rsp.rdata[2:0];
                        mb_st_q       <= MB_POLL_PMAC;
                    end
                end

                MB_POLL_PMAC: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        if (ddr3_rsp.rdata[63]) begin
                            pmac_ready_q <= 1'b1;
                            if (!((ddr3_rsp.rdata[47:24] == 24'h43_35_50) && rtc_seeded_q)) begin
                                prom_mac_q <= ddr3_rsp.rdata[47:0];
                                if (!guest_par_wr_q) begin
                                    par_q[0]      <= ddr3_rsp.rdata[7:0];
                                    par_q[1]      <= ddr3_rsp.rdata[15:8];
                                    par_q[2]      <= ddr3_rsp.rdata[23:16];
                                    par_q[3]      <= ddr3_rsp.rdata[31:24];
                                    par_q[4]      <= ddr3_rsp.rdata[39:32];
                                    par_q[5]      <= ddr3_rsp.rdata[47:40];
                                    pmac_wr_cnt_q <= 3'd1;
                                end
                            end
                            if (!guest_par_wr_q && !pmac_ready_q)
                                guest_mac_dirty_q <= 1'b1;
                        end
                        poll_cnt_q <= (cr_stp_q && (pmac_ready_q || ddr3_rsp.rdata[63])) ? 16'd65535 : 16'd255;
                        mb_st_q    <= MB_IDLE;
                    end
                end

                MB_IDLE: begin
                    if (guest_mac_dirty_q) begin
                        mb_st_q <= MB_WR_GMAC;
                    end else if (cr_sta_q && !cr_stp_q && cr_txp_q) begin
                        automatic logic [10:0] raw_len = (tbcr_q > 16'd1518) ? 11'd1518 :
                                                         (tbcr_q < 16'd14)   ? 11'd60   : tbcr_q[10:0];
                        xfer_len_q <= raw_len;
                        xfer_pos_q <= 11'd0;
                        if (tcr_q[2:1] != 2'b00) begin
                            // Internal/NIC loopback directly from TPSR into RX ring
                            rx_from_lb_q  <= 1'b1;
                            rx_flt_step_q <= 6'd0;
                            mb_st_q       <= MB_LB_RD_MAC;
                        end else begin
                            rx_from_lb_q <= 1'b0;
                            if ((tx_wptr_q + 3'd1) == tx_rptr_q) begin
                                mb_st_q <= MB_TX_CHK_RPTR;
                            end else begin
                                mb_st_q <= MB_TX_WR_LEN;
                            end
                        end
                    end else if (cr_sta_q && !cr_stp_q && (rx_wptr_q != rx_rptr_q)) begin
                        rx_from_lb_q <= 1'b0;
                        mb_st_q      <= MB_RX_RD_LEN;
                    end else if (poll_cnt_q == 16'd0) begin
                        mb_st_q <= MB_POLL_RXW;
                    end
                end

                MB_WR_GMAC: begin
                    if (ddr3_rsp.ready) begin
                        guest_mac_dirty_q <= 1'b0;
                        mb_st_q           <= MB_IDLE;
                    end
                end

                MB_TX_CHK_RPTR: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        tx_rptr_q     <= ddr3_rsp.rdata[2:0];
                        if ((tx_wptr_q + 3'd1) != ddr3_rsp.rdata[2:0]) mb_st_q <= MB_TX_WR_LEN;
                        else                                           mb_st_q <= MB_IDLE;
                    end
                end

                MB_TX_WR_LEN: begin
                    if (ddr3_rsp.ready) begin
                        slot_word_q <= 8'd1;
                        word_byte_q <= 3'd0;
                        xfer_pos_q  <= 11'd0;
                        mb_st_q     <= MB_TX_RD_RAM;
                    end
                end

                MB_TX_RD_RAM: begin
                    if (!pio_busy) mb_st_q <= MB_TX_CAP_RAM;
                end

                MB_TX_CAP_RAM: begin
                    automatic logic have_tx_byte = (xfer_pos_q < xfer_len_q);
                    word_buf_q <= {(have_tx_byte ? ram_rdata_q : 8'h00), word_buf_q[63:8]};
                    if (have_tx_byte) xfer_pos_q <= xfer_pos_q + 11'd1;
                    if (word_byte_q == 3'd7) begin
                        word_byte_q <= 3'd0;
                        mb_st_q     <= MB_TX_WR_WORD;
                    end else begin
                        word_byte_q <= word_byte_q + 3'd1;
                        if ((xfer_pos_q + 11'd1) < xfer_len_q)
                            mb_st_q <= MB_TX_RD_RAM;
                    end
                end

                MB_TX_WR_WORD: begin
                    if (ddr3_rsp.ready) begin
                        if (xfer_pos_q >= xfer_len_q) begin
                            tx_wptr_q <= tx_wptr_q + 3'd1;
                            mb_st_q   <= MB_TX_WR_WPTR;
                        end else begin
                            slot_word_q <= slot_word_q + 8'd1;
                            mb_st_q     <= MB_TX_RD_RAM;
                        end
                    end
                end

                MB_TX_WR_WPTR: begin
                    if (ddr3_rsp.ready) begin
                        tsr_q    <= 8'h01; // PTX
                        isr_q[1] <= 1'b1;  // PTX
                        cr_txp_q <= 1'b0;
                        mb_st_q  <= MB_IDLE;
                    end
                end

                // Loopback: read 6 dest MAC bytes into word_buf_q[47:0], then share MB_RX_FILTER
                MB_LB_RD_MAC: begin
                    if (!pio_busy) mb_st_q <= MB_LB_CAP_MAC;
                end

                MB_LB_CAP_MAC: begin
                    word_buf_q <= {(rx_flt_step_q < 6'd6 ? ram_rdata_q : 8'h00), word_buf_q[63:8]};
                    if (rx_flt_step_q < 6'd6) xfer_pos_q <= xfer_pos_q + 11'd1;
                    if (rx_flt_step_q == 6'd7) begin
                        automatic logic [11:0] lb_len_rnd = rx_ring_bytes[11:0] + 12'd255;
                        rx_crc_q       <= 32'hFFFF_FFFF;
                        rx_bcast_ok_q  <= 1'b1;
                        rx_ucast_ok_q  <= 1'b1;
                        rx_flt_step_q  <= 6'd0;
                        rx_next_page_q <= curr_q;
                        rx_ovw_q       <= !rx_ring_valid;
                        rx_pages_rem_q <= lb_len_rnd[11:8];
                        mb_st_q        <= MB_RX_FILTER;
                    end else begin
                        rx_flt_step_q <= rx_flt_step_q + 6'd1;
                        if (rx_flt_step_q < 6'd5) mb_st_q <= MB_LB_RD_MAC;
                    end
                end

                // DDR3 RX slot read
                MB_RX_RD_LEN: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        if ((ddr3_rsp.rdata[15:0] < 16'd14) || (ddr3_rsp.rdata[15:0] > 16'd1536)) begin
                            rx_rptr_q <= rx_rptr_q + 4'd1;
                            mb_st_q   <= MB_RX_WR_RPTR;
                        end else begin
                            xfer_len_q  <= ddr3_rsp.rdata[10:0];
                            xfer_pos_q  <= 11'd0;
                            slot_word_q <= 8'd1;
                            mb_st_q     <= MB_RX_RD_WORD;
                        end
                    end
                end

                MB_RX_RD_WORD: begin
                    if (!mb_ddr_wait_q) begin
                        if (ddr3_rsp.ready) mb_ddr_wait_q <= 1'b1;
                    end else if (ddr3_rsp.rvalid) begin
                        mb_ddr_wait_q <= 1'b0;
                        word_buf_q    <= ddr3_rsp.rdata;
                        word_byte_q   <= 3'd0;
                        if (slot_word_q == 8'd1) begin
                            automatic logic [11:0] rx_len_rnd = rx_ring_bytes[11:0] + 12'd255;
                            rx_crc_q       <= 32'hFFFF_FFFF;
                            rx_bcast_ok_q  <= 1'b1;
                            rx_ucast_ok_q  <= 1'b1;
                            rx_flt_step_q  <= 6'd0;
                            rx_next_page_q <= curr_q;
                            rx_ovw_q       <= !rx_ring_valid;
                            rx_pages_rem_q <= rx_len_rnd[11:8];
                            mb_st_q        <= MB_RX_FILTER;
                        end else begin
                            mb_st_q <= MB_RX_WR_RAM;
                        end
                    end
                end

                // Bit-serial 48-cycle IEEE 802.3 CRC-32 multicast hash + MAC check on word_buf_q[47:0] + MAR lookup
                MB_RX_FILTER: begin
                    if (rx_flt_step_q < 6'd48) begin
                        automatic logic par_bit = par_q[rx_flt_step_q[5:3]][rx_flt_step_q[2:0]];
                        if (rx_crc_q[31] ^ word_buf_q[0])
                            rx_crc_q <= {rx_crc_q[30:0], 1'b0} ^ 32'h04C1_1DB7;
                        else
                            rx_crc_q <= {rx_crc_q[30:0], 1'b0};
                        if (!word_buf_q[0])           rx_bcast_ok_q <= 1'b0;
                        if (word_buf_q[0] != par_bit) rx_ucast_ok_q <= 1'b0;
                        word_buf_q[47:0] <= {word_buf_q[0], word_buf_q[47:1]};
                        if (rx_pages_rem_q != 4'd0) begin
                            rx_next_page_q <= ring_inc_next_c;
                            if (ring_inc_next_c == bnry_q) rx_ovw_q <= 1'b1;
                            rx_pages_rem_q <= rx_pages_rem_q - 4'd1;
                        end
                        rx_flt_step_q <= rx_flt_step_q + 6'd1;
                    end else if (rx_flt_step_q == 6'd48) begin
                        if (!reg_init_q && !(reg_wr_strobe && reg_wr_shadow_en) &&
                            (pmac_wr_cnt_q == 3'd0) && !reg_rd_rdy_q) begin
                            rx_flt_step_q <= 6'd49;
                        end
                    end else begin
                        automatic logic is_bcast = rx_bcast_ok_q;
                        automatic logic is_mcast = word_buf_q[0] && !rx_bcast_ok_q;
                        automatic logic is_ucast = !word_buf_q[0] && rx_ucast_ok_q;
                        automatic logic mar_hit  = reg_ram_q[rx_crc_q[28:26]];
                        automatic logic filt_ok  = !rcr_q[5] && (
                            rcr_q[4] ||
                            is_ucast ||
                            (is_bcast && rcr_q[2]) ||
                            (is_mcast && rcr_q[3] && mar_hit)
                        );

                        rx_is_mcbc_q   <= is_bcast || is_mcast;
                        rx_ring_page_q <= curr_q;
                        rx_ring_off_q  <= 8'd4;
                        rx_hdr_idx_q   <= 2'd0;

                        if (filt_ok && !rx_ovw_q) begin
                            mb_st_q <= MB_RX_WR_HDR;
                        end else begin
                            if (filt_ok && rx_ovw_q) begin
                                isr_q[4] <= 1'b1; // OVW
                                rsr_q[4] <= 1'b1; // MPA
                                if (cntr2_q != 8'hFF) cntr2_q <= cntr2_q + 8'd1;
                                if (cntr2_q == 8'h7F) isr_q[5] <= 1'b1; // CNT
                            end
                            if (rx_from_lb_q) begin
                                tsr_q    <= 8'h01;
                                isr_q[1] <= 1'b1;
                                cr_txp_q <= 1'b0;
                                mb_st_q  <= MB_IDLE;
                            end else begin
                                rx_rptr_q <= rx_rptr_q + 4'd1;
                                mb_st_q   <= MB_RX_WR_RPTR;
                            end
                        end
                    end
                end

                MB_RX_WR_HDR: begin
                    if (!pio_busy) begin
                        if (rx_hdr_idx_q == 2'd3) begin
                            xfer_pos_q <= 11'd0;
                            mb_st_q    <= rx_from_lb_q ? MB_LB_RD_BYTE : MB_RX_WR_RAM;
                        end else begin
                            rx_hdr_idx_q <= rx_hdr_idx_q + 2'd1;
                        end
                    end
                end

                MB_RX_WR_RAM: begin
                    if (!pio_busy) begin
                        word_buf_q <= {8'h00, word_buf_q[63:8]};
                        if (rx_ring_off_q == 8'hFF) begin
                            rx_ring_off_q  <= 8'h00;
                            rx_ring_page_q <= ring_inc_next_c;
                        end else begin
                            rx_ring_off_q <= rx_ring_off_q + 8'd1;
                        end

                        if ((xfer_pos_q + 11'd1) >= xfer_len_q) begin
                            curr_q    <= rx_next_page_q;
                            rsr_q     <= rx_rsr_val;
                            isr_q[0]  <= 1'b1; // PRX
                            rx_rptr_q <= rx_rptr_q + 4'd1;
                            mb_st_q   <= MB_RX_WR_RPTR;
                        end else if (word_byte_q == 3'd7) begin
                            xfer_pos_q  <= xfer_pos_q + 11'd1;
                            slot_word_q <= slot_word_q + 8'd1;
                            mb_st_q     <= MB_RX_RD_WORD;
                        end else begin
                            xfer_pos_q  <= xfer_pos_q + 11'd1;
                            word_byte_q <= word_byte_q + 3'd1;
                        end
                    end
                end

                MB_RX_WR_RPTR: begin
                    if (ddr3_rsp.ready) mb_st_q <= MB_IDLE;
                end

                MB_LB_RD_BYTE: begin
                    if (!pio_busy) mb_st_q <= MB_LB_CAP_BYTE;
                end

                MB_LB_CAP_BYTE: begin
                    word_buf_q[7:0] <= ram_rdata_q;
                    mb_st_q         <= MB_LB_WR_BYTE;
                end

                MB_LB_WR_BYTE: begin
                    if (!pio_busy) begin
                        if (rx_ring_off_q == 8'hFF) begin
                            rx_ring_off_q  <= 8'h00;
                            rx_ring_page_q <= ring_inc_next_c;
                        end else begin
                            rx_ring_off_q <= rx_ring_off_q + 8'd1;
                        end

                        if ((xfer_pos_q + 11'd1) >= xfer_len_q) begin
                            curr_q   <= rx_next_page_q;
                            rsr_q    <= rx_rsr_val;
                            tsr_q    <= 8'h01; // PTX
                            isr_q[0] <= 1'b1;  // PRX
                            isr_q[1] <= 1'b1;  // PTX
                            cr_txp_q <= 1'b0;
                            mb_st_q  <= MB_IDLE;
                        end else begin
                            xfer_pos_q <= xfer_pos_q + 11'd1;
                            mb_st_q    <= MB_LB_RD_BYTE;
                        end
                    end
                end

                default: mb_st_q <= MB_IDLE;
            endcase
        end
    end

endmodule
