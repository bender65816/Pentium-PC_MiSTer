# Pentium-PC_MiSTer Architecture Reference

## 1. System Overview

`Pentium-PC_MiSTer` is a clean-sheet SystemVerilog implementation of a 1997 Socket 7 ATX PC platform targeting the DE10-Nano Cyclone V SE (`5CSEBA6U23I7`) on verbatim `Template_MiSTer` (`sys/*`). A single parameterized RTL hierarchy (`rtl/pentium_pc_top.sv`) compiles into three release Quartus revisions:

- **`PentiumPC`** (`ENABLE_AWE32=1`, `DOS_ULTIMATE=0`): Workstation AWE32 + Matrox `MGA-2064W` + `RTL8029AS`.
- **`PentiumPC_GUS`** (`PENTIUM_SOUND_GUS=1` -> `ENABLE_GUS=1`, `DOS_ULTIMATE=0`): Workstation Gravis UltraSound `GF1` + `SB16` + Matrox `MGA-2064W` + `RTL8029AS`.
- **`PentiumPC_ET6000`** (`PENTIUM_VIDEO_ET6000=1` -> `ENABLE_ET6000=1`, `DOS_ULTIMATE=1`, `ENABLE_NIC=1`, `DIRECT_L2_DDR3=1`): DOS Performance Edition with Tseng Labs `ET6000` PCI graphics in dedicated `108.0 MHz` external GPIO SDRAM, `SB16 + OPL3` PnP (`CTL0028` / `CTL0001`), multi-track ATAPI Red Book CD-DA, `RTL8029AS` PCI + optional ISA `0x300` `NE2000`, expanded `32 KB` L1 caches + `1024`-entry BTB, retimed `M2A/M2B` + 5-DSP x87/MMX pipeline, L2 next-line prefetcher, and direct zero-arbiter `L2 -> DDR3` memory attachment.

### Core Subsystems
- **CPU (`P1A` + `P1B`)**: Intel Pentium MMX (`P55C`, Family 5 Model 4 Stepping 3, `CPUID = 0x0000_0543`, `EDX = 0x0080_01BF`), in-order single-issue pipeline (`F1 -> F2 -> D1 -> D2 -> A1 -> M1 -> EX -> WB`, plus `M2A -> M2B` split memory/execute retiming stage and Bresenham `CPU Throttle` NCO when `DOS_ULTIMATE=1`), `16 KB` 4-way L1I + `16 KB` 4-way VIPT WB L1D + `512`-entry BTB (`32 KB` L1I + `32 KB` PIPT-tracked WB L1D + `1024`-entry BTB when `DOS_ULTIMATE=1`), `16`-entry MLAB RAS, `32`-entry ITLB + `64`-entry 4-way DTLB (`4 KB` & `4 MB` `CR4.PSE`), full `SMM` (`Rev 0x0002_0000`, `SMBASE`, `RSM`), true 80-bit x87 FPU (`0-cycle FXCH`), and 64-bit MMX SIMD (`57` opcodes; 5-DSP pipelined x87/MMX datapath when `DOS_ULTIMATE=1`).
- **L2 Cache (`P1A`)**: `256 KB` (`parameter int L2_SIZE_KB = 256`) 4-way set-associative 64-bit unified write-back on-chip M10K cache (`32-byte` lines, 4-beat 64-bit DDR3 bursts, coherent hierarchical L1D -> L2 DMA snoop sequencer, plus hardware next-line stream prefetcher when `DOS_ULTIMATE=1`).
- **Chipset (`P1C`)**: Intel `82439TX` ("430TX", `00:00.0`, `8086:7100` with default `8086:1237` strap) + Intel `82371AB` (`PIIX4`, `00:01.0..3`: PCI-ISA bridge, `PIRQ[A:D]#`, dual `8259A`+`ELCR`, `8254` PIT, dual `8237A` DMA, `MC146818A` 256B RTC/CMOS, `APMC` `0xB2`->`SMI#`, dual UDMA/33 `SFF-8038i` Bus-Master IDE/ATAPI, UHCI stub, ACPI `3.579545 MHz` `PMTMR` + SMBus SPD ROM, plus `1.0 cyc/beat` 64-bit host-bus -> `ET6000` BAR0 LFB / `0xA0000` fastpath when `DOS_ULTIMATE=1`).
- **Super I/O & Legacy ISA (`P1D`)**: Winbond `W83977TF` (`0x3F0/0x3F1` PnP `LDN`, `82077AA` dual FDC, IEEE-1284 `LPT1`, dual `16550A` UARTs, `8042` KBC with PS/2 wire-rate inter-byte `OBF` holdoff + ImPS/2 4-byte wheel), bidirectional 31,250-baud Intelligent-mode + UART-mode `MPU-401` (`0x330`, `MFBEN` `IOCHK#->NMI`, routed to `hps_io` `MidiLink` when `uart_mode == 3` and to `sys/mt32pi.sv` on `USER_IO`), dual gameport (`0x201`), `LM78` stub (`0x295/0x296`), CD-DA FIFO.
- **PCI Graphics (`P1E` / `ET6000`)**:
  - Matrox builds (`ENABLE_ET6000=0`): Matrox Millennium `MGA-2064W` (`00:09.0`, `102B:0519`, `8 MB` WRAM in HPS DDR3) + TI `TVP3026` 220 MHz RAMDAC (`8/15/16/packed-24/32bpp`, `64x64x2` HW cursor, `STORM` 64-bit 2D + untextured 3D Gouraud/Z-buffer engine).
  - `PentiumPC_ET6000` (`ENABLE_ET6000=1`): Tseng Labs `ET6000` (`00:09.0`, `100C:3208`, `4 MB` MDRAM in dedicated `108.0 MHz` 4-bank 64-byte interleaved GPIO SDRAM fronted by `et6000_mdram_ctrl`'s `12`-M10K MoSys MD908-style multi-bank cache/WC/scanout engine, `ACL` 2D ROP3/BitBLT/color-expansion/line accelerator, integrated `135 MHz` TrueColor CLKDAC, `64x64x2` HW sprite, and baked `16`-M10K LZSS-packed `32 KB` VBE 2.0 Option ROM unpacked at POR into SDRAM `0x40_0000..0x40_FFFF`).
- **PCI & ISA Networking (`P2B`, `ENABLE_NIC=1`)**: Realtek `RTL8029AS` (`00:0B.0`, `10EC:8029`, DP8390 core, `16 KB` M10K ring + `0x1FF0_0000` DDR3 ring mailbox) plus OSD-selectable legacy ISA `0x300..0x31F` `NE2000` alias across all 3 revisions (routed via lowest-priority single-beat chipset DDR3 port when `DIRECT_L2_DDR3=1`).
- **Audio (`P1F`)**: Creative Sound Blaster AWE32 PnP (`CTL0044`: `SB16 DSP v4.05`, `YMF262` OPL3, 32-voice `EMU8000` with `1 MB` ROM + `28 MB` RAM + `32 KB` FX tank in GPIO SDRAM) on `PentiumPC`, Gravis UltraSound Classic (`ICS GF1`, 32 voices, `1 MB` RAM in GPIO SDRAM) + `SB16` + `OPL3` on `PentiumPC_GUS`, and standalone `SB16 DSP v4.05` + `YMF262` OPL3 PnP (`CTL0028`, zero SDRAM ports) on `PentiumPC_ET6000`.

---

## 2. Clock Domains & `GCLK` Budget (10-Spine Limit, `5 / 6` PLLs)

| PLL / Source | Clock | Frequency | Revisions | Scope & Rules |
|---|---|---:|---|---|
| `sys_top` `pll_hdmi` | `clk_hdmi` | `148.54 MHz` | All | `ascal` HDMI output (`sys_top`) |
| `sys_top` `pll_audio` | `clk_audio` | `24.576 MHz` | All | I2S/SPDIF audio output (`sys_top`) |
| `sys_top` HPS/50M | `h2f_user0_clk`, `spi_sck` | `100 / 50 MHz` | All | HPS control & `hps_io` SPI (`DDRAM_CLK` driven by `clk_cpu`) |
| `emu|pll_sys_inst` | `clk_cpu` | `80.000 MHz` *(reconfig `80..100` / `80..120 MHz`)* | All | `P55C`, L1I/L1D, `256 KB` L2, `DDRAM_CLK`, `hps_io` (**1 GCLK**) |
| `emu|pll_vga_inst` | `clk_vga` | `108.000 MHz` | `PentiumPC`, `PentiumPC_GUS` | `TVP3026` CRTC pixel scanout engine (**1 GCLK**) |
| `emu|pll_aud_inst` | `clk_aud`, `clk_sdram`, `sdram_clk_pin` | `45.1584` / `90.3168 MHz` (`-2500 ps`) | `PentiumPC`, `PentiumPC_GUS` | `EMU8000`/`GF1`/`SB16`/`OPL3` + audio GPIO SDRAM (**2 GCLKs** + pad pin) |
| `emu|pll_vram_inst` | `clk_sdram`, `sdram_clk_pin`, `clk_vga`, `clk_sdram_cap` | `108.000 MHz` (`+4861 ps` pin, `0 ps` cap) | `PentiumPC_ET6000` | Unified 540 MHz VCO integer PLL for `ET6000` GPIO SDRAM, DDIO `SDRAM_CLK`, IOE DQ capture, and `ET6000` `clk_vga` scanout |
| `emu|pll_aud_inst` | `clk_aud` | `45.1584 MHz` | `PentiumPC_ET6000` | `SB16 DSP v4.05` + `YMF262` OPL3 (`ENABLE_SDRAM_CLK=0`, **1 GCLK**) |

### Synchronous `pci_ce` Rules (Zero Extra `GCLK`, Zero CDC)
- `430TX`, `PIIX4`, `MGA-2064W` / `ET6000` register & 2D/3D engines, `RTL8029AS`, and `W83977TF` all clock on `clk_cpu` gated by a single-cycle synchronous enable **`pci_ce`**.
- **2:1 mode** (`80 MHz -> 40.0 MHz`, `85 MHz -> 42.5 MHz`): `pci_ce` pulses every 2nd `clk_cpu` rising edge.
- **3:1 mode** (`>= 90 MHz -> 30.0..40.0 MHz`, or `Force 3:1` OSD): `pci_ce` pulses every 3rd `clk_cpu` rising edge.
- **Hard GCLK Rule**: Never promote any reset (`reset`, `cpu_rst`, `pci_rst`) or `pci_ce` to `GLOBAL_SIGNAL "GLOBAL CLOCK"`.

---

## 3. Physical Memory Maps

### 3.1 HPS Hard DDR3 Map (`DDRAM_*`, 64-Bit Avalon-MM, 29-Bit Word Address)

> **Hard Constraint**: `0x2000_0000..0x207F_FFFF` (`29'h0400_0000..29'h040F_FFFF`) is reserved by `sys_top` `ascal`. Never access this range.

| Byte Range | 64-Bit Word Base (`[28:0]`) | Size | Active Revisions | Allocation |
|---|---|---:|---|---|
| `0x1FF0_0000..0x1FF0_FFFF` | `29'h03FE_0000` | `64 KB` | All 3 revisions | `RTL8029AS` / ISA `NE2000` Ethernet ring mailbox (`"PPCETH01"`) |
| `0x2000_0000..0x207F_FFFF` | `29'h0400_0000` | `8 MB` | Reserved | **FORBIDDEN** (`ascal` HDMI framebuffer) |
| `0x2400_0000..0x247F_FFFF` | `29'h0480_0000` | `8 MB` | Matrox builds | Matrox `MGA-2064W` unified WRAM (VGA + LFB) |
| `0x2480_0000..0x2483_FFFF` | `29'h0490_0000` | `256 KB` | All 3 revisions | System BIOS JEDEC Flash (baked-in `29`-M10K `64 KB` Socket 7 SeaBIOS POR unpacker in `0xF0000..0xFFFFF`, automatically overridden when a `128 KB` or `256 KB` `boot0.rom` downloads on `ioctl_index 0x00`) |
| `0x2484_0000..0x2484_FFFF` | `29'h0490_8000` | `64 KB` | Matrox builds | Matrox VBE 2.0 Option ROM (`boot1.rom`, `ioctl_index 0x40`) |
| `0x3000_0000..0x3FFF_FFFF` | `29'h0600_0000` | `256 MB` | All 3 revisions | Socket 7 Main DRAM (`0x0000_0000..0x0FFF_FFFF`, `PAM`, `SMRAM`, plus uncacheable `0x000CE000..0x000CFFFF` -> `0x300CE000..0x300CFFFF` `MISTERFS` shared-folder mailbox when OSD `Shared Folder` is `On`; direct zero-arbiter `L2 -> DDR3` path on `PentiumPC_ET6000`) |

### 3.2 External GPIO SDR SDRAM Map — Workstation Builds (`PentiumPC`, `PentiumPC_GUS`, `16-Bit` @ `90.3168 MHz`)

| Byte Range | 16-Bit Word Base | Size | Allocation |
|---|---|---:|---|
| `0x0000_0000..0x003F_FFFF` | `26'h000_0000` | `4 MB` (`1 MB` active) | `EMU8000` GM ROM (`boot2.rom`, `ioctl_index 0x80`) |
| `0x0040_0000..0x01FF_FFBF` | `26'h020_0000` | `28 MB` | `EMU8000` SIMM Sample DRAM |
| `0x0200_0000..0x0200_FFFF` | `26'h100_0000` | `64 KB` (`32 KB` active) | `EMU8000` 24-bit FX delay tank |
| `0x0210_0000..0x021F_FFFF` | `26'h108_0000` | `1 MB` | Gravis UltraSound `GF1` Sample DRAM (`4 x 256 KB`) |

### 3.3 External GPIO SDR SDRAM Map — `PentiumPC_ET6000` (`16-Bit` @ `108.0 MHz`, 4-Bank 64-Byte Fine-Interleaved)

| Byte Range | Qword Range (`[22:3]`) | Size | Allocation |
|---|---|---:|---|
| `0x0000_0000..0x003F_FFFF` | `20'h0_0000..20'h7_FFFF` | `4 MB` | Tseng Labs `ET6000` linear/banked MDRAM (`12`-M10K on-chip MoSys row/prefetch cache + WC ring + dual-clock scanout FIFO) |
| `0x0040_0000..0x0040_FFFF` | `20'h8_0000..20'h8_1FFF` | `64 KB` (`32 KB` image) | Unpacked `ET6000` VBE 2.0 Option ROM (`100C:3208`, served via PCI Expansion ROM BAR `0x30` and `PCI_CMD.MEM_EN`-gated `0xC0000..0xC7FFF` shadow) |

---

## 4. PCI Bus 0 Topology & PIRQ Routing

| BDF | Vendor:Device | Device | Revisions | Interrupt Pin -> Router |
|---|---|---|---|---|
| `00:00.0` | `8086:7100` (`8086:1237` strap) | Intel `82439TX` Northbridge | All | None |
| `00:01.0` | `8086:7110` | Intel `PIIX4` PCI-to-ISA Bridge | All | Internal |
| `00:01.1` | `8086:7111` | Intel `PIIX4` Dual UDMA/33 IDE | All | Legacy IRQ14 / IRQ15 |
| `00:01.2` | `8086:7112` | Intel `PIIX4` UHCI USB Stub | All | `INTD# -> PIRQD#` |
| `00:01.3` | `8086:7113` | Intel `PIIX4` ACPI PM & SMBus | All | SCI (via `PIIX4` config) |
| `00:09.0` | `102B:0519` | Matrox Millennium `MGA-2064W` | `PentiumPC`, `PentiumPC_GUS` | `INTA# -> PIRQA#` (SeaBIOS) / `PIRQD#` (Award) |
| `00:09.0` | `100C:3208` | Tseng Labs `ET6000` PCI Accelerator | `PentiumPC_ET6000` | `INTA# -> PIRQA#` (SeaBIOS) / `PIRQD#` (Award) |
| `00:0B.0` | `10EC:8029` | Realtek `RTL8029AS` PCI NIC | All | `INTB# -> PIRQD#` (SeaBIOS) / `PIRQC#` (Award) |

---

## 5. Legacy ISA I/O, IRQ & DMA Map

| Resource | Assignment | Owner |
|---|---|---|
| `0x000..0x01F`, `0x080..0x09F`, `0x0C0..0x0DF` | Dual `8237A` DMA + Page + Port `0x80`/`0x92` | `P1C` (`PIIX4`) |
| `0x020..0x021`, `0x0A0..0x0A1`, `0x4D0..0x4D1` | Dual `8259A` PICs + `ELCR1/2` | `P1C` (`PIIX4`) |
| `0x040..0x043`, `0x061` | `8254` PIT + NMI/Speaker Control | `P1C` (`PIIX4`) |
| `0x060`, `0x064` | `8042` PS/2 KBC + ImPS/2 Mouse | `P1D` (`W83977TF`) |
| `0x070..0x073` | `MC146818A` 256B RTC/CMOS | `P1C` (`PIIX4`) |
| `0x0B2..0x0B3` | `APMC`/`APMS` -> `SMI#` | `P1C` (`PIIX4`) |
| `0x170..0x177`, `0x376` | Secondary IDE/ATAPI (IRQ15) | `P1C` (`PIIX4`) |
| `0x1F0..0x1F7`, `0x3F6` | Primary IDE/ATAPI (IRQ14) | `P1C` (`PIIX4`) |
| `0x201` | Dual Gameport | `P1D` |
| `0x220..0x22F`, `0x388..0x38B`, `0x620/0xA20/0xE20` | Sound Blaster AWE32 PnP (`CTL0044`) or SB16 PnP (`CTL0028`, IRQ5, DMA1/5) | `P1F` |
| `0x240..0x24F`, `0x340..0x347` | Gravis UltraSound `GF1` (IRQ11, DMA7, `PentiumPC_GUS`) | `P1F` |
| `0x295..0x296` | `LM78` Hardware Monitor Stub | `P1D` |
| `0x2F8..0x2FF` | `COM2` `16550A` UART (IRQ3, `USER_IO`; Matrox builds) | `P1D` (`W83977TF`) |
| `0x300..0x31F` | Optional Legacy ISA `NE2000` Alias (OSD `Off` / `IRQ 10` / `IRQ 9` / `IRQ 3`) | `P2B` (`RTL8029AS`) |
| `0x330..0x331` | Intelligent `MPU-401` (IRQ9, `MFBEN` `IOCHK#`) | `P1D` |
| `0x378..0x37F`, `0x778..0x77A` | `LPT1` IEEE-1284 ECP/EPP (IRQ7) | `P1D` (`W83977TF`) |
| `0x3B0..0x3DF` (plus `0x3CB`/`0x3CD` on `ET6000`) | Legacy VGA + Extended SVGA Banking I/O | `P1E` (`MGA-2064W` / `ET6000`) |
| `0x3F0..0x3F1` | `W83977TF` PnP Config Index/Data | `P1D` (`W83977TF`) |
| `0x3F0..0x3F7` | `82077AA` Dual FDC (IRQ6, DMA2) | `P1D` (`W83977TF`) |
| `0x3F8..0x3FF` | `COM1` `16550A` UART (IRQ4, HPS UART) | `P1D` (`W83977TF`) |
| `0xCF8..0xCFF` | PCI Type-1 Configuration Mechanism | `P1C` (`430TX`) |

---

## 6. Post-Fit Cyclone V (`5CSEBA6U23I7`) Signoff Summary

| Revision | Seed | ALMs (`/41,910`) | Registers | M10Ks (`/553`) | DSPs (`/112`) | PLLs (`/6`) | `80 MHz` `clk_cpu` Setup WNS | Worst 4-Corner Setup / Hold WNS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `PentiumPC` | `40` | `40,779` (`97%`) | `38,128` | `539` (`0` drops) | `51` (`46%`) | `5` | `+0.135 ns` | `+0.029 ns` / `+0.109 ns` (`172/172`, `TNS 0.000`) |
| `PentiumPC_GUS` | `60` | `39,984` (`95%`) | `37,408` | `533` (`0` drops) | `43` (`38%`) | `5` | `+0.053 ns` | `+0.053 ns` / `+0.117 ns` (`172/172`, `TNS 0.000`) |
| `PentiumPC_ET6000` | `59` | `41,352` (`99%`) | `40,085` | `553` (`0` drops) | `45` (`40%`) | `5` | `+0.195 ns` (`+0.225 ns` -40C) | `+0.077 ns` / `+0.092 ns` (`172/172`, `TNS 0.000`) |

---

## 7. SystemVerilog Contract Packages (`rtl/pkg/`)

1. `rtl/pkg/ddr3_map_pkg.sv`: HPS DDR3 29-bit word map constants, `ascal` forbidden range, `ddr3_req_t`, `ddr3_rsp_t`.
2. `rtl/pkg/p55c_fpu_mmx_pkg.sv`: `P55C` integer <-> x87/MMX coprocessor command, `FSAVE`/`FRSTOR` environment stream, and response structs.
3. `rtl/pkg/host_bus_pkg.sv`: 64-bit `clk_cpu` CPU/L2 <-> `430TX` host request/response, DMA snoop coherency, and CPU sideband structs.
4. `rtl/pkg/pci_pkg.sv`: Synchronous `pci_ce` PCI 2.1 transaction structs, Bus-Master DMA structs, `pirq_n[3:0]`, and BDF constants.
5. `rtl/pkg/et6000_pkg.sv`: Tseng Labs `ET6000` (`100C:3208`) BAR0 LFB / `0xA0000` 64-bit host-bus fastpath structs (`et6k_fast_cfg_t`, `vram_fast_req_t`, `vram_fast_rsp_t`), scanout pixel formats, and 32-bit ROP3 evaluator.
6. `rtl/pkg/isa_pkg.sv`: Synchronous `pci_ce` ISA + `8237A` DMA request/response structs and tri-state-free `isa_rsp_merge()` combiner.
7. `rtl/pkg/aud_sdram_pkg.sv`: `45.1584 / 90.3168 MHz` audio SDRAM map, 64-slot TDM frame constants, `aud_mode_e`, `aud_pcm_t`, and `ioctl` Wave ROM loader structs.
