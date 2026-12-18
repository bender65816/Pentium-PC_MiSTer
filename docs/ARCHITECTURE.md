# Pentium-PC_MiSTer Architecture Reference

## 1. System Overview

`Pentium-PC_MiSTer` is a clean-sheet SystemVerilog replica of a 1997 Socket 7 ATX workstation targeting the DE10-Nano Cyclone V SE (`5CSEBA6U23I7`) on verbatim `Template_MiSTer` (`sys/*`):

- **CPU (`P1A` + `P1B`)**: Intel Pentium MMX (`P55C`, Family 5 Model 4 Stepping 3, `CPUID = 0x0000_0543`, `EDX = 0x0080_01BF`), 8-stage in-order single-issue pipeline (`F1 -> F2 -> D1 -> D2 -> A1 -> M1 -> EX -> WB`), `16 KB` 4-way L1I, `16 KB` 4-way VIPT WB L1D, `32`-entry ITLB + `64`-entry 4-way DTLB (`4 KB` & `4 MB` `CR4.PSE`), full `SMM` (`Rev 0x0002_0000`, `SMBASE`, `RSM`), true 80-bit x87 FPU (`0-cycle FXCH`), and 64-bit MMX SIMD (`57` opcodes).
- **L2 Cache (`P1A`)**: `256 KB` (`parameter int L2_SIZE_KB = 256`, fallback `128`) 4-way set-associative 64-bit unified write-back on-chip M10K cache (`32-byte` lines, 4-beat 64-bit DDR3 bursts, coherent DMA snoop port).
- **Chipset (`P1C`)**: Intel `82439TX` ("430TX", `00:00.0`, `8086:7100` with optional `8086:1237` strap) + Intel `82371AB` (`PIIX4`, `00:07.0..3`: PCI-ISA bridge, `PIRQ[A:D]#`, dual `8259A`+`ELCR`, `8254` PIT, dual `8237A` DMA, `MC146818A` 256B RTC/CMOS, `APMC` `0xB2`->`SMI#`, dual UDMA/33 `SFF-8038i` Bus-Master IDE/ATAPI, UHCI stub, ACPI `3.579545 MHz` `PMTMR` + SMBus SPD ROM).
- **Super I/O & Legacy ISA (`P1D`)**: Winbond `W83977TF` (`0x3F0/0x3F1` PnP `LDN`, `82077AA` dual FDC, IEEE-1284 `LPT1`, dual `16550A` UARTs, `8042` KBC + ImPS/2 4-byte wheel), Intelligent-mode `MPU-401` (`0x330`, `MFBEN` `IOCHK#->NMI`), dual gameport (`0x201`), `LM78` stub (`0x295/0x296`), CD-DA FIFO.
- **PCI Graphics (`P1E`)**: Matrox Millennium `MGA-2064W` (`00:09.0`, `102B:0519`, 8 MB WRAM) + TI `TVP3026` 220 MHz RAMDAC (`8/15/16/packed-24/32bpp`, `64x64x2` HW cursor, `STORM` 64-bit 2D + untextured 3D Gouraud/Z-buffer engine).
- **PCI Networking (`P2B`)**: Realtek `RTL8029AS` (`00:0B.0`, `10EC:8029`, DP8390 core, 16 KB M10K ring + `0x1FF0_0000` DDR3 ring mailbox).
- **Dual Audio (`P1F`)**: OSD-switchable/co-resident Creative Sound Blaster AWE32 PnP (`CTL0044`: `SB16 DSP v4.05`, `YMF262` OPL3, 32-voice `EMU8000` with `1 MB` ROM + `28 MB` RAM + `32 KB` FX tank) and Gravis UltraSound Classic (`ICS GF1`, 32 voices, `1 MB` RAM), backed by dedicated 16-bit 128 MB GPIO SDRAM.

---

## 2. Clock Domains & `GCLK` Budget (10-Spine Limit)

| PLL / Source | Clock | Frequency | Scope & Rules |
|---|---|---:|---|
| `sys_top` `pll_hdmi` | `clk_hdmi` | `148.54 MHz` | `ascal` HDMI output (`sys_top`) |
| `sys_top` `pll_audio` | `clk_audio` | `24.576 MHz` | I2S/SPDIF audio output (`sys_top`) |
| `sys_top` HPS/50M | `h2f_user0_clk`, `spi_sck` | `100 MHz` | `DDRAM_CLK` & `hps_io` SPI (`sys_top`) |
| `emu|pll_sys_inst` | `clk_cpu` | `80.000 MHz` | `P55C`, L1I/L1D, `256 KB` L2, DDR3 arbiter (**1 GCLK**) |
| `emu|pll_aud_inst` | `clk_aud` | `45.1584 MHz` | `EMU8000`, `GF1`, `OPL3`, `SB16` (**1 GCLK**) |
| `emu|pll_aud_inst` | `clk_sdram` | `90.3168 MHz` | Shared 16-bit GPIO SDRAM controller (**1 GCLK**) |
| `emu|pll_aud_inst` | `sdram_clk_pin` | `90.3168 MHz` (`-2500 ps`) | Direct DDR pad output to `SDRAM_CLK` (no core GCLK) |
| `emu|pll_vga_inst` | `clk_vga` | `108.000 MHz` | `TVP3026` CRTC pixel scanout engine (**1 GCLK**) |

### Synchronous `pci_ce` Rules (Zero Extra `GCLK`, Zero CDC)
- `430TX`, `PIIX4`, `MGA-2064W` register/2D-3D core, `RTL8029AS`, and `W83977TF` all clock on `clk_cpu` gated by a single-cycle synchronous enable **`pci_ce`**.
- **2:1 mode** (`80 MHz -> 40.0 MHz`, `75 MHz -> 37.5 MHz`): `pci_ce` pulses every 2nd `clk_cpu` rising edge.
- **3:1 mode** (`90 MHz -> 30.0 MHz`, `99 MHz -> 33.0 MHz`): `pci_ce` pulses every 3rd `clk_cpu` rising edge.
- **Hard GCLK Rule**: Core uses exactly **4** GCLK spines (`~9/10` total with `sys_top`). Never promote any reset (`reset`, `cpu_rst`, `pci_rst`) or `pci_ce` to `GLOBAL_SIGNAL "GLOBAL CLOCK"`.

---

## 3. Physical Memory Maps

### 3.1 HPS Hard DDR3 Map (`DDRAM_*`, 64-Bit Avalon-MM, 29-Bit Word Address)

> **Hard Constraint**: `0x2000_0000..0x207F_FFFF` (`29'h0400_0000..29'h040F_FFFF`) is reserved by `sys_top` `ascal`. Never access this range.

| Byte Range | 64-Bit Word Base (`[28:0]`) | Size | Allocation |
|---|---|---:|---|
| `0x1FF0_0000..0x1FF0_FFFF` | `29'h03FE_0000` | `64 KB` | `RTL8029` Ethernet ring mailbox (`"PPCETH01"`) |
| `0x2000_0000..0x207F_FFFF` | `29'h0400_0000` | `8 MB` | **FORBIDDEN** (`ascal` HDMI framebuffer) |
| `0x2400_0000..0x247F_FFFF` | `29'h0480_0000` | `8 MB` | Matrox `MGA-2064W` unified WRAM (VGA + LFB) |
| `0x2480_0000..0x2483_FFFF` | `29'h0490_0000` | `256 KB` | System BIOS JEDEC Flash (`boot0.rom`, `ioctl_index 0x00`) |
| `0x2484_0000..0x2484_FFFF` | `29'h0490_8000` | `64 KB` | Matrox VBE 2.0 Option ROM (`boot1.rom`, `ioctl_index 0x40`) |
| `0x3000_0000..0x3FFF_FFFF` | `29'h0600_0000` | `256 MB` | Socket 7 Main SDRAM (`0x0000_0000..0x0FFF_FFFF`, `PAM`, `SMRAM`) |

### 3.2 External 128 MB GPIO SDR SDRAM Map (`16-Bit` @ `90.3168 MHz`)

| Byte Range | 16-Bit Word Base | Size | Allocation |
|---|---|---:|---|
| `0x0000_0000..0x003F_FFFF` | `26'h000_0000` | `4 MB` (`1 MB` active) | `EMU8000` GM ROM (`boot2.rom`, `ioctl_index 0x80`) |
| `0x0040_0000..0x01FF_FFBF` | `26'h020_0000` | `28 MB` | `EMU8000` SIMM Sample DRAM |
| `0x0200_0000..0x0200_FFFF` | `26'h100_0000` | `64 KB` (`32 KB` active) | `EMU8000` 24-bit FX delay tank |
| `0x0210_0000..0x021F_FFFF` | `26'h108_0000` | `1 MB` | Gravis UltraSound `GF1` Sample DRAM (`4 x 256 KB`) |

---

## 4. PCI Bus 0 Topology & PIRQ Routing

| BDF | Vendor:Device | Device | Interrupt Pin -> Router |
|---|---|---|---|
| `00:00.0` | `8086:7100` (`8086:1237` strap) | Intel `82439TX` Northbridge | None |
| `00:07.0` | `8086:7110` | Intel `PIIX4` PCI-to-ISA Bridge | Internal |
| `00:07.1` | `8086:7111` | Intel `PIIX4` Dual UDMA/33 IDE | Legacy IRQ14 / IRQ15 |
| `00:07.2` | `8086:7112` | Intel `PIIX4` UHCI USB Stub | `INTD# -> PIRQD#` |
| `00:07.3` | `8086:7113` | Intel `PIIX4` ACPI PM & SMBus | SCI (via `PIIX4` config) |
| `00:09.0` | `102B:0519` | Matrox Millennium `MGA-2064W` | `INTA# -> PIRQA#` |
| `00:0B.0` | `10EC:8029` | Realtek `RTL8029AS` PCI NIC | `INTB# -> PIRQB#` |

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
| `0x220..0x22F`, `0x388..0x38B`, `0x620/0xA20/0xE20` | Sound Blaster AWE32 PnP (`CTL0044`, IRQ5, DMA1/5) | `P1F` |
| `0x240..0x24F`, `0x340..0x347` | Gravis UltraSound `GF1` (IRQ11, DMA7) | `P1F` |
| `0x295..0x296` | `LM78` Hardware Monitor Stub | `P1D` |
| `0x2F8..0x2FF` | `COM2` `16550A` UART (IRQ3, `USER_IO`) | `P1D` (`W83977TF`) |
| `0x330..0x331` | Intelligent `MPU-401` (IRQ9, `MFBEN` `IOCHK#`) | `P1D` |
| `0x378..0x37F`, `0x778..0x77A` | `LPT1` IEEE-1284 ECP/EPP (IRQ7) | `P1D` (`W83977TF`) |
| `0x3B0..0x3DF` | Legacy VGA I/O | `P1E` (`MGA-2064W`) |
| `0x3F0..0x3F1` | `W83977TF` PnP Config Index/Data | `P1D` (`W83977TF`) |
| `0x3F0..0x3F7` | `82077AA` Dual FDC (IRQ6, DMA2) | `P1D` (`W83977TF`) |
| `0x3F8..0x3FF` | `COM1` `16550A` UART (IRQ4, HPS UART) | `P1D` (`W83977TF`) |
| `0xCF8..0xCFF` | PCI Type-1 Configuration Mechanism | `P1C` (`430TX`) |

---

## 6. Per-Track FPGA Resource & Timing Ceilings (`5CSEBA6U23I7`)

| Track | Max ALMs (`/41,910`) | Max M10Ks (`/553`) | Max DSPs (`/112`) | Signoff `fmax` (4-Corner Slow) |
|---|---:|---:|---:|---:|
| `P1A` (`P55C` Int + MMU + L1 + `256 KB` L2) | `12,200` | `350` | `4` | `>= 80.0 MHz` (`clk_cpu`) |
| `P1B` (80-bit x87 FPU + 64-bit MMX) | `5,800` | `10` | `12` | `>= 80.0 MHz` (`clk_cpu`) |
| `P1C` (`430TX` + `PIIX4` + BM-IDE) | `4,200` | `26` | `0` | `>= 40.0 MHz` (`pci_ce`) |
| `P1D` (`W83977TF` + Wheel PS/2 + `MPU-401`) | `2,000` | `13` | `0` | `>= 40.0 MHz` (`pci_ce`) |
| `P1E` (Matrox `MGA-2064W` + `TVP3026`) | `3,000` | `26` | `4` | `>= 40.0 / 108.0 MHz` |
| `P1F` (`AWE32` + `GUS GF1` + SDRAM) | `5,950` | `24` | `7` | `>= 45.16 / 90.32 MHz` |
| `P2B` (`RTL8029AS` + DDR3 Arbiter + Top) | `750` | `17` | `0` | `>= 80 / 100 MHz` |
| `Template_MiSTer` (`sys_top` + `ascal` + `hps_io`) | `6,160` | `52` | `27` | `148.54 MHz` (`clk_hdmi`) |
| **Total Ceiling** | **`<= 40,060`** | **`<= 518`** | **`<= 54`** | **`WNS >= 0.000, TNS = 0.000`** |

---

## 7. Frozen SystemVerilog Contract Packages (`rtl/pkg/`)

All six packages in `rtl/pkg/` are frozen during Wave 1 parallel development:

1. `rtl/pkg/ddr3_map_pkg.sv`: HPS DDR3 29-bit word map constants, `ascal` forbidden range, `ddr3_req_t`, `ddr3_rsp_t`.
2. `rtl/pkg/p55c_fpu_mmx_pkg.sv`: `P55C` integer <-> x87/MMX coprocessor command, `FSAVE`/`FRSTOR` environment stream, and response structs.
3. `rtl/pkg/host_bus_pkg.sv`: 64-bit `clk_cpu` CPU/L2 <-> `430TX` host request/response, DMA snoop coherency, and CPU sideband structs.
4. `rtl/pkg/pci_pkg.sv`: Synchronous `pci_ce` PCI 2.1 transaction structs, Bus-Master DMA structs, `pirq_n[3:0]`, and BDF constants.
5. `rtl/pkg/isa_pkg.sv`: Synchronous `pci_ce` ISA + `8237A` DMA request/response structs and tri-state-free `isa_rsp_merge()` combiner.
6. `rtl/pkg/aud_sdram_pkg.sv`: `45.1584 / 90.3168 MHz` audio SDRAM map, 64-slot TDM frame constants, `aud_mode_e`, `aud_pcm_t`, and `ioctl` Wave ROM loader structs.
