# Pentium-PC for MiSTer FPGA

`Pentium-PC_MiSTer` is my clean-sheet SystemVerilog implementation of a 1997 Socket 7 ATX PC workstation for the Terasic DE10-Nano (Intel Cyclone V SE `5CSEBA6U23I7`) on MiSTer FPGA.

It pairs an `80.0 MHz` Intel Pentium MMX (`P55C`) CPU, true 80-bit IEEE-754 x87 FPU, 64-bit MMX SIMD engine, and `256 KB` on-chip zero-wait L2 cache with an Intel `430TX` / `PIIX4` PCI chipset, Matrox Millennium `MGA-2064W` 2D/3D PCI graphics card, Realtek `RTL8029AS` PCI Ethernet controller, Winbond `W83977TF` Super I/O, and dual audio bitstreams built from identical RTL: Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) and Gravis UltraSound Classic (`ICS GF1` + `SB16` + `OPL3`).

For detailed internal bus contracts, clock domain rules, and pipeline microarchitecture, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/P55C_CPU_ARCHITECTURE.md](docs/P55C_CPU_ARCHITECTURE.md).

---

## Hardware Architecture

| Subsystem | Implementation | Key Specifications |
|---|---|---|
| **CPU** | Intel Pentium MMX (`P55C`) | `CPUID 0x0000_0543` (Family 5 Model 4 Stepping 3), 8-stage single-issue pipeline (`80.0 MHz` 4-corner signoff), `16 KB` 4-way L1I (`16 B/cycle`), `16 KB` 4-way VIPT write-back L1D (`0-cycle` load-use), 256-entry BTB + 16-entry RAS, 32-entry ITLB + 64-entry 4-way DTLB (`4 KB` & `4 MB` `CR4.PSE`), `CR4.VME`/`PVI`, `CMPXCHG8B` (immune to `F00F`), `RDTSC`/`RDPMC`/MSRs, full `SMM` (`Rev 0x0002_0000`, `SMBASE`, `RSM`) |
| **FPU & SIMD** | 80-bit x87 + 64-bit MMX | Full 80-bit extended precision (`1s + 15e + 64m`), `0-cycle FXCH` register renaming, non-blocking Radix-4 `FDIV`/`FSQRT` with `CW.PC` early-out, microcoded transcendentals (`< 1.41` ULP), all 57 P55C MMX opcodes |
| **L2 Cache** | On-Chip Unified L2 | `256 KB` 4-way set-associative 64-bit write-back M10K cache clocked 1:1 with `clk_cpu`, 32-byte lines, full DMA snoop coherency across the entire `256 MB` DRAM space |
| **Chipset** | Intel `82439TX` + `82371AB` (`PIIX4`) | PCI 2.1 Type-1 host bridge (`8086:7100` or `8086:1237` strap), `PIRQ[A:D]#` router, dual `8259A` PIC + `ELCR`, `8254` PIT, dual `8237A` DMA, `MC146818A` 256 B RTC/CMOS synced to HPS RTC, `APMC` (`0xB2` -> `SMI#`), dual UDMA/33 `SFF-8038i` Bus-Master IDE/ATAPI (4 drives), ACPI `3.579545 MHz` `PMTMR` + SMBus SPD ROM |
| **Super I/O & ISA** | Winbond `W83977TF` + Legacy ISA | PnP Super I/O (`0x3F0/0x3F1`), `82077AA` dual FDC (A:/B:), IEEE-1284 `LPT1`, dual `16550A` UARTs (`COM1` on HPS UART, `COM2` on `USER_IO`), `8042` PS/2 KBC + ImPS/2 4-byte scroll-wheel mouse, Intelligent-mode `MPU-401` (`0x330`, MIDI TX on `USER_IO`), dual gameport (`0x201`) |
| **PCI Graphics** | Matrox Millennium `MGA-2064W` + `TVP3026` | PCI `00:09.0` (`102B:0519`), `8 MB` unified WRAM in HPS DDR3 (`0x2400_0000`), TI `TVP3026` RAMDAC (`8/15/16/24/32 bpp`, `64x64x2` hardware cursor), legacy VGA + VESA VBE 2.0 LFB, `STORM` 64-bit 2D + untextured 3D Gouraud/Z-buffer engine |
| **PCI Ethernet** | Realtek `RTL8029AS` | PCI `00:0B.0` (`10EC:8029`), `DP8390`-compatible NE2000 PCI NIC, `16 KB` on-chip M10K packet ring + `64 KB` HPS DDR3 ring mailbox (`0x1FF0_0000`, magic `"PPCETH01"`) |
| **Audio (`PentiumPC.rbf`)** | Sound Blaster AWE32 PnP (`CTL0044`) | ISA PnP v1.0a (`LDN 0` SB16/MPU/OPL3, `LDN 1` Gameport, `LDN 2` EMU8000; boots active at `0x220`, IRQ 5, DMA 1/5, `0x388`, `0x620`/`0xA20`/`0xE20`), `SB16 DSP v4.05`, `CT1745` Mixer, `YMF262` OPL3, 32-voice `EMU8000` (`1 MB` ROM + `28 MB` sample RAM + `32 KB` 24-bit FX delay tank in external GPIO SDRAM) |
| **Audio (`PentiumPC_GUS.rbf`)** | Gravis UltraSound Classic + SB16 | 32-voice `ICS GF1` (`0x240`/`0x340`, IRQ 11, DMA 7, `1 MB` DRAM in external GPIO SDRAM, `617.4 kHz` voice clock) co-resident with `SB16 DSP v4.05` + `YMF262` OPL3 |

---

## Cyclone V (`5CSEBA6U23I7`) Post-Fit Resource Utilization & 4-Corner STA

Both release bitstreams are compiled from **100% identical RTL** in Quartus Prime `17.0.2 Build 602` (the GUS build only enables the `PENTIUM_SOUND_GUS=1` macro) and close **172 / 172** TimeQuest checks (`>= 0.000 ns`, `TNS = 0.000`) across all four PVT corners (`Slow 1100mV 100C`, `Slow 1100mV -40C`, `Fast 1100mV 100C`, `Fast 1100mV -40C`) at `80.0 MHz` `clk_cpu`, `108.0 MHz` `clk_vga`, `45.1584 MHz` `clk_aud`, `90.3168 MHz` `clk_sdram`, and `148.54 MHz` `clk_hdmi`.

| Metric | `PentiumPC.rbf` (AWE32, Seed 145) | `PentiumPC_GUS.rbf` (GUS, Seed 13) | Cyclone V Limit |
|---|---:|---:|---:|
| **ALMs** | `41,269` (`98%`) | `40,808` (`97%`) | `41,910` |
| **Registers** | `38,940` | `37,472` | — |
| **M10K RAM Blocks** | `534` (`97%`, `0` drops) | `530` (`96%`, `0` drops) | `553` |
| **Block Memory Bits** | `3,861,615` (`68%`) | `3,827,786` (`68%`) | `5,662,720` |
| **DSP Blocks** | `36` (`32%`) | `35` (`31%`) | `112` |
| **PLLs** | `5` (`83%`) | `5` (`83%`) | `6` |
| **4-Corner STA Checks Passed** | `172 / 172` (`TNS = 0.000`) | `172 / 172` (`TNS = 0.000`) | `172` |
| **`80.0 MHz` `clk_cpu` Setup WNS** | **`+0.036 ns`** *(Slow 100C; `+0.041 ns` Slow -40C)* | **`+0.206 ns`** *(Slow 100C; `+0.475 ns` Slow -40C)* | `>= 0.000 ns` |
| **`pll_hdmi` Setup WNS** | **`+0.477 ns`** *(Slow 100C; `+0.341 ns` Slow -40C)* | **`+0.256 ns`** *(Slow 100C; `+0.102 ns` Slow -40C)* | `>= 0.000 ns` |
| **Worst Setup WNS (All Clocks)** | **`+0.036 ns`** *(Slow 100C, `clk_cpu`)* | **`+0.102 ns`** *(Slow -40C, `pll_hdmi`)* | `>= 0.000 ns` |
| **Worst Hold WNS (All Clocks)** | **`+0.116 ns`** *(Fast -40C, `clk_aud`/`clk_vga`; `clk_cpu +0.118 ns`)* | **`+0.114 ns`** *(Fast -40C, `clk_cpu`)* | `>= 0.000 ns` |
| **Worst Recovery / Removal / MPW** | `+4.341` / `+0.403` / `+0.461 ns` | `+4.037` / `+0.473` / `+0.461 ns` | `>= 0.000 ns` |

---

## ROM Layout & Building Firmware

Place the firmware ROM images in `/media/fat/games/Pentium-PC/` on your MiSTer SD card. MiSTer automatically loads them into the core before releasing CPU reset:

| File | Size | `ioctl_index` | Purpose |
|---|---:|---:|---|
| `/media/fat/games/Pentium-PC/boot0.rom` | `256 KB` | `0x00` | System BIOS (open-source SeaBIOS `rel-1.16.3` or retail 256 KB Socket 7 Intel 430TX Award Modular BIOS v4.51PG) |
| `/media/fat/games/Pentium-PC/boot1.rom` | `64 KB` | `0x40` | PCI VGA / VESA VBE 2.0 Option ROM (`102B:0519`) |
| `/media/fat/games/Pentium-PC/boot2.rom` | `1 MB` | `0x80` | *(Optional, AWE32 variant)* Creative `EMU8000` 1 MB General MIDI Wave ROM |

> [!NOTE]
> The core boots cleanly without `boot2.rom`. Without it, `SB16` digital PCM, `YMF262` OPL3 FM, and RAM-loaded `EMU8000` samples/SoundFonts continue to work normally, while built-in General MIDI ROM patches stay silent. An external MiSTer SDRAM module (`32 MB` or `128 MB`) is required for `EMU8000` and `GF1` wavetable memory.

### Building `boot0.rom` and `boot1.rom` from Source

I include [`fw/build_seabios.sh`](fw/build_seabios.sh) to fetch and build open-source SeaBIOS `rel-1.16.3` configured for this Socket 7 platform:

```bash
./fw/build_seabios.sh
# Outputs:
#   fw/roms/boot0.rom (256 KB system BIOS)
#   fw/roms/boot1.rom (64 KB VBE 2.0 Option ROM for 102B:0519)
```

The build script applies a small patch to SeaBIOS's `ata_try_dma()` so that `INT 13h` disk requests originating from Virtual-8086 mode (`CR0.PE = 1`) fall back cleanly to ATA PIO instead of handing paged V86 linear addresses to `PIIX4` Bus-Master DMA. Real-mode DOS boots and native 32-bit OS drivers continue using full `SFF-8038i` Bus-Master DMA.

---

## OSD Options

- **Storage Drives**:
  - `Floppy A:` / `Floppy B:` — `.IMG`, `.IMA`, `.FLP`
  - `IDE 0 Master (HDD)`, `IDE 0 Slave (HDD)`, `IDE 1 Slave (HDD)` — `.VHD`, `.IMG`
  - `IDE 1 Master (CD-ROM)` — `.ISO`, `.CUE`, `.BIN`, `.CHD`
- **`Audio Card`**:
  - On `PentiumPC.rbf`: `AWE32 + SB16` *(default)*, `SB16 + OPL3 Only`, `Off`
  - On `PentiumPC_GUS.rbf`: `GUS + SB16` *(default)*, `GUS Only`, `SB16 + OPL3 Only`, `Off`
- **`CPU Frequency`**: `80 MHz` *(default, 4-corner STA signoff)*, `75 MHz`, `90 MHz (Turbo)`, `100 MHz (Turbo)`. Switching frequencies triggers Cyclone V dynamic PLL reconfiguration (`rtl/cpu_pll_reconfig.sv`) and automatically switches the PCI divider to `3:1` in Turbo modes (`30.0 MHz` / `33.3 MHz`).
- **`Memory`**: `256MB` *(default, recommended for Windows 95 / 98 / NT 4.0)*, `128MB`, `64MB`, `32MB`, `16MB`.
- **`Chipset ID`**: `440FX (1237)` *(default, matches SeaBIOS PCI/PAM defaults out of the box)* or `430TX (7100)`.
- **`PCI Ratio`**: `2:1 (Auto)` *(default: `40.0 MHz` @ `80 MHz`, `37.5 MHz` @ `75 MHz`, auto-`3:1` in Turbo)* or `Force 3:1`.
- **`Ethernet Link`**: `Shared (eth0)` *(default)*, `Off`, `Dedicated (eth1)`, `MACVLAN`, `TAP`. Configures how the `RTL8029AS` PCI NIC's `0x1FF0_0000` DDR3 ring mailbox attaches to the HPS Ethernet bridge.
- **`Aspect Ratio`**: `Original` (4:3), `Full Screen`, `[ARC1]`, `[ARC2]`.
- **`Stereo Mix`**: `None`, `25%`, `50%`, `100% (Mono)`.
- **`Reset PC`**: Asserts platform soft-reset, safely draining in-flight DDR3 bursts, silencing audio engines while preserving `boot2.rom` in SDRAM, and blanking video immediately.
- **UART / MIDI**: `COM1` maps to the MiSTer HPS UART (`115200` / `230400` / `460800` baud) and `MPU-401` MIDI TX outputs on `USER_IO`.

---

## Hardware Accuracy, Tradeoffs & Known Limitations

### What Is Hardware-Accurate
- **Full `P55C` Architectural Fidelity**: True 80-bit IEEE-754 x87 arithmetic (preserving 64-bit `FILD`/`FISTP` integer copies and `CW.PC` rounding), 57 MMX instructions aliased onto the x87 physical register file, full protected-mode segmentation/paging (`4 KB` and `4 MB` PSE pages), `VME`/`PVI`, `SMM` save/restore, and coherent `256 KB` L2 DMA snooping.
- **Native PCI & ISA Hardware Programming Models**: Standard Intel `430TX`/`PIIX4` PCI Type-1 config space (`PIIX4` at `00:01.0..3`), `PIRQ[A:D]#` routing, `SFF-8038i` PRDT Bus-Master IDE, Matrox `MGA-2064W` + `TVP3026` register/scanout/blitter architecture, `CTL0044` ISA PnP v1.0a resource enumeration, `EMU8000` 4-point Remez FIR pitch interpolation + resonant LPF + 24-bit FX engine, and `ICS GF1` exact `617.4 kHz` voice clock scaling.
- **Retail Socket 7 BIOS Compatibility (`boot0.rom`)**: Boots unmodified retail Intel 430TX Award Modular BIOS v4.51PG out of the box alongside open-source SeaBIOS, backed by `MC146818A` RTC `UIP` timing, pre-seeded checksum-valid CMOS defaults with warm-reset NVRAM persistence, `PIIX4` at `00:01.0..3`, ISA PnP v1.0a `CTL0044` auto-configuration, and `82077AA` single-`SIS` reset polling.
- **Verbatim `Template_MiSTer` Framework**: The `sys/` directory is kept unmodified from `Template_MiSTer`, and HPS DDR3 allocations strictly avoid the `ascal` HDMI framebuffer window (`0x2000_0000..0x207F_FFFF`).

### Candid Cyclone V Engineering Tradeoffs & Gaps
1. **Two `.rbf` Audio Variants**: Fitting the `P55C` CPU, 80-bit x87/MMX, `256 KB` on-chip L2, `430TX`/`PIIX4`, `MGA-2064W`, `RTL8029AS`, and MiSTer `ascal` framework inside Cyclone V's `41,910` ALMs and `553` M10Ks leaves room for either the 32-voice `EMU8000` (AWE32) or the 32-voice `ICS GF1` (GUS) alongside `SB16 + OPL3`, rather than both wavetable engines simultaneously. Both bitstreams are built from identical RTL.
2. **8-Stage Single-Issue Pipeline vs. Dual-Issue `U+V`**: Full variable-length x86 `U+V` dual-issue decode and dual-ported L1D would consume `~7,000–9,000` extra ALMs on Cyclone V and roughly halve `fmax`. My 8-stage single-issue pipeline at `80.0 MHz` with `0-cycle` load-use forwarding, BTB/RAS, and `256 KB` on-chip L2 achieves higher real-world throughput while fitting alongside the full PCI motherboard.
3. **SeaBIOS Virtual-8086 `INT 13h` PIO Fallback**: Unmodified SeaBIOS attempts `SFF-8038i` Bus-Master DMA even when `INT 13h` is invoked from Virtual-8086 mode (such as during Windows 95 real-mode/V86 disk accesses), where `ES:BX` is a paged linear address rather than a physical PRDT address. I patch SeaBIOS in [`fw/build_seabios.sh`](fw/build_seabios.sh) to fall back to PIO whenever `CR0.PE = 1`.
4. **Overclocked Turbo Presets (`90 MHz` / `100 MHz`)**: TimeQuest 4-corner signoff is at `80.0 MHz`. The `90 MHz` and `100 MHz` OSD presets rely on positive silicon margin on individual DE10-Nano boards; drop back to `80 MHz` or `75 MHz` if you see instability.
5. **Peripheral Stubs & Scope Limits**:
   - `PIIX4` Fn 2 UHCI USB (`00:01.2`) and `LM78` hardware monitor (`0x295/0x296`) are register-level stubs for clean OS Plug-and-Play enumeration; there is no live USB host controller or analog sensor block.
   - Matrox `MGA-2064W` `STORM` implements hardware 2D acceleration and untextured 3D Gouraud/Z-buffer rendering matching original Millennium silicon (hardware texture mapping was not part of the MGA-2064W).
   - `RTL8029AS` live network bridging depends on matching HPS mailbox support (`0x1FF0_0000`, `"PPCETH01"`) in `Main_MiSTer`; without an HPS bridge daemon, the NIC still enumerates and passes local loopback/register diagnostics cleanly.

---

## License & Attribution

- **License**: All original core RTL, firmware build scripts, and documentation in this repository are licensed under **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)**.
- **Framework Attribution**: The `sys/` framework (`sys_top`, `ascal`, `hps_io`, and build scaffolding) is taken verbatim from [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer).
- **Firmware Attribution**: System BIOS (`boot0.rom`) and VGA/VBE Option ROM (`boot1.rom`) can be built locally from the open-source [SeaBIOS](https://www.seabios.org/) project (`rel-1.16.3`, LGPLv3) via [`fw/build_seabios.sh`](fw/build_seabios.sh).
- **Hardware Reference Documentation**: All SoC blocks in `rtl/` were designed clean-sheet against original vendor hardware manuals and bus specifications (Intel Pentium Processor Family / P55C Developer's Manual, Intel 82439TX & 82371AB PIIX4 datasheets, SFF-8038i & ATA/ATAPI-4, Winbond W83977TF & Intel 82077AA datasheets, Matrox MGA-2064W Developer Specification & TI TVP3026 Data Manual, Realtek RTL8029AS & National Semiconductor DP8390D datasheets, E-mu EMU8000 Programmer's Guide & US Patents 5,111,727 / 5,170,369 / 5,342,990, Yamaha YMF262 OPL3, Creative SB16 & ISA PnP v1.0a specs, and Advanced Gravis UltraSound GF1 Lowlevel ToolKit v2.22).
