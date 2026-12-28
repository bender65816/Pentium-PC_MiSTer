# Pentium-PC for MiSTer FPGA

`Pentium-PC_MiSTer` is a clean-sheet SystemVerilog implementation of a 1997 Socket 7 ATX PC platform for the Terasic DE10-Nano (Intel Cyclone V SE `5CSEBA6U23I7`) on MiSTer FPGA.

Built from a single unified SystemVerilog RTL codebase, the project produces **three** Cyclone V release bitstreams tailored around the FPGA's `41,910`-ALM and `553`-M10K budget:

1. **`PentiumPC.rbf` — Workstation Edition (AWE32)**: `80.0 MHz` Intel Pentium MMX (`P55C`, `16 KB` L1I + `16 KB` L1D, `512`-entry BTB), 80-bit IEEE-754 x87 FPU, 64-bit MMX SIMD, `256 KB` on-chip L2 cache, Intel `430TX` / `PIIX4` PCI chipset, Matrox Millennium `MGA-2064W` 2D/3D PCI graphics (`8 MB` WRAM in HPS DDR3), Realtek `RTL8029AS` PCI Ethernet, Winbond `W83977TF` Super I/O, and Creative Sound Blaster AWE32 PnP (`CTL0044`: 32-voice `EMU8000` wavetable in external GPIO SDRAM + `SB16 DSP v4.05` + `YMF262` OPL3).
2. **`PentiumPC_GUS.rbf` — Workstation Edition (Gravis UltraSound)**: Identical Socket 7 workstation, Matrox `MGA-2064W` graphics, `RTL8029AS` PCI Ethernet, and `16 KB` L1I / `16 KB` L1D / `256 KB` L2 hierarchy (`PENTIUM_SOUND_GUS=1`), pairing a 32-voice Gravis UltraSound Classic (`ICS GF1`, `1 MB` DRAM in external GPIO SDRAM) co-resident with `SB16 DSP v4.05` + `YMF262` OPL3.
3. **`PentiumPC_ET6000.rbf` — DOS Performance Edition (`PENTIUM_VIDEO_ET6000=1`, `DOS_ULTIMATE=1`)**: High-throughput DOS/SVGA and Windows 95 configuration pairing Tseng Labs `ET6000` PCI graphics (`100C:3208`, `4 MB` MDRAM in dedicated `108.0 MHz` 4-bank interleaved external GPIO SDRAM fronted by a `12`-M10K on-chip MoSys MDRAM cache/write-combining/scanout engine, `ACL` 2D accelerator, `135 MHz` integrated TrueColor CLKDAC, and baked `32 KB` VBE 2.0 Option ROM) with `SB16 + OPL3` PnP audio (`CTL0028` / `CTL0001`), multi-track ATAPI Red Book CD-DA streaming, `RTL8029AS` PCI + optional ISA `0x300` `NE2000` Ethernet, expanded `32 KB` L1I + `32 KB` L1D caches, `1024`-entry BTB, `256 KB` L2 with hardware next-line stream prefetcher, an extra `M2A/M2B` CPU pipeline stage + 5-DSP pipelined x87/MMX datapath, `80..120 MHz` OSD Turbo presets, OSD `CPU Throttle`, and a direct zero-arbiter `L2 -> DDR3` memory path.

For detailed internal bus contracts, clock domain rules, and pipeline microarchitecture, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/P55C_CPU_ARCHITECTURE.md](docs/P55C_CPU_ARCHITECTURE.md).

---

## Hardware Architecture

| Subsystem | Implementation | Key Specifications |
|---|---|---|
| **CPU** | Intel Pentium MMX (`P55C`) | `CPUID 0x0000_0543` (Family 5 Model 4 Stepping 3), in-order single-issue pipeline (`80.0 MHz` 4-corner signoff; deeper `M2A/M2B` retimed pipeline on `PentiumPC_ET6000.rbf`), `16 KB` 4-way L1I + `16 KB` 4-way VIPT WB L1D + `512`-entry BTB on Matrox builds (`32 KB` L1I + `32 KB` PIPT-tracked WB L1D + `1024`-entry BTB on `PentiumPC_ET6000.rbf`), 16-entry RAS, 32-entry ITLB + 64-entry 4-way DTLB (`4 KB` & `4 MB` `CR4.PSE`), `CR4.VME`/`PVI`, `CMPXCHG8B` (immune to `F00F`), `RDTSC`/`RDPMC`/MSRs, full `SMM` (`Rev 0x0002_0000`, `SMBASE`, `RSM`) |
| **FPU & SIMD** | 80-bit x87 + 64-bit MMX | Full 80-bit extended precision (`1s + 15e + 64m`), `0-cycle FXCH` register renaming, non-blocking Radix-4 `FDIV`/`FSQRT` with `CW.PC` early-out, microcoded transcendentals (`< 1.41` ULP), all 57 P55C MMX opcodes (5-DSP pipelined x87/MMX datapath on `PentiumPC_ET6000.rbf`) |
| **L2 Cache** | On-Chip Unified L2 | `256 KB` 4-way set-associative 64-bit write-back M10K cache clocked 1:1 with `clk_cpu`, 32-byte lines, full DMA snoop coherency across the entire `256 MB` DRAM space; `PentiumPC_ET6000.rbf` adds a hardware next-line stream prefetcher and direct zero-arbiter `L2 -> DDR3` attachment |
| **Chipset** | Intel `82439TX` + `82371AB` (`PIIX4`) | PCI 2.1 Type-1 host bridge (`8086:7100` or `8086:1237` strap), `PIRQ[A:D]#` router (auto-matching both SeaBIOS and retail Award `$PIR` tables), dual `8259A` PIC + `ELCR`, `8254` PIT, dual `8237A` DMA, `MC146818A` 256 B RTC/CMOS synced to HPS RTC, `APMC` (`0xB2` -> `SMI#`), dual UDMA/33 `SFF-8038i` Bus-Master IDE + multi-track `SFF-8020i` ATAPI CD-ROM with 44.1 kHz stereo Red Book CD-DA streaming (4 drives), ACPI `3.579545 MHz` `PMTMR` + SMBus SPD ROM |
| **Super I/O & ISA** | Winbond `W83977TF` + Legacy ISA | PnP Super I/O (`0x3F0/0x3F1`), `82077AA` dual FDC (A:/B:), IEEE-1284 `LPT1`, dual `16550A` UARTs (`COM1` on HPS UART when `UART mode` is not `MIDI`), `8042` PS/2 KBC + ImPS/2 4-byte scroll-wheel mouse, bidirectional 31,250-baud Intelligent-mode + UART-mode `MPU-401` (`0x330`, routed to MiSTer `MidiLink` when `UART mode = MIDI` and to external `USER_IO` `mt32-pi` / serial MIDI), dual gameport (`0x201`) |
| **PCI Graphics (`PentiumPC.rbf`, `PentiumPC_GUS.rbf`)** | Matrox Millennium `MGA-2064W` + `TVP3026` | PCI `00:09.0` (`102B:0519`), `8 MB` unified WRAM in HPS DDR3 (`0x2400_0000`), TI `TVP3026` RAMDAC (`8/15/16/24/32 bpp`, `64x64x2` hardware cursor), legacy IBM VGA + VESA VBE 2.0 LFB, `STORM` 64-bit 2D + untextured 3D Gouraud/Z-buffer engine |
| **PCI Graphics (`PentiumPC_ET6000.rbf`)** | Tseng Labs `ET6000` + MoSys MDRAM Engine | PCI `00:09.0` (`100C:3208`), `4 MB` MDRAM in dedicated `108.0 MHz` 4-bank 64-byte interleaved external GPIO SDRAM fronted by a `12`-M10K on-chip MoSys MDRAM cache/WC/scanout controller, `1.0 cyc/beat` 64-bit host-bus LFB/`0xA0000` fastpath, `ACL` 2D accelerator (256-entry ROP3, BitBLT, pattern fill, color-key transparency, color expansion, Bresenham line draw), integrated `135 MHz` TrueColor CLKDAC (`8/15/16/24/32 bpp`, `64x64x2` hardware sprite), and baked `32 KB` VBE 2.0 Option ROM |
| **PCI & ISA Ethernet (All 3 `.rbf` builds)** | Realtek `RTL8029AS` + Optional ISA `NE2000` | PCI `00:0B.0` (`10EC:8029`) plus OSD-selectable legacy ISA `0x300..0x31F` `NE2000` alias (`Off`, `IRQ 10`, `IRQ 9`, `IRQ 3`), `DP8390`-compatible engine, `16 KB` on-chip M10K packet ring + `64 KB` HPS DDR3 ring mailbox (`0x1FF0_0000`, magic `"PPCETH01"`), routed via lowest-priority single-beat chipset slot on `PentiumPC_ET6000.rbf` so `L2 -> DDR3` keeps zero arbiter latency |
| **Audio (`PentiumPC.rbf`)** | Sound Blaster AWE32 PnP (`CTL0044`) | ISA PnP v1.0a (`LDN 0` SB16/MPU/OPL3, `LDN 1` Gameport, `LDN 2` EMU8000; boots active at `0x220`, IRQ 5, DMA 1/5, `0x388`, `0x620`/`0xA20`/`0xE20`), `SB16 DSP v4.05`, `CT1745` Mixer, `YMF262` OPL3, 32-voice `EMU8000` (`1 MB` ROM + `28 MB` sample RAM + `32 KB` 24-bit FX delay tank in external GPIO SDRAM) |
| **Audio (`PentiumPC_GUS.rbf`)** | Gravis UltraSound Classic + SB16 | 32-voice `ICS GF1` (`0x240`/`0x340`, IRQ 11, DMA 7, `1 MB` DRAM in external GPIO SDRAM, `617.4 kHz` voice clock) co-resident with `SB16 DSP v4.05` + `YMF262` OPL3 |
| **Audio (`PentiumPC_ET6000.rbf`)** | Sound Blaster 16 PnP (`CTL0028` / `CTL0001`) | ISA PnP v1.0a (`LDN 0` `CTL0001` SB16/MPU/OPL3, `LDN 1` `CTL7001` Gameport; boots active at `0x220`, IRQ 5, DMA 1/5, `0x388`, `0x200..0x207`), `SB16 DSP v4.05`, `CT1745` Mixer (with Red Book CD-DA mixing on `0x28`/`0x36`/`0x37`/`0x3C`), `YMF262` OPL3, and Intelligent-mode `MPU-401` (`0x330`), requiring zero external audio SDRAM |

---

## Cyclone V (`5CSEBA6U23I7`) Post-Fit Resource Utilization & 4-Corner STA

All three release bitstreams are compiled from the same unified RTL repository in Quartus Prime `17.0.2 Build 602` (`PentiumPC.qsf`, `PentiumPC_GUS.qsf` with `PENTIUM_SOUND_GUS=1`, and `PentiumPC_ET6000.qsf` with `PENTIUM_VIDEO_ET6000=1`) and close **172 / 172** TimeQuest checks (`WNS >= 0.000 ns`, `TNS = 0.000 ns`, `0` M10K drops) across all four PVT corners (`Slow 1100mV 100C`, `Slow 1100mV -40C`, `Fast 1100mV 100C`, `Fast 1100mV -40C`) at `80.0 MHz` `clk_cpu`, `108.0 MHz` `clk_vga`, `108.0 MHz` (`PentiumPC_ET6000.rbf`) or `90.3168 MHz` (Matrox builds) `clk_sdram`, `45.1584 MHz` `clk_aud`, and `148.54 MHz` `clk_hdmi`.

| Metric | `PentiumPC.rbf` (AWE32, Seed 40) | `PentiumPC_GUS.rbf` (GUS, Seed 60) | `PentiumPC_ET6000.rbf` (ET6000, Seed 59) | Cyclone V Limit |
|---|---:|---:|---:|---:|
| **ALMs** | `40,779` (`97%`) | `39,984` (`95%`) | `41,352` (`99%`) | `41,910` |
| **Registers** | `38,128` | `37,408` | `40,085` | — |
| **M10K RAM Blocks** | `539` (`97%`, `0` drops) | `533` (`96%`, `0` drops) | `553` (`100%`, `0` drops) | `553` |
| **Block Memory Bits** | `3,865,711` (`68%`) | `3,831,799` (`68%`) | `4,412,384` (`78%`) | `5,662,720` |
| **DSP Blocks** | `51` (`46%`) | `43` (`38%`) | `45` (`40%`) | `112` |
| **PLLs** | `5` (`83%`) | `5` (`83%`) | `5` (`83%`) | `6` |
| **4-Corner STA Checks Passed** | `172 / 172` (`TNS = 0.000 ns`) | `172 / 172` (`TNS = 0.000 ns`) | `172 / 172` (`TNS = 0.000 ns`) | `172` |
| **`80.0 MHz` `clk_cpu` Setup WNS** | **`+0.135 ns`** *(Slow 100C; `+0.139 ns` Slow -40C)* | **`+0.053 ns`** *(Slow 100C; `+0.125 ns` Slow -40C)* | **`+0.195 ns`** *(Slow 100C; `+0.225 ns` Slow -40C)* | `>= 0.000 ns` |
| **`clk_sdram` / `clk_vga` Setup WNS** | **`+0.924 ns`** *(`90.32 MHz` SDRAM, Slow 100C)* | **`+0.701 ns`** *(`90.32 MHz` SDRAM, Slow 100C)* | **`+0.428 ns`** *(`108.0 MHz` `pll_vram`, Slow 100C)* | `>= 0.000 ns` |
| **`148.54 MHz` `pll_hdmi` Setup WNS** | **`+0.029 ns`** *(Slow -40C; `+0.124 ns` Slow 100C)* | **`+0.055 ns`** *(Slow -40C; `+0.368 ns` Slow 100C)* | **`+0.077 ns`** *(Slow -40C; `+0.227 ns` Slow 100C)* | `>= 0.000 ns` |
| **Worst Setup WNS (All Clocks)** | **`+0.029 ns`** *(Slow -40C, `pll_hdmi`)* | **`+0.053 ns`** *(Slow 100C, `clk_cpu`)* | **`+0.077 ns`** *(Slow -40C, `pll_hdmi`)* | `>= 0.000 ns` |
| **Worst Hold WNS (All Clocks)** | **`+0.109 ns`** *(Fast -40C, `clk_cpu`)* | **`+0.117 ns`** *(Fast -40C, `clk_aud`/`clk_vga`; `clk_cpu +0.121 ns`)* | **`+0.092 ns`** *(Fast -40C, `pll_vram`)* | `>= 0.000 ns` |
| **Worst Recovery / Removal / MPW** | `+3.450` / `+0.546` / `+0.461 ns` | `+3.575` / `+0.497` / `+0.461 ns` | `+3.945` / `+0.572` / `+0.625 ns` | `>= 0.000 ns` |

---

## ROM Layout & Building Firmware

Place optional firmware ROM overrides in `/media/fat/games/Pentium-PC/` on the MiSTer SD card. All three bitstreams include a baked-in `64 KB` Socket 7 SeaBIOS image (`rel-1.16.3`, `0xF0000..0xFFFFF`) unpacked from on-chip M10Ks into `DDR3_BIOS_BASE` at power-on reset, and automatically override it whenever a `128 KB` or `256 KB` `/media/fat/games/Pentium-PC/boot0.rom` (such as retail Award Modular BIOS v4.51PG) is present:

| File | Size | `ioctl_index` | Used By | Purpose |
|---|---:|---:|---|---|
| `/media/fat/games/Pentium-PC/boot0.rom` | `128 KB` or `256 KB` | `0x00` | All 3 `.rbf` builds *(optional)* | Optional external System BIOS override (retail 128 KB or 256 KB Socket 7 Intel 430TX Award Modular BIOS v4.51PG or custom `boot0.rom`; 128 KB images auto-mirror across `0x00000..0x3FFFF`); when absent, the baked-in `64 KB` Socket 7 SeaBIOS boots automatically |
| `/media/fat/games/Pentium-PC/boot1.rom` | `64 KB` | `0x40` | `PentiumPC.rbf`, `PentiumPC_GUS.rbf` | Matrox `MGA-2064W` PCI VGA / VESA VBE 2.0 Option ROM (`102B:0519`); automatically ignored by `PentiumPC_ET6000.rbf` |
| `/media/fat/games/Pentium-PC/boot2.rom` | `1 MB` | `0x80` | `PentiumPC.rbf` *(optional)* | Creative `EMU8000` 1 MB General MIDI Wave ROM; automatically ignored by `PentiumPC_GUS.rbf` and `PentiumPC_ET6000.rbf` |

> [!NOTE]
> - **Baked-In `64 KB` SeaBIOS & Automatic `128 KB` / `256 KB` `boot0.rom` Override**: On cold boot, `rtl/chipset/seabios_bios_rom.sv` unpacks a baked-in `64 KB` Socket 7 SeaBIOS (`rel-1.16.3`, recognizing both `440FX` and `430TX` Northbridge IDs and keeping `0xD0000..0xEFFFF` completely clear for `EMM386` upper memory blocks) from `29` M10Ks into `DDR3_BIOS_BASE` (`0x2480_0000..0x2483_FFFF`), so `PentiumPC_ET6000.rbf` boots out of the box with zero external ROM files. If `/media/fat/games/Pentium-PC/boot0.rom` (`128 KB` or `256 KB`, e.g. retail Award Modular BIOS v4.51PG) is present, MiSTer's `ioctl_index 0x00` download aborts/overwrites the baked-in SeaBIOS (mirroring `< 128 KB` offsets to `0x20000..0x3FFFF` automatically) and boots `boot0.rom` instead.
> - **`PentiumPC_ET6000.rbf` Built-In VBE 2.0 Video BIOS**: `PentiumPC_ET6000.rbf` only checks for optional `boot0.rom` in `/media/fat/games/Pentium-PC/` and automatically ignores `boot1.rom` and `boot2.rom` if they are present in the folder. During power-on reset, `PentiumPC_ET6000.rbf` unpacks its built-in `32 KB` Tseng Labs `ET6000` VBE 2.0 Option ROM (`100C:3208`) from on-chip M10Ks into external SDRAM (`0x40_0000..0x40_FFFF`) before releasing CPU reset.
> - **External MiSTer SDRAM Module Requirement**: An external MiSTer SDRAM module (`32 MB` or `128 MB`) is **required** on `PentiumPC_ET6000.rbf` for `ET6000` `4 MB` MDRAM video memory, and on `PentiumPC.rbf` / `PentiumPC_GUS.rbf` for `EMU8000` and `GF1` wavetable memory.
> - **Optional `boot2.rom` on `PentiumPC.rbf`**: `PentiumPC.rbf` boots cleanly without `boot2.rom`; `SB16` digital PCM, `YMF262` OPL3 FM, and RAM-loaded `EMU8000` samples/SoundFonts continue to work normally while built-in General MIDI ROM patches stay silent.

### Building `boot0.rom` and `boot1.rom` from Source

The repository includes [`fw/build_seabios.sh`](fw/build_seabios.sh) to fetch and build open-source SeaBIOS `rel-1.16.3` configured for this Socket 7 platform:

```bash
./fw/build_seabios.sh
# Outputs:
#   fw/roms/boot0.rom (256 KB image carrying 64 KB system BIOS in 0xF0000..0xFFFFF)
#   fw/roms/boot1.rom (64 KB VBE 2.0 Option ROM for 102B:0519)
```

The build script patches SeaBIOS to recognize both Intel `82441FX` (`0x1237`) and Intel `82439TX` (`0x7100`) Northbridge IDs for PAM shadow unlock/lock and PIIX PCI IRQ routing, and updates `ata_try_dma()` so that `INT 13h` disk requests originating from Virtual-8086 mode (`CR0.PE = 1`) fall back cleanly to ATA PIO instead of handing paged V86 linear addresses to `PIIX4` Bus-Master DMA. Real-mode DOS boots and native 32-bit OS drivers continue using full `SFF-8038i` Bus-Master DMA.

---

## OSD Options

- **Storage Drives**:
  - `Floppy A:` / `Floppy B:` — `.IMG`, `.IMA`, `.FLP`
  - `IDE 0 Master (HDD)`, `IDE 0 Slave (HDD)`, `IDE 1 Slave (HDD)` — `.VHD`, `.IMG`
  - `IDE 1 Master (CD-ROM)` — `.ISO`, `.CUE`/`.BIN`, `.CHD` (including multi-track Red Book CD-DA audio streaming)
- **`Audio Card`**:
  - On `PentiumPC.rbf`: `AWE32 + SB16` *(default)*, `SB16 + OPL3 Only`, `Off`
  - On `PentiumPC_GUS.rbf`: `GUS + SB16` *(default)*, `GUS Only`, `SB16 + OPL3 Only`, `Off`
  - On `PentiumPC_ET6000.rbf`: `SB16 + OPL3` *(default)*, `Off`
- **`CPU Frequency`**:
  - On `PentiumPC.rbf` & `PentiumPC_GUS.rbf`: `80 MHz` *(default, 4-corner STA signoff)*, `85 MHz (Turbo)`, `90 MHz (Turbo)`, `100 MHz (Turbo)`.
  - On `PentiumPC_ET6000.rbf`: `80 MHz` *(default, 4-corner STA signoff)*, `85 MHz (Turbo)`, `90 MHz (Turbo)`, `95 MHz (Turbo)`, `100 MHz (Turbo)`, `105 MHz (Turbo)`, `110 MHz (Turbo)`, `120 MHz (Turbo)`.
  - Switching frequencies triggers Cyclone V dynamic PLL reconfiguration (`rtl/cpu_pll_reconfig.sv`), rescales peripheral timer/baud NCOs, and automatically switches the PCI divider to `3:1` at `90 MHz` and above (`30.0..40.0 MHz`).
- **`CPU Throttle`** *(on `PentiumPC_ET6000.rbf`)*: `Full Speed` *(default)*, `486DX2-66`, `486DX-33`, `386DX-25`, `XT 4.77 MHz`. Applies fractional Bresenham pipeline duty-cycle throttling for speed-sensitive early DOS games without altering bus or timer frequencies.
- **`Memory`**: `256MB` *(default, recommended for Windows 95 / 98 / NT 4.0)*, `128MB`, `64MB`, `32MB`, `16MB`.
- **`Chipset ID`**: `440FX (1237)` *(default, matches SeaBIOS PCI/PAM defaults out of the box)* or `430TX (7100)`.
- **`PCI Ratio`**: `2:1 (Auto)` *(default: `40.0 MHz` @ `80 MHz`, `42.5 MHz` @ `85 MHz`, auto-`3:1` at `>= 90 MHz`)* or `Force 3:1`.
- **`Fast VGA A0000 WC`**: `Off` *(default)*, `On`. Enables an optional 64-bit write-combining fastpath for linear `0xA0000` Mode 13h titles while keeping `Off` as the power-on default for strict planar Mode-X / VGA latch ordering.
- **`Ethernet Link`**: `Shared (eth0)` *(default)*, `Off`, `Dedicated (eth1)`, `MACVLAN`, `TAP`. Configures how the `RTL8029AS` / `NE2000` NIC's `0x1FF0_0000` DDR3 ring mailbox attaches to the HPS Ethernet bridge across all three bitstreams.
- **`ISA NE2000 (0x300)`**: `Off` *(default)*, `IRQ 10`, `IRQ 9`, `IRQ 3`. Exposes an optional legacy ISA `0x300..0x31F` `NE2000` I/O & IRQ alias sharing the `DP8390` engine and `16 KB` packet ring for classic DOS `NE2000.COM` packet and IPX drivers while remaining completely unclaimed when set to `Off`.
- **`Shared Folder`**: `On` *(default)*, `Off`. Maps physical `0x000CE000..0x000CFFFF` (`8 KB` UMA window) uncacheably (`KEN# = 1`) to HPS DDR3 `0x300CE000..0x300CFFFF` for MiSTer `MISTERFS.EXE` DOS host shared-folder access; set to `Off` to return `0xCE000..0xCFFFF` to normal `430TX` `PAM4` control.
- **`Aspect Ratio`**: `Original` (4:3), `Full Screen`, `[ARC1]`, `[ARC2]`.
- **`Stereo Mix`**: `None`, `25%`, `50%`, `100% (Mono)`.
- **`Reset PC`**: Asserts platform soft-reset, safely draining in-flight DDR3 bursts, silencing audio engines while preserving `boot2.rom` / unpacked Option ROM state in SDRAM, and blanking video immediately.
- **UART / MIDI & Roland MT-32 (`MidiLink` & `MT32-pi`)**:
  - **MiSTer `UART mode (MIDI)` (`MidiLink`)**: Selecting `Connection: MIDI` in the MiSTer system `UART mode` menu switches the HPS UART bridge from `COM1` (`115200` / `230400` / `460800` baud) to bidirectional 31,250-baud `MPU-401` (`0x330`) MIDI for built-in ARM `MUNT` (MT-32 / CM-32L, using ROMs in `/media/fat/linux/mt32-rom-data/`), built-in `FluidSynth` (SoundFonts in `/media/fat/linux/soundfonts/`), USB `mt32-pi`, USB-MIDI interfaces, and UDP/TCP `MidiLink`.
  - **External `USER_IO` `MT32-pi` HAT & Serial MIDI**: `sys/mt32pi.sv` drives 31,250-baud MIDI TX/RX on the `USER_IO` port and mixes 16-bit stereo I2S audio returned by an attached `mt32-pi` directly into `AUDIO_L/R`; when an `mt32-pi` responds over I2C, dynamic OSD controls (`MT32-pi On/Off`, `Synth: Munt/FluidSynth`, `Munt ROM: MT-32 v1/v2/CM-32L`, `SoundFont 0..7`, `Reset Notes`) appear automatically.

---

## Hardware Accuracy, Tradeoffs & Known Limitations

### What Is Hardware-Accurate
- **Full `P55C` Architectural Fidelity**: True 80-bit IEEE-754 x87 arithmetic (preserving 64-bit `FILD`/`FISTP` integer copies and `CW.PC` rounding), 57 MMX instructions aliased onto the x87 physical register file, full protected-mode segmentation/paging (`4 KB` and `4 MB` PSE pages), `VME`/`PVI`, `SMM` save/restore, and coherent `256 KB` L2 DMA snooping.
- **Hardware-Accurate IBM VGA CRTC & Attribute Controller Scanout**: Both the `MGA-2064W` and `ET6000` scanout engines implement cycle-accurate `AR13[3:0]` horizontal pel panning, `CR08[6:5]` byte panning and `CR08[4:0]` preset row scan (including sub-qword `start_addr[0]` half-qword Mode-X offsets), `CR09` maximum scan line and scan-doubling multi-scan, legacy VGA Line Compare (`CR18`/`CR07[4]`/`CR09[6]`) split-screen address/row-scan reset to `0` with `AR10[5]` Pixel Panning Mode (`PPM`) pan suppression, and 16-bit CRTC `MA[15:0]` address wraparound across planar, Chain-4, and odd/even text modes.
- **Native PCI & ISA Hardware Programming Models**: Standard Intel `430TX`/`PIIX4` PCI Type-1 config space (`PIIX4` at `00:01.0..3`), `PIRQ[A:D]#` routing, `SFF-8038i` PRDT Bus-Master IDE, Matrox `MGA-2064W` + `TVP3026` register/scanout/blitter architecture, Tseng Labs `ET6000` (`100C:3208`) `0x3CD`/`0x3CB` 4 MB banking + `ACL` 2D ROP3/BitBLT/color-expansion/line engine + integrated `135 MHz` TrueColor CLKDAC + PCI 2.1 `PCI_CMD.MEM_EN`-gated Option ROM BAR `0x30`, `CTL0044`/`CTL0028` ISA PnP v1.0a resource enumeration, `EMU8000` 4-point Remez FIR pitch interpolation + resonant LPF + 24-bit FX engine, and `ICS GF1` exact `617.4 kHz` voice clock scaling.
- **Retail Socket 7 BIOS Compatibility (`boot0.rom`)**: All three bitstreams boot unmodified retail Intel 430TX Award Modular BIOS v4.51PG out of the box alongside open-source SeaBIOS, backed by `MC146818A` RTC `UIP` timing, pre-seeded checksum-valid CMOS defaults with warm-reset NVRAM persistence, `PIIX4` at `00:01.0..3`, ISA PnP v1.0a auto-configuration, and `82077AA` single-`SIS` reset polling.
- **Verbatim `Template_MiSTer` Framework**: The `sys/` directory is kept unmodified from `Template_MiSTer`, and HPS DDR3 allocations strictly avoid the `ascal` HDMI framebuffer window (`0x2000_0000..0x207F_FFFF`).

### Candid Cyclone V Engineering Tradeoffs & Gaps
1. **Three Purpose-Built `.rbf` Bitstreams from Unified RTL**: Fitting the `P55C` CPU, 80-bit x87/MMX, `256 KB` on-chip L2, `430TX`/`PIIX4`, Super I/O, PCI SVGA accelerator, `RTL8029AS`/ISA `NE2000` Ethernet, Red Book CD-DA, baked-in `64 KB` SeaBIOS, audio subsystem, and MiSTer `ascal` framework inside Cyclone V's `41,910` ALMs (`95%–99%`) and `553` M10Ks (`96%–100%`) requires splitting the release builds along clear workload lines: `PentiumPC.rbf` (Workstation AWE32 + Matrox + Ethernet), `PentiumPC_GUS.rbf` (Workstation GUS + SB16 + Matrox + Ethernet), and `PentiumPC_ET6000.rbf` (DOS Performance `ET6000` + `SB16 + OPL3` + Ethernet).
2. **`PentiumPC_ET6000.rbf` (`DOS_ULTIMATE=1`) Cache & Peripheral Tradeoffs**: To maximize DOS real-mode/protected-mode game frame rates and VESA LFB bandwidth, `PentiumPC_ET6000.rbf` enlarges the CPU caches to `32 KB` L1I + `32 KB` L1D (with hardware page-color `[12]` alias tracking for PIPT residency) and a `1024`-entry BTB — double an authentic `P55C`'s `16 KB` / `16 KB` L1 caches — while adding a hardware next-line L2 stream prefetcher, an extra `M2A/M2B` pipeline stage, and a 5-DSP x87/MMX pipeline. To give the `ET6000`'s `12`-M10K MDRAM engine 100% dedicated `108.0 MHz` 4-bank interleaved external GPIO SDRAM bandwidth and give the `256 KB` L2 cache a direct zero-arbiter connection to HPS DDR3, SDRAM-backed `EMU8000`/`GF1` wavetable synthesis is omitted in `PentiumPC_ET6000.rbf` (while `SB16 DSP v4.05` PnP, `YMF262` OPL3, `MPU-401` external MIDI, Red Book CD-DA, and `RTL8029AS` PCI + ISA `0x300` `NE2000` Ethernet remain active, with single-beat `0x1FF0_0000` NIC mailbox transfers routed through lowest-priority chipset read slot `2'd3` for zero added L2 miss cycles). Use `PentiumPC.rbf` or `PentiumPC_GUS.rbf` when strict `16 KB`/`16 KB` `P55C` L1 sizing, `8 MB` Matrox `MGA-2064W` 3D/GUI acceleration, or `EMU8000`/`GF1` wavetable audio is desired.
3. **In-Order Single-Issue Pipeline vs. Dual-Issue `U+V`**: Full variable-length x86 `U+V` dual-issue decode and dual-ported L1D would consume `~7,000–9,000` extra ALMs on Cyclone V and roughly halve `fmax`. The single-issue pipeline at `80.0 MHz` (8-stage on Matrox builds; 9-stage `M2A/M2B` retimed on `PentiumPC_ET6000.rbf`) with `0-cycle` load-use forwarding, BTB/RAS, and `256 KB` on-chip L2 achieves higher real-world throughput while fitting alongside the full PCI motherboard.
4. **SeaBIOS Virtual-8086 `INT 13h` PIO Fallback**: Unmodified SeaBIOS attempts `SFF-8038i` Bus-Master DMA even when `INT 13h` is invoked from Virtual-8086 mode (such as during Windows 95 real-mode/V86 disk accesses), where `ES:BX` is a paged linear address rather than a physical PRDT address. [`fw/build_seabios.sh`](fw/build_seabios.sh) patches SeaBIOS to fall back to PIO whenever `CR0.PE = 1`.
5. **Overclocked Turbo Presets (`85..100 MHz` Matrox / `85..120 MHz` ET6000)**: Strict 4-corner TimeQuest signoff across all three bitstreams is at `80.0 MHz` `clk_cpu` (`+0.195 ns` Slow 100C / `+0.225 ns` Slow -40C `clk_cpu` setup slack on `PentiumPC_ET6000.rbf`). The `85..100 MHz` (Matrox) and `85..120 MHz` (`PentiumPC_ET6000.rbf`) OSD Turbo presets rely on positive silicon margin on individual DE10-Nano boards; drop back toward `80 MHz` if instability occurs (especially under 32-bit paged OSes such as Windows 95).
6. **Peripheral Stubs & Scope Limits**:
   - `PIIX4` Fn 2 UHCI USB (`00:01.2`) and `LM78` hardware monitor (`0x295/0x296`) are register-level stubs for clean OS Plug-and-Play enumeration; there is no live USB host controller or analog sensor block.
   - Matrox `MGA-2064W` `STORM` implements hardware 2D acceleration and untextured 3D Gouraud/Z-buffer rendering matching original Millennium silicon (hardware texture mapping was not part of the MGA-2064W).
   - `RTL8029AS` / ISA `NE2000` live network bridging (across all three bitstreams) and multi-track ATAPI Red Book CD-DA streaming depend on matching HPS support (`0x1FF0_0000` `"PPCETH01"` mailbox and slot-4 optical TOC/CD-DA handler) in `Main_MiSTer`; without an HPS bridge daemon, the NIC still enumerates and passes local loopback/register diagnostics cleanly.

---

## License & Attribution

- **License**: All original core RTL, firmware build scripts, and documentation in this repository are licensed under **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)**.
- **Framework Attribution**: The `sys/` framework (`sys_top`, `ascal`, `hps_io`, and build scaffolding) is taken verbatim from [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer).
- **Firmware Attribution**: System BIOS (`boot0.rom`) and Matrox VGA/VBE Option ROM (`boot1.rom`) can be built locally from the open-source [SeaBIOS](https://www.seabios.org/) project (`rel-1.16.3`, LGPLv3) via [`fw/build_seabios.sh`](fw/build_seabios.sh).
- **Hardware Reference Documentation**: All SoC blocks in `rtl/` were designed clean-sheet against original vendor hardware manuals and bus specifications (Intel Pentium Processor Family / P55C Developer's Manual, Intel 82439TX & 82371AB PIIX4 datasheets, PCI Local Bus Specification Rev 2.1, SFF-8038i & ATA/ATAPI-4, Winbond W83977TF & Intel 82077AA datasheets, IBM VGA Technical Reference Manual, VESA VBE Core Standard v2.0, Matrox MGA-2064W Developer Specification & TI TVP3026 Data Manual, Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book 1996 & MoSys MD908 Multibank DRAM Datasheet 1996, JEDEC SDR SDRAM JESD79 / PC100 specifications, Realtek RTL8029AS & National Semiconductor DP8390D datasheets, E-mu EMU8000 Programmer's Guide & US Patents 5,111,727 / 5,170,369 / 5,342,990, Yamaha YMF262 OPL3, Creative SB16 & ISA PnP v1.0a specs, and Advanced Gravis UltraSound GF1 Lowlevel ToolKit v2.22).
