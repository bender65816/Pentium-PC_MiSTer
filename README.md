# Pentium-PC_MiSTer

1997 Socket 7 Intel Pentium MMX (`P55C`) PC core for MiSTer FPGA (DE10-Nano Cyclone V SE), led by the **Tseng Labs ET6000** flagship edition.

The **ET6000 edition (`PentiumPC_ET6000.rbf`)** recreates a late-1990s DOS and Windows 95 Pentium MMX gaming and workstation PC in clean-sheet SystemVerilog. It pairs an `80.0 MHz` 4-corner timing-closed Intel Pentium MMX (`P55C`) CPU, 80-bit IEEE-754 x87 FPU, 64-bit MMX SIMD, `256 KB` on-chip write-back L2 cache, and Intel `430TX` / `PIIX4` PCI chipset with a **Tseng Labs `ET6000` PCI SVGA accelerator** backed by `4 MB` of dedicated `108.0 MHz` 4-bank interleaved SDRAM MDRAM and a `12`-M10K on-chip cache/write-combining engine. It boots straight out of the box with baked-in open-source Socket 7 SeaBIOS, while also booting unmodified retail Socket 7 Award Modular BIOS v4.51PG whenever `boot0.rom` is provided.

From the same unified RTL codebase, two companion **Workstation Editions** swap the `ET6000` for a Matrox Millennium `MGA-2064W` (`8 MB` WRAM in HPS DDR3) to dedicate external SDRAM to wavetable audio: **Sound Blaster AWE32 PnP (`PentiumPC.rbf`)** and **Gravis UltraSound Classic (`PentiumPC_GUS.rbf`)**.

## What Works (`PentiumPC_ET6000` Flagship)

- **Out-of-the-Box Boot + Retail Award BIOS Support**: Includes a baked-in open-source Socket 7 SeaBIOS (`rel-1.16.3`), so `PentiumPC_ET6000.rbf` boots straight out of the box with no external ROM files required. Dropping an optional `128 KB` or `256 KB` `/media/fat/games/Pentium-PC/boot0.rom` (such as retail Intel 430TX Award Modular BIOS v4.51PG) overrides SeaBIOS automatically.
- **Tseng Labs `ET6000` PCI Graphics (`100C:3208`)**: Dedicated `4 MB` MDRAM in `108.0 MHz` 4-bank 64-byte interleaved external GPIO SDRAM fronted by a `12`-M10K on-chip MoSys MDRAM cache, write-combining, and scanout engine; `1.0 cyc/beat` 64-bit host-bus LFB/`0xA0000` fastpath; `ACL` 2D accelerator (256-entry ROP3, BitBLT, pattern fill, color-key transparency, color expansion, Bresenham line draw); integrated `135 MHz` TrueColor CLKDAC (`8/15/16/24/32 bpp`, `64x64x2` hardware cursor); and cycle-accurate IBM VGA CRTC/Attribute scanout (Mode-X, pel panning, preset row scan, and Line Compare split-screen).
- **High-Throughput `P55C` CPU, 80-Bit x87 & MMX**: Full `P55C` (`CPUID 0x0000_0543`) integer, protected-mode, paging (`4 KB` and `4 MB` PSE), `VME`/`PVI`, `SMM`, 80-bit extended-precision x87 (`0-cycle FXCH`), and all 57 MMX instructions; expanded `32 KB` L1I + `32 KB` L1D, `1024`-entry BTB, `256 KB` L2 cache with hardware next-line stream prefetcher, direct zero-arbiter `L2 -> DDR3` attachment, `80 MHz` 4-corner signoff (`85..120 MHz` live OSD Turbo presets), and OSD `CPU Throttle` (`486DX2-66` down to `XT 4.77 MHz`) for speed-sensitive early DOS games.
- **Audio, MIDI & Red Book CD-DA**:
  - Sound Blaster 16 PnP (`CTL0028` / `CTL0001`: `SB16 DSP v4.05`, `CT1745` mixer, `YMF262` OPL3 FM, `0x220`, IRQ 5, DMA 1/5, `0x388`).
  - Bidirectional 31,250-baud Intelligent-mode + UART-mode `MPU-401` (`0x330`, IRQ 9) supporting Roland MT-32 / General MIDI over MiSTer `MidiLink` (`UART mode -> MIDI` for ARM `MUNT`, `FluidSynth`, USB-MIDI, and network MIDI) and external `USER_IO` `MT32-pi` HATs with automatic OSD synth controls.
  - Multi-track `SFF-8020i` ATAPI CD-ROM with 44.1 kHz stereo Red Book CD-DA audio streaming mixed through the `CT1745` CD channel.
- **Storage & Chipset**: Intel `82439TX` + `82371AB` (`PIIX4`) PCI 2.1 chipset (`8086:1237` / `8086:7100` selectable), `PIRQ[A:D]#` routing, dual UDMA/33 `SFF-8038i` Bus-Master IDE (3 hard disks + 1 ATAPI CD-ROM supporting `.iso`, `.cue`/`.bin`, and `.chd`), dual `82077AA` floppy drives (`A:`/`B:`), `16..256 MB` RAM in HPS DDR3, `MC146818A` RTC/CMOS synced to HPS time, Winbond `W83977TF` Super I/O, `COM1` serial, `LPT1`, dual gameport, and PS/2 keyboard + ImPS/2 scroll-wheel mouse.
- **PCI & ISA Ethernet**: Realtek `RTL8029AS` PCI NIC (`00:0B.0`, `10EC:8029`) plus optional OSD-selectable legacy ISA `0x300` `NE2000` alias (`IRQ 10`/`9`/`3`) for DOS packet/IPX drivers and Windows 95 TCP/IP networking (Shared `eth0`, Dedicated `eth1`, `MACVLAN`, `TAP`).

## Companion Workstation Editions

| Bitstream (`releases/`) | Graphics | Audio | Best For |
|---|---|---|---|
| **`Pentium-PC_ET6000-bender-beta_20261227.rbf`** *(Recommended)* | Tseng Labs `ET6000` (`4 MB` dedicated `108 MHz` SDRAM MDRAM) | `SB16` PnP + `YMF262` OPL3 + `MPU-401` (`MT32-pi` / `MidiLink`) + CD-DA | Fastest DOS/SVGA and Windows 95 2D performance, expanded `32 KB` L1 + L2 prefetcher, `CPU Throttle`, and `80..120 MHz` Turbo presets |
| **`Pentium-PC-bender-beta_20261226.rbf`** | Matrox Millennium `MGA-2064W` (`8 MB` WRAM in DDR3, `TVP3026`, `STORM` 2D/3D) | Sound Blaster AWE32 PnP (`EMU8000` 32-voice wavetable + `SB16` + `OPL3` + `MPU-401`) | Authentic `16 KB`/`16 KB` `P55C` L1 sizing, AWE32 wavetable/SoundFont synthesis, and `8 MB` Matrox graphics |
| **`Pentium-PC_GUS-bender-beta_20261226.rbf`** | Matrox Millennium `MGA-2064W` (`8 MB` WRAM in DDR3, `TVP3026`, `STORM` 2D/3D) | Gravis UltraSound Classic (`ICS GF1`, `1 MB` DRAM) + `SB16` + `OPL3` + `MPU-401` | DOS demoscene and games with native Gravis UltraSound support |

See [releases/README.md](releases/README.md) for full release notes and SHA-256 / MD5 checksums.

## Quick Start (`PentiumPC_ET6000`)

1. **Hardware Requirement**: An external MiSTer SDRAM module (`32 MB` or `128 MB`) is required (used as dedicated `108 MHz` MDRAM video memory on `Pentium-PC_ET6000`, and as `EMU8000`/`GF1` wavetable RAM on the Matrox editions).
2. **Copy the Core**: Place `Pentium-PC_ET6000-bender-beta_20261227.rbf` from [releases/](releases/) into `/media/fat/_Computer/`.
3. **Optional Companion `Main_MiSTer` Binary**: The core boots and runs disks, flat `.iso` CD-ROMs, audio, and MIDI on stock `Main_MiSTer`. Live `RTL8029AS`/ISA `NE2000` Ethernet bridging and `.cue`/`.bin`/`.chd` multi-track Red Book CD-DA streaming require a `Main_MiSTer` binary with Pentium-PC support (submitted upstream in [`MiSTer-devel/Main_MiSTer#1490`](https://github.com/MiSTer-devel/Main_MiSTer/pull/1490); prebuilt beta binary available in [`bender65816/Main_MiSTer`](https://github.com/bender65816/Main_MiSTer/tree/builds/releases)).
4. **Mount Media & Boot**:
   - Create `/media/fat/games/Pentium-PC/` and place your `.vhd`/`.img` hard disk images, `.img`/`.ima` floppies, and `.iso`/`.cue`/`.bin`/`.chd` CD images there.
   - Launch the core from the Computer menu — it boots directly with no extra ROM files needed.
   - Open the OSD (`F12`), mount your drives, and select **Reset PC** if you mounted a boot disk after POST.
5. **Optional ROM Overrides** (in `/media/fat/games/Pentium-PC/`):
   - `boot0.rom` (`128 KB` or `256 KB`, optional, all builds): Overrides the baked-in SeaBIOS (for example with retail Socket 7 Intel 430TX Award Modular BIOS v4.51PG).
   - `boot1.rom` (`64 KB`, Matrox builds only): Matrox `MGA-2064W` VBE 2.0 Option ROM (`102B:0519`); ignored by `PentiumPC_ET6000.rbf`.
   - `boot2.rom` (`1 MB`, `PentiumPC.rbf` AWE32 only, optional): Creative `EMU8000` 1 MB General MIDI Wave ROM; ignored by `PentiumPC_ET6000.rbf` and `PentiumPC_GUS.rbf`.
   - Open-source SeaBIOS `boot0.rom` and Matrox `boot1.rom` can also be built from source with `./fw/build_seabios.sh`.

## OSD Options

| Option | Values | Notes |
|---|---|---|
| Floppy A: / Floppy B: | `.img`, `.ima`, `.flp` | Dual `82077AA` floppy drives |
| IDE 0 Master / Slave, IDE 1 Slave | `.vhd`, `.img` | UDMA/33 `SFF-8038i` Bus-Master hard disks |
| IDE 1 Master (CD-ROM) | `.iso`, `.cue`, `.bin`, `.chd` | `SFF-8020i` ATAPI CD-ROM with multi-track Red Book CD-DA |
| Audio Card | `SB16 + OPL3`, `Off` *(ET6000)* | `AWE32 + SB16` on `PentiumPC.rbf`; `GUS + SB16` / `GUS Only` on `PentiumPC_GUS.rbf` |
| CPU Frequency | `80 MHz`, `85..120 MHz (Turbo)` *(ET6000)* | Live dynamic PLL switch (`80..100 MHz` on Matrox builds); auto-switches PCI to `3:1` at `>= 90 MHz` |
| CPU Throttle *(ET6000)* | `Full Speed`, `486DX2-66`, `486DX-33`, `386DX-25`, `XT 4.77 MHz` | Fractional pipeline duty-cycle throttling without altering timers |
| Memory | `256MB`, `128MB`, `64MB`, `32MB`, `16MB` | System RAM allocated in HPS DDR3 (`256MB` default) |
| Chipset ID | `440FX (1237)`, `430TX (7100)` | Northbridge PCI device ID strap (`440FX` default for SeaBIOS) |
| PCI Ratio | `2:1 (Auto)`, `Force 3:1` | PCI bus clock ratio |
| Fast VGA A0000 WC | `Off`, `On` | Optional 64-bit write-combining for linear Mode 13h (`Off` default for strict Mode-X) |
| Ethernet Link | `Shared (eth0)`, `Off`, `Dedicated (eth1)`, `MACVLAN`, `TAP` | Host Ethernet bridge mode for `RTL8029AS` / ISA `NE2000` |
| ISA NE2000 (0x300) | `Off`, `IRQ 10`, `IRQ 9`, `IRQ 3` | Legacy ISA `0x300..0x31F` `NE2000` alias for DOS packet/IPX drivers |
| Aspect Ratio | `Original`, `Full Screen`, `[ARC1]`, `[ARC2]` | 4:3 default or custom aspect ratio |
| Stereo Mix | `None`, `25%`, `50%`, `100% (Mono)` | Stereo crossfeed control |
| MT32-pi *(auto-shown when attached)* | On/Off, Synth, Munt ROM, SoundFont 0..7, Reset Notes | Live I2C control of an external `USER_IO` `mt32-pi` |
| Reset PC | Trigger | Safely drains DDR3 bursts, silences audio, and resets the PC |

## Hardware Architecture

For detailed internal bus contracts, clock domain rules, and CPU pipeline stages, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/P55C_CPU_ARCHITECTURE.md](docs/P55C_CPU_ARCHITECTURE.md).

- **P55C CPU, x87 FPU, MMX & Caches (`rtl/cpu/`, `rtl/fpu/`)**: In-order single-issue `P55C` pipeline (`9`-stage `M2A/M2B` retimed + 5-DSP x87/MMX pipeline on `PentiumPC_ET6000.rbf`; `8`-stage on Matrox builds), true 80-bit IEEE-754 x87 with `0-cycle FXCH` and Radix-4 `FDIV`/`FSQRT`, all 57 MMX instructions, `32`-entry ITLB + `64`-entry 4-way DTLB (`4 KB` and `4 MB` PSE), `16`-entry RAS, `256 KB` 4-way 64-bit write-back on-chip L2 cache with DMA snoop coherency (`32 KB` L1I + `32 KB` L1D + `1024`-entry BTB + L2 stream prefetcher + direct zero-arbiter `L2 -> DDR3` path on `PentiumPC_ET6000.rbf`).
- **Intel `430TX` / `PIIX4` Chipset & Super I/O (`rtl/chipset/`, `rtl/isa/`)**: PCI 2.1 Type-1 host bridge, `PIRQ[A:D]#` router, dual `8259A` PIC + `ELCR`, `8254` PIT, dual `8237A` DMA, `MC146818A` 256-byte RTC/CMOS, `APMC` SMI, dual `SFF-8038i` Bus-Master IDE + `SFF-8020i` ATAPI CD-ROM, ACPI `PMTMR` + SMBus SPD ROM, and Winbond `W83977TF` Super I/O (`82077AA` FDC, `LPT1`, dual `16550A` UARTs, `8042` ImPS/2 KBC, `MPU-401`, gameport).
- **Tseng Labs `ET6000` Video Engine (`rtl/video/`)**: PCI `00:09.0` (`100C:3208`), `4 MB` MDRAM in dedicated `108.0 MHz` 4-bank interleaved GPIO SDRAM fronted by a `12`-M10K MoSys MDRAM cache/WC/scanout controller, `0x3CD`/`0x3CB` banking, `ACL` 2D ROP3/BitBLT/color-expansion/line accelerator, and integrated `135 MHz` TrueColor CLKDAC.
- **Audio & Networking (`rtl/audio/`, `rtl/net/`)**: `SB16 DSP v4.05` + `CT1745` + `YMF262` OPL3 + ISA PnP v1.0a (`CTL0028`/`CTL0001` on ET6000; `EMU8000` AWE32 `CTL0044` on `PentiumPC.rbf`; `ICS GF1` on `PentiumPC_GUS.rbf`), `sys/mt32pi.sv` + `MidiLink` MIDI routing, and `RTL8029AS` PCI / ISA `NE2000` `DP8390` Ethernet with `16 KB` on-chip M10K packet ring and `64 KB` HPS DDR3 ring mailbox (`0x1FF0_0000`).

## Hardware Accuracy, Tradeoffs & Known Limitations

### What Is Hardware-Accurate
- **Vendor-Spec Register & Bus Fidelity**: I designed all RTL blocks clean-sheet from original vendor documentation — Intel (`P55C`, `82439TX`, `82371AB` PIIX4, `82077AA`), PCI 2.1, `SFF-8038i` / `ATA/ATAPI-4`, Winbond (`W83977TF`), IBM VGA, VESA VBE 2.0, Tseng Labs (`ET6000` 1996 Data Book) & MoSys (`MD908` MDRAM), Matrox (`MGA-2064W`) & TI (`TVP3026`), Realtek (`RTL8029AS`) & National Semiconductor (`DP8390D`), Creative (`SB16`, ISA PnP v1.0a, E-mu `EMU8000`), Yamaha (`YMF262`), and Gravis (`GF1`).
- **IBM VGA & PCI Accuracy**: Cycle-accurate `AR13` pel panning, `CR08` byte panning and preset row scan, `CR09` scan doubling, `CR18`/`CR07`/`CR09` Line Compare split-screen with `AR10[5]` PPM suppression, 16-bit CRTC `MA[15:0]` wraparound, `PCI_CMD.MEM_EN`-gated Option ROM BAR `0x30`, and out-of-the-box retail Intel 430TX Award Modular BIOS v4.51PG booting.
- **True 80-Bit x87 & Coherent L2**: Full 80-bit extended-precision floating-point arithmetic, all 57 P55C MMX opcodes aliased to the x87 register file, `4 KB` and `4 MB` PSE paging, `SMM`, and full DMA snoop coherency across the `256 KB` L2 cache.
- **Verbatim `Template_MiSTer` Framework**: `sys/` stays unmodified from `Template_MiSTer`, and HPS DDR3 allocations strictly avoid the `ascal` HDMI framebuffer window (`0x2000_0000..0x207F_FFFF`).

### Candid Cyclone V Engineering Tradeoffs & Gaps
- **ET6000 Expanded Caches & Dedicated SDRAM Tradeoff**: To maximize DOS/SVGA and Windows 95 2D throughput inside `41,910` ALMs and `553` M10Ks, `PentiumPC_ET6000.rbf` doubles the authentic `P55C` L1 caches to `32 KB` L1I + `32 KB` L1D with a `1024`-entry BTB and hardware next-line L2 stream prefetcher, and dedicates external GPIO SDRAM 100% to `ET6000` MDRAM (leaving a direct zero-arbiter `L2 -> DDR3` memory path). Because SDRAM is dedicated to video, SDRAM-backed `EMU8000` / `GF1` wavetable engines are omitted on `PentiumPC_ET6000.rbf` (while `SB16`, `OPL3`, `MPU-401` / `MT32-pi` / `MidiLink`, Red Book CD-DA, and `RTL8029AS`/ISA `NE2000` Ethernet remain active). Use `PentiumPC.rbf` or `PentiumPC_GUS.rbf` when authentic `16 KB`/`16 KB` L1 sizing, AWE32/GUS wavetable audio, or Matrox 3D is wanted.
- **Single-Issue Pipeline vs. Dual-Issue `U+V`**: Full variable-length x86 `U+V` dual-issue decode and dual-ported L1D would consume `~7,000–9,000` extra ALMs and sharply lower `fmax` on Cyclone V. A single-issue `80.0 MHz` pipeline with `0-cycle` load-use forwarding, BTB/RAS, and `256 KB` on-chip L2 delivers higher real-world throughput alongside the full PCI motherboard.
- **80 MHz 4-Corner Signoff vs. Turbo Presets**: Strict industrial 4-corner TimeQuest STA signoff (`-40 C` to `100 C`) is at `80.0 MHz` `clk_cpu`. The `85..120 MHz` (`ET6000`) and `85..100 MHz` (Matrox) OSD Turbo presets rely on individual DE10-Nano silicon margin at room temperature; step back toward `80 MHz` if instability appears under 32-bit paged OSes.
- **SeaBIOS V86 `INT 13h` PIO Fallback**: `./fw/build_seabios.sh` patches SeaBIOS `ata_try_dma()` to fall back to PIO whenever `CR0.PE = 1` so Virtual-8086 `INT 13h` calls never pass paged linear addresses to `PIIX4` Bus-Master DMA; real-mode DOS and native 32-bit drivers keep full Bus-Master DMA.
- **Stubs & Host Dependencies**: `PIIX4` Fn 2 UHCI USB (`00:01.2`) and `LM78` hardware monitor (`0x295/0x296`) are register-level stubs for clean OS PnP enumeration; Matrox `STORM` implements authentic untextured 3D Gouraud/Z-buffer rendering; live Ethernet and `.cue`/`.bin`/`.chd` Red Book CD-DA depend on matching `Main_MiSTer` HPS support (`#1490`), though the NIC still passes local loopback diagnostics on stock `Main_MiSTer`.

## Cyclone V (`5CSEBA6U23I7`) Fit & 4-Corner TimeQuest Timing

Compiled in Quartus Prime `17.0.2 Build 602` with `TIMEQUEST_MULTICORNER_ANALYSIS ON` across all four PVT corners (`Slow 1100mV 100C`, `Slow 1100mV -40C`, `Fast 1100mV 100C`, `Fast 1100mV -40C`). Every release bitstream closes **172 / 172** TimeQuest checks with **`0.000 ns` TNS** and **`0` M10K inference drops**.

### `Pentium-PC_ET6000` Flagship Release Utilization (Seed 2, `50d984f`)

| Resource | Used | Available | Utilization |
|---|---:|---:|---:|
| Logic Utilization (ALMs) | `41,417` | `41,910` | `99%` |
| Total Registers | `40,251` | — | — |
| Block Memory (M10K Blocks) | `553` | `553` | `100%` (`0` drops) |
| Block Memory Bits | `4,442,255` | `5,662,720` | `78%` |
| DSP Blocks | `44` | `112` | `39%` |
| Fractional PLLs | `5` | `6` | `83%` |

### 4-Corner TimeQuest Timing Summary (`80.0 MHz` Default `clk_cpu`, `172/172` PASS, `0.000 ns` TNS)

| Variant | ALMs (`/ 41,910`) | M10Ks (`/ 553`) | DSPs (`/ 112`) | `clk_cpu` Setup WNS | `pll_hdmi` / `pll_vram` Setup WNS | Worst Hold WNS |
|---|---:|---:|---:|---:|---:|---:|
| **`Pentium-PC_ET6000`** *(Seed 2)* | `41,417` (`99%`) | `553` (`100%`) | `44` (`39%`) | `+0.068 ns` *(Slow -40C; `+0.243 ns` Slow 100C)* | `+0.297 ns` `pll_hdmi` / `+0.427 ns` `108 MHz` `pll_vram` | `+0.060 ns` *(Fast -40C)* |
| **`Pentium-PC`** *(Matrox + AWE32, Seed 40)* | `40,779` (`97%`) | `539` (`97%`) | `51` (`46%`) | `+0.135 ns` *(Slow 100C; `+0.139 ns` Slow -40C)* | `+0.029 ns` `pll_hdmi` *(Slow -40C)* | `+0.109 ns` *(Fast -40C)* |
| **`Pentium-PC_GUS`** *(Matrox + GUS, Seed 60)* | `39,984` (`95%`) | `533` (`96%`) | `43` (`38%`) | `+0.053 ns` *(Slow 100C; `+0.125 ns` Slow -40C)* | `+0.055 ns` `pll_hdmi` *(Slow -40C)* | `+0.117 ns` *(Fast -40C)* |

## Building

```sh
# Primary flagship build (Tseng Labs ET6000)
quartus_sh --flow compile PentiumPC -c PentiumPC_ET6000

# Companion Workstation builds (Matrox MGA-2064W + AWE32 / GUS)
quartus_sh --flow compile PentiumPC -c PentiumPC
quartus_sh --flow compile PentiumPC -c PentiumPC_GUS
```

## License & Attribution

- **Core RTL, simulation, firmware scripts, and documentation**: Copyright (c) 2026 bender, licensed under the **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)** — see [LICENSE](LICENSE).
- **MiSTer Framework**: Files in `sys/` are taken verbatim from [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer) by Alexey Melnikov (Sorgelig) and contributors under their respective GPL/LGPL/permissive headers.
- **Open-Source Firmware**: System BIOS (`boot0.rom`) and Matrox VGA/VBE Option ROM (`boot1.rom`) can be built from [SeaBIOS](https://www.seabios.org/) (`rel-1.16.3`, LGPLv3) via [`fw/build_seabios.sh`](fw/build_seabios.sh).

## Trademarks

`Pentium-PC_MiSTer` is an independent, unofficial open-source hardware recreation for MiSTer FPGA and is not affiliated with, endorsed by, or sponsored by Intel, Tseng Labs, MoSys, Matrox, Texas Instruments, Winbond, Realtek, Creative Technology, E-mu Systems, Yamaha, Gravis, Roland, or Microsoft. Pentium, MMX, Sound Blaster, AWE32, Gravis UltraSound, ET6000, Millennium, and other product names are trademarks of their respective owners and are used solely for hardware identification.
