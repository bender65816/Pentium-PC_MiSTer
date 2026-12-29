# Pentium-PC MiSTer Beta Releases

This directory holds pre-built Cyclone V (`5CSEBA6U23I7`) beta bitstreams for `Pentium-PC_MiSTer`. All three variants are compiled from **100% unified RTL** using Quartus Prime `17.0.2 Build 602` and pass **172 / 172** 4-corner TimeQuest STA checks (`TNS = 0.000`) at `80.0 MHz` default (`85..100 MHz` Turbo on Matrox variants; `85..120 MHz` Turbo on `Pentium-PC_ET6000`).

---

## 2026-12-29 Beta Release (ET6000 RTL8029AS / ISA NE2000 NIC & Per-Device MAC, Win95 PIIX3 IDE/CD-ROM & Type-0 BAR Fix, Live Floppy/CD Hot-Swap, OSD Drive Labels, Strike Commander Mouse & OPL3 Pacing)

- **Release Date**: `2026-12-29`
- **Source Commit**: `cb6952cb8a8b62cfc42e82dd3619c4f283dbd7d7` (`Pentium-PC_ET6000`); `8bf0077b088f23cb37a9e54bbf859f5eb187de19` (`Pentium-PC`, `Pentium-PC_GUS`)
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Video & Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC_ET6000-bender-beta_20261229.rbf` | **DOS Performance Edition**: Tseng Labs `ET6000` (`4 MB` `108 MHz` SDRAM MDRAM) + Baked-In `64 KB` SeaBIOS (`128 KB`/`256 KB` `boot0.rom` override) + `MISTERFS.EXE` `0xCE000` Shared Folder + `8042` Inter-Byte `OBF` Holdoff + Roland MT-32 (`MidiLink` + `MT32-pi` + OOB `0x330` `MPU-401`) + `RTL8029AS` / ISA `NE2000` + Live Floppy/ATAPI Hot-Swap + Multi-Track CD-DA + `SB16` + `OPL3` PnP (`CTL0028`/`CTL0001`) | `134` | `4,605,988` B | `f5ef5644074c0de439a9a99d31987196` | `671911b902f19e17636d1e11460691a6c94917bc54c4a54be011d17ce51a6112` |
| `Pentium-PC-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `40` | `4,605,304` B | `7090ec121cbb27959c35d170050e24c8` | `24a1b3794d39befa1176abd1e95145906bb7ff588ab73ce9578d38a7bf55a5e3` |
| `Pentium-PC_GUS-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `60` | `4,581,856` B | `95029b25c0db07c6f8201fd32b9c454a` | `eff938a38d15b64a6253aa7b2a6bfe8e049d76ee2c74197dfc1545b2da67a129` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` Default `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | `pll_hdmi` Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC_ET6000` (ET6000, Seed 134) | `41,357` (`99%`) | `39,685` | `553` (`100%`, `0` drops) | `4,412,143` (`78%`) | `45` (`40%`) | `5` (`83%`) | `+0.102 ns` *(Slow 100C; `+0.042 ns` Slow -40C)* | `+0.332 ns` *(Slow 100C; `+0.236 ns` Slow -40C; `108.0 MHz` `pll_vram` `+0.274 ns`)* | `+0.058 ns` *(Fast -40C, `pll_hdmi`/`pll_vram`; `clk_cpu` `+0.076 ns`)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC` (AWE32, Seed 40) | `40,779` (`97%`) | `38,128` | `539` (`97%`, `0` drops) | `3,865,711` (`68%`) | `51` (`46%`) | `5` (`83%`) | `+0.135 ns` *(Slow 100C; `+0.139 ns` Slow -40C)* | `+0.124 ns` *(Slow 100C; `+0.029 ns` Slow -40C)* | `+0.109 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 60) | `39,984` (`95%`) | `37,408` | `533` (`96%`, `0` drops) | `3,831,799` (`68%`) | `43` (`38%`) | `5` (`83%`) | `+0.053 ns` *(Slow 100C; `+0.125 ns` Slow -40C)* | `+0.368 ns` *(Slow 100C; `+0.055 ns` Slow -40C)* | `+0.117 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |

### Highlights & Changelog

- **`RTL8029AS` PCI & Optional `ISA NE2000 (0x300)` Ethernet Fixes + Per-Device Unique MAC**:
  - Updated `rtl/net/rtl8029_pci.sv` to receive full `1514`-byte MTU Ethernet frames without truncating packets above `1020` bytes, return `0xFF` on unmapped NE2000 `_CardRamTest` remote-DMA probes, expose Realtek `8029ID`/`8029ASID` and `93C46` EEPROM readback registers, sync a unique per-device `00:E0:4C:xx:xx:xx` MAC address from the HPS mailbox, and support an OSD-selectable legacy ISA `NE2000` alias at `0x300..0x31F` (`IRQ 10/9/3`).
- **Windows 95 `82371SB` `PIIX3` PCI-to-ISA Bridge, Protected-Mode Dual-FIFO IDE/ATAPI CD-ROM & Type-0 BAR Compliance**:
  - Updated `rtl/chipset/chipset_430tx_piix4.sv` to report inbox-supported Intel `82371SB` `PIIX3` PCI Device IDs (`8086:7000`, `8086:7010`, `8086:7020`) when `OSD Chipset ID: 440FX (1237)` (default) is selected, and enforced read-only `0x0000_0000` on unimplemented Type-0 BARs across `00:00.0` and `00:01.0..3` so Windows 95 `PCI.VXD` BAR sizing reboots cleanly and enumerates protected-mode `Primary`/`Secondary IDE controller (dual fifo)` and `ATAPI CD-ROM`.
- **Live OSD Floppy (`A:`/`B:`) & ATAPI CD-ROM Hot-Swap Without Reset**:
  - Kept dual `1.44 MB` floppy drives (`CMOS 0x10=0x44`, `0x14=0x4D`) and the Secondary Master ATAPI CD-ROM (`IDE 1-0:`) permanently present even when booted empty, added `82077AA` `DSKCHG` implied-seek clear in `rtl/isa/fdc_82077aa.sv` + `rtl/isa/superio_w83977tf.sv`, and added ATAPI `UNIT ATTENTION` (`06h/28h`) and `MEDIUM NOT PRESENT` (`02h/3Ah`) sense reporting in `rtl/chipset/piix4_ide_bm.sv`.
- **Distinct OSD Drive Labels (`Floppy A:`/`B:`, `IDE 0-0:`..`IDE 1-1:`)**:
  - Updated `CONF_STR` mount entries in `PentiumPC.sv` so all six drive slots display unambiguous, non-truncated labels (`Floppy A:`, `Floppy B:`, `IDE 0-0:`, `IDE 0-1:`, `IDE 1-0:`, `IDE 1-1:`), pairing with `Main_MiSTer` OSD prefix retention, `.mgl` mount isolation, and `Reset settings` drive unmount.
- ***Strike Commander* Downward Mouse Drift & `120 MHz` *Duke Nukem 3D* `OPL3` Detection Fixes**:
  - Returned open-circuit `0x0F` on unplugged `0x201` gameport axis timers in `rtl/isa/mpu401_game_lm78.sv` alongside PS/2 `8042` command-reply/AUX 3-byte packet alignment in `rtl/isa/kbc_8042.sv`, and paced `TGT_OPL3` ISA status reads (`~0.93 us`) with Timer-1 prescaler reset in `rtl/audio/sb16_awe_pnp.sv` and `rtl/audio/ymf262_opl3.sv`.

---

## 2026-12-28 Beta Release (ET6000 8042 Cursor Fix #1, MISTERFS Shared Folder #2, Win95 Normal Mode & EMM386/JEMM Fixes, 64 KB SeaBIOS)

- **Release Date**: `2026-12-28`
- **Source Commit**: `aace379757aaca0b4daeccc65a69ab80160d4edd` (`Pentium-PC_ET6000`); `8bf0077b088f23cb37a9e54bbf859f5eb187de19` (`Pentium-PC`, `Pentium-PC_GUS`)
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Video & Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC_ET6000-bender-beta_20261228.rbf` | **DOS Performance Edition**: Tseng Labs `ET6000` (`4 MB` `108 MHz` SDRAM MDRAM) + Baked-In `64 KB` SeaBIOS (`128 KB`/`256 KB` `boot0.rom` override) + `MISTERFS.EXE` `0xCE000` Shared Folder + `8042` Inter-Byte `OBF` Holdoff + Roland MT-32 (`MidiLink` + `MT32-pi` + OOB `0x330` `MPU-401`) + `RTL8029AS` / ISA `NE2000` + Multi-Track CD-DA + `SB16` + `OPL3` PnP (`CTL0028`/`CTL0001`) | `59` | `4,633,072` B | `1a4ae3b9886b9824ff1294c12c78cab0` | `a9ba6e6d2eaf52622394f3fececea6f97ab8b3b6be5fb7c8c7552177bdc23596` |
| `Pentium-PC-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `40` | `4,605,304` B | `7090ec121cbb27959c35d170050e24c8` | `24a1b3794d39befa1176abd1e95145906bb7ff588ab73ce9578d38a7bf55a5e3` |
| `Pentium-PC_GUS-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `60` | `4,581,856` B | `95029b25c0db07c6f8201fd32b9c454a` | `eff938a38d15b64a6253aa7b2a6bfe8e049d76ee2c74197dfc1545b2da67a129` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` Default `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | `pll_hdmi` Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC_ET6000` (ET6000, Seed 59) | `41,352` (`99%`) | `40,085` | `553` (`100%`, `0` drops) | `4,412,384` (`78%`) | `45` (`40%`) | `5` (`83%`) | `+0.195 ns` *(Slow 100C; `+0.225 ns` Slow -40C)* | `+0.227 ns` *(Slow 100C; `+0.077 ns` Slow -40C; `108.0 MHz` `pll_vram` `+0.428 ns`)* | `+0.092 ns` *(Fast -40C, `pll_vram`)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC` (AWE32, Seed 40) | `40,779` (`97%`) | `38,128` | `539` (`97%`, `0` drops) | `3,865,711` (`68%`) | `51` (`46%`) | `5` (`83%`) | `+0.135 ns` *(Slow 100C; `+0.139 ns` Slow -40C)* | `+0.124 ns` *(Slow 100C; `+0.029 ns` Slow -40C)* | `+0.109 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 60) | `39,984` (`95%`) | `37,408` | `533` (`96%`, `0` drops) | `3,831,799` (`68%`) | `43` (`38%`) | `5` (`83%`) | `+0.053 ns` *(Slow 100C; `+0.125 ns` Slow -40C)* | `+0.368 ns` *(Slow 100C; `+0.055 ns` Slow -40C)* | `+0.117 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |

### Highlights & Changelog

- **Issue `#1` — `8042` PS/2 Wire-Rate Inter-Byte `OBF` Holdoff (*Dos Navigator* List Navigation Fix)**:
  - Added `~0.40–0.60 ms` (`24,000` `pci_ce` ticks) inter-byte `OBF` / `IRQ1` / `IRQ12` holdoff and 2-FF toggle synchronizers in `rtl/isa/kbc_8042.sv`, keeping `out_data_q` stable after port `0x60` reads and across BIOS `0xAD`/`0xAE` port `0x64` strobes so chained `INT 09h` handlers read extended `0xE0` prefix and scan code bytes one at a time without double-stepping.
- **Issue `#2` — MiSTer `MISTERFS.EXE` Shared Folder Support (`0x000CE000..0x000CFFFF`)**:
  - Mapped physical `0x000CE000..0x000CFFFF` (`8 KB` UMA window) uncacheably (`KEN# = 1`) to HPS DDR3 `0x300CE000..0x300CFFFF` in `rtl/chipset/chipset_430tx_piix4.sv` with an OSD `Shared Folder: On/Off` toggle (`On` default) in `PentiumPC.sv` so DOS `MISTERFS.EXE` mounts the Linux host shared folder cleanly when paired with `Main_MiSTer` `x86_share` support.
- **Windows 95 Normal Mode & Demand-Paged `VMM` Stability Fixes**:
  - Fixed Virtual-8086 8-bit `IN`/`OUT` TSS I/O permission bitmap (`IOBP`) mask widening in `rtl/cpu/p55c_core.sv` (preventing false `#GP(0)` exceptions on port `0x3DA` during Windows 95 GUI startup) and hardened demand-paged V86/protected-mode fault restart handling (`VMM(01)` / `VMM(12)`).
- **`64 KB` Baked-In SeaBIOS, `128 KB` `boot0.rom` Auto-Mirroring & `EMM386`/`JEMM` `120 MHz` Compatibility**:
  - Trimmed the baked-in Socket 7 SeaBIOS image (`rtl/chipset/seabios_bios_rom.sv`, `29` M10Ks) to `64 KB` (`0xF0000..0xFFFFF`) so `0xD0000..0xEFFFF` remains completely clear for `EMM386`/`JEMM` upper memory blocks and EMS page frames (resolving *Strike Commander* / `JEMM.OVL` startup up to `120 MHz`), and added automatic `0x20000..0x3FFFF` mirroring in `rtl/chipset/chipset_bios_flash.sv` so both `128 KB` and `256 KB` `boot0.rom` overrides boot seamlessly.

---

## 2026-12-27 Beta Release (ET6000 Baked-In 256 KB SeaBIOS with Award Override & Roland MT-32 / MidiLink + MT32-pi Support)

- **Release Date**: `2026-12-27`
- **Source Commit**: `50d984f54c313e5f35971ad31ce4195b2ee1e726` (`Pentium-PC_ET6000`); `8bf0077b088f23cb37a9e54bbf859f5eb187de19` (`Pentium-PC`, `Pentium-PC_GUS`)
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Video & Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC_ET6000-bender-beta_20261227.rbf` | **DOS Performance Edition**: Tseng Labs `ET6000` (`4 MB` `108 MHz` SDRAM MDRAM) + Baked-In `256 KB` SeaBIOS (`boot0.rom` override) + Roland MT-32 (`MidiLink` + `MT32-pi` + OOB `0x330` `MPU-401`) + `RTL8029AS` / ISA `NE2000` + Multi-Track CD-DA + `SB16` + `OPL3` PnP (`CTL0028`/`CTL0001`) | `2` | `4,605,036` B | `c18d4e631a244c2b7074a6c99649f2fd` | `c91c2eb5aecbd8d32c6d19a5caad5840aa9f60ac4af3cfa3e94099e7ec2fdf66` |
| `Pentium-PC-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `40` | `4,605,304` B | `7090ec121cbb27959c35d170050e24c8` | `24a1b3794d39befa1176abd1e95145906bb7ff588ab73ce9578d38a7bf55a5e3` |
| `Pentium-PC_GUS-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `60` | `4,581,856` B | `95029b25c0db07c6f8201fd32b9c454a` | `eff938a38d15b64a6253aa7b2a6bfe8e049d76ee2c74197dfc1545b2da67a129` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` Default `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | `pll_hdmi` Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC_ET6000` (ET6000, Seed 2) | `41,417` (`99%`) | `40,251` | `553` (`100%`, `0` drops) | `4,442,255` (`78%`) | `44` (`39%`) | `5` (`83%`) | `+0.068 ns` *(Slow -40C; `+0.243 ns` Slow 100C)* | `+0.297 ns` *(Slow 100C; `+0.313 ns` Slow -40C; `108.0 MHz` `pll_vram` `+0.427 ns`)* | `+0.060 ns` *(Fast -40C, `clk_cpu`; `clk_aud +0.234 ns`)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC` (AWE32, Seed 40) | `40,779` (`97%`) | `38,128` | `539` (`97%`, `0` drops) | `3,865,711` (`68%`) | `51` (`46%`) | `5` (`83%`) | `+0.135 ns` *(Slow 100C; `+0.139 ns` Slow -40C)* | `+0.124 ns` *(Slow 100C; `+0.029 ns` Slow -40C)* | `+0.109 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 60) | `39,984` (`95%`) | `37,408` | `533` (`96%`, `0` drops) | `3,831,799` (`68%`) | `43` (`38%`) | `5` (`83%`) | `+0.053 ns` *(Slow 100C; `+0.125 ns` Slow -40C)* | `+0.368 ns` *(Slow 100C; `+0.055 ns` Slow -40C)* | `+0.117 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |

### Highlights & Changelog

- **Baked-In `256 KB` Socket-7 SeaBIOS with Automatic `boot0.rom` Override (`50d984f`)**:
  - Added `rtl/chipset/seabios_bios_rom.sv` (`32` M10Ks, `8 x 1024x40` 100% parity-bit density) streaming a baked-in `256 KB` Socket-7 SeaBIOS (`rel-1.16.3`) into `DDR3_BIOS_BASE` (`0x2480_0000..0x2483_FFFF`) during power-on reset so `Pentium-PC_ET6000` boots out of the box with zero external ROM files.
  - Whenever `/media/fat/games/Pentium-PC/boot0.rom` (such as retail 256 KB Socket-7 Intel 430TX Award Modular BIOS v4.51PG) is present, MiSTer's `ioctl_index 0x00` download automatically aborts/overrides the baked-in SeaBIOS and boots `boot0.rom` instead.
- **Full Roland MT-32 / General MIDI Support (`MidiLink`, `MT32-pi` & Out-of-the-Box `0x330` `MPU-401`)**:
  - Bidirectional 31,250-baud Intelligent-mode and UART-mode `MPU-401` (`0x330`, `IRQ 9`) MIDI TX and RX with full SysEx pass-through.
  - MiSTer `MidiLink` routing when `UART mode -> Connection: MIDI` (`31250` baud) is selected in the MiSTer system OSD (supporting built-in ARM `MUNT` MT-32/CM-32L, `FluidSynth`, USB `mt32-pi`, USB-MIDI interfaces, and UDP/TCP `MidiLink`), keeping `COM1` active on the HPS UART when `UART mode` is not `MIDI`.
  - External `USER_IO` `mt32-pi` HAT and passive serial MIDI integration via `sys/mt32pi.sv`, mixing 16-bit stereo I2S audio returned by `mt32-pi` directly into `AUDIO_L/R` with saturation and exposing dynamic `MT32-pi` synth/ROM/SoundFont OSD controls over I2C.
  - Fixed `0x0330` (`min=0x0330, max=0x0330`) ISA PnP descriptor assignment on `CTL0044`/`CTL0028` LDN 0 (`CTL0001`) so retail Award Plug-and-Play BIOS and Windows 95 activate `MPU-401` at standard `0x330` automatically with zero manual PnP configuration.

---

## 2026-12-26 Beta Release (ET6000 Unified NIC, Red Book CD-DA, Win95/OPL3/SB16 Fixes & Deep IPC/Fmax Uplift)

- **Release Date**: `2026-12-26`
- **Source Commit**: `424f1bf8402d6f63a3fde00feba10536a1d3feab` (`Pentium-PC_ET6000`); `8bf0077b088f23cb37a9e54bbf859f5eb187de19` (`Pentium-PC`, `Pentium-PC_GUS`)
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Video & Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `40` | `4,605,304` B | `7090ec121cbb27959c35d170050e24c8` | `24a1b3794d39befa1176abd1e95145906bb7ff588ab73ce9578d38a7bf55a5e3` |
| `Pentium-PC_GUS-bender-beta_20261226.rbf` | Matrox `MGA-2064W` + `RTL8029AS` + Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `60` | `4,581,856` B | `95029b25c0db07c6f8201fd32b9c454a` | `eff938a38d15b64a6253aa7b2a6bfe8e049d76ee2c74197dfc1545b2da67a129` |
| `Pentium-PC_ET6000-bender-beta_20261226.rbf` | **DOS Performance Edition**: Tseng Labs `ET6000` (`4 MB` `108 MHz` SDRAM MDRAM) + `RTL8029AS` / ISA `NE2000` + Multi-Track CD-DA + `SB16` + `OPL3` PnP (`CTL0028`/`CTL0001`) + `32 KB`/`32 KB` L1 + `1024`-BTB | `8` | `4,622,604` B | `a7461317f42e9cd8108b4a03efb94386` | `1bb23edfacbcfdca532a7087ddb02fe5dd7a55382aa8bb12b2151cd35c5c3763` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` Default `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | `pll_hdmi` Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC` (AWE32, Seed 40) | `40,779` (`97%`) | `38,128` | `539` (`97%`, `0` drops) | `3,865,711` (`68%`) | `51` (`46%`) | `5` (`83%`) | `+0.135 ns` *(Slow 100C; `+0.139 ns` Slow -40C)* | `+0.124 ns` *(Slow 100C; `+0.029 ns` Slow -40C)* | `+0.109 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 60) | `39,984` (`95%`) | `37,408` | `533` (`96%`, `0` drops) | `3,831,799` (`68%`) | `43` (`38%`) | `5` (`83%`) | `+0.053 ns` *(Slow 100C; `+0.125 ns` Slow -40C)* | `+0.368 ns` *(Slow 100C; `+0.055 ns` Slow -40C)* | `+0.117 ns` *(Fast -40C)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_ET6000` (ET6000, Seed 8) | `41,347` (`99%`) | `39,810` | `552` (`99.8%`, `0` drops) | `4,317,847` (`76%`) | `39` (`35%`) | `5` (`83%`) | `+0.054 ns` *(Slow 100C; `+0.152 ns` Slow -40C)* | `+0.469 ns` *(Slow 100C; `+0.268 ns` Slow -40C; `108.0 MHz` `pll_vram` `+0.266 ns`)* | `+0.106 ns` *(Fast -40C, `h2f_user0_clk`; `clk_cpu +0.118 ns`)* | `172/172 PASS` (`0.000 TNS`) |

### Highlights & Changelog

- **New `Pentium-PC_ET6000` DOS Performance Edition (`424f1bf`)**:
  - Clean-sheet Tseng Labs `ET6000` PCI (`100C:3208`) graphics accelerator with `4 MB` MDRAM backed by dedicated `108.0 MHz` 4-bank interleaved external GPIO SDRAM (`100%` IOE pad registers) and a `12`-M10K on-chip MoSys MDRAM cache / 64-bit write-combining ring / dual-clock scanout engine, `ACL` 2D blitter, and `135 MHz` integrated CLKDAC (`8/15/16/24/32 bpp`, `64x64x2` sprite); `boot1.rom` and `boot2.rom` are ignored automatically.
  - Expanded `32 KB` L1I + `32 KB` VIPT L1D caches, `1024`-entry BTB, `256 KB` L2 hardware next-line stream prefetcher, extra `M2A -> M2B` pipeline stage + 5-DSP x87/MMX pipeline, `80..120 MHz` OSD Turbo presets (`15.0 FPS` in `120 MHz` Quake v1.06 `timedemo demo1` with 16-bit stereo `SB16`), OSD `CPU Throttle` (`Full Speed` down to `XT 4.77 MHz`), and Intelligent-mode `MPU-401` (`0x330`).
  - Zero-performance-loss `RTL8029AS` PCI Ethernet (`00:0B.0`, `10EC:8029`, `0x1FF0_0000` HPS DDR3 mailbox with stopped-NIC polling backoff) plus an OSD-selectable legacy ISA `0x300` `NE2000` (`Off / IRQ 10 / IRQ 9 / IRQ 3`) and automatic `PIIX4` `PIRQ[A:D]#` routing across SeaBIOS and retail Award BIOSes.
  - Multi-track `SFF-8020i` ATAPI CD-ROM (`READ TOC` `0x43`, `READ SUB-CHANNEL` `0x42`, `PLAY AUDIO` `0x45`/`0x47`, `PAUSE/RESUME` `0x4B`, `STOP` `0x4E`, `MODE SENSE/SELECT (10)` `0x5A`/`0x55` page `0x0E`) with 44.1 kHz stereo Red Book CD-DA streaming (requires updated `Main_MiSTer` with multi-track CD-DA & `PPCETH01` network support).
- **Audio, Windows 95 & CPU Paging Fixes (`Pentium-PC_ET6000` `424f1bf`, unified RTL)**:
  - **`8259A` `INTA` & `SB16` Stability**: Aligned `8259A` `INTA` vector/acknowledge timing and registered cross-domain audio controls, eliminating `SB16` auto-init DMA sample-looping under sustained DOS interrupt load.
  - **Windows 95 Inbox `SB16` Plug and Play**: Added `*CTL0001` (`SB16`) and `*CTL7001` (`0x200..0x207` Gameport) ISA PnP compatible IDs on `CTL0028`, full 45-byte `SB16` DSP `0xE3` copyright string required by `SB16.VXD`, PnP `0x70`/`0x74`/`0x75` to Mixer `0x80`/`0x81` IRQ/DMA mirroring, and `MPU-401` `IRQ 9` gating when `SB16` claims `IRQ 9`.
  - **Authentic `YMF262` OPL3 FM Synthesis**: Replaced rhythm-mode (`0xBD[5]`) phase overwrite with hardware `rm_xor` phase generation, slot-rate (`36x`/sample) 23-bit LFSR clocking, and forced `EGT=0` on rhythm channels `6..8`; fixed `NEW` (`0x105[0]`) `1 -> 0` teardown stereo muting (`0xC0[5:4]=00`), `DR=0`/`SL=0` envelope decay, `6.07 Hz` triangle tremolo, `3 dB/step` `SL`, full-scale phase modulation, `KSL` ordering, 4-op panning, and 16-bit I/O data writes.
  - **Windows 95 `LOGO.SYS` & Demand-Paged CPU Stability**: Restricted `64 KB` Odd/Even scanout wrap (`GR06=0x0F`) to text scanout so Page-1 Mode-X (`320x400x256` at `CR0C=0x80`) renders cleanly without Page-0 text corruption; gated speculative `P55C` ITLB page walks on `f2_pkt_free` and added full-set `1024`-BTB SMC/DMA invalidation, preventing false `#PF` / `0D` faults and `VXDLDR` protection errors during Windows 95 boot and operation.
- **Deep P55C / x87 / Chipset / VESA Performance Optimization (All 3 Variants)**:
  - `1`-M10K SMC physical-page filter, `CMP`/`TEST + Jcc` macro-fusion, `1`-cycle overlapped x87/MMX launch + fast `FDIV`/`FDIVP`, `512`-entry EIP-offset M10K BTB (`1024`-entry on ET6000), fast posted PCI MMIO writes (`>2x` faster Matrox VESA LFB; `3.88x` faster ET6000 VESA LFB), optional `Fast VGA A0000 WC` OSD toggle, and Cyclone V DSP offloads reclaiming `>2,500` ALMs.
- **Hardware-Accurate VGA Scanout & *Second Reality* Fixes (All 3 Variants)**:
  - Implemented `AR13[3:0]` Pel Panning, `CR08` Preset Row Scan & Byte Panning, `start_addr[0]` half-qword Mode-X offset, `CR09[4:0]`/`CR09[7]` graphics + text multi-scan, legacy VGA `Line Compare` + `AR10[5]` `PPM` split-screen, and 16-bit `MA[15:0]` address wraparound.

---

## 2026-12-24 Beta Release (Round-16 Frozen RTL)

- **Release Date**: `2026-12-24`
- **Source Commit**: `6d387155d40de2cfc72ec398422dc4c7a4910792`
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC-bender-beta_20261224.rbf` | Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `145` | `4,616,980` B | `6915d664b38fe4c809c8730c787dbaac` | `263ef79ac9d9aee234d7625801924b88683acd10175ece3d05bcd35dda7ee9d7` |
| `Pentium-PC_GUS-bender-beta_20261224.rbf` | Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `13` | `4,590,044` B | `e1576dc93a18b47f66078f7c4e23bc90` | `505d655e2af7982aae65564de8f5177cae0d1ae7d059db3651c22d194009dbdc` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | `pll_hdmi` Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC` (AWE32, Seed 145) | `41,269` (`98%`) | `38,940` | `534` (`97%`, `0` drops) | `3,861,615` (`68%`) | `36` (`32%`) | `5` (`83%`) | `+0.036 ns` *(Slow 100C; `+0.041 ns` Slow -40C)* | `+0.477 ns` *(Slow 100C; `+0.341 ns` Slow -40C)* | `+0.116 ns` *(Fast -40C, `clk_aud`/`clk_vga`; `clk_cpu +0.118 ns`)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 13) | `40,808` (`97%`) | `37,472` | `530` (`96%`, `0` drops) | `3,827,786` (`68%`) | `35` (`31%`) | `5` (`83%`) | `+0.206 ns` *(Slow 100C; `+0.475 ns` Slow -40C)* | `+0.256 ns` *(Slow 100C; `+0.102 ns` Slow -40C)* | `+0.114 ns` *(Fast -40C, `clk_cpu`)* | `172/172 PASS` (`0.000 TNS`) |

### Installation & ROM Setup

1. Copy either (or both) `.rbf` files into `/media/fat/_Computer/` (or `/media/fat/_Test/`) on your MiSTer SD card.
2. Place firmware ROMs in `/media/fat/games/Pentium-PC/`:
   - `boot0.rom` (`256 KB`): System BIOS — either build open-source SeaBIOS `rel-1.16.3` with [`./fw/build_seabios.sh`](../fw/build_seabios.sh) (stock no-beep SeaBIOS plus the Virtual-8086 `INT 13h` PIO fallback fix for Windows 95) or drop in a retail 256 KB Socket 7 Intel 430TX Award Modular BIOS v4.51PG image.
   - `boot1.rom` (`64 KB`): PCI VGA / VESA VBE 2.0 Option ROM (`102B:0519`) — built alongside `boot0.rom` by [`./fw/build_seabios.sh`](../fw/build_seabios.sh) (or use a retail Matrox Millennium MGA-2064W 64 KB BIOS).
   - `boot2.rom` (`1 MB`, optional, AWE32 variant only): Creative `EMU8000` 1 MB General MIDI Wave ROM.
3. Keep `Memory: 256MB` (default) for Windows 95 / 98 / NT 4.0 and `CPU Frequency: 80 MHz` (default) for 4-corner timing-signed operation (`75 / 90 / 100 MHz` presets are also available in the OSD).

### Round-16 Highlights & Changelog

- **Retail Socket 7 Award Modular BIOS v4.51PG Compatibility (`boot0.rom`)**: Added `MC146818A` RTC `UIP` (`~2.228 ms` pre-rollover) timing, pre-seeded checksum-valid CMOS Setup defaults (`Quick POST`, L1/L2 cache enabled, `Boot Sequence = A,C`, dynamic `Floppy A:` presence sync) with warm-reset NVRAM persistence in `piix4_rtc_spd`, and relocated `PIIX4` southbridge functions to standard PCI `00:01.0..3` so unmodified retail 430TX Award v4.51PG boots cleanly out of the box and updates ESCD without manual CMOS setup.
- **ISA PnP v1.0a `CTL0044` Auto-Configuration & Probe Hygiene**: Fixed `sb16_awe_pnp` and `audio_subsys` so Award Plug-and-Play BIOS cleanly enumerates and activates `Card-01: SB AWE32 PnP` (`A220 I5 D1 H5 P330 E620`) while keeping unmapped `0x0E20..0x0E23` clean during PnP port-conflict probes and keeping `EMU8000` probe teardown loops non-hanging on `Pentium-PC_GUS`.
- **`82077AA` Single-`SIS` Reset Polling Fix**: Updated `fdc_82077aa` and `superio_w83977tf` so single-`SIS` BIOS floppy reset sequences (including Award v4.51PG floppy boot) complete cleanly on mounted `Floppy A:` `.img` disks.
- **Stock No-Beep SeaBIOS Build**: Removed the synthetic `src/post.c` beep patch from [`fw/build_seabios.sh`](../fw/build_seabios.sh) so SeaBIOS builds keep stock upstream behavior while retaining the Virtual-8086 `INT 13h` PIO fallback fix (retaining authentic hardware PC speaker gain and 8254 Mode 3 `GATE2 = 0 -> OUT2 = 1` bit-bang compatibility in RTL for BIOSes and DOS software that drive PIT Channel 2 directly).
- **Round-15 Carry-Over Fixes**: Retains `EMU8000` `PHASE_RELEASE`/`ENV_ENGINE_OFF` separation and sticky `HWCF1`/`HWCF2` readback, continuous `VGA_DE` across `SR01[5]` blanking (eliminating VBE mode-switch barcode frames), safe OSD `Reset PC` DDR3/audio/video draining, `Pentium-PC_GUS` `0x24A`/`0x24F` GF1 readback fixes, and the `+28%–31%` P55C/x87/BTB/L2 performance uplift.

---

## 2026-12-23 Beta Release (Round-14 Frozen RTL)

- **Release Date**: `2026-12-23`
- **Source Commit**: `63b2e5678d5e60260d009f38c7c114620224a398`
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC-bender-beta_20261223.rbf` | Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `378` | `4,606,072` B | `9655a9314d96bc31eb5381dfad04e4d0` | `d899641fb0d35297b9877e64bafc79a19e400e435c0f91bd66c67c4c23b2d841` |
| `Pentium-PC_GUS-bender-beta_20261223.rbf` | Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `82` | `4,566,800` B | `1386877aba5379ea781afd4f791bb125` | `c9230d80c8ec163e21bc254279b827edf51e98414e05beb4b79230ddff980ad8` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | Worst Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC` (AWE32, Seed 378) | `41,205` (`98%`) | `38,726` | `534` (`97%`) | `3,861,615` (`68%`) | `36` (`32%`) | `5` (`83%`) | `+0.140 ns` | `+0.140 ns` | `+0.033 ns` | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 82) | `40,669` (`97%`) | `37,335` | `530` (`96%`) | `3,827,786` (`68%`) | `35` (`31%`) | `5` (`83%`) | `+0.295 ns` | `+0.052 ns` | `+0.112 ns` | `172/172 PASS` (`0.000 TNS`) |

### Highlights & Changelog

- Clean-sheet `80.0 MHz` Intel Pentium MMX (`P55C`) CPU with 8-stage pipeline, `16 KB` L1I + `16 KB` VIPT write-back L1D, `256 KB` on-chip write-back L2 cache, true 80-bit x87 FPU (`0-cycle FXCH`), and 64-bit MMX SIMD.
- Intel `430TX` / `PIIX4` chipset with dual UDMA/33 Bus-Master IDE/ATAPI, Winbond `W83977TF` Super I/O + ImPS/2 scroll-wheel mouse, Matrox Millennium `MGA-2064W` (`8 MB` WRAM, `TVP3026`, VESA 2.0 LFB, `STORM` 2D/3D engine), and Realtek `RTL8029AS` PCI Ethernet (`0x1FF0_0000` HPS mailbox).
- Dual audio bitstreams from identical frozen RTL: Sound Blaster AWE32 PnP (`CTL0044` ISA PnP v1.0a with Windows 95 `ISAPNP.VXD` compatibility, `EMU8000` + `SB16` + `OPL3`) and Gravis UltraSound Classic (`ICS GF1` + `SB16` + `OPL3`).
- Round-14 hardware-verified fixes: authentic `EMU8000` power-on reset state (`HWCF2 = 0x0023`, `HWCF3 = 0x0000`) and SDRAM FX tank clean-sweep gating so DOS AWE32 drivers detect the synthesizer and idle audio stays silent on cold SDRAM; Matrox `CRTCEXT6..7` unimplemented-register gating (`CRTCEXT0..5` only) so retail Matrox VBE 2.0 ROM mode switches (`INT 10h AX=4F02h`) enter `640x480x8` LFB cleanly.
- Runtime Cyclone V `pll_cfg` CPU frequency switching (`75 / 80 / 90 / 100 MHz`) with automatic `3:1` PCI divider scaling in Turbo modes.
- Virtual-8086-safe `INT 13h` PIO fallback in [`fw/build_seabios.sh`](../fw/build_seabios.sh) preventing paged linear V86 buffers from reaching `PIIX4` Bus-Master DMA under Windows 95.
