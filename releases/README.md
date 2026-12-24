# Pentium-PC MiSTer Beta Releases

This directory holds pre-built Cyclone V (`5CSEBA6U23I7`) beta bitstreams for `Pentium-PC_MiSTer`. Both audio variants are compiled from **100% identical RTL** using Quartus Prime `17.0.2 Build 602` and pass **172 / 172** 4-corner TimeQuest STA checks (`TNS = 0.000`) at `80.0 MHz`.

---

## 2026-12-24 Beta Release (Round-15 Frozen RTL)

- **Release Date**: `2026-12-24`
- **Source Commit**: `09136c99309a05d28b7531a5bfe3f97740a1ac4c`
- **Target FPGA**: DE10-Nano Cyclone V SE (`5CSEBA6U23I7`)

### Release Files & Checksums

| File | Audio Configuration | Seed | Size | MD5 | SHA-256 |
|---|---|---:|---:|---|---|
| `Pentium-PC-bender-beta_20261224.rbf` | Sound Blaster AWE32 PnP (`EMU8000` + `SB16` + `OPL3`) | `615` | `4,602,440` B | `4ead862a4fd0507308a9bad5eae0e2fa` | `285706f36c7cbf8d65c917664e3145378e0fed0250245e737f2c88518825e5c9` |
| `Pentium-PC_GUS-bender-beta_20261224.rbf` | Gravis UltraSound Classic (`ICS GF1`) + `SB16` + `OPL3` | `233` | `4,583,404` B | `b7ed9609a8e7dd84529f6fbbebc305b2` | `aa8305bc91173108af4c8dcd46a7586e78ec15dbc482dd40c44c56eeb171df55` |

### Cyclone V Fit & 4-Corner TimeQuest STA Summary (`80.0 MHz` `clk_cpu`)

| Variant | ALMs (`/ 41,910`) | Registers | M10Ks (`/ 553`) | Block Mem Bits (`/ 5,662,720`) | DSPs (`/ 112`) | PLLs (`/ 6`) | `clk_cpu` Setup WNS | Worst Setup WNS | Worst Hold WNS | 4-Corner STA |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Pentium-PC` (AWE32, Seed 615) | `41,241` (`98%`) | `38,842` | `534` (`97%`) | `3,861,615` (`68%`) | `36` (`32%`) | `5` (`83%`) | `+0.046 ns` *(Slow 100C; `+0.272 ns` Slow -40C)* | `+0.046 ns` *(`clk_hdmi +0.146 ns`)* | `+0.114 ns` *(Fast -40C, `clk_vga`; `clk_cpu +0.118 ns`)* | `172/172 PASS` (`0.000 TNS`) |
| `Pentium-PC_GUS` (GUS, Seed 233) | `40,794` (`97%`) | `37,535` | `530` (`96%`) | `3,827,786` (`68%`) | `35` (`31%`) | `5` (`83%`) | `+0.218 ns` *(Slow 100C; `+0.261 ns` Slow -40C)* | `+0.218 ns` *(`clk_hdmi +0.488 ns`)* | `+0.114 ns` *(Fast -40C, `clk_cpu`)* | `172/172 PASS` (`0.000 TNS`) |

### Installation & ROM Setup

1. Copy either (or both) `.rbf` files into `/media/fat/_Computer/` (or `/media/fat/_Test/`) on your MiSTer SD card.
2. Place firmware ROMs in `/media/fat/games/Pentium-PC/`:
   - `boot0.rom` (`256 KB`): System BIOS — rebuild open-source SeaBIOS `rel-1.16.3` with `./fw/build_seabios.sh` to get both the Virtual-8086 `INT 13h` PIO fallback fix for Windows 95 and the authentic `100 ms` `~1 kHz` PIT Channel 2 POST beep.
   - `boot1.rom` (`64 KB`): PCI VGA / VESA VBE 2.0 Option ROM (`102B:0519`) — built alongside `boot0.rom` by `./fw/build_seabios.sh` (or use a retail Matrox Millennium MGA-2064W 64 KB BIOS).
   - `boot2.rom` (`1 MB`, optional, AWE32 variant only): Creative `EMU8000` 1 MB General MIDI Wave ROM.
3. Keep `Memory: 256MB` (default) for Windows 95 / 98 / NT 4.0 and `CPU Frequency: 80 MHz` (default) for 4-corner timing-signed operation (`75 / 90 / 100 MHz` presets are also available in the OSD).

### Round-15 Highlights & Changelog

- **`EMU8000` Volume-Envelope Release & Sticky `HWCF1`/`HWCF2`**: Separated `DCYSUSV`/`DCYSUS` bit 15 (`PHASE_RELEASE`, `0x8000`) from `DCYSUSV` bit 7 (`ENV_ENGINE_OFF`, `0x0080`) so DOS AWE32 note-off writes (`DCYSUSV = 0x807F`) release envelopes cleanly instead of freezing active voices at peak gain; preserved sticky `HWCF1`/`HWCF2` readback bits so repeat launches and warm reboots reliably re-detect the AWE32; ensured `OSD -> Audio Card = Off` flushes audio output cleanly to zero.
- **Continuous `VGA_DE` Across `SR01[5]` Screen Blanking**: Kept `VGA_DE` continuous in `mga2064w_scanout` while `SR01[5] = 1` blanks RGB to pure black, eliminating pre-splash torn/barcode frames during VESA VBE 2.0 (`INT 10h AX=4F02h`) framebuffer mode transitions.
- **Safe OSD `Reset PC` (`status[0]`)**: Added dedicated soft-reset handling across `ddr3_burst_arb` (draining in-flight writes with masked byte enables and discarding stale pre-reset read beats), `audio_subsys` (resetting PnP/SB16/OPL3/EMU8000/GF1/mixer while keeping `aud_sdram_ctrl` and `boot2.rom` intact), `mpu401_game_lm78`, and `mga2064w_vga_dac` (`SR01[5] = 1` on reset) for instant screen blanking and immediate audio silence on reboot.
- **Authentic PC Speaker POST Beep & Audible Gain**: Added a `100 ms` `~1 kHz` PIT Channel 2 Mode 3 POST beep to [`fw/build_seabios.sh`](../fw/build_seabios.sh), boosted the PC speaker output in `audio_out_resampler` by `4x` (`-12.0 dBFS`), and added 8254 Mode 3 `GATE2 = 0 -> OUT2 = 1` bit-bang compatibility.
- **`Pentium-PC_GUS` AWE32-Probe Non-Hang & GF1 `0x24A`/`0x24F` Readback**: Added a `~39 kHz` bit-12 toggle responder on `0x0E22` when `LDN 2` (`EMU8000`) is inactive so DOS drivers probing for AWE32 on the GUS bitstream fail detection cleanly instead of hanging, and added `0x24A` timer index readback and `0x24F` bank guarding in `gus_gf1` for reliable `UltraProbe(0x240)` detection.
- **`+28%–31%` P55C / x87 / BTB / L2 Performance Uplift**: Added single-uop `UROM_FPU_OP` fast-path decode, 16-bit/1-bit `M_NORM` normalization and `M_PREP` bypass in `p55c_fpu_mmx` (`3.53x` faster `FILD`), 16-byte fetch-line BTB lookup in `p55c_btb`, and aligned 4-beat critical-word-first fills in `l2_cache` (`+31.2%` Dhrystone DMIPS and `+28.1%` Quake 1.06 3D FPS at `80.0 MHz`), plus a split-quadword M10K relaunch fix in `p55c_l1d`.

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
