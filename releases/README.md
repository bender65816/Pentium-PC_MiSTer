# Pentium-PC MiSTer Beta Releases

This directory holds pre-built Cyclone V (`5CSEBA6U23I7`) beta bitstreams for `Pentium-PC_MiSTer`. Both audio variants are compiled from **100% identical RTL** using Quartus Prime `17.0.2 Build 602` and pass **172 / 172** 4-corner TimeQuest STA checks (`TNS = 0.000`) at `80.0 MHz`.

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

### Installation & ROM Setup

1. Copy either (or both) `.rbf` files into `/media/fat/_Computer/` (or `/media/fat/_Test/`) on your MiSTer SD card.
2. Place firmware ROMs in `/media/fat/games/Pentium-PC/`:
   - `boot0.rom` (`256 KB`): System BIOS — build open-source SeaBIOS `rel-1.16.3` with `./fw/build_seabios.sh` (includes the Virtual-8086 `INT 13h` PIO fallback fix for Windows 95).
   - `boot1.rom` (`64 KB`): PCI VGA / VESA VBE 2.0 Option ROM (`102B:0519`) — built alongside `boot0.rom` by `./fw/build_seabios.sh` (or use a retail Matrox Millennium MGA-2064W 64 KB BIOS).
   - `boot2.rom` (`1 MB`, optional, AWE32 variant only): Creative `EMU8000` 1 MB General MIDI Wave ROM.
3. Keep `Memory: 256MB` (default) for Windows 95 / 98 / NT 4.0 and `CPU Frequency: 80 MHz` (default) for 4-corner timing-signed operation (`75 / 90 / 100 MHz` presets are also available in the OSD).

### Highlights & Changelog

- Clean-sheet `80.0 MHz` Intel Pentium MMX (`P55C`) CPU with 8-stage pipeline, `16 KB` L1I + `16 KB` VIPT write-back L1D, `256 KB` on-chip write-back L2 cache, true 80-bit x87 FPU (`0-cycle FXCH`), and 64-bit MMX SIMD.
- Intel `430TX` / `PIIX4` chipset with dual UDMA/33 Bus-Master IDE/ATAPI, Winbond `W83977TF` Super I/O + ImPS/2 scroll-wheel mouse, Matrox Millennium `MGA-2064W` (`8 MB` WRAM, `TVP3026`, VESA 2.0 LFB, `STORM` 2D/3D engine), and Realtek `RTL8029AS` PCI Ethernet (`0x1FF0_0000` HPS mailbox).
- Dual audio bitstreams from identical frozen RTL: Sound Blaster AWE32 PnP (`CTL0044` ISA PnP v1.0a with Windows 95 `ISAPNP.VXD` compatibility, `EMU8000` + `SB16` + `OPL3`) and Gravis UltraSound Classic (`ICS GF1` + `SB16` + `OPL3`).
- Round-14 hardware-verified fixes: authentic `EMU8000` power-on reset state (`HWCF2 = 0x0023`, `HWCF3 = 0x0000`) and SDRAM FX tank clean-sweep gating so DOS AWE32 drivers detect the synthesizer and idle audio stays silent on cold SDRAM; Matrox `CRTCEXT6..7` unimplemented-register gating (`CRTCEXT0..5` only) so retail Matrox VBE 2.0 ROM mode switches (`INT 10h AX=4F02h`) enter `640x480x8` LFB cleanly.
- Runtime Cyclone V `pll_cfg` CPU frequency switching (`75 / 80 / 90 / 100 MHz`) with automatic `3:1` PCI divider scaling in Turbo modes.
- Virtual-8086-safe `INT 13h` PIO fallback in [`fw/build_seabios.sh`](../fw/build_seabios.sh) preventing paged linear V86 buffers from reaching `PIIX4` Bus-Master DMA under Windows 95.
