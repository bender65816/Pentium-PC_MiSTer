# Pentium-PC_MiSTer

A 1997 Socket 7 Intel Pentium MMX PC core for MiSTer FPGA (DE10-Nano), led by the Tseng Labs ET6000 flagship edition for fast DOS and Windows 95 gaming.

Download the prebuilt `.rbf` bitstreams in [releases/](releases/) — `Pentium-PC_ET6000` is the recommended build for most setups and boots right out of the box with no external BIOS files required.

## Quick Start (`Pentium-PC_ET6000`)

1. Hardware needed: A DE10-Nano with an external MiSTer SDRAM module (32 MB or 128 MB).
2. Install the core: Copy `Pentium-PC_ET6000-bender-beta_20261229.rbf` from [releases/](releases/) into `/media/fat/_Computer/`.
3. Add disk images: Create `/media/fat/games/Pentium-PC/` and copy hard disk images (`.vhd`, `.img`), floppies (`.img`, `.ima`, `.flp`), and CD images (`.iso`, `.cue`/`.bin`, `.chd`) there.
4. Launch and mount: Start the core from the Computer menu, open the OSD (F12), and mount drives (`Floppy A:`, `Floppy B:`, `IDE 0-0:`..`IDE 1-1:`; `IDE 1-0:` is the ATAPI CD-ROM). Floppy disks and CD-ROM images can be mounted, swapped, or unmounted (`Backspace` in the file picker) live without resetting; `Reset settings` in the right-hand system menu resets options and unmounts all disk images, while `Reset PC` reboots the guest with drives kept mounted.

### Optional Setup
- Multi-Track Audio CDs & Shared Folder: Disks, `.iso` CDs, sound, and MIDI work on any recent `Main_MiSTer`. Multi-track `.cue`/`.bin`/`.chd` Red Book CD audio and live Ethernet use the Pentium-PC hooks merged upstream in [Main_MiSTer#1490](https://github.com/MiSTer-devel/Main_MiSTer/pull/1490) (prebuilt binary also in [bender65816/Main_MiSTer](https://github.com/bender65816/Main_MiSTer/tree/builds/releases)); DOS host folder sharing via `MISTERFS.EXE` (OSD Shared Folder: On) activates when paired with `Main_MiSTer` `x86_share` support.
- Custom System BIOS (`boot0.rom`): The core boots a built-in 64 KB open-source SeaBIOS (`0xF0000..0xFFFFF`, leaving `0xD0000..0xEFFFF` free for EMM386 upper memory blocks) by default. To use another 128 KB or 256 KB Socket 7 BIOS (such as retail Intel 430TX Award Modular BIOS v4.51PG), place it at `/media/fat/games/Pentium-PC/boot0.rom` and it overrides SeaBIOS automatically (128 KB images auto-mirror across `0x00000..0x3FFFF`).
- Roland MT-32 / General MIDI: Select `UART mode -> Connection: MIDI` in MiSTer's system menu to route MPU-401 (`0x330`) to MidiLink (MUNT, FluidSynth, USB-MIDI, or network MIDI), or connect an MT32-pi to the `USER_IO` port for automatic OSD controls.

## Display Setup (`MiSTer.ini`)

All three bitstreams (`Pentium-PC_ET6000`, `Pentium-PC`, `Pentium-PC_GUS`) and `.mgl` launchers report internal core name `Pentium-PC`, so a single `[Pentium-PC]` block in `/media/fat/MiSTer.ini` (or `+Pentium-PC]` added right below an existing `[ao486]` header) configures all of them. Classic DOS text (`720x400`) and `320x200` graphics output at 70.1 Hz while `640x480`..`1024x768` SVGA modes run at 60 Hz; using a sharp VGA monitor filter without 15 kHz TV scanlines prevents moire across 350p..768p modes:

```ini
[Pentium-PC]
vscale_mode=0                ; Full vertical scale with proper 4:3 CRT aspect ratio
vfilter_default=Upscaling - Recommended/GS_Sharpness_085.txt
vfilter_vertical_default=    ; Inherits horizontal filter (avoids 15 kHz TV scanline moire)
shmask_default=Simple (Monochrome)/Aperture Grille (No Scanlines) (1968).txt
shmask_mode_default=1

; Refresh sync — pick ONE option matching the display:
; Option A — Displays supporting 70+ Hz or VRR (zero-lag native 70.1 Hz DOS + 60 Hz SVGA):
vsync_adjust=2
; Option B — 60 Hz-only TVs/monitors (locks 60 Hz SVGA, triple-buffers 70.1 Hz DOS at 60 Hz):
;vsync_adjust=2
;refresh_min=50
;refresh_max=66

; Output resolution — uncomment the line matching the display:
;video_mode=8                ; 1920x1080@60 (1080p displays)
;video_mode=12               ; 1920x1440@60 (4:3 inside 2560x1440 QHD displays; 3x 480p)
;video_mode=13               ; 2048x1536@60 (4:3 inside 4K displays; 2x 768p)
```

## Networking Setup

All three bitstreams include a Realtek RTL8029AS PCI Ethernet controller (PCI ID `10EC:8029`) with an optional legacy ISA NE2000 alias at port `0x300..0x31F`. Live networking requires an active MiSTer Linux network connection and a `Main_MiSTer` binary containing [Main_MiSTer#1490](https://github.com/MiSTer-devel/Main_MiSTer/pull/1490) or newer.

- OSD Ethernet Link modes:
  - Shared (`eth0`) (default): Shares MiSTer's primary network interface using MAC packet filtering. Works out of the box for DHCP, TCP/UDP, HTTP/FTP/SMB, and LAN multiplayer between separate machines without extra Linux configuration.
  - Dedicated (`eth1`): Binds directly to a secondary USB Ethernet adapter.
  - MACVLAN: Creates a virtual `pentium0` interface on `eth0` so the guest PC can also communicate directly with the local MiSTer Linux host (for example, local FTP/SMB services on the DE10-Nano).
  - TAP: Attaches to a preconfigured Linux `tap0` bridge.
- Unique per-device MAC address: Each MiSTer automatically derives a unique `00:E0:4C:xx:xx:xx` MAC address from board and microSD hardware identifiers (with an RTC-seeded fallback), so multiple MiSTer units can share the same LAN and DHCP server without MAC collisions.
- DOS setup:
  - PCI mode (default, with OSD `ISA NE2000 (0x300)` set to Off): Load a Realtek RTL8029 or PCI NE2000 Crynwr packet driver (such as `PCIPKT 0x60` or `RTSPKT 0x60`, which auto-detects the PCI slot and IRQ) or Realtek's NDIS2/ODI driver (`PCIND.DOS` / `PCIODI.COM`), then run mTCP (`DHCP.EXE`, `HTGET.EXE`, `FTPSRV.EXE`), WatTCP, or Arachne.
  - Legacy ISA mode (for classic DOS `NE2000.COM` or IPX drivers expecting port `0x300`): Set OSD `ISA NE2000 (0x300)` to `IRQ 10`, `IRQ 9`, or `IRQ 3`, and pass the matching IRQ and `0x300` base address to the driver (for example, `NE2000 0x60 10 0x300`).
- Windows 95 setup:
  - Fresh Windows 95 installs detect the PCI bus and PCI Ethernet Controller automatically; point the driver wizard to the Realtek RTL8029 driver included on the Windows 95 CD under `DRIVERS\NETLAN\RTL8029` (`NETRT.INF` / `RTL8029.SYS`).
  - Hard disk images migrated from a non-PCI 486 setup do not list a PCI bus under System devices until hardware detection runs. Open Control Panel -> Add New Hardware and run automatic detection so Windows 95 installs PCI bus support and detects the Realtek RTL8029 Ethernet Adapter (or, alternatively, set OSD `ISA NE2000 (0x300)` to `IRQ 10` and add Windows 95's built-in Novell/Anthem NE2000 adapter at I/O `0300-031F`, `IRQ 10`).

## What's Included (`Pentium-PC_ET6000` Flagship)

- CPU & Memory: 80 MHz Intel Pentium MMX (P55C) with 80-bit x87 FPU, 64-bit MMX, 32 KB L1I / 32 KB L1D, 256 KB on-chip L2 cache, up to 256 MB RAM, live 85..120 MHz Turbo presets, and CPU Throttle (486DX2-66 down to XT 4.77 MHz) for speed-sensitive DOS games.
- Graphics: Tseng Labs ET6000 PCI SVGA with 4 MB dedicated 108 MHz SDRAM video memory, 2D BitBLT/line acceleration, 8/15/16/24/32-bit color, and cycle-accurate IBM VGA scanout (Mode-X, smooth scrolling, and split-screen).
- Audio & MIDI: Sound Blaster 16 PnP (`0x220`, IRQ 5, DMA 1/5), Yamaha OPL3 FM (`0x388`), Intelligent/UART MPU-401 MIDI (`0x330`), and 44.1 kHz stereo Red Book CD-DA audio.
- Storage, Shared Folder & Networking: Intel 430TX / PIIX4 chipset with dual UDMA/33 IDE (3 hard disks + 1 ATAPI CD-ROM), dual floppy drives (A:/B:), uncacheable `0xCE000..0xCFFFF` `MISTERFS.EXE` shared-folder window, RTC/CMOS synced to MiSTer time, Realtek RTL8029AS PCI Ethernet, and an optional legacy ISA `0x300` NE2000 mode.
- Input & Ports: PS/2 keyboard (with wire-rate inter-byte OBF holdoff for chained DOS INT 09h handlers), ImPS/2 scroll-wheel mouse, dual gameport, COM1 serial, and LPT1.

## Alternate Builds

All three bitstreams are compiled from the same unified RTL ([releases/README.md](releases/README.md) has full release notes and checksums):

| Bitstream (`releases/`) | Video | Audio | When to Use |
|---|---|---|---|
| `Pentium-PC_ET6000` (Recommended) | Tseng Labs ET6000 (4 MB SDRAM) | SB16 PnP + OPL3 + MPU-401 + CD-DA | Fastest DOS/SVGA and Windows 95 performance, CPU Throttle, and 80..120 MHz Turbo presets |
| `Pentium-PC` | Matrox MGA-2064W (8 MB DDR3) | Sound Blaster AWE32 PnP (EMU8000 + SB16 + OPL3) | Native AWE32 wavetable/SoundFonts, 8 MB Matrox 2D/3D, and authentic 16 KB/16 KB L1 sizing |
| `Pentium-PC_GUS` | Matrox MGA-2064W (8 MB DDR3) | Gravis UltraSound Classic (1 MB) + SB16 + OPL3 | DOS demos and games with native Gravis UltraSound support |

Matrox builds only: Place a 64 KB Matrox MGA-2064W VBE 2.0 ROM at `/media/fat/games/Pentium-PC/boot1.rom` (or build open-source `boot0.rom` + `boot1.rom` via `./fw/build_seabios.sh`). For AWE32 General MIDI ROM patches on `Pentium-PC`, optionally add the 1 MB Creative Wave ROM as `boot2.rom`. `Pentium-PC_ET6000` ignores both files automatically.

## Key OSD Options

| Option | Values | Notes |
|---|---|---|
| Drives (Floppy A:/B:, IDE 0-0..1-1) | `.img`/`.ima`/`.flp`, `.vhd`/`.img`, `.iso`/`.cue`/`.bin`/`.chd` | 2 floppies, 3 hard disks (`0-0`, `0-1`, `1-1`), 1 ATAPI CD-ROM (`1-0`) |
| CPU Frequency | 80 MHz, 85..120 MHz (Turbo) (ET6000) | Live PLL switch (80..100 MHz on Matrox); PCI auto-scales to 3:1 at >= 90 MHz |
| CPU Throttle (ET6000) | Full Speed, 486DX2-66 .. XT 4.77 MHz | Slows CPU execution without affecting timers |
| Memory | 256MB (default) .. 16MB | System RAM in HPS DDR3 |
| Chipset ID / PCI Ratio | 440FX/430TX, 2:1 (Auto)/Force 3:1 | Defaults work with SeaBIOS and Award BIOS |
| Fast VGA A0000 WC | Off (default), On | Faster Mode 13h writes (Off keeps strict Mode-X ordering) |
| Ethernet Link & ISA NE2000 | Shared (`eth0`)..TAP; Off, IRQ 10/9/3 | Host NIC bridge and optional legacy DOS `0x300` NE2000 alias |
| Shared Folder | On (default), Off | Uncacheable `0xCE000..0xCFFFF` window for `MISTERFS.EXE` host folder access |
| Aspect Ratio & Stereo Mix | Original (4:3)..[ARC2]; None..Mono | Display aspect and stereo crossfeed |
| MT32-pi (auto-shown) | Synth, Munt ROM, SoundFont 0..7, Reset Notes | Appears when an MT32-pi is detected on `USER_IO` |

## Hardware Accuracy, Tradeoffs & FPGA Fit

The CPU, x87/MMX unit, L2 cache, PCI/ISA chipset, Super I/O, video, audio, and Ethernet blocks are designed clean-sheet from original vendor datasheets and bus specifications, running on verbatim `Template_MiSTer` (`sys/`). For deep architectural details, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/P55C_CPU_ARCHITECTURE.md](docs/P55C_CPU_ARCHITECTURE.md).

### Key Tradeoffs & Known Limitations
- Single-issue vs. dual-issue U+V: Uses a single-issue 80 MHz pipeline with forwarding, BTB/RAS, and 256 KB on-chip L2 so the complete PCI motherboard fits inside Cyclone V's 41,910 ALMs at high clock speed.
- `Pentium-PC_ET6000` speed tradeoffs: Doubles authentic P55C L1 caches (32 KB/32 KB vs. 16 KB/16 KB), adds an L2 stream prefetcher, and dedicates external SDRAM exclusively to ET6000 video memory — omitting SDRAM-backed EMU8000/GF1 wavetable audio in favor of SB16 + OPL3 + MPU-401 + CD-DA.
- 80 MHz signoff vs. Turbo presets: Strict 4-corner industrial timing closes at 80.0 MHz. Higher Turbo presets (85..120 MHz ET6000, 85..100 MHz Matrox) rely on room-temperature silicon margin; drop back toward 80 MHz if any board shows instability.
- Stubs & scope: PIIX4 UHCI USB and hardware monitor registers are stubs for clean OS Plug-and-Play enumeration; Matrox STORM 3D is untextured Gouraud/Z-buffer matching original Millennium hardware; live Ethernet, multi-track Red Book CD-DA, and `MISTERFS` shared folders require matching `Main_MiSTer` HPS handlers.

### Cyclone V (`5CSEBA6U23I7`) Utilization & 4-Corner Timing (0.000 ns TNS)

Compiled in Quartus Prime 17.0.2 with multicorner TimeQuest analysis enabled across all four corners (Slow/Fast, -40 C / 100 C); all three releases pass 172 / 172 timing checks with 0 M10K inference drops:

| Release Bitstream | ALMs (/ 41,910) | Registers | M10Ks (/ 553) | DSPs (/ 112) | 80 MHz `clk_cpu` Setup | Worst Setup (All Clocks) | Worst Hold |
|---|---:|---:|---:|---:|---:|---:|---:|
| `Pentium-PC_ET6000` (Seed 134) | 41,357 (99%) | 39,685 | 553 (100%) | 45 (40%) | +0.042 ns | +0.042 ns (`clk_cpu`; 148.5 MHz HDMI +0.236 ns, 108 MHz VRAM +0.274 ns) | +0.058 ns |
| `Pentium-PC` (AWE32, Seed 40) | 40,779 (97%) | 38,128 | 539 (97%) | 51 (46%) | +0.135 ns | +0.029 ns (148.5 MHz HDMI) | +0.109 ns |
| `Pentium-PC_GUS` (GUS, Seed 60) | 39,984 (95%) | 37,408 | 533 (96%) | 43 (38%) | +0.053 ns | +0.053 ns (`clk_cpu`) | +0.117 ns |

### Building from Source

```sh
quartus_sh --flow compile PentiumPC -c PentiumPC_ET6000   # Flagship ET6000 build
quartus_sh --flow compile PentiumPC -c PentiumPC          # Matrox + AWE32 build
quartus_sh --flow compile PentiumPC -c PentiumPC_GUS      # Matrox + GUS build
```

## License, Attribution & Trademarks

- License: Core RTL, simulation, firmware build scripts, and documentation are Copyright (c) 2026 bender under GPL-3.0-or-later ([LICENSE](LICENSE)).
- Attribution: `sys/` is taken verbatim from [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer) by Alexey Melnikov (Sorgelig) and contributors; optional open-source `boot0.rom` / Matrox `boot1.rom` firmware is built from [SeaBIOS](https://www.seabios.org/) (rel-1.16.3, LGPLv3) via [`fw/build_seabios.sh`](fw/build_seabios.sh).
- Trademarks: Independent, unofficial open-source hardware recreation for MiSTer FPGA; not affiliated with Intel, Tseng Labs, MoSys, Matrox, Texas Instruments, Winbond, Realtek, Creative, E-mu, Yamaha, Gravis, Roland, or Microsoft. All trademarks belong to their respective owners.
