#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Clones and builds open-source SeaBIOS (256 KB system BIOS -> fw/roms/boot0.rom
# and 64 KB standard VGA/VBE Option ROM -> fw/roms/boot1.rom) for Socket 7
# Intel 430TX/440FX + PIIX4 hardware. Generated ROMs are untracked in git.

set -euo pipefail

FW_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="${FW_DIR}/seabios-src"
ROM_DIR="${FW_DIR}/roms"
SEABIOS_REPO="${SEABIOS_REPO:-https://git.seabios.org/seabios.git}"
SEABIOS_REF="${SEABIOS_REF:-rel-1.16.3}"

mkdir -p "$ROM_DIR"

if [[ ! -d "$SRC_DIR/.git" ]]; then
    git clone --depth 1 --branch "$SEABIOS_REF" "$SEABIOS_REPO" "$SRC_DIR"
fi

cat > "${SRC_DIR}/.config" <<'EOF'
CONFIG_ROM_SIZE=256
CONFIG_MALLOC_UPPERMEMORY=n
CONFIG_ATA=y
CONFIG_ATA_DMA=y
CONFIG_ATA_PIO32=y
CONFIG_FLOPPY=y
CONFIG_PS2PORT=y
CONFIG_KEYBOARD=y
CONFIG_MOUSE=y
CONFIG_SERIAL=y
CONFIG_LPT=y
CONFIG_USB=n
CONFIG_TCGBIOS=n
CONFIG_MPT_SCSI=n
CONFIG_LSI_SCSI=n
CONFIG_ESP_SCSI=n
CONFIG_MEGASAS=n
CONFIG_PVSCSI=n
CONFIG_NVME=n
CONFIG_SDCARD=n
CONFIG_VIRTIO_BLK=n
CONFIG_VIRTIO_SCSI=n
CONFIG_AHCI=n
CONFIG_DEBUG_LEVEL=1
CONFIG_DEBUG_SERIAL=y
CONFIG_DEBUG_SERIAL_PORT=0x3f8
CONFIG_BUILD_VGABIOS=y
CONFIG_VGA_STANDARD_VGA=y
CONFIG_VGA_PCI=y
CONFIG_VGA_VID=0x102b
CONFIG_VGA_DID=0x0519
CONFIG_VBE=y
EOF

# Patch SeaBIOS ATA BM-DMA to fall back to PIO when invoked in Virtual-8086 /
# protected mode (CR0.PE == 1 via unprivileged SMSW), where ES:BX is a paged
# V86 linear address rather than a physical PRDT address, and honor VERSION
# override in scripts/buildversion.py so local patches never embed hostnames.
python3 - "${SRC_DIR}" <<'PY'
import pathlib
import sys

src = pathlib.Path(sys.argv[1])

ata_p = src / "src" / "hw" / "ata.c"
ata_txt = ata_p.read_text()
if "cr0_vm86_read() & CR0_PE" not in ata_txt:
    needle = "    if (! CONFIG_ATA_DMA)\n        return -1;\n"
    patch = (
        needle
        + "    if (cr0_vm86_read() & CR0_PE)\n"
        + "        // Virtual-8086 callers pass paged linear addresses; use PIO.\n"
        + "        return -1;\n"
    )
    if needle not in ata_txt:
        raise SystemExit("ERROR: ata_try_dma anchor not found in src/hw/ata.c")
    ata_p.write_text(ata_txt.replace(needle, patch, 1))

bv_p = src / "scripts" / "buildversion.py"
bv_txt = bv_p.read_text()
if 'os.environ.get("VERSION")' not in bv_txt:
    needle = "    cleanbuild, toolstr = tool_versions(options.tools)\n"
    patch = (
        needle
        + '    env_ver = os.environ.get("VERSION")\n'
        + "    if env_ver:\n"
        + "        write_version(outfile, env_ver, toolstr)\n"
        + "        return\n"
    )
    if needle not in bv_txt:
        raise SystemExit("ERROR: tool_versions anchor not found in scripts/buildversion.py")
    bv_p.write_text(bv_txt.replace(needle, patch, 1))

post_p = src / "src" / "post.c"
post_txt = post_p.read_text()
if "outb(0xb6, 0x43);" not in post_txt:
    needle = "    enable_vga_console();\n"
    patch = (
        needle
        + "    // Emit classic Socket 7 100 ms ~1000 Hz PIT Channel 2 POST beep.\n"
        + "    outb(0xb6, 0x43);\n"
        + "    outb(1193 & 0xff, 0x42);\n"
        + "    outb(1193 >> 8, 0x42);\n"
        + "    u8 spkr_p61 = inb(0x61);\n"
        + "    outb(spkr_p61 | 0x03, 0x61);\n"
        + "    msleep(100);\n"
        + "    outb(spkr_p61 & ~0x03, 0x61);\n"
    )
    if needle not in post_txt:
        raise SystemExit("ERROR: enable_vga_console anchor not found in src/post.c")
    post_p.write_text(post_txt.replace(needle, patch, 1))
PY

rm -f "${SRC_DIR}/out/autoversion.h" "${SRC_DIR}/out/autovgaversion.h" \
      "${SRC_DIR}/out/version.o" "${SRC_DIR}/out/vgaversion.o" \
      "${SRC_DIR}/out/romlayout16.lds"

SEABIOS_CLEAN_VER="rel-1.16.3-0-ga6ed6b7-1997-Socket7"
make -C "$SRC_DIR" PYTHON=python3 olddefconfig
VERSION="$SEABIOS_CLEAN_VER" make -C "$SRC_DIR" -j"$(nproc)" PYTHON=python3 \
    VERSION="$SEABIOS_CLEAN_VER" EXTRAVERSION="-1997-Socket7" \
    out/bios.bin out/vgabios.bin

cp "${SRC_DIR}/out/bios.bin" "${ROM_DIR}/boot0.rom"
cp "${SRC_DIR}/out/vgabios.bin" "${ROM_DIR}/boot1.rom"

# Pad boot1.rom to 64 KB if smaller
python3 - "${ROM_DIR}/boot1.rom" <<'PY'
import sys
p = sys.argv[1]
d = open(p, "rb").read()
if len(d) < 65536:
    open(p, "wb").write(d + b"\xff" * (65536 - len(d)))
PY

ls -lh "${ROM_DIR}/boot0.rom" "${ROM_DIR}/boot1.rom"
