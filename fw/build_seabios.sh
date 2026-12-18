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
CONFIG_ATA=y
CONFIG_ATA_DMA=y
CONFIG_ATA_PIO32=y
CONFIG_FLOPPY=y
CONFIG_PS2PORT=y
CONFIG_KEYBOARD=y
CONFIG_MOUSE=y
CONFIG_SERIAL=y
CONFIG_LPT=y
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

make -C "$SRC_DIR" olddefconfig
make -C "$SRC_DIR" -j"$(nproc)" out/bios.bin out/vgabios.bin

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
