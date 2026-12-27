# SPDX-License-Identifier: GPL-3.0-or-later
# Track P1F Verilator testbench build & execution rules.

P1F_BUILD := build/p1f
P1F_SRCS  := \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/pkg/aud_sdram_pkg.sv \
	$(ROOT)/rtl/isa/sio_fifo_m10k.sv \
	$(ROOT)/rtl/audio/aud_sdram_ctrl.sv \
	$(ROOT)/rtl/audio/sb16_awe_pnp.sv \
	$(ROOT)/rtl/audio/sb16_dsp.sv \
	$(ROOT)/rtl/audio/ymf262_opl3.sv \
	$(ROOT)/rtl/audio/emu8000_lut.sv \
	$(ROOT)/rtl/audio/emu8000.sv \
	$(ROOT)/rtl/audio/gus_gf1_lut.sv \
	$(ROOT)/rtl/audio/gus_gf1.sv \
	$(ROOT)/rtl/audio/audio_subsys.sv

.PHONY: test-p1f test-p1f-doom

P1F_DOOM_M10K_BUILD := build/p1f_doom_m10k
P1F_DOOM_MLAB_BUILD := build/p1f_doom_mlab

P1F_DOOM_SV := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(P1F_SRCS) \
	$(ROOT)/rtl/chipset/seabios_bios_rom.sv \
	$(ROOT)/rtl/chipset/chipset_bios_flash.sv \
	$(ROOT)/rtl/chipset/piix4_pic_pit.sv \
	$(ROOT)/rtl/chipset/piix4_dma_8237.sv \
	$(ROOT)/rtl/chipset/piix4_rtc_spd.sv \
	$(ROOT)/rtl/chipset/piix4_acpi_smb.sv \
	$(ROOT)/rtl/chipset/piix4_ide_bm.sv \
	$(ROOT)/rtl/chipset/chipset_430tx_piix4.sv \
	p1f/tb_pic_sb16_doom_wrap.sv

$(P1F_BUILD)/Vaudio_subsys: $(P1F_SRCS) p1f/tb_audio.cpp
	@mkdir -p $(P1F_BUILD)
	$(VERILATOR) --cc --exe --build -j 4 -Wall \
		-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-O3 --x-assign 0 --x-initial 0 \
		--Mdir $(P1F_BUILD) \
		-GENABLE_AWE32=1 -GENABLE_GUS=1 \
		--top-module audio_subsys \
		$(P1F_SRCS) p1f/tb_audio.cpp

$(P1F_DOOM_M10K_BUILD)/Vtb_pic_sb16_doom_wrap: $(P1F_DOOM_SV) p1f/tb_pic_sb16_doom.cpp
	@mkdir -p $(P1F_DOOM_M10K_BUILD)
	$(VERILATOR) --cc --exe --build -j 4 -Wall \
		-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-O3 --x-assign 0 --x-initial 0 \
		--Mdir $(P1F_DOOM_M10K_BUILD) \
		-GUSE_MLAB=0 \
		--top-module tb_pic_sb16_doom_wrap \
		$(P1F_DOOM_SV) p1f/tb_pic_sb16_doom.cpp

$(P1F_DOOM_MLAB_BUILD)/Vtb_pic_sb16_doom_wrap: $(P1F_DOOM_SV) p1f/tb_pic_sb16_doom.cpp
	@mkdir -p $(P1F_DOOM_MLAB_BUILD)
	$(VERILATOR) --cc --exe --build -j 4 -Wall \
		-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-O3 --x-assign 0 --x-initial 0 \
		--Mdir $(P1F_DOOM_MLAB_BUILD) \
		-GUSE_MLAB=1 \
		--top-module tb_pic_sb16_doom_wrap \
		$(P1F_DOOM_SV) p1f/tb_pic_sb16_doom.cpp

test-p1f-doom: $(P1F_DOOM_M10K_BUILD)/Vtb_pic_sb16_doom_wrap $(P1F_DOOM_MLAB_BUILD)/Vtb_pic_sb16_doom_wrap
	./$(P1F_DOOM_M10K_BUILD)/Vtb_pic_sb16_doom_wrap
	./$(P1F_DOOM_MLAB_BUILD)/Vtb_pic_sb16_doom_wrap

test-p1f: $(P1F_BUILD)/Vaudio_subsys test-p1f-doom
	./$(P1F_BUILD)/Vaudio_subsys
