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

.PHONY: test-p1f

$(P1F_BUILD)/Vaudio_subsys: $(P1F_SRCS) p1f/tb_audio.cpp
	@mkdir -p $(P1F_BUILD)
	$(VERILATOR) --cc --exe --build -j 4 -Wall \
		-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-O3 --x-assign 0 --x-initial 0 \
		--Mdir $(P1F_BUILD) \
		-GENABLE_AWE32=1 -GENABLE_GUS=1 \
		--top-module audio_subsys \
		$(P1F_SRCS) p1f/tb_audio.cpp

test-p1f: $(P1F_BUILD)/Vaudio_subsys
	./$(P1F_BUILD)/Vaudio_subsys
