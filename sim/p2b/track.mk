# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Track P2B full-motherboard integrated Verilator simulation rules.

P2B_BUILD      := build/p2b
P2B_BIN        := $(P2B_BUILD)/Vtb_motherboard_wrap
P2B_ET6K_BUILD := build/p2b_et6000
P2B_ET6K_BIN   := $(P2B_ET6K_BUILD)/Vtb_motherboard_wrap

P2B_SV := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/pkg/aud_sdram_pkg.sv \
	$(ROOT)/rtl/cpu/cpu_p55c_pkg.sv \
	$(ROOT)/rtl/cpu/p55c_btb.sv \
	$(ROOT)/rtl/cpu/p55c_tlb_ptw.sv \
	$(ROOT)/rtl/cpu/p55c_l1i.sv \
	$(ROOT)/rtl/cpu/p55c_l1d.sv \
	$(ROOT)/rtl/cpu/p55c_alu.sv \
	$(ROOT)/rtl/cpu/p55c_muldiv.sv \
	$(ROOT)/rtl/cpu/p55c_decode.sv \
	$(ROOT)/rtl/cpu/p55c_urom.sv \
	$(ROOT)/rtl/cpu/p55c_sys_exec.sv \
	$(ROOT)/rtl/cpu/p55c_core.sv \
	$(ROOT)/rtl/cache/l2_cache.sv \
	$(ROOT)/rtl/fpu/fpu_00_pkg.sv \
	$(ROOT)/rtl/fpu/fpu_regfile.sv \
	$(ROOT)/rtl/fpu/fpu_round.sv \
	$(ROOT)/rtl/fpu/fpu_addsub.sv \
	$(ROOT)/rtl/fpu/fpu_mul64.sv \
	$(ROOT)/rtl/fpu/fpu_divsqrt.sv \
	$(ROOT)/rtl/fpu/fpu_trans_rom.sv \
	$(ROOT)/rtl/fpu/fpu_trans_ucode.sv \
	$(ROOT)/rtl/fpu/fpu_trans.sv \
	$(ROOT)/rtl/fpu/mmx_alu.sv \
	$(ROOT)/rtl/fpu/p55c_fpu_mmx.sv \
	$(ROOT)/rtl/chipset/seabios_bios_rom.sv \
	$(ROOT)/rtl/chipset/chipset_bios_flash.sv \
	$(ROOT)/rtl/chipset/piix4_pic_pit.sv \
	$(ROOT)/rtl/chipset/piix4_dma_8237.sv \
	$(ROOT)/rtl/chipset/piix4_rtc_spd.sv \
	$(ROOT)/rtl/chipset/piix4_acpi_smb.sv \
	$(ROOT)/rtl/chipset/piix4_ide_bm.sv \
	$(ROOT)/rtl/chipset/chipset_430tx_piix4.sv \
	$(ROOT)/rtl/isa/sio_fifo_m10k.sv \
	$(ROOT)/rtl/isa/fdc_82077aa.sv \
	$(ROOT)/rtl/isa/lpt_ieee1284.sv \
	$(ROOT)/rtl/isa/uart_16550a.sv \
	$(ROOT)/rtl/isa/kbc_8042.sv \
	$(ROOT)/rtl/isa/mpu401_game_lm78.sv \
	$(ROOT)/rtl/isa/superio_w83977tf.sv \
	$(ROOT)/rtl/video/et6000_00_pkg.sv \
	$(ROOT)/rtl/video/et6000_acl.sv \
	$(ROOT)/rtl/video/et6000_bios_rom.sv \
	$(ROOT)/rtl/video/et6000_mdram_ctrl.sv \
	$(ROOT)/rtl/video/et6000_scanout.sv \
	$(ROOT)/rtl/video/et6000_top.sv \
	$(ROOT)/rtl/video/et6000_vga_dac.sv \
	$(ROOT)/rtl/video/mga2064w_00_pkg.sv \
	$(ROOT)/rtl/video/mga2064w_vga_dac.sv \
	$(ROOT)/rtl/video/mga2064w_scanout.sv \
	$(ROOT)/rtl/video/mga2064w_storm.sv \
	$(ROOT)/rtl/video/mga2064w_top.sv \
	$(ROOT)/rtl/audio/aud_sdram_ctrl.sv \
	$(ROOT)/rtl/audio/sb16_awe_pnp.sv \
	$(ROOT)/rtl/audio/sb16_dsp.sv \
	$(ROOT)/rtl/audio/ymf262_opl3.sv \
	$(ROOT)/rtl/audio/emu8000_lut.sv \
	$(ROOT)/rtl/audio/emu8000.sv \
	$(ROOT)/rtl/audio/gus_gf1_lut.sv \
	$(ROOT)/rtl/audio/gus_gf1.sv \
	$(ROOT)/rtl/audio/audio_subsys.sv \
	$(ROOT)/rtl/net/rtl8029_pci.sv \
	$(ROOT)/rtl/net/ddr3_burst_arb.sv \
	$(ROOT)/rtl/net/audio_out_resampler.sv \
	$(ROOT)/rtl/pentium_pc_top.sv \
	p2b/tb_motherboard_wrap.sv

.PHONY: test-p2b test-p2b-et6000

$(P2B_BIN): $(P2B_SV) p2b/tb_motherboard_soc.cpp
	@mkdir -p $(P2B_BUILD) /tmp/pentium_shots
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(P2B_BUILD) --top-module tb_motherboard_wrap \
		$(P2B_SV) p2b/tb_motherboard_soc.cpp

$(P2B_ET6K_BIN): $(P2B_SV) p2b/tb_motherboard_soc.cpp
	@mkdir -p $(P2B_ET6K_BUILD) /tmp/pentium_shots
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-GENABLE_AWE32=0 -GENABLE_GUS=0 -GENABLE_ET6000=1 \
		-CFLAGS "-DPENTIUM_VIDEO_ET6000=1" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(P2B_ET6K_BUILD) --top-module tb_motherboard_wrap \
		$(P2B_SV) p2b/tb_motherboard_soc.cpp

test-p2b-et6000: $(P2B_ET6K_BIN)
	@mkdir -p /tmp/pentium_shots
	./$(P2B_ET6K_BIN)

test-p2b: $(P2B_BIN) $(P2B_ET6K_BIN)
	@mkdir -p /tmp/pentium_shots
	./$(P2B_BIN)
	./$(P2B_ET6K_BIN)
