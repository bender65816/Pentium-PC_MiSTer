# Track P1D Super I/O & Legacy ISA Verilator Testbench

P1D_BUILD      := build/p1d
P1D_BIN        := $(P1D_BUILD)/Vtb_superio_wrap
P1D_MLAB_BUILD := build/p1d_mlab
P1D_MLAB_BIN   := $(P1D_MLAB_BUILD)/Vtb_superio_wrap

P1D_SV := \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/isa/sio_fifo_m10k.sv \
	$(ROOT)/rtl/isa/fdc_82077aa.sv \
	$(ROOT)/rtl/isa/lpt_ieee1284.sv \
	$(ROOT)/rtl/isa/uart_16550a.sv \
	$(ROOT)/rtl/isa/kbc_8042.sv \
	$(ROOT)/rtl/isa/mpu401_game_lm78.sv \
	$(ROOT)/rtl/isa/superio_w83977tf.sv \
	p1d/tb_superio_wrap.sv

.PHONY: test-p1d

$(P1D_BIN): $(P1D_SV) p1d/tb_superio.cpp
	@mkdir -p $(P1D_BUILD)
	$(VERILATOR) --cc --exe --build -j 0 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-CFLAGS "-O2 -std=c++17 -Wall -Wextra" \
		--Mdir $(P1D_BUILD) \
		--top-module tb_superio_wrap \
		$(P1D_SV) p1d/tb_superio.cpp

$(P1D_MLAB_BIN): $(P1D_SV) p1d/tb_superio.cpp
	@mkdir -p $(P1D_MLAB_BUILD)
	$(VERILATOR) --cc --exe --build -j 0 \
		-GUSE_MLAB=1 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-CFLAGS "-O2 -std=c++17 -Wall -Wextra -DUSE_MLAB=1" \
		--Mdir $(P1D_MLAB_BUILD) \
		--top-module tb_superio_wrap \
		$(P1D_SV) p1d/tb_superio.cpp

test-p1d: $(P1D_BIN) $(P1D_MLAB_BIN)
	./$(P1D_BIN)
	./$(P1D_MLAB_BIN)
