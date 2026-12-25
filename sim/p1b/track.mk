# Track P1B (x87 FPU + MMX) Verilator Oracle Testbench

P1B_BUILD  := build/p1b
P1B_BIN    := $(P1B_BUILD)/Vtb_fpu_wrap
P1B_VFLAGS ?=
P1B_SRCS   := \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(sort $(wildcard $(ROOT)/rtl/fpu/*.sv)) \
	p1b/tb_fpu_wrap.sv

.PHONY: test-p1b clean-p1b

$(P1B_BIN): $(P1B_SRCS) p1b/tb_fpu_mmx.cpp
	@mkdir -p $(P1B_BUILD)
	$(VERILATOR) --cc --exe --build -j 0 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		$(P1B_VFLAGS) $(VFLAGS_EXTRA) \
		-CFLAGS "-O2 -std=c++17" -LDFLAGS "-lm -lquadmath" \
		--Mdir $(P1B_BUILD) --top-module tb_fpu_wrap \
		$(P1B_SRCS) p1b/tb_fpu_mmx.cpp

test-p1b: $(P1B_BIN)
	./$(P1B_BIN)

clean-p1b:
	rm -rf $(P1B_BUILD)
