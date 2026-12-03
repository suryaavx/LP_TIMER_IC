SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
VERILOG_SOURCES += $(SRC_DIR)/tt_um_lp_timer_ic.v $(SRC_DIR)/lp_timer_ic_top.v $(PWD)/tb.v
COMPILE_ARGS += -DGENERIC_ICG
TOPLEVEL = tb
COCOTB_TEST_MODULES = test_lp_timer
export PYTHONPATH := $(PWD):$(PYTHONPATH)
include $(shell cocotb-config --makefiles)/Makefile.sim
