VERILATOR ?= verilator
TOP_MODULE := tb_top
SV_SRCS := ../rtl/ssd_ctrl.sv ../tb/tb_top.sv
OBJ_DIR := obj_dir
BIN := $(OBJ_DIR)/V$(TOP_MODULE)

VFLAGS := --binary --timing -Wall -Wno-DECLFILENAME -Wno-SYNCASYNCNET --top-module $(TOP_MODULE) --Mdir $(OBJ_DIR)

.PHONY: all run clean

all: run

$(BIN): $(SV_SRCS)
	$(VERILATOR) $(VFLAGS) $(SV_SRCS)
	$(MAKE) -C $(OBJ_DIR) -f V$(TOP_MODULE).mk

run: $(BIN)
	./$(BIN)

clean:
	rm -rf $(OBJ_DIR)

