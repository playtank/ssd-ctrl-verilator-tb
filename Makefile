# ssd_ctrl Verilator verification project (macOS / native Verilator)
#
#   make help            list targets and variables
#   make build           build the simulator (incremental)
#   make run-strict      run MODE_STRICT_TAG_CID
#   make run-coarse      run MODE_COARSE_SMOOTH
#   make compare         run both modes on identical stimulus and print a side-by-side table
#   make regress         both modes x {clean + 4 injected faults}
#   make sweep           clean runs of both modes over several seeds
#
# Variables: SEED=<n> WAVE=none|window|full INJECT=none|stale_read|misroute|phantom_abort|dup_completion
#            COV_GOAL=<n> COARSE_WIN=<n> SMOOTH_N=<n> VERBOSE=0|1|2 ALLOW_FAIL=1 EXTRA="+PLUSARG ..."

SHELL      := /bin/bash
VERILATOR  ?= verilator
TOP        := ssd_ctrl_tb
SRCS       := rtl/ssd_ctrl.sv tb/ssd_ctrl_pkg.sv tb/ssd_ctrl_tb.sv
BUILD      := build
OUT        := out
LOGS       := logs
WAVES      := waves
BIN        := $(BUILD)/V$(TOP)

SEED       ?= 1
WAVE       ?= none
INJECT     ?= none
COV_GOAL   ?= 4
COARSE_WIN ?= 4
SMOOTH_N   ?= 2
VERBOSE    ?= 1
ALLOW_FAIL ?= 0
KEEP_FULL  ?= 0   # WAVE=window: keep the unfiltered dump as out/<name>.tmp.vcd
SEEDS      ?= 1 2 3 4 5
EXTRA      ?=

VFLAGS := --binary --timing --trace -Wall --top-module $(TOP) --Mdir $(BUILD) -o V$(TOP) -j 0

# Output naming: <mode>[_<inject>][_s<seed>]
SFX = $(if $(filter none,$(INJECT)),,_$(INJECT))$(if $(filter 1,$(SEED)),,_s$(SEED))

.PHONY: all help build lint run run-strict run-coarse compare regress sweep clean distclean

all: run

help:
	@echo "Targets:"
	@echo "  build        build simulator into $(BUILD)/ (incremental)"
	@echo "  lint         verilator -Wall lint of RTL and of RTL+testbench"
	@echo "  run-strict   run MODE_STRICT_TAG_CID  (+MODE=strict)"
	@echo "  run-coarse   run MODE_COARSE_SMOOTH   (+MODE=coarse)"
	@echo "  run          run both modes"
	@echo "  compare      run both modes with identical stimulus, print side-by-side table"
	@echo "  regress      both modes x {none, stale_read, misroute, phantom_abort, dup_completion}"
	@echo "  sweep        clean runs of both modes for SEEDS='$(SEEDS)'"
	@echo "  clean        remove $(BUILD)/   distclean: also $(OUT)/ $(LOGS)/ $(WAVES)/"
	@echo "Variables: SEED WAVE=none|window|full INJECT COV_GOAL COARSE_WIN SMOOTH_N VERBOSE ALLOW_FAIL KEEP_FULL EXTRA"

build: $(BIN)

$(BIN): $(SRCS)
	@$(VERILATOR) $(VFLAGS) $(SRCS)

lint:
	$(VERILATOR) --lint-only -Wall --top-module ssd_ctrl rtl/ssd_ctrl.sv
	$(VERILATOR) --lint-only --timing -Wall --top-module $(TOP) $(SRCS)

# $(call run_mode,<strict|coarse>)
define run_mode
@mkdir -p $(OUT) $(LOGS) $(WAVES)
@name=ssd_ctrl_$(1)$(SFX); \
 vcdarg=""; \
 if [ "$(WAVE)" = "full" ]; then vcdarg="+VCD=$(WAVES)/$$name.full.vcd"; \
 elif [ "$(WAVE)" = "window" ]; then vcdarg="+VCD=$(OUT)/$$name.tmp.vcd +WINDOWS=$(OUT)/$$name.windows"; fi; \
 set -o pipefail; \
 ./$(BIN) +MODE=$(1) +SEED=$(SEED) +INJECT=$(INJECT) +WAVE=$(WAVE) +COV_GOAL=$(COV_GOAL) \
   +COARSE_WIN=$(COARSE_WIN) +SMOOTH_N=$(SMOOTH_N) +VERBOSE=$(VERBOSE) \
   +SUMMARY=$(OUT)/$$name.kv +COVRPT=$(OUT)/$$name.cov.csv $$vcdarg $(EXTRA) 2>&1 | tee $(LOGS)/$$name.log; \
 rc=$$?; \
 if [ "$(WAVE)" = "window" ] && [ -f $(OUT)/$$name.tmp.vcd ]; then \
   awk -v WIN=$(OUT)/$$name.windows -f scripts/vcd_window.awk $(OUT)/$$name.tmp.vcd > $(WAVES)/$$name.window.vcd; \
   [ "$(KEEP_FULL)" = "1" ] || rm -f $(OUT)/$$name.tmp.vcd; \
   echo "waveform windows: $(WAVES)/$$name.window.vcd ($$(wc -l < $(OUT)/$$name.windows | tr -d ' ') windows)"; \
 fi; \
 [ $$rc -eq 0 ] || exit $$rc; \
 res=$$(sed -n 's/^result=//p' $(OUT)/$$name.kv); \
 echo "log: $(LOGS)/$$name.log  summary: $(OUT)/$$name.kv  coverage: $(OUT)/$$name.cov.csv"; \
 case "$$res" in PASS|FAULT_DETECTED) ;; *) echo "result: $$res"; [ "$(ALLOW_FAIL)" = "1" ] || exit 1;; esac
endef

run-strict: $(BIN)
	$(call run_mode,strict)

run-coarse: $(BIN)
	$(call run_mode,coarse)

run: run-strict run-coarse

# Side-by-side comparison. Both runs always complete; FAIL results do not stop the target.
compare: $(BIN)
	@$(MAKE) --no-print-directory run-strict ALLOW_FAIL=1 VERBOSE=0 > /dev/null || true
	@$(MAKE) --no-print-directory run-coarse ALLOW_FAIL=1 VERBOSE=0 > /dev/null || true
	@awk -F= 'NR==FNR { a[$$1]=$$2; next } \
	  { b[$$1]=$$2; if (!($$1 in s)) { o[n++]=$$1; s[$$1]=1 } } \
	  END { printf "%-30s %-18s %-18s\n", "metric", "strict", "coarse"; \
	        printf "%-30s %-18s %-18s\n", "------", "------", "------"; \
	        for (i=0;i<n;i++) printf "%-30s %-18s %-18s\n", o[i], a[o[i]], b[o[i]] }' \
	  $(OUT)/ssd_ctrl_strict$(SFX).kv $(OUT)/ssd_ctrl_coarse$(SFX).kv

INJECTS := none stale_read misroute phantom_abort dup_completion

regress: $(BIN)
	@mkdir -p $(OUT)/regress $(LOGS)
	@printf "%-8s %-16s %-18s %-9s %-7s %-7s %-10s %-10s\n" mode inject result injected errors oracle false_pass false_fail > $(OUT)/regress_matrix.txt
	@for m in strict coarse; do for i in $(INJECTS); do \
	  n=$(OUT)/regress/$${m}_$${i}_s$(SEED); \
	  ./$(BIN) +MODE=$$m +SEED=$(SEED) +INJECT=$$i +VERBOSE=0 +COV_GOAL=$(COV_GOAL) +COARSE_WIN=$(COARSE_WIN) +SMOOTH_N=$(SMOOTH_N) \
	    +SUMMARY=$$n.kv +COVRPT=$$n.cov.csv $(EXTRA) > $(LOGS)/regress_$${m}_$${i}_s$(SEED).log 2>&1; \
	  g() { sed -n "s/^$$1=//p" $$n.kv; }; \
	  printf "%-8s %-16s %-18s %-9s %-7s %-7s %-10s %-10s\n" $$m $$i "$$(g result)" "$$(g faults_injected)" "$$(g checker_errors)" \
	    "$$(g oracle_mismatches)" "$$(g false_pass)" "$$(g false_fail)" >> $(OUT)/regress_matrix.txt; \
	 done; done
	@cat $(OUT)/regress_matrix.txt

sweep: $(BIN)
	@mkdir -p $(OUT)/sweep $(LOGS)
	@printf "%-6s %-8s %-8s %-8s %-8s %-9s %-7s %-10s %-10s\n" seed mode result arb_max rsp_max cov_bins errors false_pass false_fail
	@for s in $(SEEDS); do for m in strict coarse; do \
	  n=$(OUT)/sweep/$${m}_s$$s; \
	  ./$(BIN) +MODE=$$m +SEED=$$s +VERBOSE=0 +COV_GOAL=$(COV_GOAL) +COARSE_WIN=$(COARSE_WIN) +SMOOTH_N=$(SMOOTH_N) \
	    +SUMMARY=$$n.kv +COVRPT=$$n.cov.csv $(EXTRA) > $(LOGS)/sweep_$${m}_s$$s.log 2>&1; \
	  g() { sed -n "s/^$$1=//p" $$n.kv; }; \
	  printf "%-6s %-8s %-8s %-8s %-8s %-9s %-7s %-10s %-10s\n" $$s $$m "$$(g result)" "$$(g arb_lat_max)" "$$(g rsp_lat_max)" \
	    "$$(g cov_bins_full)/6" "$$(g checker_errors)" "$$(g false_pass)" "$$(g false_fail)"; \
	 done; done

clean:
	rm -rf $(BUILD)

distclean: clean
	rm -rf $(OUT) $(LOGS) $(WAVES)
