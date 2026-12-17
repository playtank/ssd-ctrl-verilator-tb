# ssd-ctrl-verilator-tb
SSD channel/request control verification testbench and corner-case experiments on Verilator (macOS).

```
rtl/ssd_ctrl.sv            controller (tag table, same-LBA hazard hold, retry, abort, optional cadence smoothing)
tb/ssd_ctrl_pkg.sv         reference model, coarse checker, coverage tracker, latency probes, RNG
tb/ssd_ctrl_tb.sv          backend model, fault injection, directed + constrained-random stimulus, reporting
scripts/vcd_window.awk     cuts a full VCD down to the event windows (WAVE=window)
docs/comparison_summary.md side-by-side comparison template
Makefile                   build / run / compare / regress / sweep
```

Quick start: `make compare` (builds, runs `+MODE=strict` and `+MODE=coarse`, prints a table). `make help` lists targets.
Outputs go to `build/`, `logs/`, `out/` and `waves/`.

`tb/tb_top.sv` and `sim/Makefile` are the earlier baseline testbench and are not used by the new flow.
