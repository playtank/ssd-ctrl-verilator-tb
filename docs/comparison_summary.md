# Comparison summary: MODE_STRICT_TAG_CID and MODE_COARSE_SMOOTH

This is a fill-in template. Copy the values from `make compare` (table), `out/*.kv`,
`logs/*.log` and `out/*.cov.csv`. Leave interpretation to the measured numbers.

| Field | Value |
|---|---|
| Date / commit | |
| Verilator version | |
| Seed(s) | |
| Command used | `make compare SEED=...` |
| `COV_GOAL`, `COARSE_WIN`, `SMOOTH_N` | |

## 1. Approaches under comparison

| | MODE_STRICT_TAG_CID (`+MODE=strict`) | MODE_COARSE_SMOOTH (`+MODE=coarse`) |
|---|---|---|
| Completion checking | Per-tag state machine (PEND, ISSUED, DONE) checked at every event | Completions queued and examined every `COARSE_WIN` cycles, matched by per-tag outstanding count |
| Read-data check | Exact value, captured at command issue | Accepted if equal to the committed value, an outstanding write to the LBA, or one of the last four aborted writes to the LBA |
| Hazard check at `ch_cmd` | Yes (older conflicting same-LBA op active) | No |
| Abort / retry classification | Explicit (abort cancel, abort in flight, retry suppressed by abort, retry exhausted) | Abort completion accepted if an abort request was seen for the tag |
| DUT configuration | `cfg_smooth_n = 0` | `cfg_smooth_n = SMOOTH_N`: command offers and completion loads only on every N-th cycle |
| Stimulus | Identical directed sequences D1 to D12, then constrained-random items from the same seeded stream | same |

## 2. Latency (target: worst case <= 4 cycles)

Latency is measured by the cycle-accurate probe in both runs, so the two columns are directly comparable.

* Arbitration latency: cycles a pending transaction is eligible (no older conflicting same-LBA op) and the backend is not stalling, from the cycle after request accept until the `ch_cmd` handshake. Minimum is 1.
* Response latency: cycles between the final backend response (or abort cancel) and the first cycle `rsp_valid` shows that completion, counting only cycles in which the output port is idle. Cycles where the port is occupied by another completion are not counted, and host stalls (`rsp_ready` low) are never counted.
* Checker-observed latency (coarse mode only): window-quantised time from the last backend event on the tag to the cycle the deferred check examines it. It includes host stalls and is reported for reference, not used for acceptance.

| Metric | Strict | Coarse | Target | Met? (S / C) |
|---|---|---|---|---|
| `arb_lat_max` | | | <= 4 | |
| `arb_lat_mean` | | | n/a | n/a |
| `arb_lat_over_limit` | | | 0 | |
| `rsp_lat_max` | | | <= 4 | |
| `rsp_lat_mean` | | | n/a | n/a |
| `rsp_lat_over_limit` | | | 0 | |
| `checker_obs_lat_max` | | | informational | n/a |
| `latency_ok` | | | 1 | |

## 3. Corner-case coverage (target: 100% of 6 bins)

A bin is 100% when `hits >= COV_GOAL`.

| Bin | Strict hits | Strict % | Coarse hits | Coarse % |
|---|---|---|---|---|
| backpressure | | | | |
| concurrent_requests | | | | |
| out_of_order | | | | |
| retry | | | | |
| abort | | | | |
| retry_plus_abort | | | | |
| `cov_bins_full` (of 6) | | | | |

Supplementary counters (printed in the log, not required bins): abort cancel / offered / in flight / ignored late, retry exhausted, retry suppressed by abort, read-over-write out-of-order, same-LBA and cross-LBA concurrent cycles, stall cycles and longest stall.

## 4. False-pass and false-fail behaviour

Definitions used by the testbench (`out/*.kv`):

* `faults_injected`: faults the testbench inserted (`+INJECT=...`). Ground truth, independent of either checker.
* `reference_findings`: findings of the cycle-accurate reference model. In strict mode these are the checker's own findings.
* `false_pass = 1` when faults were injected but the mode reported no error, or the reference model or a directed oracle expectation found a problem that the mode did not report.
* `false_fail = 1` when the mode reported errors although nothing was injected and neither the reference model nor the directed oracle found a problem.
* `missed_vs_reference`: reference findings minus mode errors, floored at 0.
* An injected fault whose transaction is later aborted or errored has no host-visible effect, so `faults_injected` can exceed the number of errors.

Run `make regress` and paste the matrix.

| Mode | Inject | Result | injected | errors | oracle | false_pass | false_fail |
|---|---|---|---|---|---|---|---|
| strict | none | | | | | | |
| strict | stale_read | | | | | | |
| strict | misroute | | | | | | |
| strict | phantom_abort | | | | | | |
| strict | dup_completion | | | | | | |
| coarse | none | | | | | | |
| coarse | stale_read | | | | | | |
| coarse | misroute | | | | | | |
| coarse | phantom_abort | | | | | | |
| coarse | dup_completion | | | | | | |

Seed sweep for clean runs (`make sweep SEEDS="1 2 3 4 5"`):

| Seed | Strict result | Strict false_fail | Coarse result | Coarse false_fail |
|---|---|---|---|---|
| | | | | |

Optional DUT mutation check: edit a copy of `rtl/ssd_ctrl.sv` (for example, disable the same-LBA hold in `elig`, or force `rsp_ab` to 0), build it with the same testbench, and record `checker_errors` against `reference_findings` per mode.

| Mutation | Strict errors | Coarse errors | Reference findings |
|---|---|---|---|
| | | | |

## 5. `.log` inspection points

Files: `logs/ssd_ctrl_<mode>[_<inject>][_s<seed>].log`

| Look for | Pattern | Record |
|---|---|---|
| Final verdict | `RESULT:` | |
| Acceptance lines | `latency acceptance:`, `coverage acceptance:` | |
| Limit violations | `LATENCY:` (printed per violating transaction with tag and cycle) | |
| Checker errors | `[STRICT] ERROR`, `[COARSE] ERROR` | |
| Reference cross-check in coarse runs | `[REFOBS] ERROR` | |
| Hazard check | `HAZARD:` | |
| Injection record | `[INJECT]` | |
| Directed oracle | `[ORACLE]` | |
| Per-transaction trace (`VERBOSE=1`) | `REQUEST`, `ISSUE`, `RETRY`, `ABORT`, `RESP ... absorbed by abort`, `COMPLETE`, `OOO` | |
| Latency histograms | lines under `LATENCY (cycle-accurate probe` | |
| Coverage table | block under `CORNER-CASE COVERAGE` | |

## 6. `.vcd` waveform inspection points

Files: `waves/ssd_ctrl_<name>.window.vcd` (`WAVE=window`) or `.full.vcd` (`WAVE=full`). Top scope `ssd_ctrl_tb`.

| Signal group | Signals | What to confirm | Observed |
|---|---|---|---|
| Event flags | `dbg_ev[5:0]` (0 backpressure, 1 retry, 2 abort, 3 out-of-order, 4 same-LBA concurrency, 5 error), `dbg_active`, `dbg_phase` | Window opens 4 cycles before and closes 6 cycles after each flagged event | |
| Backpressure | `rsp_valid`, `rsp_ready`, `rsp_tag`, `rsp_rdata`, `rsp_abort` | Payload constant while `rsp_valid=1` and `rsp_ready=0` | |
| Command channel | `ch_cmd_valid`, `ch_cmd_ready`, `ch_cmd_tag`, `ch_cmd_lba`, `ch_cmd_we`, `bk_stall_now` | `ch_cmd_valid` held until `ch_cmd_ready`; no same-LBA command while an older conflicting one is in flight | |
| Backend response | `ch_rsp_valid`, `ch_rsp_tag`, `ch_rsp_err` | Error response followed by a new `ch_cmd` for the same tag (retry); response after abort produces no data completion | |
| Abort | `abort_valid`, `abort_tag` | Abort cycle versus `ch_rsp_valid` for the same tag; completion has `rsp_abort=1` | |
| Cadence (coarse) | `dut.cfg_smooth_n`, `dut.cad_cnt`, `dut.cad_hit` | Offers and loads only when `cad_hit=1` | |
| DUT table | `dut.st[*]` (0 idle, 1 pending, 2 issued, 3 done), `dut.t_retry[*]`, `dut.t_abort[*]` | State sequence per tag matches the log trace | |
| Arbitration latency | `req_valid && req_ready` cycle to `ch_cmd_valid && ch_cmd_ready` cycle | Count cycles for any tag logged with `arb_wait` >= 3 | |
| Response latency | `ch_rsp_valid` cycle to first `rsp_valid` cycle for that tag | Count idle-port cycles for any tag logged with a `LATENCY:` line | |

## 7. Observations

Write only what the tables above show.

| Topic | Strict | Coarse |
|---|---|---|
| Latency target | | |
| Coverage target | | |
| Detected injected faults | | |
| Missed findings | | |
| Reported errors on clean runs | | |
| Simulation cycles and run time | | |
