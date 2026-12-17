`timescale 1ns/1ps
// Shared types and verification components for the ssd_ctrl testbench.
//
//  rng_c         : deterministic xorshift32 generator (same stream in every mode).
//  lat_stats_c   : min/max/mean/histogram accumulator with a limit counter.
//  cov_tracker_c : explicit corner-case coverage tracker (no covergroup constructs).
//  ref_model_c   : cycle-accurate per-tag transaction model. It always runs. It feeds the
//                  coverage tracker and the latency probes. In MODE_STRICT_TAG_CID its
//                  findings are the checker verdict. In MODE_COARSE_SMOOTH they are only
//                  reported as a cross-reference.
//  coarse_chk_c  : deferred, window-based completion checker used by MODE_COARSE_SMOOTH.
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off BLKSEQ */
package ssd_ctrl_pkg;

    // ------------------------------------------------------------------ configuration
    localparam int TAG_W        = 4;
    localparam int LBA_W        = 8;
    localparam int DATA_W       = 32;
    localparam int NTAGS        = 1 << TAG_W;
    localparam int NLBAS        = 1 << LBA_W;
    localparam int MAX_INFLIGHT = 4;
    localparam int MAX_RETRY    = 2;
    localparam int LAT_LIMIT    = 4;     // acceptance limit in clock cycles

    typedef logic [TAG_W-1:0]  tag_t;
    typedef logic [LBA_W-1:0]  lba_t;
    typedef logic [DATA_W-1:0] data_t;

    typedef enum int {MODE_STRICT_TAG_CID = 0, MODE_COARSE_SMOOTH = 1} mode_e;
    typedef enum int {INJ_NONE = 0, INJ_STALE_READ = 1, INJ_MISROUTE = 2,
                      INJ_PHANTOM_ABORT = 3, INJ_DUP_COMPLETION = 4} inject_e;
    typedef enum logic [1:0] {T_IDLE = 2'd0, T_PEND = 2'd1, T_ISSUED = 2'd2, T_DONE = 2'd3} tstate_e;

    // Event mask returned by ref_model_c::step (used for waveform windows)
    localparam int EVT_BACKPRESSURE = 1;
    localparam int EVT_RETRY        = 2;
    localparam int EVT_ABORT        = 4;
    localparam int EVT_OOO          = 8;
    localparam int EVT_SAME_LBA     = 16;
    localparam int EVT_ERROR        = 32;

    // Coverage bin indices
    localparam int B_BACKPRESSURE = 0;
    localparam int B_CONCURRENT   = 1;
    localparam int B_OUT_OF_ORDER = 2;
    localparam int B_RETRY        = 3;
    localparam int B_ABORT        = 4;
    localparam int B_RETRY_ABORT  = 5;
    localparam int NBINS          = 6;

    // One sampled clock cycle (values taken just before the clock edge)
    typedef struct {
        bit    req_hs;
        bit    req_we;
        tag_t  req_tag;
        lba_t  req_lba;
        data_t req_wdata;
        bit    abort_v;
        tag_t  abort_tag;
        bit    cmd_valid;
        bit    cmd_ready;
        bit    cmd_we;
        tag_t  cmd_tag;
        lba_t  cmd_lba;
        data_t cmd_wdata;
        bit    brsp_valid;
        tag_t  brsp_tag;
        data_t brsp_rdata;
        bit    brsp_err;
        bit    rsp_valid;
        bit    rsp_ready;
        bit    rsp_we;
        tag_t  rsp_tag;
        lba_t  rsp_lba;
        data_t rsp_rdata;
        bit    rsp_err;
        bit    rsp_abort;
        logic [1:0] rsp_retries;
        // extra completion beat injected by the fault shim (not driven by the DUT)
        bit    xb_valid;
        bit    xb_we;
        tag_t  xb_tag;
        lba_t  xb_lba;
        data_t xb_rdata;
        bit    xb_err;
        bit    xb_abort;
        logic [1:0] xb_retries;
    } cyc_t;

    // ------------------------------------------------------------------ rng
    class rng_c;
        int unsigned s;
        function new(int unsigned seed);
            s = (seed == 0) ? 32'h1BAD_B002 : seed;
        endfunction
        function int unsigned next();
            s = s ^ (s << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            return s;
        endfunction
        function int unsigned range(int unsigned lo, int unsigned hi);
            return lo + (next() % (hi - lo + 1));
        endfunction
        function bit chance(int unsigned pct);
            return (next() % 100) < pct;
        endfunction
    endclass

    // ------------------------------------------------------------------ latency statistics
    class lat_stats_c;
        string name;
        int    count;
        int    min_v;
        int    max_v;
        longint sum;
        int    over_limit;
        int    hist [0:9];   // index 9 = 9 or more cycles
        function new(string n);
            name = n; count = 0; min_v = 0; max_v = 0; sum = 0; over_limit = 0;
            for (int i = 0; i < 10; i++) hist[i] = 0;
        endfunction
        function void record(int v);
            if (count == 0 || v < min_v) min_v = v;
            if (count == 0 || v > max_v) max_v = v;
            count++;
            sum += longint'(v);
            if (v > LAT_LIMIT) over_limit++;
            hist[(v > 9) ? 9 : ((v < 0) ? 0 : v)]++;
        endfunction
        function real mean();
            return (count == 0) ? 0.0 : real'(sum) / real'(count);
        endfunction
        function bit within_limit();
            return (count > 0) && (max_v <= LAT_LIMIT);
        endfunction
        function void print();
            $display("  %-26s n=%0d min=%0d max=%0d mean=%0.2f over_limit(>%0d)=%0d",
                     name, count, min_v, max_v, mean(), LAT_LIMIT, over_limit);
            $write("    histogram(cycles):");
            for (int i = 0; i < 10; i++) $write(" %0d%s:%0d", i, (i == 9) ? "+" : "", hist[i]);
            $write("\n");
        endfunction
    endclass

    // ------------------------------------------------------------------ coverage
    class cov_tracker_c;
        string names [NBINS];
        int    hits  [NBINS];
        int    goal;
        // supplementary counters (informational, not required bins)
        int sub_abort_cancel_pend;
        int sub_abort_offered;
        int sub_abort_issued;
        int sub_abort_ignored;
        int sub_retry_exhausted;
        int sub_retry_suppressed_by_abort;
        int sub_conc_same_lba_cycles;
        int sub_conc_cross_lba_cycles;
        int sub_bp_stall_cycles;
        int sub_bp_max_stall_len;
        int sub_ooo_read_over_write;
        int max_active;

        function new(int g);
            goal = g;
            names[B_BACKPRESSURE] = "backpressure";
            names[B_CONCURRENT]   = "concurrent_requests";
            names[B_OUT_OF_ORDER] = "out_of_order";
            names[B_RETRY]        = "retry";
            names[B_ABORT]        = "abort";
            names[B_RETRY_ABORT]  = "retry_plus_abort";
            for (int i = 0; i < NBINS; i++) hits[i] = 0;
            sub_abort_cancel_pend = 0; sub_abort_offered = 0; sub_abort_issued = 0;
            sub_abort_ignored = 0; sub_retry_exhausted = 0; sub_retry_suppressed_by_abort = 0;
            sub_conc_same_lba_cycles = 0; sub_conc_cross_lba_cycles = 0;
            sub_bp_stall_cycles = 0; sub_bp_max_stall_len = 0; sub_ooo_read_over_write = 0;
            max_active = 0;
        endfunction

        function void hit(int idx);
            hits[idx]++;
        endfunction

        function real pct(int idx);
            real p;
            if (goal <= 0) return 100.0;
            p = 100.0 * real'(hits[idx]) / real'(goal);
            return (p > 100.0) ? 100.0 : p;
        endfunction

        function bit bin_full(int idx);
            return hits[idx] >= goal;
        endfunction

        function bit all_full();
            for (int i = 0; i < NBINS; i++) if (!bin_full(i)) return 1'b0;
            return 1'b1;
        endfunction

        function int bins_full();
            int n = 0;
            for (int i = 0; i < NBINS; i++) if (bin_full(i)) n++;
            return n;
        endfunction

        function real overall_pct();
            real s = 0.0;
            for (int i = 0; i < NBINS; i++) s += pct(i);
            return s / real'(NBINS);
        endfunction

        function void print();
            $display("  %-22s %8s %8s %9s  %s", "bin", "hits", "goal", "percent", "status");
            for (int i = 0; i < NBINS; i++) begin
                $display("  %-22s %8d %8d %8.1f%%  %s", names[i], hits[i], goal, pct(i),
                         bin_full(i) ? "COVERED" : "MISSING");
            end
            $display("  bins fully covered: %0d/%0d  (mean %0.1f%%)", bins_full(), NBINS, overall_pct());
            $display("  supplementary: abort{cancel_pending=%0d offered=%0d in_flight=%0d ignored_late=%0d}",
                     sub_abort_cancel_pend, sub_abort_offered, sub_abort_issued, sub_abort_ignored);
            $display("  supplementary: retry{exhausted=%0d suppressed_by_abort=%0d} ooo_read_over_write=%0d",
                     sub_retry_exhausted, sub_retry_suppressed_by_abort, sub_ooo_read_over_write);
            $display("  supplementary: concurrency{same_lba_cycles=%0d cross_lba_cycles=%0d max_active=%0d}",
                     sub_conc_same_lba_cycles, sub_conc_cross_lba_cycles, max_active);
            $display("  supplementary: backpressure{stall_cycles=%0d max_stall_len=%0d}",
                     sub_bp_stall_cycles, sub_bp_max_stall_len);
        endfunction
    endclass

    // ------------------------------------------------------------------ reference model
    // Cycle-accurate transaction model driven by observed interface activity. Per-event
    // order within one cycle mirrors the DUT: completion beat, abort, backend response,
    // command handshake, request accept.
    class ref_model_c;
        string  label;
        int     verbose;
        int     cycle;
        int     err_cnt;
        int     seq_ctr;
        int     txn_done;
        int     abort_done;
        int     err_done;
        int     retry_total;
        int     stray_backend_rsp;

        tstate_e st [NTAGS];
        bit      we [NTAGS];
        lba_t    lba [NTAGS];
        data_t   wdata [NTAGS];
        data_t   exp_rd [NTAGS];
        int      retries [NTAGS];
        bit      aborted [NTAGS];
        int      aseq [NTAGS];
        int      arb_wait [NTAGS];
        int      done_cycle [NTAGS];
        int      occ [NTAGS];
        bit      vis [NTAGS];
        bit      done_abort [NTAGS];
        bit      done_err [NTAGS];
        int      req_cycle [NTAGS];
        data_t   mem [NLBAS];

        lat_stats_c  arb_lat;
        lat_stats_c  rsp_lat;
        cov_tracker_c cov;

        // history
        bit    prev_stall;
        tag_t  prev_rsp_tag;
        data_t prev_rsp_rdata;
        bit    prev_rsp_abort;
        bit    prev_rsp_err;
        bit    prev_conc;
        int    stall_len;

        function new(string lbl, cov_tracker_c c, int vb);
            label = lbl; cov = c; verbose = vb;
            cycle = 0; err_cnt = 0; seq_ctr = 0; txn_done = 0; abort_done = 0; err_done = 0;
            retry_total = 0; stray_backend_rsp = 0;
            arb_lat = new("arbitration_latency");
            rsp_lat = new("response_latency");
            prev_stall = 0; prev_rsp_tag = '0; prev_rsp_rdata = '0; prev_rsp_abort = 0;
            prev_rsp_err = 0; prev_conc = 0; stall_len = 0;
            for (int t = 0; t < NTAGS; t++) begin
                st[t] = T_IDLE; we[t] = 0; lba[t] = '0; wdata[t] = '0; exp_rd[t] = '0;
                retries[t] = 0; aborted[t] = 0; aseq[t] = 0; arb_wait[t] = 0;
                done_cycle[t] = 0; occ[t] = 0; vis[t] = 0; done_abort[t] = 0; done_err[t] = 0;
                req_cycle[t] = 0;
            end
            for (int a = 0; a < NLBAS; a++) mem[a] = init_data(lba_t'(a));
        endfunction

        // Initial media content, shared with the backend model
        static function data_t init_data(lba_t a);
            return 32'hC0DE_0000 | data_t'(a);
        endfunction

        function void err(string msg);
            err_cnt++;
            if (err_cnt <= 25)
                $display("[%0t] cyc=%0d [%s] ERROR: %s", $time, cycle, label, msg);
            else if (err_cnt == 26)
                $display("[%0t] cyc=%0d [%s] ERROR: further messages suppressed", $time, cycle, label);
        endfunction

        function void note(string msg);
            if (verbose >= 1) $display("[%0t] cyc=%0d [%s] %s", $time, cycle, label, msg);
        endfunction

        // Eligible = pending and no older active same-LBA operation with a write on either side
        function bit eligible(int t);
            if (st[t] != T_PEND) return 1'b0;
            for (int u = 0; u < NTAGS; u++) begin
                if (u != t && (st[u] == T_PEND || st[u] == T_ISSUED) && lba[u] == lba[t] &&
                    (we[u] || we[t]) && aseq[u] < aseq[t]) return 1'b0;
            end
            return 1'b1;
        endfunction

        function int active_count();
            int n = 0;
            for (int t = 0; t < NTAGS; t++) if (st[t] == T_PEND || st[t] == T_ISSUED) n++;
            return n;
        endfunction

        // Move a tag to DONE
        function void make_done(int t, bit is_abort, bit is_err);
            st[t] = T_DONE;
            done_cycle[t] = cycle;
            occ[t] = 0;
            vis[t] = 0;
            done_abort[t] = is_abort;
            done_err[t] = is_err;
        endfunction

        // Host completion beat
        function int host_beat(tag_t tg, bit we_i, lba_t lba_i, data_t rd, bit er, bit ab,
                               logic [1:0] rt, bit injected);
            int t = int'(tg);
            int ev = 0;
            string pfx = injected ? "extra completion beat" : "completion";
            if (st[t] != T_DONE) begin
                if (ab) err($sformatf("%s for tag %0d with no completion pending (state=%s): stale/phantom/duplicate abort completion",
                                      pfx, t, st[t].name()));
                else    err($sformatf("%s for tag %0d with no completion pending (state=%s): stale/phantom/duplicate data completion",
                                      pfx, t, st[t].name()));
                return EVT_ERROR;
            end
            if (we_i != we[t] || lba_i != lba[t])
                err($sformatf("completion tag=%0d routed with we=%0b lba=0x%02h, expected we=%0b lba=0x%02h (misrouted)",
                              t, we_i, lba_i, we[t], lba[t]));
            if (ab != done_abort[t]) begin
                if (!ab) err($sformatf("tag=%0d data completion delivered after abort (expected abort completion)", t));
                else     err($sformatf("tag=%0d abort completion delivered without an abort request", t));
            end else if (!ab) begin
                if (er != done_err[t])
                    err($sformatf("tag=%0d rsp_err=%0b, expected %0b", t, er, done_err[t]));
                if (int'(rt) != retries[t])
                    err($sformatf("tag=%0d rsp_retries=%0d, expected %0d", t, rt, retries[t]));
                if (!we[t] && !er && rd !== exp_rd[t])
                    err($sformatf("tag=%0d lba=0x%02h read data 0x%08h, expected 0x%08h (stale or misrouted data)",
                                  t, lba[t], rd, exp_rd[t]));
            end
            // out-of-order: an older transaction is still active when this one completes
            if (!ab) begin
                for (int u = 0; u < NTAGS; u++) begin
                    if (u != t && (st[u] == T_PEND || st[u] == T_ISSUED) && aseq[u] < aseq[t]) begin
                        if ((ev & EVT_OOO) != 0) continue;
                        cov.hit(B_OUT_OF_ORDER);
                        if (!we[t] && we[u]) cov.sub_ooo_read_over_write++;
                        ev |= EVT_OOO;
                        note($sformatf("OOO tag=%0d (seq %0d) completes while older tag=%0d (seq %0d) is %s",
                                       t, aseq[t], u, aseq[u], st[u].name()));
                    end
                end
            end
            note($sformatf("COMPLETE tag=%0d %s lba=0x%02h %s%s retries=%0d data=0x%08h",
                           t, we[t] ? "WR" : "RD", lba[t], ab ? "ABORT" : "OK", (!ab && er) ? "+ERR" : "",
                           retries[t], rd));
            st[t] = T_IDLE;
            txn_done++;
            if (ab) abort_done++;
            if (!ab && er) err_done++;
            return ev;
        endfunction

        // Advance by one clock cycle. Returns EVT_* mask.
        function int step(cyc_t c);
            int ev = 0;
            int t;
            bit offered;
            bit stalled_backend = c.cmd_valid && !c.cmd_ready;
            int act;
            bit same_lba;
            cycle++;

            // ---- concurrency and backpressure observation (state during this cycle)
            act = active_count();
            if (act > cov.max_active) cov.max_active = act;
            same_lba = 0;
            for (int a = 0; a < NTAGS; a++) begin
                if (st[a] != T_PEND && st[a] != T_ISSUED) continue;
                for (int b = a + 1; b < NTAGS; b++)
                    if ((st[b] == T_PEND || st[b] == T_ISSUED) && lba[a] == lba[b]) same_lba = 1;
            end
            if (act >= 2) begin
                if (!prev_conc) cov.hit(B_CONCURRENT);
                if (same_lba) begin cov.sub_conc_same_lba_cycles++; ev |= EVT_SAME_LBA; end
                else cov.sub_conc_cross_lba_cycles++;
            end
            prev_conc = (act >= 2);

            if (c.rsp_valid && !c.rsp_ready) begin
                if (!prev_stall) begin cov.hit(B_BACKPRESSURE); ev |= EVT_BACKPRESSURE; stall_len = 0; end
                stall_len++;
                cov.sub_bp_stall_cycles++;
                if (stall_len > cov.sub_bp_max_stall_len) cov.sub_bp_max_stall_len = stall_len;
            end

            // ---- arbitration wait accounting (eligible, not blocked by backend ready)
            for (int a = 0; a < NTAGS; a++)
                if (!stalled_backend && eligible(a)) arb_wait[a]++;

            // ---- command channel checks (pre-edge state)
            if (c.cmd_valid) begin
                t = int'(c.cmd_tag);
                if (st[t] != T_PEND) begin
                    err($sformatf("ch_cmd offered for tag %0d which is not pending (state=%s)", t, st[t].name()));
                end else begin
                    if (!eligible(t))
                        err($sformatf("HAZARD: ch_cmd tag=%0d lba=0x%02h offered while an older conflicting same-LBA transaction is still active (RAW/WAW/WAR)",
                                      t, c.cmd_lba));
                    if (c.cmd_we != we[t] || c.cmd_lba != lba[t] || (we[t] && c.cmd_wdata != wdata[t]))
                        err($sformatf("ch_cmd payload mismatch for tag %0d", t));
                end
            end

            // ---- host completion port: stability while stalled, first visibility latency
            if (prev_stall) begin
                if (!c.rsp_valid || c.rsp_tag != prev_rsp_tag || c.rsp_rdata !== prev_rsp_rdata ||
                    c.rsp_abort != prev_rsp_abort || c.rsp_err != prev_rsp_err)
                    err("rsp payload changed or rsp_valid dropped while rsp_ready was low");
            end
            if (c.rsp_valid && !(prev_stall && c.rsp_tag == prev_rsp_tag)) begin
                t = int'(c.rsp_tag);
                if (st[t] == T_DONE && !vis[t]) begin
                    int l = (cycle - done_cycle[t]) - occ[t];
                    vis[t] = 1;
                    rsp_lat.record(l);
                    if (l > LAT_LIMIT)
                        $display("[%0t] cyc=%0d [%s] LATENCY: response latency %0d > %0d for tag %0d",
                                 $time, cycle, label, l, LAT_LIMIT, t);
                    if (verbose >= 2) note($sformatf("RSP_LAT tag=%0d lat=%0d", t, l));
                end
            end

            // ---- host completion beats
            if (c.rsp_valid && c.rsp_ready)
                ev |= host_beat(c.rsp_tag, c.rsp_we, c.rsp_lba, c.rsp_rdata, c.rsp_err, c.rsp_abort,
                                c.rsp_retries, 1'b0);
            if (c.xb_valid)
                ev |= host_beat(c.xb_tag, c.xb_we, c.xb_lba, c.xb_rdata, c.xb_err, c.xb_abort,
                                c.xb_retries, 1'b1);

            // ---- abort strobe
            if (c.abort_v) begin
                t = int'(c.abort_tag);
                case (st[t])
                    T_PEND: begin
                        offered = c.cmd_valid && (c.cmd_tag == c.abort_tag);
                        cov.hit(B_ABORT);
                        ev |= EVT_ABORT;
                        aborted[t] = 1;
                        if (retries[t] > 0) cov.hit(B_RETRY_ABORT);
                        if (offered) begin
                            cov.sub_abort_offered++;
                            note($sformatf("ABORT tag=%0d while command offered (retries=%0d)", t, retries[t]));
                        end else begin
                            cov.sub_abort_cancel_pend++;
                            note($sformatf("ABORT tag=%0d cancelled before issue (retries=%0d)", t, retries[t]));
                            make_done(t, 1'b1, 1'b0);
                        end
                    end
                    T_ISSUED: begin
                        cov.hit(B_ABORT);
                        ev |= EVT_ABORT;
                        aborted[t] = 1;
                        cov.sub_abort_issued++;
                        if (retries[t] > 0) cov.hit(B_RETRY_ABORT);
                        note($sformatf("ABORT tag=%0d while in flight (retries=%0d)", t, retries[t]));
                    end
                    default: begin
                        cov.sub_abort_ignored++;
                        note($sformatf("ABORT tag=%0d ignored (state=%s)", t, st[t].name()));
                    end
                endcase
            end

            // ---- backend response
            if (c.brsp_valid) begin
                t = int'(c.brsp_tag);
                if (st[t] != T_ISSUED) begin
                    stray_backend_rsp++;
                    note($sformatf("backend response for tag %0d dropped (state=%s)", t, st[t].name()));
                end else begin
                    if (we[t] && !c.brsp_err) mem[lba[t]] = wdata[t];
                    if (aborted[t]) begin
                        if (c.brsp_err && retries[t] < MAX_RETRY) begin
                            cov.hit(B_RETRY_ABORT);
                            cov.sub_retry_suppressed_by_abort++;
                            ev |= EVT_RETRY;
                        end
                        make_done(t, 1'b1, 1'b0);
                        note($sformatf("RESP tag=%0d absorbed by abort", t));
                    end else if (c.brsp_err && retries[t] < MAX_RETRY) begin
                        retries[t]++;
                        retry_total++;
                        cov.hit(B_RETRY);
                        ev |= EVT_RETRY;
                        st[t] = T_PEND;
                        arb_wait[t] = 0;
                        note($sformatf("RETRY tag=%0d attempt=%0d", t, retries[t]));
                    end else begin
                        if (c.brsp_err) cov.sub_retry_exhausted++;
                        make_done(t, 1'b0, c.brsp_err);
                    end
                end
            end

            // ---- command handshake
            if (c.cmd_valid && c.cmd_ready && st[int'(c.cmd_tag)] == T_PEND) begin
                t = int'(c.cmd_tag);
                st[t] = T_ISSUED;
                arb_lat.record(arb_wait[t]);
                if (arb_wait[t] > LAT_LIMIT)
                    $display("[%0t] cyc=%0d [%s] LATENCY: arbitration latency %0d > %0d for tag %0d",
                             $time, cycle, label, arb_wait[t], LAT_LIMIT, t);
                if (!we[t]) exp_rd[t] = mem[lba[t]];
                note($sformatf("ISSUE tag=%0d %s lba=0x%02h arb_wait=%0d", t, we[t] ? "WR" : "RD", lba[t], arb_wait[t]));
            end

            // ---- new request
            if (c.req_hs) begin
                t = int'(c.req_tag);
                if (st[t] != T_IDLE) begin
                    err($sformatf("request accepted for tag %0d that is still active (state=%s)", t, st[t].name()));
                end else begin
                    st[t] = T_PEND;
                    we[t] = c.req_we; lba[t] = c.req_lba; wdata[t] = c.req_wdata;
                    retries[t] = 0; aborted[t] = 0; seq_ctr++; aseq[t] = seq_ctr;
                    arb_wait[t] = 0; req_cycle[t] = cycle; vis[t] = 0;
                    note($sformatf("REQUEST tag=%0d %s lba=0x%02h wdata=0x%08h seq=%0d", t,
                                   c.req_we ? "WR" : "RD", c.req_lba, c.req_wdata, seq_ctr));
                end
            end

            // ---- occupancy bookkeeping for the response latency probe
            for (int a = 0; a < NTAGS; a++)
                if (st[a] == T_DONE && !vis[a] && c.rsp_valid) occ[a]++;

            // ---- stall history
            prev_stall     = c.rsp_valid && !c.rsp_ready;
            prev_rsp_tag   = c.rsp_tag;
            prev_rsp_rdata = c.rsp_rdata;
            prev_rsp_abort = c.rsp_abort;
            prev_rsp_err   = c.rsp_err;
            if (!prev_stall) stall_len = 0;
            return ev;
        endfunction

        function void finalize();
            for (int t = 0; t < NTAGS; t++)
                if (st[t] != T_IDLE)
                    err($sformatf("missing completion: tag %0d still %s at end of run", t, st[t].name()));
        endfunction
    endclass

    // ------------------------------------------------------------------ coarse checker
    // Deferred, window-based checker. Beats are queued and examined every `win` cycles.
    // Matching is by per-tag outstanding count. Read data is accepted when it equals the
    // committed value, the data of a write to the same LBA that is outstanding, or the data
    // of any of the last four aborted writes to that LBA since the last committed write (the
    // checker cannot tell whether an aborted write reached the media).
    typedef struct {
        tag_t  tag;
        bit    we;
        lba_t  lba;
        data_t rdata;
        bit    err;
        bit    abort;
        int    cycle;
    } beat_t;

    typedef struct {
        tag_t  tag;
        bit    we;
        lba_t  lba;
        data_t wdata;
        int    aborts;      // abort strobes seen for this request while outstanding
        int    last_evt;    // cycle of latest backend response / abort strobe for this request
    } creq_t;

    class coarse_chk_c;
        int     win;
        int     verbose;
        int     cycle;
        int     err_cnt;
        int     checked;
        int     abort_ok;
        int     err_beats;
        lat_stats_c obs_lat;      // checker-observed completion latency (window-quantised)

        creq_t  rq [$];           // outstanding requests in arrival order
        data_t  cval    [NLBAS];
        int     abw_n   [NLBAS];          // aborted writes remembered per LBA (ring of 4)
        data_t  abw_d   [NLBAS][4];
        beat_t  q [$];

        function new(int w, int vb);
            win = (w < 1) ? 1 : w; verbose = vb; cycle = 0; err_cnt = 0; checked = 0;
            abort_ok = 0; err_beats = 0;
            obs_lat = new("checker_observed_latency");
            for (int a = 0; a < NLBAS; a++) begin
                cval[a] = ref_model_c::init_data(lba_t'(a)); abw_n[a] = 0;
                for (int k = 0; k < 4; k++) abw_d[a][k] = '0;
            end
        endfunction

        function void err(string msg);
            err_cnt++;
            if (err_cnt <= 25) $display("[%0t] cyc=%0d [COARSE] ERROR: %s", $time, cycle, msg);
            else if (err_cnt == 26) $display("[%0t] cyc=%0d [COARSE] ERROR: further messages suppressed", $time, cycle);
        endfunction

        function void push_beat(tag_t tg, bit we_i, lba_t l, data_t rd, bit er, bit ab);
            beat_t b;
            b.tag = tg; b.we = we_i; b.lba = l; b.rdata = rd; b.err = er; b.abort = ab; b.cycle = cycle;
            q.push_back(b);
        endfunction

        // index of the n-th (0-based) outstanding request for a tag, or -1
        function int find_req(tag_t tg, int n);
            int k = 0;
            for (int i = 0; i < rq.size(); i++) begin
                if (rq[i].tag == tg) begin
                    if (k == n) return i;
                    k++;
                end
            end
            return -1;
        endfunction

        function bit allowed(lba_t l, data_t d);
            if (d === cval[l]) return 1'b1;
            for (int k = 0; k < ((abw_n[l] > 4) ? 4 : abw_n[l]); k++)
                if (d === abw_d[l][k]) return 1'b1;
            for (int i = 0; i < rq.size(); i++)
                if (rq[i].we && rq[i].lba == l && rq[i].wdata == d) return 1'b1;
            return 1'b0;
        endfunction

        function void drain();
            int per_tag [NTAGS];
            for (int t = 0; t < NTAGS; t++) per_tag[t] = 0;
            // pass 1: checks against the state at the start of the window
            foreach (q[i]) begin
                int t = int'(q[i].tag);
                int ri = find_req(q[i].tag, per_tag[t]);
                per_tag[t]++;
                checked++;
                if (ri < 0) begin
                    err($sformatf("completion for tag %0d without a matching outstanding request", t));
                end else begin
                    if (q[i].abort) begin
                        if (rq[ri].aborts == 0) err($sformatf("abort completion for tag %0d without an abort request", t));
                        else abort_ok++;
                    end else begin
                        if (q[i].err) err_beats++;
                        else if (!q[i].we && !allowed(q[i].lba, q[i].rdata))
                            err($sformatf("tag=%0d lba=0x%02h read data 0x%08h not in accepted set (committed 0x%08h)",
                                          t, q[i].lba, q[i].rdata, cval[q[i].lba]));
                        if (rq[ri].we != q[i].we || rq[ri].lba != q[i].lba)
                            err($sformatf("tag=%0d completion we/lba differ from request", t));
                    end
                    obs_lat.record(cycle - ((rq[ri].last_evt > 0) ? rq[ri].last_evt : q[i].cycle));
                end
            end
            // pass 2: fold completed requests into the committed state, then retire them
            foreach (q[i]) begin
                int ri = find_req(q[i].tag, 0);
                if (ri >= 0) begin
                    if (rq[ri].we && !q[i].abort && !q[i].err) begin
                        cval[rq[ri].lba]  = rq[ri].wdata;
                        abw_n[rq[ri].lba] = 0;
                    end else if (rq[ri].we && q[i].abort) begin
                        abw_d[rq[ri].lba][abw_n[rq[ri].lba] % 4] = rq[ri].wdata;
                        abw_n[rq[ri].lba]++;
                    end
                    rq.delete(ri);
                end
            end
            q.delete();
        endfunction

        function void step(cyc_t c);
            cycle++;
            if (c.req_hs) begin
                creq_t r;
                r.tag = c.req_tag; r.we = c.req_we; r.lba = c.req_lba; r.wdata = c.req_wdata;
                r.aborts = 0; r.last_evt = 0;
                rq.push_back(r);
            end
            if (c.abort_v) begin
                int i = find_req(c.abort_tag, 0);
                if (i >= 0) begin rq[i].aborts++; rq[i].last_evt = cycle; end
            end
            if (c.brsp_valid) begin
                int i = find_req(c.brsp_tag, 0);
                if (i >= 0) rq[i].last_evt = cycle;
            end
            if (c.rsp_valid && c.rsp_ready)
                push_beat(c.rsp_tag, c.rsp_we, c.rsp_lba, c.rsp_rdata, c.rsp_err, c.rsp_abort);
            if (c.xb_valid)
                push_beat(c.xb_tag, c.xb_we, c.xb_lba, c.xb_rdata, c.xb_err, c.xb_abort);
            if ((cycle % win) == 0) drain();
        endfunction

        function void finalize();
            drain();
            foreach (rq[i])
                err($sformatf("missing completion: tag %0d outstanding at end of run", rq[i].tag));
        endfunction
    endclass

endpackage
