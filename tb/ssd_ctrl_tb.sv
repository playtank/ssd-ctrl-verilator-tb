`timescale 1ns/1ps
// Testbench for ssd_ctrl.
//
// Plusargs (all optional):
//   +MODE=strict|coarse     verification/tracking approach          (default strict)
//   +SEED=<n>               constrained-random seed                 (default 1)
//   +INJECT=none|stale_read|misroute|phantom_abort|dup_completion   (default none)
//   +WAVE=none|window|full  waveform capture                        (default none)
//   +VCD=<path>             VCD output path
//   +WINDOWS=<path>         file receiving "<start_ps> <end_ps>" window boundaries
//   +WAVE_PRE=<n> +WAVE_POST=<n>   window margins in cycles          (default 4 / 6)
//   +SUMMARY=<path>         key=value summary file
//   +COVRPT=<path>          CSV coverage report
//   +COV_GOAL=<n>           hits required per bin for 100%          (default 4)
//   +COV_REQUIRED=0|1       fail the run when a bin is below 100%   (default 1)
//   +MIN_RAND=<n> +MAX_RAND=<n>    random item bounds               (default 400 / 6000)
//   +COARSE_WIN=<n>         deferred-check window, coarse mode      (default 4)
//   +SMOOTH_N=<n>           cadence smoothing factor, coarse mode   (default 2)
//   +VERBOSE=0|1|2          per-event log detail                    (default 1)
//   +MAXCYC=<n>             watchdog                                (default 400000)
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off BLKSEQ */
/* verilator lint_off INITIALDLY */
/* verilator lint_off BLKANDNBLK */
/* verilator lint_off MULTIDRIVEN */
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
module ssd_ctrl_tb;
    import ssd_ctrl_pkg::*;

    // ------------------------------------------------------------------ clock / DUT
    logic clk;
    logic rst_n;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    logic [3:0]        cfg_smooth_n;
    logic              req_valid;
    logic              req_ready;
    logic              req_we;
    logic [TAG_W-1:0]  req_tag;
    logic [LBA_W-1:0]  req_lba;
    logic [DATA_W-1:0] req_wdata;
    logic              abort_valid;
    logic [TAG_W-1:0]  abort_tag;
    logic              ch_cmd_valid;
    logic              ch_cmd_ready;
    logic              ch_cmd_we;
    logic [TAG_W-1:0]  ch_cmd_tag;
    logic [LBA_W-1:0]  ch_cmd_lba;
    logic [DATA_W-1:0] ch_cmd_wdata;
    logic              ch_rsp_valid;
    logic [TAG_W-1:0]  ch_rsp_tag;
    logic [DATA_W-1:0] ch_rsp_rdata;
    logic              ch_rsp_err;
    logic              rsp_valid;
    logic              rsp_ready;
    logic              rsp_we;
    logic [TAG_W-1:0]  rsp_tag;
    logic [LBA_W-1:0]  rsp_lba;
    logic [DATA_W-1:0] rsp_rdata;
    logic              rsp_err;
    logic              rsp_abort;
    logic [1:0]        rsp_retries;

    ssd_ctrl #(
        .TAG_W        (TAG_W),
        .LBA_W        (LBA_W),
        .DATA_W       (DATA_W),
        .MAX_INFLIGHT (MAX_INFLIGHT),
        .MAX_RETRY    (MAX_RETRY)
    ) dut (.*);

    // ------------------------------------------------------------------ configuration
    int    mode;
    int    seed;
    int    inject;
    int    wave;
    int    verbose;
    int    cov_goal;
    int    cov_required;
    int    min_rand;
    int    max_rand;
    int    coarse_win;
    int    smooth_n;
    int    wave_pre;
    int    wave_post;
    int    maxcyc;
    string mode_s, inject_s, wave_s;
    string vcd_path, win_path, sum_path, cov_path;

    // ------------------------------------------------------------------ verification objects
    ref_model_c    refm;
    cov_tracker_c  cov;
    coarse_chk_c   coarse;
    rng_c          bk_rng;
    rng_c          bp_rng;
    rng_c          stim_rng;

    // ------------------------------------------------------------------ stimulus knobs (driver -> core)
    int    bp_mode;          // 0 always ready, 1 random low with bp_pct, 2 forced low
    int    bp_pct;
    int    bk_stall_mode;    // 0 none, 1 random with bk_stall_pct, 2 forced
    int    bk_stall_pct;
    int    tg_lat   [NTAGS];
    int    tg_nerr  [NTAGS];
    int    ab_kind  [NTAGS]; // 0 none, 1 after N cycles, 2 N cycles after first backend error, 3 with first backend response
    int    ab_arg   [NTAGS];
    int    dir_kind [NTAGS]; // directed oracle: 0 none, 1 read data, 2 abort, 3 final error, 4 write ok
    data_t dir_data [NTAGS];
    int    drv_issued [NTAGS];
    int    done_cnt   [NTAGS];   // written by core
    int    pend_kind;
    data_t pend_data;
    int    dbg_phase;
    bit    core_en;
    bit    finished;

    // ------------------------------------------------------------------ backend model
    localparam int NBK = 4;
    data_t media      [NLBAS];
    data_t prev_media [NLBAS];
    int    wr_cycle   [NLBAS];
    bit    wr_seen    [NLBAS];

    logic [NBK-1:0] bk_v;
    tag_t  bk_tag   [NBK];
    bit    bk_we    [NBK];
    lba_t  bk_lba   [NBK];
    data_t bk_wdata [NBK];
    int    bk_cnt   [NBK];
    bit    bk_err   [NBK];
    bit    bk_swap  [NBK];
    tag_t  bk_swap_tag [NBK];
    logic  bk_stall_now;
    int    nerr_left [NTAGS];
    int    err_seen  [NTAGS];
    bit    ab_armed  [NTAGS];
    int    ab_cnt    [NTAGS];

    assign ch_cmd_ready = (bk_v != {NBK{1'b1}}) && !bk_stall_now;

    // ------------------------------------------------------------------ statistics
    int    cyc_total;
    int    inj_count;
    int    inj_elig_stale;
    int    inj_elig_mis;
    int    inj_beats;
    int    inj_abort_beats;
    int    oracle_err;
    int    req_total;
    int    wr_total;
    int    rd_total;
    int    timeout_flag;
    bit    xb_pend;
    cyc_t  xb_hold;

    // window bookkeeping
    bit    w_open;
    int    w_start;
    int    w_end;
    int    w_count;
    int    w_cycles;
    int    win_fd;

    // visible helpers for waveform inspection
    logic [5:0] dbg_ev;
    int         dbg_active;

    // ------------------------------------------------------------------ core cycle process
    cyc_t c;
    int   ev;
    bit   emitted;
    bit   fired;
    int   free_slot;
    int   lat_sel;
    int   emit_slot;
    logic [NBK-1:0] bv_n;
    int    t_r, t_c, es;
    bit    ok_b, go_b;
    tag_t  out_tag;
    data_t out_rd;

    task automatic window_event(int now_ns);
        if (wave != 1) return;
        if (w_open && (now_ns - wave_pre * 10) <= w_end) begin
            w_end = now_ns + wave_post * 10;
        end else begin
            if (w_open) window_flush();
            w_open  = 1'b1;
            w_start = (now_ns - wave_pre * 10 < 0) ? 0 : (now_ns - wave_pre * 10);
            w_end   = now_ns + wave_post * 10;
        end
    endtask

    task automatic window_flush();
        if (w_open) begin
            $fdisplay(win_fd, "%0d %0d", w_start * 1000, w_end * 1000);
            w_count++;
            w_cycles += (w_end - w_start) / 10;
            w_open = 1'b0;
        end
    endtask

    always @(posedge clk) begin
        if (core_en && !finished) begin
            cyc_total++;
            // ---------------- sample (pre-edge values)
            c.req_hs     = req_valid && req_ready;
            c.req_we     = req_we;
            c.req_tag    = req_tag;
            c.req_lba    = req_lba;
            c.req_wdata  = req_wdata;
            c.abort_v    = abort_valid;
            c.abort_tag  = abort_tag;
            c.cmd_valid  = ch_cmd_valid;
            c.cmd_ready  = ch_cmd_ready;
            c.cmd_we     = ch_cmd_we;
            c.cmd_tag    = ch_cmd_tag;
            c.cmd_lba    = ch_cmd_lba;
            c.cmd_wdata  = ch_cmd_wdata;
            c.brsp_valid = ch_rsp_valid;
            c.brsp_tag   = ch_rsp_tag;
            c.brsp_rdata = ch_rsp_rdata;
            c.brsp_err   = ch_rsp_err;
            c.rsp_valid  = rsp_valid;
            c.rsp_ready  = rsp_ready;
            c.rsp_we     = rsp_we;
            c.rsp_tag    = rsp_tag;
            c.rsp_lba    = rsp_lba;
            c.rsp_rdata  = rsp_rdata;
            c.rsp_err    = rsp_err;
            c.rsp_abort  = rsp_abort;
            c.rsp_retries = rsp_retries;
            c.xb_valid   = 1'b0;
            c.xb_we = 1'b0; c.xb_tag = '0; c.xb_lba = '0; c.xb_rdata = '0;
            c.xb_err = 1'b0; c.xb_abort = 1'b0; c.xb_retries = 2'd0;

            // ---------------- host-side fault shim (adds a completion beat the DUT did not produce)
            if (xb_pend) begin
                c.xb_valid = 1'b1;           c.xb_we    = xb_hold.xb_we;    c.xb_tag     = xb_hold.xb_tag;
                c.xb_lba   = xb_hold.xb_lba; c.xb_rdata = xb_hold.xb_rdata; c.xb_err     = xb_hold.xb_err;
                c.xb_abort = xb_hold.xb_abort; c.xb_retries = xb_hold.xb_retries;
                xb_pend = 1'b0;
            end
            if (c.rsp_valid && c.rsp_ready) begin
                inj_beats++;
                if (inject == INJ_DUP_COMPLETION && (inj_beats % 3) == 1) begin
                    xb_hold = c;
                    xb_hold.xb_valid = 1'b1; xb_hold.xb_we = c.rsp_we; xb_hold.xb_tag = c.rsp_tag;
                    xb_hold.xb_lba = c.rsp_lba; xb_hold.xb_rdata = c.rsp_rdata; xb_hold.xb_err = c.rsp_err;
                    xb_hold.xb_abort = c.rsp_abort; xb_hold.xb_retries = c.rsp_retries;
                    xb_pend = 1'b1;
                    inj_count++;
                    $display("[%0t] cyc=%0d [INJECT] duplicate completion beat for tag %0d scheduled", $time, cyc_total, c.rsp_tag);
                end else if (inject == INJ_PHANTOM_ABORT && c.rsp_abort) begin
                    inj_abort_beats++;
                    if ((inj_abort_beats % 2) == 1) begin
                        xb_hold = c;
                        xb_hold.xb_valid = 1'b1; xb_hold.xb_we = c.rsp_we; xb_hold.xb_tag = c.rsp_tag;
                        xb_hold.xb_lba = c.rsp_lba; xb_hold.xb_rdata = 32'hDEAD_BEEF; xb_hold.xb_err = 1'b0;
                        xb_hold.xb_abort = 1'b0; xb_hold.xb_retries = 2'd0;
                        xb_pend = 1'b1;
                        inj_count++;
                        $display("[%0t] cyc=%0d [INJECT] phantom data completion after abort for tag %0d scheduled", $time, cyc_total, c.rsp_tag);
                    end
                end
            end

            // ---------------- checkers / probes
            ev = refm.step(c);
            if (mode == MODE_COARSE_SMOOTH) coarse.step(c);
            dbg_ev     = 6'(ev);
            dbg_active = refm.active_count();

            // ---------------- bookkeeping driven by the same sampled values
            if (c.req_hs) begin
                nerr_left[int'(c.req_tag)] = tg_nerr[int'(c.req_tag)];
                err_seen[int'(c.req_tag)]  = 0;
                ab_armed[int'(c.req_tag)]  = (ab_kind[int'(c.req_tag)] != 0);
                ab_cnt[int'(c.req_tag)]    = ab_arg[int'(c.req_tag)];
                req_total++;
                if (c.req_we) wr_total++; else rd_total++;
            end
            if (c.rsp_valid && c.rsp_ready) begin
                t_r = int'(c.rsp_tag);
                done_cnt[t_r]++;
                if (dir_kind[t_r] != 0) begin
                    ok_b = 1'b1;
                    case (dir_kind[t_r])
                        1: ok_b = !c.rsp_abort && !c.rsp_err && c.rsp_rdata === dir_data[t_r];
                        2: ok_b = c.rsp_abort;
                        3: ok_b = c.rsp_err && !c.rsp_abort;
                        4: ok_b = !c.rsp_abort && !c.rsp_err;
                        default: ok_b = 1'b1;
                    endcase
                    if (!ok_b) begin
                        oracle_err++;
                        $display("[%0t] cyc=%0d [ORACLE] directed expectation failed: tag=%0d kind=%0d got abort=%0b err=%0b data=0x%08h expected data=0x%08h",
                                 $time, cyc_total, t_r, dir_kind[t_r], c.rsp_abort, c.rsp_err, c.rsp_rdata, dir_data[t_r]);
                    end
                end
            end

            // ---------------- window triggers
            if (ev & (EVT_BACKPRESSURE | EVT_RETRY | EVT_ABORT | EVT_OOO | EVT_ERROR)) window_event($time);

            // ---------------- backend: accept command
            bv_n = bk_v;
            free_slot = -1;
            for (int i = NBK - 1; i >= 0; i--) if (!bk_v[i]) free_slot = i;

            // ---------------- abort driver (before response emission so kind 2 lands after the response)
            fired = 1'b0;
            for (int t = 0; t < NTAGS; t++) begin
                if (ab_armed[t] && ab_kind[t] != 3 && !fired) begin
                    go_b = 1'b0;
                    if (ab_kind[t] == 1) begin
                        if (ab_cnt[t] <= 0) go_b = 1'b1; else ab_cnt[t]--;
                    end else if (ab_kind[t] == 2 && err_seen[t] > 0) begin
                        if (ab_cnt[t] <= 0) go_b = 1'b1; else ab_cnt[t]--;
                    end
                    if (go_b) begin
                        abort_valid <= 1'b1;
                        abort_tag   <= tag_t'(t);
                        ab_armed[t] = 1'b0;
                        fired = 1'b1;
                    end
                end
            end

            // ---------------- backend: count down and emit one response
            emitted = 1'b0;
            emit_slot = -1;
            for (int i = 0; i < NBK; i++) begin
                if (bk_v[i]) begin
                    if (bk_cnt[i] > 1) bk_cnt[i]--;
                    else if (!emitted) begin
                        emitted = 1'b1;
                        emit_slot = i;
                    end
                end
            end
            ch_rsp_valid <= 1'b0;
            if (emitted) begin
                es = emit_slot;
                out_tag = bk_swap[es] ? bk_swap_tag[es] : bk_tag[es];
                out_rd  = '0;
                ch_rsp_valid <= 1'b1;
                ch_rsp_err   <= bk_err[es];
                if (bk_we[es]) begin
                    if (!bk_err[es]) begin
                        prev_media[bk_lba[es]] = media[bk_lba[es]];
                        media[bk_lba[es]]      = bk_wdata[es];
                        wr_cycle[bk_lba[es]]   = cyc_total;
                        wr_seen[bk_lba[es]]    = 1'b1;
                    end
                end else begin
                    out_rd = media[bk_lba[es]];
                    // fault: stale read data shortly after a write to the same LBA (RAW-style)
                    if (inject == INJ_STALE_READ && !bk_err[es] && wr_seen[bk_lba[es]] &&
                        prev_media[bk_lba[es]] != media[bk_lba[es]] && (cyc_total - wr_cycle[bk_lba[es]]) <= 40) begin
                        inj_elig_stale++;
                        if ((inj_elig_stale % 3) == 1) begin
                            out_rd = prev_media[bk_lba[es]];
                            inj_count++;
                            $display("[%0t] cyc=%0d [INJECT] stale read data tag=%0d lba=0x%02h returned 0x%08h (current 0x%08h)",
                                     $time, cyc_total, bk_tag[es], bk_lba[es], out_rd, media[bk_lba[es]]);
                        end
                    end
                    // fault: swap response tags of two in-flight reads
                    if (inject == INJ_MISROUTE && !bk_err[es] && !bk_swap[es]) begin
                        for (int j = 0; j < NBK; j++) begin
                            if (j != es && bk_v[j] && !bk_we[j] && !bk_err[j] && !bk_swap[j] && !bk_swap[es] &&
                                bk_lba[j] != bk_lba[es] && media[bk_lba[j]] != media[bk_lba[es]]) begin
                                inj_elig_mis++;
                                if ((inj_elig_mis % 2) == 1) begin
                                    bk_swap[es] = 1'b1; bk_swap[j] = 1'b1;
                                    bk_swap_tag[es] = bk_tag[j]; bk_swap_tag[j] = bk_tag[es];
                                    out_tag = bk_swap_tag[es];
                                    inj_count++;
                                    $display("[%0t] cyc=%0d [INJECT] response tags swapped between tag %0d and tag %0d",
                                             $time, cyc_total, bk_tag[es], bk_tag[j]);
                                end
                            end
                        end
                    end
                end
                ch_rsp_tag   <= out_tag;
                ch_rsp_rdata <= out_rd;
                if (bk_err[es]) err_seen[int'(bk_tag[es])]++;
                bv_n[es] = 1'b0;
                bk_swap[es] = 1'b0;
                // abort coincident with the backend response
                if (!fired && ab_armed[int'(bk_tag[es])] && ab_kind[int'(bk_tag[es])] == 3) begin
                    abort_valid <= 1'b1;
                    abort_tag   <= bk_tag[es];
                    ab_armed[int'(bk_tag[es])] = 1'b0;
                    fired = 1'b1;
                end
            end
            if (!fired) abort_valid <= 1'b0;

            // accept new command after countdown (so it does not count down in its accept cycle)
            if (c.cmd_valid && c.cmd_ready && free_slot >= 0) begin
                t_c = int'(c.cmd_tag);
                lat_sel = (tg_lat[t_c] > 0) ? tg_lat[t_c] : (c.cmd_we ? 4 : 1);
                bk_tag[free_slot]   = c.cmd_tag;
                bk_we[free_slot]    = c.cmd_we;
                bk_lba[free_slot]   = c.cmd_lba;
                bk_wdata[free_slot] = c.cmd_wdata;
                bk_cnt[free_slot]   = lat_sel;
                bk_err[free_slot]   = (nerr_left[t_c] > 0);
                bk_swap[free_slot]  = 1'b0;
                if (nerr_left[t_c] > 0) nerr_left[t_c]--;
                bv_n[free_slot]     = 1'b1;
            end
            bk_v <= bv_n;

            // ---------------- host back-pressure and backend stall patterns
            case (bp_mode)
                0:       rsp_ready <= 1'b1;
                1:       rsp_ready <= !bp_rng.chance(bp_pct);
                default: rsp_ready <= 1'b0;
            endcase
            case (bk_stall_mode)
                0:       bk_stall_now <= 1'b0;
                1:       bk_stall_now <= bk_rng.chance(bk_stall_pct);
                default: bk_stall_now <= 1'b1;
            endcase
        end
    end

    // ------------------------------------------------------------------ driver tasks
    // req_valid is deliberately not cleared at the end of txn(): a back-to-back txn() must be
    // able to replace the payload on the same edge. Every other wait point clears it first.
    task automatic idle(int n);
        if (n > 0) begin
            req_valid <= 1'b0;
            repeat (n) @(posedge clk);
        end
    endtask

    task automatic drain();
        bit busy;
        do begin
            busy = 1'b0;
            for (int t = 0; t < NTAGS; t++) if (drv_issued[t] != done_cnt[t]) busy = 1'b1;
            if (busy) begin
                req_valid <= 1'b0;
                @(posedge clk);
            end
        end while (busy);
    endtask

    task automatic set_bp(int m, int p);
        bp_mode = m; bp_pct = p;
    endtask

    task automatic set_bk_stall(int m, int p);
        bk_stall_mode = m; bk_stall_pct = p;
    endtask

    task automatic expect_kind(int k, data_t d);
        pend_kind = k; pend_data = d;
    endtask

    task automatic txn(bit we_i, int tag_i, int lba_i, data_t wd, int lat, int nerr, int abk, int aba);
        if (drv_issued[tag_i] != done_cnt[tag_i]) begin
            req_valid <= 1'b0;
            while (drv_issued[tag_i] != done_cnt[tag_i]) @(posedge clk);
        end
        tg_lat[tag_i]   = lat;
        tg_nerr[tag_i]  = nerr;
        ab_kind[tag_i]  = abk;
        ab_arg[tag_i]   = aba;
        dir_kind[tag_i] = pend_kind;
        dir_data[tag_i] = pend_data;
        pend_kind = 0;
        drv_issued[tag_i]++;
        req_valid <= 1'b1;
        req_we    <= we_i;
        req_tag   <= tag_t'(tag_i);
        req_lba   <= lba_t'(lba_i);
        req_wdata <= wd;
        do @(posedge clk); while (!req_ready);
    endtask

    task automatic wr(int tag_i, int lba_i, data_t wd, int lat);
        txn(1'b1, tag_i, lba_i, wd, lat, 0, 0, 0);
    endtask

    task automatic rd(int tag_i, int lba_i, int lat);
        txn(1'b0, tag_i, lba_i, 32'h0, lat, 0, 0, 0);
    endtask

    // ------------------------------------------------------------------ directed sequences
    task automatic directed();
        data_t d1, d2;
        // ---- D1 baseline write then read
        dbg_phase = 1;
        $display("[%0t] SEQ D1 baseline write/read", $time);
        expect_kind(4, 0);  wr(0, 8'h10, 32'hA000_0001, 3);
        drain();
        expect_kind(1, 32'hA000_0001);  rd(1, 8'h10, 1);
        drain();

        // ---- D2 backpressure on rsp_ready
        dbg_phase = 2;
        $display("[%0t] SEQ D2 backpressure", $time);
        set_bp(2, 0);
        wr(0, 8'h20, 32'hB000_0020, 2);
        rd(1, 8'h21, 1);
        wr(2, 8'h22, 32'hB000_0022, 1);
        rd(3, 8'h23, 1);
        idle(14);
        set_bp(0, 0);
        drain();
        set_bp(1, 60);
        for (int k = 0; k < 6; k++) txn(k[0], k + 4, 8'h24 + k, 32'hB100_0000 + k, 1 + (k % 3), 0, 0, 0);
        drain();
        set_bp(0, 0);

        // ---- D3 out-of-order: fast reads complete while a slow write is in flight
        dbg_phase = 3;
        $display("[%0t] SEQ D3 out-of-order completion", $time);
        wr(0, 8'h30, 32'hC000_0030, 7);
        expect_kind(1, ref_model_c::init_data(8'h31));  rd(1, 8'h31, 1);
        expect_kind(1, ref_model_c::init_data(8'h32));  rd(2, 8'h32, 1);
        drain();

        // ---- D4 same-LBA concurrent requests (RAW / WAW ordering) and cross-LBA mix
        dbg_phase = 4;
        $display("[%0t] SEQ D4 same-LBA and cross-LBA concurrency", $time);
        d1 = 32'hD000_0001; d2 = 32'hD000_0002;
        wr(3, 8'h40, d1, 5);
        expect_kind(1, d1);  rd(4, 8'h40, 1);
        wr(5, 8'h40, d2, 2);
        expect_kind(1, d2);  rd(6, 8'h40, 1);
        expect_kind(1, ref_model_c::init_data(8'h41));  rd(7, 8'h41, 1);
        drain();

        // ---- D5 retry: recovered, and exhausted
        dbg_phase = 5;
        $display("[%0t] SEQ D5 retry", $time);
        expect_kind(1, ref_model_c::init_data(8'h50));  txn(1'b0, 8, 8'h50, 32'h0, 2, 1, 0, 0);
        expect_kind(4, 0);                               txn(1'b1, 9, 8'h51, 32'hE000_0051, 2, 2, 0, 0);
        expect_kind(3, 0);                               txn(1'b1, 10, 8'h52, 32'hE000_0052, 2, 3, 0, 0);
        drain();
        expect_kind(1, 32'hE000_0051);  rd(11, 8'h51, 1);
        expect_kind(1, ref_model_c::init_data(8'h52));  rd(12, 8'h52, 1);
        drain();

        // ---- D6 abort of a pending request held back by a same-LBA write
        dbg_phase = 6;
        $display("[%0t] SEQ D6 abort pending (hazard hold)", $time);
        wr(0, 8'h60, 32'hF000_0060, 8);
        expect_kind(2, 0);  txn(1'b0, 1, 8'h60, 32'h0, 1, 0, 1, 1);
        drain();
        expect_kind(1, 32'hF000_0060);  rd(2, 8'h60, 1);
        drain();

        // ---- D7 abort of in-flight write and read
        dbg_phase = 7;
        $display("[%0t] SEQ D7 abort in flight", $time);
        expect_kind(2, 0);  txn(1'b1, 3, 8'h61, 32'hF000_0061, 9, 0, 1, 3);
        expect_kind(2, 0);  txn(1'b0, 5, 8'h62, 32'h0, 9, 0, 1, 3);
        drain();
        expect_kind(1, 32'hF000_0061);  rd(4, 8'h61, 1);
        drain();

        // ---- D8 abort while the command is offered but the backend is not ready
        dbg_phase = 8;
        $display("[%0t] SEQ D8 abort during backend stall", $time);
        set_bk_stall(2, 0);
        expect_kind(2, 0);  txn(1'b0, 6, 8'h63, 32'h0, 2, 0, 1, 3);
        idle(8);
        set_bk_stall(0, 0);
        drain();

        // ---- D9 late abort on a completed tag is ignored
        dbg_phase = 9;
        $display("[%0t] SEQ D9 late abort ignored", $time);
        expect_kind(1, ref_model_c::init_data(8'h64));  txn(1'b0, 7, 8'h64, 32'h0, 1, 0, 1, 25);
        drain();
        idle(30);

        // ---- D10 retry + abort
        dbg_phase = 10;
        $display("[%0t] SEQ D10 retry plus abort", $time);
        expect_kind(2, 0);  txn(1'b1, 8, 8'h70, 32'h1000_0070, 2, 2, 2, 0);
        drain();
        txn(1'b0, 9, 8'h71, 32'h0, 3, 1, 2, 2);
        drain();
        txn(1'b1, 10, 8'h72, 32'h1000_0072, 2, 2, 2, 3);
        drain();

        // ---- D11 abort coincident with the backend response (with and without error)
        dbg_phase = 11;
        $display("[%0t] SEQ D11 abort/response race", $time);
        expect_kind(2, 0);  txn(1'b0, 11, 8'h73, 32'h0, 2, 0, 3, 0);
        expect_kind(2, 0);  txn(1'b1, 12, 8'h74, 32'h1000_0074, 2, 0, 3, 0);
        expect_kind(2, 0);  txn(1'b1, 13, 8'h75, 32'h1000_0075, 2, 1, 3, 0);
        drain();

        // ---- D12 burst of cross-LBA traffic with mixed latencies
        dbg_phase = 12;
        $display("[%0t] SEQ D12 cross-LBA burst", $time);
        for (int k = 0; k < 8; k++) txn(k[0], k, 8'h80 + k, 32'h2000_0000 + k, 1 + ((k * 3) % 6), 0, 0, 0);
        drain();
        for (int k = 0; k < 8; k++) txn(1'b0, k, 8'h80 + k, 32'h0, 1 + (k % 2), 0, 0, 0);
        drain();

        // ---- D13 four-way command contention with retry and host back-pressure
        dbg_phase = 13;
        $display("[%0t] SEQ D13 contention + retry + backpressure", $time);
        set_bk_stall(2, 0);                                     // backend held: requests pile up pending
        set_bp(2, 0);                                           // host holds rsp_ready low
        expect_kind(4, 0);  txn(1'b1, 0, 8'h90, 32'h9000_0090, 6, 1, 0, 0);   // slow write, one retry
        expect_kind(1, ref_model_c::init_data(8'h91));  rd(1, 8'h91, 1);
        expect_kind(1, ref_model_c::init_data(8'h92));  rd(2, 8'h92, 1);
        expect_kind(1, ref_model_c::init_data(8'h93));  rd(3, 8'h93, 1);
        idle(4);  set_bk_stall(0, 0);                           // release: 4 eligible tags contend
        idle(8);  set_bp(0, 0);  drain();
        $display("[%0t] STATUS D13 arb_max=%0d rsp_max=%0d (limit %0d) bins_full=%0d/%0d",
                 $time, refm.arb_lat.max_v, refm.rsp_lat.max_v, LAT_LIMIT, cov.bins_full(), NBINS);
            // ---- Out-of-order completion check alongside D13 contention/retry/backpressure
        dbg_phase = 14;
        $display("[%0t] SEQ D14 out-of-order completions", $time);
        expect_kind(1, ref_model_c::init_data(8'hA2));  rd(2, 8'hA2, 1);
        expect_kind(1, ref_model_c::init_data(8'hA1));  rd(1, 8'hA1, 1);
        drain();
    endtask

    // ------------------------------------------------------------------ constrained-random
    task automatic gen_item(int idx);
        bit we_i;
        int lba_i, lat, nerr, abk, aba, tag_i, gap, r;
        data_t wd;
        tag_i = idx % NTAGS;
        we_i  = stim_rng.chance(50);
        lba_i = stim_rng.chance(70) ? int'(stim_rng.range(8'hA0, 8'hA5)) : int'(stim_rng.range(0, 255));
        wd    = stim_rng.next() | 32'h1;
        lat   = int'(stim_rng.range(1, 7));
        r     = int'(stim_rng.range(0, 99));
        nerr  = (r < 70) ? 0 : (r < 85) ? 1 : (r < 93) ? 2 : 3;
        r     = int'(stim_rng.range(0, 99));
        abk   = 0; aba = 0;
        if (r >= 70 && r < 85) begin abk = 1; aba = int'(stim_rng.range(0, 8)); end
        else if (r >= 85 && r < 93) begin abk = 2; aba = int'(stim_rng.range(0, 3)); end
        else if (r >= 93) begin abk = 3; aba = 0; end
        gap = stim_rng.chance(40) ? int'(stim_rng.range(1, 3)) : 0;
        if (gap > 0) idle(gap);
        txn(we_i, tag_i, lba_i, wd, lat, nerr, abk, aba);
    endtask

    task automatic randomized();
        int n = 0;
        int chunk;
        dbg_phase = 20;
        $display("[%0t] SEQ RANDOM start (min=%0d max=%0d items, seed=%0d)", $time, min_rand, max_rand, seed);
        while (n < max_rand && (n < min_rand || !cov.all_full())) begin
            chunk = int'(stim_rng.range(0, 3));
            set_bp(chunk == 0 ? 0 : 1, chunk * 25);
            chunk = int'(stim_rng.range(0, 2));
            set_bk_stall(chunk == 0 ? 0 : 1, chunk * 20);
            for (int k = 0; k < 50; k++) begin
                gen_item(n);
                n++;
            end
        end
        set_bp(0, 0);
        set_bk_stall(0, 0);
        drain();
        $display("[%0t] SEQ RANDOM done after %0d items", $time, n);
    endtask

    // ------------------------------------------------------------------ run control / reporting
    function automatic string pf(bit ok);
        return ok ? "PASS" : "FAIL";
    endfunction

    task automatic finish_run(string reason);
        int    mode_err, missed;
        bit    lat_ok, cov_ok, detected, false_pass, false_fail, pass;
        string result;
        int    sfd, cfd;
        if (finished) return;
        finished = 1'b1;
        refm.finalize();
        if (mode == MODE_COARSE_SMOOTH) coarse.finalize();
        window_flush();
        if (win_fd != 0) $fclose(win_fd);

        mode_err = (mode == MODE_STRICT_TAG_CID) ? refm.err_cnt : coarse.err_cnt;
        lat_ok   = refm.arb_lat.within_limit() && refm.rsp_lat.within_limit();
        cov_ok   = (cov_required == 0) || cov.all_full();
        detected = (mode_err > 0);
        missed   = (refm.err_cnt > mode_err) ? (refm.err_cnt - mode_err) : 0;
        false_pass = ((inj_count > 0) && !detected) || ((refm.err_cnt > 0) && (mode_err == 0)) ||
                     ((oracle_err > 0) && (mode_err == 0));
        false_fail = (inj_count == 0) && (mode_err > 0) && (refm.err_cnt == 0) && (oracle_err == 0);
        if (inject == INJ_NONE) begin
            pass   = (mode_err == 0) && (oracle_err == 0) && lat_ok && cov_ok && (timeout_flag == 0);
            result = pass ? "PASS" : "FAIL";
        end else if (inj_count == 0) begin
            result = "NO_FAULT_INJECTED";
        end else begin
            result = detected ? "FAULT_DETECTED" : "FAULT_ESCAPED";
        end

        $display("");
        $display("=============================================================================");
        $display(" SSD_CTRL VERIFICATION SUMMARY");
        $display("=============================================================================");
        $display(" mode              : %s", mode_s);
        $display(" seed / inject     : %0d / %s", seed, inject_s);
        $display(" end reason        : %s", reason);
        $display(" cycles            : %0d   requests=%0d (wr=%0d rd=%0d)   completions=%0d (abort=%0d err=%0d)",
                 cyc_total, req_total, wr_total, rd_total, refm.txn_done, refm.abort_done, refm.err_done);
        $display(" retries observed  : %0d    stray backend responses dropped: %0d", refm.retry_total, refm.stray_backend_rsp);
        $display("-----------------------------------------------------------------------------");
        $display(" LATENCY (cycle-accurate probe, limit <= %0d cycles)", LAT_LIMIT);
        refm.arb_lat.print();
        refm.rsp_lat.print();
        if (mode == MODE_COARSE_SMOOTH) coarse.obs_lat.print();
        $display("  latency acceptance: %s", pf(lat_ok));
        $display("-----------------------------------------------------------------------------");
        $display(" CORNER-CASE COVERAGE (goal = %0d hits per bin, required=%0d)", cov_goal, cov_required);
        cov.print();
        $display("  coverage acceptance: %s", pf(cov.all_full()));
        $display("-----------------------------------------------------------------------------");
        $display(" CHECKER RESULTS");
        $display("  mode checker errors      : %0d", mode_err);
        $display("  reference findings       : %0d", refm.err_cnt);
        if (mode == MODE_COARSE_SMOOTH)
            $display("  coarse: beats checked=%0d abort_ok=%0d err_beats=%0d window=%0d smooth_n=%0d",
                     coarse.checked, coarse.abort_ok, coarse.err_beats, coarse_win, smooth_n);
        $display("  findings missed vs reference: %0d", missed);
        $display("  directed oracle mismatches: %0d", oracle_err);
        $display("  faults injected          : %0d", inj_count);
        $display("  fault detected by mode   : %s", (inj_count == 0) ? "n/a" : (detected ? "yes" : "no"));
        $display("  false pass indicator     : %0d", false_pass);
        $display("  false fail indicator     : %0d", false_fail);
        if (wave == 1) $display("  wave windows             : %0d windows, %0d cycles", w_count, w_cycles);
        $display("-----------------------------------------------------------------------------");
        $display("  [DIAG] mode=%s arb_max=%0d rsp_max=%0d bins=%0d/%0d err=%0d missed=%0d",
                 mode_s, refm.arb_lat.max_v, refm.rsp_lat.max_v, cov.bins_full(), NBINS, mode_err, missed);
        $display("RESULT: %s", result);
        $display("=============================================================================");

        sfd = $fopen(sum_path, "w");
        if (sfd != 0) begin
            $fdisplay(sfd, "mode=%s", mode_s);
            $fdisplay(sfd, "seed=%0d", seed);
            $fdisplay(sfd, "inject=%s", inject_s);
            $fdisplay(sfd, "result=%s", result);
            $fdisplay(sfd, "cycles=%0d", cyc_total);
            $fdisplay(sfd, "requests=%0d", req_total);
            $fdisplay(sfd, "completions=%0d", refm.txn_done);
            $fdisplay(sfd, "arb_lat_max=%0d", refm.arb_lat.max_v);
            $fdisplay(sfd, "arb_lat_mean=%0.2f", refm.arb_lat.mean());
            $fdisplay(sfd, "arb_lat_over_limit=%0d", refm.arb_lat.over_limit);
            $fdisplay(sfd, "rsp_lat_max=%0d", refm.rsp_lat.max_v);
            $fdisplay(sfd, "rsp_lat_mean=%0.2f", refm.rsp_lat.mean());
            $fdisplay(sfd, "rsp_lat_over_limit=%0d", refm.rsp_lat.over_limit);
            $fdisplay(sfd, "checker_obs_lat_max=%0d", (mode == MODE_COARSE_SMOOTH) ? coarse.obs_lat.max_v : refm.rsp_lat.max_v);
            $fdisplay(sfd, "latency_limit=%0d", LAT_LIMIT);
            $fdisplay(sfd, "latency_ok=%0d", lat_ok);
            for (int i = 0; i < NBINS; i++) begin
                $fdisplay(sfd, "cov_%s_hits=%0d", cov.names[i], cov.hits[i]);
                $fdisplay(sfd, "cov_%s_pct=%0.1f", cov.names[i], cov.pct(i));
            end
            $fdisplay(sfd, "cov_bins_full=%0d", cov.bins_full());
            $fdisplay(sfd, "cov_ok=%0d", cov.all_full());
            $fdisplay(sfd, "checker_errors=%0d", mode_err);
            $fdisplay(sfd, "reference_findings=%0d", refm.err_cnt);
            $fdisplay(sfd, "missed_vs_reference=%0d", missed);
            $fdisplay(sfd, "oracle_mismatches=%0d", oracle_err);
            $fdisplay(sfd, "faults_injected=%0d", inj_count);
            $fdisplay(sfd, "fault_detected=%0d", detected);
            $fdisplay(sfd, "false_pass=%0d", false_pass);
            $fdisplay(sfd, "false_fail=%0d", false_fail);
            $fdisplay(sfd, "timeout=%0d", timeout_flag);
            $fclose(sfd);
        end
        cfd = $fopen(cov_path, "w");
        if (cfd != 0) begin
            $fdisplay(cfd, "bin,hits,goal,percent,status");
            for (int i = 0; i < NBINS; i++)
                $fdisplay(cfd, "%s,%0d,%0d,%0.1f,%s", cov.names[i], cov.hits[i], cov_goal, cov.pct(i),
                          cov.bin_full(i) ? "COVERED" : "MISSING");
            $fclose(cfd);
        end
        $finish;
    endtask

    // watchdog
    initial begin
        wait (core_en);
        forever begin
            @(posedge clk);
            if (cyc_total >= maxcyc && !finished) begin
                $display("[%0t] WATCHDOG: no completion of the run within %0d cycles", $time, maxcyc);
                timeout_flag = 1;
                finish_run("watchdog timeout");
            end
        end
    end

    // ------------------------------------------------------------------ main flow
    initial begin
        // defaults
        mode = MODE_STRICT_TAG_CID; seed = 1; inject = INJ_NONE; wave = 0; verbose = 1;
        cov_goal = 4; cov_required = 1; min_rand = 400; max_rand = 6000; coarse_win = 4; smooth_n = 2;
        wave_pre = 4; wave_post = 6; maxcyc = 400000;
        mode_s = "strict"; inject_s = "none"; wave_s = "none";
        vcd_path = "ssd_ctrl.vcd"; win_path = "ssd_ctrl.windows"; sum_path = "ssd_ctrl_summary.kv";
        cov_path = "ssd_ctrl_coverage.csv";

        if ($value$plusargs("MODE=%s", mode_s)) begin
            if (mode_s == "coarse")      mode = MODE_COARSE_SMOOTH;
            else if (mode_s == "strict") mode = MODE_STRICT_TAG_CID;
            else begin $display("ERROR: unknown +MODE=%s (use strict|coarse)", mode_s); $finish; end
        end
        if ($value$plusargs("INJECT=%s", inject_s)) begin
            if      (inject_s == "none")             inject = INJ_NONE;
            else if (inject_s == "stale_read")       inject = INJ_STALE_READ;
            else if (inject_s == "misroute")         inject = INJ_MISROUTE;
            else if (inject_s == "phantom_abort")    inject = INJ_PHANTOM_ABORT;
            else if (inject_s == "dup_completion")   inject = INJ_DUP_COMPLETION;
            else begin $display("ERROR: unknown +INJECT=%s", inject_s); $finish; end
        end
        if ($value$plusargs("WAVE=%s", wave_s)) begin
            if      (wave_s == "none")   wave = 0;
            else if (wave_s == "window") wave = 1;
            else if (wave_s == "full")   wave = 2;
            else begin $display("ERROR: unknown +WAVE=%s (use none|window|full)", wave_s); $finish; end
        end
        void'($value$plusargs("SEED=%d", seed));
        void'($value$plusargs("VERBOSE=%d", verbose));
        void'($value$plusargs("COV_GOAL=%d", cov_goal));
        void'($value$plusargs("COV_REQUIRED=%d", cov_required));
        void'($value$plusargs("MIN_RAND=%d", min_rand));
        void'($value$plusargs("MAX_RAND=%d", max_rand));
        void'($value$plusargs("COARSE_WIN=%d", coarse_win));
        void'($value$plusargs("SMOOTH_N=%d", smooth_n));
        void'($value$plusargs("WAVE_PRE=%d", wave_pre));
        void'($value$plusargs("WAVE_POST=%d", wave_post));
        void'($value$plusargs("MAXCYC=%d", maxcyc));
        void'($value$plusargs("VCD=%s", vcd_path));
        void'($value$plusargs("WINDOWS=%s", win_path));
        void'($value$plusargs("SUMMARY=%s", sum_path));
        void'($value$plusargs("COVRPT=%s", cov_path));
        if (smooth_n < 1) smooth_n = 1;
        if (smooth_n > 15) smooth_n = 15;

        cov    = new(cov_goal);
        refm   = new((mode == MODE_STRICT_TAG_CID) ? "STRICT" : "REFOBS", cov, verbose);
        coarse = new(coarse_win, verbose);
        bk_rng   = new(int'(seed) * 3 + 11);
        bp_rng   = new(int'(seed) * 5 + 17);
        stim_rng = new(int'(seed) * 7 + 23);

        bp_mode = 0; bp_pct = 0; bk_stall_mode = 0; bk_stall_pct = 0; pend_kind = 0; pend_data = '0;
        dbg_phase = 0; core_en = 1'b0; finished = 1'b0; cyc_total = 0; inj_count = 0;
        inj_elig_stale = 0; inj_elig_mis = 0; inj_beats = 0; inj_abort_beats = 0; oracle_err = 0;
        req_total = 0; wr_total = 0; rd_total = 0; timeout_flag = 0; xb_pend = 1'b0;
        w_open = 1'b0; w_start = 0; w_end = 0; w_count = 0; w_cycles = 0; win_fd = 0;
        dbg_ev = '0; dbg_active = 0;
        bk_v = '0; bk_stall_now = 1'b0;
        for (int t = 0; t < NTAGS; t++) begin
            tg_lat[t] = 0; tg_nerr[t] = 0; ab_kind[t] = 0; ab_arg[t] = 0; dir_kind[t] = 0; dir_data[t] = '0;
            drv_issued[t] = 0; done_cnt[t] = 0; nerr_left[t] = 0; err_seen[t] = 0; ab_armed[t] = 1'b0; ab_cnt[t] = 0;
        end
        for (int i = 0; i < NBK; i++) begin
            bk_tag[i] = '0; bk_we[i] = 1'b0; bk_lba[i] = '0; bk_wdata[i] = '0; bk_cnt[i] = 0;
            bk_err[i] = 1'b0; bk_swap[i] = 1'b0; bk_swap_tag[i] = '0;
        end
        for (int a = 0; a < NLBAS; a++) begin
            media[a] = ref_model_c::init_data(lba_t'(a)); prev_media[a] = media[a]; wr_cycle[a] = 0; wr_seen[a] = 1'b0;
        end
        rst_n = 1'b0; req_valid = 1'b0; req_we = 1'b0; req_tag = '0; req_lba = '0; req_wdata = '0;
        abort_valid = 1'b0; abort_tag = '0; ch_rsp_valid = 1'b0; ch_rsp_tag = '0; ch_rsp_rdata = '0;
        ch_rsp_err = 1'b0; rsp_ready = 1'b1;
        cfg_smooth_n = (mode == MODE_COARSE_SMOOTH) ? 4'(smooth_n) : 4'd0;

        if (wave != 0) begin
            $dumpfile(vcd_path);
            $dumpvars(0, ssd_ctrl_tb);
        end
        if (wave == 1) win_fd = $fopen(win_path, "w");

        $display("=============================================================================");
        $display(" ssd_ctrl testbench: mode=%s seed=%0d inject=%s wave=%s", mode_s, seed, inject_s, wave_s);
        $display(" limits: latency<=%0d cycles, coverage goal=%0d hits/bin, max_inflight=%0d, max_retry=%0d",
                 LAT_LIMIT, cov_goal, MAX_INFLIGHT, MAX_RETRY);
        if (mode == MODE_COARSE_SMOOTH)
            $display(" coarse parameters: check window=%0d cycles, cadence smoothing n=%0d", coarse_win, smooth_n);
        $display("=============================================================================");

        repeat (5) @(posedge clk);
        rst_n <= 1'b1;
        repeat (3) @(posedge clk);
        core_en = 1'b1;
        @(posedge clk);

        directed();
        $display("[%0t] STATUS directed phase done: cycle=%0d requests=%0d bins_full=%0d/%0d (goal=%0d hits/bin)",
                 $time, cyc_total, req_total, cov.bins_full(), NBINS, cov_goal);
        randomized();
        idle(30);
        finish_run("stimulus complete");
    end
endmodule
