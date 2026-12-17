`timescale 1ns/1ps
// SSD request/channel controller.
//
// Host side : request channel (req_*), abort strobe (abort_*), completion channel (rsp_*).
// Backend   : command channel (ch_cmd_*) and response channel (ch_rsp_*).
//
// Behaviour summary
//  * Up to MAX_INFLIGHT transactions are tracked in a per-tag table. The host must not
//    re-use a tag until its completion has been delivered on rsp_*.
//  * A command is only offered to the backend when no older active transaction targets the
//    same LBA with a write on either side (RAW / WAW / WAR ordering). Different LBAs may
//    complete out of order.
//  * Offered commands are held stable until ch_cmd_ready accepts them.
//  * A backend response with ch_rsp_err=1 is retried (command re-offered) up to MAX_RETRY
//    times. After that the completion is delivered with rsp_err=1.
//  * abort_valid on an active tag cancels it:
//      - tag not yet offered      : cancelled, abort completion is queued immediately.
//      - tag offered or in flight : abort completion is delivered when the backend response
//                                   arrives (the backend cannot recall a command). The
//                                   backend response itself is not forwarded.
//      - abort on idle/completed tag is ignored.
//    If an abort and a backend response for the same tag arrive in the same cycle, the abort
//    takes effect.
//  * Backend responses for tags that are not in flight are dropped.
//  * Completions are delivered one per cycle, oldest completion first, through a registered
//    output stage that holds its payload while rsp_ready is low.
//  * cfg_smooth_n > 1 enables optional cadence smoothing: new command offers and completion
//    loads are only started on every cfg_smooth_n-th cycle. cfg_smooth_n <= 1 disables it.
module ssd_ctrl #(
    parameter int TAG_W        = 4,
    parameter int LBA_W        = 8,
    parameter int DATA_W       = 32,
    parameter int MAX_INFLIGHT = 4,
    parameter int MAX_RETRY    = 2     // 0..3
) (
    input  logic               clk,
    input  logic               rst_n,
    // Optional cadence smoothing (see header)
    input  logic [3:0]         cfg_smooth_n,
    // Host request interface
    input  logic               req_valid,
    output logic               req_ready,
    input  logic               req_we,
    input  logic [TAG_W-1:0]   req_tag,
    input  logic [LBA_W-1:0]   req_lba,
    input  logic [DATA_W-1:0]  req_wdata,
    // Host abort strobe (always accepted)
    input  logic               abort_valid,
    input  logic [TAG_W-1:0]   abort_tag,
    // Backend channel command / response interface
    output logic               ch_cmd_valid,
    input  logic               ch_cmd_ready,
    output logic               ch_cmd_we,
    output logic [TAG_W-1:0]   ch_cmd_tag,
    output logic [LBA_W-1:0]   ch_cmd_lba,
    output logic [DATA_W-1:0]  ch_cmd_wdata,
    input  logic               ch_rsp_valid,
    input  logic [TAG_W-1:0]   ch_rsp_tag,
    input  logic [DATA_W-1:0]  ch_rsp_rdata,
    input  logic               ch_rsp_err,
    // Host completion response interface
    output logic               rsp_valid,
    input  logic               rsp_ready,
    output logic               rsp_we,
    output logic [TAG_W-1:0]   rsp_tag,
    output logic [LBA_W-1:0]   rsp_lba,
    output logic [DATA_W-1:0]  rsp_rdata,
    output logic               rsp_err,
    output logic               rsp_abort,
    output logic [1:0]         rsp_retries
);
    localparam int NT = 1 << TAG_W;

    typedef enum logic [1:0] {T_IDLE, T_PEND, T_ISSUED, T_DONE} tstate_e;
    typedef logic [TAG_W-1:0] tag_t;
    typedef logic [7:0]       stamp_t;

    initial begin
        if (MAX_RETRY < 0 || MAX_RETRY > 3) $error("ssd_ctrl: MAX_RETRY must be 0..3");
    end

    // ------------------------------------------------------------------ per-tag table
    tstate_e           st        [NT];
    logic              t_we      [NT];
    logic [LBA_W-1:0]  t_lba     [NT];
    logic [DATA_W-1:0] t_wdata   [NT];
    logic [1:0]        t_retry   [NT];
    logic              t_abort   [NT];
    stamp_t            t_age     [NT];   // program order (assigned at request accept)
    stamp_t            t_arb     [NT];   // arbitration order (renewed on retry)
    stamp_t            t_dstamp  [NT];   // completion order
    logic [DATA_W-1:0] t_rdata   [NT];
    logic              t_err     [NT];

    stamp_t age_ctr, arb_ctr, done_ctr;
    logic   lock_valid;
    tag_t   lock_tag;
    logic [3:0] cad_cnt;

    // a is older than b (wrap-safe for distances < 128)
    function automatic logic older(input stamp_t a, input stamp_t b);
        return 1'((a - b) >> 7);
    endfunction

    // ------------------------------------------------------------------ cadence
    logic smooth_on, cad_hit;
    assign smooth_on = (cfg_smooth_n > 4'd1);
    assign cad_hit   = !smooth_on || (cad_cnt == 4'd0);

    // ------------------------------------------------------------------ issue arbitration
    logic [NT-1:0] elig;
    logic          pick_valid;
    tag_t          pick_tag;
    logic          sel_valid;
    tag_t          sel_tag;

    always_comb begin
        for (int t = 0; t < NT; t++) begin
            elig[t] = (st[t] == T_PEND);
            for (int u = 0; u < NT; u++) begin
                if (u != t && (st[u] == T_PEND || st[u] == T_ISSUED) &&
                    t_lba[u] == t_lba[t] && (t_we[u] || t_we[t]) && older(t_age[u], t_age[t])) begin
                    elig[t] = 1'b0;
                end
            end
        end
        pick_valid = 1'b0;
        pick_tag   = '0;
        for (int t = 0; t < NT; t++) begin
            if (elig[t] && (!pick_valid || older(t_arb[t], t_arb[pick_tag]))) begin
                pick_valid = 1'b1;
                pick_tag   = tag_t'(t);
            end
        end
    end

    assign sel_valid = lock_valid || (pick_valid && cad_hit);
    assign sel_tag   = lock_valid ? lock_tag : pick_tag;

    assign ch_cmd_valid = sel_valid;
    assign ch_cmd_tag   = sel_tag;
    assign ch_cmd_we    = t_we[sel_tag];
    assign ch_cmd_lba   = t_lba[sel_tag];
    assign ch_cmd_wdata = t_wdata[sel_tag];

    // ------------------------------------------------------------------ admission
    int inflight;
    always_comb begin
        inflight = 0;
        for (int t = 0; t < NT; t++) begin
            if (st[t] != T_IDLE) inflight++;
        end
    end
    assign req_ready = (inflight < MAX_INFLIGHT);

    // ------------------------------------------------------------------ completion pick
    logic dpick_valid;
    tag_t dpick_tag;
    always_comb begin
        dpick_valid = 1'b0;
        dpick_tag   = '0;
        for (int t = 0; t < NT; t++) begin
            if (st[t] == T_DONE && (!dpick_valid || older(t_dstamp[t], t_dstamp[dpick_tag]))) begin
                dpick_valid = 1'b1;
                dpick_tag   = tag_t'(t);
            end
        end
    end
    logic cmp_load;
    assign cmp_load = dpick_valid && (!rsp_valid || rsp_ready) && cad_hit;

    // ------------------------------------------------------------------ event decode
    logic req_acc, cmd_hs, abort_cancel, abort_offered, rsp_hit, rsp_ab, rsp_retry, rsp_push;
    assign req_acc       = req_valid && req_ready;
    assign cmd_hs        = sel_valid && ch_cmd_ready;
    assign abort_offered = abort_valid && sel_valid && (sel_tag == abort_tag);
    assign abort_cancel  = abort_valid && (st[abort_tag] == T_PEND) && !abort_offered;
    assign rsp_hit       = ch_rsp_valid && (st[ch_rsp_tag] == T_ISSUED);
    assign rsp_ab        = rsp_hit && (t_abort[ch_rsp_tag] || (abort_valid && abort_tag == ch_rsp_tag));
    assign rsp_retry     = rsp_hit && !rsp_ab && ch_rsp_err && (int'(t_retry[ch_rsp_tag]) < MAX_RETRY);
    assign rsp_push      = rsp_hit && !rsp_retry;

    // ------------------------------------------------------------------ sequential
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int t = 0; t < NT; t++) begin
                st[t]       <= T_IDLE;
                t_we[t]     <= 1'b0;
                t_lba[t]    <= '0;
                t_wdata[t]  <= '0;
                t_retry[t]  <= 2'd0;
                t_abort[t]  <= 1'b0;
                t_age[t]    <= '0;
                t_arb[t]    <= '0;
                t_dstamp[t] <= '0;
                t_rdata[t]  <= '0;
                t_err[t]    <= 1'b0;
            end
            age_ctr     <= '0;
            arb_ctr     <= '0;
            done_ctr    <= '0;
            lock_valid  <= 1'b0;
            lock_tag    <= '0;
            cad_cnt     <= 4'd0;
            rsp_valid   <= 1'b0;
            rsp_we      <= 1'b0;
            rsp_tag     <= '0;
            rsp_lba     <= '0;
            rsp_rdata   <= '0;
            rsp_err     <= 1'b0;
            rsp_abort   <= 1'b0;
            rsp_retries <= 2'd0;
        end else begin
            // cadence counter
            if (smooth_on) cad_cnt <= (cad_cnt >= cfg_smooth_n - 4'd1) ? 4'd0 : cad_cnt + 4'd1;
            else           cad_cnt <= 4'd0;

            // ---- output stage
            if (rsp_valid && rsp_ready) rsp_valid <= 1'b0;
            if (cmp_load) begin
                rsp_valid   <= 1'b1;
                rsp_we      <= t_we[dpick_tag];
                rsp_tag     <= dpick_tag;
                rsp_lba     <= t_lba[dpick_tag];
                rsp_rdata   <= t_rdata[dpick_tag];
                rsp_err     <= t_err[dpick_tag];
                rsp_abort   <= t_abort[dpick_tag];
                rsp_retries <= t_retry[dpick_tag];
                st[dpick_tag] <= T_IDLE;
            end

            // ---- command offer / lock
            if (cmd_hs) begin
                st[sel_tag] <= T_ISSUED;
                lock_valid  <= 1'b0;
            end else if (sel_valid) begin
                lock_valid <= 1'b1;
                lock_tag   <= sel_tag;
            end

            // ---- abort strobe
            if (abort_valid) begin
                if (st[abort_tag] == T_PEND || st[abort_tag] == T_ISSUED) t_abort[abort_tag] <= 1'b1;
                if (abort_cancel) begin
                    st[abort_tag]       <= T_DONE;
                    t_rdata[abort_tag]  <= '0;
                    t_err[abort_tag]    <= 1'b0;
                    t_dstamp[abort_tag] <= done_ctr;
                end
            end

            // ---- backend response
            if (rsp_retry) begin
                st[ch_rsp_tag]      <= T_PEND;
                t_retry[ch_rsp_tag] <= t_retry[ch_rsp_tag] + 2'd1;
                t_arb[ch_rsp_tag]   <= arb_ctr;
            end
            if (rsp_push) begin
                st[ch_rsp_tag]       <= T_DONE;
                t_dstamp[ch_rsp_tag] <= done_ctr + {7'd0, abort_cancel};
                t_err[ch_rsp_tag]    <= rsp_ab ? 1'b0 : ch_rsp_err;
                t_rdata[ch_rsp_tag]  <= (rsp_ab || t_we[ch_rsp_tag]) ? '0 : ch_rsp_rdata;
                if (rsp_ab) t_abort[ch_rsp_tag] <= 1'b1;
            end
            done_ctr <= done_ctr + {7'd0, abort_cancel} + {7'd0, rsp_push};

            // ---- new request
            if (req_acc) begin
                st[req_tag]      <= T_PEND;
                t_we[req_tag]    <= req_we;
                t_lba[req_tag]   <= req_lba;
                t_wdata[req_tag] <= req_wdata;
                t_retry[req_tag] <= 2'd0;
                t_abort[req_tag] <= 1'b0;
                t_age[req_tag]   <= age_ctr;
                t_arb[req_tag]   <= arb_ctr + {7'd0, rsp_retry};
                age_ctr          <= age_ctr + 8'd1;
            end
            arb_ctr <= arb_ctr + {7'd0, rsp_retry} + {7'd0, req_acc};
        end
    end
endmodule
