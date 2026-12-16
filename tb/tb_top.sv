`timescale 1ns/1ps

module tb_top;
    localparam int TAG_W     = 4;
    localparam int LBA_W     = 8;
    localparam int DATA_W    = 32;
    localparam int MEM_DEPTH = (1 << LBA_W);

    logic              clk;
    logic              rst_n;

    logic              req_valid;
    logic              req_ready;
    logic              req_we;
    logic [TAG_W-1:0]  req_tag;
    logic [LBA_W-1:0]  req_lba;
    logic [DATA_W-1:0] req_wdata;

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

    ssd_ctrl #(
        .TAG_W  (TAG_W),
        .LBA_W  (LBA_W),
        .DATA_W (DATA_W)
    ) dut (.*);

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // Behavioral backend media + single-slot response pipe
    logic [DATA_W-1:0] media_mem [0:MEM_DEPTH-1];
    logic              pipe_valid;
    logic [TAG_W-1:0]  pipe_tag;
    logic [DATA_W-1:0] pipe_rdata;
    logic              pipe_err;
    int                pipe_delay;

    assign ch_cmd_ready = !pipe_valid;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pipe_valid   <= 1'b0;
            pipe_tag     <= '0;
            pipe_rdata   <= '0;
            pipe_err     <= 1'b0;
            pipe_delay   <= 0;
            ch_rsp_valid <= 1'b0;
            ch_rsp_tag   <= '0;
            ch_rsp_rdata <= '0;
            ch_rsp_err   <= 1'b0;
            for (int i = 0; i < MEM_DEPTH; i++) begin
                media_mem[i] <= 32'h0000_0000;
            end
        end else begin
            ch_rsp_valid <= 1'b0;

            if (ch_cmd_valid && ch_cmd_ready) begin
                pipe_valid <= 1'b1;
                pipe_tag   <= ch_cmd_tag;
                pipe_err   <= 1'b0;
                if (ch_cmd_we) begin
                    pipe_delay            <= 3;
                    pipe_rdata            <= '0;
                    media_mem[ch_cmd_lba] <= ch_cmd_wdata;
                end else begin
                    pipe_delay <= 1;
                    pipe_rdata <= media_mem[ch_cmd_lba];
                end
            end else if (pipe_valid) begin
                if (pipe_delay > 1) begin
                    pipe_delay <= pipe_delay - 1;
                end else begin
                    ch_rsp_valid <= 1'b1;
                    ch_rsp_tag   <= pipe_tag;
                    ch_rsp_rdata <= pipe_rdata;
                    ch_rsp_err   <= pipe_err;
                    pipe_valid   <= 1'b0;
                end
            end
        end
    end

    // Scoreboard tracking committed vs in-flight writes per LBA
    logic [DATA_W-1:0] committed_data  [0:MEM_DEPTH-1];
    int                inflight_wr_cnt [0:MEM_DEPTH-1];
    logic [DATA_W-1:0] last_wr_data    [0:MEM_DEPTH-1];
    int                err_cnt;
    int                rd_check_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < MEM_DEPTH; i++) begin
                committed_data[i]  <= 32'h0000_0000;
                inflight_wr_cnt[i] <= 0;
                last_wr_data[i]    <= 32'h0000_0000;
            end
            err_cnt      <= 0;
            rd_check_cnt <= 0;
        end else begin
            if (req_valid && req_ready && req_we) begin
                inflight_wr_cnt[req_lba] <= inflight_wr_cnt[req_lba] + 1;
                last_wr_data[req_lba]    <= req_wdata;
            end

            if (rsp_valid && rsp_ready) begin
                if (rsp_err) begin
                    $display("[%0t] ERROR: rsp_err asserted tag=%0d lba=0x%02h we=%0b",
                             $time, rsp_tag, rsp_lba, rsp_we);
                    err_cnt <= err_cnt + 1;
                end

                if (rsp_we) begin
                    committed_data[rsp_lba] <= last_wr_data[rsp_lba];
                    if (inflight_wr_cnt[rsp_lba] > 0) begin
                        inflight_wr_cnt[rsp_lba] <= inflight_wr_cnt[rsp_lba] - 1;
                    end
                    $display("[%0t] WR_RSP tag=%0d lba=0x%02h inflight_wr=%0d committed=0x%08h",
                             $time, rsp_tag, rsp_lba, inflight_wr_cnt[rsp_lba], committed_data[rsp_lba]);
                end else begin
                    rd_check_cnt <= rd_check_cnt + 1;
                    if (inflight_wr_cnt[rsp_lba] > 0) begin
                        $display("[%0t] RD_RSP (RAW hazard window!) tag=%0d lba=0x%02h got=0x%08h committed=0x%08h inflight_wr=%0d",
                                 $time, rsp_tag, rsp_lba, rsp_rdata, committed_data[rsp_lba], inflight_wr_cnt[rsp_lba]);
                    end else begin
                        if (rsp_rdata !== committed_data[rsp_lba]) begin
                            $display("[%0t] ERROR: RD_RSP mismatch tag=%0d lba=0x%02h got=0x%08h exp=0x%08h",
                                     $time, rsp_tag, rsp_lba, rsp_rdata, committed_data[rsp_lba]);
                            err_cnt <= err_cnt + 1;
                        end else begin
                            $display("[%0t] RD_RSP OK tag=%0d lba=0x%02h data=0x%08h",
                                     $time, rsp_tag, rsp_lba, rsp_rdata);
                        end
                    end
                end
            end
        end
    end

    // Periodic backpressure on rsp_ready
    int cyc_cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cyc_cnt   <= 0;
            rsp_ready <= 1'b1;
        end else begin
            cyc_cnt   <= cyc_cnt + 1;
            rsp_ready <= ((cyc_cnt % 4) != 0);
        end
    end

    task automatic send_req(
        input logic              we,
        input logic [TAG_W-1:0]  tag,
        input logic [LBA_W-1:0]  lba,
        input logic [DATA_W-1:0] wdata
    );
        @(posedge clk);
        req_valid <= 1'b1;
        req_we    <= we;
        req_tag   <= tag;
        req_lba   <= lba;
        req_wdata <= wdata;
        do begin
            @(posedge clk);
        end while (!(req_valid && req_ready));
        req_valid <= 1'b0;
        req_we    <= 1'b0;
        req_tag   <= '0;
        req_lba   <= '0;
        req_wdata <= '0;
    endtask

    initial begin
        rst_n     = 1'b0;
        req_valid = 1'b0;
        req_we    = 1'b0;
        req_tag   = '0;
        req_lba   = '0;
        req_wdata = '0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Baseline write + read on LBA 8'h04
        send_req(1'b1, 4'd1, 8'h04, 32'h1122_3344);
        repeat (8) @(posedge clk);
        send_req(1'b0, 4'd2, 8'h04, 32'h0);

        // 2. Back-to-back Write then immediate Read on same LBA 8'h10 (RAW hazard + backpressure)
        send_req(1'b1, 4'd3, 8'h10, 32'hA5A5_0001);
        send_req(1'b0, 4'd4, 8'h10, 32'h0);

        // 3. Follow-up read after write has settled
        repeat (12) @(posedge clk);
        send_req(1'b0, 4'd5, 8'h10, 32'h0);

        repeat (20) @(posedge clk);

        if (err_cnt == 0 && rd_check_cnt >= 2) begin
            $display("TEST_RESULT: PASS (rd_checks=%0d, errors=%0d)", rd_check_cnt, err_cnt);
        end else begin
            $display("TEST_RESULT: FAIL (rd_checks=%0d, errors=%0d)", rd_check_cnt, err_cnt);
        end
        $finish;
    end
endmodule
