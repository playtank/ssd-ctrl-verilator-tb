`timescale 1ns/1ps

module ssd_ctrl #(
    parameter int TAG_W  = 4,
    parameter int LBA_W  = 8,
    parameter int DATA_W = 32
) (
    input  logic               clk,
    input  logic               rst_n,

    // Host request interface
    input  logic               req_valid,
    output logic               req_ready,
    input  logic               req_we,
    input  logic [TAG_W-1:0]   req_tag,
    input  logic [LBA_W-1:0]   req_lba,
    input  logic [DATA_W-1:0]  req_wdata,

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
    output logic               rsp_err
);

    // 1-entry command staging buffer between host request and backend channel
    logic              cmd_hold_valid;
    logic              cmd_hold_we;
    logic [TAG_W-1:0]  cmd_hold_tag;
    logic [LBA_W-1:0]  cmd_hold_lba;
    logic [DATA_W-1:0] cmd_hold_wdata;

    // Lightweight metadata table keyed by tag to correlate response back to host request
    logic              tag_active [0:(1<<TAG_W)-1];
    logic              tag_we     [0:(1<<TAG_W)-1];
    logic [LBA_W-1:0]  tag_lba    [0:(1<<TAG_W)-1];

    assign req_ready = !cmd_hold_valid;

    assign ch_cmd_valid = cmd_hold_valid;
    assign ch_cmd_we    = cmd_hold_we;
    assign ch_cmd_tag   = cmd_hold_tag;
    assign ch_cmd_lba   = cmd_hold_lba;
    assign ch_cmd_wdata = cmd_hold_wdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_hold_valid <= 1'b0;
            cmd_hold_we    <= 1'b0;
            cmd_hold_tag   <= '0;
            cmd_hold_lba   <= '0;
            cmd_hold_wdata <= '0;

            rsp_valid      <= 1'b0;
            rsp_we         <= 1'b0;
            rsp_tag        <= '0;
            rsp_lba        <= '0;
            rsp_rdata      <= '0;
            rsp_err        <= 1'b0;

            for (int i = 0; i < (1 << TAG_W); i++) begin
                tag_active[i] <= 1'b0;
                tag_we[i]     <= 1'b0;
                tag_lba[i]    <= '0;
            end
        end else begin
            // Accept new host request into staging buffer
            if (req_valid && req_ready) begin
                cmd_hold_valid <= 1'b1;
                cmd_hold_we    <= req_we;
                cmd_hold_tag   <= req_tag;
                cmd_hold_lba   <= req_lba;
                cmd_hold_wdata <= req_wdata;

                tag_active[req_tag] <= 1'b1;
                tag_we[req_tag]     <= req_we;
                tag_lba[req_tag]    <= req_lba;
            end else if (ch_cmd_valid && ch_cmd_ready) begin
                cmd_hold_valid <= 1'b0;
            end

            // Clear valid when host accepts completion response
            if (rsp_valid && rsp_ready) begin
                rsp_valid <= 1'b0;
            end

            // Capture backend response into output completion register
            if (ch_rsp_valid && (!rsp_valid || rsp_ready)) begin
                rsp_valid <= 1'b1;
                rsp_we    <= tag_we[ch_rsp_tag];
                rsp_tag   <= ch_rsp_tag;
                rsp_lba   <= tag_lba[ch_rsp_tag];
                rsp_rdata <= ch_rsp_rdata;
                rsp_err   <= ch_rsp_err;

                if (tag_active[ch_rsp_tag]) begin
                    tag_active[ch_rsp_tag] <= 1'b0;
                end
            end
        end
    end

endmodule

