`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_cb10_store_be #(`L1D_PARAMS) ();
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
    localparam MAX_ACCESS_BYTES = 1 << ((1 << ACCESS_SIZE_WIDTH) - 1);
    localparam PATTERN_W = OFFSET_WIDTH + ACCESS_SIZE_WIDTH + 1;
    localparam PATTERNS  = 1 << PATTERN_W;
    localparam FIXED_CHECK_W = GRANULES * (DATA_HAMMING_WIDTH + 1);
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;
    function [LINE_BYTES-1:0] old_byte_enables;
        input [OFFSET_WIDTH-1:0]      byte_offset;
        input [ACCESS_SIZE_WIDTH-1:0] access_size;
        input                     line_op;
        integer byte_idx;
        integer access_bytes;
        begin
            access_bytes = 1 << access_size;
            for (byte_idx = 0; byte_idx < LINE_BYTES; byte_idx = byte_idx + 1)
                old_byte_enables[byte_idx] = line_op || ((byte_idx >= byte_offset) && (byte_idx < byte_offset + access_bytes));
        end
    endfunction
    function [LINE_BYTES-1:0] onehot_byte_enables;
        input [OFFSET_WIDTH-1:0]      byte_offset;
        input [ACCESS_SIZE_WIDTH-1:0] access_size;
        input                     line_op;
        reg [LINE_BYTES-1:0]       offset_onehot;
        reg [MAX_ACCESS_BYTES-1:0] size_reach;
        integer byte_idx;
        integer reach_idx;
        begin
            for (byte_idx = 0; byte_idx < LINE_BYTES; byte_idx = byte_idx + 1)
                offset_onehot[byte_idx] = (byte_offset == byte_idx);
            for (reach_idx = 0; reach_idx < MAX_ACCESS_BYTES; reach_idx = reach_idx + 1)
                size_reach[reach_idx] = (reach_idx < (1 << access_size));
            for (byte_idx = 0; byte_idx < LINE_BYTES; byte_idx = byte_idx + 1) begin
                onehot_byte_enables[byte_idx] = line_op;
                for (reach_idx = 0; reach_idx < MAX_ACCESS_BYTES; reach_idx = reach_idx + 1)
                    if (byte_idx >= reach_idx)
                        onehot_byte_enables[byte_idx] = onehot_byte_enables[byte_idx] |
                                                        (offset_onehot[byte_idx - reach_idx] & size_reach[reach_idx]);
            end
        end
    endfunction
    reg  [REQ_WIDTH-1:0]               r_req = {REQ_WIDTH{1'bx}};
    wire                           s1_valid;
    wire [1:0]                     s1_kind;
    wire [SEAT_IDX_WIDTH-1:0]              s1_seat;
    wire [REQ_WIDTH-1:0]               s1_req;
    wire [MSHR_ID_WIDTH-1:0]           s1_mid;
    wire [LINE_ADDR_WIDTH-1:0]         s1_line;
    wire [WAY_WIDTH-1:0]               s1_mway;
    wire                           s1_mop;
    wire                           s1_sinv;
    wire [SNP_BUF_IDX_WIDTH-1:0]            s1_sid;
    wire                           s1_kill;
    wire [LINE_BYTES-1:0]          s1_st_be;
    wire [WAYS*CODED_TAG_WIDTH-1:0]        tag_words_q;
    wire [WAYS*CODED_LINE_WIDTH-1:0]        s1_words;
    l1d_bank_r #(`L1D_PARAMS_PASS, .BANK_ID(0)) u_r (
        .clk (clk), .rst (rst),
        .sram_read_en (1'b0), .sram_read_set ({INDEX_WIDTH{1'b0}}),
        .r_valid (1'b0), .r_kind (2'd0), .r_seat ({SEAT_IDX_WIDTH{1'b0}}), .r_req (r_req), .r_fresh_issue (1'b0),
        .r_mshr_id ({MSHR_ID_WIDTH{1'b0}}), .r_line_addr ({LINE_ADDR_WIDTH{1'b0}}), .r_maintenance_way ({WAY_WIDTH{1'b0}}), .r_maintenance_is_flush (1'b0),
        .r_snp_inv (1'b0), .r_snp_id ({SNP_BUF_IDX_WIDTH{1'b0}}), .r_seat_dependencies ({TRACKER_ENTRIES{1'b0}}),
        .s2_refill_install (1'b0), .s2_line_wr (1'b0), .s2_tag_scrub_wr (1'b0), .s2_write_way ({WAY_WIDTH{1'b0}}),
        .s2_write_way_onehot ({{(WAYS-1){1'b0}}, 1'b1}), .s2_line_addr ({LINE_ADDR_WIDTH{1'b0}}),
        .s2_store_or_refill_line ({LINE_WIDTH{1'b0}}), .s2_store_or_refill_check ({FIXED_CHECK_W{1'b0}}), .s2_scrub_line ({LINE_WIDTH{1'b0}}), .s2_scrub_check ({FIXED_CHECK_W{1'b0}}),
        .s2_scrub_granule_mask ({GRANULES{1'b0}}), .s2_write_tag ({TAG_WIDTH{1'b0}}), .s2_write_tag_check ({(TAG_HAMMING_WIDTH+1){1'b0}}),
        .s3_amo_valid (1'b0), .s3_way ({WAY_WIDTH{1'b0}}), .s3_line_addr ({LINE_ADDR_WIDTH{1'b0}}), .s3_merged_line ({LINE_WIDTH{1'b0}}),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_seat (s1_seat), .s1_req (s1_req), .s1_mshr_id (s1_mid), .s1_line_addr (s1_line),
        .s1_maintenance_way (s1_mway), .s1_maintenance_is_flush (s1_mop), .s1_snp_inv (s1_sinv), .s1_snp_id (s1_sid), .s1_kill (s1_kill),
        .s1_coded_tags (tag_words_q), .s1_coded_lines (s1_words), .s1_store_byte_en (s1_st_be)
    );
    integer seed;
    integer pattern_idx;
    integer word_idx;
    integer onehot_errors;
    integer bank_r_errors;
    reg [OFFSET_WIDTH-1:0]      pattern_offset;
    reg [ACCESS_SIZE_WIDTH-1:0] pattern_size;
    reg                     pattern_line_op;
    initial begin : run_proc
        seed          = SEED0;
        onehot_errors = 0;
        bank_r_errors = 0;
        for (pattern_idx = 0; pattern_idx < PATTERNS; pattern_idx = pattern_idx + 1) begin
            {pattern_line_op, pattern_size, pattern_offset} = pattern_idx;
            if (onehot_byte_enables(pattern_offset, pattern_size, pattern_line_op) !==
                old_byte_enables(pattern_offset, pattern_size, pattern_line_op)) begin
                onehot_errors = onehot_errors + 1;
                $display("MISMATCH part 1: off %0d size %0d line %b: one-hot %h, old %h", pattern_offset, pattern_size,
                         pattern_line_op, onehot_byte_enables(pattern_offset, pattern_size, pattern_line_op),
                         old_byte_enables(pattern_offset, pattern_size, pattern_line_op));
            end
        end
        repeat (2) @(negedge clk);
        rst = 1'b0;
        for (pattern_idx = 0; pattern_idx < PATTERNS; pattern_idx = pattern_idx + 1) begin
            {pattern_line_op, pattern_size, pattern_offset} = pattern_idx;
            for (word_idx = 0; word_idx < REQ_WIDTH; word_idx = word_idx + 32)
                r_req[word_idx +: 32] = $random(seed);
            r_req[REQ_ADDR_LSB +: OFFSET_WIDTH]      = pattern_offset;
            r_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH] = pattern_size;
            r_req[REQ_WHOLE_LINE_BIT]                  = pattern_line_op;
            @(negedge clk);
            if ((s1_req !== r_req) ||
                (s1_st_be !== old_byte_enables(s1_req[REQ_ADDR_LSB +: OFFSET_WIDTH], s1_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH],
                                               s1_req[REQ_WHOLE_LINE_BIT]))) begin
                bank_r_errors = bank_r_errors + 1;
                $display("MISMATCH part 2: off %0d size %0d line %b: s1_st_be %h, old formula on s1_req %h", pattern_offset,
                         pattern_size, pattern_line_op, s1_st_be,
                         old_byte_enables(s1_req[REQ_ADDR_LSB +: OFFSET_WIDTH], s1_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH],
                                          s1_req[REQ_WHOLE_LINE_BIT]));
            end
        end
        r_req[REQ_ADDR_LSB +: OFFSET_WIDTH] = ~r_req[REQ_ADDR_LSB +: OFFSET_WIDTH];
        rst = 1'b1;
        @(negedge clk);
        if (s1_st_be !== old_byte_enables(s1_req[REQ_ADDR_LSB +: OFFSET_WIDTH], s1_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH],
                                          s1_req[REQ_WHOLE_LINE_BIT])) begin
            bank_r_errors = bank_r_errors + 1;
            $display("MISMATCH part 2: s1_st_be does not hold with s1_req at a reset edge");
        end
        if ((onehot_errors == 0) && (bank_r_errors == 0))
            $display("TEST PASSED tb_cb10_store_be: %0d patterns, one-hot form and l1d_bank_r s1_st_be equal the old formula",
                     PATTERNS);
        else
            $display("TEST FAILED tb_cb10_store_be: %0d part 1, %0d part 2 mismatches", onehot_errors, bank_r_errors);
        $finish;
    end
endmodule
`default_nettype wire
