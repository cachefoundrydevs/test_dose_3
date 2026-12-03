// tb_eq_amo_merge.v - 2g5 timing work (it5): the changed S3 AMO merge of l1d_bank_s3 against the unchanged one
// (l1d_bank_s3_gold, the v7 file with the module renamed). Random old line, new word and byte enables, every byte
// offset 0..63; s3_merged_line of both must be equal in every case. Prints TEST PASSED when no case differs.
`timescale 1ns/1ps
`default_nettype none
module tb_eq_amo_merge;
    localparam LINE_WIDTH = 512, LINE_BYTES = 64, WORD_WIDTH = 64, OFFSET_WIDTH = 6, CASES = 200000;
    reg [LINE_WIDTH-1:0] old_line;
    reg [LINE_BYTES-1:0] byte_en;
    reg [OFFSET_WIDTH-1:0] byte_offset;
    reg [WORD_WIDTH-1:0] new_word;
    wire [LINE_WIDTH-1:0] merged_new, merged_gold;
    reg clk = 0, rst = 1;
    l1d_bank_s3      u_new  (.clk(clk), .rst(rst), .s3_old_line(old_line), .s3_amo_byte_en(byte_en),
        .s3_amo_byte_offset(byte_offset), .s3_amo_new_word(new_word), .s3_merged_line(merged_new));
    l1d_bank_s3_gold u_gold (.clk(clk), .rst(rst), .s3_old_line(old_line), .s3_amo_byte_en(byte_en),
        .s3_amo_byte_offset(byte_offset), .s3_amo_new_word(new_word), .s3_merged_line(merged_gold));
    integer case_idx, word_idx, errors, seed, size_log, kind;
    initial begin
        errors = 0; seed = 11;
        for (case_idx = 0; case_idx < CASES; case_idx = case_idx + 1) begin
            for (word_idx = 0; word_idx < LINE_WIDTH/32; word_idx = word_idx + 1) old_line[word_idx*32 +: 32] = $random(seed);
            new_word = {$random(seed), $random(seed)};
            byte_offset = $random(seed);
            kind = $random(seed) & 3;
            size_log = $random(seed) & 3;
            if (kind == 0)      byte_en = {$random(seed), $random(seed)};                                    // any mask
            else                byte_en = ((64'd1 << (1 << size_log)) - 1) << byte_offset;                   // legal AMO mask
            #1;
            if (merged_new !== merged_gold) begin
                errors = errors + 1;
                if (errors <= 5) $display("ERROR off %0d en %h new %h gold %h", byte_offset, byte_en, merged_new, merged_gold);
            end
        end
        $display("cases %0d, mismatches %0d", CASES, errors);
        if (errors == 0) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
endmodule
`default_nettype wire
