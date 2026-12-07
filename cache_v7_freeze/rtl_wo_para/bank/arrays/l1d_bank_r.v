`ifndef L1D_BANK_R_V
`define L1D_BANK_R_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_r #(
    parameter BANK_ID = 0
) (
    clk, rst,
    sram_read_en, sram_read_set,
    r_valid, r_kind, r_seat, r_req, r_fresh_issue, r_mshr_id, r_line_addr, r_maintenance_way, r_maintenance_is_flush, r_snp_inv, r_snp_id,
    r_seat_dependencies,
    s2_refill_install, s2_line_wr, s2_tag_scrub_wr, s2_write_way, s2_write_way_onehot, s2_line_addr,
    s2_store_or_refill_line, s2_store_or_refill_check, s2_scrub_line, s2_scrub_check, s2_scrub_granule_mask, s2_write_tag, s2_write_tag_check,
    s3_amo_valid, s3_way, s3_line_addr, s3_merged_line,
    s1_valid, s1_kind, s1_seat, s1_req, s1_mshr_id, s1_line_addr, s1_maintenance_way, s1_maintenance_is_flush, s1_snp_inv, s1_snp_id, s1_kill,
    s1_coded_tags, s1_coded_lines, s1_store_byte_en
);
    `include "l1d_encodings.vh"
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        sram_read_en;
    input  wire [5:0]          sram_read_set;
    input  wire                        r_valid;
    input  wire [1:0]                  r_kind;
    input  wire [2:0]           r_seat;
    input  wire [147:0]            r_req;
    input  wire                        r_fresh_issue;
    input  wire [2:0]        r_mshr_id;
    input  wire [57:0]      r_line_addr;
    input  wire [1:0]            r_maintenance_way;
    input  wire                        r_maintenance_is_flush;
    input  wire                        r_snp_inv;
    input  wire [0:0]         r_snp_id;
    input  wire [7:0]      r_seat_dependencies;
    input  wire                        s2_refill_install;
    input  wire                        s2_line_wr;
    input  wire                        s2_tag_scrub_wr;
    input  wire [1:0]            s2_write_way;
    input  wire [3:0]             s2_write_way_onehot;
    input  wire [57:0]      s2_line_addr;
    input  wire [511:0]           s2_store_or_refill_line;
    input  wire [63:0]    s2_store_or_refill_check;
    input  wire [511:0]           s2_scrub_line;
    input  wire [63:0]    s2_scrub_check;
    input  wire [7:0]         s2_scrub_granule_mask;
    input  wire [49:0]            s2_write_tag;
    input  wire [6:0]      s2_write_tag_check;
    input  wire                        s3_amo_valid;
    input  wire [1:0]            s3_way;
    input  wire [57:0]      s3_line_addr;
    input  wire [511:0]           s3_merged_line;
    output reg                         s1_valid;
    output reg  [1:0]                  s1_kind;
    output reg  [2:0]           s1_seat;
    output reg  [147:0]            s1_req;
    output reg  [2:0]        s1_mshr_id;
    output reg  [57:0]      s1_line_addr;
    output reg  [1:0]            s1_maintenance_way;
    output reg                         s1_maintenance_is_flush;
    output reg                         s1_snp_inv;
    output reg  [0:0]         s1_snp_id;
    output reg                         s1_kill;
    output reg  [227:0]     s1_coded_tags;
    output reg  [2303:0]     s1_coded_lines;
    output reg  [63:0]           s1_store_byte_en;
    wire [5:0] s2_write_set;
    wire [5:0] s3_amo_set;
    wire [5:0] r_set;
    assign s2_write_set = s2_line_addr[2 +: 6];
    assign s3_amo_set = s3_line_addr[2 +: 6];
    assign r_set  = r_line_addr[2 +: 6];
    wire                   data_wr;
    wire [1:0]       data_wr_way;
    wire [3:0]        data_wr_way_onehot;
    wire [3:0]        s3_way_onehot;
    wire [5:0]     data_wr_set;
    wire [511:0]      data_wr_line;
    wire [63:0]  data_wr_check;
    wire [575:0]     data_wr_word;
    assign data_wr      = s2_refill_install || s2_line_wr || s3_amo_valid;
    assign data_wr_way  = s3_amo_valid ? s3_way : s2_write_way;
    assign data_wr_way_onehot = s3_amo_valid ? s3_way_onehot : s2_write_way_onehot;
    assign data_wr_set  = s3_amo_valid ? s3_amo_set : s2_write_set;
    wire [7:0] scrub_granule_sel;
    wire [7:0] store_or_refill_granule_sel;
    assign scrub_granule_sel             = {8{~s3_amo_valid}} &  s2_scrub_granule_mask;
    assign store_or_refill_granule_sel = {8{~s3_amo_valid}} & ~s2_scrub_granule_mask;
    genvar write_granule_idx;
    generate
        for (write_granule_idx = 0; write_granule_idx < 8; write_granule_idx = write_granule_idx + 1) begin : g_write_line
            assign data_wr_line[write_granule_idx*64 +: 64] =
                   ({64{s3_amo_valid}}                                     & s3_merged_line[write_granule_idx*64 +: 64])  |
                   ({64{scrub_granule_sel[write_granule_idx]}}             & s2_scrub_line[write_granule_idx*64 +: 64]) |
                   ({64{store_or_refill_granule_sel[write_granule_idx]}} & s2_store_or_refill_line[write_granule_idx*64 +: 64]);
        end
    endgenerate
    wire                   tag_wr;
    wire [3:0]        tag_wr_way_onehot;
    wire [6:0]   tag_wr_check;
    wire [56:0]     tag_wr_word;
    assign tag_wr = s2_refill_install || s2_tag_scrub_wr;
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin : g_write_way_decode
            wire [1:0] write_way_number;
            assign write_way_number  = way_idx;
            assign s3_way_onehot[way_idx] = (s3_way == write_way_number);
            assign tag_wr_way_onehot[way_idx]        = tag_wr && s2_write_way_onehot[way_idx];
        end
    endgenerate
    generate
        if (1 != 0) begin : g_ecc_enc
            genvar encode_granule_idx;
            for (encode_granule_idx = 0; encode_granule_idx < 8; encode_granule_idx = encode_granule_idx + 1) begin : g_encode_granule
                wire [7:0] store_or_refill_granule_check;
                wire [7:0] amo_granule_check;
                assign store_or_refill_granule_check = s2_store_or_refill_check[encode_granule_idx*8 +: 8];
                l1d_ecc_enc #(.DATA_WIDTH(64), .HAMMING_WIDTH(7)) u_amo_ecc_enc (
                    .data  (s3_merged_line[encode_granule_idx*64 +: 64]),
                    .check_bits (amo_granule_check)
                );
                assign data_wr_check[encode_granule_idx*8 +: 8] =
                       ({8{s3_amo_valid}}                                       & amo_granule_check) |
                       ({8{scrub_granule_sel[encode_granule_idx]}}             & s2_scrub_check[encode_granule_idx*8 +: 8]) |
                       ({8{store_or_refill_granule_sel[encode_granule_idx]}} & store_or_refill_granule_check);
            end
            assign tag_wr_check = s2_write_tag_check[6:0];
            assign data_wr_word = {data_wr_check, data_wr_line};
            assign tag_wr_word  = {tag_wr_check, s2_write_tag};
        end else begin : g_no_ecc_enc
            assign data_wr_word = data_wr_line;
            assign tag_wr_word  = s2_write_tag;
        end
    endgenerate
    wire [227:0] r_coded_tags;
    l1d_tag_array u_tag_array (
        .clk              (clk),
        .read_enable      (sram_read_en),
        .read_set_index   (sram_read_set),
        .way_write_enable (tag_wr_way_onehot),
        .write_set_index  (s2_write_set),
        .write_word       (tag_wr_word),
        .read_words_flat  (r_coded_tags)
    );
    wire [2303:0] r_coded_lines;
    l1d_data_array u_data_array (
        .clk               (clk),
        .read_enable       (sram_read_en),
        .read_set_index    (sram_read_set),
        .write_enable      (data_wr),
        .write_way         (data_wr_way),
        .write_way_onehot  (data_wr_way_onehot),
        .write_set_index   (data_wr_set),
        .write_word        (data_wr_word),
        .read_words_flat   (r_coded_lines)
    );
    wire r_lsu;
    wire r_fresh_cpu;
    assign r_lsu       = r_valid && (r_kind == KIND_LSU);
    assign r_fresh_cpu = r_lsu && r_fresh_issue && !r_req[146];
    reg                last_write_valid_q;
    reg  [5:0] last_write_set_q;
    always @(posedge clk) begin : last_write_proc
        if (rst) last_write_valid_q <= 1'b0;
        else     last_write_valid_q <= data_wr;
        last_write_set_q <= data_wr_set;
    end
    wire last_write_hit;
    wire amo_write_hit;
    wire dependency_hit;
    wire r_kill;
    assign last_write_hit   = last_write_valid_q && (last_write_set_q == r_set);
    assign amo_write_hit  = s3_amo_valid && (s3_amo_set == r_set);
    assign dependency_hit = |r_seat_dependencies;
    assign r_kill   = r_fresh_cpu && (dependency_hit || last_write_hit || amo_write_hit);
    wire [5:0]      r_byte_offset;
    wire [1:0] r_access_size;
    wire                         r_whole_line;
    reg  [6:0]        r_access_bytes;
    reg  [6:0]        r_access_end_byte;
    reg  [63:0]        r_store_byte_en;
    integer                      byte_en_idx;
    assign r_byte_offset = r_req[64 +: 6];
    assign r_access_size = r_req[133 +: 2];
    assign r_whole_line  = r_req[145];
    always @* begin : store_byte_en_proc
        r_access_bytes    = {{6{1'b0}}, 1'b1} << r_access_size;
        r_access_end_byte = {1'b0, r_byte_offset} + r_access_bytes;
        for (byte_en_idx = 0; byte_en_idx < 64; byte_en_idx = byte_en_idx + 1)
            r_store_byte_en[byte_en_idx] = r_whole_line || ((byte_en_idx >= r_byte_offset) && (byte_en_idx[6:0] < r_access_end_byte));
    end
    always @(posedge clk) begin : r_to_s1_proc
        if (rst) begin
            s1_valid <= 1'b0;
        end else begin
            s1_valid    <= r_valid;
            s1_kind     <= r_kind;
            s1_seat     <= r_seat;
            s1_req      <= r_req;
            s1_mshr_id      <= r_mshr_id;
            s1_line_addr     <= r_line_addr;
            s1_maintenance_way     <= r_maintenance_way;
            s1_maintenance_is_flush      <= r_maintenance_is_flush;
            s1_snp_inv     <= r_snp_inv;
            s1_snp_id      <= r_snp_id;
            s1_kill     <= r_kill;
            s1_coded_tags <= r_coded_tags;
            s1_coded_lines    <= r_coded_lines;
            s1_store_byte_en  <= r_store_byte_en;
        end
    end
endmodule
`default_nettype wire
`endif
