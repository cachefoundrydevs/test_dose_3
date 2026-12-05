`ifndef L1D_BANK_R_V
`define L1D_BANK_R_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_r #(
    `L1D_PARAMS,
    parameter BANK_ID = 0
) (
    clk, rst,
    sram_read_en, sram_read_set,
    r_valid, r_kind, r_seat, r_req, r_fresh_issue, r_mshr_id, r_line_addr, r_maintenance_way, r_maintenance_is_flush, r_snp_inv, r_snp_id,
    r_seat_dependencies,
    s2_refill_install, s2_line_wr, s2_tag_scrub_wr, s2_write_way, s2_write_way_onehot, s2_line_addr,
    s2_live_copy, s2_cacheable, s2_hit, s2_new_byte_sel, s2_keep_byte_sel, s2_store_line_data, s2_install_line_data,
    s2_lines, s2_data_syndrome, s2_data_granule_correctable, s2_data_way_correctable, s2_data_way_uncorrectable, s2_stored_check,
    s2_write_tag, s2_write_tag_check,
    s3_amo_valid, s3_way, s3_line_addr, s3_merged_line,
    s1_valid, s1_kind, s1_seat, s1_req, s1_mshr_id, s1_line_addr, s1_maintenance_way, s1_maintenance_is_flush, s1_snp_inv, s1_snp_id, s1_kill,
    s1_coded_tags, s1_coded_lines, s1_store_byte_en
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SCRUB_CHECK_WIDTH = GRANULES * (DATA_HAMMING_WIDTH + 1);
    localparam STORED_CHECK_WIDTH = WAYS * SCRUB_CHECK_WIDTH;
    localparam WAY_SYNDROME_WIDTH = GRANULES * DATA_HAMMING_WIDTH;
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        sram_read_en;
    input  wire [INDEX_WIDTH-1:0]          sram_read_set;
    input  wire                        r_valid;
    input  wire [1:0]                  r_kind;
    input  wire [SEAT_IDX_WIDTH-1:0]           r_seat;
    input  wire [REQ_WIDTH-1:0]            r_req;
    input  wire                        r_fresh_issue;
    input  wire [MSHR_ID_WIDTH-1:0]        r_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0]      r_line_addr;
    input  wire [WAY_WIDTH-1:0]            r_maintenance_way;
    input  wire                        r_maintenance_is_flush;
    input  wire                        r_snp_inv;
    input  wire [SNP_BUF_IDX_WIDTH-1:0]         r_snp_id;
    input  wire [TRACKER_ENTRIES-1:0]      r_seat_dependencies;
    input  wire                        s2_refill_install;
    input  wire                        s2_line_wr;
    input  wire                        s2_tag_scrub_wr;
    input  wire [WAY_WIDTH-1:0]            s2_write_way;
    input  wire [WAYS-1:0]             s2_write_way_onehot;
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;
    input  wire [GRANULES-1:0]             s2_live_copy;
    input  wire                            s2_cacheable;
    input  wire                            s2_hit;
    input  wire [LINE_BYTES-1:0]           s2_new_byte_sel;
    input  wire [LINE_BYTES-1:0]           s2_keep_byte_sel;
    input  wire [LINE_WIDTH-1:0]           s2_store_line_data;
    input  wire [LINE_WIDTH-1:0]           s2_install_line_data;
    input  wire [WAYS*LINE_WIDTH-1:0]      s2_lines;
    input  wire [WAYS*WAY_SYNDROME_WIDTH-1:0] s2_data_syndrome;
    input  wire [WAYS*GRANULES-1:0]        s2_data_granule_correctable;
    input  wire [WAYS-1:0]                 s2_data_way_correctable;
    input  wire [WAYS-1:0]                 s2_data_way_uncorrectable;
    input  wire [STORED_CHECK_WIDTH-1:0]   s2_stored_check;
    input  wire [TAG_WIDTH-1:0]            s2_write_tag;
    input  wire [TAG_HAMMING_WIDTH:0]      s2_write_tag_check;
    input  wire                        s3_amo_valid;
    input  wire [WAY_WIDTH-1:0]            s3_way;
    input  wire [LINE_ADDR_WIDTH-1:0]      s3_line_addr;
    input  wire [LINE_WIDTH-1:0]           s3_merged_line;
    output reg                         s1_valid;
    output reg  [1:0]                  s1_kind;
    output reg  [SEAT_IDX_WIDTH-1:0]           s1_seat;
    output reg  [REQ_WIDTH-1:0]            s1_req;
    output reg  [MSHR_ID_WIDTH-1:0]        s1_mshr_id;
    output reg  [LINE_ADDR_WIDTH-1:0]      s1_line_addr;
    output reg  [WAY_WIDTH-1:0]            s1_maintenance_way;
    output reg                         s1_maintenance_is_flush;
    output reg                         s1_snp_inv;
    output reg  [SNP_BUF_IDX_WIDTH-1:0]         s1_snp_id;
    output reg                         s1_kill;
    output reg  [WAYS*CODED_TAG_WIDTH-1:0]     s1_coded_tags;
    output reg  [WAYS*CODED_LINE_WIDTH-1:0]     s1_coded_lines;
    output reg  [LINE_BYTES-1:0]           s1_store_byte_en;
    wire [INDEX_WIDTH-1:0] s2_write_set;
    wire [INDEX_WIDTH-1:0] s3_amo_set;
    wire [INDEX_WIDTH-1:0] r_set;
    assign s2_write_set = s2_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    assign s3_amo_set = s3_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    assign r_set  = r_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    wire                   data_wr;
    wire [WAY_WIDTH-1:0]       data_wr_way;
    wire [WAYS-1:0]        data_wr_way_onehot;
    wire [WAYS-1:0]        s3_way_onehot;
    wire [INDEX_WIDTH-1:0]     data_wr_set;
    assign data_wr      = s2_refill_install || s2_line_wr || s3_amo_valid;
    assign data_wr_way  = s3_amo_valid ? s3_way : s2_write_way;
    assign data_wr_way_onehot = s3_amo_valid ? s3_way_onehot : s2_write_way_onehot;
    assign data_wr_set  = s3_amo_valid ? s3_amo_set : s2_write_set;
    reg  [LINE_WIDTH-1:0] new_or_install_line;
    integer shared_byte_idx;
    always @* begin : new_or_install_line_proc
        for (shared_byte_idx = 0; shared_byte_idx < LINE_BYTES; shared_byte_idx = shared_byte_idx + 1) begin
            new_or_install_line[shared_byte_idx*8 +: 8] =
                ({8{s2_new_byte_sel[shared_byte_idx]}}                  & s2_store_line_data[shared_byte_idx*8 +: 8]) |
                ({8{~s2_live_copy[shared_byte_idx / WRITE_DATA_BYTES]}} & s2_install_line_data[shared_byte_idx*8 +: 8]);
        end
    end
    wire [SCRUB_CHECK_WIDTH-1:0] amo_check;
    wire [WAYS*CODED_LINE_WIDTH-1:0] way_write_words;
    genvar write_way_idx;
    generate
        for (write_way_idx = 0; write_way_idx < WAYS; write_way_idx = write_way_idx + 1) begin : g_way_write_word
            l1d_way_write_word #(`L1D_PARAMS_PASS, .WAY_ID(write_way_idx)) u_way_write_word (
                .s3_amo_valid            (s3_amo_valid),
                .s3_merged_line          (s3_merged_line),
                .s3_amo_check            (amo_check),
                .s2_live_copy            (s2_live_copy),
                .s2_cacheable            (s2_cacheable),
                .s2_hit                  (s2_hit),
                .s2_new_or_install_line  (new_or_install_line),
                .s2_keep_byte_sel        (s2_keep_byte_sel),
                .way_line                (s2_lines[write_way_idx*LINE_WIDTH +: LINE_WIDTH]),
                .way_syndrome            (s2_data_syndrome[write_way_idx*WAY_SYNDROME_WIDTH +: WAY_SYNDROME_WIDTH]),
                .way_granule_correctable (s2_data_granule_correctable[write_way_idx*GRANULES +: GRANULES]),
                .way_correctable         (s2_data_way_correctable[write_way_idx]),
                .way_uncorrectable       (s2_data_way_uncorrectable[write_way_idx]),
                .way_stored_check        (s2_stored_check[write_way_idx*SCRUB_CHECK_WIDTH +: SCRUB_CHECK_WIDTH]),
                .write_word              (way_write_words[write_way_idx*CODED_LINE_WIDTH +: CODED_LINE_WIDTH])
            );
        end
    endgenerate
    wire                   tag_wr;
    wire [WAYS-1:0]        tag_wr_way_onehot;
    wire [TAG_ECC_WIDTH-1:0]   tag_wr_check;
    wire [CODED_TAG_WIDTH-1:0]     tag_wr_word;
    assign tag_wr = s2_refill_install || s2_tag_scrub_wr;
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_write_way_decode
            wire [WAY_WIDTH-1:0] write_way_number;
            assign write_way_number  = way_idx;
            assign s3_way_onehot[way_idx] = (s3_way == write_way_number);
            assign tag_wr_way_onehot[way_idx]        = tag_wr && s2_write_way_onehot[way_idx];
        end
    endgenerate
    generate
        if (HAS_ECC != 0) begin : g_ecc_enc
            genvar encode_granule_idx;
            for (encode_granule_idx = 0; encode_granule_idx < GRANULES; encode_granule_idx = encode_granule_idx + 1) begin : g_encode_granule
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_amo_ecc_enc (
                    .data  (s3_merged_line[encode_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .check_bits (amo_check[encode_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH])
                );
            end
            assign tag_wr_check = s2_write_tag_check[TAG_ECC_WIDTH-1:0];
            assign tag_wr_word  = {tag_wr_check, s2_write_tag};
        end else begin : g_no_ecc_enc
            assign amo_check   = {SCRUB_CHECK_WIDTH{1'b0}};
            assign tag_wr_word = s2_write_tag;
        end
    endgenerate
    wire [WAYS*CODED_TAG_WIDTH-1:0] r_coded_tags;
    l1d_tag_array #(.SETS(SETS), .WAYS(WAYS), .CODED_TAG_WIDTH(CODED_TAG_WIDTH), .INDEX_WIDTH(INDEX_WIDTH)) u_tag_array (
        .clk              (clk),
        .read_enable      (sram_read_en),
        .read_set_index   (sram_read_set),
        .way_write_enable (tag_wr_way_onehot),
        .write_set_index  (s2_write_set),
        .write_word       (tag_wr_word),
        .read_words_flat  (r_coded_tags)
    );
    wire [WAYS*CODED_LINE_WIDTH-1:0] r_coded_lines;
    l1d_data_array #(.SETS(SETS), .WAYS(WAYS), .CODED_LINE_WIDTH(CODED_LINE_WIDTH), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH)) u_data_array (
        .clk               (clk),
        .read_enable       (sram_read_en),
        .read_set_index    (sram_read_set),
        .write_enable      (data_wr),
        .write_way         (data_wr_way),
        .write_way_onehot  (data_wr_way_onehot),
        .write_set_index   (data_wr_set),
        .write_words_flat  (way_write_words),
        .read_words_flat   (r_coded_lines)
    );
    wire r_lsu;
    wire r_fresh_cpu;
    assign r_lsu       = r_valid && (r_kind == KIND_LSU);
    assign r_fresh_cpu = r_lsu && r_fresh_issue && !r_req[REQ_PF_BIT];
    reg                last_write_valid_q;
    reg  [INDEX_WIDTH-1:0] last_write_set_q;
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
    wire [OFFSET_WIDTH-1:0]      r_byte_offset;
    wire [ACCESS_SIZE_WIDTH-1:0] r_access_size;
    wire                         r_whole_line;
    reg  [OFFSET_WIDTH:0]        r_access_bytes;
    reg  [OFFSET_WIDTH:0]        r_access_end_byte;
    reg  [LINE_BYTES-1:0]        r_store_byte_en;
    integer                      byte_en_idx;
    assign r_byte_offset = r_req[REQ_ADDR_LSB +: OFFSET_WIDTH];
    assign r_access_size = r_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign r_whole_line  = r_req[REQ_WHOLE_LINE_BIT];
    always @* begin : store_byte_en_proc
        r_access_bytes    = {{OFFSET_WIDTH{1'b0}}, 1'b1} << r_access_size;
        r_access_end_byte = {1'b0, r_byte_offset} + r_access_bytes;
        for (byte_en_idx = 0; byte_en_idx < LINE_BYTES; byte_en_idx = byte_en_idx + 1)
            r_store_byte_en[byte_en_idx] = r_whole_line || ((byte_en_idx >= r_byte_offset) && (byte_en_idx[OFFSET_WIDTH:0] < r_access_end_byte));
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
