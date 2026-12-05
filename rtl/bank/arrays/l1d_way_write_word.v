`ifndef L1D_WAY_WRITE_WORD_V
`define L1D_WAY_WRITE_WORD_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_way_write_word #(
    `L1D_PARAMS,
    parameter WAY_ID = 0
) (
    s3_amo_valid, s3_merged_line, s3_amo_check,
    s2_live_copy, s2_cacheable, s2_hit,
    s2_new_or_install_line, s2_keep_byte_sel,
    way_line, way_syndrome, way_granule_correctable, way_correctable, way_uncorrectable, way_stored_check,
    write_word
);
    `include "l1d_fields.vh"
    localparam SCRUB_CHECK_WIDTH = GRANULES * (DATA_HAMMING_WIDTH + 1);
    localparam WAY_SYNDROME_WIDTH = GRANULES * DATA_HAMMING_WIDTH;
    function integer find_data_bit_position;
        input integer data_bit_idx;
        integer candidate_position;
        integer data_positions_seen;
        integer candidate_is_power_of_two;
        integer power_idx;
        begin
            find_data_bit_position = 0;
            data_positions_seen    = 0;
            for (candidate_position = 1; candidate_position <= GRANULE_DATA_WIDTH + DATA_HAMMING_WIDTH; candidate_position = candidate_position + 1) begin
                candidate_is_power_of_two = 0;
                for (power_idx = 0; power_idx <= DATA_HAMMING_WIDTH; power_idx = power_idx + 1)
                    if (candidate_position == (1 << power_idx)) candidate_is_power_of_two = 1;
                if (candidate_is_power_of_two == 0) begin
                    if (data_positions_seen == data_bit_idx) find_data_bit_position = candidate_position;
                    data_positions_seen = data_positions_seen + 1;
                end
            end
        end
    endfunction
    function [(1 << DATA_HAMMING_WIDTH)-1:0] build_data_position_mask;
        input integer unused_input;
        integer data_bit_idx;
        begin
            build_data_position_mask = {(1 << DATA_HAMMING_WIDTH){1'b0}};
            for (data_bit_idx = 0; data_bit_idx < GRANULE_DATA_WIDTH; data_bit_idx = data_bit_idx + 1)
                build_data_position_mask[find_data_bit_position(data_bit_idx)] = 1'b1;
        end
    endfunction
    localparam [(1 << DATA_HAMMING_WIDTH)-1:0] DATA_POSITION_MASK = build_data_position_mask(0);
    input  wire                          s3_amo_valid;
    input  wire [LINE_WIDTH-1:0]         s3_merged_line;
    input  wire [SCRUB_CHECK_WIDTH-1:0]  s3_amo_check;
    input  wire [GRANULES-1:0]           s2_live_copy;
    input  wire                          s2_cacheable;
    input  wire                          s2_hit;
    input  wire [LINE_WIDTH-1:0]         s2_new_or_install_line;
    input  wire [LINE_BYTES-1:0]         s2_keep_byte_sel;
    input  wire [LINE_WIDTH-1:0]         way_line;
    input  wire [WAY_SYNDROME_WIDTH-1:0] way_syndrome;
    input  wire [GRANULES-1:0]           way_granule_correctable;
    input  wire                          way_correctable;
    input  wire                          way_uncorrectable;
    input  wire [SCRUB_CHECK_WIDTH-1:0]  way_stored_check;
    output wire [CODED_LINE_WIDTH-1:0]   write_word;
    wire                 way_scrub;
    wire [GRANULES-1:0]  scrub_granule_sel;
    wire [GRANULES-1:0]  store_or_refill_granule_sel;
    assign way_scrub                   = s2_cacheable & s2_hit & way_correctable & ~way_uncorrectable;
    assign scrub_granule_sel           = {GRANULES{~s3_amo_valid & way_scrub}} &  s2_live_copy;
    assign store_or_refill_granule_sel = {GRANULES{~s3_amo_valid}} & ~(s2_live_copy & {GRANULES{way_scrub}});
    reg  [LINE_WIDTH-1:0] store_or_refill_line;
    integer store_byte_idx;
    always @* begin : store_or_refill_line_proc
        for (store_byte_idx = 0; store_byte_idx < LINE_BYTES; store_byte_idx = store_byte_idx + 1) begin
            store_or_refill_line[store_byte_idx*8 +: 8] = s2_new_or_install_line[store_byte_idx*8 +: 8] |
                ({8{s2_keep_byte_sel[store_byte_idx]}} & way_line[store_byte_idx*8 +: 8]);
        end
    end
    wire [LINE_WIDTH-1:0] scrub_line;
    wire [LINE_WIDTH-1:0] write_line;
    genvar write_granule_idx;
    generate
        for (write_granule_idx = 0; write_granule_idx < GRANULES; write_granule_idx = write_granule_idx + 1) begin : g_write_line
            assign write_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] =
                   ({GRANULE_DATA_WIDTH{s3_amo_valid}}                                   & s3_merged_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]) |
                   ({GRANULE_DATA_WIDTH{scrub_granule_sel[write_granule_idx]}}           & scrub_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH])     |
                   ({GRANULE_DATA_WIDTH{store_or_refill_granule_sel[write_granule_idx]}} & store_or_refill_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]);
        end
    endgenerate
    generate
        if (HAS_ECC != 0) begin : g_ecc
            genvar check_granule_idx;
            wire [LINE_ECC_WIDTH-1:0] write_check;
            for (check_granule_idx = 0; check_granule_idx < GRANULES; check_granule_idx = check_granule_idx + 1) begin : g_check_granule
                wire [DATA_HAMMING_WIDTH-1:0] granule_syndrome;
                wire                          granule_flips_data;
                wire [DATA_ECC_WIDTH-1:0]     granule_check_delta;
                wire [DATA_ECC_WIDTH-1:0]     scrub_check;
                wire [DATA_ECC_WIDTH-1:0]     store_or_refill_check;
                assign granule_syndrome = way_syndrome[check_granule_idx*DATA_HAMMING_WIDTH +: DATA_HAMMING_WIDTH];
                l1d_ecc_fix #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_scrub_ecc_fix (
                    .data       (way_line[check_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .syndrome   (granule_syndrome),
                    .fix_enable (way_granule_correctable[check_granule_idx]),
                    .fixed_data (scrub_line[check_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH])
                );
                assign granule_flips_data  = way_granule_correctable[check_granule_idx] & DATA_POSITION_MASK[granule_syndrome];
                assign granule_check_delta = {way_granule_correctable[check_granule_idx] ^ (^granule_syndrome), granule_syndrome};
                assign scrub_check = way_stored_check[check_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] ^
                                     ({DATA_ECC_WIDTH{~granule_flips_data}} & granule_check_delta);
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_store_or_refill_ecc_enc (
                    .data       (store_or_refill_line[check_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .check_bits (store_or_refill_check)
                );
                assign write_check[check_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] =
                       ({DATA_ECC_WIDTH{s3_amo_valid}}                                   & s3_amo_check[check_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH]) |
                       ({DATA_ECC_WIDTH{scrub_granule_sel[check_granule_idx]}}           & scrub_check) |
                       ({DATA_ECC_WIDTH{store_or_refill_granule_sel[check_granule_idx]}} & store_or_refill_check);
            end
            assign write_word = {write_check, write_line};
        end else begin : g_no_ecc
            assign scrub_line = way_line;
            assign write_word = write_line;
        end
    endgenerate
endmodule
`default_nettype wire
`endif
