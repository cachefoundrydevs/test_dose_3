`ifndef L1D_L2_PORT_V
`define L1D_L2_PORT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_l2_port #(
    parameter BANK_ID              = 0
) (
    clk, rst,
    bank_read_req_valid, bank_read_req_ready, bank_read_req_addr, bank_read_req_burst_len, bank_read_req_size,
    bank_read_req_sub_id, bank_read_req_non_cacheable, bank_read_req_unique,
    bank_read_data_valid, bank_read_data_sub_id, bank_read_data_non_cacheable, bank_read_data, bank_read_data_last,
    bank_read_data_error, bank_read_data_shared, bank_read_data_dirty,
    bank_write_req_valid, bank_write_req_ready, bank_write_req_addr, bank_write_req_burst_len, bank_write_req_size,
    bank_write_req_sub_id, bank_write_req_non_cacheable, bank_write_req_data, bank_write_req_strobe,
    bank_write_rsp_valid, bank_write_rsp_sub_id, bank_write_rsp_non_cacheable, bank_write_rsp_error,
    bank_refill_handover_busy,
    l2_error_pulse,
    l1_dcache_req_valid, s0_dcache_req_ready, l1_dcache_req, l1_dcache_req_nc, l1_dcache_req_mask,
    l1d_rsp_valid, l1d_rsp_ready, l1d_rsp_data, l1d_rsp_err
);
    `include "l1d_encodings.vh"
    input  wire                          clk;
    input  wire                          rst;
    input  wire                          bank_read_req_valid;
    output wire                          bank_read_req_ready;
    input  wire [63:0]     bank_read_req_addr;
    input  wire [7:0]    bank_read_req_burst_len;
    input  wire [2:0]      bank_read_req_size;
    input  wire [2:0]   bank_read_req_sub_id;
    input  wire                          bank_read_req_non_cacheable;
    input  wire                          bank_read_req_unique;
    output wire                          bank_read_data_valid;
    output wire [2:0]   bank_read_data_sub_id;
    output wire                          bank_read_data_non_cacheable;
    output wire [127:0]     bank_read_data;
    output wire                          bank_read_data_last;
    output wire                          bank_read_data_error;
    output wire                          bank_read_data_shared;
    output wire                          bank_read_data_dirty;
    input  wire                          bank_write_req_valid;
    output wire                          bank_write_req_ready;
    input  wire [63:0]     bank_write_req_addr;
    input  wire [7:0]    bank_write_req_burst_len;
    input  wire [2:0]      bank_write_req_size;
    input  wire [2:0]   bank_write_req_sub_id;
    input  wire                          bank_write_req_non_cacheable;
    input  wire [511:0]         bank_write_req_data;
    input  wire [15:0]   bank_write_req_strobe;
    output wire                          bank_write_rsp_valid;
    output wire [2:0]   bank_write_rsp_sub_id;
    output wire                          bank_write_rsp_non_cacheable;
    output wire                          bank_write_rsp_error;
    output wire                          bank_refill_handover_busy;
    output wire                          l2_error_pulse;
    output wire                          l1_dcache_req_valid;
    input  wire                          s0_dcache_req_ready;
    output wire [587:0]   l1_dcache_req;
    output wire                          l1_dcache_req_nc;
    output wire [63:0]         l1_dcache_req_mask;
    input  wire                          l1d_rsp_valid;
    output wire                          l1d_rsp_ready;
    input  wire [521:0]   l1d_rsp_data;
    input  wire                          l1d_rsp_err;
    wire                          any_req;
    wire                          pick_write;
    wire                          req_take;
    reg                           last_was_write_q;
    wire                          take_if_requested;
    wire                          take_if_l2_id_free;
    wire                          read_turn;
    wire                          write_turn;
    reg  [63:0]         l2_id_busy_q;
    wire [63:0]         l2_id_free;
    wire [63:0]         read_nc_mask;
    wire [63:0]         write_nc_mask;
    wire [511:0]         write_nc_line;
    wire [5:0]       read_offset;
    wire [1:0]     write_beat;
    wire [645:0]    read_candidate;
    wire [645:0]    write_candidate;
    wire [645:0]    sel_candidate;
    wire [63:0]     sel_addr;
    wire                          sel_nc;
    wire                          sel_unique;
    wire                          sel_dirty;
    wire [2:0]   sel_sub_id;
    wire [1:0]     sel_beat;
    wire [63:0]         sel_mask;
    wire [511:0]         sel_data;
    wire [587:0]   sel_packet;
    wire [63:0] sel_packet_addr;
    wire [6:0]        sel_route;
    reg                           req_valid_q;
    reg  [587:0]   req_packet_q;
    reg                           req_nc_q;
    reg  [63:0]         req_mask_q;
    reg  [6:0]        route_table [0:63];
    wire [5:0]        rsp_l2_id;
    wire [6:0]        rsp_route;
    wire                          rsp_take;
    reg                           answer_valid_q;
    reg                           answer_is_write_q;
    reg                           answer_nc_q;
    reg                           answer_shared_q;
    reg                           answer_dirty_q;
    wire                          rsp_granted_dirty;
    reg  [2:0]   answer_sub_id_q;
    reg                           answer_err_q;
    reg  [511:0]         answer_line_q;
    reg  [1:0]     answer_beat_q;
    reg  [1:0]     answer_end_beat_q;
    wire                          answer_last;
    wire                          rsp_ready;
    reg                           error_pulse_q;
    wire [63:0]         rsp_l2_id_onehot;
    wire [447:0] route_columns;
    wire [127:0] route_start_columns;
    wire [127:0] route_end_columns;
    wire [63:0]         route_line_read_column;
    wire [1:0]     rsp_start_beat;
    wire [1:0]     rsp_end_beat;
    wire                          rsp_line_read;
    wire [15:0]        l2_id_quads_below_free;
    wire [3:0]       l2_id_block_free;
    wire [3:0]       l2_id_blocks_below_free;
    wire [63:0]         l2_id_bits_below_free;
    wire [63:0]         l2_id_take_onehot;
    reg  [15:0]        l2_id_quad_free_q;
    wire [15:0]        l2_id_quad_take;
    wire [15:0]        l2_id_quad_two_free;
    wire [15:0]        l2_id_quad_clear;
    wire [15:0]        l2_id_quad_free_next;
    wire [63:0]         l2_id_in_quad_first;
    wire [31:0]  l2_id_quad_place;
    wire [15:0]        l2_id_quad_first_in_block;
    wire [7:0] l2_id_block_place;
    wire [7:0] l2_id_block_quad;
    wire [3:0]       l2_id_block_first;
    wire [5:0]        l2_id_new;
    integer                       route_entry_idx;
    genvar                        mask_idx;
    genvar                        size_idx;
    genvar                        beat_idx;
    genvar                        l2_id_idx;
    genvar                        place_idx;
    genvar                        route_bit_idx;
    genvar                        beat_bit_idx;
    genvar                        quad_idx;
    genvar                        block_idx;
    genvar                        digit_bit_idx;
    assign l2_id_free = ~l2_id_busy_q;
    generate
        for (quad_idx = 0; quad_idx < 16; quad_idx = quad_idx + 1) begin : g_l2_id_quad
            if ((quad_idx % 4) == 0) begin : g_block_first
                assign l2_id_quads_below_free[quad_idx] = 1'b0;
            end else begin : g_block_rest
                assign l2_id_quads_below_free[quad_idx] =
                    |l2_id_quad_free_q[quad_idx - (quad_idx % 4) +: (quad_idx % 4)];
            end
            assign l2_id_quad_first_in_block[quad_idx] = l2_id_quad_free_q[quad_idx] & ~l2_id_quads_below_free[quad_idx];
            assign l2_id_quad_take[quad_idx] = take_if_l2_id_free & l2_id_quad_first_in_block[quad_idx]
                                             & ~l2_id_blocks_below_free[quad_idx / 4];
            assign l2_id_quad_two_free[quad_idx] = |(l2_id_free[quad_idx*4 +: 4]
                                                 & l2_id_bits_below_free[quad_idx*4 +: 4]);
            assign l2_id_quad_clear[quad_idx] = rsp_take & (rsp_l2_id[5:2] == quad_idx);
            assign l2_id_quad_free_next[quad_idx] = l2_id_quad_clear[quad_idx]
                                                  | l2_id_quad_two_free[quad_idx]
                                                  | (l2_id_quad_free_q[quad_idx] & ~l2_id_quad_take[quad_idx]);
        end
        for (block_idx = 0; block_idx < 4; block_idx = block_idx + 1) begin : g_l2_id_block
            assign l2_id_block_free[block_idx] = |l2_id_quad_free_q[block_idx*4 +: 4];
            if (block_idx == 0) begin : g_lowest_block
                assign l2_id_blocks_below_free[block_idx] = 1'b0;
            end else begin : g_upper_block
                assign l2_id_blocks_below_free[block_idx] = |l2_id_block_free[block_idx-1:0];
            end
            assign l2_id_block_first[block_idx] = l2_id_block_free[block_idx] & ~l2_id_blocks_below_free[block_idx];
        end
        for (l2_id_idx = 0; l2_id_idx < 64; l2_id_idx = l2_id_idx + 1) begin : g_l2_id_onehot
            if ((l2_id_idx % 4) == 0) begin : g_quad_first
                assign l2_id_bits_below_free[l2_id_idx] = 1'b0;
            end else begin : g_quad_rest
                assign l2_id_bits_below_free[l2_id_idx] =
                    |l2_id_free[l2_id_idx - (l2_id_idx % 4) +: (l2_id_idx % 4)];
            end
            assign l2_id_in_quad_first[l2_id_idx] = l2_id_free[l2_id_idx] & ~l2_id_bits_below_free[l2_id_idx];
            assign l2_id_take_onehot[l2_id_idx] = l2_id_quad_take[l2_id_idx / 4] & l2_id_in_quad_first[l2_id_idx];
        end
        for (quad_idx = 0; quad_idx < 16; quad_idx = quad_idx + 1) begin : g_quad_place
            for (digit_bit_idx = 0; digit_bit_idx < 2; digit_bit_idx = digit_bit_idx + 1) begin : g_quad_place_bit
                wire [3:0] place_terms;
                for (place_idx = 0; place_idx < 4; place_idx = place_idx + 1) begin : g_quad_place_term
                    if (((place_idx >> digit_bit_idx) & 1) != 0) begin : g_place_set
                        assign place_terms[place_idx] = l2_id_in_quad_first[quad_idx*4 + place_idx];
                    end else begin : g_place_clear
                        assign place_terms[place_idx] = 1'b0;
                    end
                end
                assign l2_id_quad_place[quad_idx*2 + digit_bit_idx] = |place_terms;
            end
        end
        for (block_idx = 0; block_idx < 4; block_idx = block_idx + 1) begin : g_block_digits
            for (digit_bit_idx = 0; digit_bit_idx < 2; digit_bit_idx = digit_bit_idx + 1) begin : g_block_digit_bit
                wire [3:0] place_terms;
                wire [3:0] quad_terms;
                for (place_idx = 0; place_idx < 4; place_idx = place_idx + 1) begin : g_block_digit_term
                    assign place_terms[place_idx] = l2_id_quad_first_in_block[block_idx*4 + place_idx]
                                                  & l2_id_quad_place[(block_idx*4 + place_idx)*2 + digit_bit_idx];
                    if (((place_idx >> digit_bit_idx) & 1) != 0) begin : g_quad_set
                        assign quad_terms[place_idx] = l2_id_quad_first_in_block[block_idx*4 + place_idx];
                    end else begin : g_quad_clear
                        assign quad_terms[place_idx] = 1'b0;
                    end
                end
                assign l2_id_block_place[block_idx*2 + digit_bit_idx] = |place_terms;
                assign l2_id_block_quad[block_idx*2 + digit_bit_idx]  = |quad_terms;
            end
        end
        for (digit_bit_idx = 0; digit_bit_idx < 2; digit_bit_idx = digit_bit_idx + 1) begin : g_l2_id_digit
            wire [3:0] place_terms;
            wire [3:0] quad_terms;
            wire [3:0] block_terms;
            for (block_idx = 0; block_idx < 4; block_idx = block_idx + 1) begin : g_l2_id_digit_term
                assign place_terms[block_idx] = l2_id_block_first[block_idx] & l2_id_block_place[block_idx*2 + digit_bit_idx];
                assign quad_terms[block_idx]  = l2_id_block_first[block_idx] & l2_id_block_quad[block_idx*2 + digit_bit_idx];
                if (((block_idx >> digit_bit_idx) & 1) != 0) begin : g_block_set
                    assign block_terms[block_idx] = l2_id_block_first[block_idx];
                end else begin : g_block_clear
                    assign block_terms[block_idx] = 1'b0;
                end
            end
            assign l2_id_new[digit_bit_idx]                         = |place_terms;
            assign l2_id_new[2 + digit_bit_idx]  = |quad_terms;
            assign l2_id_new[4 + digit_bit_idx] = |block_terms;
        end
    endgenerate
    assign any_req    = bank_read_req_valid | bank_write_req_valid;
    assign pick_write = bank_write_req_valid & (~bank_read_req_valid | ~last_was_write_q);
    assign req_take   = take_if_requested & any_req;
    assign take_if_requested  = ~req_valid_q & (|l2_id_block_free);
    assign take_if_l2_id_free = ~req_valid_q & any_req;
    assign read_turn          = ~bank_write_req_valid | last_was_write_q;
    assign write_turn         = ~bank_read_req_valid | ~last_was_write_q;
    assign bank_read_req_ready  = bank_read_req_valid  & take_if_requested & read_turn;
    assign bank_write_req_ready = bank_write_req_valid & take_if_requested & write_turn;
    always @(posedge clk) begin : read_write_turn_proc
        if (rst) begin
            last_was_write_q <= 1'b0;
        end else if (req_take) begin
            last_was_write_q <= pick_write;
        end
    end
    assign read_offset = bank_read_req_addr[5:0];
    assign write_beat  = (4 > 1) ? bank_write_req_addr[4 +: 2]
                                         : {2{1'b0}};
    generate
        for (mask_idx = 0; mask_idx < 64; mask_idx = mask_idx + 1) begin : g_read_nc_mask
            wire [7:0] ends_after;
            for (size_idx = 0; size_idx < 8; size_idx = size_idx + 1) begin : g_size_code
                if (mask_idx + 1 <= (1 << size_idx)) begin : g_always_inside
                    assign ends_after[size_idx] = 1'b1;
                end else begin : g_compare
                    assign ends_after[size_idx] = (read_offset >= mask_idx + 1 - (1 << size_idx));
                end
            end
            assign read_nc_mask[mask_idx] = (read_offset <= mask_idx) & ends_after[bank_read_req_size];
        end
        for (beat_idx = 0; beat_idx < 4; beat_idx = beat_idx + 1) begin : g_write_beat
            assign write_nc_line[beat_idx*128 +: 128] =
                (write_beat == beat_idx) ? bank_write_req_data[127:0] : {128{1'b0}};
            assign write_nc_mask[beat_idx*16 +: 16] =
                (write_beat == beat_idx) ? bank_write_req_strobe : {16{1'b0}};
        end
    endgenerate
    assign read_candidate[0 +: 64]     = bank_read_req_addr;
    assign read_candidate[64 +: 3] = bank_read_req_sub_id;
    assign read_candidate[67]                         = bank_read_req_non_cacheable;
    assign read_candidate[68]                     = ~bank_read_req_non_cacheable & bank_read_req_unique;
    assign read_candidate[69]                      = 1'b0;
    assign read_candidate[70 +: 64]         =
        bank_read_req_non_cacheable ? read_nc_mask : {64{1'b1}};
    assign read_candidate[134 +: 512]         = {512{1'b0}};
    assign write_candidate[0 +: 64]     = bank_write_req_addr;
    assign write_candidate[64 +: 3] = bank_write_req_sub_id;
    assign write_candidate[67]                         = bank_write_req_non_cacheable;
    assign write_candidate[68]                     = 1'b0;
    assign write_candidate[69]                      = ~bank_write_req_non_cacheable;
    assign write_candidate[70 +: 64]         =
        bank_write_req_non_cacheable ? write_nc_mask : {64{1'b1}};
    assign write_candidate[134 +: 512]         =
        bank_write_req_non_cacheable ? write_nc_line : bank_write_req_data;
    assign sel_candidate = pick_write ? write_candidate : read_candidate;
    assign sel_addr   = sel_candidate[0 +: 64];
    assign sel_nc     = sel_candidate[67];
    assign sel_unique = sel_candidate[68];
    assign sel_dirty  = sel_candidate[69];
    assign sel_sub_id = sel_candidate[64 +: 3];
    assign sel_beat   = (4 > 1) ? sel_addr[4 +: 2] : {2{1'b0}};
    assign sel_mask   = sel_candidate[70 +: 64];
    assign sel_data   = sel_candidate[134 +: 512];
    assign sel_packet_addr = {{8{1'b0}}, sel_addr[55:0]};
    assign sel_packet = {sel_packet_addr,
                         pick_write,
                         2'd1,
                         l2_id_new,
                         sel_data,
                         1'b0,
                         sel_dirty,
                         sel_unique};
    assign sel_route = {pick_write, sel_nc, sel_sub_id, sel_beat};
    always @(posedge clk) begin : req_valid_proc
        if (rst) begin
            req_valid_q <= 1'b0;
        end else if (req_take) begin
            req_valid_q <= 1'b1;
        end else if (req_valid_q && s0_dcache_req_ready) begin
            req_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : req_packet_proc
        if (req_take) begin
            req_packet_q <= sel_packet;
            req_nc_q     <= sel_nc;
            req_mask_q   <= sel_mask;
        end
    end
    always @(posedge clk) begin : route_write_proc
        for (route_entry_idx = 0; route_entry_idx < 64; route_entry_idx = route_entry_idx + 1) begin
            if (l2_id_take_onehot[route_entry_idx]) begin
                route_table[route_entry_idx] <= sel_route;
            end
        end
    end
    always @(posedge clk) begin : l2_id_busy_proc
        if (rst) begin
            l2_id_busy_q <= {64{1'b0}};
        end else begin
            l2_id_busy_q <= (l2_id_busy_q | l2_id_take_onehot)
                          & ~({64{rsp_take}} & rsp_l2_id_onehot);
        end
    end
    always @(posedge clk) begin : l2_id_quad_free_proc
        if (rst) begin
            l2_id_quad_free_q <= {16{1'b1}};
        end else begin
            l2_id_quad_free_q <= l2_id_quad_free_next;
        end
    end
    assign l1_dcache_req_valid = req_valid_q;
    assign l1_dcache_req       = req_packet_q;
    assign l1_dcache_req_nc    = req_nc_q;
    assign l1_dcache_req_mask  = req_mask_q;
    assign rsp_l2_id = l1d_rsp_data[514 +: 6];
    assign rsp_granted_dirty = l1d_rsp_data[0] & ~l1d_rsp_data[1];
    generate
        for (l2_id_idx = 0; l2_id_idx < 64; l2_id_idx = l2_id_idx + 1) begin : g_route_entry
            assign rsp_l2_id_onehot[l2_id_idx] = (rsp_l2_id == l2_id_idx);
            for (route_bit_idx = 0; route_bit_idx < 7; route_bit_idx = route_bit_idx + 1) begin : g_route_column
                assign route_columns[route_bit_idx*64 + l2_id_idx] = route_table[l2_id_idx][route_bit_idx];
            end
            for (beat_bit_idx = 0; beat_bit_idx < 2; beat_bit_idx = beat_bit_idx + 1) begin : g_beat_column
                assign route_start_columns[beat_bit_idx*64 + l2_id_idx] =
                    route_table[l2_id_idx][5] & route_table[l2_id_idx][beat_bit_idx];
                assign route_end_columns[beat_bit_idx*64 + l2_id_idx] =
                    route_table[l2_id_idx][5] ? route_table[l2_id_idx][beat_bit_idx] : 1'b1;
            end
            assign route_line_read_column[l2_id_idx] =
                ~route_table[l2_id_idx][6] & ~route_table[l2_id_idx][5];
        end
        for (route_bit_idx = 0; route_bit_idx < 7; route_bit_idx = route_bit_idx + 1) begin : g_route_read
            assign rsp_route[route_bit_idx] = |(rsp_l2_id_onehot & route_columns[route_bit_idx*64 +: 64]);
        end
        for (beat_bit_idx = 0; beat_bit_idx < 2; beat_bit_idx = beat_bit_idx + 1) begin : g_beat_read
            assign rsp_start_beat[beat_bit_idx] = |(rsp_l2_id_onehot & route_start_columns[beat_bit_idx*64 +: 64]);
            assign rsp_end_beat[beat_bit_idx]   = |(rsp_l2_id_onehot & route_end_columns[beat_bit_idx*64 +: 64]);
        end
    endgenerate
    assign rsp_line_read = |(rsp_l2_id_onehot & route_line_read_column);
    assign answer_last = answer_valid_q & (answer_is_write_q | (answer_beat_q == answer_end_beat_q));
    assign rsp_ready   = ~answer_valid_q | answer_last;
    assign rsp_take    = l1d_rsp_valid & rsp_ready;
    always @(posedge clk) begin : answer_control_proc
        if (rst) begin
            answer_valid_q <= 1'b0;
            error_pulse_q  <= 1'b0;
        end else begin
            error_pulse_q <= rsp_take & l1d_rsp_err;
            if (rsp_take) begin
                answer_valid_q <= 1'b1;
            end else if (answer_last) begin
                answer_valid_q <= 1'b0;
            end
        end
    end
    always @(posedge clk) begin : answer_data_proc
        if (rsp_take) begin
            answer_is_write_q <= rsp_route[6];
            answer_nc_q       <= rsp_route[5];
            answer_shared_q   <= rsp_line_read & l1d_rsp_data[1];
            answer_dirty_q    <= rsp_line_read & rsp_granted_dirty;
            answer_sub_id_q   <= rsp_route[2 +: 3];
            answer_err_q      <= l1d_rsp_err;
            answer_line_q     <= l1d_rsp_data[2 +: 512];
            answer_beat_q     <= rsp_start_beat;
            answer_end_beat_q <= rsp_end_beat;
        end else if (answer_valid_q && !answer_last) begin
            answer_beat_q <= answer_beat_q + 1'b1;
        end
    end
    assign bank_read_data_valid         = answer_valid_q & ~answer_is_write_q;
    assign bank_write_rsp_valid         = answer_valid_q &  answer_is_write_q;
    assign bank_refill_handover_busy    = answer_valid_q & ~answer_is_write_q & ~answer_nc_q;
    assign bank_read_data_sub_id        = answer_sub_id_q;
    assign bank_read_data_non_cacheable = answer_nc_q;
    assign bank_read_data               = answer_line_q[answer_beat_q*128 +: 128];
    assign bank_read_data_last          = (answer_beat_q == answer_end_beat_q);
    assign bank_read_data_error         = answer_err_q;
    assign bank_read_data_shared        = answer_shared_q;
    assign bank_read_data_dirty         = answer_dirty_q;
    assign bank_write_rsp_sub_id        = answer_sub_id_q;
    assign bank_write_rsp_non_cacheable = answer_nc_q;
    assign bank_write_rsp_error         = answer_err_q;
    assign l1d_rsp_ready                = rsp_ready;
    assign l2_error_pulse               = error_pulse_q;
endmodule
`default_nettype wire
`endif
