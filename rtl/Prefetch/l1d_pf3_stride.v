`ifndef L1D_PF3_STRIDE_V
`define L1D_PF3_STRIDE_V
`default_nettype none
module l1d_pf3_stride #(
    parameter BANKS         = 4,
    parameter PC_WIDTH       = 64,
    parameter ADDR_WIDTH     = 64,
    parameter PHYSICAL_ADDR_WIDTH       = 56,
    parameter LINE_BYTES = 64,
    parameter PAGE_BYTES = 4096,
    parameter TABLE_SETS   = 16,
    parameter TABLE_WAYS   = 4,
    parameter PC_TAG_WIDTH      = 12,
    parameter PC_LSB     = 1,
    parameter PF_DISTANCE       = 2,
    parameter FILTER_DEPTH = 4,
    parameter PAGE_HASH_WIDTH       = 10,
    parameter EVENT_COPIES  = 16,
    parameter FILTER_COPIES  = 8,
    parameter PICK_COPIES = 8,
    parameter FOLD_COPIES = 4
) (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire                      clear,
    input  wire [BANKS-1:0]             train_valid,
    input  wire [BANKS-1:0]             train_no_train,
    input  wire [BANKS-1:0]             train_is_store,
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc,
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,
    input  wire [BANKS*($clog2(PAGE_BYTES)+2)-1:0] train_triple_offset,
    output wire                      candidate_valid,
    output wire [BANKS:0]               candidate_valid_copies,
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_addr,
    output reg  [BANKS-1:0]             candidate_bank_onehot,
    output wire                      candidate_unique
);
    localparam NUM_SETS       = TABLE_SETS;
    localparam NUM_WAYS       = TABLE_WAYS;
    localparam TABLE_ENTRIES  = NUM_SETS * NUM_WAYS;
    localparam SET_IDX_WIDTH    = $clog2(NUM_SETS);
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);
    localparam PAGE_OFFSET_WIDTH   = $clog2(PAGE_BYTES);
    localparam LINE_IN_PAGE_WIDTH    = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;
    localparam PAGE_NUMBER_WIDTH    = PHYSICAL_ADDR_WIDTH - PAGE_OFFSET_WIDTH;
    localparam ADDR_PAD_WIDTH    = ADDR_WIDTH - PHYSICAL_ADDR_WIDTH;
    localparam TRIPLE_OFFSET_WIDTH    = PAGE_OFFSET_WIDTH + 2;
    localparam TAG_FOLD_LSB = PC_LSB + SET_IDX_WIDTH;
    localparam TAG_FOLD_WIDTH   = PC_WIDTH - TAG_FOLD_LSB;
    localparam BANK_WIDTH   = $clog2(BANKS);
    localparam SETS_PER_EVENT_COPY      = NUM_SETS / EVENT_COPIES;
    localparam NUM_FILTER_COPIES     = FILTER_COPIES;
    localparam EVENTS_PER_PICK_COPY      = EVENT_COPIES / PICK_COPIES;
    localparam NUM_CANDIDATE_VALID_COPIES     = NUM_FILTER_COPIES + BANKS + 3;
    localparam SETS_PER_FILTER_COPY      = NUM_SETS / NUM_FILTER_COPIES;
    localparam SETS_PER_GROUP      = 4;
    localparam NUM_GROUPS       = NUM_SETS / SETS_PER_GROUP;
    localparam SETS_PER_FOLD_COPY      = NUM_SETS / FOLD_COPIES;
    localparam EVENT_WIDTH     = PC_TAG_WIDTH + 1 + PAGE_OFFSET_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH;
    localparam FILTER_LINE_WIDTH     = FILTER_DEPTH * LINE_IN_PAGE_WIDTH;
    localparam FRESH_PROPAGATE_WIDTH = 2 * (PAGE_OFFSET_WIDTH + 1) + 2 * (PAGE_OFFSET_WIDTH + 3);
    reg  [BANKS-1:0]        lane_pick_onehot;
    reg                  lower_lane_seen;
    reg  [BANKS*PC_TAG_WIDTH-1:0]  lane_pc_tag;
    reg  [BANKS*PAGE_HASH_WIDTH-1:0]   lane_page_hash;
    wire [BANKS*TRIPLE_OFFSET_WIDTH-1:0]  lane_triple_offset;
    reg                  pick_any;
    reg  [SET_IDX_WIDTH-1:0]     pick_set_idx;
    reg                  pick_is_store;
    reg  [PAGE_HASH_WIDTH-1:0]      pick_page_hash;
    reg  [PAGE_NUMBER_WIDTH-1:0]     pick_page_number;
    reg  [NUM_SETS-1:0]        pick_set_onehot;
    wire                 pick_take;
    reg  [BANKS*EVENT_WIDTH-1:0]   lane_event_word;
    wire [PICK_COPIES*EVENT_WIDTH-1:0] pick_event_word_copies;
    wire [FOLD_COPIES*BANKS*PC_TAG_WIDTH-1:0] s1_pc_tag_copies;
    wire [FOLD_COPIES*BANKS*PAGE_HASH_WIDTH-1:0] s1_page_hash_copies;
    reg  [BANKS-1:0]        lane_event_page_match;
    reg  [BANKS-1:0]        lane_prev_page_match;
    reg                  s2_event_vld_q;
    reg  [PAGE_HASH_WIDTH-1:0]      s2_event_page_hash_q;
    reg                  s2_event_is_store_q;
    reg  [PAGE_NUMBER_WIDTH-1:0]     s2_event_page_number_q;
    reg  [PC_TAG_WIDTH-1:0]     s2_event_pc_tag_q;
    wire [EVENT_COPIES*SETS_PER_EVENT_COPY-1:0] copy_set_onehot;
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_event_word;
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_prev_event_word;
    wire [EVENT_COPIES*BANKS-1:0]  copy_event_lane_onehot;
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_event_word_next;
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_onehot_next;
    wire [EVENT_COPIES-1:0]        copy_prev_prev_hit_next;
    wire                           pick_prev_prev_key_match;
    wire [EVENT_COPIES*FRESH_PROPAGATE_WIDTH-1:0] copy_fresh_propagate_next;
    wire [EVENT_COPIES*FRESH_PROPAGATE_WIDTH-1:0] copy_fresh_propagate;
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_event_page_match;
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_prev_page_match;
    reg  [BANKS-1:0]            lane_prev_prev_key_match;
    wire [EVENT_COPIES-1:0]            copy_fresh_key_match;
    wire [EVENT_COPIES-1:0]            copy_fresh_correct;
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+1)-1:0] copy_fresh_stride;
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+1)-1:0] copy_fresh_expected;
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+3)-1:0] copy_fresh_triple_stride;
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+3)-1:0] copy_fresh_target;
    wire [EVENT_COPIES-1:0]            copy_fresh_stride_nonzero;
    reg                  s3_event_vld_q;
    reg                  s3_event_is_store_q;
    reg  [PAGE_HASH_WIDTH-1:0]      s3_event_page_hash_q;
    reg  [PAGE_NUMBER_WIDTH-1:0]     s3_event_page_number_q;
    reg  [PC_TAG_WIDTH-1:0]     s3_event_pc_tag_q;
    reg  [NUM_SETS-1:0]        set_fire_if_prev_idle_q;
    reg  [NUM_SETS-1:0]        set_fire_if_prev_sent_q;
    wire [NUM_CANDIDATE_VALID_COPIES-1:0]      candidate_valid_all_copies;
    wire [LINE_IN_PAGE_WIDTH-1:0]     candidate_target_line;
    wire [NUM_SETS*LINE_IN_PAGE_WIDTH-1:0]  set_target_line_flat;
    wire [NUM_SETS*BANKS-1:0]     set_target_bank_onehot_flat;
    reg  [NUM_GROUPS*LINE_IN_PAGE_WIDTH-1:0]  group_target_line_q;
    wire [LINE_IN_PAGE_WIDTH-1:0]     out_target_line;
    reg  [NUM_GROUPS*BANKS-1:0]     group_target_bank_onehot_q;
    wire [BANKS-1:0]        target_bank_onehot;
    wire [NUM_FILTER_COPIES*LINE_IN_PAGE_WIDTH-1:0]      copy_prev_target_line;
    wire [TABLE_ENTRIES-1:0]       entry_hit;
    wire [TABLE_ENTRIES*3-1:0]     entry_class;
    wire [TABLE_ENTRIES-1:0]       entry_fire_if_prev_idle;
    wire [TABLE_ENTRIES-1:0]       entry_fire_if_prev_sent;
    wire [TABLE_ENTRIES*LINE_IN_PAGE_WIDTH-1:0] entry_target_line;
    wire [TABLE_ENTRIES-1:0]       entry_allocate;
    reg  [FILTER_DEPTH-1:0]       filter_vld_q;
    reg  [FILTER_DEPTH*PAGE_HASH_WIDTH-1:0]  filter_page_hash_q;
    wire [FILTER_LINE_WIDTH-1:0]             filter_target_line_next;
    wire [NUM_FILTER_COPIES*FILTER_LINE_WIDTH-1:0]        copy_filter_target_line;
    reg                         prev_sent_q;
    always @* begin : lane_fold_proc
        integer lane_idx;
        integer bit_idx;
        lane_pc_tag = {(BANKS*PC_TAG_WIDTH){1'b0}};
        lane_page_hash  = {(BANKS*PAGE_HASH_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < TAG_FOLD_WIDTH; bit_idx = bit_idx + 1) begin
                lane_pc_tag[lane_idx*PC_TAG_WIDTH + (bit_idx % PC_TAG_WIDTH)] =
                    lane_pc_tag[lane_idx*PC_TAG_WIDTH + (bit_idx % PC_TAG_WIDTH)]
                    ^ train_pc[lane_idx*PC_WIDTH + TAG_FOLD_LSB + bit_idx];
            end
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_page_hash[lane_idx*PAGE_HASH_WIDTH + (bit_idx % PAGE_HASH_WIDTH)] =
                    lane_page_hash[lane_idx*PAGE_HASH_WIDTH + (bit_idx % PAGE_HASH_WIDTH)]
                    ^ train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end
        end
    end
    assign lane_triple_offset = train_triple_offset;
    always @* begin : lane_pick_proc
        integer lane_idx;
        integer set_idx;
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end
        pick_any = 1'b0;
        pick_set_idx = {SET_IDX_WIDTH{1'b0}};
        pick_is_store  = 1'b0;
        pick_page_hash  = {PAGE_HASH_WIDTH{1'b0}};
        pick_page_number = {PAGE_NUMBER_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            pick_any = pick_any | lane_pick_onehot[lane_idx];
            pick_set_idx = pick_set_idx | ({SET_IDX_WIDTH{lane_pick_onehot[lane_idx]}}
                       & train_pc[lane_idx*PC_WIDTH + PC_LSB +: SET_IDX_WIDTH]);
            pick_is_store  = pick_is_store | (lane_pick_onehot[lane_idx] & train_is_store[lane_idx]);
            pick_page_hash  = pick_page_hash | ({PAGE_HASH_WIDTH{lane_pick_onehot[lane_idx]}}
                       & lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH]);
            pick_page_number = pick_page_number | ({PAGE_NUMBER_WIDTH{lane_pick_onehot[lane_idx]}}
                       & train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH +: PAGE_NUMBER_WIDTH]);
        end
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_event_word[lane_idx*EVENT_WIDTH +: EVENT_WIDTH] = {EVENT_WIDTH{lane_pick_onehot[lane_idx]}} & {
                lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH],
                train_is_store[lane_idx],
                train_addr[lane_idx*ADDR_WIDTH +: PAGE_OFFSET_WIDTH],
                lane_triple_offset[lane_idx*TRIPLE_OFFSET_WIDTH +: TRIPLE_OFFSET_WIDTH],
                lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH]};
        end
        for (set_idx = 0; set_idx < NUM_SETS; set_idx = set_idx + 1) begin
            pick_set_onehot[set_idx] = pick_take & (pick_set_idx == set_idx[SET_IDX_WIDTH-1:0]);
        end
    end
    assign pick_take  = pick_any & pf_enable & ~clear;
    always @* begin : prev_prev_key_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_prev_prev_key_match[lane_idx] =
                (lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH] == s3_event_pc_tag_q)
                & (train_is_store[lane_idx] == s3_event_is_store_q);
        end
    end
    always @* begin : page_hash_compare_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_event_page_match[lane_idx] = (lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == s2_event_page_hash_q);
            lane_prev_page_match[lane_idx]  = (lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == s3_event_page_hash_q);
        end
    end
    genvar fold_copy_idx;
    genvar fold_lane_idx;
    generate
        for (fold_copy_idx = 0; fold_copy_idx < FOLD_COPIES; fold_copy_idx = fold_copy_idx + 1) begin : g_fold_copy
            for (fold_lane_idx = 0; fold_lane_idx < BANKS; fold_lane_idx = fold_lane_idx + 1) begin : g_fold_lane
                l1d_pf3_fold #(.IN_WIDTH(TAG_FOLD_WIDTH), .OUT_WIDTH(PC_TAG_WIDTH)) u_pc_tag_fold (
                    .in_bits  (train_pc[fold_lane_idx*PC_WIDTH + TAG_FOLD_LSB +: TAG_FOLD_WIDTH]),
                    .folded_bits (s1_pc_tag_copies[(fold_copy_idx*BANKS + fold_lane_idx)*PC_TAG_WIDTH +: PC_TAG_WIDTH])
                );
                l1d_pf3_fold #(.IN_WIDTH(PAGE_NUMBER_WIDTH), .OUT_WIDTH(PAGE_HASH_WIDTH)) u_page_hash_fold (
                    .in_bits  (train_addr[fold_lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH +: PAGE_NUMBER_WIDTH]),
                    .folded_bits (s1_page_hash_copies[(fold_copy_idx*BANKS + fold_lane_idx)*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH])
                );
            end
        end
    endgenerate
    genvar pick_copy_idx;
    generate
        for (pick_copy_idx = 0; pick_copy_idx < PICK_COPIES; pick_copy_idx = pick_copy_idx + 1) begin : g_pick_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (EVENT_WIDTH), .ROWS (BANKS)) u_pick_or_rows (
                .rows   (lane_event_word),
                .rows_or (pick_event_word_copies[pick_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
        end
    endgenerate
    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            s2_event_vld_q <= 1'b0;
        end
        else begin
            s2_event_vld_q <= pick_take;
        end
        s2_event_page_hash_q  <= pick_page_hash;
        s2_event_is_store_q  <= pick_is_store;
        s2_event_page_number_q <= pick_page_number;
        s2_event_pc_tag_q <= pick_event_word_copies[EVENT_WIDTH-1 -: PC_TAG_WIDTH];
    end
    assign pick_prev_prev_key_match = |(lane_pick_onehot & lane_prev_prev_key_match);
    genvar event_copy_idx;
    generate
        for (event_copy_idx = 0; event_copy_idx < EVENT_COPIES; event_copy_idx = event_copy_idx + 1) begin : g_event_copy
            wire copy_set_picked;
            assign copy_set_picked = |pick_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY];
            assign copy_event_word_next[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH] =
                   pick_event_word_copies[(event_copy_idx/EVENTS_PER_PICK_COPY)*EVENT_WIDTH +: EVENT_WIDTH] & {EVENT_WIDTH{copy_set_picked}};
            assign copy_lane_onehot_next[event_copy_idx*BANKS +: BANKS]    = lane_pick_onehot         & {BANKS{copy_set_picked}};
            assign copy_prev_prev_hit_next[event_copy_idx] = pick_prev_prev_key_match & copy_set_picked;
            l1d_pf3_rep #(.WIDTH(SETS_PER_EVENT_COPY), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_set_onehot_reg (
                .clk (clk),
                .rst (rst),
                .load_en  (1'b1),
                .stage_value   (pick_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY]),
                .copy_q   (copy_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY])
            );
            l1d_pf3_rep #(.WIDTH(EVENT_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word_next[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH]),
                .copy_q   (copy_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
            l1d_pf3_rep #(.WIDTH(3*BANKS), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_lane_compare_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   ({lane_pick_onehot, lane_event_page_match, lane_prev_page_match}
                                & {(3*BANKS){copy_set_picked}}),
                .copy_q   ({copy_event_lane_onehot[event_copy_idx*BANKS +: BANKS],
                       copy_lane_event_page_match[event_copy_idx*BANKS +: BANKS], copy_lane_prev_page_match[event_copy_idx*BANKS +: BANKS]})
            );
            assign copy_fresh_propagate_next[event_copy_idx*FRESH_PROPAGATE_WIDTH +: FRESH_PROPAGATE_WIDTH] = {
                {1'b0, copy_event_word_next[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]}
                ^ ~{1'b0, copy_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]},
                {copy_event_word_next[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH], 1'b0}
                ^ ~{1'b0, copy_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]},
                {1'b0, copy_event_word_next[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]}
                ^ ~{1'b0, copy_event_word[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]},
                {1'b0, copy_event_word_next[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH], 2'b00}
                ^ ~{1'b0, copy_event_word[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]}};
            l1d_pf3_rep #(.WIDTH(FRESH_PROPAGATE_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_fresh_propagate_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_fresh_propagate_next[event_copy_idx*FRESH_PROPAGATE_WIDTH +: FRESH_PROPAGATE_WIDTH]),
                .copy_q   (copy_fresh_propagate[event_copy_idx*FRESH_PROPAGATE_WIDTH +: FRESH_PROPAGATE_WIDTH])
            );
            l1d_pf3_rep #(.WIDTH(EVENT_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_prev_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH]),
                .copy_q   (copy_prev_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
            l1d_pf3_stride_anew #(
                .PC_TAG_WIDTH  (PC_TAG_WIDTH),
                .PAGE_OFFSET_WIDTH (PAGE_OFFSET_WIDTH),
                .PAGE_HASH_WIDTH   (PAGE_HASH_WIDTH)
            ) u_stride_anew (
                .event_pc_tag    (copy_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1 -: PC_TAG_WIDTH]),
                .event_is_store     (copy_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1-PC_TAG_WIDTH]),
                .event_offset     (copy_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH+PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]),
                .event_triple_offset    (copy_event_word[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]),
                .event_page_hash     (copy_event_word[event_copy_idx*EVENT_WIDTH +: PAGE_HASH_WIDTH]),
                .prev_pc_tag     (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1 -: PC_TAG_WIDTH]),
                .prev_is_store      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1-PC_TAG_WIDTH]),
                .prev_offset      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH+PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]),
                .delta_propagate    (copy_fresh_propagate[event_copy_idx*FRESH_PROPAGATE_WIDTH + 2*(PAGE_OFFSET_WIDTH+3) + (PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                .expected_propagate (copy_fresh_propagate[event_copy_idx*FRESH_PROPAGATE_WIDTH + 2*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+1]),
                .triple_propagate   (copy_fresh_propagate[event_copy_idx*FRESH_PROPAGATE_WIDTH + (PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                .target_propagate   (copy_fresh_propagate[event_copy_idx*FRESH_PROPAGATE_WIDTH +: PAGE_OFFSET_WIDTH+3]),
                .prev_page_hash      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH +: PAGE_HASH_WIDTH]),
                .fresh_key_match     (copy_fresh_key_match[event_copy_idx]),
                .fresh_correct (copy_fresh_correct[event_copy_idx]),
                .fresh_stride  (copy_fresh_stride[event_copy_idx*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                .fresh_expected     (copy_fresh_expected[event_copy_idx*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                .fresh_triple_stride      (copy_fresh_triple_stride[event_copy_idx*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                .fresh_target     (copy_fresh_target[event_copy_idx*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                .fresh_stride_nonzero      (copy_fresh_stride_nonzero[event_copy_idx])
            );
        end
    endgenerate
    genvar filter_copy_idx;
    generate
        for (filter_copy_idx = 0; filter_copy_idx < NUM_FILTER_COPIES; filter_copy_idx = filter_copy_idx + 1) begin : g_filter_copy
            l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_prev_target_line_or (
                .rows   (group_target_line_q),
                .rows_or (copy_prev_target_line[filter_copy_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH])
            );
            l1d_pf3_rep #(.WIDTH(FILTER_LINE_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(1)) u_filter_target_line_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (candidate_valid_all_copies[BANKS + 3 + filter_copy_idx]),
                .stage_value   (filter_target_line_next),
                .copy_q   (copy_filter_target_line[filter_copy_idx*FILTER_LINE_WIDTH +: FILTER_LINE_WIDTH])
            );
        end
    endgenerate
    genvar table_set_idx;
    generate
        for (table_set_idx = 0; table_set_idx < NUM_SETS; table_set_idx = table_set_idx + 1) begin : g_set
            wire                 event_set_on;
            wire [PC_TAG_WIDTH-1:0]     event_pc_tag;
            wire                 event_is_store;
            wire [PAGE_OFFSET_WIDTH-1:0]    event_offset;
            wire [TRIPLE_OFFSET_WIDTH-1:0]     event_triple_offset;
            wire [PAGE_HASH_WIDTH-1:0]      event_page_hash;
            wire [PAGE_OFFSET_WIDTH-1:0]    s1_event_offset;
            wire [TRIPLE_OFFSET_WIDTH-1:0]     s1_event_triple_offset;
            wire [PC_TAG_WIDTH-1:0]     prev_pc_tag;
            wire                 prev_is_store;
            wire [PAGE_OFFSET_WIDTH-1:0]    prev_offset;
            wire [TRIPLE_OFFSET_WIDTH-1:0]     prev_triple_offset;
            wire [PAGE_HASH_WIDTH-1:0]      prev_page_hash;
            wire [FILTER_DEPTH-1:0] filter_page_match;
            wire                 prev_page_match;
            wire                 set_miss;
            reg  [NUM_WAYS*3-1:0]      way_class;
            reg  [NUM_WAYS-1:0]        victim_way_onehot;
            reg                  way_beaten;
            genvar table_way_idx;
            genvar filter_slot_idx;
            assign event_set_on = copy_set_onehot[(table_set_idx / SETS_PER_EVENT_COPY)*SETS_PER_EVENT_COPY + (table_set_idx % SETS_PER_EVENT_COPY)];
            assign {event_pc_tag, event_is_store, event_offset, event_triple_offset, event_page_hash} =
                   copy_event_word[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH +: EVENT_WIDTH];
            assign s1_event_offset        = copy_event_word_next[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH];
            assign s1_event_triple_offset = copy_event_word_next[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH];
            assign {prev_pc_tag, prev_is_store, prev_offset, prev_triple_offset, prev_page_hash} =
                   copy_prev_event_word[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH +: EVENT_WIDTH];
            for (filter_slot_idx = 0; filter_slot_idx < FILTER_DEPTH; filter_slot_idx = filter_slot_idx + 1) begin : g_filter_page_match
                assign filter_page_match[filter_slot_idx] = filter_vld_q[filter_slot_idx]
                                         & (filter_page_hash_q[filter_slot_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == event_page_hash);
            end
            assign prev_page_match = s3_event_vld_q & (s3_event_page_hash_q == event_page_hash);
            for (table_way_idx = 0; table_way_idx < NUM_WAYS; table_way_idx = table_way_idx + 1) begin : g_way
                assign entry_allocate[(table_set_idx * NUM_WAYS + table_way_idx)] = event_set_on & set_miss & victim_way_onehot[table_way_idx];
                l1d_pf3_stride_entry #(
                    .PC_TAG_WIDTH      (PC_TAG_WIDTH),
                    .PAGE_OFFSET_WIDTH     (PAGE_OFFSET_WIDTH),
                    .OFFSET_WIDTH   (OFFSET_WIDTH),
                    .PAGE_HASH_WIDTH       (PAGE_HASH_WIDTH),
                    .FILTER_DEPTH (FILTER_DEPTH),
                    .LANES         (BANKS)
                ) u_entry (
                    .clk        (clk),
                    .rst        (rst),
                    .clear      (clear),
                    .event_set_on  (event_set_on),
                    .s1_lane_pc_tag     (s1_pc_tag_copies[(table_set_idx/SETS_PER_FOLD_COPY)*BANKS*PC_TAG_WIDTH +: BANKS*PC_TAG_WIDTH]),
                    .s1_lane_is_store      (train_is_store),
                    .s1_event_lane_onehot  (copy_lane_onehot_next[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .s1_event_prev_prev_hit (copy_prev_prev_hit_next[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .s1_event_offset       (s1_event_offset),
                    .s1_event_triple_offset (s1_event_triple_offset),
                    .event_lane_onehot    (copy_event_lane_onehot[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .s1_lane_page_hash      (s1_page_hash_copies[(table_set_idx/SETS_PER_FOLD_COPY)*BANKS*PAGE_HASH_WIDTH +: BANKS*PAGE_HASH_WIDTH]),
                    .lane_event_page_match   (copy_lane_event_page_match[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .lane_prev_page_match    (copy_lane_prev_page_match[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .event_pc_tag     (event_pc_tag),
                    .event_is_store      (event_is_store),
                    .event_offset      (event_offset),
                    .event_triple_offset     (event_triple_offset),
                    .event_page_hash      (event_page_hash),
                    .filter_page_match    (filter_page_match),
                    .filter_target_line   (copy_filter_target_line[(table_set_idx/SETS_PER_FILTER_COPY)*FILTER_LINE_WIDTH +: FILTER_LINE_WIDTH]),
                    .prev_page_match    (prev_page_match),
                    .prev_target_line   (copy_prev_target_line[(table_set_idx/SETS_PER_FILTER_COPY)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                    .prev_pc_tag      (prev_pc_tag),
                    .prev_is_store       (prev_is_store),
                    .prev_offset       (prev_offset),
                    .prev_triple_offset      (prev_triple_offset),
                    .prev_page_hash       (prev_page_hash),
                    .fresh_key_match      (copy_fresh_key_match[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .fresh_correct  (copy_fresh_correct[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .fresh_stride   (copy_fresh_stride[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                    .fresh_expected      (copy_fresh_expected[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                    .fresh_triple_stride       (copy_fresh_triple_stride[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                    .fresh_target      (copy_fresh_target[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                    .fresh_stride_nonzero       (copy_fresh_stride_nonzero[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .allocate_en   (entry_allocate[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .hit        (entry_hit[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .replace_class (entry_class[(table_set_idx * NUM_WAYS + table_way_idx)*3 +: 3]),
                    .fire_if_prev_idle   (entry_fire_if_prev_idle[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .fire_if_prev_sent   (entry_fire_if_prev_sent[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .target_line    (entry_target_line[(table_set_idx * NUM_WAYS + table_way_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH])
                );
            end
            assign set_miss = ~(|entry_hit[table_set_idx*NUM_WAYS +: NUM_WAYS]);
            always @* begin : victim_proc
                integer way_idx;
                integer other_way_idx;
                way_class = entry_class[table_set_idx*NUM_WAYS*3 +: NUM_WAYS*3];
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    way_beaten = 1'b0;
                    for (other_way_idx = 0; other_way_idx < NUM_WAYS; other_way_idx = other_way_idx + 1) begin
                        if (other_way_idx != way_idx) begin
                            if ((way_class[other_way_idx*3 +: 3] < way_class[way_idx*3 +: 3])
                                || ((way_class[other_way_idx*3 +: 3] == way_class[way_idx*3 +: 3])
                                    && (other_way_idx < way_idx))) begin
                                way_beaten = 1'b1;
                            end
                        end
                    end
                    victim_way_onehot[way_idx] = ~way_beaten;
                end
            end
            always @(posedge clk) begin : set_fire_proc
                if (rst || clear) begin
                    set_fire_if_prev_idle_q[table_set_idx] <= 1'b0;
                    set_fire_if_prev_sent_q[table_set_idx] <= 1'b0;
                end
                else begin
                    set_fire_if_prev_idle_q[table_set_idx] <= |entry_fire_if_prev_idle[table_set_idx*NUM_WAYS +: NUM_WAYS];
                    set_fire_if_prev_sent_q[table_set_idx] <= |entry_fire_if_prev_sent[table_set_idx*NUM_WAYS +: NUM_WAYS];
                end
            end
            reg [LINE_IN_PAGE_WIDTH-1:0] set_target_line_next;
            always @* begin : set_target_line_proc
                integer way_idx;
                set_target_line_next = {LINE_IN_PAGE_WIDTH{1'b0}};
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    set_target_line_next = set_target_line_next
                        | ({LINE_IN_PAGE_WIDTH{entry_hit[table_set_idx*NUM_WAYS + way_idx]}}
                           & entry_target_line[(table_set_idx*NUM_WAYS + way_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
                end
            end
            reg [BANKS-1:0] set_target_bank_onehot_next;
            always @* begin : set_target_bank_proc
                integer way_idx;
                integer bank_idx;
                set_target_bank_onehot_next = {BANKS{1'b0}};
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
                        set_target_bank_onehot_next[bank_idx] = set_target_bank_onehot_next[bank_idx]
                            | (entry_hit[table_set_idx*NUM_WAYS + way_idx]
                               & (entry_target_line[(table_set_idx*NUM_WAYS + way_idx)*LINE_IN_PAGE_WIDTH +: BANK_WIDTH]
                                  == bank_idx[BANK_WIDTH-1:0]));
                    end
                end
            end
            assign set_target_line_flat[table_set_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] = set_target_line_next;
            assign set_target_bank_onehot_flat[table_set_idx*BANKS +: BANKS]     = set_target_bank_onehot_next;
        end
    endgenerate
    reg  [NUM_GROUPS*LINE_IN_PAGE_WIDTH-1:0] group_target_line_next;
    reg  [NUM_GROUPS*BANKS-1:0]    group_target_bank_onehot_next;
    always @* begin : group_next_proc
        integer group_idx;
        integer group_set_idx;
        group_target_line_next  = {(NUM_GROUPS*LINE_IN_PAGE_WIDTH){1'b0}};
        group_target_bank_onehot_next = {(NUM_GROUPS*BANKS){1'b0}};
        for (group_idx = 0; group_idx < NUM_GROUPS; group_idx = group_idx + 1) begin
            for (group_set_idx = 0; group_set_idx < SETS_PER_GROUP; group_set_idx = group_set_idx + 1) begin
                group_target_line_next[group_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                    group_target_line_next[group_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]
                    | set_target_line_flat[(group_idx*SETS_PER_GROUP + group_set_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH];
                group_target_bank_onehot_next[group_idx*BANKS +: BANKS] =
                    group_target_bank_onehot_next[group_idx*BANKS +: BANKS]
                    | set_target_bank_onehot_flat[(group_idx*SETS_PER_GROUP + group_set_idx)*BANKS +: BANKS];
            end
        end
    end
    always @(posedge clk) begin : group_target_reg_proc
        group_target_line_q     <= group_target_line_next;
        group_target_bank_onehot_q <= group_target_bank_onehot_next;
    end
    l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_candidate_line_or (
        .rows   (group_target_line_q),
        .rows_or (candidate_target_line)
    );
    l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_out_target_line_or (
        .rows   (group_target_line_q),
        .rows_or (out_target_line)
    );
    l1d_pf3_or_rows #(.ROW_WIDTH(BANKS), .ROWS(NUM_GROUPS)) u_target_bank_or (
        .rows   (group_target_bank_onehot_q),
        .rows_or (target_bank_onehot)
    );
    always @(posedge clk) begin : s2_reg_proc
        if (rst) begin
            s3_event_vld_q <= 1'b0;
        end
        else begin
            s3_event_vld_q <= s2_event_vld_q & ~clear;
        end
        s3_event_is_store_q      <= s2_event_is_store_q;
        s3_event_page_hash_q      <= s2_event_page_hash_q;
        s3_event_page_number_q     <= s2_event_page_number_q;
        s3_event_pc_tag_q          <= s2_event_pc_tag_q;
    end
    genvar valid_copy_idx;
    generate
        for (valid_copy_idx = 0; valid_copy_idx < NUM_CANDIDATE_VALID_COPIES; valid_copy_idx = valid_copy_idx + 1) begin : g_candidate_valid_copy
            wire any_fire_if_prev_sent;
            wire any_fire_if_prev_idle;
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_SETS)) u_fire_if_prev_sent_or (
                .rows (set_fire_if_prev_sent_q), .rows_or (any_fire_if_prev_sent)
            );
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_SETS)) u_fire_if_prev_idle_or (
                .rows (set_fire_if_prev_idle_q), .rows_or (any_fire_if_prev_idle)
            );
            assign candidate_valid_all_copies[valid_copy_idx] = (prev_sent_q ? any_fire_if_prev_sent : any_fire_if_prev_idle)
                                       & pf_enable & ~clear;
        end
    endgenerate
    assign candidate_valid    = candidate_valid_all_copies[0];
    assign candidate_valid_copies = candidate_valid_all_copies[BANKS+1:1];
    assign candidate_line_addr   = {{ADDR_PAD_WIDTH{1'b0}}, s3_event_page_number_q, out_target_line};
    assign candidate_unique = s3_event_is_store_q;
    always @* begin : bank_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            candidate_bank_onehot[bank_idx] = target_bank_onehot[bank_idx];
        end
    end
    assign filter_target_line_next = {copy_filter_target_line[FILTER_LINE_WIDTH-LINE_IN_PAGE_WIDTH-1:0], candidate_target_line};
    always @(posedge clk) begin : filter_proc
        if (rst || clear) begin
            filter_vld_q   <= {FILTER_DEPTH{1'b0}};
            prev_sent_q <= 1'b0;
        end
        else begin
            prev_sent_q <= candidate_valid_all_copies[BANKS+2];
            if (candidate_valid_all_copies[BANKS+2]) begin
                filter_vld_q <= {filter_vld_q[FILTER_DEPTH-2:0], 1'b1};
            end
        end
        if (candidate_valid_all_copies[BANKS+2]) begin
            filter_page_hash_q <= {filter_page_hash_q[(FILTER_DEPTH-1)*PAGE_HASH_WIDTH-1:0], s3_event_page_hash_q};
        end
    end
endmodule
`default_nettype wire
`endif
