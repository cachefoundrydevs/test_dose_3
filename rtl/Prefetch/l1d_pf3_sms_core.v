`ifndef L1D_PF3_SMS_CORE_V
`define L1D_PF3_SMS_CORE_V
`default_nettype none
module l1d_pf3_sms_core #(
    parameter BANKS               = 4,
    parameter PC_WIDTH             = 64,
    parameter ADDR_WIDTH           = 64,
    parameter PHYSICAL_ADDR_WIDTH             = 56,
    parameter LINE_BYTES       = 64,
    parameter LINE_ADDR_WIDTH           = 58,
    parameter REGION_BYTES     = 2048,
    parameter FILTER_TABLE_ENTRIES       = 16,
    parameter ACCUMULATION_TABLE_ENTRIES       = 32,
    parameter HISTORY_SETS         = 32,
    parameter HISTORY_WAYS         = 4,
    parameter REGION_TAG_WIDTH     = 16,
    parameter PC_HASH_WIDTH        = 12,
    parameter HISTORY_TAG_WIDTH        = 8,
    parameter TRAIN_FIFO_DEPTH = 4,
    parameter EVICT_FIFO_DEPTH   = 4,
    parameter KEY_COPIES       = 8,
    parameter TAG_COPIES       = 4
) (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire [BANKS-1:0]             train_valid,
    input  wire [BANKS-1:0]             train_no_train,
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc,
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,
    input  wire [BANKS-1:0]             evict_valid,
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0]      evict_line_addr,
    output wire                      load_valid,
    output wire [PHYSICAL_ADDR_WIDTH-$clog2(LINE_BYTES)-$clog2(REGION_BYTES/LINE_BYTES)-1:0]
                                     load_region,
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_trigger_line,
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_first_line,
    output wire [BANKS-1:0]             load_first_bank_onehot,
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_second_line,
    output wire [(REGION_BYTES/LINE_BYTES)-1:0] load_rest_mask
);
    localparam OFFSET_WIDTH     = $clog2(LINE_BYTES);
    localparam PHYSICAL_LINE_WIDTH      = PHYSICAL_ADDR_WIDTH - OFFSET_WIDTH;
    localparam LINE_IN_REGION_WIDTH        = $clog2(REGION_BYTES / LINE_BYTES);
    localparam REGION_NUMBER_WIDTH = PHYSICAL_LINE_WIDTH - LINE_IN_REGION_WIDTH;
    localparam FOOTPRINT_WIDTH    = (1 << LINE_IN_REGION_WIDTH);
    localparam HISTORY_KEY_WIDTH        = PC_HASH_WIDTH + LINE_IN_REGION_WIDTH;
    localparam HISTORY_SET_WIDTH        = $clog2(HISTORY_SETS);
    localparam WAY_WIDTH        = $clog2(HISTORY_WAYS);
    localparam FILTER_IDX_WIDTH     = $clog2(FILTER_TABLE_ENTRIES);
    localparam ACCUMULATION_IDX_WIDTH     = $clog2(ACCUMULATION_TABLE_ENTRIES);
    localparam HISTORY_ENTRIES    = HISTORY_SETS * HISTORY_WAYS;
    localparam PORT_IDX_WIDTH       = $clog2(BANKS);
    localparam BANK_WIDTH       = $clog2(BANKS);
    localparam TRAIN_RECORD_WIDTH = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH + HISTORY_SET_WIDTH
                        + HISTORY_TAG_WIDTH;
    localparam EVICT_RECORD_WIDTH = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH;
    localparam ENTRIES_PER_KEY_COPY      = HISTORY_ENTRIES / KEY_COPIES;
    localparam KEY_COPY_WIDTH       = HISTORY_TAG_WIDTH + LINE_IN_REGION_WIDTH + HISTORY_SET_WIDTH;
    localparam TAG_COPY_WIDTH       = REGION_TAG_WIDTH + LINE_IN_REGION_WIDTH;
    localparam FILTER_PER_TAG_COPY       = FILTER_TABLE_ENTRIES / TAG_COPIES;
    localparam ACCUMULATION_PER_TAG_COPY       = ACCUMULATION_TABLE_ENTRIES / TAG_COPIES;
    localparam LINE_ONEHOT_COPIES   = TAG_COPIES;
    localparam EVENT_SIDE_WIDTH        = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH
                              + FOOTPRINT_WIDTH;
    localparam WAY_PICK_COPIES    = 3;
    localparam FOOTPRINT_HALF     = FOOTPRINT_WIDTH / 2;
    localparam TAKE_EVICT_COPIES         = 4;
    reg  [BANKS*REGION_TAG_WIDTH-1:0] lane_region_tag;
    reg  [BANKS*HISTORY_SET_WIDTH-1:0]      lane_history_set;
    reg  [BANKS*HISTORY_TAG_WIDTH-1:0]  lane_history_tag;
    reg  [BANKS*REGION_TAG_WIDTH-1:0] evict_region_tag;
    reg  [HISTORY_KEY_WIDTH-1:0]         lane_history_key;
    reg  [PC_HASH_WIDTH-1:0]     lane_pc_hash;
    reg  [REGION_NUMBER_WIDTH-1:0]  region_to_fold;
    wire [BANKS-1:0]            train_ok;
    wire [BANKS-1:0]            evict_ok;
    reg  [BANKS-1:0]            train_pick_onehot;
    reg  [BANKS-1:0]            evict_pick_onehot;
    reg  [BANKS*BANKS-1:0]         train_before_mask_q;
    reg  [BANKS*BANKS-1:0]         evict_before_mask_q;
    reg  [BANKS*BANKS-1:0]         train_before_mask_next;
    reg  [BANKS*BANKS-1:0]         evict_before_mask_next;
    reg  [BANKS*BANKS-1:0]         reset_before_mask;
    reg  [BANKS-1:0]            train_rotation_next;
    reg  [BANKS-1:0]            evict_rotation_next;
    reg  [PORT_IDX_WIDTH-1:0]        lane_position;
    reg  [PORT_IDX_WIDTH-1:0]        other_position;
    reg  [TRAIN_RECORD_WIDTH-1:0]        train_record;
    reg  [EVICT_RECORD_WIDTH-1:0]        evict_record;
    wire                     train_fresh;
    wire                     evict_fresh;
    reg  [BANKS-1:0]            train_rotation_onehot_q;
    reg  [BANKS-1:0]            evict_rotation_onehot_q;
    reg  [BANKS*FOOTPRINT_WIDTH-1:0]  lane_line_onehot;
    reg  [BANKS*FOOTPRINT_WIDTH-1:0]  evict_line_onehot;
    wire                     train_fifo_vld;
    wire [TRAIN_RECORD_WIDTH-1:0]        train_fifo_head;
    wire                     evict_fifo_vld;
    wire [EVICT_RECORD_WIDTH-1:0]        evict_fifo_head;
    wire                     train_waiting;
    wire                     evict_waiting;
    wire                     take_evict;
    wire                     take_train;
    wire                     train_fifo_push;
    wire                     evict_fifo_push;
    wire                     train_fifo_pop;
    wire                     evict_fifo_pop;
    wire [FOOTPRINT_WIDTH-1:0]     train_fifo_line_onehot;
    wire [FOOTPRINT_WIDTH-1:0]     evict_fifo_line_onehot;
    reg  [EVENT_SIDE_WIDTH-1:0]         train_side;
    reg  [EVENT_SIDE_WIDTH-1:0]         evict_side;
    wire [EVENT_SIDE_WIDTH-1:0]         taken_side;
    wire [TAKE_EVICT_COPIES-1:0]          train_fresh_copies;
    wire [TAKE_EVICT_COPIES-1:0]          evict_fresh_copies;
    wire [TAKE_EVICT_COPIES-1:0]          take_evict_copies;
    reg  [HISTORY_SET_WIDTH-1:0]         history_set_pick;
    reg  [HISTORY_TAG_WIDTH-1:0]     history_tag_pick;
    reg                      prefer_evict_q;
    reg                      event_vld_q;
    reg                      event_is_evict_q;
    reg  [REGION_NUMBER_WIDTH-1:0]  event_region_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         event_line_q;
    reg  [REGION_TAG_WIDTH-1:0]  event_region_tag_q;
    reg  [HISTORY_SET_WIDTH-1:0]         event_history_set_q;
    reg  [HISTORY_TAG_WIDTH-1:0]     event_history_tag_q;
    wire [REGION_NUMBER_WIDTH-1:0]  taken_region;
    wire [LINE_IN_REGION_WIDTH-1:0]         taken_line;
    wire [REGION_TAG_WIDTH-1:0]  taken_region_tag;
    wire [HISTORY_SET_WIDTH-1:0]         taken_history_set;
    wire [HISTORY_TAG_WIDTH-1:0]     taken_history_tag;
    wire [FOOTPRINT_WIDTH-1:0]     taken_line_onehot;
    wire [KEY_COPIES*KEY_COPY_WIDTH-1:0]    key_copy_word;
    wire [TAG_COPIES*TAG_COPY_WIDTH-1:0]    tag_copy_word;
    wire [LINE_ONEHOT_COPIES*FOOTPRINT_WIDTH-1:0] line_onehot_copies;
    reg  [FILTER_TABLE_ENTRIES-1:0]               filter_vld;
    reg  [FILTER_TABLE_ENTRIES*REGION_TAG_WIDTH-1:0]  filter_region_tag;
    reg  [FILTER_TABLE_ENTRIES*LINE_IN_REGION_WIDTH-1:0]         filter_trigger_line;
    reg  [FILTER_TABLE_ENTRIES*HISTORY_SET_WIDTH-1:0]         filter_history_set;
    reg  [FILTER_TABLE_ENTRIES*HISTORY_TAG_WIDTH-1:0]     filter_history_tag;
    reg  [FILTER_IDX_WIDTH-1:0]                 filter_ring_ptr;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]               accumulation_vld;
    reg  [ACCUMULATION_TABLE_ENTRIES*REGION_TAG_WIDTH-1:0]  accumulation_region_tag;
    reg  [ACCUMULATION_TABLE_ENTRIES*LINE_IN_REGION_WIDTH-1:0]         accumulation_trigger_line;
    reg  [ACCUMULATION_TABLE_ENTRIES*HISTORY_SET_WIDTH-1:0]         accumulation_history_set;
    reg  [ACCUMULATION_TABLE_ENTRIES*HISTORY_TAG_WIDTH-1:0]     accumulation_history_tag;
    reg  [ACCUMULATION_TABLE_ENTRIES*FOOTPRINT_WIDTH-1:0]     accumulation_footprint;
    reg  [ACCUMULATION_IDX_WIDTH-1:0]                 accumulation_ring_ptr;
    reg  [HISTORY_ENTRIES-1:0]                history_vld;
    reg  [HISTORY_ENTRIES*HISTORY_TAG_WIDTH-1:0]      history_tag;
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_trigger_line;
    reg  [HISTORY_ENTRIES*FOOTPRINT_WIDTH-1:0]      history_rest_mask;
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_first_line;
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_second_line;
    reg  [HISTORY_ENTRIES*BANKS-1:0]             history_first_bank;
    reg  [HISTORY_ENTRIES-1:0]                history_has_lines;
    reg  [HISTORY_SETS*WAY_WIDTH-1:0]           history_ring_way;
    reg                      decided_trigger_q;
    reg                      decided_trigger_load_q;
    reg                      way_any_hit_q;
    reg                      decided_promote_q;
    reg                      decided_discard_q;
    reg                      decided_end_q;
    reg                      decided_tick_q;
    reg                      decided_filter_clear_q;
    reg                      decided_filter_none_q;
    reg                      decided_accumulation_keep_q;
    reg                      decided_accumulation_none_q;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_q;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_victim_q;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_q;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_victim_q;
    reg  [REGION_TAG_WIDTH-1:0]  prev_region_tag_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         prev_line_q;
    reg  [HISTORY_SET_WIDTH-1:0]         prev_history_set_q;
    reg  [HISTORY_TAG_WIDTH-1:0]     prev_history_tag_q;
    reg  [FOOTPRINT_WIDTH-1:0]     prev_line_onehot_q;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_set_now;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_clear_now;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_set_now;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_clear_now;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_tick_now;
    reg  [LINE_IN_REGION_WIDTH-1:0]         promote_line;
    reg  [HISTORY_SET_WIDTH-1:0]         promote_history_set;
    reg  [HISTORY_TAG_WIDTH-1:0]     promote_history_tag;
    reg  [FOOTPRINT_WIDTH-1:0]     promote_line_onehot;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    write_source_sel;
    reg                      write_source_vld;
    reg  [LINE_IN_REGION_WIDTH-1:0]         write_source_line;
    reg  [HISTORY_SET_WIDTH-1:0]         write_source_set;
    reg  [HISTORY_TAG_WIDTH-1:0]     write_source_tag;
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_footprint;
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_line_onehot;
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_above;
    reg  [LINE_IN_REGION_WIDTH-1:0]         read_bit_number;
    reg  [LINE_IN_REGION_WIDTH-1:0]         end_entry_line;
    reg  [LINE_IN_REGION_WIDTH-1:0]         victim_entry_line;
    wire                     same_region_tag;
    wire                     same_line;
    wire                     same_promote_line;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_vld_after;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_vld_after;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_raw;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_raw;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_if_trigger;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_if_trigger;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_if_clear;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_raw;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_line_raw;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_if_promote;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_if_promote;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_if_end;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_if_tick;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_hit;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit;
    wire                     any_filter_hit;
    wire                     any_accumulation_hit;
    wire                     filter_same_line;
    wire                     accumulation_has_line;
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_victim;
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_victim;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_onehot;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_onehot;
    wire                     filter_free_seen;
    wire                     accumulation_free_seen;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_slots;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_slots;
    wire                     training_event;
    wire [FILTER_IDX_WIDTH-1:0]   filter_ring_ptr_moved;
    wire [ACCUMULATION_IDX_WIDTH-1:0]   accumulation_ring_ptr_moved;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_trigger;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_clear;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_none;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_promote;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_end;
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_none;
    wire                     do_promote;
    wire                     do_trigger;
    wire                     do_end_generation;
    wire                     do_filter_discard;
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_mask;
    wire                     accumulation_or_same_line;
    wire                     end_none;
    wire                     decided_filter_none_next;
    wire                     decided_accumulation_keep_next;
    wire                     decided_accumulation_none_next;
    wire                     decided_tick_next;
    reg  [HISTORY_SETS-1:0]      event_set_onehot;
    reg  [HISTORY_ENTRIES-1:0]     history_match;
    reg  [HISTORY_WAYS-1:0]      way_hit;
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_first_line;
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_second_line;
    reg  [HISTORY_WAYS*BANKS-1:0]   way_first_bank;
    reg  [HISTORY_WAYS*FOOTPRINT_WIDTH-1:0] way_rest_mask;
    reg  [HISTORY_WAYS-1:0]      way_hit_q;
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_first_line_q;
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_second_line_q;
    reg  [HISTORY_WAYS*BANKS-1:0]   way_first_bank_q;
    reg  [HISTORY_WAYS*FOOTPRINT_WIDTH-1:0] way_rest_mask_q;
    reg  [REGION_NUMBER_WIDTH-1:0]  trigger_region_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         trigger_line_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         s3_first_line;
    reg  [LINE_IN_REGION_WIDTH-1:0]         s3_second_line;
    reg  [BANKS-1:0]            s3_first_bank;
    reg  [FOOTPRINT_WIDTH-1:0]     s3_rest_mask;
    reg                      write_vld_q;
    reg  [HISTORY_SET_WIDTH-1:0]         write_set_q;
    reg  [HISTORY_TAG_WIDTH-1:0]     write_tag_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         write_line_q;
    reg  [FOOTPRINT_WIDTH-1:0]     write_footprint_q;
    reg  [HISTORY_SETS-1:0]      write_set_onehot;
    reg  [HISTORY_ENTRIES-1:0]     write_tag_match;
    reg  [FOOTPRINT_WIDTH-1:0]     write_line_onehot_q;
    reg  [FOOTPRINT_WIDTH-1:0]     write_above_q;
    reg  [FOOTPRINT_WIDTH-1:0]     write_lines;
    reg  [FOOTPRINT_WIDTH-1:0]     write_lines_above;
    wire [FOOTPRINT_WIDTH-1:0]     write_lowest_above;
    wire [FOOTPRINT_WIDTH-1:0]     write_second_above;
    wire [FOOTPRINT_WIDTH-1:0]     write_lines_below;
    wire [FOOTPRINT_WIDTH-1:0]     write_lowest_below;
    wire [FOOTPRINT_WIDTH-1:0]     write_second_below;
    reg  [FOOTPRINT_WIDTH-1:0]     write_second_onehot;
    reg  [FOOTPRINT_WIDTH-1:0]     write_first_onehot;
    wire                     write_any_above;
    wire                     write_two_above;
    wire                     write_any_below;
    reg  [LINE_IN_REGION_WIDTH-1:0]         first_bit_number;
    reg  [BANK_WIDTH-1:0]        first_bank_idx;
    reg  [LINE_IN_REGION_WIDTH-1:0]         second_bit_number;
    reg                      commit_vld_q;
    reg  [HISTORY_SETS-1:0]      commit_set_go_q;
    reg  [HISTORY_TAG_WIDTH-1:0]     commit_tag_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_line_q;
    reg  [FOOTPRINT_WIDTH-1:0]     commit_rest_mask_q;
    reg  [FOOTPRINT_WIDTH-1:0]     commit_first_onehot_q;
    reg  [FOOTPRINT_WIDTH-1:0]     commit_second_onehot_q;
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_first_line;
    reg  [BANKS-1:0]            commit_first_bank;
    reg                      commit_has_lines_q;
    reg  [HISTORY_ENTRIES-1:0]     commit_tag_match_q;
    wire [WAY_PICK_COPIES*HISTORY_ENTRIES-1:0] commit_write_copies;
    wire [HISTORY_ENTRIES-1:0]     commit_write;
    wire [HISTORY_SETS-1:0]      commit_ring_advance;
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_second_line;
    always @* begin : hash_proc
        integer lane_idx;
        integer bit_idx;
        lane_region_tag = {(BANKS*REGION_TAG_WIDTH){1'b0}};
        lane_history_set  = {(BANKS*HISTORY_SET_WIDTH){1'b0}};
        lane_history_tag = {(BANKS*HISTORY_TAG_WIDTH){1'b0}};
        evict_region_tag  = {(BANKS*REGION_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_pc_hash = {PC_HASH_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < PC_WIDTH; bit_idx = bit_idx + 1) begin
                lane_pc_hash[bit_idx % PC_HASH_WIDTH] = lane_pc_hash[bit_idx % PC_HASH_WIDTH]
                    ^ train_pc[lane_idx*PC_WIDTH + bit_idx];
            end
            region_to_fold = train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH];
            for (bit_idx = 0; bit_idx < REGION_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)] =
                    lane_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)]
                    ^ region_to_fold[bit_idx];
            end
            lane_history_key = {lane_pc_hash, train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH]};
            for (bit_idx = 0; bit_idx < HISTORY_KEY_WIDTH; bit_idx = bit_idx + 1) begin
                lane_history_set[lane_idx*HISTORY_SET_WIDTH + (bit_idx % HISTORY_SET_WIDTH)] =
                    lane_history_set[lane_idx*HISTORY_SET_WIDTH + (bit_idx % HISTORY_SET_WIDTH)]
                    ^ lane_history_key[bit_idx];
                lane_history_tag[lane_idx*HISTORY_TAG_WIDTH + ((bit_idx + 3) % HISTORY_TAG_WIDTH)] =
                    lane_history_tag[lane_idx*HISTORY_TAG_WIDTH + ((bit_idx + 3) % HISTORY_TAG_WIDTH)]
                    ^ lane_history_key[bit_idx];
            end
            region_to_fold = evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH];
            for (bit_idx = 0; bit_idx < REGION_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                evict_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)] =
                    evict_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)]
                    ^ region_to_fold[bit_idx];
            end
        end
    end
    assign train_ok    = train_valid & ~train_no_train;
    assign evict_ok    = evict_valid;
    assign train_fresh = (|train_ok) & pf_enable;
    assign evict_fresh = (|evict_ok) & pf_enable;
    always @* begin : lane_pick_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            train_pick_onehot[lane_idx] = train_ok[lane_idx]
                & ~(|(train_ok & train_before_mask_q[lane_idx*BANKS +: BANKS]));
            evict_pick_onehot[lane_idx] = evict_ok[lane_idx]
                & ~(|(evict_ok & evict_before_mask_q[lane_idx*BANKS +: BANKS]));
        end
        train_record = {TRAIN_RECORD_WIDTH{1'b0}};
        evict_record = {EVICT_RECORD_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                << train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH];
            evict_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                << evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH];
            train_record = train_record | ({TRAIN_RECORD_WIDTH{train_pick_onehot[lane_idx]}} & {
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH],
                lane_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                lane_history_set[lane_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH],
                lane_history_tag[lane_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]});
            evict_record = evict_record | ({EVICT_RECORD_WIDTH{evict_pick_onehot[lane_idx]}} & {
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH],
                evict_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]});
        end
    end
    always @* begin : before_mask_next_proc
        integer lane_idx;
        integer other_lane_idx;
        integer start_lane_idx;
        train_rotation_next = {train_rotation_onehot_q[BANKS-2:0], train_rotation_onehot_q[BANKS-1]};
        evict_rotation_next   = {evict_rotation_onehot_q[BANKS-2:0], evict_rotation_onehot_q[BANKS-1]};
        train_before_mask_next = {(BANKS*BANKS){1'b0}};
        evict_before_mask_next = {(BANKS*BANKS){1'b0}};
        reset_before_mask   = {(BANKS*BANKS){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (other_lane_idx = 0; other_lane_idx < BANKS; other_lane_idx = other_lane_idx + 1) begin
                for (start_lane_idx = 0; start_lane_idx < BANKS; start_lane_idx = start_lane_idx + 1) begin
                    lane_position  = lane_idx[PORT_IDX_WIDTH-1:0] - start_lane_idx[PORT_IDX_WIDTH-1:0];
                    other_position = other_lane_idx[PORT_IDX_WIDTH-1:0] - start_lane_idx[PORT_IDX_WIDTH-1:0];
                    if (other_position < lane_position) begin
                        train_before_mask_next[lane_idx*BANKS + other_lane_idx] =
                            train_before_mask_next[lane_idx*BANKS + other_lane_idx]
                            | train_rotation_next[start_lane_idx];
                        evict_before_mask_next[lane_idx*BANKS + other_lane_idx] =
                            evict_before_mask_next[lane_idx*BANKS + other_lane_idx]
                            | evict_rotation_next[start_lane_idx];
                        if (start_lane_idx == 0) begin
                            reset_before_mask[lane_idx*BANKS + other_lane_idx] = 1'b1;
                        end
                    end
                end
            end
        end
    end
    always @(posedge clk) begin : rotation_proc
        if (rst) begin
            train_rotation_onehot_q <= {{(BANKS-1){1'b0}}, 1'b1};
            evict_rotation_onehot_q   <= {{(BANKS-1){1'b0}}, 1'b1};
            train_before_mask_q  <= reset_before_mask;
            evict_before_mask_q  <= reset_before_mask;
        end
        else begin
            train_rotation_onehot_q <= train_rotation_next;
            evict_rotation_onehot_q   <= evict_rotation_next;
            train_before_mask_q  <= train_before_mask_next;
            evict_before_mask_q  <= evict_before_mask_next;
        end
    end
    assign train_waiting = train_fifo_vld | train_fresh;
    assign evict_waiting = evict_fifo_vld | evict_fresh;
    assign take_evict = take_evict_copies[TAKE_EVICT_COPIES-1];
    assign take_train  = train_waiting & ~take_evict;
    assign train_fifo_pop   = take_train & train_fifo_vld;
    assign evict_fifo_pop   = take_evict & evict_fifo_vld;
    assign train_fifo_push  = train_fresh & ~(take_train & ~train_fifo_vld);
    assign evict_fifo_push  = evict_fresh & ~(take_evict & ~evict_fifo_vld);
    l1d_pf3_fifo #(
        .WIDTH (TRAIN_RECORD_WIDTH),
        .DEPTH (TRAIN_FIFO_DEPTH)
    ) u_train_fifo (
        .clk        (clk),
        .rst        (rst),
        .stage_data (train_record),
        .push_valid (train_fifo_push),
        .pop_en     (train_fifo_pop),
        .head_valid (train_fifo_vld),
        .head_data  (train_fifo_head)
    );
    l1d_pf3_fifo #(
        .WIDTH (EVICT_RECORD_WIDTH),
        .DEPTH (EVICT_FIFO_DEPTH)
    ) u_evict_fifo (
        .clk        (clk),
        .rst        (rst),
        .stage_data (evict_record),
        .push_valid (evict_fifo_push),
        .pop_en     (evict_fifo_pop),
        .head_valid (evict_fifo_vld),
        .head_data  (evict_fifo_head)
    );
    assign train_fifo_line_onehot = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                    << train_fifo_head[REGION_TAG_WIDTH+HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    assign evict_fifo_line_onehot = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                    << evict_fifo_head[REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    always @* begin : s1_select_proc
        integer lane_idx;
        train_side = {EVENT_SIDE_WIDTH{1'b0}};
        evict_side = {EVENT_SIDE_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            train_side = train_side | ({EVENT_SIDE_WIDTH{train_pick_onehot[lane_idx]}} & {
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH],
                lane_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                lane_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]});
            evict_side = evict_side | ({EVENT_SIDE_WIDTH{evict_pick_onehot[lane_idx]}} & {
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH],
                evict_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                evict_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]});
        end
        if (train_fifo_vld) begin
            train_side = {train_fifo_head[TRAIN_RECORD_WIDTH-1 -: REGION_NUMBER_WIDTH],
                       train_fifo_head[REGION_TAG_WIDTH+HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: LINE_IN_REGION_WIDTH],
                       train_fifo_head[HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: REGION_TAG_WIDTH],
                       train_fifo_line_onehot};
        end
        if (evict_fifo_vld) begin
            evict_side = {evict_fifo_head[EVICT_RECORD_WIDTH-1 -: REGION_NUMBER_WIDTH],
                       evict_fifo_head[REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH],
                       evict_fifo_head[REGION_TAG_WIDTH-1:0],
                       evict_fifo_line_onehot};
        end
        history_set_pick  = {HISTORY_SET_WIDTH{train_fifo_vld}} & train_fifo_head[HISTORY_TAG_WIDTH +: HISTORY_SET_WIDTH];
        history_tag_pick = {HISTORY_TAG_WIDTH{train_fifo_vld}} & train_fifo_head[HISTORY_TAG_WIDTH-1:0];
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            history_set_pick = history_set_pick | ({HISTORY_SET_WIDTH{~train_fifo_vld & train_pick_onehot[lane_idx]}}
                       & lane_history_set[lane_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            history_tag_pick = history_tag_pick | ({HISTORY_TAG_WIDTH{~train_fifo_vld & train_pick_onehot[lane_idx]}}
                       & lane_history_tag[lane_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
        end
    end
    genvar take_copy_idx;
    generate
        for (take_copy_idx = 0; take_copy_idx < TAKE_EVICT_COPIES; take_copy_idx = take_copy_idx + 1) begin : g_take_evict_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (BANKS)) u_train_fresh_or (
                .rows (train_ok), .rows_or (train_fresh_copies[take_copy_idx])
            );
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (BANKS)) u_evict_fresh_or (
                .rows (evict_ok), .rows_or (evict_fresh_copies[take_copy_idx])
            );
            assign take_evict_copies[take_copy_idx] = (evict_fifo_vld | (evict_fresh_copies[take_copy_idx] & pf_enable))
                & (~(train_fifo_vld | (train_fresh_copies[take_copy_idx] & pf_enable)) | prefer_evict_q);
        end
    endgenerate
    l1d_pf3_mux2 #(.WIDTH (REGION_NUMBER_WIDTH)) u_region_mux (
        .sel (take_evict_copies[0]),
        .value_if_sel (evict_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH]),
        .value_if_not_sel (train_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH]),
        .selected_value (taken_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH])
    );
    l1d_pf3_mux2 #(.WIDTH (LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH)) u_line_tag_mux (
        .sel (take_evict_copies[1]),
        .value_if_sel (evict_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH]),
        .value_if_not_sel (train_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH]),
        .selected_value (taken_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH])
    );
    l1d_pf3_mux2 #(.WIDTH (FOOTPRINT_WIDTH)) u_line_onehot_mux (
        .sel (take_evict_copies[2]),
        .value_if_sel (evict_side[FOOTPRINT_WIDTH-1:0]),
        .value_if_not_sel (train_side[FOOTPRINT_WIDTH-1:0]),
        .selected_value (taken_side[FOOTPRINT_WIDTH-1:0])
    );
    assign taken_region  = taken_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH];
    assign taken_line    = taken_side[FOOTPRINT_WIDTH + REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    assign taken_region_tag    = taken_side[FOOTPRINT_WIDTH +: REGION_TAG_WIDTH];
    assign taken_history_set     = history_set_pick;
    assign taken_history_tag    = history_tag_pick;
    assign taken_line_onehot = taken_side[FOOTPRINT_WIDTH-1:0];
    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            prefer_evict_q <= 1'b0;
            event_vld_q       <= 1'b0;
        end
        else begin
            if (train_waiting && evict_waiting) begin
                prefer_evict_q <= ~prefer_evict_q;
            end
            event_vld_q <= (take_train | take_evict) & pf_enable;
        end
        event_is_evict_q    <= take_evict;
        event_region_q <= taken_region;
        event_line_q   <= taken_line;
        event_region_tag_q   <= taken_region_tag;
        event_history_set_q    <= taken_history_set;
        event_history_tag_q   <= taken_history_tag;
    end
    genvar register_copy_idx;
    generate
        for (register_copy_idx = 0; register_copy_idx < KEY_COPIES; register_copy_idx = register_copy_idx + 1) begin : g_key_copy
            l1d_pf3_rep #(.WIDTH (KEY_COPY_WIDTH)) u_key_copy_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   ({taken_history_tag, taken_line, taken_history_set}),
                .copy_q   (key_copy_word[register_copy_idx*KEY_COPY_WIDTH +: KEY_COPY_WIDTH])
            );
        end
        for (register_copy_idx = 0; register_copy_idx < TAG_COPIES; register_copy_idx = register_copy_idx + 1) begin : g_tag_copy
            l1d_pf3_rep #(.WIDTH (TAG_COPY_WIDTH)) u_tag_copy_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   ({taken_region_tag, taken_line}),
                .copy_q   (tag_copy_word[register_copy_idx*TAG_COPY_WIDTH +: TAG_COPY_WIDTH])
            );
            l1d_pf3_rep #(.WIDTH (FOOTPRINT_WIDTH)) u_line_onehot_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   (taken_line_onehot),
                .copy_q   (line_onehot_copies[register_copy_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH])
            );
        end
    endgenerate
    assign filter_set_now  = filter_victim_q & {FILTER_TABLE_ENTRIES{decided_trigger_q}};
    assign filter_clear_now  = filter_hit_q & {FILTER_TABLE_ENTRIES{decided_promote_q | decided_discard_q}};
    assign accumulation_set_now  = accumulation_victim_q & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}};
    assign accumulation_clear_now  = accumulation_hit_q & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}};
    assign accumulation_tick_now = accumulation_hit_q & {ACCUMULATION_TABLE_ENTRIES{decided_tick_q}};
    always @* begin : table_read_proc
        integer entry_idx;
        promote_line = {LINE_IN_REGION_WIDTH{1'b0}};
        promote_line_onehot = {FOOTPRINT_WIDTH{1'b0}};
        promote_history_set = {HISTORY_SET_WIDTH{1'b0}};
        promote_history_tag = {HISTORY_TAG_WIDTH{1'b0}};
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            promote_line = promote_line | ({LINE_IN_REGION_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            promote_line_onehot = promote_line_onehot | ({FOOTPRINT_WIDTH{filter_hit_q[entry_idx]}}
                      & ({{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                         << filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]));
            promote_history_set = promote_history_set | ({HISTORY_SET_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            promote_history_tag = promote_history_tag | ({HISTORY_TAG_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
        end
        write_source_sel  = decided_end_q ? accumulation_hit_q : accumulation_victim_q;
        write_source_vld  = 1'b0;
        write_source_line = {LINE_IN_REGION_WIDTH{1'b0}};
        write_source_set = {HISTORY_SET_WIDTH{1'b0}};
        write_source_tag = {HISTORY_TAG_WIDTH{1'b0}};
        write_source_footprint  = {FOOTPRINT_WIDTH{1'b0}};
        end_entry_line = {LINE_IN_REGION_WIDTH{1'b0}};
        victim_entry_line = {LINE_IN_REGION_WIDTH{1'b0}};
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            write_source_vld  = write_source_vld | (write_source_sel[entry_idx] & accumulation_vld[entry_idx]);
            end_entry_line = end_entry_line | ({LINE_IN_REGION_WIDTH{accumulation_hit_q[entry_idx]}}
                         & accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            victim_entry_line = victim_entry_line | ({LINE_IN_REGION_WIDTH{accumulation_victim_q[entry_idx]}}
                         & accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            write_source_set = write_source_set | ({HISTORY_SET_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            write_source_tag = write_source_tag | ({HISTORY_TAG_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
            write_source_footprint  = write_source_footprint | ({FOOTPRINT_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
        end
        write_source_line = decided_end_q ? end_entry_line : victim_entry_line;
        for (entry_idx = 0; entry_idx < FOOTPRINT_WIDTH; entry_idx = entry_idx + 1) begin
            read_bit_number          = entry_idx[LINE_IN_REGION_WIDTH-1:0];
            write_source_line_onehot[entry_idx] = decided_end_q ? (read_bit_number == end_entry_line)
                                           : (read_bit_number == victim_entry_line);
            write_source_above[entry_idx]    = decided_end_q ? (read_bit_number > end_entry_line)
                                           : (read_bit_number > victim_entry_line);
        end
    end
    assign same_region_tag   = (prev_region_tag_q == event_region_tag_q);
    assign same_line   = (prev_line_q == event_line_q);
    assign same_promote_line = (promote_line == event_line_q);
    assign filter_vld_after    = (filter_vld & ~filter_clear_now) | filter_set_now;
    assign accumulation_vld_after    = (accumulation_vld & ~accumulation_clear_now) | accumulation_set_now;
    always @* begin : s2_cam_proc
        integer entry_idx;
        integer copy_idx;
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / FILTER_PER_TAG_COPY;
            filter_hit_raw[entry_idx] = filter_vld[entry_idx]
                & (filter_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH + LINE_IN_REGION_WIDTH +: REGION_TAG_WIDTH]);
            filter_same_line_raw[entry_idx] = (filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH +: LINE_IN_REGION_WIDTH]);
            filter_hit_if_trigger[entry_idx] = filter_victim_q[entry_idx] ? same_region_tag
                                                  : filter_hit_raw[entry_idx];
            filter_same_line_if_trigger[entry_idx] = filter_victim_q[entry_idx] ? same_line
                                                  : filter_same_line_raw[entry_idx];
            filter_hit_if_clear[entry_idx] = filter_hit_raw[entry_idx] & ~filter_hit_q[entry_idx];
        end
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / ACCUMULATION_PER_TAG_COPY;
            accumulation_hit_raw[entry_idx] = accumulation_vld[entry_idx]
                & (accumulation_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH + LINE_IN_REGION_WIDTH +: REGION_TAG_WIDTH]);
            accumulation_has_line_raw[entry_idx] = |(accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                                    & line_onehot_copies[copy_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
            accumulation_hit_if_promote[entry_idx] = accumulation_victim_q[entry_idx] ? same_region_tag
                                                  : accumulation_hit_raw[entry_idx];
            accumulation_has_if_promote[entry_idx] = accumulation_victim_q[entry_idx] ? (same_promote_line | same_line)
                                                  : accumulation_has_line_raw[entry_idx];
            accumulation_hit_if_end[entry_idx] = accumulation_hit_raw[entry_idx] & ~accumulation_hit_q[entry_idx];
            accumulation_has_if_tick[entry_idx] = accumulation_has_line_raw[entry_idx]
                                | (accumulation_hit_q[entry_idx] & same_line);
        end
        for (entry_idx = 0; entry_idx < HISTORY_SETS; entry_idx = entry_idx + 1) begin
            copy_idx = (entry_idx * HISTORY_WAYS) / ENTRIES_PER_KEY_COPY;
            event_set_onehot[entry_idx] = (key_copy_word[copy_idx*KEY_COPY_WIDTH +: HISTORY_SET_WIDTH]
                                 == entry_idx[HISTORY_SET_WIDTH-1:0]);
        end
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / ENTRIES_PER_KEY_COPY;
            history_match[entry_idx] = history_vld[entry_idx] & history_has_lines[entry_idx]
                & (history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]
                   == key_copy_word[copy_idx*KEY_COPY_WIDTH + LINE_IN_REGION_WIDTH + HISTORY_SET_WIDTH +: HISTORY_TAG_WIDTH])
                & (history_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                   == key_copy_word[copy_idx*KEY_COPY_WIDTH + HISTORY_SET_WIDTH +: LINE_IN_REGION_WIDTH]);
        end
    end
    assign filter_hit = (filter_hit_if_trigger & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                  | (filter_hit_if_clear & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                  | (filter_hit_raw   & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign accumulation_hit = (accumulation_hit_if_promote & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}})
                  | (accumulation_hit_if_end & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}})
                  | (accumulation_hit_raw   & {ACCUMULATION_TABLE_ENTRIES{decided_accumulation_keep_q}});
    assign any_filter_hit = (decided_trigger_q & (|filter_hit_if_trigger)) | (decided_filter_clear_q & (|filter_hit_if_clear))
                  | (decided_filter_none_q & (|filter_hit_raw));
    assign any_accumulation_hit = (decided_promote_q & (|accumulation_hit_if_promote)) | (decided_end_q & (|accumulation_hit_if_end))
                  | (decided_accumulation_keep_q & (|accumulation_hit_raw));
    assign filter_same_line = (decided_trigger_q & (|(filter_hit_if_trigger & filter_same_line_if_trigger)))
                        | (decided_filter_clear_q & (|(filter_hit_if_clear & filter_same_line_raw)))
                        | (decided_filter_none_q & (|(filter_hit_raw & filter_same_line_raw)));
    assign accumulation_has_line = (decided_promote_q & (|(accumulation_hit_if_promote & accumulation_has_if_promote)))
                     | (decided_end_q & (|(accumulation_hit_if_end & accumulation_has_line_raw)))
                     | (decided_tick_q & (|(accumulation_hit_raw & accumulation_has_if_tick)))
                     | (decided_accumulation_none_q & (|(accumulation_hit_raw & accumulation_has_line_raw)));
    always @* begin : s2_way_proc
        integer set_idx;
        integer way_idx;
        integer entry_idx;
        way_hit    = {HISTORY_WAYS{1'b0}};
        way_first_line  = {(HISTORY_WAYS*LINE_IN_REGION_WIDTH){1'b0}};
        way_second_line = {(HISTORY_WAYS*LINE_IN_REGION_WIDTH){1'b0}};
        way_first_bank  = {(HISTORY_WAYS*BANKS){1'b0}};
        way_rest_mask   = {(HISTORY_WAYS*FOOTPRINT_WIDTH){1'b0}};
        for (set_idx = 0; set_idx < HISTORY_SETS; set_idx = set_idx + 1) begin
            for (way_idx = 0; way_idx < HISTORY_WAYS; way_idx = way_idx + 1) begin
                entry_idx = set_idx * HISTORY_WAYS + way_idx;
                way_hit[way_idx] = way_hit[way_idx]
                    | (event_set_onehot[set_idx] & history_match[entry_idx]);
                way_first_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH] =
                    way_first_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                    | ({LINE_IN_REGION_WIDTH{event_set_onehot[set_idx]}}
                       & history_first_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
                way_second_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH] =
                    way_second_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                    | ({LINE_IN_REGION_WIDTH{event_set_onehot[set_idx]}}
                       & history_second_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
                way_first_bank[way_idx*BANKS +: BANKS] = way_first_bank[way_idx*BANKS +: BANKS]
                    | ({BANKS{event_set_onehot[set_idx]}} & history_first_bank[entry_idx*BANKS +: BANKS]);
                way_rest_mask[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                    way_rest_mask[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                    | ({FOOTPRINT_WIDTH{event_set_onehot[set_idx]}}
                       & history_rest_mask[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
            end
        end
    end
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_trigger (
        .in_bits (~(filter_vld | filter_victim_q)), .lowest_onehot (filter_free_if_trigger), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_clear (
        .in_bits (~(filter_vld & ~filter_hit_q)), .lowest_onehot (filter_free_if_clear), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_none (
        .in_bits (~filter_vld), .lowest_onehot (filter_free_if_none), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_promote (
        .in_bits (~(accumulation_vld | accumulation_victim_q)), .lowest_onehot (accumulation_free_if_promote), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_end (
        .in_bits (~(accumulation_vld & ~accumulation_hit_q)), .lowest_onehot (accumulation_free_if_end), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_none (
        .in_bits (~accumulation_vld), .lowest_onehot (accumulation_free_if_none), .second_lowest_onehot (),
        .any_set (), .two_or_more_set ()
    );
    assign filter_free_onehot  = (filter_free_if_trigger & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                        | (filter_free_if_clear & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                        | (filter_free_if_none & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign filter_free_slots = (~(filter_vld | filter_victim_q) & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                        | (~(filter_vld & ~filter_hit_q) & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                        | (~filter_vld & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign filter_free_seen = |filter_free_slots;
    assign accumulation_free_onehot  = (accumulation_free_if_promote & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}})
                        | (accumulation_free_if_end & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}})
                        | (accumulation_free_if_none & {ACCUMULATION_TABLE_ENTRIES{decided_accumulation_keep_q}});
    assign accumulation_free_slots = (~(accumulation_vld | accumulation_victim_q) & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}})
                        | (~(accumulation_vld & ~accumulation_hit_q) & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}})
                        | (~accumulation_vld & {ACCUMULATION_TABLE_ENTRIES{decided_accumulation_keep_q}});
    assign accumulation_free_seen = |accumulation_free_slots;
    assign training_event = event_vld_q & ~event_is_evict_q;
    assign filter_ring_ptr_moved = training_event ? (filter_ring_ptr + 1'b1) : filter_ring_ptr;
    assign accumulation_ring_ptr_moved = training_event ? (accumulation_ring_ptr + 1'b1) : accumulation_ring_ptr;
    always @* begin : s2_victim_proc
        filter_victim = filter_free_onehot;
        accumulation_victim = accumulation_free_onehot;
        if (!filter_free_seen) begin
            filter_victim[filter_ring_ptr] = 1'b1;
        end
        if (!accumulation_free_seen) begin
            accumulation_victim[accumulation_ring_ptr] = 1'b1;
        end
    end
    assign do_promote    = event_vld_q & ~event_is_evict_q & ~any_accumulation_hit & any_filter_hit & ~filter_same_line;
    assign do_trigger    = event_vld_q & ~event_is_evict_q & ~any_accumulation_hit & ~any_filter_hit;
    assign do_end_generation    = event_vld_q & event_is_evict_q & any_accumulation_hit & accumulation_has_line;
    assign do_filter_discard = event_vld_q & event_is_evict_q & ~any_accumulation_hit & any_filter_hit;
    assign filter_same_line_mask   = (filter_hit_if_trigger & filter_same_line_if_trigger   & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                       | (filter_hit_if_clear & filter_same_line_raw & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                       | (filter_hit_raw   & filter_same_line_raw & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign accumulation_or_same_line  = |{accumulation_hit, filter_same_line_mask};
    assign end_none    = ~any_accumulation_hit | ~accumulation_has_line;
    assign decided_filter_none_next = ~event_vld_q | (event_is_evict_q ? (any_accumulation_hit | ~any_filter_hit) : accumulation_or_same_line);
    assign decided_accumulation_keep_next = ~event_vld_q | (event_is_evict_q ? end_none : (~any_filter_hit | accumulation_or_same_line));
    assign decided_accumulation_none_next = ~event_vld_q
                       | (event_is_evict_q ? end_none : (~any_accumulation_hit & (~any_filter_hit | filter_same_line)));
    assign decided_tick_next    = event_vld_q & ~event_is_evict_q & any_accumulation_hit;
    always @* begin : s3_way_select_proc
        integer way_idx;
        s3_first_line  = {LINE_IN_REGION_WIDTH{1'b0}};
        s3_second_line = {LINE_IN_REGION_WIDTH{1'b0}};
        s3_first_bank  = {BANKS{1'b0}};
        s3_rest_mask   = {FOOTPRINT_WIDTH{1'b0}};
        for (way_idx = 0; way_idx < HISTORY_WAYS; way_idx = way_idx + 1) begin
            s3_first_line  = s3_first_line | ({LINE_IN_REGION_WIDTH{way_hit_q[way_idx]}}
                        & way_first_line_q[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            s3_second_line = s3_second_line | ({LINE_IN_REGION_WIDTH{way_hit_q[way_idx]}}
                        & way_second_line_q[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            s3_first_bank  = s3_first_bank | ({BANKS{way_hit_q[way_idx]}}
                        & way_first_bank_q[way_idx*BANKS +: BANKS]);
            s3_rest_mask   = s3_rest_mask | ({FOOTPRINT_WIDTH{way_hit_q[way_idx]}}
                        & way_rest_mask_q[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
        end
    end
    assign load_valid      = decided_trigger_load_q & way_any_hit_q;
    assign load_region     = trigger_region_q;
    assign load_trigger_line       = trigger_line_q;
    assign load_first_line      = s3_first_line;
    assign load_first_bank_onehot = s3_first_bank;
    assign load_second_line     = s3_second_line;
    assign load_rest_mask       = s3_rest_mask;
    always @(posedge clk) begin : table_proc
        integer entry_idx;
        if (rst) begin
            filter_vld  <= {FILTER_TABLE_ENTRIES{1'b0}};
            accumulation_vld  <= {ACCUMULATION_TABLE_ENTRIES{1'b0}};
            filter_ring_ptr <= {FILTER_IDX_WIDTH{1'b0}};
            accumulation_ring_ptr <= {ACCUMULATION_IDX_WIDTH{1'b0}};
            decided_trigger_q <= 1'b0;
            decided_trigger_load_q <= 1'b0;
            decided_promote_q <= 1'b0;
            decided_discard_q <= 1'b0;
            decided_end_q  <= 1'b0;
            decided_tick_q <= 1'b0;
            decided_filter_clear_q    <= 1'b0;
            decided_filter_none_q <= 1'b1;
            decided_accumulation_keep_q <= 1'b1;
            decided_accumulation_none_q <= 1'b1;
            write_vld_q   <= 1'b0;
        end
        else begin
            if (!filter_free_seen) begin
                filter_ring_ptr <= filter_ring_ptr_moved;
            end
            if (!accumulation_free_seen) begin
                accumulation_ring_ptr <= accumulation_ring_ptr_moved;
            end
            decided_trigger_q <= do_trigger;
            decided_trigger_load_q <= do_trigger;
            decided_promote_q <= do_promote;
            decided_discard_q <= do_filter_discard;
            decided_end_q  <= do_end_generation;
            decided_tick_q <= decided_tick_next;
            decided_filter_clear_q    <= do_promote | do_filter_discard;
            decided_filter_none_q <= decided_filter_none_next;
            decided_accumulation_keep_q <= decided_accumulation_keep_next;
            decided_accumulation_none_q <= decided_accumulation_none_next;
            filter_vld <= filter_vld_after;
            accumulation_vld <= accumulation_vld_after;
            write_vld_q  <= decided_end_q | (decided_promote_q & write_source_vld);
        end
        filter_hit_q  <= filter_hit;
        filter_victim_q  <= filter_victim;
        accumulation_hit_q  <= accumulation_hit;
        accumulation_victim_q  <= accumulation_victim;
        prev_region_tag_q    <= event_region_tag_q;
        prev_line_q    <= event_line_q;
        prev_history_set_q     <= event_history_set_q;
        prev_history_tag_q    <= event_history_tag_q;
        prev_line_onehot_q <= line_onehot_copies[FOOTPRINT_WIDTH-1:0];
        way_hit_q    <= way_hit;
        way_any_hit_q    <= |way_hit;
        way_first_line_q  <= way_first_line;
        way_second_line_q <= way_second_line;
        way_first_bank_q  <= way_first_bank;
        way_rest_mask_q   <= way_rest_mask;
        trigger_region_q    <= event_region_q;
        trigger_line_q      <= event_line_q;
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            if (filter_set_now[entry_idx]) begin
                filter_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH] <= prev_region_tag_q;
                filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]              <= prev_line_q;
                filter_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]              <= prev_history_set_q;
                filter_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]      <= prev_history_tag_q;
            end
        end
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            if (accumulation_set_now[entry_idx]) begin
                accumulation_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH] <= prev_region_tag_q;
                accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]              <= promote_line;
                accumulation_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]              <= promote_history_set;
                accumulation_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]      <= promote_history_tag;
                accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]       <= promote_line_onehot | prev_line_onehot_q;
            end
            else if (accumulation_tick_now[entry_idx]) begin
                accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] <=
                    accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] | prev_line_onehot_q;
            end
        end
        write_set_q  <= write_source_set;
        write_tag_q <= write_source_tag;
        write_line_q    <= write_source_line;
        write_line_onehot_q <= write_source_line_onehot;
        write_above_q    <= write_source_above;
        write_footprint_q     <= write_source_footprint;
    end
    always @* begin : write_match_proc
        integer entry_idx;
        for (entry_idx = 0; entry_idx < HISTORY_SETS; entry_idx = entry_idx + 1) begin
            write_set_onehot[entry_idx] = (write_set_q == entry_idx[HISTORY_SET_WIDTH-1:0]);
        end
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_vld_q && commit_write[entry_idx]) begin
                write_tag_match[entry_idx] = (commit_tag_q == write_tag_q);
            end
            else begin
                write_tag_match[entry_idx] = history_vld[entry_idx]
                    & (history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH] == write_tag_q);
            end
        end
    end
    always @* begin : write_mask_proc
        write_lines   = write_footprint_q & ~write_line_onehot_q;
        write_lines_above = write_lines & write_above_q;
    end
    assign write_lines_below = write_lines & ~write_above_q;
    l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_write_above_first (
        .in_bits (write_lines_above), .lowest_onehot (write_lowest_above), .second_lowest_onehot (write_second_above),
        .any_set (write_any_above), .two_or_more_set (write_two_above)
    );
    l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_write_below_first (
        .in_bits (write_lines_below), .lowest_onehot (write_lowest_below), .second_lowest_onehot (write_second_below),
        .any_set (write_any_below), .two_or_more_set ()
    );
    always @* begin : write_first_proc
        write_first_onehot  = write_any_above ? write_lowest_above : write_lowest_below;
        write_second_onehot = write_two_above  ? write_second_above
                    : (write_any_above ? write_lowest_below : write_second_below);
    end
    always @(posedge clk) begin : write_reg_proc
        if (rst) begin
            commit_vld_q    <= 1'b0;
            commit_set_go_q <= {HISTORY_SETS{1'b0}};
        end
        else begin
            commit_vld_q    <= write_vld_q;
            commit_set_go_q <= write_set_onehot & {HISTORY_SETS{write_vld_q}};
        end
        commit_tag_q   <= write_tag_q;
        commit_line_q   <= write_line_q;
        commit_rest_mask_q   <= write_lines & ~write_first_onehot;
        commit_first_onehot_q  <= write_first_onehot;
        commit_second_onehot_q <= write_second_onehot;
        commit_has_lines_q     <= write_any_above | write_any_below;
        commit_tag_match_q <= write_tag_match;
    end
    always @* begin : commit_encode_proc
        integer bit_idx;
        commit_first_line  = {LINE_IN_REGION_WIDTH{1'b0}};
        commit_second_line = {LINE_IN_REGION_WIDTH{1'b0}};
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            first_bit_number = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            commit_first_line  = commit_first_line | ({LINE_IN_REGION_WIDTH{commit_first_onehot_q[bit_idx]}} & first_bit_number);
            second_bit_number = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            commit_second_line = commit_second_line | ({LINE_IN_REGION_WIDTH{commit_second_onehot_q[bit_idx]}} & second_bit_number);
        end
        commit_first_bank = {BANKS{1'b0}};
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            first_bank_idx = bit_idx[BANK_WIDTH-1:0];
            commit_first_bank[first_bank_idx] = commit_first_bank[first_bank_idx] | commit_first_onehot_q[bit_idx];
        end
    end
    genvar history_set_idx;
    genvar way_pick_copy_idx;
    generate
        for (history_set_idx = 0; history_set_idx < HISTORY_SETS; history_set_idx = history_set_idx + 1) begin : g_way_set
            for (way_pick_copy_idx = 0; way_pick_copy_idx < WAY_PICK_COPIES; way_pick_copy_idx = way_pick_copy_idx + 1) begin : g_way_pick_copy
                if (way_pick_copy_idx == 0) begin : g_main
                    l1d_pf3_sms_way_pick #(.WAYS (HISTORY_WAYS)) u_way_pick (
                        .set_write    (commit_set_go_q[history_set_idx]),
                        .tag_match (commit_tag_match_q[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .way_valid (history_vld[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_way_idx  (history_ring_way[history_set_idx*WAY_WIDTH +: WAY_WIDTH]),
                        .way_write (commit_write_copies[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_advance  (commit_ring_advance[history_set_idx])
                    );
                end
                else begin : g_extra
                    l1d_pf3_sms_way_pick #(.WAYS (HISTORY_WAYS)) u_way_pick (
                        .set_write    (commit_set_go_q[history_set_idx]),
                        .tag_match (commit_tag_match_q[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .way_valid (history_vld[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_way_idx  (history_ring_way[history_set_idx*WAY_WIDTH +: WAY_WIDTH]),
                        .way_write (commit_write_copies[way_pick_copy_idx*HISTORY_ENTRIES
                                               + history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_advance  ()
                    );
                end
            end
        end
    endgenerate
    assign commit_write = commit_write_copies[HISTORY_ENTRIES-1:0];
    always @(posedge clk) begin : history_proc
        integer entry_idx;
        integer set_idx;
        if (rst) begin
            history_vld <= {HISTORY_ENTRIES{1'b0}};
            history_ring_way <= {(HISTORY_SETS*WAY_WIDTH){1'b0}};
        end
        else begin
            for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
                if (commit_write[entry_idx]) begin
                    history_vld[entry_idx] <= 1'b1;
                end
            end
            for (set_idx = 0; set_idx < HISTORY_SETS; set_idx = set_idx + 1) begin
                if (commit_ring_advance[set_idx]) begin
                    history_ring_way[set_idx*WAY_WIDTH +: WAY_WIDTH] <=
                        history_ring_way[set_idx*WAY_WIDTH +: WAY_WIDTH] + 1'b1;
                end
            end
        end
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_write[entry_idx]) begin
                history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]  <= commit_tag_q;
                history_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]         <= commit_line_q;
                history_first_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]        <= commit_first_line;
                history_second_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]       <= commit_second_line;
                history_first_bank[entry_idx*BANKS +: BANKS]              <= commit_first_bank;
                history_has_lines[entry_idx]                          <= commit_has_lines_q;
            end
        end
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_write_copies[HISTORY_ENTRIES + entry_idx]) begin
                history_rest_mask[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_HALF] <= commit_rest_mask_q[FOOTPRINT_HALF-1:0];
            end
            if (commit_write_copies[2*HISTORY_ENTRIES + entry_idx]) begin
                history_rest_mask[entry_idx*FOOTPRINT_WIDTH + FOOTPRINT_HALF +: FOOTPRINT_WIDTH - FOOTPRINT_HALF]
                    <= commit_rest_mask_q[FOOTPRINT_WIDTH-1:FOOTPRINT_HALF];
            end
        end
    end
endmodule
`default_nettype wire
`endif
