`default_nettype none
`include "l1d_defines.vh"
module l1d_victim_cache #(`L1D_PARAMS) (
    clk, rst,
    lookup_line_addr_next, lookup_line_addr, lookup_hit, lookup_slot, lookup_slot_state, lookup_line_data, lookup_dirty, lookup_shared,
    lookup_byte_offset_next, lookup_access_size_next, lookup_load_data,
    victim_slot_available, victim_slot_index,
    insert_valid, insert_slot, insert_line_addr, insert_line_data, insert_dirty, insert_shared, insert_as_writeback_pending,
    swap_start_valid, swap_start_slot,
    release_valid, release_slot,
    snoop_hit_valid, snoop_hit_slot, snoop_invalidate,
    drain_enable,
    writeback_req_valid, writeback_req_ready, writeback_req_line_addr, writeback_req_slot_id, writeback_req_data,
    writeback_done_valid, writeback_done_slot_id,
    all_slots_free, slot_freed_pulses,
    writeback_pending_mask, slot_line_addr_flat
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SLOTS = VC_SLOTS;
    localparam AGE_GROUPS = 4;
    input  wire                   clk;
    input  wire                   rst;
    input  wire [LINE_ADDR_WIDTH-1:0] lookup_line_addr_next;
    input  wire [LINE_ADDR_WIDTH-1:0] lookup_line_addr;
    output wire                   lookup_hit;
    output wire [VC_ID_WIDTH-1:0]     lookup_slot;
    output wire [2:0]             lookup_slot_state;
    output wire [LINE_WIDTH-1:0]      lookup_line_data;
    output wire                   lookup_dirty;
    output wire                   lookup_shared;
    input  wire [OFFSET_WIDTH-1:0]      lookup_byte_offset_next;
    input  wire [ACCESS_SIZE_WIDTH-1:0] lookup_access_size_next;
    output wire [WRITE_DATA_WIDTH-1:0]  lookup_load_data;
    output wire                   victim_slot_available;
    output wire [VC_ID_WIDTH-1:0]     victim_slot_index;
    input  wire                   insert_valid;
    input  wire [VC_ID_WIDTH-1:0]     insert_slot;
    input  wire [LINE_ADDR_WIDTH-1:0] insert_line_addr;
    input  wire [LINE_WIDTH-1:0]      insert_line_data;
    input  wire                   insert_dirty;
    input  wire                   insert_shared;
    input  wire                   insert_as_writeback_pending;
    input  wire                   swap_start_valid;
    input  wire [VC_ID_WIDTH-1:0]     swap_start_slot;
    input  wire                   release_valid;
    input  wire [VC_ID_WIDTH-1:0]     release_slot;
    input  wire                   snoop_hit_valid;
    input  wire [VC_ID_WIDTH-1:0]     snoop_hit_slot;
    input  wire                   snoop_invalidate;
    input  wire                   drain_enable;
    output wire                   writeback_req_valid;
    input  wire                   writeback_req_ready;
    output wire [LINE_ADDR_WIDTH-1:0] writeback_req_line_addr;
    output wire [VC_ID_WIDTH-1:0]     writeback_req_slot_id;
    output wire [LINE_WIDTH-1:0]      writeback_req_data;
    input  wire                   writeback_done_valid;
    input  wire [VC_ID_WIDTH-1:0]     writeback_done_slot_id;
    output wire                   all_slots_free;
    output reg  [SLOTS-1:0]           slot_freed_pulses;
    output wire [SLOTS-1:0]           writeback_pending_mask;
    output wire [SLOTS*LINE_ADDR_WIDTH-1:0] slot_line_addr_flat;
    reg [1:0]             slot_state   [0:SLOTS-1];
    reg [LINE_ADDR_WIDTH-1:0] slot_line_addr   [0:SLOTS-1];
    reg                   slot_dirty  [0:SLOTS-1];
    reg                   slot_shared  [0:SLOTS-1];
    reg                   slot_wb_sent  [0:SLOTS-1];
    reg [LINE_WIDTH-1:0]      slot_line_data [0:SLOTS-1];
    wire [SLOTS-1:0]             slot_in_use, free_candidate, clean_candidate, dirty_candidate, wb_pend_candidate;
    reg  [SLOTS-1:0]             slot_in_use_q;
    wire [SLOTS-1:0]             slot_excluded;
    wire [SLOTS-1:0]             slot_takes_victim;
    wire [SLOTS-1:0]             swap_slot_onehot;
    wire [SLOTS-1:0]             snoop_slot_onehot;
    wire                     available_if_none;
    wire                     available_if_swap;
    wire                     available_if_snoop;
    wire                     available_if_both;
    genvar slot_idx;
    generate
        for (slot_idx = 0; slot_idx < SLOTS; slot_idx = slot_idx + 1) begin : g_slot
            assign slot_excluded[slot_idx]     = (swap_start_valid && (swap_start_slot == slot_idx)) || (snoop_hit_valid && (snoop_hit_slot == slot_idx));
            assign slot_in_use[slot_idx]   = slot_in_use_q[slot_idx];
            assign free_candidate[slot_idx]  = !slot_in_use_q[slot_idx] && !slot_excluded[slot_idx];
            assign clean_candidate[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) && !slot_dirty[slot_idx] && !slot_excluded[slot_idx];
            assign dirty_candidate[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) &&  slot_dirty[slot_idx] && !slot_excluded[slot_idx];
            assign wb_pend_candidate[slot_idx]  = ({1'b0, slot_state[slot_idx]} == VC_SLOT_WB_PEND) && !slot_wb_sent[slot_idx];
            assign slot_takes_victim[slot_idx] = !slot_in_use_q[slot_idx] || (({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) && !slot_dirty[slot_idx]);
            assign swap_slot_onehot[slot_idx]  = (swap_start_slot == slot_idx);
            assign snoop_slot_onehot[slot_idx] = (snoop_hit_slot == slot_idx);
            assign writeback_pending_mask[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_WB_PEND);
            assign slot_line_addr_flat[slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] = slot_line_addr[slot_idx];
        end
    endgenerate
    reg  [SLOTS-1:0] lookup_line_match_q;
    wire [SLOTS-1:0] lookup_slot_match = lookup_line_match_q & slot_in_use_q;
    wire [SLOTS-1:0] lookup_match = lookup_slot_match;
    reg  [SLOTS-1:0] lookup_first_onehot;
    reg  [VC_ID_WIDTH-1:0] lookup_first_idx;
    integer      lookup_slot_idx;
    always @* begin
        lookup_first_idx  = {VC_ID_WIDTH{1'b0}};
        for (lookup_slot_idx = 0; lookup_slot_idx < SLOTS; lookup_slot_idx = lookup_slot_idx + 1) begin
            lookup_first_onehot[lookup_slot_idx] = lookup_match[lookup_slot_idx] & ~|(lookup_match & ((1 << lookup_slot_idx) - 1));
            if (lookup_first_onehot[lookup_slot_idx]) lookup_first_idx = lookup_first_idx | lookup_slot_idx[VC_ID_WIDTH-1:0];
        end
    end
    assign lookup_hit  = |lookup_match;
    assign lookup_slot = lookup_first_idx;
    wire [SLOTS-1:0] lookup_pick_onehot = {lookup_first_onehot[SLOTS-1:1], lookup_match[0] | ~|lookup_match[SLOTS-1:1]};
    reg  [2:0]        lookup_state_pick;
    reg               lookup_dirty_pick, lookup_shared_pick;
    always @* begin
        lookup_state_pick = 3'd0;  lookup_dirty_pick = 1'b0;  lookup_shared_pick = 1'b0;
        for (lookup_slot_idx = 0; lookup_slot_idx < SLOTS; lookup_slot_idx = lookup_slot_idx + 1) begin
            lookup_state_pick   = lookup_state_pick   | ({3{lookup_pick_onehot[lookup_slot_idx]}}      & {1'b0, slot_state[lookup_slot_idx]});
            lookup_dirty_pick  = lookup_dirty_pick  | (lookup_pick_onehot[lookup_slot_idx] & slot_dirty[lookup_slot_idx]);
            lookup_shared_pick  = lookup_shared_pick  | (lookup_pick_onehot[lookup_slot_idx] & slot_shared[lookup_slot_idx]);
        end
    end
    assign lookup_slot_state = lookup_state_pick;
    assign lookup_dirty      = lookup_dirty_pick;
    assign lookup_shared     = lookup_shared_pick;
    function [SLOTS-1:0] find_lowest_onehot;
        input [SLOTS-1:0] pick_slot;
        integer bit_idx;
        reg lower_bit_seen;
        begin
            lower_bit_seen = 1'b0;
            for (bit_idx = 0; bit_idx < SLOTS; bit_idx = bit_idx + 1) begin
                find_lowest_onehot[bit_idx] = pick_slot[bit_idx] & ~lower_bit_seen;
                lower_bit_seen         = lower_bit_seen | pick_slot[bit_idx];
            end
        end
    endfunction
    function [VC_ID_WIDTH-1:0] encode_onehot;
        input [SLOTS-1:0] pick_slot;
        integer bit_idx;
        begin
            encode_onehot = {VC_ID_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < SLOTS; bit_idx = bit_idx + 1)
                if (pick_slot[bit_idx]) encode_onehot = encode_onehot | bit_idx[VC_ID_WIDTH-1:0];
        end
    endfunction
    wire [SLOTS-1:0]       free_onehot  = find_lowest_onehot(free_candidate);
    wire [VC_ID_WIDTH-1:0] free_slot = encode_onehot(free_onehot);
    wire               any_free  = |free_candidate;
    wire [VC_ID_WIDTH-1:0] oldest_clean_slot;
    wire               any_clean;
    l1d_age_matrix #(.ENTRIES(SLOTS), .IDX_WIDTH(VC_ID_WIDTH), .MULTI_GROUPS(AGE_GROUPS)) u_clean_slot_age_matrix (
        .clk             (clk),
        .rst             (rst),
        .allocate_valid  (insert_valid),
        .allocate_index  (insert_slot),
        .allocate_onehot ({SLOTS{1'b0}}),
        .allocate_group_onehot ({(AGE_GROUPS*SLOTS){1'b0}}),
        .candidate_mask  (clean_candidate),
        .older_than_flat (),
        .oldest_onehot   (),
        .oldest_index    (oldest_clean_slot),
        .any_candidate   (any_clean)
    );
    assign available_if_none  = |slot_takes_victim;
    assign available_if_swap  = |(slot_takes_victim & ~swap_slot_onehot);
    assign available_if_snoop = |(slot_takes_victim & ~snoop_slot_onehot);
    assign available_if_both  = |(slot_takes_victim & ~swap_slot_onehot & ~snoop_slot_onehot);
    assign victim_slot_available = swap_start_valid ? (snoop_hit_valid ? available_if_both  : available_if_swap)
                                                    : (snoop_hit_valid ? available_if_snoop : available_if_none);
    assign victim_slot_index = any_free ? free_slot : oldest_clean_slot;
    wire [SLOTS-1:0] wb_pend_onehot  = find_lowest_onehot(wb_pend_candidate);
    wire [SLOTS-1:0] dirty_onehot = find_lowest_onehot(dirty_candidate);
    wire         any_wb_pend  = |wb_pend_candidate;
    wire         any_dirty = |dirty_candidate;
    reg                wb_active;
    reg [VC_ID_WIDTH-1:0]  wb_slot;
    reg [SLOTS-1:0]        wb_slot_onehot;
    wire wb_pressure  = !any_free || drain_enable;
    wire wb_start  = !wb_active && (any_wb_pend || (wb_pressure && any_dirty));
    wire [SLOTS-1:0]       wb_pick_onehot = any_wb_pend ? wb_pend_onehot : dirty_onehot;
    wire [VC_ID_WIDTH-1:0] wb_pick_slot    = encode_onehot(wb_pick_onehot);
    reg  [SLOTS-1:0]       wb_start_onehot;
    wire               wb_dirty_allowed = !wb_active && !any_wb_pend && wb_pressure;
    integer            pick_slot;
    always @* begin
        for (pick_slot = 0; pick_slot < SLOTS; pick_slot = pick_slot + 1)
            wb_start_onehot[pick_slot] = (!wb_active && wb_pend_candidate[pick_slot] && ~|(wb_pend_candidate & ((1 << pick_slot) - 1))) ||
                        (wb_dirty_allowed && dirty_candidate[pick_slot] && ~|(dirty_candidate & ((1 << pick_slot) - 1)));
    end
    reg  [LINE_ADDR_WIDTH-1:0] wb_line_addr;
    reg  [LINE_WIDTH-1:0]      wb_data;
    integer wb_slot_idx;
    always @* begin
        wb_line_addr = {LINE_ADDR_WIDTH{1'b0}};  wb_data = {LINE_WIDTH{1'b0}};
        for (wb_slot_idx = 0; wb_slot_idx < SLOTS; wb_slot_idx = wb_slot_idx + 1) begin
            wb_line_addr   = wb_line_addr   | ({LINE_ADDR_WIDTH{wb_slot_onehot[wb_slot_idx]}} & slot_line_addr[wb_slot_idx]);
            wb_data = wb_data | ({LINE_WIDTH{wb_slot_onehot[wb_slot_idx]}}      & slot_line_data[wb_slot_idx]);
        end
    end
    assign writeback_req_valid = wb_active;
    assign writeback_req_line_addr  = wb_line_addr;
    assign writeback_req_slot_id   = wb_slot;
    assign writeback_req_data  = wb_data;
    reg  [2:0]             slot_state_next [0:SLOTS-1];
    reg  [SLOTS-1:0]           lookup_line_match_next;
    reg  [SLOTS-1:0]           slot_wb_sent_next;
    reg  [2:0]             state_base, state_override, state_before_wb;
    reg                    override_hit, wb_start_here, hit_swap, hit_snp_inv, hit_release, hit_insert, line_match_next, hit_wb_handover;
    wire                   insert_line_matches = (insert_line_addr == lookup_line_addr_next);
    integer next_slot_idx;
    always @* begin
        for (next_slot_idx = 0; next_slot_idx < SLOTS; next_slot_idx = next_slot_idx + 1) begin
            state_base = {1'b0, slot_state[next_slot_idx]};
            if (writeback_done_valid && (writeback_done_slot_id == next_slot_idx[VC_ID_WIDTH-1:0]))     state_base = VC_SLOT_FREE;
            if (drain_enable && ({1'b0, slot_state[next_slot_idx]} == VC_SLOT_VALID) && !slot_dirty[next_slot_idx])           state_base = VC_SLOT_FREE;
            hit_swap = swap_start_valid && (swap_start_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_snp_inv = snoop_hit_valid && snoop_invalidate && (snoop_hit_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_release = release_valid && (release_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_insert = insert_valid && (insert_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            override_hit    = hit_swap || hit_snp_inv || hit_release || hit_insert;
            state_override = hit_insert ? (insert_as_writeback_pending ? VC_SLOT_WB_PEND : VC_SLOT_VALID) : ((hit_release || hit_snp_inv) ? VC_SLOT_FREE : VC_SLOT_MOVING);
            state_before_wb   = override_hit ? state_override : state_base;
            wb_start_here      = wb_start_onehot[next_slot_idx] && !override_hit;
            slot_state_next[next_slot_idx] = ({3{wb_start_here}} & VC_SLOT_WB_PEND) | ({3{!wb_start_here}} & state_before_wb);
            line_match_next        = hit_insert ? insert_line_matches : (slot_line_addr[next_slot_idx] == lookup_line_addr_next);
            lookup_line_match_next[next_slot_idx] = line_match_next;
            hit_wb_handover    = wb_active && writeback_req_ready && (wb_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            slot_wb_sent_next[next_slot_idx] = (hit_insert ? 1'b0 : (hit_wb_handover || slot_wb_sent[next_slot_idx])) && !wb_start_onehot[next_slot_idx];
        end
    end
    reg [SLOTS-1:0] slot_in_use_next;
    integer use_slot_idx;
    always @* for (use_slot_idx = 0; use_slot_idx < SLOTS; use_slot_idx = use_slot_idx + 1) slot_in_use_next[use_slot_idx] = (slot_state_next[use_slot_idx] != VC_SLOT_FREE);
    localparam LOOKUP_COPIES = 4;
    localparam LOOKUP_PART_WIDTH  = LINE_WIDTH / LOOKUP_COPIES;
    reg [SLOTS-1:0] lookup_copy_match_q [0:LOOKUP_COPIES-1];
    wire [SLOTS-1:0] lookup_match_next = lookup_line_match_next & slot_in_use_next;
    wire             lookup_none_next  = ~|lookup_match_next;
    genvar copy_idx;
    generate
        for (copy_idx = 0; copy_idx < LOOKUP_COPIES; copy_idx = copy_idx + 1) begin : g_lookup_copy
            wire [SLOTS-1:0] copy_match = lookup_copy_match_q[copy_idx];
            wire [LOOKUP_PART_WIDTH-1:0] tree_value [0:2*SLOTS-2];
            wire             tree_any_match [0:2*SLOTS-2];
            genvar leaf_idx, level_idx, node_idx;
            for (leaf_idx = 0; leaf_idx < SLOTS; leaf_idx = leaf_idx + 1) begin : g_leaf
                assign tree_value[leaf_idx] = slot_line_data[leaf_idx][copy_idx*LOOKUP_PART_WIDTH +: LOOKUP_PART_WIDTH];
                assign tree_any_match[leaf_idx] = copy_match[leaf_idx];
            end
            for (level_idx = 1; level_idx <= VC_ID_WIDTH; level_idx = level_idx + 1) begin : g_level
                for (node_idx = 0; node_idx < (SLOTS >> level_idx); node_idx = node_idx + 1) begin : g_node
                    wire select_lower = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx] | ~tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                    assign tree_value[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = select_lower ? tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]
                                                               : tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                    assign tree_any_match[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]
                                                        | tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                end
            end
            assign lookup_line_data[copy_idx*LOOKUP_PART_WIDTH +: LOOKUP_PART_WIDTH] = tree_value[2*SLOTS-2];
            always @(posedge clk) begin
                if (rst) begin
                    lookup_copy_match_q[copy_idx] <= {SLOTS{1'b0}};
                end else begin
                    lookup_copy_match_q[copy_idx] <= lookup_match_next |
                                                     ({SLOTS{lookup_none_next}} & ({{(SLOTS-1){1'b0}}, 1'b1} << (copy_idx % SLOTS)));
                end
            end
        end
    endgenerate
    localparam LOAD_WORDS          = LINE_WIDTH / WRITE_DATA_WIDTH;
    localparam LOAD_WORD_BYTES     = WRITE_DATA_WIDTH / 8;
    localparam LOAD_BYTE_IDX_WIDTH = $clog2(LOAD_WORD_BYTES);
    localparam LOAD_WINDOW_BYTES   = 2 * LOAD_WORD_BYTES - 1;
    localparam LOAD_COPIES         = 2;
    localparam LOAD_PART_WIDTH     = WRITE_DATA_WIDTH / LOAD_COPIES;
    reg  [LOAD_WORDS-1:0]                      load_word_onehot_next;
    reg  [LOAD_WORD_BYTES*LOAD_WORD_BYTES-1:0] load_byte_sel_next;
    integer load_word_idx, load_out_byte_idx, load_in_byte_idx;
    always @* begin
        for (load_word_idx = 0; load_word_idx < LOAD_WORDS; load_word_idx = load_word_idx + 1)
            load_word_onehot_next[load_word_idx] = (lookup_byte_offset_next[OFFSET_WIDTH-1:LOAD_BYTE_IDX_WIDTH] == load_word_idx[OFFSET_WIDTH-LOAD_BYTE_IDX_WIDTH-1:0]);
        for (load_out_byte_idx = 0; load_out_byte_idx < LOAD_WORD_BYTES; load_out_byte_idx = load_out_byte_idx + 1)
            for (load_in_byte_idx = 0; load_in_byte_idx < LOAD_WORD_BYTES; load_in_byte_idx = load_in_byte_idx + 1)
                load_byte_sel_next[load_out_byte_idx*LOAD_WORD_BYTES + load_in_byte_idx] =
                    (lookup_byte_offset_next[LOAD_BYTE_IDX_WIDTH-1:0] == load_in_byte_idx[LOAD_BYTE_IDX_WIDTH-1:0]) &&
                    (load_out_byte_idx < (1 << lookup_access_size_next));
    end
    reg  [LOAD_WORDS-1:0]                      load_word_sel_q [0:SLOTS-1];
    reg  [LOAD_WORD_BYTES*LOAD_WORD_BYTES-1:0] load_byte_sel_q;
    integer load_flop_slot_idx;
    always @(posedge clk) begin
        load_byte_sel_q <= load_byte_sel_next;
        for (load_flop_slot_idx = 0; load_flop_slot_idx < SLOTS; load_flop_slot_idx = load_flop_slot_idx + 1)
            load_word_sel_q[load_flop_slot_idx] <= load_word_onehot_next & {LOAD_WORDS{lookup_line_match_next[load_flop_slot_idx]}};
    end
    wire [SLOTS*WRITE_DATA_WIDTH-1:0] slot_load_flat;
    genvar load_slot_idx;
    generate
        for (load_slot_idx = 0; load_slot_idx < SLOTS; load_slot_idx = load_slot_idx + 1) begin : g_load_slot
            reg [LOAD_WINDOW_BYTES*8-1:0] slot_window;
            reg [WRITE_DATA_WIDTH-1:0]    slot_load;
            integer window_byte_idx, window_word_idx, out_byte_idx, in_byte_idx;
            always @* begin
                slot_window = {(LOAD_WINDOW_BYTES*8){1'b0}};
                for (window_word_idx = 0; window_word_idx < LOAD_WORDS; window_word_idx = window_word_idx + 1)
                    for (window_byte_idx = 0; window_byte_idx < LOAD_WINDOW_BYTES; window_byte_idx = window_byte_idx + 1)
                        if (window_word_idx*LOAD_WORD_BYTES + window_byte_idx < LINE_WIDTH/8)
                            slot_window[window_byte_idx*8 +: 8] = slot_window[window_byte_idx*8 +: 8] |
                                ({8{load_word_sel_q[load_slot_idx][window_word_idx]}} &
                                 slot_line_data[load_slot_idx][(window_word_idx*LOAD_WORD_BYTES + window_byte_idx)*8 +: 8]);
                slot_load = {WRITE_DATA_WIDTH{1'b0}};
                for (out_byte_idx = 0; out_byte_idx < LOAD_WORD_BYTES; out_byte_idx = out_byte_idx + 1)
                    for (in_byte_idx = 0; in_byte_idx < LOAD_WORD_BYTES; in_byte_idx = in_byte_idx + 1)
                        slot_load[out_byte_idx*8 +: 8] = slot_load[out_byte_idx*8 +: 8] |
                            ({8{load_byte_sel_q[out_byte_idx*LOAD_WORD_BYTES + in_byte_idx]}} & slot_window[(in_byte_idx + out_byte_idx)*8 +: 8]);
            end
            assign slot_load_flat[load_slot_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] = slot_load;
        end
    endgenerate
    reg [SLOTS-1:0] load_copy_match_q [0:LOAD_COPIES-1];
    genvar load_copy_idx;
    generate
        for (load_copy_idx = 0; load_copy_idx < LOAD_COPIES; load_copy_idx = load_copy_idx + 1) begin : g_load_copy
            wire [SLOTS-1:0]           copy_match = load_copy_match_q[load_copy_idx];
            wire [LOAD_PART_WIDTH-1:0] tree_value [0:2*SLOTS-2];
            wire                       tree_any_match [0:2*SLOTS-2];
            genvar leaf_idx, level_idx, node_idx;
            for (leaf_idx = 0; leaf_idx < SLOTS; leaf_idx = leaf_idx + 1) begin : g_leaf
                assign tree_value[leaf_idx] = slot_load_flat[leaf_idx*WRITE_DATA_WIDTH + load_copy_idx*LOAD_PART_WIDTH +: LOAD_PART_WIDTH];
                assign tree_any_match[leaf_idx] = copy_match[leaf_idx];
            end
            for (level_idx = 1; level_idx <= VC_ID_WIDTH; level_idx = level_idx + 1) begin : g_level
                for (node_idx = 0; node_idx < (SLOTS >> level_idx); node_idx = node_idx + 1) begin : g_node
                    wire select_lower = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx] | ~tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                    assign tree_value[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = select_lower ? tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]
                                                                                                    : tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                    assign tree_any_match[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]
                                                                                         | tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];
                end
            end
            assign lookup_load_data[load_copy_idx*LOAD_PART_WIDTH +: LOAD_PART_WIDTH] = tree_value[2*SLOTS-2];
            always @(posedge clk) begin
                if (rst) begin
                    load_copy_match_q[load_copy_idx] <= {SLOTS{1'b0}};
                end else begin
                    load_copy_match_q[load_copy_idx] <= lookup_match_next |
                        ({SLOTS{lookup_none_next}} & ({{(SLOTS-1){1'b0}}, 1'b1} << ((LOOKUP_COPIES + load_copy_idx) % SLOTS)));
                end
            end
        end
    endgenerate
    integer flop_slot_idx;
    always @(posedge clk) begin
        if (rst) begin
            lookup_line_match_q <= {SLOTS{1'b0}};
            slot_in_use_q     <= {SLOTS{1'b0}};
            for (flop_slot_idx = 0; flop_slot_idx < SLOTS; flop_slot_idx = flop_slot_idx + 1) begin
                slot_state[flop_slot_idx]  <= VC_SLOT_FREE[1:0];
                slot_dirty[flop_slot_idx] <= 1'b0;
                slot_shared[flop_slot_idx] <= 1'b0;
                slot_wb_sent[flop_slot_idx] <= 1'b0;
            end
            wb_active  <= 1'b0;
            wb_slot <= {VC_ID_WIDTH{1'b0}};
            wb_slot_onehot   <= {{(SLOTS-1){1'b0}}, 1'b1};
            slot_freed_pulses   <= {SLOTS{1'b0}};
        end else begin
            slot_freed_pulses <= {SLOTS{1'b0}};
            lookup_line_match_q <= lookup_line_match_next;
            for (flop_slot_idx = 0; flop_slot_idx < SLOTS; flop_slot_idx = flop_slot_idx + 1) begin
                slot_state[flop_slot_idx]  <= slot_state_next[flop_slot_idx][1:0];
                slot_in_use_q[flop_slot_idx] <= slot_in_use_next[flop_slot_idx];
                slot_wb_sent[flop_slot_idx] <= slot_wb_sent_next[flop_slot_idx];
            end
            if (writeback_done_valid)
                slot_freed_pulses[writeback_done_slot_id] <= 1'b1;
            if (wb_active && writeback_req_ready)
                wb_active <= 1'b0;
            else if (wb_start)
                wb_active <= 1'b1;
            if (!wb_active) begin
                wb_slot <= wb_pick_slot;
                wb_slot_onehot   <= wb_pick_onehot;
            end
            if (snoop_hit_valid && !snoop_invalidate) begin
                slot_shared[snoop_hit_slot] <= 1'b1;
                slot_dirty[snoop_hit_slot] <= 1'b0;
            end
            if (insert_valid) begin
                slot_line_addr[insert_slot]   <= insert_line_addr;
                slot_dirty[insert_slot]  <= insert_dirty;
                slot_shared[insert_slot]  <= insert_shared;
                slot_line_data[insert_slot] <= insert_line_data;
            end
        end
    end
    assign all_slots_free = ~|slot_in_use;
endmodule
`default_nettype wire
