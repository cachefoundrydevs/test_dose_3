`default_nettype none
`include "l1d_defines.vh"
module l1d_victim_cache #(`L1D_PARAMS) (
    clk, rst,
    lookup_line_addr_next, lookup_line_addr, lookup_hit, lookup_slot, lookup_slot_state, lookup_line_data, lookup_dirty, lookup_shared,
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
    wire [SLOTS-1:0] slot_valid_dirty;
    genvar valid_dirty_idx;
    generate
        for (valid_dirty_idx = 0; valid_dirty_idx < SLOTS; valid_dirty_idx = valid_dirty_idx + 1) begin : g_valid_dirty
            assign slot_valid_dirty[valid_dirty_idx] = ({1'b0, slot_state[valid_dirty_idx]} == VC_SLOT_VALID) && slot_dirty[valid_dirty_idx];
        end
    endgenerate
    reg  [3:0]       any_free_variant;
    reg  [3:0]       any_dirty_variant;
    reg  [4*SLOTS-1:0] dirty_first_variant;
    reg  [SLOTS-1:0] variant_exclusion;
    reg  [SLOTS-1:0] variant_dirty_candidate;
    integer          variant_idx;
    integer          variant_slot_idx;
    always @* begin
        for (variant_idx = 0; variant_idx < 4; variant_idx = variant_idx + 1) begin
            variant_exclusion        = ((variant_idx & 1) ? swap_slot_onehot : {SLOTS{1'b0}}) | ((variant_idx & 2) ? snoop_slot_onehot : {SLOTS{1'b0}});
            variant_dirty_candidate  = slot_valid_dirty & ~variant_exclusion;
            any_free_variant[variant_idx]  = |(~slot_in_use_q & ~variant_exclusion);
            any_dirty_variant[variant_idx] = |variant_dirty_candidate;
            for (variant_slot_idx = 0; variant_slot_idx < SLOTS; variant_slot_idx = variant_slot_idx + 1)
                dirty_first_variant[variant_idx*SLOTS + variant_slot_idx] = variant_dirty_candidate[variant_slot_idx] && ~|(variant_dirty_candidate & ((1 << variant_slot_idx) - 1));
        end
    end
    wire [1:0]       exclusion_case = {snoop_hit_valid, swap_start_valid};
    wire             any_free  = any_free_variant[exclusion_case];
    wire [SLOTS-1:0] dirty_first_onehot = dirty_first_variant[exclusion_case*SLOTS +: SLOTS];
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
    wire         any_dirty = any_dirty_variant[exclusion_case];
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
                        (wb_dirty_allowed && dirty_first_onehot[pick_slot]);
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
