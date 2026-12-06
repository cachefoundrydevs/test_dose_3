`ifndef L1D_PF3_STRIDE_ENTRY_V
`define L1D_PF3_STRIDE_ENTRY_V
`default_nettype none
module l1d_pf3_stride_entry #(
    parameter PC_TAG_WIDTH      = 12,
    parameter PAGE_OFFSET_WIDTH     = 12,
    parameter OFFSET_WIDTH   = 6,
    parameter PAGE_HASH_WIDTH       = 10,
    parameter FILTER_DEPTH = 4,
    parameter LANES         = 4
) (
    input  wire                                 clk,
    input  wire                                 rst,
    input  wire                                 clear,
    input  wire                                 event_set_on,
    input  wire [LANES*PC_TAG_WIDTH-1:0]                  s1_lane_pc_tag,
    input  wire [LANES-1:0]                        s1_lane_is_store,
    input  wire [LANES-1:0]                        s1_event_lane_onehot,
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    s1_event_offset,
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    s1_event_triple_offset,
    input  wire [LANES-1:0]                        event_lane_onehot,
    input  wire [LANES*PAGE_HASH_WIDTH-1:0]                   s1_lane_page_hash,
    input  wire [LANES-1:0]                        lane_event_page_match,
    input  wire [LANES-1:0]                        lane_prev_page_match,
    input  wire [PC_TAG_WIDTH-1:0]                     event_pc_tag,
    input  wire                                 event_is_store,
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    event_offset,
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    event_triple_offset,
    input  wire [PAGE_HASH_WIDTH-1:0]                      event_page_hash,
    input  wire [FILTER_DEPTH-1:0]                filter_page_match,
    input  wire [FILTER_DEPTH*(PAGE_OFFSET_WIDTH-OFFSET_WIDTH)-1:0] filter_target_line,
    input  wire                                 prev_page_match,
    input  wire [PAGE_OFFSET_WIDTH-OFFSET_WIDTH-1:0]           prev_target_line,
    input  wire [PC_TAG_WIDTH-1:0]                     prev_pc_tag,
    input  wire                                 prev_is_store,
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    prev_offset,
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    prev_triple_offset,
    input  wire [PAGE_HASH_WIDTH-1:0]                      prev_page_hash,
    input  wire                                 fresh_key_match,
    input  wire                                 fresh_correct,
    input  wire [PAGE_OFFSET_WIDTH:0]                      fresh_stride,
    input  wire [PAGE_OFFSET_WIDTH:0]                      fresh_expected,
    input  wire [PAGE_OFFSET_WIDTH+2:0]                    fresh_triple_stride,
    input  wire [PAGE_OFFSET_WIDTH+2:0]                    fresh_target,
    input  wire                                 fresh_stride_nonzero,
    input  wire                                 allocate_en,
    output wire                                 hit,
    output reg  [2:0]                           replace_class,
    output wire                                 fire_if_prev_idle,
    output wire                                 fire_if_prev_sent,
    output wire [PAGE_OFFSET_WIDTH-OFFSET_WIDTH-1:0]           target_line
);
    localparam STRIDE_WIDTH = PAGE_OFFSET_WIDTH + 1;
    localparam TARGET_WIDTH    = PAGE_OFFSET_WIDTH + 3;
    localparam TRIPLE_OFFSET_WIDTH    = PAGE_OFFSET_WIDTH + 2;
    localparam LINE_IN_PAGE_WIDTH    = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;
    localparam SELECT_GROUPS    = 4;
    localparam ALLOCATE_COPIES     = 5;
    localparam [1:0] TRUST_INITIAL   = 2'd0;
    localparam [1:0] TRUST_TRANSIENT  = 2'd1;
    localparam [1:0] TRUST_STEADY = 2'd2;
    localparam [1:0] TRUST_NO_PREDICTION = 2'd3;
    reg                  valid_q;
    reg  [LANES-1:0]        lane_key_match;
    wire [PC_TAG_WIDTH-1:0] key_pc_tag_next;
    wire                 key_is_store_next;
    reg  [LANES-1:0]        lane_page_match_q;
    reg  [LANES-1:0]        lane_page_match;
    reg                  page_hash_from_event_q;
    reg                  page_hash_from_prev_q;
    wire [LANES-1:0]        page_match_terms;
    wire                 key_hit_next;
    wire                 lane_key_hit;
    wire                 card_live_next;
    reg                  own_hit_q;
    reg                  own_hit_n_q;
    reg                  data_hit_low_q;
    reg                  data_hit_low_n_q;
    reg                  data_hit_high_q;
    reg                  data_hit_high_n_q;
    wire [SELECT_GROUPS-1:0]      group_hit;
    wire [SELECT_GROUPS-1:0]      group_no_hit;
    reg                  is_store_q;
    reg  [PC_TAG_WIDTH-1:0]     pc_tag_q;
    reg  [1:0]           trust_state_q;
    reg  [STRIDE_WIDTH-1:0]  stride_q;
    reg                  stride_nonzero_q;
    reg  [STRIDE_WIDTH-1:0]  expected_q;
    reg  [TARGET_WIDTH-1:0]     triple_stride_q;
    reg  [TARGET_WIDTH-1:0]     target_q;
    reg  [PAGE_OFFSET_WIDTH-1:0]    offset_q;
    reg  [TRIPLE_OFFSET_WIDTH-1:0]     triple_offset_q;
    reg  [PAGE_HASH_WIDTH-1:0]      page_hash_q;
    wire [ALLOCATE_COPIES-1:0]      allocate_copies;
    reg                  allocate_exact_n_q;
    reg                  allocate_offset_q;
    reg                  allocate_data_n_q;
    reg                  allocate_exact_q;
    reg                  allocate_kept_q;
    wire                 allocate_clear;
    wire                 view_valid;
    wire [1:0]           view_state;
    wire [LINE_IN_PAGE_WIDTH-1:0]     view_target_line;
    wire                 fresh_hit;
    reg  [1:0]           fresh_state;
    reg  [STRIDE_WIDTH-1:0]  allocated_stride;
    reg  [STRIDE_WIDTH-1:0]  allocated_expected;
    reg  [TARGET_WIDTH-1:0]     allocated_triple_stride;
    reg  [TARGET_WIDTH-1:0]     allocated_target;
    reg                  allocated_stride_nonzero;
    wire                 own_hit;
    wire                 same_page;
    wire                 expected_match;
    wire                 correct;
    wire                 steady;
    wire                 armed;
    wire                 in_page;
    wire                 own_line;
    reg                  filter_hit_main;
    wire                 filter_hit_last;
    wire                 prev_target_match;
    wire                 fire;
    wire [STRIDE_WIDTH-1:0]  offset_padded;
    reg  [PAGE_OFFSET_WIDTH-1:0]    hit_event_offset_q;
    wire [PAGE_OFFSET_WIDTH-1:0] kept_triple_stride_s1;
    wire [PAGE_OFFSET_WIDTH-1:0] kept_stride_s1;
    reg  [PAGE_OFFSET_WIDTH-1:0] kept_target_propagate_q;
    reg  [PAGE_OFFSET_WIDTH-1:0] kept_expected_propagate_q;
    wire [TARGET_WIDTH-1:0]     kept_target_propagate;
    wire [TARGET_WIDTH-1:0]     kept_target_generate;
    wire [STRIDE_WIDTH-1:0]     kept_expected_propagate;
    wire [STRIDE_WIDTH-1:0]     kept_expected_generate;
    wire [TRIPLE_OFFSET_WIDTH-1:0] triple_offset_next;
    reg  [TARGET_WIDTH-1:0]     new_target_propagate_q;
    reg  [TARGET_WIDTH-1:0]     new_triple_propagate_q;
    wire [PAGE_OFFSET_WIDTH-1:0] offset_next;
    reg  [STRIDE_WIDTH-1:0]     new_delta_propagate_q;
    reg  [STRIDE_WIDTH-1:0]     new_expected_propagate_q;
    wire                 may_hit_next;
    wire [STRIDE_WIDTH-1:0]  event_offset_padded;
    wire [TARGET_WIDTH-1:0]     event_offset_long;
    wire [TARGET_WIDTH-1:0]     triple_offset_long;
    wire [STRIDE_WIDTH-1:0]  expected_if_kept;
    wire [TARGET_WIDTH-1:0]     target_if_kept;
    wire [STRIDE_WIDTH-1:0]  offset_delta;
    wire [STRIDE_WIDTH-1:0]  expected_if_new;
    wire [TARGET_WIDTH-1:0]     triple_stride_if_new;
    wire [TARGET_WIDTH-1:0]     target_if_new;
    wire                 stride_nonzero_if_new;
    reg  [1:0]           trust_state_next;
    wire [SELECT_GROUPS-1:0]     sel_kept_stride;
    wire [SELECT_GROUPS-1:0]     sel_new_stride;
    wire [SELECT_GROUPS-1:0]     sel_restart;
    wire [SELECT_GROUPS-1:0]     sel_hold;
    wire                 sel_allocated;
    assign allocate_clear = rst | clear;
    always @(posedge clk) begin : allocate_proc
        if (allocate_clear) begin
            allocate_exact_n_q <= 1'b1;
            allocate_exact_q   <= 1'b0;
        end
        else begin
            allocate_exact_n_q <= ~allocate_en;
            allocate_exact_q   <= allocate_en;
        end
        if (rst) begin
            allocate_offset_q <= 1'b0;
            allocate_data_n_q <= 1'b1;
        end
        else begin
            allocate_offset_q <= allocate_en;
            allocate_data_n_q <= ~allocate_en;
        end
        if (clear) begin
            allocate_kept_q <= 1'b0;
        end
        else begin
            allocate_kept_q <= allocate_en;
        end
    end
    assign allocate_copies = {allocate_exact_q, ~allocate_data_n_q, ~allocate_data_n_q, allocate_offset_q, ~allocate_exact_n_q};
    assign view_valid  = valid_q | allocate_copies[0];
    assign view_target_line = allocate_copies[2] ? prev_offset[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]
                                   : target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH];
    assign view_state  = allocate_copies[4] ? TRUST_INITIAL : trust_state_q;
    assign fresh_hit     = event_set_on & fresh_key_match;
    assign lane_key_hit   = |(s1_event_lane_onehot & lane_key_match);
    assign key_hit_next   = lane_key_hit;
    assign card_live_next = valid_q | allocate_copies[0];
    always @(posedge clk) begin : own_hit_proc
        own_hit_q         <= ~allocate_clear & card_live_next & key_hit_next;
        own_hit_n_q       <= ~(~allocate_clear & card_live_next & key_hit_next);
        data_hit_low_q    <= ~allocate_clear & key_hit_next;
        data_hit_low_n_q  <= ~(~allocate_clear & key_hit_next);
        data_hit_high_q   <= card_live_next & key_hit_next;
        data_hit_high_n_q <= ~(card_live_next & key_hit_next);
    end
    assign own_hit      = own_hit_q;
    assign group_hit    = {data_hit_high_q, data_hit_high_q, data_hit_low_q, data_hit_low_q};
    assign group_no_hit = {data_hit_high_n_q, data_hit_high_n_q, data_hit_low_n_q, data_hit_low_n_q};
    assign hit       = allocate_copies[0] ? fresh_hit : own_hit;
    assign page_match_terms   = event_lane_onehot & (page_hash_from_event_q ? lane_event_page_match
                                          : (page_hash_from_prev_q ? lane_prev_page_match : lane_page_match_q));
    assign same_page = |page_match_terms;
    assign offset_padded    = {1'b0, offset_q};
    assign event_offset_padded = {1'b0, hit_event_offset_q};
    assign expected_match    = (expected_q == event_offset_padded);
    assign correct   = same_page & expected_match;
    assign steady    = (trust_state_q == TRUST_STEADY);
    assign armed     = (trust_state_q != TRUST_NO_PREDICTION) & stride_nonzero_q;
    assign target_line   = view_target_line;
    assign in_page   = (target_q[TARGET_WIDTH-1:PAGE_OFFSET_WIDTH] == {(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}});
    assign own_line  = (target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH] == hit_event_offset_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);
    always @* begin : filter_proc
        integer slot_idx;
        filter_hit_main = 1'b0;
        for (slot_idx = 0; slot_idx < FILTER_DEPTH - 1; slot_idx = slot_idx + 1) begin
            if (filter_page_match[slot_idx]
                && (filter_target_line[slot_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH])) begin
                filter_hit_main = 1'b1;
            end
        end
    end
    assign filter_hit_last = filter_page_match[FILTER_DEPTH-1]
                       & (filter_target_line[(FILTER_DEPTH-1)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);
    assign prev_target_match  = prev_page_match & (prev_target_line == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);
    assign fire     = ~allocate_copies[0] & own_hit & correct & armed & in_page
                      & ~own_line & ~filter_hit_main;
    assign fire_if_prev_idle = fire & ~filter_hit_last;
    assign fire_if_prev_sent = fire & ~prev_target_match;
    assign event_offset_long    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, hit_event_offset_q};
    assign triple_offset_long      = {1'b0, triple_offset_q};
    assign stride_nonzero_if_new     = ~(&new_delta_propagate_q[PAGE_OFFSET_WIDTH-1:0]);
    assign kept_expected_propagate = {stride_q[STRIDE_WIDTH-1], kept_expected_propagate_q};
    assign kept_expected_generate  = {1'b0, stride_q[PAGE_OFFSET_WIDTH-1:0] & ~kept_expected_propagate_q};
    assign kept_target_propagate   = {triple_stride_q[TARGET_WIDTH-1:PAGE_OFFSET_WIDTH], kept_target_propagate_q};
    assign kept_target_generate    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}},
                                      triple_stride_q[PAGE_OFFSET_WIDTH-1:0] & ~kept_target_propagate_q};
    l1d_pf3_pg_add #(.WIDTH(STRIDE_WIDTH)) u_expected_if_kept_add (
        .propagate (kept_expected_propagate), .generate_bits (kept_expected_generate), .carry_in (1'b0),
        .sum (expected_if_kept)
    );
    l1d_pf3_pg_add #(.WIDTH(TARGET_WIDTH)) u_target_if_kept_add (
        .propagate (kept_target_propagate), .generate_bits (kept_target_generate), .carry_in (1'b0),
        .sum (target_if_kept)
    );
    l1d_pf3_pg_add #(.WIDTH(STRIDE_WIDTH)) u_offset_delta_add (
        .propagate (new_delta_propagate_q), .generate_bits (~offset_padded & ~new_delta_propagate_q), .carry_in (1'b1),
        .sum (offset_delta)
    );
    l1d_pf3_pg_add #(.WIDTH(STRIDE_WIDTH)) u_expected_if_new_add (
        .propagate (new_expected_propagate_q), .generate_bits (~offset_padded & ~new_expected_propagate_q), .carry_in (1'b1),
        .sum (expected_if_new)
    );
    l1d_pf3_pg_add #(.WIDTH(TARGET_WIDTH)) u_triple_stride_if_new_add (
        .propagate (new_triple_propagate_q), .generate_bits (~triple_offset_long & ~new_triple_propagate_q), .carry_in (1'b1),
        .sum (triple_stride_if_new)
    );
    l1d_pf3_pg_add #(.WIDTH(TARGET_WIDTH)) u_target_if_new_add (
        .propagate (new_target_propagate_q), .generate_bits (~triple_offset_long & ~new_target_propagate_q), .carry_in (1'b1),
        .sum (target_if_new)
    );
    always @* begin : next_proc
        case (trust_state_q)
            TRUST_INITIAL:   trust_state_next = correct ? TRUST_STEADY : TRUST_TRANSIENT;
            TRUST_TRANSIENT:  trust_state_next = correct ? TRUST_STEADY : TRUST_NO_PREDICTION;
            TRUST_STEADY: trust_state_next = correct ? TRUST_STEADY : TRUST_INITIAL;
            default:  trust_state_next = correct ? TRUST_TRANSIENT  : TRUST_NO_PREDICTION;
        endcase
        fresh_state = fresh_correct ? TRUST_STEADY : TRUST_TRANSIENT;
        if (fresh_hit) begin
            allocated_stride = fresh_stride;
            allocated_expected    = fresh_expected;
            allocated_triple_stride     = fresh_triple_stride;
            allocated_target    = fresh_target;
            allocated_stride_nonzero     = fresh_stride_nonzero;
        end
        else begin
            allocated_stride = {STRIDE_WIDTH{1'b0}};
            allocated_expected    = {1'b0, prev_offset};
            allocated_triple_stride     = {TARGET_WIDTH{1'b0}};
            allocated_target    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, prev_offset};
            allocated_stride_nonzero     = 1'b0;
        end
    end
    assign sel_allocated = allocate_copies[3];
    assign sel_hold  = {SELECT_GROUPS{~allocate_copies[3]}} & group_no_hit;
    assign sel_kept_stride  = {SELECT_GROUPS{~allocate_copies[3] & steady}} & group_hit;
    assign sel_new_stride   = {SELECT_GROUPS{~allocate_copies[3] & ~steady & same_page}}
                       & group_hit;
    assign sel_restart  = {SELECT_GROUPS{~allocate_copies[3] & ~steady & ~same_page}}
                       & group_hit;
    always @(posedge clk) begin : card_control_proc
        if (rst || clear) begin
            valid_q <= 1'b0;
            trust_state_q <= TRUST_INITIAL;
        end
        else begin
            valid_q <= view_valid;
            if (allocate_copies[4]) begin
                trust_state_q <= fresh_hit ? fresh_state : TRUST_INITIAL;
            end
            else if (~own_hit_n_q) begin
                trust_state_q <= trust_state_next;
            end
        end
    end
    always @(posedge clk) begin : card_data_proc
        stride_q <= ({STRIDE_WIDTH{sel_kept_stride[0] | sel_hold[0]}} & stride_q)
                  | ({STRIDE_WIDTH{sel_new_stride[0]}}   & offset_delta)
                  | ({STRIDE_WIDTH{sel_allocated}}    & allocated_stride);
        expected_q    <= ({STRIDE_WIDTH{sel_kept_stride[1]}}  & expected_if_kept)
                  | ({STRIDE_WIDTH{sel_new_stride[1]}}   & expected_if_new)
                  | ({STRIDE_WIDTH{sel_restart[1]}}  & event_offset_padded)
                  | ({STRIDE_WIDTH{sel_hold[1]}}  & expected_q)
                  | ({STRIDE_WIDTH{sel_allocated}}    & allocated_expected);
        triple_stride_q     <= ({TARGET_WIDTH{sel_kept_stride[2] | sel_hold[2]}} & triple_stride_q)
                  | ({TARGET_WIDTH{sel_new_stride[2]}}   & triple_stride_if_new)
                  | ({TARGET_WIDTH{sel_allocated}}    & allocated_triple_stride);
        target_q    <= ({TARGET_WIDTH{sel_kept_stride[3]}}  & target_if_kept)
                  | ({TARGET_WIDTH{sel_new_stride[3]}}   & target_if_new)
                  | ({TARGET_WIDTH{sel_restart[3]}}  & event_offset_long)
                  | ({TARGET_WIDTH{sel_hold[3]}}  & target_q)
                  | ({TARGET_WIDTH{sel_allocated}}    & allocated_target);
        stride_nonzero_q     <= ((sel_kept_stride[0] | sel_hold[0]) & stride_nonzero_q)
                  | (sel_new_stride[0] & stride_nonzero_if_new)
                  | (sel_allocated & allocated_stride_nonzero);
        if (allocate_copies[1]) begin
            offset_q  <= fresh_hit ? event_offset  : prev_offset;
            page_hash_q  <= fresh_hit ? event_page_hash  : prev_page_hash;
        end
        else if (~own_hit_n_q) begin
            offset_q  <= event_offset;
            page_hash_q  <= event_page_hash;
        end
        if (allocate_copies[4]) begin
            is_store_q  <= prev_is_store;
            pc_tag_q <= prev_pc_tag;
        end
    end
    always @* begin : s1_page_match_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < LANES; lane_idx = lane_idx + 1) begin
            lane_page_match[lane_idx] = (s1_lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == page_hash_q);
        end
    end
    always @(posedge clk) begin : page_hash_written_proc
        if (rst) begin
            page_hash_from_event_q <= 1'b0;
            page_hash_from_prev_q  <= 1'b0;
        end
        else begin
            page_hash_from_event_q <= allocate_copies[1] ? fresh_hit : ~own_hit_n_q;
            page_hash_from_prev_q  <= allocate_copies[1] & ~fresh_hit;
        end
        lane_page_match_q <= lane_page_match;
    end
    assign key_pc_tag_next   = allocate_copies[4] ? prev_pc_tag   : pc_tag_q;
    assign key_is_store_next = allocate_copies[4] ? prev_is_store : is_store_q;
    always @* begin : s1_key_match_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < LANES; lane_idx = lane_idx + 1) begin
            lane_key_match[lane_idx] = (s1_lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH] == key_pc_tag_next)
                                & (s1_lane_is_store[lane_idx] == key_is_store_next);
        end
    end
    assign may_hit_next = lane_key_hit;
    assign kept_stride_s1        = allocate_kept_q ? {PAGE_OFFSET_WIDTH{1'b0}} : stride_q[PAGE_OFFSET_WIDTH-1:0];
    assign kept_triple_stride_s1 = allocate_kept_q ? {PAGE_OFFSET_WIDTH{1'b0}} : triple_stride_q[PAGE_OFFSET_WIDTH-1:0];
    assign triple_offset_next = allocate_copies[1] ? (fresh_hit ? event_triple_offset : prev_triple_offset)
                                                   : (~own_hit_n_q ? event_triple_offset : triple_offset_q);
    assign offset_next = allocate_copies[1] ? (fresh_hit ? event_offset : prev_offset)
                                            : (~own_hit_n_q ? event_offset : offset_q);
    always @(posedge clk) begin : new_propagate_proc
        triple_offset_q        <= triple_offset_next;
        new_delta_propagate_q    <= {1'b0, s1_event_offset} ^ ~{1'b0, offset_next};
        new_expected_propagate_q <= {s1_event_offset, 1'b0} ^ ~{1'b0, offset_next};
        new_target_propagate_q <= {1'b0, s1_event_offset, 2'b00} ^ ~{1'b0, triple_offset_next};
        new_triple_propagate_q <= {1'b0, s1_event_triple_offset} ^ ~{1'b0, triple_offset_next};
    end
    always @(posedge clk) begin : kept_propagate_proc
        kept_expected_propagate_q <= s1_event_offset ^ kept_stride_s1;
        kept_target_propagate_q   <= s1_event_offset ^ kept_triple_stride_s1;
    end
    always @(posedge clk) begin : hit_event_proc
        hit_event_offset_q        <= s1_event_offset        & {PAGE_OFFSET_WIDTH{may_hit_next}};
    end
    always @* begin : class_proc
        if (!view_valid) begin
            replace_class = 3'd0;
        end
        else begin
            case (view_state)
                TRUST_NO_PREDICTION: replace_class = 3'd1;
                TRUST_INITIAL:   replace_class = 3'd2;
                TRUST_TRANSIENT:  replace_class = 3'd3;
                default:  replace_class = 3'd4;
            endcase
        end
    end
endmodule
`default_nettype wire
`endif
