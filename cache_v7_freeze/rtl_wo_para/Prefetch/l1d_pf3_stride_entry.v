`ifndef L1D_PF3_STRIDE_ENTRY_V
`define L1D_PF3_STRIDE_ENTRY_V
`default_nettype none
module l1d_pf3_stride_entry (
    input  wire                                 clk,
    input  wire                                 rst,
    input  wire                                 clear,
    input  wire                                 event_set_on,
    input  wire [47:0]                  s1_lane_pc_tag,
    input  wire [3:0]                        s1_lane_is_store,
    input  wire [3:0]                        s1_event_lane_onehot,
    input  wire [3:0]                        s1_lane_prev_prev_key_match,
    input  wire [11:0]                    s1_event_offset,
    input  wire [13:0]                    s1_event_triple_offset,
    input  wire [3:0]                        event_lane_onehot,
    input  wire [3:0]                        lane_prev_prev_key_match,
    input  wire [39:0]                   s1_lane_page_hash,
    input  wire [3:0]                        lane_event_page_match,
    input  wire [3:0]                        lane_prev_page_match,
    input  wire [11:0]                     event_pc_tag,
    input  wire                                 event_is_store,
    input  wire [11:0]                    event_offset,
    input  wire [13:0]                    event_triple_offset,
    input  wire [9:0]                      event_page_hash,
    input  wire [3:0]                filter_page_match,
    input  wire [23:0] filter_target_line,
    input  wire                                 prev_page_match,
    input  wire [5:0]           prev_target_line,
    input  wire [11:0]                     prev_pc_tag,
    input  wire                                 prev_is_store,
    input  wire [11:0]                    prev_offset,
    input  wire [13:0]                    prev_triple_offset,
    input  wire [9:0]                      prev_page_hash,
    input  wire                                 fresh_key_match,
    input  wire                                 fresh_correct,
    input  wire [12:0]                      fresh_stride,
    input  wire [12:0]                      fresh_expected,
    input  wire [14:0]                    fresh_triple_stride,
    input  wire [14:0]                    fresh_target,
    input  wire                                 fresh_stride_nonzero,
    input  wire                                 allocate_en,
    output wire                                 hit,
    output reg  [2:0]                           replace_class,
    output wire                                 fire_if_prev_idle,
    output wire                                 fire_if_prev_sent,
    output wire [5:0]           target_line
);
    reg                  valid_q;
    reg  [3:0]        lane_key_match_q;
    reg                  key_written_q;
    reg  [3:0]        lane_key_match;
    wire [3:0]        key_match_terms;
    reg  [3:0]        lane_page_match_q;
    reg  [3:0]        lane_page_match;
    reg                  page_hash_from_event_q;
    reg                  page_hash_from_prev_q;
    wire [3:0]        page_match_terms;
    wire [5:0]      key_match_copies;
    wire [5:0]      own_hit_copies;
    reg                  is_store_q;
    reg  [11:0]     pc_tag_q;
    reg  [1:0]           trust_state_q;
    reg  [12:0]  stride_q;
    reg                  stride_nonzero_q;
    reg  [12:0]  expected_q;
    reg  [14:0]     triple_stride_q;
    reg  [14:0]     target_q;
    reg  [11:0]    offset_q;
    reg  [13:0]     triple_offset_q;
    reg  [9:0]      page_hash_q;
    wire [4:0]      allocate_copies;
    wire                 allocate_clear;
    wire                 view_valid;
    wire [1:0]           view_state;
    wire [5:0]     view_target_line;
    wire                 fresh_hit;
    reg  [1:0]           fresh_state;
    reg  [12:0]  allocated_stride;
    reg  [12:0]  allocated_expected;
    reg  [14:0]     allocated_triple_stride;
    reg  [14:0]     allocated_target;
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
    wire [12:0]  offset_padded;
    reg  [11:0]    hit_event_offset_q;
    reg  [13:0]    hit_event_triple_offset_q;
    wire                 may_hit_next;
    wire [12:0]  event_offset_padded;
    wire [12:0]  event_offset_double;
    wire [14:0]     event_offset_long;
    wire [14:0]     event_quad_offset_long;
    wire [14:0]     event_triple_offset_long;
    wire [14:0]     triple_offset_long;
    wire [12:0]  expected_if_kept;
    wire [14:0]     target_if_kept;
    wire [12:0]  offset_delta;
    wire [12:0]  expected_if_new;
    wire [14:0]     triple_stride_if_new;
    wire [14:0]     target_if_new;
    wire                 stride_nonzero_if_new;
    reg  [1:0]           trust_state_next;
    wire [3:0]     sel_kept_stride;
    wire [3:0]     sel_new_stride;
    wire [3:0]     sel_restart;
    wire [3:0]     sel_hold;
    wire                 sel_allocated;
    assign allocate_clear = rst | clear;
    genvar allocate_copy_idx;
    generate
        for (allocate_copy_idx = 0; allocate_copy_idx < 5; allocate_copy_idx = allocate_copy_idx + 1) begin : g_allocate_copy
            l1d_pf3_rep #(.WIDTH (1), .HAS_RESET (1), .HAS_LOAD_EN (0)) u_allocate_copy_reg (
                .clk (clk), .rst (allocate_clear), .load_en (1'b1),
                .stage_value   (allocate_en), .copy_q (allocate_copies[allocate_copy_idx])
            );
        end
    endgenerate
    assign view_valid  = valid_q | allocate_copies[0];
    assign view_target_line = allocate_copies[2] ? prev_offset[11:6]
                                   : target_q[11:6];
    assign view_state  = allocate_copies[4] ? 2'd0 : trust_state_q;
    assign fresh_hit     = event_set_on & fresh_key_match;
    assign key_match_terms  = event_lane_onehot & (key_written_q ? lane_prev_prev_key_match : lane_key_match_q);
    genvar own_copy_idx;
    generate
        for (own_copy_idx = 0; own_copy_idx < 6; own_copy_idx = own_copy_idx + 1) begin : g_own_hit_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (4)) u_key_match_or (
                .rows   (key_match_terms),
                .rows_or (key_match_copies[own_copy_idx])
            );
            assign own_hit_copies[own_copy_idx] = event_set_on & valid_q & key_match_copies[own_copy_idx];
        end
    endgenerate
    assign own_hit   = own_hit_copies[5];
    assign hit       = allocate_copies[0] ? fresh_hit : own_hit;
    assign page_match_terms   = event_lane_onehot & (page_hash_from_event_q ? lane_event_page_match
                                          : (page_hash_from_prev_q ? lane_prev_page_match : lane_page_match_q));
    assign same_page = |page_match_terms;
    assign offset_padded    = {1'b0, offset_q};
    assign event_offset_padded = {1'b0, hit_event_offset_q};
    assign expected_match    = (expected_q == event_offset_padded);
    assign correct   = same_page & expected_match;
    assign steady    = (trust_state_q == 2'd2);
    assign armed     = (trust_state_q != 2'd3) & stride_nonzero_q;
    assign target_line   = view_target_line;
    assign in_page   = (target_q[14:12] == {3{1'b0}});
    assign own_line  = (target_q[11:6] == hit_event_offset_q[11:6]);
    always @* begin : filter_proc
        integer slot_idx;
        filter_hit_main = 1'b0;
        for (slot_idx = 0; slot_idx < 3; slot_idx = slot_idx + 1) begin
            if (filter_page_match[slot_idx]
                && (filter_target_line[slot_idx*6 +: 6] == target_q[11:6])) begin
                filter_hit_main = 1'b1;
            end
        end
    end
    assign filter_hit_last = filter_page_match[3]
                       & (filter_target_line[18 +: 6] == target_q[11:6]);
    assign prev_target_match  = prev_page_match & (prev_target_line == target_q[11:6]);
    assign fire     = ~allocate_copies[0] & own_hit & correct & armed & in_page
                      & ~own_line & ~filter_hit_main;
    assign fire_if_prev_idle = fire & ~filter_hit_last;
    assign fire_if_prev_sent = fire & ~prev_target_match;
    assign event_offset_double = {hit_event_offset_q, 1'b0};
    assign event_offset_long    = {{3{1'b0}}, hit_event_offset_q};
    assign event_quad_offset_long   = {1'b0, hit_event_offset_q, 2'b00};
    assign event_triple_offset_long   = {1'b0, hit_event_triple_offset_q};
    assign triple_offset_long      = {1'b0, triple_offset_q};
    assign stride_nonzero_if_new     = (hit_event_offset_q != offset_q);
    l1d_pf3_ks_add #(.WIDTH(13), .SUBTRACT(0)) u_expected_if_kept_add (
        .operand_a (event_offset_padded), .operand_b (stride_q), .sum (expected_if_kept)
    );
    l1d_pf3_ks_add #(.WIDTH(15), .SUBTRACT(0)) u_target_if_kept_add (
        .operand_a (event_offset_long), .operand_b (triple_stride_q), .sum (target_if_kept)
    );
    l1d_pf3_ks_add #(.WIDTH(13), .SUBTRACT(1)) u_offset_delta_add (
        .operand_a (event_offset_padded), .operand_b (offset_padded), .sum (offset_delta)
    );
    l1d_pf3_ks_add #(.WIDTH(13), .SUBTRACT(1)) u_expected_if_new_add (
        .operand_a (event_offset_double), .operand_b (offset_padded), .sum (expected_if_new)
    );
    l1d_pf3_ks_add #(.WIDTH(15), .SUBTRACT(1)) u_triple_stride_if_new_add (
        .operand_a (event_triple_offset_long), .operand_b (triple_offset_long), .sum (triple_stride_if_new)
    );
    l1d_pf3_ks_add #(.WIDTH(15), .SUBTRACT(1)) u_target_if_new_add (
        .operand_a (event_quad_offset_long), .operand_b (triple_offset_long), .sum (target_if_new)
    );
    always @* begin : next_proc
        case (trust_state_q)
            2'd0:   trust_state_next = correct ? 2'd2 : 2'd1;
            2'd1:  trust_state_next = correct ? 2'd2 : 2'd3;
            2'd2: trust_state_next = correct ? 2'd2 : 2'd0;
            default:  trust_state_next = correct ? 2'd1  : 2'd3;
        endcase
        fresh_state = fresh_correct ? 2'd2 : 2'd1;
        if (fresh_hit) begin
            allocated_stride = fresh_stride;
            allocated_expected    = fresh_expected;
            allocated_triple_stride     = fresh_triple_stride;
            allocated_target    = fresh_target;
            allocated_stride_nonzero     = fresh_stride_nonzero;
        end
        else begin
            allocated_stride = {13{1'b0}};
            allocated_expected    = {1'b0, prev_offset};
            allocated_triple_stride     = {15{1'b0}};
            allocated_target    = {{3{1'b0}}, prev_offset};
            allocated_stride_nonzero     = 1'b0;
        end
    end
    assign sel_allocated = allocate_copies[3];
    assign sel_hold  = {4{~allocate_copies[3]}} & ~own_hit_copies[3:0];
    assign sel_kept_stride  = {4{~allocate_copies[3] & steady}} & own_hit_copies[3:0];
    assign sel_new_stride   = {4{~allocate_copies[3] & ~steady & same_page}}
                       & own_hit_copies[3:0];
    assign sel_restart  = {4{~allocate_copies[3] & ~steady & ~same_page}}
                       & own_hit_copies[3:0];
    always @(posedge clk) begin : card_control_proc
        if (rst || clear) begin
            valid_q <= 1'b0;
            trust_state_q <= 2'd0;
        end
        else begin
            valid_q <= view_valid;
            if (allocate_copies[4]) begin
                trust_state_q <= fresh_hit ? fresh_state : 2'd0;
            end
            else if (own_hit_copies[4]) begin
                trust_state_q <= trust_state_next;
            end
        end
    end
    always @(posedge clk) begin : card_data_proc
        stride_q <= ({13{sel_kept_stride[0] | sel_hold[0]}} & stride_q)
                  | ({13{sel_new_stride[0]}}   & offset_delta)
                  | ({13{sel_allocated}}    & allocated_stride);
        expected_q    <= ({13{sel_kept_stride[1]}}  & expected_if_kept)
                  | ({13{sel_new_stride[1]}}   & expected_if_new)
                  | ({13{sel_restart[1]}}  & event_offset_padded)
                  | ({13{sel_hold[1]}}  & expected_q)
                  | ({13{sel_allocated}}    & allocated_expected);
        triple_stride_q     <= ({15{sel_kept_stride[2] | sel_hold[2]}} & triple_stride_q)
                  | ({15{sel_new_stride[2]}}   & triple_stride_if_new)
                  | ({15{sel_allocated}}    & allocated_triple_stride);
        target_q    <= ({15{sel_kept_stride[3]}}  & target_if_kept)
                  | ({15{sel_new_stride[3]}}   & target_if_new)
                  | ({15{sel_restart[3]}}  & event_offset_long)
                  | ({15{sel_hold[3]}}  & target_q)
                  | ({15{sel_allocated}}    & allocated_target);
        stride_nonzero_q     <= ((sel_kept_stride[0] | sel_hold[0]) & stride_nonzero_q)
                  | (sel_new_stride[0] & stride_nonzero_if_new)
                  | (sel_allocated & allocated_stride_nonzero);
        if (allocate_copies[1]) begin
            offset_q  <= fresh_hit ? event_offset  : prev_offset;
            triple_offset_q <= fresh_hit ? event_triple_offset : prev_triple_offset;
            page_hash_q  <= fresh_hit ? event_page_hash  : prev_page_hash;
        end
        else if (own_hit_copies[4]) begin
            offset_q  <= event_offset;
            triple_offset_q <= event_triple_offset;
            page_hash_q  <= event_page_hash;
        end
        if (allocate_copies[4]) begin
            is_store_q  <= prev_is_store;
            pc_tag_q <= prev_pc_tag;
        end
        lane_key_match_q <= lane_key_match;
    end
    always @* begin : s1_page_match_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_page_match[lane_idx] = (s1_lane_page_hash[lane_idx*10 +: 10] == page_hash_q);
        end
    end
    always @(posedge clk) begin : page_hash_written_proc
        if (rst) begin
            page_hash_from_event_q <= 1'b0;
            page_hash_from_prev_q  <= 1'b0;
        end
        else begin
            page_hash_from_event_q <= allocate_copies[1] ? fresh_hit : own_hit_copies[4];
            page_hash_from_prev_q  <= allocate_copies[1] & ~fresh_hit;
        end
        lane_page_match_q <= lane_page_match;
    end
    always @* begin : s1_key_match_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_key_match[lane_idx] = (s1_lane_pc_tag[lane_idx*12 +: 12] == pc_tag_q)
                                & (s1_lane_is_store[lane_idx] == is_store_q);
        end
    end
    assign may_hit_next = |(s1_event_lane_onehot & (lane_key_match | s1_lane_prev_prev_key_match));
    always @(posedge clk) begin : hit_event_proc
        hit_event_offset_q        <= s1_event_offset        & {12{may_hit_next}};
        hit_event_triple_offset_q <= s1_event_triple_offset & {14{may_hit_next}};
    end
    always @(posedge clk) begin : key_written_proc
        if (rst) begin
            key_written_q <= 1'b0;
        end
        else begin
            key_written_q <= allocate_copies[4];
        end
    end
    always @* begin : class_proc
        if (!view_valid) begin
            replace_class = 3'd0;
        end
        else begin
            case (view_state)
                2'd3: replace_class = 3'd1;
                2'd0:   replace_class = 3'd2;
                2'd1:  replace_class = 3'd3;
                default:  replace_class = 3'd4;
            endcase
        end
    end
endmodule
`default_nettype wire
`endif
