`ifndef L1D_PF3_STRIDE_ANEW_V
`define L1D_PF3_STRIDE_ANEW_V
`default_nettype none
module l1d_pf3_stride_anew (
    input  wire [11:0]   event_pc_tag,
    input  wire               event_is_store,
    input  wire [11:0]  event_offset,
    input  wire [13:0]  event_triple_offset,
    input  wire [9:0]    event_page_hash,
    input  wire [11:0]   prev_pc_tag,
    input  wire               prev_is_store,
    input  wire [11:0]  prev_offset,
    input  wire [13:0]  prev_triple_offset,
    input  wire [9:0]    prev_page_hash,
    output wire               fresh_key_match,
    output wire               fresh_correct,
    output wire [12:0]    fresh_stride,
    output wire [12:0]    fresh_expected,
    output wire [14:0]  fresh_triple_stride,
    output wire [14:0]  fresh_target,
    output wire               fresh_stride_nonzero
);
    wire                same_page;
    wire [12:0] prev_offset_padded;
    wire [12:0] event_offset_padded;
    wire [12:0] event_offset_double;
    wire [14:0]    event_offset_long;
    wire [14:0]    event_triple_offset_long;
    wire [14:0]    event_quad_offset_long;
    wire [14:0]    prev_triple_offset_long;
    wire [12:0] offset_delta;
    wire [12:0] expected_if_new;
    wire [14:0]    triple_stride_if_new;
    wire [14:0]    target_if_new;
    assign fresh_key_match      = (prev_pc_tag == event_pc_tag) & (prev_is_store == event_is_store);
    assign same_page  = (prev_page_hash == event_page_hash);
    assign fresh_correct  = same_page & (prev_offset == event_offset);
    assign prev_offset_padded     = {1'b0, prev_offset};
    assign event_offset_padded  = {1'b0, event_offset};
    assign event_offset_double = {event_offset, 1'b0};
    assign event_offset_long    = {{3{1'b0}}, event_offset};
    assign event_triple_offset_long   = {1'b0, event_triple_offset};
    assign event_quad_offset_long   = {1'b0, event_offset, 2'b00};
    assign prev_triple_offset_long      = {1'b0, prev_triple_offset};
    l1d_pf3_ks_add #(.WIDTH(13), .SUBTRACT(1)) u_offset_delta_add (
        .operand_a (event_offset_padded), .operand_b (prev_offset_padded), .sum (offset_delta)
    );
    l1d_pf3_ks_add #(.WIDTH(13), .SUBTRACT(1)) u_expected_if_new_add (
        .operand_a (event_offset_double), .operand_b (prev_offset_padded), .sum (expected_if_new)
    );
    l1d_pf3_ks_add #(.WIDTH(15), .SUBTRACT(1)) u_triple_stride_if_new_add (
        .operand_a (event_triple_offset_long), .operand_b (prev_triple_offset_long), .sum (triple_stride_if_new)
    );
    l1d_pf3_ks_add #(.WIDTH(15), .SUBTRACT(1)) u_target_if_new_add (
        .operand_a (event_quad_offset_long), .operand_b (prev_triple_offset_long), .sum (target_if_new)
    );
    assign fresh_stride = same_page ? offset_delta   : {13{1'b0}};
    assign fresh_expected    = same_page ? expected_if_new : event_offset_padded;
    assign fresh_triple_stride     = same_page ? triple_stride_if_new  : {15{1'b0}};
    assign fresh_target    = same_page ? target_if_new : event_offset_long;
    assign fresh_stride_nonzero     = same_page & (event_offset != prev_offset);
endmodule
`default_nettype wire
`endif
