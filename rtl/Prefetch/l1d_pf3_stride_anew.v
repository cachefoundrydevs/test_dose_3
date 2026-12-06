`ifndef L1D_PF3_STRIDE_ANEW_V
`define L1D_PF3_STRIDE_ANEW_V
`default_nettype none
module l1d_pf3_stride_anew #(
    parameter PC_TAG_WIDTH  = 12,
    parameter PAGE_OFFSET_WIDTH = 12,
    parameter PAGE_HASH_WIDTH   = 10
) (
    input  wire [PC_TAG_WIDTH-1:0]   event_pc_tag,
    input  wire               event_is_store,
    input  wire [PAGE_OFFSET_WIDTH-1:0]  event_offset,
    input  wire [PAGE_OFFSET_WIDTH+1:0]  event_triple_offset,
    input  wire [PAGE_HASH_WIDTH-1:0]    event_page_hash,
    input  wire [PC_TAG_WIDTH-1:0]   prev_pc_tag,
    input  wire               prev_is_store,
    input  wire [PAGE_OFFSET_WIDTH-1:0]  prev_offset,
    input  wire [PAGE_HASH_WIDTH-1:0]    prev_page_hash,
    input  wire [PAGE_OFFSET_WIDTH:0]    delta_propagate,
    input  wire [PAGE_OFFSET_WIDTH:0]    expected_propagate,
    input  wire [PAGE_OFFSET_WIDTH+2:0]  triple_propagate,
    input  wire [PAGE_OFFSET_WIDTH+2:0]  target_propagate,
    output wire               fresh_key_match,
    output wire               fresh_correct,
    output wire [PAGE_OFFSET_WIDTH:0]    fresh_stride,
    output wire [PAGE_OFFSET_WIDTH:0]    fresh_expected,
    output wire [PAGE_OFFSET_WIDTH+2:0]  fresh_triple_stride,
    output wire [PAGE_OFFSET_WIDTH+2:0]  fresh_target,
    output wire               fresh_stride_nonzero
);
    localparam STRIDE_WIDTH = PAGE_OFFSET_WIDTH + 1;
    localparam TARGET_WIDTH    = PAGE_OFFSET_WIDTH + 3;
    wire                same_page;
    wire [STRIDE_WIDTH-1:0] event_offset_padded;
    wire [STRIDE_WIDTH-1:0] event_offset_double;
    wire [TARGET_WIDTH-1:0]    event_offset_long;
    wire [TARGET_WIDTH-1:0]    event_triple_offset_long;
    wire [TARGET_WIDTH-1:0]    event_quad_offset_long;
    wire [STRIDE_WIDTH-1:0] offset_delta;
    wire [STRIDE_WIDTH-1:0] expected_if_new;
    wire [TARGET_WIDTH-1:0]    triple_stride_if_new;
    wire [TARGET_WIDTH-1:0]    target_if_new;
    assign fresh_key_match      = (prev_pc_tag == event_pc_tag) & (prev_is_store == event_is_store);
    assign same_page  = (prev_page_hash == event_page_hash);
    assign fresh_correct  = same_page & (prev_offset == event_offset);
    assign event_offset_padded  = {1'b0, event_offset};
    assign event_offset_double = {event_offset, 1'b0};
    assign event_offset_long    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, event_offset};
    assign event_triple_offset_long   = {1'b0, event_triple_offset};
    assign event_quad_offset_long   = {1'b0, event_offset, 2'b00};
    l1d_pf3_pg_add #(.WIDTH(STRIDE_WIDTH)) u_offset_delta_add (
        .propagate (delta_propagate), .generate_bits (event_offset_padded & ~delta_propagate), .carry_in (1'b1),
        .sum (offset_delta)
    );
    l1d_pf3_pg_add #(.WIDTH(STRIDE_WIDTH)) u_expected_if_new_add (
        .propagate (expected_propagate), .generate_bits (event_offset_double & ~expected_propagate), .carry_in (1'b1),
        .sum (expected_if_new)
    );
    l1d_pf3_pg_add #(.WIDTH(TARGET_WIDTH)) u_triple_stride_if_new_add (
        .propagate (triple_propagate), .generate_bits (event_triple_offset_long & ~triple_propagate), .carry_in (1'b1),
        .sum (triple_stride_if_new)
    );
    l1d_pf3_pg_add #(.WIDTH(TARGET_WIDTH)) u_target_if_new_add (
        .propagate (target_propagate), .generate_bits (event_quad_offset_long & ~target_propagate), .carry_in (1'b1),
        .sum (target_if_new)
    );
    assign fresh_stride = same_page ? offset_delta   : {STRIDE_WIDTH{1'b0}};
    assign fresh_expected    = same_page ? expected_if_new : event_offset_padded;
    assign fresh_triple_stride     = same_page ? triple_stride_if_new  : {TARGET_WIDTH{1'b0}};
    assign fresh_target    = same_page ? target_if_new : event_offset_long;
    assign fresh_stride_nonzero     = same_page & (event_offset != prev_offset);
endmodule
`default_nettype wire
`endif
