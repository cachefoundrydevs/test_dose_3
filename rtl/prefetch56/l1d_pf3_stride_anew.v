// ==========================================================================
// l1d_pf3_stride_anew.v - next contents of a stride card that the event
//                         before has just allocated, when this event hits it
// ==========================================================================
// IN SIMPLE WORDS : a card written by the event before (E-1) holds only E-1:
//   Initial, stride 0, offset = E-1's offset. If the next event E has the
//   same PC, the card's new contents depend on E and E-1 only, not on the
//   card, so they are the same for every card. They are worked out here
//   once per copy of the event register (EVENT_COPIES copies, each for 8
//   cards) instead of in every card behind a "view" select. The card then
//   picks these values or its own (from its flops) with one late 2:1
//   select by its alloc_q flop (rule T-9: the select is the last level,
//   not the first).
//
// STAGE / CYCLE   : S2 (all inputs are flops: the event copy and the copy of
//   the event before).
// INSTANTIATED BY : l1d_pf3_stride, generate g_event_copy, u_stride_anew, EVENT_COPIES = 8.
//
// PARAMETERS:
//   name    default unit  meaning
//   PC_TAG_WIDTH   12      bits  folded PC tag
//   PAGE_OFFSET_WIDTH  12      bits  page offset
//   PAGE_HASH_WIDTH    10      bits  page hash
//
// PORTS (default widths):
//   event_pc_tag, event_is_store     in  12, 1     the event E
//   event_offset, event_triple_offset     in  12, 14    its offset and 3 x offset
//   event_page_hash             in  10        its page hash
//   prev_pc_tag, prev_is_store       in  12, 1     the event before E-1
//   prev_offset, prev_triple_offset, prev_page_hash in  12,14,10
//   fresh_key_match             out 1   E has E-1's PC tag and store bit (a hit on
//                             the card E-1 allocated, if same set)
//   fresh_correct         out 1   that hit is "correct" (same page, offset
//                             equal to E-1's: stride 0 kept)
//   fresh_stride          out 13  new stride   (same page ? E - E-1 : 0)
//   fresh_expected             out 13  new expected (same page ? 2E - E-1 : E)
//   fresh_triple_stride              out 15  new 3 x stride
//   fresh_target             out 15  new target   (same page ? 4E - 3 E-1 : E)
//   fresh_stride_nonzero              out 1   new stride != 0
//
// WORKED EXAMPLE: E-1 offset 0x100, E offset 0x180, same page and PC ->
//   fresh_key_match 1, fresh_correct 0, fresh_stride 0x80, fresh_expected 0x200, fresh_triple_stride 0x180,
//   fresh_target 0x300, fresh_stride_nonzero 1 (the card goes Transient with stride 128).
//
// LOGIC LEVELS (T-9): tag compare 4; adders 6 (Kogge-Stone, parallel);
//   same-page select 1 = 7.
// ASSUMPTIONS (V-9.2): none (the keep case of the card rule gives the same
//   values here: a correct hit on stride 0 has E == E-1).
// ==========================================================================
`ifndef L1D_PF3_STRIDE_ANEW_V
`define L1D_PF3_STRIDE_ANEW_V
`default_nettype none

module l1d_pf3_stride_anew #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter PC_TAG_WIDTH  = 12, // default 12 bits: folded PC tag
    parameter PAGE_OFFSET_WIDTH = 12, // default 12 bits: page offset
    parameter PAGE_HASH_WIDTH   = 10  // default 10 bits: page hash
) (
    // ---- the event E (S2 copy) ----
    input  wire [PC_TAG_WIDTH-1:0]   event_pc_tag,    // PC_TAG_WIDTH = 12 bits
    input  wire               event_is_store,     // store event
    input  wire [PAGE_OFFSET_WIDTH-1:0]  event_offset,     // PAGE_OFFSET_WIDTH = 12 bits
    input  wire [PAGE_OFFSET_WIDTH+1:0]  event_triple_offset,    // 14 bits: 3 x event_offset
    input  wire [PAGE_HASH_WIDTH-1:0]    event_page_hash,     // PAGE_HASH_WIDTH = 10 bits
    // ---- the event before E-1 (copy) ----
    input  wire [PC_TAG_WIDTH-1:0]   prev_pc_tag,     // 12 bits
    input  wire               prev_is_store,      // store bit
    input  wire [PAGE_OFFSET_WIDTH-1:0]  prev_offset,      // 12 bits
    input  wire [PAGE_OFFSET_WIDTH+1:0]  prev_triple_offset,     // 14 bits: 3 x prev_offset
    input  wire [PAGE_HASH_WIDTH-1:0]    prev_page_hash,      // 10 bits
    // ---- the new contents of the card E-1 allocated, if E hits it ----
    output wire               fresh_key_match,     // same PC tag and store bit
    output wire               fresh_correct, // same page and same offset
    output wire [PAGE_OFFSET_WIDTH:0]    fresh_stride,  // 13 bits
    output wire [PAGE_OFFSET_WIDTH:0]    fresh_expected,     // 13 bits
    output wire [PAGE_OFFSET_WIDTH+2:0]  fresh_triple_stride,      // 15 bits
    output wire [PAGE_OFFSET_WIDTH+2:0]  fresh_target,     // 15 bits
    output wire               fresh_stride_nonzero       // new stride != 0
);

    // ---- derived sizes (value at the default) ----
    localparam STRIDE_WIDTH = PAGE_OFFSET_WIDTH + 1;              // 13 bits
    localparam TARGET_WIDTH    = PAGE_OFFSET_WIDTH + 3;              // 15 bits

    wire                same_page; // page hash equal
    wire [STRIDE_WIDTH-1:0] prev_offset_padded;    // 13 bits: {0, prev_offset}
    wire [STRIDE_WIDTH-1:0] event_offset_padded; // 13 bits: {0, event_offset}
    wire [STRIDE_WIDTH-1:0] event_offset_double;// 13 bits: 2 x event_offset
    wire [TARGET_WIDTH-1:0]    event_offset_long;   // 15 bits: event_offset
    wire [TARGET_WIDTH-1:0]    event_triple_offset_long;  // 15 bits: 3 x event_offset
    wire [TARGET_WIDTH-1:0]    event_quad_offset_long;  // 15 bits: 4 x event_offset
    wire [TARGET_WIDTH-1:0]    prev_triple_offset_long;     // 15 bits: 3 x prev_offset
    wire [STRIDE_WIDTH-1:0] offset_delta;     // 13 bits: event_offset - prev_offset
    wire [STRIDE_WIDTH-1:0] expected_if_new;   // 13 bits: 2 event_offset - prev_offset
    wire [TARGET_WIDTH-1:0]    triple_stride_if_new;    // 15 bits: 3 event_offset - 3 prev_offset
    wire [TARGET_WIDTH-1:0]    target_if_new;   // 15 bits: 4 event_offset - 3 prev_offset

    assign fresh_key_match      = (prev_pc_tag == event_pc_tag) & (prev_is_store == event_is_store);
    assign same_page  = (prev_page_hash == event_page_hash);
    assign fresh_correct  = same_page & (prev_offset == event_offset);
    assign prev_offset_padded     = {1'b0, prev_offset};
    assign event_offset_padded  = {1'b0, event_offset};
    assign event_offset_double = {event_offset, 1'b0};
    assign event_offset_long    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, event_offset};
    assign event_triple_offset_long   = {1'b0, event_triple_offset};
    assign event_quad_offset_long   = {1'b0, event_offset, 2'b00};
    assign prev_triple_offset_long      = {1'b0, prev_triple_offset};

    l1d_pf3_ks_add #(.WIDTH(STRIDE_WIDTH), .SUBTRACT(1)) u_offset_delta_add (
        .operand_a (event_offset_padded), .operand_b (prev_offset_padded), .sum (offset_delta)        // event_offset - prev_offset
    );
    l1d_pf3_ks_add #(.WIDTH(STRIDE_WIDTH), .SUBTRACT(1)) u_expected_if_new_add (
        .operand_a (event_offset_double), .operand_b (prev_offset_padded), .sum (expected_if_new)     // 2 event_offset - prev_offset
    );
    l1d_pf3_ks_add #(.WIDTH(TARGET_WIDTH), .SUBTRACT(1)) u_triple_stride_if_new_add (
        .operand_a (event_triple_offset_long), .operand_b (prev_triple_offset_long), .sum (triple_stride_if_new)         // 3 event_offset - 3 prev_offset
    );
    l1d_pf3_ks_add #(.WIDTH(TARGET_WIDTH), .SUBTRACT(1)) u_target_if_new_add (
        .operand_a (event_quad_offset_long), .operand_b (prev_triple_offset_long), .sum (target_if_new)        // 4 event_offset - 3 prev_offset
    );

    // other page: restart at E (stride 0, expected = target = E)
    assign fresh_stride = same_page ? offset_delta   : {STRIDE_WIDTH{1'b0}};
    assign fresh_expected    = same_page ? expected_if_new : event_offset_padded;
    assign fresh_triple_stride     = same_page ? triple_stride_if_new  : {TARGET_WIDTH{1'b0}};
    assign fresh_target    = same_page ? target_if_new : event_offset_long;
    assign fresh_stride_nonzero     = same_page & (event_offset != prev_offset);

endmodule

`default_nettype wire
`endif // L1D_PF3_STRIDE_ANEW_V
