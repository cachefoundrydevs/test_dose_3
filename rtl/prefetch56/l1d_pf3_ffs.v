// ==========================================================================
// l1d_pf3_ffs.v - find first set: the lowest 1 of a vector (and the second
//                 lowest), as one-hots, built as a parallel prefix (log
//                 depth, rule T-9)
// ==========================================================================
// IN SIMPLE WORDS : a row of W boxes, some ticked. The output keeps only the
//   lowest ticked box. Written as a loop ("seen so far") the logic becomes
//   a chain of W gates one after the other; here every box instead learns
//   "is any lower box ticked?" from a prefix OR tree, which doubles the
//   distance it looks back at each level, so only log2(WIDTH) levels are needed
//   (5 for 32 boxes). The same idea as a Kogge-Stone adder's carry. A
//   second tree, "are two or more lower boxes ticked?", gives the second
//   lowest ticked box the same way (pairs of counts saturating at 2).
//
// STAGE / CYCLE   : combinational, used inside a stage of the parent.
// INSTANTIATED BY : l1d_pf3_sms_core (PHT write: first / second line, FT /
//   AT free slot), l1d_pf3_sms_expand (next line of a slot).
//
// PARAMETERS:
//   name  default unit  meaning
//   W     32      bits  vector width (any width >= 2)
//
// PORTS:
//   in_bits   in  W  the vector
//   lowest_onehot   out W  its lowest 1 as a one-hot (all 0 if none)
//   second_lowest_onehot  out W  its second lowest 1 as a one-hot (0 if fewer than 2)
//   any_set  out 1  in_bits has a 1
//   two_or_more_set  out 1  in_bits has two 1s or more
//
// WORKED EXAMPLE: WIDTH = 8, in_bits = 8'b0110_1000 -> lowest_onehot = 8'b0000_1000,
//   second_lowest_onehot = 8'b0010_0000, any_set = 1, two_or_more_set = 1. in_bits = 0 -> all 0.
//
// LOGIC PREFIX_LEVELS (T-9): prefix clog2(WIDTH) levels (5 for 32, an AO21 each for
//   the two-or-more tree) + AND 1. Unused outputs are removed by synthesis.
// ASSUMPTIONS (V-9.2): none.
// HIERARCHY NOTE: in the timed tree this module is kept as its own level of
//   hierarchy (keep_hierarchy attribute; removed in this cache_for_synth copy,
//   see README.md), so the
//   mapper keeps the log-depth prefix tree instead of folding it into the
//   surrounding logic as a chain of gates (seen in the whole-unit runs).
// ==========================================================================
`ifndef L1D_PF3_FFS_V
`define L1D_PF3_FFS_V
`default_nettype none

module l1d_pf3_ffs #(
    parameter WIDTH = 32 // default 32 bits: vector width
) (
    input  wire [WIDTH-1:0] in_bits,  // WIDTH = 32 bits: the vector
    output wire [WIDTH-1:0] lowest_onehot,  // WIDTH = 32 bits: lowest 1, one-hot
    output wire [WIDTH-1:0] second_lowest_onehot, // WIDTH = 32 bits: second lowest 1, one-hot
    output wire         any_set, // the vector has a 1
    output wire         two_or_more_set  // the vector has two 1s or more
);

    // ---- local constants (value at the default) ----
    localparam PREFIX_LEVELS = $clog2(WIDTH);                  // 5 levels

    // prefix_any[l] bit i = OR of in_bits[i - 2^l + 1 .. i] (inclusive prefix
    // after level l); level 0 is the input itself
    wire [(PREFIX_LEVELS+1)*WIDTH-1:0] prefix_any;                 // 6 x 32 bits
    // prefix_two[l] bit i = two or more 1s in the same window
    wire [(PREFIX_LEVELS+1)*WIDTH-1:0] prefix_two;                // 6 x 32 bits
    wire [WIDTH-1:0]            lower_any;                  // 32: a lower bit is 1
    wire [WIDTH-1:0]            lower_two;                 // 32: two lower bits are 1

    assign prefix_any[WIDTH-1:0]  = in_bits;
    assign prefix_two[WIDTH-1:0] = {WIDTH{1'b0}};

    genvar level_idx; // generate index: prefix level
    genvar bit_idx;   // generate index: bit
    generate
        for (level_idx = 0; level_idx < PREFIX_LEVELS; level_idx = level_idx + 1) begin : g_level
            for (bit_idx = 0; bit_idx < WIDTH; bit_idx = bit_idx + 1) begin : g_bit
                if (bit_idx >= (1 << level_idx)) begin : g_combine
                    // look back 2^level bits
                    assign prefix_any[(level_idx+1)*WIDTH + bit_idx] =
                        prefix_any[level_idx*WIDTH + bit_idx]
                        | prefix_any[level_idx*WIDTH + bit_idx - (1 << level_idx)];
                    // two or more: in either half, or one in each half
                    assign prefix_two[(level_idx+1)*WIDTH + bit_idx] =
                        prefix_two[level_idx*WIDTH + bit_idx]
                        | prefix_two[level_idx*WIDTH + bit_idx - (1 << level_idx)]
                        | (prefix_any[level_idx*WIDTH + bit_idx]
                           & prefix_any[level_idx*WIDTH + bit_idx - (1 << level_idx)]);
                end
                else begin : g_pass
                    assign prefix_any[(level_idx+1)*WIDTH + bit_idx]  = prefix_any[level_idx*WIDTH + bit_idx];
                    assign prefix_two[(level_idx+1)*WIDTH + bit_idx] = prefix_two[level_idx*WIDTH + bit_idx];
                end // else (nothing further back)
            end // for bit_idx
        end // for level_idx
    endgenerate

    // a lower bit is 1: the inclusive prefix of the bit below
    assign lower_any   = {prefix_any[PREFIX_LEVELS*WIDTH +: WIDTH-1], 1'b0};
    assign lower_two  = {prefix_two[PREFIX_LEVELS*WIDTH +: WIDTH-1], 1'b0};
    assign lowest_onehot  = in_bits & ~lower_any;
    assign second_lowest_onehot = in_bits & lower_any & ~lower_two;
    assign any_set = prefix_any[PREFIX_LEVELS*WIDTH + WIDTH-1];
    assign two_or_more_set = prefix_two[PREFIX_LEVELS*WIDTH + WIDTH-1];

endmodule

`default_nettype wire
`endif // L1D_PF3_FFS_V
