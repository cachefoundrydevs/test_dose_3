// ==========================================================================
// l1d_pf3_fold.v - XOR fold of IN_WIDTH bits into OUT_WIDTH bits (one copy of a
//                  replicated hash, fanout split)
// ==========================================================================
// IN SIMPLE WORDS : the input bits are dealt round-robin into OUT_WIDTH piles
//   (bit i goes to pile i % OUT_WIDTH) and each pile is XORed into one output
//   bit. A block that needs the folded value in many places keeps several
//   copies of this fold, each feeding a few places, so no copy's output
//   has to drive every load through a long buffer tree (rule T-6). Kept as
//   its own level of hierarchy so synthesis does not merge the copies
//   (same inputs -> same logic would otherwise be shared).
//
// STAGE / CYCLE   : combinational, inside a stage of the parent.
// INSTANTIATED BY : l1d_pf3_stride (u_pc_tag_fold: the S1 PC tag of every
//   lane, one copy per group of cards, compared with each card's key).
//
// PARAMETERS:
//   name    default unit  meaning
//   IN_WIDTH    59      bits  input width
//   OUT_WIDTH   12      bits  output width (folded)
//
// PORTS:
//   din   in  IN_WIDTH   the bits to fold
//   dout  out OUT_WIDTH  folded_bits[k] = XOR of in_bits[i] for all i with i % OUT_WIDTH = k
//
// WORKED EXAMPLE: IN_WIDTH = 6, OUT_WIDTH = 3, din = 6'b101_011 ->
//   folded_bits[0] = in_bits[0]^in_bits[3] = 1^1 = 0, folded_bits[1] = in_bits[1]^in_bits[4] = 1^0 = 1,
//   folded_bits[2] = in_bits[2]^in_bits[5] = 0^1 = 1 -> dout = 3'b110.
//
// LOGIC LEVELS (T-9): ceil(log2(ceil(IN_WIDTH / OUT_WIDTH))) XOR2 levels (3 for
//   the default: 5 bits per output).
// ASSUMPTIONS (V-9.2): none.
// ==========================================================================
`ifndef L1D_PF3_FOLD_V
`define L1D_PF3_FOLD_V
`default_nettype none

module l1d_pf3_fold #(
    parameter IN_WIDTH  = 59, // default 59 bits: input width
    parameter OUT_WIDTH = 12  // default 12 bits: output width
) (
    input  wire [IN_WIDTH-1:0]  in_bits,  // IN_WIDTH = 59 bits: bits to fold
    output reg  [OUT_WIDTH-1:0] folded_bits  // OUT_WIDTH = 12 bits: folded value
);

    always @* begin : fold_proc
        integer bit_idx; // walks the input bits
        folded_bits = {OUT_WIDTH{1'b0}};
        for (bit_idx = 0; bit_idx < IN_WIDTH; bit_idx = bit_idx + 1) begin
            folded_bits[bit_idx % OUT_WIDTH] = folded_bits[bit_idx % OUT_WIDTH] ^ in_bits[bit_idx];
        end // for bit_idx
    end // always fold_proc

endmodule

`default_nettype wire
`endif // L1D_PF3_FOLD_V
