// ==========================================================================
// l1d_pf3_ks_add.v - Kogge-Stone adder / subtractor (combinational)
// ==========================================================================
// IN SIMPLE WORDS : adds (or subtracts) two WIDTH-bit numbers with a carry
//   tree of log2(WIDTH) levels instead of a ripple chain. The flow maps a
//   plain "+" of 13 bits into a 9-cell ripple chain (measured, stride
//   DESIGN.md section 8), so every adder of the prefetch system that sits
//   on a timed path uses this block.
// STAGE / CYCLE   : combinational, inside the stage of its parent.
// INSTANTIATED BY : l1d_pf3_stride_entry (4 copies per entry),
//   l1d_pf3_stride (virtual entry, S1 lane math), l1d_pf3_stream.
//
// PARAMETERS:
//   name  default  unit  meaning
//   W     13       bits  operand and result width
//   SUBTRACT   0        flag  0: sum = a + b, 1: sum = a - b (two's complement)
//
// PORTS (default widths):
//   a    in  13  first operand
//   b    in  13  second operand
//   sum  out 13  a + b or a - b, modulo 2**WIDTH (combinational)
//
// LOGIC PREFIX_LEVELS (T-9, estimate): generate/propagate 1, prefix
//   ceil(log2(WIDTH)) AO21 levels (4 at WIDTH = 13 to 16), sum XOR 1: 6 cells.
//
// WORKED EXAMPLE : WIDTH = 13, SUBTRACT = 1, a = 5, b = 7 -> sum = 8190 (= -2).
//
// ASSUMPTIONS (V-9.2): A1 WIDTH >= 2. Nothing else: pure combinational logic.
// HIERARCHY NOTE: in the timed tree this module is kept as its own level of
//   hierarchy (keep_hierarchy attribute; removed in this cache_for_synth copy,
//   see README.md), so the
//   mapper keeps the Kogge-Stone carry tree instead of turning it into a
//   ripple (MAJ) chain inside the surrounding logic (seen in the
//   whole-unit runs).
// ==========================================================================
`ifndef L1D_PF3_KS_ADD_V
`define L1D_PF3_KS_ADD_V
`default_nettype none

module l1d_pf3_ks_add #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter WIDTH   = 13, // default 13 bits: operand width
    parameter SUBTRACT = 0   // default 0: 0 = add, 1 = subtract
) (
    // ---- operands in ----
    input  wire [WIDTH-1:0] operand_a,   // WIDTH = 13 bits, first operand
    input  wire [WIDTH-1:0] operand_b,   // WIDTH = 13 bits, second operand
    // ---- result out (combinational) ----
    output wire [WIDTH-1:0] sum  // WIDTH = 13 bits, a + b or a - b
);

    // ---- local constants (value at the default) ----
    localparam PREFIX_LEVELS = $clog2(WIDTH);                 // 4 prefix levels

    // ---- declarations ----
    wire [WIDTH-1:0] operand_b_effective;          // WIDTH = 13 bits: b, or ~b for a subtract
    wire         carry_in;       // 1 for a subtract (two's complement)
    reg  [WIDTH-1:0] carry_generate;            // WIDTH = 13 bits: carry generate per bit
    reg  [WIDTH-1:0] carry_propagate;           // WIDTH = 13 bits: carry propagate per bit
    reg  [WIDTH-1:0] group_generate;      // WIDTH = 13 bits: group generate, running
    reg  [WIDTH-1:0] group_propagate;     // WIDTH = 13 bits: group propagate, running
    reg  [WIDTH-1:0] group_generate_next;       // WIDTH = 13 bits: group generate, next level
    reg  [WIDTH-1:0] group_propagate_next;      // WIDTH = 13 bits: group propagate, next
    reg  [WIDTH-1:0] carry;          // WIDTH = 13 bits: carry into each bit
    reg  [WIDTH-1:0] sum_bits;       // WIDTH = 13 bits: the result

    assign operand_b_effective    = (SUBTRACT != 0) ? ~operand_b : operand_b;
    assign carry_in = (SUBTRACT != 0) ? 1'b1 : 1'b0;

    // ======================================================================
    // carry tree: generate / propagate, then log2(WIDTH) prefix levels
    // ======================================================================
    always @* begin : prefix_proc
        integer level_idx; // walks the prefix levels
        integer bit_idx; // walks the bits
        integer combine_span; // distance of the prefix combine
        // bit level: the carry-in is folded into bit 0's generate
        carry_generate  = operand_a & operand_b_effective;
        carry_propagate = operand_a ^ operand_b_effective;
        group_generate  = carry_generate;
        group_propagate = carry_propagate;
        group_generate[0] = carry_generate[0] | (carry_propagate[0] & carry_in);
        // Kogge-Stone: at level k every bit combines with the bit 2**k
        // below it, so after PREFIX_LEVELS levels each bit holds its full group
        combine_span = 1;
        for (level_idx = 0; level_idx < PREFIX_LEVELS; level_idx = level_idx + 1) begin
            for (bit_idx = 0; bit_idx < WIDTH; bit_idx = bit_idx + 1) begin
                if (bit_idx >= combine_span) begin
                    group_generate_next[bit_idx]  = group_generate[bit_idx]
                        | (group_propagate[bit_idx] & group_generate[bit_idx - combine_span]);
                    group_propagate_next[bit_idx] = group_propagate[bit_idx]
                        & group_propagate[bit_idx - combine_span];
                end
                else begin
                    group_generate_next[bit_idx]  = group_generate[bit_idx];
                    group_propagate_next[bit_idx] = group_propagate[bit_idx];
                end // else (bit below the span)
            end // for bit_idx
            group_generate  = group_generate_next;
            group_propagate = group_propagate_next;
            combine_span       = combine_span * 2;
        end // for level_idx
        // carry into bit i is the group generate of bits i-1 .. 0
        carry[0] = carry_in;
        for (bit_idx = 1; bit_idx < WIDTH; bit_idx = bit_idx + 1) begin
            carry[bit_idx] = group_generate[bit_idx - 1];
        end // for bit_idx
        sum_bits = carry_propagate ^ carry;
    end // always prefix_proc

    assign sum = sum_bits;

endmodule

`default_nettype wire
`endif // L1D_PF3_KS_ADD_V
