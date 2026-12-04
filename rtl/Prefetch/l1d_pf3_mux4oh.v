// ==========================================================================
// l1d_pf3_mux4oh.v - a WIDTH-bit 4:1 select with one-hot selects, kept as its
//                    own level of hierarchy (rule T-9, two late bits)
// ==========================================================================
// IN SIMPLE WORDS : out = the input whose select bit is 1 (an AND-OR).
//   When two late decisions (a and b) pick among four results worked out
//   ahead of time, two 2:1 selects in series put two select levels on the
//   path of every result. Here the parent decodes the two late bits into
//   four one-hot selects ({a & b, ~a & b, a & ~b, ~a & ~b}) and this
//   module picks with one AND-OR level, so a result and a late bit each
//   pass one select only. Kept as its own hierarchy so synthesis does not
//   fold the late bits back into the logic before it.
//
// STAGE / CYCLE   : combinational, the last level of the parent's stage.
// INSTANTIATED BY : l1d_pf3_rank (stream / SMS decisions and the output
//   line per bank, by stride_valid and stream_valid); one instance per select.
//
// PARAMETERS:
//   name   default unit  meaning
//   W      32      bits  width
//   NUM_INPUTS  4       -     inputs (fixed at 4: value_3 .. value_0)
//
// PORTS:
//   sel_onehot  in  4  one-hot selects: bit k picks in_k (all 0: out = 0)
//   value_3     in  W  the result for sel_onehot[3]
//   value_2     in  W  the result for sel_onehot[2]
//   value_1     in  W  the result for sel_onehot[1]
//   value_0     in  W  the result for sel_onehot[0]
//   out     out W  the chosen result
//
// WORKED EXAMPLE: WIDTH = 4, value_3 = 4'b1000, value_2 = 4'b0100, value_1 = 4'b0010,
//   value_0 = 4'b0001, sel_onehot = 4'b0100 -> out = 4'b0100.
//
// LOGIC LEVELS (T-9): 2 (AO22 x 2 + OR2 per bit, or AO222 + AO21).
// ASSUMPTIONS (V-9.2): A1 sel_onehot has at most one bit set (the parent
//   decodes it from two bits, so it is one-hot by construction).
// ==========================================================================
`ifndef L1D_PF3_MUX4OH_V
`define L1D_PF3_MUX4OH_V
`default_nettype none

module l1d_pf3_mux4oh #(
    parameter WIDTH     = 32, // default 32 bits: width
    parameter NUM_INPUTS = 4   // default 4 inputs (fixed: value_3 .. value_0)
) (
    input  wire [NUM_INPUTS-1:0] sel_onehot, // NUM_INPUTS = 4: one-hot selects
    input  wire [WIDTH-1:0] value_3,    // WIDTH = 32 bits: result if sel_onehot[3]
    input  wire [WIDTH-1:0] value_2,    // WIDTH = 32 bits: result if sel_onehot[2]
    input  wire [WIDTH-1:0] value_1,    // WIDTH = 32 bits: result if sel_onehot[1]
    input  wire [WIDTH-1:0] value_0,    // WIDTH = 32 bits: result if sel_onehot[0]
    output wire [WIDTH-1:0] selected_value     // WIDTH = 32 bits: the chosen result
);

    // ---- the select: one AND-OR level ----
    assign selected_value = ({WIDTH{sel_onehot[3]}} & value_3) | ({WIDTH{sel_onehot[2]}} & value_2)
               | ({WIDTH{sel_onehot[1]}} & value_1) | ({WIDTH{sel_onehot[0]}} & value_0);

endmodule

`default_nettype wire
`endif // L1D_PF3_MUX4OH_V
