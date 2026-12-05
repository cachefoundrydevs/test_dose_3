`ifndef L1D_PF3_KEEP_OR_V
`define L1D_PF3_KEEP_OR_V
`default_nettype none
module l1d_pf3_keep_or #(
    parameter TERMS = 8
) (
    input  wire [TERMS-1:0] keep_terms,
    input  wire [TERMS-1:0] drop_terms,
    output wire         any_kept
);
    assign any_kept = |(keep_terms & ~drop_terms);
endmodule
`default_nettype wire
`endif
