`ifndef L1D_PF3_FOLD_V
`define L1D_PF3_FOLD_V
`default_nettype none
module l1d_pf3_fold #(
    parameter IN_WIDTH  = 59,
    parameter OUT_WIDTH = 12
) (
    input  wire [IN_WIDTH-1:0]  in_bits,
    output reg  [OUT_WIDTH-1:0] folded_bits
);
    always @* begin : fold_proc
        integer bit_idx;
        folded_bits = {OUT_WIDTH{1'b0}};
        for (bit_idx = 0; bit_idx < IN_WIDTH; bit_idx = bit_idx + 1) begin
            folded_bits[bit_idx % OUT_WIDTH] = folded_bits[bit_idx % OUT_WIDTH] ^ in_bits[bit_idx];
        end
    end
endmodule
`default_nettype wire
`endif
