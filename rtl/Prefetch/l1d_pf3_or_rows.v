`ifndef L1D_PF3_OR_ROWS_V
`define L1D_PF3_OR_ROWS_V
`default_nettype none
module l1d_pf3_or_rows #(
    parameter ROW_WIDTH = 6,
    parameter ROWS = 16
) (
    input  wire [ROWS*ROW_WIDTH-1:0] rows,
    output reg  [ROW_WIDTH-1:0]   rows_or
);
    always @* begin : or_proc
        integer row_idx;
        rows_or = {ROW_WIDTH{1'b0}};
        for (row_idx = 0; row_idx < ROWS; row_idx = row_idx + 1) begin
            rows_or = rows_or | rows[row_idx*ROW_WIDTH +: ROW_WIDTH];
        end
    end
endmodule
`default_nettype wire
`endif
