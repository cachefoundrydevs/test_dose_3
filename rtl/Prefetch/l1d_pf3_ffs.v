`ifndef L1D_PF3_FFS_V
`define L1D_PF3_FFS_V
`default_nettype none
module l1d_pf3_ffs #(
    parameter WIDTH = 32
) (
    input  wire [WIDTH-1:0] in_bits,
    output wire [WIDTH-1:0] lowest_onehot,
    output wire [WIDTH-1:0] second_lowest_onehot,
    output wire         any_set,
    output wire         two_or_more_set
);
    localparam PREFIX_LEVELS = $clog2(WIDTH);
    wire [(PREFIX_LEVELS+1)*WIDTH-1:0] prefix_any;
    wire [(PREFIX_LEVELS+1)*WIDTH-1:0] prefix_two;
    wire [WIDTH-1:0]            lower_any;
    wire [WIDTH-1:0]            lower_two;
    assign prefix_any[WIDTH-1:0]  = in_bits;
    assign prefix_two[WIDTH-1:0] = {WIDTH{1'b0}};
    genvar level_idx;
    genvar bit_idx;
    generate
        for (level_idx = 0; level_idx < PREFIX_LEVELS; level_idx = level_idx + 1) begin : g_level
            for (bit_idx = 0; bit_idx < WIDTH; bit_idx = bit_idx + 1) begin : g_bit
                if (bit_idx >= (1 << level_idx)) begin : g_combine
                    assign prefix_any[(level_idx+1)*WIDTH + bit_idx] =
                        prefix_any[level_idx*WIDTH + bit_idx]
                        | prefix_any[level_idx*WIDTH + bit_idx - (1 << level_idx)];
                    assign prefix_two[(level_idx+1)*WIDTH + bit_idx] =
                        prefix_two[level_idx*WIDTH + bit_idx]
                        | prefix_two[level_idx*WIDTH + bit_idx - (1 << level_idx)]
                        | (prefix_any[level_idx*WIDTH + bit_idx]
                           & prefix_any[level_idx*WIDTH + bit_idx - (1 << level_idx)]);
                end
                else begin : g_pass
                    assign prefix_any[(level_idx+1)*WIDTH + bit_idx]  = prefix_any[level_idx*WIDTH + bit_idx];
                    assign prefix_two[(level_idx+1)*WIDTH + bit_idx] = prefix_two[level_idx*WIDTH + bit_idx];
                end
            end
        end
    endgenerate
    assign lower_any   = {prefix_any[PREFIX_LEVELS*WIDTH +: WIDTH-1], 1'b0};
    assign lower_two  = {prefix_two[PREFIX_LEVELS*WIDTH +: WIDTH-1], 1'b0};
    assign lowest_onehot  = in_bits & ~lower_any;
    assign second_lowest_onehot = in_bits & lower_any & ~lower_two;
    assign any_set = prefix_any[PREFIX_LEVELS*WIDTH + WIDTH-1];
    assign two_or_more_set = prefix_two[PREFIX_LEVELS*WIDTH + WIDTH-1];
endmodule
`default_nettype wire
`endif
