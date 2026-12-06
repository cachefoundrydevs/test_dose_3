`ifndef L1D_PF3_PG_ADD_V
`define L1D_PF3_PG_ADD_V
`default_nettype none
module l1d_pf3_pg_add #(
    parameter WIDTH = 13
) (
    input  wire [WIDTH-1:0] propagate,
    input  wire [WIDTH-1:0] generate_bits,
    input  wire             carry_in,
    output wire [WIDTH-1:0] sum
);
    localparam PREFIX_LEVELS = $clog2(WIDTH);
    reg [WIDTH-1:0] group_generate;
    reg [WIDTH-1:0] group_propagate;
    reg [WIDTH-1:0] group_generate_next;
    reg [WIDTH-1:0] group_propagate_next;
    reg [WIDTH-1:0] carry;
    reg [WIDTH-1:0] sum_bits;
    always @* begin : prefix_proc
        integer level_idx;
        integer bit_idx;
        integer combine_span;
        group_generate    = generate_bits;
        group_propagate   = propagate;
        group_generate[0] = generate_bits[0] | (propagate[0] & carry_in);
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
                end
            end
            group_generate  = group_generate_next;
            group_propagate = group_propagate_next;
            combine_span    = combine_span * 2;
        end
        carry[0] = carry_in;
        for (bit_idx = 1; bit_idx < WIDTH; bit_idx = bit_idx + 1) begin
            carry[bit_idx] = group_generate[bit_idx - 1];
        end
        sum_bits = propagate ^ carry;
    end
    assign sum = sum_bits;
endmodule
`default_nettype wire
`endif
