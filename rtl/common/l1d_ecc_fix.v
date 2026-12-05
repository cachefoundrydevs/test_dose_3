`ifndef L1D_ECC_FIX_V
`define L1D_ECC_FIX_V
`default_nettype none
module l1d_ecc_fix #(
    parameter DATA_WIDTH = 64,
    parameter HAMMING_WIDTH  = 7
) (
    input  wire [DATA_WIDTH-1:0] data,
    input  wire [HAMMING_WIDTH-1:0]  syndrome,
    input  wire              fix_enable,
    output wire [DATA_WIDTH-1:0] fixed_data
);
    function integer find_code_position;
        input integer wanted_data_bit;
        integer code_position;
        integer data_positions_seen;
        integer is_power_of_two;
        integer check_bit_idx;
        begin
            find_code_position = 0;
            data_positions_seen     = 0;
            for (code_position = 1; code_position <= DATA_WIDTH + HAMMING_WIDTH; code_position = code_position + 1) begin
                is_power_of_two = 0;
                for (check_bit_idx = 0; check_bit_idx <= HAMMING_WIDTH; check_bit_idx = check_bit_idx + 1)
                    if (code_position == (1 << check_bit_idx)) is_power_of_two = 1;
                if (is_power_of_two == 0) begin
                    if (data_positions_seen == wanted_data_bit) find_code_position = code_position;
                    data_positions_seen = data_positions_seen + 1;
                end
            end
        end
    endfunction
    localparam SYNDROME_LOW_WIDTH = HAMMING_WIDTH / 2;
    wire [(1 << SYNDROME_LOW_WIDTH)-1:0]           syndrome_low_onehot;
    wire [(1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH))-1:0] syndrome_high_onehot;
    genvar low_value, high_value;
    generate
        for (low_value = 0; low_value < (1 << SYNDROME_LOW_WIDTH); low_value = low_value + 1) begin : g_syndrome_low
            assign syndrome_low_onehot[low_value] = (syndrome[SYNDROME_LOW_WIDTH-1:0] == low_value);
        end
        for (high_value = 0; high_value < (1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH)); high_value = high_value + 1) begin : g_syndrome_high
            assign syndrome_high_onehot[high_value] = (syndrome[HAMMING_WIDTH-1:SYNDROME_LOW_WIDTH] == high_value);
        end
    endgenerate
    wire [DATA_WIDTH-1:0] flip_mask;
    genvar data_bit_idx;
    generate
        for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1) begin : g_flip_bit
            assign flip_mask[data_bit_idx] = fix_enable & syndrome_low_onehot[find_code_position(data_bit_idx) % (1 << SYNDROME_LOW_WIDTH)]
                                        & syndrome_high_onehot[(find_code_position(data_bit_idx) >> SYNDROME_LOW_WIDTH) % (1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH))];
        end
    endgenerate
    assign fixed_data = data ^ flip_mask;
endmodule
`default_nettype wire
`endif
