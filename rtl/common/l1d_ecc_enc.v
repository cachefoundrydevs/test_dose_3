`ifndef L1D_ECC_ENC_V
`define L1D_ECC_ENC_V
`default_nettype none
module l1d_ecc_enc #(
    parameter DATA_WIDTH = 64,
    parameter HAMMING_WIDTH  = 7
) (
    input  wire [DATA_WIDTH-1:0] data,
    output wire [HAMMING_WIDTH:0]    check_bits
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
    function [DATA_WIDTH-1:0] build_hamming_mask;
        input integer hamming_bit;
        integer data_bit_idx;
        begin
            for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1)
                build_hamming_mask[data_bit_idx] = (((find_code_position(data_bit_idx) >> hamming_bit) & 1) != 0) ? 1'b1 : 1'b0;
        end
    endfunction
    wire [HAMMING_WIDTH-1:0] hamming_bits;
    genvar hamming_bit_idx;
    generate
        for (hamming_bit_idx = 0; hamming_bit_idx < HAMMING_WIDTH; hamming_bit_idx = hamming_bit_idx + 1) begin : g_hamming_bit
            assign hamming_bits[hamming_bit_idx] = ^(data & build_hamming_mask(hamming_bit_idx));
        end
    endgenerate
    function [DATA_WIDTH-1:0] build_parity_mask;
        input integer unused_input;
        integer data_bit_idx;
        integer check_bit_idx;
        reg     odd_count;
        begin
            for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1) begin
                odd_count = 1'b1;
                for (check_bit_idx = 0; check_bit_idx < HAMMING_WIDTH; check_bit_idx = check_bit_idx + 1)
                    odd_count = odd_count ^ ((((find_code_position(data_bit_idx) >> check_bit_idx) & 1) != 0) ? 1'b1 : 1'b0);
                build_parity_mask[data_bit_idx] = odd_count;
            end
        end
    endfunction
    localparam [DATA_WIDTH-1:0] PARITY_MASK = build_parity_mask(0);
    assign check_bits = {^(data & PARITY_MASK), hamming_bits};
endmodule
`default_nettype wire
`endif
